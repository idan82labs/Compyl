//! M2 scene penetration (R3 §4), evaluated at clip frames.
//!
//! Body proxy points: for every joint with a collision radius, samples on its capsule
//! (three rings of eight points along the bone plus both end caps). Joints that carry
//! contact points (feet, toes) are represented by their contact points instead: their bone
//! lies on the sole, so a capsule around it would sit inside the floor by its radius even in
//! a perfect stance. Depth is `max(0, −SDF)` against static bodies.

use std::f64::consts::TAU;

use crate::lint::{arg_max, beats, grade, Ctx, F};
use crate::math::{Pose, V3};
use crate::types::{Finding, Provenance, Severity};

/// Per-frame proxy scan shared by M2 and M3.
pub struct FrameScan {
    /// Deepest penetration per frame, m (≥ 0), with the joint name.
    pub depth: Vec<(f64, String)>,
    /// Smallest signed distance of any proxy point per frame, m.
    pub min_sdf: Vec<f64>,
    /// Number of proxy samples deeper than the PASS tolerance, and total samples.
    pub inside: usize,
    pub total: usize,
}

/// Proxy points of one pose with the index of the joint they belong to.
pub fn proxies(ctx: &Ctx, poses: &[Pose]) -> Vec<(V3, usize)> {
    let sk = &ctx.ch.skeleton;
    let mut carries = vec![false; sk.joints.len()];
    for c in &sk.contacts {
        if let Some(x) = carries.get_mut(c.joint) {
            *x = true;
        }
    }
    let mut out = Vec::new();
    for (j, jt) in sk.joints.iter().enumerate() {
        if carries[j] || jt.radius <= 0.0 {
            continue;
        }
        let w = poses[j];
        let r = jt.radius;
        let len = jt.length.max(0.0);
        for &t in &[0.0, 0.5, 1.0] {
            for i in 0..8 {
                let a = TAU * i as f64 / 8.0;
                let local = V3::new(r * a.cos(), len * t, r * a.sin());
                out.push((w.transform_point(local), j));
            }
        }
        out.push((w.transform_point(V3::new(0.0, -r, 0.0)), j));
        out.push((w.transform_point(V3::new(0.0, len + r, 0.0)), j));
    }
    for c in &sk.contacts {
        out.push((poses[c.joint].transform_point(c.local), c.joint));
    }
    out
}

impl FrameScan {
    pub fn new(ctx: &Ctx) -> Self {
        let nf = ctx.clip.frames.len();
        let mut depth = Vec::with_capacity(nf);
        let mut min_sdf = Vec::with_capacity(nf);
        let (mut inside, mut total) = (0, 0);
        for f in 0..nf {
            let poses = &ctx.track.poses[ctx.track.sample(f)];
            let mut best = (0.0, String::new());
            let mut lo = f64::INFINITY;
            for (p, j) in proxies(ctx, poses) {
                total += 1;
                let Some(hit) = ctx.scene.query(p) else {
                    continue;
                };
                lo = lo.min(hit.sdf);
                let d = -hit.sdf;
                if d > ctx.th.pen_pass {
                    inside += 1;
                }
                if beats(d, best.0) {
                    best = (d, ctx.ch.skeleton.joints[j].name.clone());
                }
            }
            depth.push(best);
            min_sdf.push(lo);
        }
        Self {
            depth,
            min_sdf,
            inside,
            total,
        }
    }
}

pub fn run(ctx: &Ctx, scan: &FrameScan) -> Vec<Finding> {
    let th = &ctx.th;
    if ctx.scene.is_empty() || scan.depth.is_empty() {
        return Vec::new();
    }
    let fmax = arg_max(scan.depth.iter().enumerate().map(|(f, d)| (f, d.0))).map_or(0, |x| x.0);
    let (dmax, joint) = scan.depth[fmax].clone();
    let frac = if scan.total > 0 {
        scan.inside as f64 / scan.total as f64
    } else {
        0.0
    };
    let mut sev = grade(dmax, th.pen_pass, th.pen_warn);
    if frac > th.pen_inside_frac {
        sev = Severity::Fail;
    }
    // Contiguous frames around the worst frame that are deeper than the PASS tolerance.
    let deep = |f: usize| scan.depth[f].0 > th.pen_pass;
    let (mut f0, mut f1) = (fmax, fmax);
    while f0 > 0 && deep(f0 - 1) {
        f0 -= 1;
    }
    while f1 + 1 < scan.depth.len() && deep(f1 + 1) {
        f1 += 1;
    }
    let limit = match sev {
        Severity::Fail => th.pen_warn,
        _ => th.pen_pass,
    };
    let subject = if joint.is_empty() {
        ctx.ch.name.clone()
    } else {
        joint
    };
    vec![F::new("M2_PENETRATION", sev, &subject)
        .frames(ctx.span(f0, f1))
        .val(dmax * 100.0, limit * 100.0, "cm")
        .msg(format!(
            "{subject} {:.1} cm inside the scene; {:.1}% of body samples inside",
            dmax * 100.0,
            frac * 100.0
        ))
        .fix("raise the root or the limb by the depth; check the contact surface height")
        .how(Provenance::Estimated {
            reason: "CAPSULE_PROXY".into(),
        })
        .done()]
}
