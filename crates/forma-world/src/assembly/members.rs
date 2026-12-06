//! Members that are not rigid instances on mates: roller chains (rigid links placed along the
//! loop every frame) and compression springs (one object scaled along its axis between its
//! seats every frame).
//!
//! Chain: the sprockets' seats lie on the arc-pitch circle R = p·z/2π, so a pin that keeps
//! arc length p from its neighbours stays in a seat on every wheel (seats are p apart along
//! that circle). The loop is the outer envelope of those circles taken in the listed order
//! (outside wraps); pins sit at s₀ + k·p along it, s₀ advancing by R₁·θ₁ with the first
//! wheel. Each link runs from its pin towards the next; on an arc the chord is shorter than p
//! by p·(π/z)²/6 (0.4 % at 19 teeth), shown as a slight overlap of neighbouring links. The
//! other wheels are clocked so their seats meet the pins; the loop length must be a whole even
//! number of pitches, otherwise a finding says how far to move which wheel.
//!
//! Spring: carried by its seat's body; its axial scale is the seat-to-end distance along the
//! spring axis over the generated free length.

use std::f64::consts::TAU;

use super::kin::{conn_world, finding, Solved};
use super::parts::{make_part, sprocket_arc_radius};
use super::{AsmError, Assembly, ConnRef, Member, PartSource};
use crate::math::{Pose, Quat, V3};
use crate::types::{Finding, Severity};

/// Generated bodies of one chain.
#[derive(Clone, Debug)]
pub struct ChainTrack {
    pub name: String,
    /// Link names, part index (inner/outer alternate), poses per frame.
    pub links: Vec<String>,
    pub parts: Vec<usize>,
    pub poses: Vec<Vec<Pose>>,
    pub length: f64,
    pub pitch: f64,
    wheels: Vec<usize>,
    /// Counter-clockwise order of the wheels and their arc radii in that order.
    order: Vec<usize>,
    radii: Vec<f64>,
    /// Arc radius of the first (driving) wheel.
    r_drive: f64,
    s0: f64,
    ref0: Pose,
    /// Unwrapped rotation of the first wheel per frame.
    theta: Vec<f64>,
    f0: f64,
}

#[derive(Clone, Debug)]
pub struct SpringTrack {
    pub instance: usize,
    pub scale: Vec<f64>,
    seat: ConnRef,
    end: ConnRef,
    free: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Tracks {
    pub chains: Vec<ChainTrack>,
    pub springs: Vec<SpringTrack>,
    pub findings: Vec<Finding>,
}

struct Loop {
    /// (kind, start s, length, data): arcs (centre, radius, start angle) and lines (from, dir)
    segs: Vec<Seg>,
    length: f64,
}

#[derive(Clone, Copy)]
enum Seg {
    Arc {
        s: f64,
        len: f64,
        c: [f64; 2],
        r: f64,
        a0: f64,
        wheel: usize,
    },
    Line {
        s: f64,
        len: f64,
        p: [f64; 2],
        d: [f64; 2],
    },
}

fn outer_loop(c: &[[f64; 2]], r: &[f64]) -> Loop {
    let n = c.len();
    // tangent normal for each consecutive pair (counter-clockwise loop, wheels on the left)
    let mut normals = Vec::with_capacity(n);
    for i in 0..n {
        let j = (i + 1) % n;
        let d = [c[j][0] - c[i][0], c[j][1] - c[i][1]];
        let l = (d[0] * d[0] + d[1] * d[1]).sqrt().max(1e-300);
        let u = [d[0] / l, d[1] / l];
        let ur = [u[1], -u[0]];
        let k = (r[j] - r[i]) / l;
        let s = (1.0 - k * k).max(0.0).sqrt();
        normals.push([-k * u[0] + s * ur[0], -k * u[1] + s * ur[1]]);
    }
    let mut segs = Vec::new();
    let mut s = 0.0;
    for i in 0..n {
        let nin = normals[(i + n - 1) % n];
        let nout = normals[i];
        let a_in = nin[1].atan2(nin[0]);
        let a_out = nout[1].atan2(nout[0]);
        let sweep = (a_out - a_in).rem_euclid(TAU);
        let len = r[i] * sweep;
        segs.push(Seg::Arc {
            s,
            len,
            c: c[i],
            r: r[i],
            a0: a_in,
            wheel: i,
        });
        s += len;
        let j = (i + 1) % n;
        let p0 = [c[i][0] + r[i] * nout[0], c[i][1] + r[i] * nout[1]];
        let p1 = [c[j][0] + r[j] * nout[0], c[j][1] + r[j] * nout[1]];
        let d = [p1[0] - p0[0], p1[1] - p0[1]];
        let l = (d[0] * d[0] + d[1] * d[1]).sqrt();
        segs.push(Seg::Line {
            s,
            len: l,
            p: p0,
            d: [d[0] / l.max(1e-300), d[1] / l.max(1e-300)],
        });
        s += l;
    }
    Loop { segs, length: s }
}

impl Loop {
    fn at(&self, s: f64) -> [f64; 2] {
        let s = s.rem_euclid(self.length);
        for g in &self.segs {
            match *g {
                Seg::Arc {
                    s: s0,
                    len,
                    c,
                    r,
                    a0,
                    ..
                } if s >= s0 && s <= s0 + len => {
                    let a = a0 + (s - s0) / r;
                    return [c[0] + r * a.cos(), c[1] + r * a.sin()];
                }
                Seg::Line { s: s0, len, p, d } if s >= s0 && s <= s0 + len => {
                    return [p[0] + d[0] * (s - s0), p[1] + d[1] * (s - s0)];
                }
                _ => {}
            }
        }
        self.at(0.0)
    }
    fn arc(&self, wheel: usize) -> Option<(f64, f64, f64)> {
        self.segs.iter().find_map(|g| match *g {
            Seg::Arc {
                s,
                len,
                a0,
                wheel: w,
                ..
            } if w == wheel => Some((s, len, a0)),
            _ => None,
        })
    }
}

/// Plane frame of a chain: origin at the first wheel, z along its axis.
fn plane(asm: &Assembly, poses: &[Pose], wheel: usize) -> Pose {
    let w = poses[wheel];
    let bore = asm.parts[asm.instances[wheel].part]
        .connector("bore")
        .map(|c| c.frame())
        .unwrap_or(Pose::IDENTITY);
    let f = w * bore;
    // keep only the axis and a fixed in-plane reference (from the start frame's world x)
    Pose::from_parts(f.translation, f.rotation)
}

fn wheel_angle(ref0: &Pose, now: &Pose) -> f64 {
    // rotation of the wheel about its own axis since the start
    let rel = ref0.rotation.inverse() * now.rotation;
    let x = rel * V3::X;
    x.y.atan2(x.x)
}

fn unwrap(a: f64, near: f64) -> f64 {
    a + TAU * ((near - a) / TAU).round()
}

fn teeth(asm: &Assembly, i: usize) -> Option<(f64, f64)> {
    let p = &asm.parts[asm.instances[i].part];
    Some((
        p.hints.get("teeth").copied()?,
        p.hints.get("pitch").copied().unwrap_or(0.009525),
    ))
}

/// Expands members over a solved motion: creates chain link parts, clocks the sprockets, and
/// computes link poses and spring scales for every frame.
pub fn expand(asm: &mut Assembly, solved: &Solved) -> Result<Tracks, AsmError> {
    let mut tr = Tracks::default();
    let members = asm.members.clone();
    for m in &members {
        match m {
            Member::Chain {
                wheels,
                links,
                pitch,
            } => {
                let name = links.first().cloned().unwrap_or_else(|| "chain".into());
                let wi: Vec<usize> = wheels
                    .iter()
                    .map(|w| {
                        asm.instance_index(w).ok_or_else(|| {
                            AsmError::new(
                                "UNKNOWN_INSTANCE",
                                format!("chain {name}: no part '{w}'"),
                                "list sprocket parts",
                            )
                        })
                    })
                    .collect::<Result<_, _>>()?;
                let mut radii = Vec::new();
                for &w in &wi {
                    let (z, p) = teeth(asm, w).ok_or_else(|| {
                        AsmError::new(
                            "CHAIN_WHEEL",
                            format!("chain {name}: {} has no teeth", asm.instances[w].name),
                            "use sprocket parts",
                        )
                    })?;
                    if (p - pitch).abs() > 1e-9 {
                        return Err(AsmError::new(
                            "CHAIN_PITCH",
                            format!(
                                "chain {name}: {} has pitch {:.3} mm, chain {:.3} mm",
                                asm.instances[w].name,
                                p * 1e3,
                                pitch * 1e3
                            ),
                            "use one pitch",
                        ));
                    }
                    radii.push(sprocket_arc_radius(*pitch, z));
                }
                let poses0 = &solved.poses[0];
                let pl = plane(asm, poses0, wi[0]);
                let inv = pl.inverse();
                let mut cs: Vec<[f64; 2]> = Vec::new();
                for &w in &wi {
                    let f = plane(asm, poses0, w);
                    let l = inv.transform_point(f.translation);
                    if l.z.abs() > 0.5e-3 {
                        tr.findings.push(finding(
                            "ASM_CHAIN_PLANE",
                            Severity::Fail,
                            &asm.instances[w].name,
                            l.z.abs(),
                            0.5e-3,
                            "m",
                            format!(
                                "chain {name}: {} is {:.2} mm out of the chain plane",
                                asm.instances[w].name,
                                l.z * 1e3
                            ),
                            Some(format!(
                                "move {} {:.2} mm along its axis",
                                asm.instances[w].name,
                                -l.z * 1e3
                            )),
                        ));
                    }
                    cs.push([l.x, l.y]);
                }
                // counter-clockwise order
                let area: f64 = (0..cs.len())
                    .map(|i| {
                        let j = (i + 1) % cs.len();
                        cs[i][0] * cs[j][1] - cs[j][0] * cs[i][1]
                    })
                    .sum();
                let mut order: Vec<usize> = (0..wi.len()).collect();
                if area < 0.0 {
                    order.reverse();
                }
                let oc: Vec<[f64; 2]> = order.iter().map(|&k| cs[k]).collect();
                let orr: Vec<f64> = order.iter().map(|&k| radii[k]).collect();
                let lp = outer_loop(&oc, &orr);
                let nf = lp.length / pitch;
                let n = (nf.round() as usize).max(2);
                let n = if n % 2 == 1 { n + 1 } else { n };
                if (nf - n as f64).abs() > 0.005 {
                    // move the last listed wheel along the line from the first
                    let k = wi.len() - 1;
                    let d = [cs[k][0] - cs[0][0], cs[k][1] - cs[0][1]];
                    let cdist = (d[0] * d[0] + d[1] * d[1]).sqrt();
                    let dr = radii[k] - radii[0];
                    let dl_dc = 2.0 * (1.0 - (dr / cdist).powi(2)).max(1e-6).sqrt();
                    let mv = (n as f64 * pitch - lp.length) / dl_dc;
                    tr.findings.push(finding(
                        "ASM_CHAIN_LENGTH",
                        Severity::Fail,
                        &name,
                        nf,
                        n as f64,
                        "pitches",
                        format!("chain {name}: the loop is {:.3} pitches long; a chain needs a whole even number ({n}) within 0.005", nf),
                        Some(format!("move {} {:+.3} mm away from {} (or change a tooth count)", wheels[k], mv * 1e3, wheels[0])),
                    ));
                }
                // seat phase on the first wheel: seat 0 at its local x (clock 0)
                let w0 = order.iter().position(|&k| k == 0).unwrap_or(0);
                let (sa, _len, a0) = lp.arc(w0).unwrap_or((0.0, 0.0, 0.0));
                let seat_dir = inv.rotation
                    * (poses0[wi[0]].rotation
                        * (asm.parts[asm.instances[wi[0]].part]
                            .connector("bore")
                            .map(|c| c.frame().rotation)
                            .unwrap_or(Quat::IDENTITY)
                            * (Quat::from_rotation_z(
                                asm.parts[asm.instances[wi[0]].part]
                                    .source
                                    .params
                                    .get("clock")
                                    .copied()
                                    .unwrap_or(0.0),
                            ) * V3::X)));
                let psi = seat_dir.y.atan2(seat_dir.x);
                let s0 = sa
                    + radii[0]
                        * (psi - a0).rem_euclid(TAU / teeth(asm, wi[0]).map_or(1.0, |t| t.0));
                // clock the other wheels so their seats meet the pins at the start
                for (oi, &k) in order.iter().enumerate() {
                    if k == 0 {
                        continue;
                    }
                    let w = wi[k];
                    let (z, _) = teeth(asm, w).unwrap_or((1.0, *pitch));
                    let (sa_k, _, a0_k) = lp.arc(oi).unwrap_or((0.0, 0.0, 0.0));
                    // first pin at or after the arc start
                    let kk = ((sa_k - s0) / pitch).ceil();
                    let s_pin = s0 + kk * pitch;
                    let ang_pin = a0_k + (s_pin - sa_k) / radii[k];
                    // the wheel's local x in the plane at the start
                    let fr = plane(asm, poses0, w);
                    let lx = inv.rotation * (fr.rotation * V3::X);
                    let cur = lx.y.atan2(lx.x);
                    let part = &asm.parts[asm.instances[w].part];
                    let old = part.source.params.get("clock").copied().unwrap_or(0.0);
                    // the wheel's frame may face the other way in the plane
                    let sense = (inv.rotation * (fr.rotation * V3::Z)).z.signum();
                    let need = (sense * (ang_pin - cur)).rem_euclid(TAU / z);
                    if ((need - old.rem_euclid(TAU / z)).abs()) > 1e-9 {
                        let mut src: PartSource = part.source.clone();
                        src.params.insert("clock".into(), need);
                        let np =
                            make_part(&format!("{}@{}", part.name, asm.instances[w].name), src)?;
                        let pi = asm.parts.len();
                        asm.parts.push(np);
                        asm.instances[w].part = pi;
                    }
                }
                // link parts (inner / outer)
                let mk = |outer: f64| {
                    make_part(
                        &format!(
                            "chain_link_{}{}",
                            (pitch * 1e6).round(),
                            if outer > 0.5 { "_outer" } else { "_inner" }
                        ),
                        PartSource {
                            generator: "chain_link".into(),
                            params: [
                                ("pitch".to_string(), *pitch),
                                ("outer".to_string(), outer),
                                ("tol".to_string(), 1e-4),
                            ]
                            .into_iter()
                            .collect(),
                            lists: Default::default(),
                        },
                    )
                };
                let pin = asm.add_part(mk(0.0)?);
                let pout = asm.add_part(mk(1.0)?);
                let mut ct = ChainTrack {
                    name: name.clone(),
                    links: (0..n).map(|k| format!("{name}_link_{k:03}")).collect(),
                    parts: (0..n)
                        .map(|k| if k % 2 == 0 { pin } else { pout })
                        .collect(),
                    poses: Vec::new(),
                    length: lp.length,
                    pitch: *pitch,
                    wheels: wi.clone(),
                    order: order.clone(),
                    radii: orr.clone(),
                    r_drive: radii[0],
                    s0,
                    ref0: pl,
                    theta: Vec::new(),
                    f0: f64::from(solved.frames.first().copied().unwrap_or(0)),
                };
                let mut prev = 0.0;
                for fi in 0..solved.poses.len() {
                    let th = unwrap(
                        wheel_angle(&ct.ref0, &plane(asm, &solved.poses[fi], wi[0])),
                        prev,
                    );
                    prev = th;
                    ct.theta.push(th);
                }
                for fi in 0..solved.poses.len() {
                    let p = chain_poses(asm, &ct, &solved.poses[fi], ct.theta[fi]);
                    ct.poses.push(p);
                }
                tr.chains.push(ct);
            }
            Member::Spring {
                instance,
                seat,
                end,
            } => {
                let ii = asm.instance_index(instance).ok_or_else(|| {
                    AsmError::new(
                        "UNKNOWN_INSTANCE",
                        format!("spring: no part '{instance}'"),
                        "declare the spring part",
                    )
                })?;
                let free = asm.parts[asm.instances[ii].part]
                    .hints
                    .get("free")
                    .copied()
                    .unwrap_or(1.0);
                let mut st = SpringTrack {
                    instance: ii,
                    scale: Vec::new(),
                    seat: seat.clone(),
                    end: end.clone(),
                    free,
                };
                for poses in &solved.poses {
                    st.scale.push(spring_scale(asm, &st, poses));
                }
                let (lo, hi) = st
                    .scale
                    .iter()
                    .fold((f64::INFINITY, 0.0f64), |a, &x| (a.0.min(x), a.1.max(x)));
                if lo <= 0.3 || hi > 1.0 + 1e-9 {
                    tr.findings.push(finding("ASM_SPRING_RANGE", Severity::Warn, instance, lo, 0.3, "ratio", format!("{instance} works between {:.0} % and {:.0} % of its free length", lo * 100.0, hi * 100.0), Some(format!("change {instance}'s free length or its seats so it stays compressed but not solid", ))));
                }
                tr.springs.push(st);
            }
        }
    }
    Ok(tr)
}

fn spring_scale(asm: &Assembly, st: &SpringTrack, poses: &[Pose]) -> f64 {
    let (Some(a), Some(b)) = (
        conn_world(asm, poses, &st.seat),
        conn_world(asm, poses, &st.end),
    ) else {
        return 1.0;
    };
    let ax = a.rotation * V3::Z;
    ((b.translation - a.translation).dot(ax) / st.free).max(1e-3)
}

fn chain_poses(asm: &Assembly, ct: &ChainTrack, poses: &[Pose], theta: f64) -> Vec<Pose> {
    let inv = ct.ref0.inverse();
    let oc: Vec<[f64; 2]> = ct
        .order
        .iter()
        .map(|&k| {
            let l = inv.transform_point(plane(asm, poses, ct.wheels[k]).translation);
            [l.x, l.y]
        })
        .collect();
    let lp = outer_loop(&oc, &ct.radii);
    let s0 = ct.s0 + ct.r_drive * theta;
    let n = ct.links.len();
    let pts: Vec<[f64; 2]> = (0..=n).map(|k| lp.at(s0 + k as f64 * ct.pitch)).collect();
    (0..n)
        .map(|k| {
            let (a, b) = (pts[k], pts[k + 1]);
            let ang = (b[1] - a[1]).atan2(b[0] - a[0]);
            ct.ref0 * Pose::from_parts(V3::new(a[0], a[1], 0.0), Quat::from_rotation_z(ang))
        })
        .collect()
}

/// Member bodies and spring scales at frame `t` (possibly fractional), from the instance
/// poses there.
pub fn at(asm: &Assembly, tr: &Tracks, t: f64, poses: &[Pose]) -> (Vec<Pose>, Vec<(usize, f64)>) {
    let mut out = Vec::new();
    for ct in &tr.chains {
        let k = ((t - ct.f0).floor().max(0.0) as usize).min(ct.theta.len().saturating_sub(1));
        let near = ct.theta.get(k).copied().unwrap_or(0.0);
        let th = unwrap(
            wheel_angle(&ct.ref0, &plane(asm, poses, ct.wheels[0])),
            near,
        );
        out.extend(chain_poses(asm, ct, poses, th));
    }
    let sc = tr
        .springs
        .iter()
        .map(|s| (s.instance, spring_scale(asm, s, poses)))
        .collect();
    (out, sc)
}
