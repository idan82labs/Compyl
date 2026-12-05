//! M11 smoothness / pops (R3 §4), on clip frames.
//!
//! * Joint pops: per-joint local angular speed `ω_f = angle(q_f q_{f−1}⁻¹)·fps`. A spike is
//!   `ω > 6×` the rolling median (window 9 frames) and above a noise floor, or `ω > 25 rad/s`.
//!   The pop is located at the frame with the largest angular second difference.
//! * Root/effector discontinuities: velocity change per frame, scaled to 30 fps, above
//!   0.5 m/s and 6× the rolling median.
//!
//! Frames within one frame of a contact-span start (impacts) are exempt.

use crate::lint::{arg_max, beats, runs, Ctx, F};
use crate::math::{Quat, V3};
use crate::skeleton::Role;
use crate::types::{Finding, Severity};

fn rolling_median(x: &[f64], half: usize) -> Vec<f64> {
    (0..x.len())
        .map(|i| {
            let a = i.saturating_sub(half);
            let b = (i + half + 1).min(x.len());
            let mut w: Vec<f64> = x[a..b].to_vec();
            w.sort_by(f64::total_cmp);
            w[w.len() / 2]
        })
        .collect()
}

fn rot_angle(a: Quat, b: Quat) -> f64 {
    let mut d = b * a.inverse();
    if d.w < 0.0 {
        d = -d;
    }
    d.to_scaled_axis().length()
}

pub fn run(ctx: &Ctx) -> Vec<Finding> {
    let th = ctx.th;
    let clip = ctx.clip;
    let nf = clip.frames.len();
    let fps = clip.fps;
    let mut out = Vec::new();
    if nf < 3 {
        return out;
    }
    let mut impact = vec![false; nf];
    for sp in &ctx.contacts.spans {
        if sp.f0 > 0 {
            impact[sp.f0.saturating_sub(1)..=(sp.f0 + 1).min(nf - 1)].fill(true);
        }
    }
    let mut flagged = false;
    let mut peak_all = (0.0f64, String::new());

    // Joint rotation channels plus the root rotation.
    let nj = ctx.ch.skeleton.joints.len();
    let channels: Vec<(String, Vec<Quat>)> = std::iter::once((
        "root".to_string(),
        clip.frames.iter().map(|f| f.root.rotation).collect(),
    ))
    .chain((0..nj).map(|j| {
        (
            ctx.ch.skeleton.joints[j].name.clone(),
            clip.frames.iter().map(|f| f.rot[j]).collect(),
        )
    }))
    .collect();
    for (name, q) in &channels {
        // w[f] = speed between f−1 and f (w[0] = 0).
        let mut w = vec![0.0; nf];
        for f in 1..nf {
            w[f] = rot_angle(q[f - 1], q[f]) * fps;
        }
        let med = rolling_median(&w, 4);
        let spike: Vec<bool> = (0..nf)
            .map(|f| {
                !impact[f]
                    && ((w[f] > th.pop_ratio * med[f] && w[f] > th.pop_floor)
                        || w[f] > th.pop_ang_vel)
            })
            .collect();
        let wmax = w.iter().copied().fold(0.0, f64::max);
        if beats(wmax, peak_all.0) {
            peak_all = (wmax, name.clone());
        }
        for (f0, f1) in runs(&spike) {
            // Second difference of rotation, centred at f: angle(Δ_{f+1} Δ_f⁻¹).
            let delta = |f: usize| q[f] * q[f - 1].inverse();
            let lo = f0.saturating_sub(1).max(1);
            let hi = f1.min(nf - 2);
            let pop = arg_max((lo..=hi).map(|f| (f, rot_angle(delta(f), delta(f + 1)))))
                .map_or(f0, |x| x.0);
            let peak = (f0..=f1).map(|f| w[f]).fold(0.0, f64::max);
            let limit = if peak > th.pop_ang_vel {
                th.pop_ang_vel
            } else {
                (th.pop_ratio * med[f0]).max(th.pop_floor)
            };
            flagged = true;
            let frames = if f1 - f0 <= 1 {
                ctx.span(pop, pop)
            } else {
                ctx.span(f0, f1)
            };
            out.push(
                F::new("M11_POP", Severity::Fail, name)
                    .frames(frames)
                    .val(peak, limit, "rad/s")
                    .msg(format!(
                        "{name} pops {:.0} deg in one frame ({peak:.1} rad/s) at f{}",
                        (peak / fps).to_degrees(),
                        ctx.host(pop)
                    ))
                    .fix(format!(
                        "re-key {name} at f{} to lie between its neighbours",
                        ctx.host(pop)
                    ))
                    .how(ctx.geo_how())
                    .done(),
            );
        }
    }

    // Root and effector velocity discontinuities.
    let sk = &ctx.ch.skeleton;
    let mut eff: Vec<(String, usize)> = Vec::new();
    for (role, nm) in [
        (Role::Hips, "root"),
        (Role::LeftHand, "left hand"),
        (Role::RightHand, "right hand"),
        (Role::LeftFoot, "left foot"),
        (Role::RightFoot, "right foot"),
    ] {
        if let Some(j) = sk.joint(role) {
            eff.push((nm.to_string(), j));
        }
    }
    for (nm, j) in eff {
        let p: Vec<V3> = (0..nf)
            .map(|f| ctx.track.poses[ctx.track.sample(f)][j].translation)
            .collect();
        let v: Vec<V3> = (0..nf)
            .map(|f| {
                if f == 0 {
                    V3::ZERO
                } else {
                    (p[f] - p[f - 1]) * fps
                }
            })
            .collect();
        // dv[f]: velocity change at frame f, scaled to 30 fps.
        let mut dv = vec![0.0; nf];
        for f in 1..nf - 1 {
            // The same acceleration gives a per-frame change a/fps; at 30 fps it is a/30.
            dv[f] = (v[f + 1] - v[f]).length() * fps / 30.0;
        }
        let med = rolling_median(&dv, 4);
        let bad: Vec<bool> = (0..nf)
            .map(|f| !impact[f] && dv[f] > th.pop_dv && dv[f] > th.pop_ratio * med[f])
            .collect();
        for (f0, f1) in runs(&bad) {
            let (fw, peak) = arg_max((f0..=f1).map(|f| (f, dv[f]))).unwrap_or((f0, 0.0));
            flagged = true;
            out.push(
                F::new("M11_JUMP", Severity::Fail, &nm)
                    .frames(ctx.span(f0, f1))
                    .val(peak, th.pop_dv, "m/s")
                    .msg(format!(
                        "{nm} velocity jumps {peak:.2} m/s in one frame (30 fps) at f{}",
                        ctx.host(fw)
                    ))
                    .fix(format!("ease the {nm} velocity change over several frames"))
                    .how(ctx.geo_how())
                    .done(),
            );
        }
    }
    if !flagged {
        out.push(
            F::new("M11_POP", Severity::Pass, &peak_all.1)
                .val(peak_all.0, th.pop_ang_vel, "rad/s")
                .msg(format!("no pops; peak joint speed {:.1} rad/s", peak_all.0))
                .how(ctx.geo_how())
                .done(),
        );
    }
    out
}
