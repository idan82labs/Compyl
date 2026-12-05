//! M11 smoothness / pops (R3 §4), on clip frames.
//!
//! Lint 2 detector: the leave-one-out prediction residual. Every key is predicted from its
//! neighbours by the cubic through them, `x̂_f = (−x_{f−2m} + 4x_{f−m} + 4x_{f+m} − x_{f+2m})/6`
//! (exact for cubics), and the residual `r_f = |x_f − x̂_f|` is judged:
//!
//! * a one-key glitch of size θ leaves `r = θ` at that key (`2θ/3` beside it);
//! * a velocity step Δv leaves `r = Δv·(m/fps)/3`, reported as the equivalent step `3·r·fps/m`;
//! * smooth motion of amplitude A at angular frequency w leaves `A·(w·m/fps)⁴/6`, so fast
//!   but smooth human motion (toe-off at 3–4 rad/s, arm swing, sprint) stays far below.
//!
//! The stride `m = round(fps / 30)` (at least 1) puts every clip on a 30 fps-equivalent
//! stencil, so the verdict on the same motion does not depend on the frame rate (lint 1
//! judged per-frame angular speed against its rolling median; on 20 recorded human clips it
//! failed 14/20 at 24 fps and 19/20 at 120 fps, mostly on toe and finger channels whose
//! per-frame speed scales with the sampling rate of the marker noise).
//!
//! * Joint pops: rotation residual (log map about `q_f`) above `pop_angle_deg`.
//! * Root/effector discontinuities: position residual as an equivalent velocity step above
//!   `pop_dv`.
//!
//! Planned motion: keys within one stride of a contact-span start (impacts) are exempt.
//! Imported motion: within one stride of a limb's load change (heel strike, foot slap and
//! toe-off are genuine kinks: foot accelerations of 50–100 m/s²) its contact-carrying joints
//! and effector are exempt and its proximal chain (up to the pelvis) is judged at
//! `ImportedProfile::pop_load_change_deg`; terminal segments (hands, toes) are advisory because one
//! or two markers leave their rotation under-determined (lint 2 control: 15 of 20 clips at
//! 24 fps had hand or toe residuals of 10–42°, none on proximal joints except the clips
//! listed in `docs/world/lint_changelog.md`); and the step bound is `ImportedProfile::pop_dv`.

use crate::lint::{arg_max, beats, runs, Ctx, ADVISORY, F};
use crate::math::{Quat, V3};
use crate::skeleton::Role;
use crate::types::{Finding, Severity};

/// Cubic leave-one-out prediction weights at offsets −2m, −m, +m, +2m.
const W: [f64; 4] = [-1.0 / 6.0, 4.0 / 6.0, 4.0 / 6.0, -1.0 / 6.0];

/// 30 fps-equivalent stencil stride.
pub(crate) fn stride(fps: f64) -> usize {
    ((fps / 30.0).round() as usize).max(1)
}

/// Rotation residual at every key (0 where the stencil does not fit).
pub(crate) fn rot_residual(q: &[Quat], m: usize) -> Vec<f64> {
    let n = q.len();
    let mut r = vec![0.0; n];
    for f in 2 * m..n.saturating_sub(2 * m) {
        let inv = q[f].inverse();
        let mut p = V3::ZERO;
        for (w, o) in W.iter().zip([-2i64, -1, 1, 2]) {
            let g = (f as i64 + o * m as i64) as usize;
            let mut d = q[g] * inv;
            if d.w < 0.0 {
                d = -d;
            }
            p += d.to_scaled_axis() * *w;
        }
        r[f] = p.length();
    }
    r
}

/// Position residual at every key, m.
pub(crate) fn pos_residual(x: &[V3], m: usize) -> Vec<f64> {
    let n = x.len();
    let mut r = vec![0.0; n];
    for f in 2 * m..n.saturating_sub(2 * m) {
        let mut p = V3::ZERO;
        for (w, o) in W.iter().zip([-2i64, -1, 1, 2]) {
            p += x[(f as i64 + o * m as i64) as usize] * *w;
        }
        r[f] = (x[f] - p).length();
    }
    r
}

pub fn run(ctx: &Ctx) -> Vec<Finding> {
    let th = &ctx.th;
    let clip = ctx.clip;
    let nf = clip.frames.len();
    let fps = clip.fps;
    let m = stride(fps);
    let mut out = Vec::new();
    if nf < 4 * m + 1 {
        return out;
    }
    // Planned motion: keys around declared touch-downs are impacts. Imported motion uses the
    // per-limb exemption below instead (auto-labelled spans start at every step, which
    // would blind every channel around them).
    let mut impact = vec![false; nf];
    for sp in ctx.contacts.spans.iter().filter(|_| !ctx.imported) {
        if sp.f0 > 0 {
            impact[sp.f0.saturating_sub(m)..=(sp.f0 + m).min(nf - 1)].fill(true);
        }
    }
    let pop = th.pop_angle_deg.to_radians();
    let pop_lc = th.imported.pop_load_change_deg.to_radians();
    // Imported motion: keys within one stride of a limb's load change (heel strike, foot
    // flat, toe-off) are genuine kinks of that limb's foot channels and effector.
    let limb_change = |g: usize| -> Vec<bool> {
        let mut out = vec![false; nf];
        if !ctx.imported {
            return out;
        }
        let loaded = |f: usize| {
            ctx.contacts
                .support_at(f)
                .iter()
                .any(|x| ctx.group_of[x.0] == g)
        };
        // A state lasting no more than one stride is not a load change (a one-key glitch that
        // lifts a foot must not exempt itself); it keeps the state before it.
        let mut state: Vec<bool> = (0..nf).map(loaded).collect();
        let mut f = 1;
        while f < nf {
            if state[f] != state[f - 1] {
                let len = (f..nf).take_while(|&g| state[g] == state[f]).count();
                if len <= m && f + len < nf {
                    let prev = state[f - 1];
                    state[f..f + len].fill(prev);
                }
                f += len;
            } else {
                f += 1;
            }
        }
        for f in 1..nf {
            if state[f] != state[f - 1] {
                out[f.saturating_sub(m + 1)..=(f + m).min(nf - 1)].fill(true);
            }
        }
        out
    };
    let sk = &ctx.ch.skeleton;
    // Limb group of every joint of a contact limb's chain: the joints carrying the group's
    // contact points and their ancestors up to (not including) the first branching joint
    // (the pelvis). Heel strike kinks the whole leg, not only the foot: shank and thigh
    // channels read up to 14° at load changes on the controls (07_01, 07_12).
    let n_children = |j: usize| sk.joints.iter().filter(|c| c.parent == Some(j)).count();
    let mut joint_group: Vec<Option<usize>> = vec![None; sk.joints.len()];
    for (p, c) in sk.contacts.iter().enumerate() {
        let g = ctx.group_of[p];
        let mut j = c.joint;
        loop {
            joint_group[j] = Some(g);
            match sk.joints[j].parent {
                Some(up) if n_children(up) == 1 => j = up,
                _ => break,
            }
        }
    }
    let changes: Vec<Vec<bool>> = (0..ctx.groups.len()).map(limb_change).collect();
    let leaf = |j: usize| !sk.joints.iter().any(|c| c.parent == Some(j));
    let mut flagged = false;
    let mut peak_all = (0.0f64, String::new());

    // Joint rotation channels plus the root rotation.
    let nj = sk.joints.len();
    let channels: Vec<(String, Option<usize>, Vec<Quat>)> = std::iter::once((
        "root".to_string(),
        None,
        clip.frames.iter().map(|f| f.root.rotation).collect(),
    ))
    .chain((0..nj).map(|j| {
        (
            sk.joints[j].name.clone(),
            Some(j),
            clip.frames.iter().map(|f| f.rot[j]).collect(),
        )
    }))
    .collect();
    for (name, joint, q) in &channels {
        let r = rot_residual(q, m);
        let none = vec![false; nf];
        let window = joint
            .and_then(|j| joint_group[j])
            .map_or(&none, |g| &changes[g]);
        // In a load-change window the limb's contact joints are exempt and its proximal
        // chain is judged at the load-change bound.
        let carries_contact = joint.is_some_and(|j| sk.contacts.iter().any(|c| c.joint == j));
        let exempt = if carries_contact { window } else { &none };
        let bound = |f: usize| {
            if window[f] && !carries_contact {
                pop_lc
            } else {
                pop
            }
        };
        // Imported: a terminal segment (hand, toes, head end) is fixed by one or two markers
        // in common capture sets, so its rotation is under-determined; its pops are advisory.
        let advisory = ctx.imported && joint.is_some_and(leaf);
        let spike: Vec<bool> = (0..nf)
            .map(|f| !impact[f] && !exempt[f] && r[f] > bound(f))
            .collect();
        let rmax = (0..nf)
            .filter(|&f| !impact[f] && !exempt[f] && !advisory)
            .map(|f| r[f])
            .fold(0.0, f64::max);
        if beats(rmax, peak_all.0) {
            peak_all = (rmax, name.clone());
        }
        for (f0, f1) in runs(&spike) {
            let (fp, peak) = arg_max((f0..=f1).map(|f| (f, r[f]))).unwrap_or((f0, 0.0));
            flagged |= !advisory;
            let sev = if advisory {
                Severity::Warn
            } else {
                Severity::Fail
            };
            out.push(
                F::new("M11_POP", sev, name)
                    .frames(ctx.span(fp, fp))
                    .val(peak.to_degrees(), th.pop_angle_deg, "deg")
                    .msg(format!(
                        "{}{name} pops {:.0} deg off its neighbours' curve at f{}",
                        if advisory { ADVISORY } else { "" },
                        peak.to_degrees(),
                        ctx.host(fp)
                    ))
                    .fix(format!(
                        "re-key {name} at f{} to lie between its neighbours",
                        ctx.host(fp)
                    ))
                    .how(ctx.geo_how())
                    .done(),
            );
        }
    }

    // Root and effector velocity discontinuities.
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
    let step = 3.0 * fps / m as f64;
    // Imported motion: a foot is exempt within one stride of its own load changes (above), and
    // capture jitter gets the stated allowance.
    let dv_limit = th.pop_dv;
    for (nm, j) in eff {
        let exempt = ctx
            .groups
            .iter()
            .position(|g| g.name == nm)
            .map_or_else(|| vec![false; nf], |g| changes[g].clone());
        let p: Vec<V3> = (0..nf)
            .map(|f| ctx.track.poses[ctx.track.sample(f)][j].translation)
            .collect();
        let dv: Vec<f64> = pos_residual(&p, m).iter().map(|r| r * step).collect();
        let bad: Vec<bool> = (0..nf)
            .map(|f| !impact[f] && !exempt[f] && dv[f] > dv_limit)
            .collect();
        for (f0, f1) in runs(&bad) {
            let (fw, peak) = arg_max((f0..=f1).map(|f| (f, dv[f]))).unwrap_or((f0, 0.0));
            flagged = true;
            out.push(
                F::new("M11_JUMP", Severity::Fail, &nm)
                    .frames(ctx.span(f0, f1))
                    .val(peak, dv_limit, "m/s")
                    .msg(format!(
                        "{nm} velocity jumps {peak:.2} m/s at f{} (step off its neighbours' curve)",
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
                .val(peak_all.0.to_degrees(), th.pop_angle_deg, "deg")
                .msg(format!(
                    "no pops; largest key-to-curve residual {:.1} deg",
                    peak_all.0.to_degrees()
                ))
                .how(ctx.geo_how())
                .done(),
        );
    }
    out
}
