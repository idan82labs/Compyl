//! M1 foot skate (R3 §4): tangential motion of planted contact points.
//!
//! * Mean skate: over internal sample pairs where the point is held at both ends,
//!   `s = ‖Π⊥û(p_t − p_{t−1})‖`, expressed per frame at 30 fps.
//! * Drift per contact span: `D = ‖Π⊥û(p_end − p_start)‖`, reported per limb (the largest
//!   drift of the limb's points over overlapping spans).

use crate::lint::{beats, grade, perp, Ctx, F};
use crate::types::{Finding, Severity};

pub fn run(ctx: &Ctx) -> Vec<Finding> {
    let th = ctx.th;
    let tr = &ctx.track;
    let mut out = Vec::new();
    if ctx.ch.skeleton.contacts.is_empty() || tr.len() < 2 {
        return out;
    }
    // Mean skate per frame at 30 fps.
    let mut sum = 0.0;
    let mut count = 0usize;
    for s in 1..tr.len() {
        for p in 0..ctx.ch.skeleton.contacts.len() {
            if ctx.contacts.held(s, tr.k, p) && ctx.contacts.held(s - 1, tr.k, p) {
                let same = match (
                    ctx.contacts.at_frame((s - 1) / tr.k, p),
                    ctx.contacts.at_frame(s.div_ceil(tr.k), p),
                ) {
                    (Some(a), Some(b)) => a == b,
                    _ => false,
                };
                if same {
                    sum += perp(tr.contact_pos[s][p] - tr.contact_pos[s - 1][p], ctx.up).length();
                    count += 1;
                }
            }
        }
    }
    let per_sample = if count > 0 { sum / count as f64 } else { 0.0 };
    let mean_mm = per_sample * tr.rate / 30.0 * 1000.0;

    // Drift per span, merged per limb group over overlapping spans.
    struct Drift {
        group: usize,
        f0: usize,
        f1: usize,
        d: f64,
    }
    let mut drifts: Vec<Drift> = Vec::new();
    for sp in &ctx.contacts.spans {
        let a = tr.contact_pos[tr.sample(sp.f0)][sp.point];
        let b = tr.contact_pos[tr.sample(sp.f1)][sp.point];
        let d = perp(b - a, ctx.up).length();
        let group = ctx.group_of[sp.point];
        match drifts
            .iter_mut()
            .find(|x| x.group == group && sp.f0 <= x.f1 && x.f0 <= sp.f1)
        {
            Some(x) => {
                x.f0 = x.f0.min(sp.f0);
                x.f1 = x.f1.max(sp.f1);
                x.d = x.d.max(d);
            }
            None => drifts.push(Drift {
                group,
                f0: sp.f0,
                f1: sp.f1,
                d,
            }),
        }
    }
    let mean_sev = if mean_mm <= th.skate_mean_mm {
        Severity::Pass
    } else {
        Severity::Warn
    };
    out.push(
        F::new("M1_SKATE_MEAN", mean_sev, &ctx.ch.name)
            .val(mean_mm, th.skate_mean_mm, "mm/frame")
            .msg(format!(
                "mean skate {mean_mm:.2} mm/frame (30 fps) over planted contacts"
            ))
            .fix("pin planted contacts to their anchors (foot IK on the contact span)")
            .how(ctx.geo_how())
            .done(),
    );
    let mut worst: Option<&Drift> = None;
    let mut flagged = false;
    for dr in &drifts {
        let sev = grade(dr.d, th.drift_pass, th.drift_warn);
        if worst.is_none_or(|w| beats(dr.d, w.d)) {
            worst = Some(dr);
        }
        if sev == Severity::Pass {
            continue;
        }
        flagged = true;
        let limit = if sev == Severity::Fail {
            th.drift_warn
        } else {
            th.drift_pass
        };
        let name = &ctx.groups[dr.group].name;
        out.push(
            F::new("M1_DRIFT", sev, name)
                .frames(ctx.span(dr.f0, dr.f1))
                .val(dr.d * 100.0, limit * 100.0, "cm")
                .msg(format!(
                    "{name} slides {:.1} cm while planted ({} frames)",
                    dr.d * 100.0,
                    dr.f1 - dr.f0 + 1
                ))
                .fix(format!(
                    "hold the {name} on its anchor or end the contact span earlier"
                ))
                .how(ctx.geo_how())
                .done(),
        );
    }
    if !flagged {
        if let Some(w) = worst {
            out.push(
                F::new("M1_DRIFT", Severity::Pass, &ctx.groups[w.group].name)
                    .frames(ctx.span(w.f0, w.f1))
                    .val(w.d * 100.0, th.drift_pass * 100.0, "cm")
                    .msg(format!("max planted drift {:.2} cm", w.d * 100.0))
                    .how(ctx.geo_how())
                    .done(),
            );
        }
    }
    out
}
