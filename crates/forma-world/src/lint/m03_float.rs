//! M3 float (R3 §4), at clip frames.
//!
//! * Contact gap: during a contact span the point's signed distance to its surface must be
//!   ≈ 0; the largest gap of the span is reported per limb.
//! * Whole-body float: no proxy point within the PASS tolerance of any surface while the
//!   motion is not ballistic. Ballistic = a declared `Flight` phase or, when the clip has no
//!   phases, a frame where ‖c̈ − g‖ ≤ 20 %·|g| (the M4 FAIL bound).

use crate::lint::m02_penetration::FrameScan;
use crate::lint::{beats, grade, runs, Ctx, F};
use crate::skeleton::PhaseKind;
use crate::types::{Finding, Severity};

pub fn run(ctx: &Ctx, scan: &FrameScan) -> Vec<Finding> {
    let th = &ctx.th;
    let tr = &ctx.track;
    let mut out = Vec::new();
    if ctx.scene.is_empty() {
        return out;
    }
    // Contact gaps, merged per limb over overlapping spans.
    struct Gap {
        group: usize,
        f0: usize,
        f1: usize,
        gap: f64,
    }
    let mut gaps: Vec<Gap> = Vec::new();
    for sp in &ctx.contacts.spans {
        let mut g = 0.0f64;
        for f in sp.f0..=sp.f1 {
            let p = tr.contact_pos[tr.sample(f)][sp.point];
            if let Some(hit) = ctx.scene.query_on(sp.body, p) {
                g = g.max(hit.sdf);
            }
        }
        let group = ctx.group_of[sp.point];
        match gaps
            .iter_mut()
            .find(|x| x.group == group && sp.f0 <= x.f1 && x.f0 <= sp.f1)
        {
            Some(x) => {
                x.f0 = x.f0.min(sp.f0);
                x.f1 = x.f1.max(sp.f1);
                x.gap = x.gap.max(g);
            }
            None => gaps.push(Gap {
                group,
                f0: sp.f0,
                f1: sp.f1,
                gap: g,
            }),
        }
    }
    let mut flagged = false;
    let mut worst: Option<&Gap> = None;
    for gp in &gaps {
        if worst.is_none_or(|w| beats(gp.gap, w.gap)) {
            worst = Some(gp);
        }
        let sev = grade(gp.gap, th.float_pass, th.float_warn);
        if sev == Severity::Pass {
            continue;
        }
        flagged = true;
        let name = &ctx.groups[gp.group].name;
        let limit = if sev == Severity::Fail {
            th.float_warn
        } else {
            th.float_pass
        };
        out.push(
            F::new("M3_FLOAT", sev, name)
                .frames(ctx.span(gp.f0, gp.f1))
                .val(gp.gap * 100.0, limit * 100.0, "cm")
                .msg(format!(
                    "{name} hovers {:.1} cm above its surface during contact",
                    gp.gap * 100.0
                ))
                .fix(format!(
                    "lower the {name} onto the surface or end the contact span"
                ))
                .how(ctx.geo_how())
                .done(),
        );
    }
    if !flagged {
        if let Some(w) = worst {
            out.push(
                F::new("M3_FLOAT", Severity::Pass, &ctx.groups[w.group].name)
                    .frames(ctx.span(w.f0, w.f1))
                    .val(w.gap * 100.0, th.float_pass * 100.0, "cm")
                    .msg(format!("max contact gap {:.2} cm", w.gap * 100.0))
                    .how(ctx.geo_how())
                    .done(),
            );
        }
    }

    // Whole-body float outside ballistic motion.
    let nf = ctx.clip.frames.len();
    let declared_phases = !ctx.clip.phases.is_empty();
    let ballistic = |f: usize| -> bool {
        if declared_phases {
            ctx.clip
                .phases
                .iter()
                .any(|ph| ph.kind == PhaseKind::Flight && ph.f0 <= f && f <= ph.f1)
        } else {
            let a = tr.com_acc[tr.sample(f)];
            (a - ctx.g).length() <= th.ballistic_warn * ctx.gmag.max(1e-9)
        }
    };
    let floating: Vec<bool> = (0..nf)
        .map(|f| scan.min_sdf[f] > th.float_pass && !ballistic(f))
        .collect();
    let mut any = false;
    for (f0, f1) in runs(&floating) {
        let dur = ctx.frames_to_s(f1 - f0 + 1);
        if dur <= th.body_float_time {
            continue;
        }
        any = true;
        let gap = (f0..=f1).map(|f| scan.min_sdf[f]).fold(0.0, f64::max);
        out.push(
            F::new("M3_BODY_FLOAT", Severity::Fail, &ctx.ch.name)
                .frames(ctx.span(f0, f1))
                .val(gap * 100.0, th.float_pass * 100.0, "cm")
                .msg(format!(
                    "whole body {:.1} cm off every surface for {:.0} ms, not ballistic",
                    gap * 100.0,
                    dur * 1000.0
                ))
                .fix("lower the root onto the support, or make the airborne span a gravity arc")
                .how(ctx.geo_how())
                .done(),
        );
    }
    if !any {
        out.push(
            F::new("M3_BODY_FLOAT", Severity::Pass, &ctx.ch.name)
                .val(0.0, th.body_float_time * 1000.0, "ms")
                .msg("no unsupported non-ballistic float")
                .how(ctx.geo_how())
                .done(),
        );
    }
    out
}
