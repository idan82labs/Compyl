//! M5 ZMP margin (R3 §4, §5.2): signed distance from the required ZMP to the convex hull of
//! the active coplanar contact points (positive inside). Samples with non-coplanar contacts
//! are left to M6; samples whose required normal load is under `ZMP_MIN_FN_BW` of body
//! weight (where the ZMP is undefined) are left to M6/M7.
//!
//! Imported motion (lint 2): advisory, never FAIL. The ZMP of recorded motion rests on the
//! angular-momentum rate of a template segment model (rig-builder masses, not the subject's)
//! and on 6 Hz kinematics; on 20 recorded human clips it left the support hull by 5–90 cm
//! (median clip ≈ 12 cm) for up to 0.14 s, and smoothing it over 0.25 s still left 8 of 20
//! clips more than 2 cm outside. An excursion that short tips a standing body by well under
//! a degree, so it is neither physically visible nor separable from the estimate's error.

use crate::lint::dynamics::{Dynamics, ZMP_MIN_FN_BW};
use crate::lint::{arg_min, runs, Ctx, ADVISORY, F};
use crate::types::{Finding, Severity};

pub fn run(ctx: &Ctx, dy: &Dynamics) -> Vec<Finding> {
    let th = &ctx.th;
    let n = dy.samples.len();
    let margin: Vec<Option<f64>> = dy
        .samples
        .iter()
        .map(|d| d.as_ref().and_then(|d| d.zmp_margin))
        .collect();
    let Some((smin, mmin)) = arg_min(
        margin
            .iter()
            .enumerate()
            .filter_map(|(s, m)| m.map(|m| (s, m))),
    ) else {
        return Vec::new();
    };
    let below_warn: Vec<bool> = (0..n)
        .map(|s| margin[s].is_some_and(|m| m < th.zmp_warn))
        .collect();
    let long_bad = runs(&below_warn)
        .into_iter()
        .find(|(a, b)| (b - a + 1) as f64 * ctx.track.dt > th.zmp_fail_time);
    let sev = if mmin < th.zmp_fail_any || long_bad.is_some() {
        Severity::Fail
    } else if mmin < th.zmp_pass {
        Severity::Warn
    } else {
        Severity::Pass
    };
    let sev = if ctx.imported {
        sev.min(Severity::Warn)
    } else {
        sev
    };
    // Report the run around the worst sample where the margin is below the PASS bound.
    let low: Vec<bool> = (0..n)
        .map(|s| margin[s].is_some_and(|m| m < th.zmp_pass))
        .collect();
    let (s0, s1) = runs(&low)
        .into_iter()
        .find(|(a, b)| *a <= smin && smin <= *b)
        .unwrap_or((smin, smin));
    let limit = match sev {
        Severity::Fail => th.zmp_fail_any,
        Severity::Warn => th.zmp_pass,
        Severity::Pass => th.zmp_pass,
    };
    let msg = if mmin >= 0.0 {
        format!(
            "ZMP stays {:.1} cm inside the support polygon",
            mmin * 100.0
        )
    } else {
        format!(
            "ZMP {:.1} cm outside the support polygon (would tip over)",
            -mmin * 100.0
        )
    };
    let multi = dy
        .samples
        .iter()
        .flatten()
        .filter(|d| d.multi_level)
        .count();
    let msg = if multi > 0 {
        format!("{msg}; {multi} multi-level samples left to M6")
    } else {
        msg
    };
    let light = dy
        .samples
        .iter()
        .flatten()
        .filter(|d| !d.multi_level && d.zmp_margin.is_none())
        .count();
    let msg = if light > 0 {
        format!(
            "{msg}; {light} samples under {:.0}%BW normal load left to M6/M7",
            ZMP_MIN_FN_BW * 100.0
        )
    } else {
        msg
    };
    let msg = if ctx.imported {
        format!("{ADVISORY}{msg}")
    } else {
        msg
    };
    vec![F::new("M5_ZMP", sev, &ctx.ch.name)
        .frames(ctx.sample_span(s0, s1))
        .val(mmin * 100.0, limit * 100.0, "cm")
        .msg(msg)
        .fix("move the COM over the support (lean less, widen the stance or step)")
        .how(ctx.dyn_how())
        .done()]
}
