//! M7 residual "hand-of-god" wrench (R3 §4, §5.3): what the contacts cannot supply at the
//! surfaces' own friction. Force in % BW, moment in % BW·h_com; RMS and peak over contact
//! samples. Unilateral violations (the ground would have to pull) always fail.

use crate::lint::dynamics::{DynSample, Dynamics};
use crate::lint::{arg_max, runs, Ctx, ADVISORY, F};
use crate::types::{Finding, Severity};

pub fn run(ctx: &Ctx, dy: &Dynamics) -> Vec<Finding> {
    let th = &ctx.th;
    let n = dy.samples.len();
    let mut out = Vec::new();
    let contact: Vec<usize> = (0..n).filter(|&s| dy.samples[s].is_some()).collect();
    if contact.is_empty() {
        return out;
    }
    for (code, what, get) in [
        (
            "M7_FORCE",
            "force",
            if ctx.imported {
                (|d: &DynSample| d.res_force_only) as fn(&DynSample) -> f64
            } else {
                |d: &DynSample| d.res_force
            },
        ),
        ("M7_MOMENT", "moment", |d| d.res_moment),
    ] {
        let vals: Vec<(usize, f64)> = contact
            .iter()
            .filter_map(|&s| dy.samples[s].as_ref().map(|d| (s, get(d))))
            .collect();
        let rms = (vals.iter().map(|v| v.1 * v.1).sum::<f64>() / vals.len() as f64).sqrt();
        let (sp, peak) = arg_max(vals.iter().copied()).unwrap_or((0, 0.0));
        let sev = if rms <= th.residual_rms && peak <= th.residual_peak_pass {
            Severity::Pass
        } else if peak <= th.residual_peak_warn {
            Severity::Warn
        } else {
            Severity::Fail
        };
        let advisory = ctx.imported && what == "moment";
        let sev = if advisory {
            sev.min(Severity::Warn)
        } else {
            sev
        };
        let over: Vec<bool> = (0..n)
            .map(|s| {
                dy.samples[s]
                    .as_ref()
                    .is_some_and(|d| get(d) > th.residual_peak_pass)
            })
            .collect();
        let (s0, s1) = runs(&over)
            .into_iter()
            .find(|(a, b)| *a <= sp && sp <= *b)
            .unwrap_or((sp, sp));
        let unit = if what == "force" { "%BW" } else { "%BW*h" };
        let limit = match sev {
            Severity::Fail => th.residual_peak_warn,
            _ => th.residual_peak_pass,
        };
        out.push(
            F::new(code, sev, &ctx.ch.name)
                .frames(ctx.sample_span(s0, s1))
                .val(peak * 100.0, limit * 100.0, unit)
                .msg(format!(
                    "{}invisible support {what}: peak {:.1}{unit}, RMS {:.1}{unit}",
                    if advisory { ADVISORY } else { "" },
                    peak * 100.0,
                    rms * 100.0
                ))
                .fix("keep the ZMP inside the feet and accelerations within friction")
                .how(ctx.dyn_how())
                .done(),
        );
    }
    let pull: Vec<bool> = (0..n)
        .map(|s| dy.samples[s].as_ref().is_some_and(|d| d.unilateral))
        .collect();
    for (s0, s1) in runs(&pull) {
        let worst = (s0..=s1)
            .filter_map(|s| dy.samples[s].as_ref().map(|d| d.fn_bw))
            .fold(f64::INFINITY, f64::min);
        out.push(
            F::new("M7_UNILATERAL", Severity::Fail, &ctx.ch.name)
                .frames(ctx.sample_span(s0, s1))
                .val(-worst * 100.0, th.unilateral_tol * 100.0, "%BW")
                .msg(format!(
                    "ground would have to pull {:.0}%BW: COM falls faster than gravity in contact",
                    -worst * 100.0
                ))
                .fix("let the contact break (flight) or slow the downward acceleration below g")
                .how(ctx.dyn_how())
                .done(),
        );
    }
    out
}
