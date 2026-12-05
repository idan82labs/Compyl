//! M8 ground-reaction magnitude (R3 §4): peak required normal force `F_req·û / BW` by phase
//! type. Landing = contact within `landing_window` after a flight sample; running = declared
//! `Run` phase; everything else uses the walking bound.

use crate::lint::dynamics::Dynamics;
use crate::lint::{beats, runs, Ctx, F};
use crate::skeleton::PhaseKind;
use crate::types::{Finding, Severity};

pub fn run(ctx: &Ctx, dy: &Dynamics) -> Vec<Finding> {
    let th = &ctx.th;
    let n = dy.samples.len();
    let window = (th.landing_window / ctx.track.dt).round() as usize;
    let mut last_flight: Option<usize> = None;
    let mut out = Vec::new();
    // (class name, bound) per contact sample.
    let mut class: Vec<Option<(&'static str, f64)>> = vec![None; n];
    // Imported clips carry no phase annotations: a stance near a flight is a run/jump stance.
    let near_flight: Vec<bool> = if ctx.imported {
        let w = (th.imported.run_window / ctx.track.dt).round() as usize;
        let fl: Vec<usize> = (0..n).filter(|&s| dy.samples[s].is_none()).collect();
        (0..n)
            .map(|s| {
                let i = fl.partition_point(|&x| x < s);
                (i < fl.len() && fl[i] - s <= w) || (i > 0 && s - fl[i - 1] <= w)
            })
            .collect()
    } else {
        vec![false; n]
    };
    for (s, (d, cls)) in dy.samples.iter().zip(class.iter_mut()).enumerate() {
        match d {
            None => last_flight = Some(s),
            Some(_) => {
                let f = ctx.frame_of(s);
                let landing = last_flight.is_some_and(|lf| s - lf <= window);
                let running = ctx
                    .clip
                    .phases
                    .iter()
                    .any(|p| p.kind == PhaseKind::Run && p.f0 <= f && f <= p.f1)
                    || near_flight[s];
                *cls = Some(if landing {
                    ("landing", th.grf_landing)
                } else if running {
                    ("run", th.grf_run)
                } else {
                    ("stance", th.grf_walk)
                });
            }
        }
    }
    let mut worst: Option<(usize, f64, f64)> = None; // (sample, excess ratio, value)
    for (s, (d, cls)) in dy.samples.iter().zip(&class).enumerate() {
        if let (Some(d), Some((_, bound))) = (d, cls) {
            let r = d.fn_bw / bound;
            if worst.is_none_or(|w| beats(r, w.1)) {
                worst = Some((s, r, d.fn_bw));
            }
        }
    }
    let Some((sw, _, peak)) = worst else {
        return out;
    };
    let Some((cname, bound)) = class[sw] else {
        return out;
    };
    let sev = if peak > th.grf_fail {
        Severity::Fail
    } else if peak > bound {
        Severity::Warn
    } else {
        Severity::Pass
    };
    let over: Vec<bool> = (0..n)
        .map(|s| match (&dy.samples[s], class[s]) {
            (Some(d), Some((_, b))) => d.fn_bw > b,
            _ => false,
        })
        .collect();
    let (s0, s1) = runs(&over)
        .into_iter()
        .find(|(a, b)| *a <= sw && sw <= *b)
        .unwrap_or((sw, sw));
    let limit = if sev == Severity::Fail {
        th.grf_fail
    } else {
        bound
    };
    out.push(
        F::new("M8_GRF", sev, &ctx.ch.name)
            .frames(ctx.sample_span(s0, s1))
            .val(peak, limit, "BW")
            .msg(format!(
                "peak ground reaction {peak:.1} BW in {cname} (bound {bound:.1})"
            ))
            .fix(match cname {
                "landing" => "absorb the landing over more frames (bend knees and hips)",
                _ => "spread the COM acceleration over more frames",
            })
            .how(ctx.dyn_how())
            .done(),
    );
    out
}
