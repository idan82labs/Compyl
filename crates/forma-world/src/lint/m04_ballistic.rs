//! M4 ballistic consistency (R3 §4): in samples with no contact the COM must follow
//! gravity and the centroidal angular momentum must be conserved.
//!
//! `e_b = M‖c̈ − g‖/BW` and `‖L̇_G‖/(BW·L)` with L = leg length. A flight sample needs no
//! contact at itself and at both neighbours, so finite-difference stencils never straddle a
//! take-off or a landing.

use crate::lint::dynamics::Dynamics;
use crate::lint::{beats, grade, runs, Ctx, F};
use crate::math::V3;
use crate::types::{Finding, Severity};

pub fn run(ctx: &Ctx, dy: &Dynamics) -> Vec<Finding> {
    let th = ctx.th;
    let tr = &ctx.track;
    let n = tr.len();
    let mut out = Vec::new();
    if n < 3 {
        return out;
    }
    let flight: Vec<bool> = (0..n)
        .map(|s| {
            s > 0
                && s + 1 < n
                && dy.samples[s - 1].is_none()
                && dy.samples[s].is_none()
                && dy.samples[s + 1].is_none()
        })
        .collect();
    let leg = ctx.ch.leg_length.max(0.1);
    let mut worst_f: Option<(f64, usize, usize)> = None;
    let mut worst_l: Option<(f64, usize, usize)> = None;
    let mut flagged_f = false;
    let mut flagged_l = false;
    let mut any_flight = false;
    for (s0, s1) in runs(&flight) {
        any_flight = true;
        let mut peak = 0.0f64;
        let mut peak_l = 0.0f64;
        for s in s0..=s1 {
            peak = peak.max(ctx.mass * (tr.com_acc[s] - ctx.g).length() / ctx.bw);
            peak_l = peak_l.max(tr.ang_mom_rate[s].length() / (ctx.bw * leg));
        }
        if worst_f.is_none_or(|w| beats(peak, w.0)) {
            worst_f = Some((peak, s0, s1));
        }
        if worst_l.is_none_or(|w| beats(peak_l, w.0)) {
            worst_l = Some((peak_l, s0, s1));
        }
        let sev = grade(peak, th.ballistic_pass, th.ballistic_warn);
        if sev != Severity::Pass {
            flagged_f = true;
            // Ballistic take-off velocity joining the run's end points under declared gravity.
            let (fa, fb) = (ctx.frame_of(s0), ctx.frame_of(s1));
            let t = (fb as f64 - fa as f64) / ctx.clip.fps;
            let hint = if t > 0.0 {
                let ca = tr.com[tr.sample(fa)];
                let cb = tr.com[tr.sample(fb)];
                let v0 = (cb - ca) / t - ctx.g * (0.5 * t);
                format!("use a gravity arc from f{}: v0={}", ctx.host(fa), fmt_v(v0))
            } else {
                "make the airborne COM a gravity parabola".to_string()
            };
            out.push(
                F::new("M4_BALLISTIC", sev, &ctx.ch.name)
                    .frames(ctx.sample_span(s0, s1))
                    .val(
                        peak * 100.0,
                        limit(sev, th.ballistic_pass, th.ballistic_warn),
                        "%BW",
                    )
                    .msg(format!(
                        "COM accelerates {:.0}%BW off gravity with no contact (jet-pack)",
                        peak * 100.0
                    ))
                    .fix(hint)
                    .how(ctx.dyn_how())
                    .done(),
            );
        }
        let sev_l = grade(peak_l, th.ballistic_pass, th.ballistic_warn);
        if sev_l != Severity::Pass {
            flagged_l = true;
            out.push(
                F::new("M4_SPIN", sev_l, &ctx.ch.name)
                    .frames(ctx.sample_span(s0, s1))
                    .val(
                        peak_l * 100.0,
                        limit(sev_l, th.ballistic_pass, th.ballistic_warn),
                        "%BW*L",
                    )
                    .msg(format!(
                        "angular momentum changes {:.0}% BW*L in flight (spin from nothing)",
                        peak_l * 100.0
                    ))
                    .fix("keep whole-body spin constant while airborne; rotate limbs against it")
                    .how(ctx.dyn_how())
                    .done(),
            );
        }
    }
    if !any_flight {
        return out;
    }
    if !flagged_f {
        if let Some((v, s0, s1)) = worst_f {
            out.push(
                F::new("M4_BALLISTIC", Severity::Pass, &ctx.ch.name)
                    .frames(ctx.sample_span(s0, s1))
                    .val(v * 100.0, th.ballistic_pass * 100.0, "%BW")
                    .msg(format!("flight follows gravity within {:.1}%BW", v * 100.0))
                    .how(ctx.dyn_how())
                    .done(),
            );
        }
    }
    if !flagged_l {
        if let Some((v, s0, s1)) = worst_l {
            out.push(
                F::new("M4_SPIN", Severity::Pass, &ctx.ch.name)
                    .frames(ctx.sample_span(s0, s1))
                    .val(v * 100.0, th.ballistic_pass * 100.0, "%BW*L")
                    .msg(format!("flight spin drift {:.1}% BW*L", v * 100.0))
                    .how(ctx.dyn_how())
                    .done(),
            );
        }
    }
    out
}

fn limit(sev: Severity, pass: f64, warn: f64) -> f64 {
    if sev == Severity::Fail {
        warn * 100.0
    } else {
        pass * 100.0
    }
}

pub(crate) fn fmt_v(v: V3) -> String {
    format!("({:.2},{:.2},{:.2})m/s", v.x, v.y, v.z)
}
