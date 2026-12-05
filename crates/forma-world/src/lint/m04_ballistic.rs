//! M4 ballistic consistency (R3 §4): in samples with no contact the COM must follow
//! gravity and the centroidal angular momentum must be conserved.
//!
//! `e_b = M‖c̈ − g‖/BW` and `‖L̇_G‖/(BW·L)` with L = leg length.
//!
//! A sample is judged as flight only when every clip key that its acceleration depends on is
//! airborne. `c̈` at sample `s` is a central difference over samples `s−1..s+1`; when the
//! track is upsampled (`k > 1` samples per frame) those samples are Catmull-Rom
//! interpolants, each built from four keys `f−1..f+2`. A stencil that reaches a take-off
//! or landing key carries the contact impulse into the "flight" sample: a clean 24 fps
//! parabola then reads as several hundred %BW off gravity. So flight needs no contact on
//! keys `⌊(s−1)/k⌋−1 ..= ⌈(s+1)/k⌉+1` (on `s−1..=s+1` when `k = 1`), i.e. the interior
//! flight frames.

use crate::lint::dynamics::Dynamics;
use crate::lint::{beats, grade, runs, Ctx, F};
use crate::math::V3;
use crate::types::{Finding, Severity};

pub fn run(ctx: &Ctx, _dy: &Dynamics) -> Vec<Finding> {
    let th = ctx.th;
    let tr = &ctx.track;
    let n = tr.len();
    let mut out = Vec::new();
    if n < 3 {
        return out;
    }
    let flight: Vec<bool> = (0..n)
        .map(|s| s > 0 && s + 1 < n && stencil_airborne(ctx, s))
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
    out.extend(unjudged_flights(ctx, &flight));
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

/// No contact on any clip key that the interpolation and difference stencils of sample `s`
/// read. `s ≥ 1` is required by the caller.
fn stencil_airborne(ctx: &Ctx, s: usize) -> bool {
    let k = ctx.track.k.max(1);
    let (fa, fb) = if k == 1 {
        (s - 1, s + 1)
    } else {
        (((s - 1) / k).saturating_sub(1), (s + 1).div_ceil(k) + 1)
    };
    let last = ctx.clip.frames.len().saturating_sub(1);
    (fa..=fb.min(last)).all(|f| !ctx.contacts.any_at_frame(f))
}

/// Airborne key runs too short for any sample to qualify as flight. They are reported, not
/// silently skipped: a hop of two or three frames is never checked against gravity here.
fn unjudged_flights(ctx: &Ctx, flight: &[bool]) -> Vec<Finding> {
    let tr = &ctx.track;
    let nf = ctx.clip.frames.len();
    let airborne: Vec<bool> = (0..nf).map(|f| !ctx.contacts.any_at_frame(f)).collect();
    let need = if tr.k.max(1) == 1 { 3.0 } else { 4.0 };
    let mut out = Vec::new();
    for (f0, f1) in runs(&airborne) {
        let (s0, s1) = (tr.sample(f0), tr.sample(f1));
        if (s0..=s1).any(|s| flight.get(s).copied().unwrap_or(false)) {
            continue;
        }
        out.push(
            F::new("M4_UNJUDGED", Severity::Warn, &ctx.ch.name)
                .frames(ctx.span(f0, f1))
                .val((f1 - f0 + 1) as f64, need, "frames")
                .msg(format!(
                    "{} airborne frame(s): too short to check against gravity",
                    f1 - f0 + 1
                ))
                .fix("keep a foot in contact, or lengthen the flight so it can be verified")
                .how(ctx.dyn_how())
                .done(),
        );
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
