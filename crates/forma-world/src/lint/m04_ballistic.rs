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
//!
//! Imported motion (lint 2): the low-pass that makes recorded kinematics differentiable
//! spreads every take-off and landing impulse over ±1/(2·f_c) ≈ ±80 ms, longer than a
//! 24 fps run's whole flight, so sample accelerations inside a recorded flight are not a
//! measurement of it (lint 1 read 72–292 %BW "jet-packs" in every recorded jump and run).
//! Instead the unfiltered COM of the airborne keys (one label-uncertainty key trimmed at
//! each end, `IMPORTED_TRIM_S`) is fitted with a parabola by least squares; its curvature
//! is the flight's acceleration and `M‖q − g‖/BW` is judged against the same bounds. Spin
//! is the slope of a straight-line fit to the angular momentum over the same keys. A flight
//! with fewer than `IMPORTED_MIN_KEYS` keys after trimming is reported as unjudged.

use crate::lint::dynamics::Dynamics;
use crate::lint::{beats, grade, runs, Ctx, F};
use crate::math::V3;
use crate::types::{Finding, Provenance, Severity};

pub fn run(ctx: &Ctx, dy: &Dynamics) -> Vec<Finding> {
    if ctx.imported {
        return run_imported(ctx);
    }
    run_planned(ctx, dy)
}

fn run_planned(ctx: &Ctx, _dy: &Dynamics) -> Vec<Finding> {
    let th = &ctx.th;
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

/// Label uncertainty trimmed from each end of an imported airborne run, s (one key at 24 fps).
const IMPORTED_TRIM_S: f64 = 0.03;
/// Fewest keys a parabola fit needs to be checked (3 parameters + 2 degrees of freedom).
const IMPORTED_MIN_KEYS: usize = 5;
/// Shortest fitted arc, s. The curvature of a least-squares parabola over N keys spanning T
/// has standard deviation ≈ 2·√(180/N)·σ/T²; with σ ≈ 2 mm of segment-model COM jitter and
/// 24 keys (120 fps) that is 0.3 m/s² (3 %BW) at T = 0.2 s but 1.2 m/s² at 0.1 s, so
/// shorter arcs (every recorded run stride) cannot be told from gravity and stay unjudged.
const IMPORTED_MIN_S: f64 = 0.2;

fn run_imported(ctx: &Ctx) -> Vec<Finding> {
    let th = &ctx.th;
    let pass = th.ballistic_pass;
    let tr = &ctx.track;
    let nf = ctx.clip.frames.len();
    let fps = ctx.clip.fps;
    let leg = ctx.ch.leg_length.max(0.1);
    let trim = (IMPORTED_TRIM_S * fps).ceil().max(1.0) as usize;
    let airborne: Vec<bool> = (0..nf).map(|f| !ctx.contacts.any_at_frame(f)).collect();
    let mut out = Vec::new();
    let mut worst: Option<(f64, f64, usize, usize, V3)> = None;
    for (f0, f1) in runs(&airborne) {
        // A run touching the clip ends has an unseen take-off or landing: still a flight.
        let a = f0 + trim;
        let b = f1.saturating_sub(trim);
        if b < a || b - a + 1 < IMPORTED_MIN_KEYS || ((b - a) as f64) / fps < IMPORTED_MIN_S {
            out.push(
                F::new("M4_UNJUDGED", Severity::Warn, &ctx.ch.name)
                    .frames(ctx.span(f0, f1))
                    .val(
                        (f1 - f0 + 1) as f64 / fps,
                        IMPORTED_MIN_S + 2.0 * trim as f64 / fps,
                        "s",
                    )
                    .msg(format!(
                        "{} airborne frame(s): too short to resolve a gravity arc in recorded motion",
                        f1 - f0 + 1
                    ))
                    .fix("keep a foot in contact, or lengthen the flight so it can be verified")
                    .how(ctx.dyn_how())
                    .done(),
            );
            continue;
        }
        let ts: Vec<f64> = (a..=b).map(|f| (f - a) as f64 / fps).collect();
        let com: Vec<V3> = (a..=b)
            .map(|f| ctx.ch.skeleton.com(&tr.poses[tr.sample(f)]))
            .collect();
        let lmom: Vec<V3> = (a..=b).map(|f| tr.ang_mom[tr.sample(f)]).collect();
        let (Some(q), Some(l_rate)) = (fit_curvature(&ts, &com), fit_slope(&ts, &lmom)) else {
            continue;
        };
        let e = ctx.mass * (q - ctx.g).length() / ctx.bw;
        let e_l = l_rate.length() / (ctx.bw * leg);
        if worst.is_none_or(|w| beats(e.max(e_l), w.0.max(w.1))) {
            worst = Some((e, e_l, a, b, q));
        }
        let sev = grade(e, pass, th.ballistic_warn);
        if sev != Severity::Pass {
            out.push(
                F::new("M4_BALLISTIC", sev, &ctx.ch.name)
                    .frames(ctx.span(a, b))
                    .val(e * 100.0, limit(sev, pass, th.ballistic_warn), "%BW")
                    .msg(format!(
                        "airborne COM arc curves at {} = {:.0}%BW off gravity",
                        fmt_a(q),
                        e * 100.0
                    ))
                    .fix("make the airborne COM a gravity parabola")
                    .how(arc_how(ctx))
                    .done(),
            );
        }
        let sev_l = grade(e_l, pass, th.ballistic_warn);
        if sev_l != Severity::Pass {
            out.push(
                F::new("M4_SPIN", sev_l, &ctx.ch.name)
                    .frames(ctx.span(a, b))
                    .val(e_l * 100.0, limit(sev_l, pass, th.ballistic_warn), "%BW*L")
                    .msg(format!(
                        "angular momentum changes {:.0}% BW*L in flight (spin from nothing)",
                        e_l * 100.0
                    ))
                    .fix("keep whole-body spin constant while airborne; rotate limbs against it")
                    .how(arc_how(ctx))
                    .done(),
            );
        }
    }
    if let Some((e, e_l, a, b, q)) = worst {
        if !out.iter().any(|f| f.code == "M4_BALLISTIC") {
            out.push(
                F::new("M4_BALLISTIC", Severity::Pass, &ctx.ch.name)
                    .frames(ctx.span(a, b))
                    .val(e * 100.0, pass * 100.0, "%BW")
                    .msg(format!(
                        "airborne COM arc curves at {}, within {:.1}%BW of gravity",
                        fmt_a(q),
                        e * 100.0
                    ))
                    .how(arc_how(ctx))
                    .done(),
            );
        }
        if !out.iter().any(|f| f.code == "M4_SPIN") {
            out.push(
                F::new("M4_SPIN", Severity::Pass, &ctx.ch.name)
                    .frames(ctx.span(a, b))
                    .val(e_l * 100.0, pass * 100.0, "%BW*L")
                    .msg(format!("flight spin drift {:.1}% BW*L", e_l * 100.0))
                    .how(arc_how(ctx))
                    .done(),
            );
        }
    }
    out
}

/// Least-squares parabola `x(t) = a + b·t + ½·q·t²` per axis; returns `q`.
fn fit_curvature(t: &[f64], x: &[V3]) -> Option<V3> {
    // Normal equations on the basis (1, t, t²/2).
    let mut m = [[0.0f64; 3]; 3];
    let mut r = [V3::ZERO; 3];
    for (ti, xi) in t.iter().zip(x) {
        let phi = [1.0, *ti, 0.5 * ti * ti];
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += phi[i] * phi[j];
            }
            r[i] += *xi * phi[i];
        }
    }
    let sol = solve3(m, r)?;
    Some(sol[2])
}

/// Least-squares straight line `x(t) = a + b·t` per axis; returns `b`.
fn fit_slope(t: &[f64], x: &[V3]) -> Option<V3> {
    let n = t.len() as f64;
    if n < 2.0 {
        return None;
    }
    let tm = t.iter().sum::<f64>() / n;
    let xm = x.iter().fold(V3::ZERO, |a, v| a + *v) / n;
    let stt: f64 = t.iter().map(|ti| (ti - tm) * (ti - tm)).sum();
    if stt <= 0.0 {
        return None;
    }
    let stx = t
        .iter()
        .zip(x)
        .fold(V3::ZERO, |a, (ti, xi)| a + (*xi - xm) * (ti - tm));
    Some(stx / stt)
}

/// Solve a 3×3 system with vector right-hand sides (Gaussian elimination, partial pivoting).
fn solve3(mut m: [[f64; 3]; 3], mut r: [V3; 3]) -> Option<[V3; 3]> {
    for c in 0..3 {
        let p = (c..3).max_by(|&a, &b| m[a][c].abs().total_cmp(&m[b][c].abs()))?;
        if m[p][c].abs() < 1e-12 {
            return None;
        }
        m.swap(c, p);
        r.swap(c, p);
        for i in c + 1..3 {
            let f = m[i][c] / m[c][c];
            let pivot_row = m[c];
            for (mij, mcj) in m[i].iter_mut().zip(pivot_row).skip(c) {
                *mij -= f * mcj;
            }
            let rc = r[c];
            r[i] -= rc * f;
        }
    }
    let mut x = [V3::ZERO; 3];
    for c in (0..3).rev() {
        let mut acc = r[c];
        for j in c + 1..3 {
            acc -= x[j] * m[c][j];
        }
        x[c] = acc / m[c][c];
    }
    Some(x)
}

fn arc_how(ctx: &Ctx) -> Provenance {
    match ctx.dyn_how() {
        Provenance::Estimated { reason } => Provenance::Estimated {
            reason: format!("{reason}+ARC_FIT"),
        },
        other => other,
    }
}

fn fmt_a(a: V3) -> String {
    format!("({:.1},{:.1},{:.1})m/s2", a.x, a.y, a.z)
}

pub(crate) fn fmt_v(v: V3) -> String {
    format!("({:.2},{:.2},{:.2})m/s", v.x, v.y, v.z)
}
