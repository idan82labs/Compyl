//! M1 foot skate (R3 §4): tangential motion of planted contact points.
//!
//! * Mean skate: mean tangential speed `‖Π⊥û ṗ‖` of held points over internal samples,
//!   expressed as distance per frame at 30 fps. (Lint 1 summed per-sample path length, which
//!   grows with the sampling rate on any jitter: the same recorded clips read 0.6–2.2 mm at
//!   24 fps and 2.7–6.8 mm at 120 fps. The velocity is the track's own: on imported motion
//!   it is taken after the contact low-pass.)
//! * Drift per contact span: `D = ‖Π⊥û(p_end − p_start)‖`, reported per limb (the largest
//!   drift of the limb's points over overlapping spans).
//! * Imported motion also: the slide of each loaded limb's pivot (see `run`).

use crate::lint::{beats, grade, perp, runs, Ctx, F};
use crate::math::V3;

/// Load-transfer time excluded at each end of a loaded run when measuring its slide, s.
const SLIP_GUARD_S: f64 = 0.04;
/// Window of the loaded slide, s: about one walking stance (0.6 s at 1.3 m/s).
const SLIP_WINDOW_S: f64 = 0.5;
use crate::types::{Finding, Severity};

pub fn run(ctx: &Ctx) -> Vec<Finding> {
    let th = &ctx.th;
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
                    sum += perp(tr.contact_vel[s][p], ctx.up).length();
                    count += 1;
                }
            }
        }
    }
    let mean_speed = if count > 0 { sum / count as f64 } else { 0.0 };
    let mean_mm = mean_speed / 30.0 * 1000.0;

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
    // Imported motion: planted spans need v ≤ 0.1 m/s, so a foot that skates while bearing
    // load is never "planted" and its slide would go unseen. Over every loaded run of a
    // limb (minus `SLIP_GUARD_S` at each end, where load moves on or off), the limb's pivot
    // is its slowest point in the support band; the slide is the net tangential displacement
    // of the pivot (its velocity integrated as a vector, so capture jitter averages out
    // while a skate accumulates). A rolling foot pivots about a point that stays put.
    let mut slides: Vec<Drift> = Vec::new();
    if ctx.imported {
        let nf = ctx.clip.frames.len();
        let guard = (SLIP_GUARD_S * ctx.clip.fps).ceil() as usize;
        for g in 0..ctx.groups.len() {
            let in_group = |f: usize| -> Vec<usize> {
                ctx.contacts
                    .support_at(f)
                    .iter()
                    .filter(|x| ctx.group_of[x.0] == g)
                    .map(|x| x.0)
                    .collect()
            };
            let loaded: Vec<bool> = (0..nf).map(|f| !in_group(f).is_empty()).collect();
            for (a, b) in runs(&loaded) {
                if b < a + 2 * guard + 1 {
                    continue;
                }
                let (fa, fb) = (a + guard, b - guard);
                // Cumulative pivot displacement; the slide is its largest change over any
                // `SLIP_WINDOW_S` (a long stand may shuffle slowly; a skate is fast).
                let mut path = vec![V3::ZERO];
                for s in tr.sample(fa)..tr.sample(fb) {
                    let v = in_group(ctx.frame_of(s))
                        .iter()
                        .map(|&p| perp(tr.contact_vel[s][p], ctx.up))
                        .min_by(|x, y| x.length().total_cmp(&y.length()))
                        .unwrap_or(V3::ZERO);
                    let last = path[path.len() - 1];
                    path.push(last + v * tr.dt);
                }
                let w = ((SLIP_WINDOW_S / tr.dt).round() as usize).clamp(1, path.len() - 1);
                let d = (0..path.len() - w)
                    .map(|i| (path[i + w] - path[i]).length())
                    .fold(0.0, f64::max);
                slides.push(Drift {
                    group: g,
                    f0: fa,
                    f1: fb,
                    d,
                });
            }
        }
    }
    // Loaded slides are graded one step coarser than planted drift: the pivot is a
    // discrete sole point, so rolling between points reads up to ~3.4 cm on the controls.
    let (slide_pass, slide_warn) = (th.drift_warn, 2.0 * th.drift_warn);
    let mut worst_slide: Option<&Drift> = None;
    for sl in &slides {
        if worst_slide.is_none_or(|w| beats(sl.d, w.d)) {
            worst_slide = Some(sl);
        }
    }
    if let Some(sl) = worst_slide {
        let sev = grade(sl.d, slide_pass, slide_warn);
        let name = &ctx.groups[sl.group].name;
        out.push(
            F::new("M1_SLIDE", sev, name)
                .frames(ctx.span(sl.f0, sl.f1))
                .val(
                    sl.d * 100.0,
                    if sev == Severity::Fail {
                        slide_warn * 100.0
                    } else {
                        slide_pass * 100.0
                    },
                    "cm",
                )
                .msg(format!(
                    "loaded {name} pivot slides {:.1} cm within {:.1} s",
                    sl.d * 100.0,
                    SLIP_WINDOW_S
                ))
                .fix(format!("pin the {name} while it bears weight (foot IK)"))
                .how(ctx.geo_how())
                .done(),
        );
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
