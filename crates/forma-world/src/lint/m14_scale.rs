//! M14 world / scale consistency (R3 §4, §1.2.2).
//!
//! * Gait vs gravity: Froude number `Fr = v²/(|g|·L)` of the actual horizontal COM speed
//!   over each walking span, L = `Character::leg_length`. Walking above the walk–run
//!   transition `Fr_tr(g)` (Kram, Domingo & Ferris 1997, interpolated in g) is a WARN;
//!   walking at `Fr > 1` is impossible for an inverted pendulum and FAILs.
//!   Walking spans are declared `Walk` phases; a clip without phases whose contact never
//!   breaks and whose COM travels at `Fr ≥ 0.02` is treated as one walking span (estimated).
//! * Units sanity: standing height within [0.5, 2.5] m PASS; outside [0.1, 10] m FAIL.

use crate::lint::dynamics::Dynamics;
use crate::lint::{perp, Ctx, F};
use crate::math::G_EARTH;
use crate::skeleton::PhaseKind;
use crate::types::{Finding, Provenance, Severity};

/// Kram et al. 1997 walk–run transition: (g / g_Earth, Fr_tr). R3 §1.2.2.
const KRAM: [(f64, f64); 7] = [
    (0.1, 1.13),
    (0.2, 0.83),
    (0.4, 0.56),
    (0.5, 0.56),
    (0.6, 0.53),
    (0.8, 0.49),
    (1.0, 0.45),
];

/// Walk–run transition Froude number for gravity magnitude `g`, interpolated in the Kram
/// table and clamped at its ends.
pub fn froude_transition(g: f64) -> f64 {
    let r = g / G_EARTH;
    if r <= KRAM[0].0 {
        return KRAM[0].1;
    }
    for w in KRAM.windows(2) {
        let ((a, fa), (b, fb)) = (w[0], w[1]);
        if r <= b {
            return fa + (fb - fa) * (r - a) / (b - a);
        }
    }
    KRAM[KRAM.len() - 1].1
}

pub fn run(ctx: &Ctx, dy: &Dynamics) -> Vec<Finding> {
    let th = &ctx.th;
    let mut out = Vec::new();
    let h = ctx.ch.height;
    let hsev = if h >= th.height_warn.0 && h <= th.height_warn.1 {
        Severity::Pass
    } else if h >= th.height_fail.0 && h <= th.height_fail.1 {
        Severity::Warn
    } else {
        Severity::Fail
    };
    out.push(
        F::new("M14_HEIGHT", hsev, &ctx.ch.name)
            .val(h, th.height_warn.1, "m")
            .msg(format!(
                "character height {h:.2} m (sane {:.1}-{:.1} m)",
                th.height_warn.0, th.height_warn.1
            ))
            .fix("check the unit scale (metres) and the armature object scale")
            .how(ctx.ch.mass_how.clone())
            .done(),
    );

    let nf = ctx.clip.frames.len();
    let mut spans: Vec<(usize, usize, Provenance)> = ctx
        .clip
        .phases
        .iter()
        .filter(|p| p.kind == PhaseKind::Walk && p.f0 < p.f1 && p.f1 < nf)
        .map(|p| (p.f0, p.f1, Provenance::Exact))
        .collect();
    let leg = ctx.ch.leg_length;
    let g = ctx.gmag;
    if ctx.clip.phases.is_empty() && nf >= 2 && dy.samples.iter().all(|d| d.is_some()) {
        let v = speed(ctx, 0, nf - 1);
        if g > 0.0 && leg > 0.0 && v * v / (g * leg) >= 0.02 {
            spans.push((
                0,
                nf - 1,
                Provenance::Estimated {
                    reason: "WALK_INFERRED".into(),
                },
            ));
        }
    }
    if g <= 0.0 || leg <= 0.0 {
        return out;
    }
    let fr_tr = froude_transition(g);
    for (f0, f1, how) in spans {
        let v = speed(ctx, f0, f1);
        let fr = v * v / (g * leg);
        let sev = if fr > th.froude_fail {
            Severity::Fail
        } else if fr > fr_tr {
            Severity::Warn
        } else {
            Severity::Pass
        };
        let vmax = (fr_tr * g * leg).sqrt();
        let limit = if sev == Severity::Fail {
            th.froude_fail
        } else {
            fr_tr
        };
        out.push(
            F::new("M14_FROUDE", sev, &ctx.ch.name)
                .frames(ctx.span(f0, f1))
                .val(fr, limit, "Fr")
                .msg(format!(
                    "walking {v:.2} m/s is Fr {fr:.2} at g={g:.2} (walk-run Fr {fr_tr:.2})"
                ))
                .fix(format!(
                    "walk at <= {vmax:.2} m/s here, or switch to a run/lope"
                ))
                .how(how)
                .done(),
        );
    }
    out
}

/// Mean horizontal COM speed between two clip frames, m/s.
fn speed(ctx: &Ctx, f0: usize, f1: usize) -> f64 {
    let tr = &ctx.track;
    let d = perp(tr.com[tr.sample(f1)] - tr.com[tr.sample(f0)], ctx.up).length();
    let t = (f1 - f0) as f64 / ctx.clip.fps;
    if t > 0.0 {
        d / t
    } else {
        0.0
    }
}
