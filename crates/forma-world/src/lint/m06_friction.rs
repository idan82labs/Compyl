//! M6 contact-wrench / friction feasibility (R3 §4, §5.3).
//!
//! Every contact sample is classified exactly (does the NNLS reach the unlimited-friction
//! residual with 0.8·μ, with μ?); the required friction is the smallest friction, all
//! surfaces scaled together, that reaches it on the force rows (see `dynamics`). This isolates friction from
//! moment infeasibility (M5/M7). The value is reported on the limiting (lowest-μ) surface.

use crate::lint::dynamics::Dynamics;
use crate::lint::{arg_max, runs, Ctx, F};
use crate::types::{Finding, Severity};

pub fn run(ctx: &Ctx, dy: &Dynamics) -> Vec<Finding> {
    let th = &ctx.th;
    let n = dy.samples.len();
    let sev = dy
        .samples
        .iter()
        .flatten()
        .filter(|d| d.mu_req.is_some())
        .map(|d| d.mu_class)
        .max();
    let Some(sev) = sev else {
        return Vec::new();
    };
    let ratio = |d: &crate::lint::dynamics::DynSample| -> Option<f64> {
        d.mu_req.map(|m| {
            if d.mu_avail > 0.0 {
                m / d.mu_avail
            } else if m > 1e-9 {
                f64::INFINITY
            } else {
                0.0
            }
        })
    };
    let Some((sw, rw)) = arg_max(
        dy.samples
            .iter()
            .flatten()
            .filter(|d| d.mu_class == sev)
            .filter_map(|d| ratio(d).map(|r| (d.s, r))),
    ) else {
        return Vec::new();
    };
    let Some(d) = dy.samples[sw].as_ref() else {
        return Vec::new();
    };
    let mu_req = rw * d.mu_avail;
    let surface = d.mu_body.map_or_else(
        || "(no surface)".to_string(),
        |b| ctx.world.bodies[b].name.clone(),
    );
    let over: Vec<bool> = (0..n)
        .map(|s| {
            dy.samples[s]
                .as_ref()
                .is_some_and(|d| d.mu_class != Severity::Pass)
        })
        .collect();
    let (s0, s1) = runs(&over)
        .into_iter()
        .find(|(a, b)| *a <= sw && sw <= *b)
        .unwrap_or((sw, sw));
    let msg = match sev {
        Severity::Pass => format!("needs mu {mu_req:.2}, '{surface}' has {:.2}", d.mu_avail),
        _ => format!(
            "needs mu {mu_req:.2}, '{surface}' has {:.2}: feet would slip",
            d.mu_avail
        ),
    };
    let limit = if sev == Severity::Pass {
        th.friction_pass_frac * d.mu_avail
    } else {
        d.mu_avail
    };
    vec![F::new("M6_FRICTION", sev, &surface)
        .frames(ctx.sample_span(s0, s1))
        .val(mu_req, limit, "mu")
        .msg(msg)
        .fix("shorten steps / soften accelerations, or change the surface")
        .how(ctx.dyn_how())
        .done()]
}
