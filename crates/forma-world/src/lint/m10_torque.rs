//! M10 joint torques (R3 §4 M10, §3.3, §5.4): articulated inverse dynamics
//! ([`crate::idyn`]) with the lint's own track, contacts and friction, joint moments
//! projected on anatomical axes, against strength limits scaled by body mass × height.
//! WARN above 80 % of a limit, FAIL above 120 % (the limits are crude, R3 §3.3).
//!
//! Off by default (`LintOptions::m10 = None`): the limits are rough and the clips the
//! planner makes today have not been calibrated against them.
//!
//! Fix hint: the peak moment is split into a static part (same pose, contacts and gravity,
//! zero velocity and acceleration) and a dynamic remainder. Slowing a motion by a factor `s`
//! scales the dynamic part by `1/s²`, so the smallest `s` that brings the peak under 80 % is
//! `s = sqrt(τ_dyn / (0.8·limit − τ_static))`; the hint gives the extra time over the
//! movement holding the peak: the clip's phase when it declares phases, otherwise the run
//! where the moment stays above half its peak. When the static part alone exceeds 80 %,
//! slowing cannot help and the hint says so.

use std::sync::Arc;

use crate::idyn::analysis::Env;
use crate::idyn::limits::{HumanStrength, LimitSource};
use crate::idyn::model::{InertiaModel, Model, ModelOptions};
use crate::idyn::{dyn_how, loc_ignored, rnea, state};
use crate::lint::{grade, runs, Ctx, F};
use crate::types::{Finding, Provenance, Severity};

/// Options of M10.
#[derive(Clone, Debug)]
pub struct M10Options {
    pub limits: Arc<dyn LimitSource>,
    pub inertia: InertiaModel,
    /// PASS / WARN fractions of a limit (R3 §3.3: 0.8 and 1.2).
    pub warn_frac: f64,
    pub fail_frac: f64,
}

impl Default for M10Options {
    fn default() -> Self {
        Self {
            limits: Arc::new(HumanStrength::default()),
            inertia: InertiaModel::DeLeva,
            warn_frac: 0.8,
            fail_frac: 1.2,
        }
    }
}

pub fn run(ctx: &Ctx, opts: &M10Options) -> Vec<Finding> {
    let mut mo = ModelOptions::new(ctx.g);
    mo.inertia = opts.inertia;
    let model = match Model::build(ctx.ch, &mo) {
        Ok(m) => m,
        Err(e) => {
            return vec![F::new("LINT_M10", Severity::Pass, &ctx.ch.name)
                .msg(format!("M10 not evaluated: {e}"))
                .how(Provenance::Exact)
                .done()];
        }
    };
    let states = state::from_track(&model, &ctx.track, loc_ignored(&model, ctx.clip));
    let limbs: Vec<Vec<usize>> = ctx.groups.iter().map(|g| g.points.clone()).collect();
    let env = Env {
        model: &model,
        world: ctx.world,
        ch: ctx.ch,
        scene: &ctx.scene,
        contacts: &ctx.contacts,
        th: &ctx.th,
        k: ctx.track.k,
        h_com: ctx.h_com,
        limbs: ctx.imported.then_some(limbs.as_slice()),
    };
    let lims = opts
        .limits
        .limits(&model, ctx.ch.skeleton.total_mass(), ctx.ch.height);
    if lims.is_empty() {
        return vec![F::new("LINT_M10", Severity::Pass, &ctx.ch.name)
            .msg("M10 not evaluated: no torque limits for this rig's roles")
            .how(Provenance::Exact)
            .done()];
    }
    let n = states.len();
    let mut comp = vec![vec![0.0; n]; lims.len()];
    for (s, ((q, v), a)) in states
        .q
        .iter()
        .zip(&states.v)
        .zip(&states.a)
        .enumerate()
        .take(n)
    {
        let smp = env.sample(s, q, v, a);
        let poses = rnea::fk(&model, q);
        for (c, l) in comp.iter_mut().zip(&lims) {
            c[s] = l.component(&model, &smp.tau, &poses);
        }
    }
    let base = dyn_how(&model, states.path, ctx.contacts.auto);
    let how = |extra: &Provenance| {
        let mut r = match &base {
            Provenance::Estimated { reason } => reason.clone(),
            _ => String::new(),
        };
        if let Provenance::Estimated { reason } = extra {
            r.push('+');
            r.push_str(reason);
        }
        Provenance::Estimated { reason: r }
    };

    let mut out = Vec::new();
    let mut best: Option<(f64, usize, usize)> = None;
    for (i, l) in lims.iter().enumerate() {
        let usage: Vec<f64> = comp[i].iter().map(|&v| l.usage(v)).collect();
        // Peak per direction.
        for positive in [true, false] {
            let side = |s: usize| (comp[i][s] >= 0.0) == positive;
            let Some((sp, up)) = (0..n).filter(|&s| side(s)).map(|s| (s, usage[s])).fold(
                None,
                |acc: Option<(usize, f64)>, x| match acc {
                    Some(a) if a.1 >= x.1 => Some(a),
                    _ => Some(x),
                },
            ) else {
                continue;
            };
            if best.is_none_or(|b| up > b.0 + 1e-12) {
                best = Some((up, i, sp));
            }
            let sev = grade(up, opts.warn_frac, opts.fail_frac);
            if sev == Severity::Pass {
                continue;
            }
            let flags: Vec<bool> = (0..n)
                .map(|s| side(s) && usage[s] > opts.warn_frac)
                .collect();
            let (s0, s1) = runs(&flags)
                .into_iter()
                .find(|&(a, b)| a <= sp && sp <= b)
                .unwrap_or((sp, sp));
            let (name, lim) = if positive {
                (&l.pos_name, l.pos_limit)
            } else {
                (&l.neg_name, l.neg_limit)
            };
            let value = comp[i][sp].abs();
            let msg = format!(
                "{} {name} {:.0} N·m = {:.0}% of {:.0} N·m",
                l.joint,
                value,
                100.0 * up,
                lim
            );
            // Static part at the peak.
            let zero = vec![0.0; model.nv];
            let st = env.sample(sp, &states.q[sp], &zero, &zero);
            let poses = rnea::fk(&model, &states.q[sp]);
            let c_static = l.component(&model, &st.tau, &poses);
            let sgn = if positive { 1.0 } else { -1.0 };
            let target = opts.warn_frac * lim;
            let stat = sgn * c_static;
            let dynp = value - stat;
            let fix = if stat >= target {
                format!(
                    "the pose alone needs {:.0} N·m ({:.0}%): change the pose or add support; \
                     slowing will not help",
                    stat,
                    100.0 * stat / lim
                )
            } else if dynp > 0.0 {
                let s = (dynp / (target - stat)).sqrt().max(1.0);
                // The movement to slow: the run around the peak where this moment stays
                // above half its peak value.
                let half: Vec<bool> = (0..n)
                    .map(|t| side(t) && comp[i][t].abs() >= 0.5 * value)
                    .collect();
                let (m0, m1) = runs(&half)
                    .into_iter()
                    .find(|&(a, b)| a <= sp && sp <= b)
                    .unwrap_or((s0, s1));
                let mut dur = (m1 + 1 - m0) as f64 * ctx.track.dt;
                let mut fr = ctx.sample_span(m0, m1).unwrap_or((0, 0));
                // A planned clip names its movements: slow the whole phase holding the peak.
                let fp = ctx.frame_of(sp);
                if let Some(ph) = ctx.clip.phases.iter().find(|p| p.f0 <= fp && fp <= p.f1) {
                    dur = ctx.frames_to_s(ph.f1 + 1 - ph.f0);
                    fr = (ctx.host(ph.f0), ctx.host(ph.f1));
                }
                if s > 2.0 {
                    format!(
                        "mostly static ({:.0}% of the limit in this pose): change the pose or \
                         add support; slowing alone needs x{s:.1}",
                        100.0 * stat / lim
                    )
                } else {
                    format!(
                        "slow f{}-f{} by x{:.2} (+{:.2} s): dynamic part {:.0} N·m, static {:.0} \
                         N·m",
                        fr.0,
                        fr.1,
                        s,
                        (s - 1.0) * dur.max(1.0 / ctx.clip.fps),
                        dynp,
                        stat
                    )
                }
            } else {
                "reduce the load on this joint".to_string()
            };
            out.push(
                F::new("M10_TORQUE", sev, &l.joint)
                    .frames(ctx.sample_span(s0, s1))
                    .val(value, lim, "N*m")
                    .msg(msg)
                    .fix(fix)
                    .how(how(&l.how))
                    .done(),
            );
        }
    }
    if out.is_empty() {
        if let Some((up, i, sp)) = best {
            let l = &lims[i];
            let positive = comp[i][sp] >= 0.0;
            let (name, lim) = if positive {
                (&l.pos_name, l.pos_limit)
            } else {
                (&l.neg_name, l.neg_limit)
            };
            out.push(
                F::new("M10_TORQUE", Severity::Pass, &l.joint)
                    .frames(ctx.sample_span(sp, sp))
                    .val(comp[i][sp].abs(), lim, "N*m")
                    .msg(format!(
                        "peak {:.0}% of limit: {} {name} {:.0} N·m ({} directions judged)",
                        100.0 * up,
                        l.joint,
                        comp[i][sp].abs(),
                        lims.iter()
                            .map(|l| {
                                usize::from(l.pos_limit.is_finite())
                                    + usize::from(l.neg_limit.is_finite())
                            })
                            .sum::<usize>()
                    ))
                    .how(how(&l.how))
                    .done(),
            );
        }
    }
    out
}
