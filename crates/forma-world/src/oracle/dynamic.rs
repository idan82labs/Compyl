//! Dynamic oracle: "is this scene stable?" answered by simulation.
//!
//! `stable()` combines one nominal settle run (`accurate` profile, unperturbed) with a seeded
//! ensemble (`stiff-stack` profile, 64 perturbed rollouts, R4 §6 spreads) and reports, per
//! dynamic body that fails to rest, its outcome with its count and Wilson 95 % interval, e.g.
//! `vase topples in 64/64 seeds (95% CI 0.94-1.00) [simulated]`. Bodies whose rollouts
//! disagree get `SIM_CHAOTIC` (near a threshold: never trust a single rollout for them).
//!
//! # Decision rule
//!
//! A body is reported unstable when it fails to rest in more than half of the rollouts, or
//! when a failure outcome is its most frequent one. The reported outcome is its most
//! frequent failure (ties as for the ensemble majority). Counting `rests` against each
//! failure mode separately would split the vote: a body that slides in 4, topples in 19 and
//! falls in 14 of 64 rollouts (fails in 37) rests in only 25, yet `rests` is the single
//! most frequent verdict.
//!
//! # Provenance
//!
//! [`stable`] keeps its original contract (a [`Report`], silent when every body rests in
//! every rollout), so a "stable" answer is an empty report with no provenance. Use
//! [`stable_answer`] (or [`StableReport::answer`]) for an [`Answer`] whose `how` is
//! `Simulated { seed, dt }` of the ensemble whether or not there are findings, or
//! `Estimated { SIM_ERROR }` when the simulation could not run.
//!
//! Uses only `crate::sim` paths; also re-exported as `sim::dynamic`.

use super::Answer;
use crate::sim::ensemble::{ensemble, BodyOutcome, EnsembleOptions, EnsembleReport};
use crate::sim::queries::{clip, settle, SettleOptions, SettleReport, Verdict};
use crate::types::{Finding, Provenance, Report, Severity, World};
use crate::Result;

#[derive(Clone, Debug)]
pub struct StableOptions {
    /// Nominal run (default `accurate`, 10 s cap).
    pub settle: SettleOptions,
    /// Ensemble (default 64 rollouts, `stiff-stack`, 5 s cap). Its seed is the world seed
    /// unless set.
    pub ensemble: EnsembleOptions,
}

impl StableOptions {
    pub fn for_world(world: &World) -> Self {
        let mut s = Self {
            settle: SettleOptions::default(),
            ensemble: EnsembleOptions::default(),
        };
        s.settle.seed = world.rules.seed;
        s.ensemble.seed = world.rules.seed;
        s
    }
}

#[derive(Clone, Debug)]
pub struct StableReport {
    pub nominal: SettleReport,
    pub ensemble: EnsembleReport,
    pub report: Report,
    /// Provenance of the answer (the ensemble's `Simulated { seed, dt }`).
    pub how: Provenance,
}

impl StableReport {
    /// The report with its provenance (present also when the report is silent).
    pub fn answer(&self) -> Answer<Report> {
        Answer {
            value: self.report.clone(),
            how: self.how.clone(),
        }
    }
}

/// Stability report with default options; a run error becomes a single `SIM_ERROR` finding.
/// Silent (no provenance) when stable: see [`stable_answer`].
pub fn stable(world: &World) -> Report {
    stable_answer(world).value
}

/// [`stable`] with the answer's provenance: `Simulated { seed, dt }` of the ensemble, or
/// `Estimated { SIM_ERROR }` when the simulation could not run.
pub fn stable_answer(world: &World) -> Answer<Report> {
    match stable_with(world, &StableOptions::for_world(world)) {
        Ok(r) => r.answer(),
        Err(e) => {
            let how = Provenance::Estimated {
                reason: "SIM_ERROR".into(),
            };
            Answer {
                value: Report {
                    findings: vec![Finding {
                        code: "SIM_ERROR".into(),
                        severity: Severity::Fail,
                        subject: String::new(),
                        frames: None,
                        value: 0.0,
                        limit: 0.0,
                        unit: "",
                        message: clip(format!("simulation could not run: {e}")),
                        fix: None,
                        how: how.clone(),
                    }],
                },
                how,
            }
        }
    }
}

/// The failure outcome to report for a body, if it is unstable (see module docs).
pub fn failure_verdict(b: &BodyOutcome, n: usize) -> Option<Verdict> {
    let rests = b.count(Verdict::Rests);
    if b.majority != Verdict::Rests {
        return Some(b.majority);
    }
    if 2 * rests >= n {
        return None;
    }
    // Most frequent failure, ties broken as in `BodyOutcome::majority` (later in
    // `Verdict::ALL` wins).
    let mut best: Option<Verdict> = None;
    for v in Verdict::ALL
        .iter()
        .copied()
        .filter(|v| *v != Verdict::Rests)
    {
        if b.count(v) > 0 && best.is_none_or(|x| b.count(v) >= b.count(x)) {
            best = Some(v);
        }
    }
    best
}

pub fn stable_with(world: &World, opts: &StableOptions) -> Result<StableReport> {
    let nominal = settle(world, &opts.settle)?;
    let ens = ensemble(world, &opts.ensemble)?;
    let how = ens.how.clone();
    let mut findings = Vec::new();
    for b in &ens.bodies {
        let n = ens.n;
        let fail = failure_verdict(b, n);
        let shown = fail.unwrap_or(Verdict::Rests);
        let nom = nominal.body(&b.name);
        let nominal_note = match nom {
            Some(nb) if nb.verdict != shown => format!(" (nominal: {})", nb.verdict.tag()),
            _ => String::new(),
        };
        let frames = nom.filter(|nb| nb.verdict == shown).and_then(|nb| {
            match (nb.onset_frame, nb.end_frame) {
                (Some(a), Some(e)) => Some((a.min(e), a.max(e))),
                (Some(a), None) | (None, Some(a)) => Some((a, a)),
                _ => None,
            }
        });
        if let Some(v) = fail {
            let code = v.code().unwrap_or("SIM_UNSETTLED");
            let message = if v == b.majority {
                let k = b.count(v);
                let (lo, hi) = b.ci[v.index()];
                format!(
                    "{} {} in {k}/{n} seeds (95% CI {lo:.2}-{hi:.2}){nominal_note} [simulated]",
                    b.name,
                    v.tag()
                )
            } else {
                let k = n - b.count(Verdict::Rests);
                let (lo, hi) = crate::sim::ensemble::wilson(k, n);
                format!(
                    "{} fails to rest in {k}/{n} seeds (95% CI {lo:.2}-{hi:.2}), mostly {}{nominal_note} [simulated]",
                    b.name,
                    v.tag()
                )
            };
            let value = if v == b.majority {
                b.prob(v)
            } else {
                1.0 - b.prob(Verdict::Rests)
            };
            findings.push(Finding {
                code: code.into(),
                severity: v.severity(),
                subject: b.name.clone(),
                frames,
                value,
                limit: 0.0,
                unit: "p",
                message: clip(message),
                fix: Some(fix_for(v).into()),
                how: how.clone(),
            });
        }
        if b.mixed {
            let split: Vec<String> = Verdict::ALL
                .iter()
                .filter(|v| b.count(**v) > 0)
                .map(|v| format!("{} {}", v.tag(), b.count(*v)))
                .collect();
            findings.push(Finding {
                code: "SIM_CHAOTIC".into(),
                severity: Severity::Warn,
                subject: b.name.clone(),
                frames: None,
                value: b.sensitivity,
                limit: 0.0,
                unit: "p",
                message: clip(format!(
                    "{} outcome mixed over {n} seeds: {} [simulated]",
                    b.name,
                    split.join(", ")
                )),
                fix: Some(
                    "near a tipping/sliding threshold: add margin before relying on it".into(),
                ),
                how: how.clone(),
            });
        } else if fail.is_none() {
            if let Some(nb) = nom.filter(|nb| nb.verdict != Verdict::Rests) {
                // Nominal run disagrees with a unanimous ensemble: report it, do not hide it.
                findings.extend(
                    nominal
                        .findings
                        .iter()
                        .filter(|f| f.subject == nb.name)
                        .cloned(),
                );
            }
        }
    }
    findings.sort_by_key(|f| std::cmp::Reverse(f.severity));
    Ok(StableReport {
        nominal,
        ensemble: ens,
        report: Report { findings },
        how,
    })
}

fn fix_for(v: Verdict) -> &'static str {
    match v {
        Verdict::Falls => "move it fully onto a support or widen the support",
        Verdict::Topples => "lower its centre of mass, widen its base or level the surface",
        Verdict::Slides => "level the surface or use a higher-friction material",
        Verdict::StillMoving => "check for perpetual rolling or sliding; add support",
        Verdict::Rests => "",
    }
}
