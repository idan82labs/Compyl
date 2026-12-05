//! Dynamic oracle: "is this scene stable?" answered by simulation.
//!
//! `stable()` combines one nominal settle run (`accurate` profile, unperturbed) with a seeded
//! ensemble (`fast` profile, 64 perturbed rollouts, R4 §6 spreads) and reports, per dynamic
//! body, the majority outcome with its count and Wilson 95 % interval, e.g.
//! `vase topples in 64/64 seeds (95% CI 0.94-1.00) [simulated]`. Silent when every body rests
//! in every rollout. Bodies whose rollouts disagree get `SIM_CHAOTIC` (near a threshold:
//! never trust a single rollout for them).
//!
//! Uses only `crate::sim` paths so it can be mounted both as `oracle::dynamic` and (until the
//! oracle module tree exists) as `sim::dynamic`.

use crate::sim::ensemble::{ensemble, EnsembleOptions, EnsembleReport};
use crate::sim::queries::{clip, settle, SettleOptions, SettleReport, Verdict};
use crate::types::{Finding, Provenance, Report, Severity, World};
use crate::Result;

#[derive(Clone, Debug)]
pub struct StableOptions {
    /// Nominal run (default `accurate`, 10 s cap).
    pub settle: SettleOptions,
    /// Ensemble (default 64 rollouts, `fast`, 5 s cap). Its seed is the world seed unless set.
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
}

/// Stability report with default options; a run error becomes a single `SIM_ERROR` finding.
pub fn stable(world: &World) -> Report {
    match stable_with(world, &StableOptions::for_world(world)) {
        Ok(r) => r.report,
        Err(e) => Report {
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
                how: Provenance::Estimated {
                    reason: "SIM_ERROR".into(),
                },
            }],
        },
    }
}

pub fn stable_with(world: &World, opts: &StableOptions) -> Result<StableReport> {
    let nominal = settle(world, &opts.settle)?;
    let ens = ensemble(world, &opts.ensemble)?;
    let how = ens.how.clone();
    let mut findings = Vec::new();
    for b in &ens.bodies {
        let n = ens.n;
        let maj = b.majority;
        let nom = nominal.body(&b.name);
        let nominal_note = match nom {
            Some(nb) if nb.verdict != maj => format!(" (nominal: {})", nb.verdict.tag()),
            _ => String::new(),
        };
        let frames = nom.filter(|nb| nb.verdict == maj).and_then(|nb| {
            match (nb.onset_frame, nb.end_frame) {
                (Some(a), Some(e)) => Some((a.min(e), a.max(e))),
                (Some(a), None) | (None, Some(a)) => Some((a, a)),
                _ => None,
            }
        });
        if let Some(code) = maj.code() {
            let k = b.count(maj);
            let (lo, hi) = b.ci[maj.index()];
            findings.push(Finding {
                code: code.into(),
                severity: maj.severity(),
                subject: b.name.clone(),
                frames,
                value: b.prob(maj),
                limit: 0.0,
                unit: "p",
                message: clip(format!(
                    "{} {} in {k}/{n} seeds (95% CI {lo:.2}-{hi:.2}){nominal_note} [simulated]",
                    b.name,
                    maj.tag()
                )),
                fix: Some(fix_for(maj).into()),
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
        } else if maj == Verdict::Rests {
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
