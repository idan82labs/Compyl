//! Track B: rigid-body simulation on Rapier (`rapier3d-f64 =0.36.1`, enhanced determinism).
//!
//! * [`engine`]: Rapier state from a [`crate::types::World`], solver profiles ([`SimProfile`]).
//! * [`forces`]: world rules as forces (quadratic drag, wind) and custom force fields.
//! * [`run`]: [`simulate`] one rollout into a [`crate::types::Trajectory`].
//! * [`queries`]: [`settle`], [`drop`], [`predict`] and verdicts with findings.
//! * [`ensemble`]: seeded perturbed rollouts with Wilson intervals.
//! * [`dynamic`]: the dynamic oracle `stable()` (lives in `src/oracle/dynamic.rs`).
//! * [`trace`]: CSV export.
//!
//! Every result is labelled `Provenance::Simulated { seed, dt }`; settings and thresholds are
//! documented on the items that use them, with their sources in
//! `docs/world/research/R4_physics_engine.md` and `R2_llm_3d_prior_art.md`.

pub mod engine;
pub mod ensemble;
pub mod forces;
pub mod mass;
pub mod queries;
pub mod run;
pub mod trace;

// The oracle module tree is owned by another track; until it declares `pub mod dynamic;`
// the file is compiled here so the dynamic oracle is reachable.
#[path = "../oracle/dynamic.rs"]
pub mod dynamic;

pub use engine::{BuildOptions, CapsuleSpec, Engine, SimProfile, ENGINE};
pub use ensemble::{ensemble, wilson, BodyOutcome, EnsembleOptions, EnsembleReport, Perturbation};
pub use forces::{BodyView, FnField, ForceField, Wrench};
pub use queries::{
    drop, predict, settle, BodySettle, DropReport, PredictedEvent, PredictedKind, SettleOptions,
    SettleReport, SettleThresholds, Verdict,
};
pub use run::{simulate, CapsuleTrack, CharacterCapsule, InitialVelocity, SimOptions};
