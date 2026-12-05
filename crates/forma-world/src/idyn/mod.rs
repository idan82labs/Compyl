//! Articulated rigid-body inverse dynamics (fidelity level L2, `docs/world/PLAN.md` §9).
//!
//! The motion lint judges a clip *centroidally* (whole-body momentum against contact
//! forces). This module goes one level down: a floating-base articulated model of the
//! character ([`Model`]), recursive Newton–Euler inverse dynamics ([`rnea`]), contact-force
//! distribution consistent with the lint ([`analysis`]), joint-torque limits ([`limits`],
//! lint metric M10), labels for synthetic data ([`labels`]), and a MuJoCo export ([`mjcf`])
//! that the independent referee in `bench/world/dynamics/` uses to verify every number.
//!
//! Entry points: [`Model::build`], [`analyze`], [`labels::labels`], [`mjcf::export`].
//!
//! Provenance: everything here is `Estimated` — segment inertias come from a table
//! (`DELEVA_GYRATION`/`CYLINDER_SEGMENT`), velocities and accelerations from finite
//! differences of the lint's resampled track (`FD_CUBIC` or `FD_SG9`), and contact forces
//! from a minimum-norm distribution (`MIN_NORM_FORCES`) whose split between simultaneous
//! contacts is not unique.

pub mod analysis;
pub mod labels;
pub mod limits;
pub mod mjcf;
pub mod model;
pub mod npy;
pub mod rnea;
pub mod state;

pub use analysis::{ContactForce, Env, Sample};
pub use labels::{labels, Labels};
pub use limits::{HumanStrength, LimitSource, TorqueLimit};
pub use model::{InertiaModel, JointType, Model, ModelOptions};
pub use rnea::{fk, forward, mass_matrix, rnea, ExtForce};
pub use state::States;

use crate::lint::contacts::Contacts;
use crate::lint::kin::KinPath;
use crate::lint::{Ctx, LintOptions, SourceMode, Thresholds};
use crate::math::Pose;
use crate::skeleton::{Character, MotionClip};
use crate::types::{Provenance, World};
use crate::{Result, WorldError};

/// Options for [`analyze`] and [`labels::labels`].
#[derive(Clone, Debug, Default)]
pub struct IdynOptions {
    /// The lint's thresholds (internal rate, contact labelling, friction pyramid).
    pub thresholds: Thresholds,
    /// Planned or imported differentiation path, decided as the lint does.
    pub source: SourceMode,
    pub inertia: InertiaModel,
}

/// Inverse dynamics of a whole clip on the lint's internal track.
#[derive(Clone, Debug)]
pub struct ClipDynamics {
    pub model: Model,
    pub states: States,
    pub samples: Vec<Sample>,
    pub contacts: Contacts,
    /// Contact-point names in skeleton order (`<joint>:<kind>#<i>`).
    pub contact_names: Vec<String>,
    /// Body weight m·|g| with the model's mass, N.
    pub bw: f64,
    /// Moment normaliser (standing COM height), m.
    pub h_com: f64,
    /// Provenance of torques and forces.
    pub how: Provenance,
    pub notes: Vec<String>,
}

/// Validate a clip against a character (same checks as the lint's `LINT_INPUT`).
pub fn check_input(ch: &Character, clip: &MotionClip) -> Result<()> {
    let nj = ch.skeleton.joints.len();
    if nj == 0 {
        return Err(WorldError::Invalid("character has no joints".into()));
    }
    if !(clip.fps.is_finite() && clip.fps > 0.0) {
        return Err(WorldError::Invalid(format!(
            "clip fps {} is not positive",
            clip.fps
        )));
    }
    if clip.frames.is_empty() {
        return Err(WorldError::Invalid("clip has no frames".into()));
    }
    if let Some((i, _)) = clip
        .frames
        .iter()
        .enumerate()
        .find(|(_, f)| f.rot.len() != nj || f.loc.len() != nj)
    {
        return Err(WorldError::Invalid(format!(
            "frame {i} does not have {nj} rot/loc entries"
        )));
    }
    Ok(())
}

/// Kinematic path as the lint decides it.
pub fn kin_path(clip: &MotionClip, source: SourceMode) -> KinPath {
    let imported = match source {
        SourceMode::Planned => false,
        SourceMode::Imported => true,
        SourceMode::Auto => clip.contacts.is_empty() && clip.phases.is_empty(),
    };
    if imported {
        KinPath::Imported
    } else {
        KinPath::Planned
    }
}

/// Standing COM height above the lowest contact point at rest (the lint's moment
/// normaliser), m.
pub fn standing_com_height(ch: &Character) -> f64 {
    let sk = &ch.skeleton;
    let rest = sk.fk(&sk.rest_frame(Pose::IDENTITY));
    let c = sk.com(&rest);
    let sole = sk
        .contact_positions(&rest)
        .iter()
        .map(|p| p.z)
        .fold(f64::INFINITY, f64::min);
    let sole = if sole.is_finite() { sole } else { 0.0 };
    (c.z - sole).max(0.1 * ch.height.max(0.1))
}

/// Largest pose-bone translation of a kept non-base body over the clip (ignored by the
/// ball-joint model), m.
pub fn loc_ignored(model: &Model, clip: &MotionClip) -> f64 {
    let mut worst: f64 = 0.0;
    for b in &model.bodies[1..] {
        for f in &clip.frames {
            if let Some(l) = f.loc.get(b.joint) {
                worst = worst.max(l.length());
            }
        }
    }
    worst
}

/// Contact-point names, `<joint>:<kind>#<index>`.
pub fn contact_names(ch: &Character) -> Vec<String> {
    let sk = &ch.skeleton;
    sk.contacts
        .iter()
        .enumerate()
        .map(|(i, c)| {
            let j = sk.joints.get(c.joint).map_or("?", |j| j.name.as_str());
            format!("{j}:{:?}#{i}", c.kind).to_lowercase()
        })
        .collect()
}

/// Provenance of the dynamics of a clip.
pub fn dyn_how(model: &Model, path: KinPath, auto_contacts: bool) -> Provenance {
    let mut r = String::from("RNEA");
    if let Provenance::Estimated { reason } = model.inertia_how() {
        if !reason.is_empty() {
            r.push('+');
            r.push_str(&reason);
        }
    }
    r.push_str(match path {
        KinPath::Planned => "+FD_CUBIC",
        KinPath::Imported => "+FD_SG9",
    });
    r.push_str("+MIN_NORM_FORCES");
    if auto_contacts {
        r.push_str("+AUTO_CONTACTS");
    }
    Provenance::Estimated { reason: r }
}

/// Full inverse dynamics of `clip` performed by `ch` in `world`.
pub fn analyze(
    world: &World,
    ch: &Character,
    clip: &MotionClip,
    opts: &IdynOptions,
) -> Result<ClipDynamics> {
    check_input(ch, clip)?;
    let mut mo = ModelOptions::new(world.rules.gravity);
    mo.inertia = opts.inertia;
    let model = Model::build(ch, &mo)?;
    // Track, contact labels and support exactly as the lint builds them (lint 2: low-pass,
    // per-limb load-bearing support, whole-sole support on imported motion).
    let lopts = LintOptions {
        thresholds: opts.thresholds.clone(),
        source: opts.source,
        ..LintOptions::default()
    };
    let ctx = Ctx::new(world, ch, clip, &lopts);
    let path = kin_path(clip, opts.source);
    let limbs: Vec<Vec<usize>> = ctx.groups.iter().map(|g| g.points.clone()).collect();
    let h_com = standing_com_height(ch);
    let loc = loc_ignored(&model, clip);
    let states = state::from_track(&model, &ctx.track, loc);
    let env = Env {
        model: &model,
        world,
        ch,
        scene: &ctx.scene,
        contacts: &ctx.contacts,
        th: &ctx.th,
        k: ctx.track.k,
        h_com,
        limbs: ctx.imported.then_some(limbs.as_slice()),
    };
    let samples = analysis::run(&env, &states);
    let bw = env.bw();
    let mut notes = model.notes.clone();
    if loc > 1e-9 {
        notes.push(format!("LOC_IGNORED:{loc:.4}m"));
    }
    let contacts = ctx.contacts;
    let how = dyn_how(&model, path, contacts.auto);
    Ok(ClipDynamics {
        contact_names: contact_names(ch),
        model,
        states,
        samples,
        contacts,
        bw,
        h_com,
        how,
        notes,
    })
}
