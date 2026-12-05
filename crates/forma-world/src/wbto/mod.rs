//! Whole-body trajectory optimisation ("projection", fidelity level L2 by construction,
//! `docs/world/PLAN.md` §9–10, `docs/world/wbto.md`).
//!
//! [`project`] takes any kinematic clip with its contact schedule — a planner clip, recorded
//! motion, anything — and returns the nearest motion that satisfies full rigid-body dynamics
//! on the character's articulated model ([`crate::idyn`]): the six unactuated base rows
//! balance at every internal sample, every held contact point stays on its surface without
//! sliding, contact forces lie in friction cones with unilateral normals, joint torques stay
//! within their limits, and free contact points do not penetrate the scene. In flight there are
//! no forces, so the centre of mass is ballistic and the angular momentum is conserved by
//! construction.
//!
//! Formulation (inverse-dynamics transcription, after the fixed-contact-schedule whole-body
//! optimisations of R11 §1c/§4): decision variables are the clip's own key frames (base pose
//! and relative joint rotations, [`traj::Keys`]) and a 3-D force per held contact point per
//! internal sample. Torques are not variables: they are exactly `idyn::rnea` of the
//! interpolated states with those forces applied. Costs: posture, base and end-effector
//! tracking of the reference, normalised effort `Σ(τ/τ_scale)²`, joint accelerations, a force
//! regulariser that rises near the ends of contact spans. Constraints: augmented Lagrangian.
//! Solver: Levenberg–Marquardt on the sum of squares; forces are eliminated per sample and
//! the remaining key system is block-banded (a sample couples at most six neighbouring keys),
//! solved by banded Cholesky — the whole clip in one solve, warm-started from the reference.
//!
//! The internal samples are the lint's own (`k = ceil(120/fps)` per frame, Catmull–Rom /
//! slerp-pyramid interpolation, the lint's finite differences), so what is constrained is
//! exactly what `idyn::analyze`, the lint and the MuJoCo referee measure on the output clip.

pub mod band;
pub mod kin;
pub mod metrics;
pub mod problem;
pub mod solve;
pub mod traj;

use std::sync::Arc;

use crate::idyn::analysis::ContactForce;
use crate::idyn::limits::{HumanStrength, LimitSource};
use crate::idyn::model::{InertiaModel, Model};
use crate::lint::Thresholds;
use crate::skeleton::{Character, ContactPoint, ContactSpan, MotionClip};
use crate::types::{Finding, World};
use crate::Result;

pub use solve::project;

/// Options of [`project`]. Weights are per second of motion; constraint rows are normalised
/// (forces by body weight BW, moments by BW·h_com, torques by their limits, lengths in mm).
#[derive(Clone, Debug)]
pub struct Options {
    /// The lint's thresholds: internal rate, default friction, pyramid sides, friction PASS
    /// fraction.
    pub thresholds: Thresholds,
    /// Torque limits (humans: published strength; robots: their model).
    pub limits: Arc<dyn LimitSource>,
    pub inertia: InertiaModel,
    /// Torques must stay within this fraction of their limits (0.8 = the M10 PASS bound).
    pub torque_frac: f64,
    /// Friction may use at most this fraction of the surface μ (0.8 = the M6 PASS bound); the
    /// cone is also inscribed in the lint's pyramid.
    pub friction_frac: f64,
    /// Effort `∫Σ(τ/τ_scale)² dt`.
    pub w_effort: f64,
    /// Joint (and base angular) accelerations `∫Σ‖q̈‖² dt`, (rad/s²)⁻².
    pub w_acc: f64,
    /// Base linear acceleration, (m/s²)⁻².
    pub w_acc_lin: f64,
    /// Joint rotation tracking per key, rad⁻² (per second).
    pub w_posture: f64,
    /// Base translation tracking, m⁻².
    pub w_base: f64,
    /// Base rotation tracking, rad⁻².
    pub w_base_rot: f64,
    /// Hands, head and contact points tracking, m⁻².
    pub w_effector: f64,
    /// Force regulariser, BW⁻².
    pub w_force: f64,
    /// Extra force weight at the very end of a span (smooth load transfer), and its width, s.
    pub w_ramp: f64,
    pub ramp_s: f64,
    /// Keep the lint's joint angles (M9) within their range of motion at every key, widened
    /// by `rom_margin_deg` (the lint fails at ROM + 10°), or within the reference's own angle
    /// where that is already beyond (no new or worse range violations).
    pub rom: bool,
    pub rom_margin_deg: f64,
    /// Keep the keys smooth as lint M11 judges them (leave-one-out cubic residual on its
    /// 30 fps-equivalent stencil): every rotation channel within `pop_frac` of
    /// `thresholds.pop_angle_deg`, the hips, hands and feet within `pop_frac` of
    /// `thresholds.pop_dv`, or within the reference's own residual where that is already
    /// larger (no new or worse pops).
    pub pops: bool,
    pub pop_frac: f64,
    pub max_outer: usize,
    pub max_inner: usize,
    /// Trust region: largest rotation of any channel at any key per iteration, rad.
    pub max_step_rot: f64,
    /// Convergence: base residual (fraction of BW and BW·h), contact gap and slip per sample
    /// (m), cone violation (fraction of BW), torque over the allowed fraction (fraction of the
    /// limit), penetration (m), range of motion (degrees).
    pub tol_base: f64,
    pub tol_gap: f64,
    pub tol_slip: f64,
    pub tol_cone: f64,
    pub tol_torque: f64,
    pub tol_pen: f64,
    /// Range-of-motion excess, degrees.
    pub tol_rom: f64,
    /// Pop excess, degrees, and velocity-step excess, m/s.
    pub tol_pop: f64,
    pub tol_jump: f64,
    /// Worker threads for the per-sample assembly.
    pub threads: usize,
    /// Print progress to stderr.
    pub verbose: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            thresholds: Thresholds::default(),
            limits: Arc::new(HumanStrength::default()),
            inertia: InertiaModel::DeLeva,
            torque_frac: 0.8,
            friction_frac: 0.8,
            w_effort: 1.0,
            w_acc: 1e-4,
            w_acc_lin: 1e-3,
            w_posture: 100.0,
            w_base: 1e4,
            w_base_rot: 400.0,
            w_effector: 1e3,
            w_force: 1e-2,
            w_ramp: 30.0,
            ramp_s: 0.06,
            rom: true,
            rom_margin_deg: 0.0,
            pops: true,
            pop_frac: 0.8,
            max_outer: 20,
            max_inner: 6,
            max_step_rot: f64::INFINITY,
            tol_base: 1e-3,
            tol_gap: 5e-4,
            tol_slip: 2e-5,
            tol_cone: 1e-3,
            tol_torque: 5e-3,
            tol_pen: 1e-3,
            tol_rom: 0.5,
            tol_pop: 0.5,
            tol_jump: 0.02,
            threads: 1,
            verbose: false,
        }
    }
}

/// The contact schedule: which points are planted where, on clip frames.
#[derive(Clone, Debug, Default)]
pub struct Schedule {
    /// Points beyond the skeleton's own (e.g. the planner's ischial point); a span's `point`
    /// indexes the skeleton's contacts followed by these.
    pub extra_points: Vec<ContactPoint>,
    pub spans: Vec<ContactSpan>,
}

impl Schedule {
    /// The spans a clip declares.
    pub fn from_clip(clip: &MotionClip) -> Self {
        Self {
            extra_points: Vec::new(),
            spans: clip.contacts.clone(),
        }
    }

    /// A plan's spans, including the points it derived (`Plan::derived_points`).
    pub fn from_plan(plan: &crate::motion::Plan, character: &Character) -> Self {
        let nsk = character.skeleton.contacts.len();
        let mut spans = plan.clip.contacts.clone();
        spans.extend(plan.derived_spans.iter().map(|s| ContactSpan {
            point: s.point + nsk,
            ..s.clone()
        }));
        Self {
            extra_points: plan.derived_points.clone(),
            spans,
        }
    }

    /// Spans auto-labelled from geometry as the lint does for imported motion (height and
    /// tangential-speed thresholds of `th`, hysteresis), on the clip's own frames.
    pub fn auto(world: &World, character: &Character, clip: &MotionClip, th: &Thresholds) -> Self {
        use crate::lint::{contacts, kin, scene};
        let track = kin::build(
            &character.skeleton,
            clip,
            th.internal_hz,
            kin::KinPath::Imported,
        );
        let sc = scene::Scene::statics(world);
        let spans = contacts::auto_label(
            &track,
            &sc,
            th,
            clip.frames.len(),
            character.skeleton.contacts.len(),
        );
        let pos = |f: usize, p: usize| track.contact_pos[track.sample(f)][p];
        Self {
            extra_points: Vec::new(),
            spans: spans
                .into_iter()
                .map(|s| ContactSpan {
                    point: s.point,
                    f0: s.f0,
                    f1: s.f1,
                    anchor: pos(s.f0, s.point),
                    surface: s.body.map(|b| world.bodies[b].name.clone()),
                })
                .collect(),
        }
    }

    /// The character with the extra points appended to its skeleton's contacts (what the lint
    /// and `idyn::analyze` must be given to see the same contacts).
    pub fn character(&self, character: &Character) -> Character {
        let mut ch = character.clone();
        ch.skeleton
            .contacts
            .extend(self.extra_points.iter().cloned());
        ch
    }
}

/// Outcome of a projection.
#[derive(Clone, Debug)]
pub struct Projected {
    /// The projected clip at the reference's frame rate, with the schedule's spans.
    pub clip: MotionClip,
    /// The same motion at the internal rate (one frame per internal sample).
    pub internal: MotionClip,
    /// The character the clips are valid for (the input one plus any extra contact points).
    pub character: Character,
    pub model: Model,
    /// Generalised positions, velocities, accelerations per internal sample (MuJoCo layout).
    pub q: Vec<Vec<f64>>,
    pub v: Vec<Vec<f64>>,
    pub a: Vec<Vec<f64>>,
    /// Generalised force per internal sample: base residual (first six) and joint torques.
    pub torques: Vec<Vec<f64>>,
    /// Contact forces per internal sample (index into the character's contacts).
    pub contact_forces: Vec<Vec<ContactForce>>,
    pub report: WbtoReport,
}

/// What the solver did and how well the result satisfies its constraints.
#[derive(Clone, Debug, Default)]
pub struct WbtoReport {
    pub converged: bool,
    /// Gauss–Newton iterations (Jacobian evaluations) and augmented-Lagrangian rounds.
    pub iterations: usize,
    pub outer: usize,
    pub wall_s: f64,
    pub keys: usize,
    pub samples: usize,
    pub unknowns: usize,
    pub cost: f64,
    /// Final violations: base residual (fraction of BW / BW·h), gap and slip (m), cone
    /// (fraction of BW), torque over its allowed fraction (fraction of the limit),
    /// penetration (m), range of motion (degrees).
    pub base: f64,
    pub gap: f64,
    pub slip: f64,
    pub cone: f64,
    pub torque: f64,
    pub pen: f64,
    /// Range-of-motion excess, degrees.
    pub rom: f64,
    /// Pop excess (degrees) and velocity-step excess (m/s) over the M11 bounds.
    pub pop: f64,
    pub jump: f64,
    /// Largest torque usage `|τ_comp| / limit` (not the allowed fraction).
    pub max_torque_ratio: f64,
    pub findings: Vec<Finding>,
    pub notes: Vec<String>,
}

/// Convenience: project a clip with the spans it declares.
pub fn project_clip(
    world: &World,
    character: &Character,
    clip: &MotionClip,
    opts: &Options,
) -> Result<Projected> {
    project(world, character, clip, &Schedule::from_clip(clip), opts)
}

/// Planner → projection → judge, end to end: project a [`crate::motion::Plan`] with its own
/// contact schedule (including the points it derived), then lint the projected clip with
/// M10 on (torque limits of `opts.limits`). The lint report judges the output; the
/// projection's own report says whether it converged.
pub fn project_plan(
    world: &World,
    character: &Character,
    plan: &crate::motion::Plan,
    opts: &Options,
) -> Result<(Projected, crate::types::Report)> {
    let sched = Schedule::from_plan(plan, character);
    let p = project(world, character, &plan.clip, &sched, opts)?;
    let lint_opts = crate::lint::LintOptions {
        m10: Some(crate::lint::M10Options {
            limits: Arc::clone(&opts.limits),
            ..crate::lint::M10Options::default()
        }),
        ..crate::lint::LintOptions::default()
    };
    let report = crate::lint::lint_clip(world, &p.character, &p.clip, &lint_opts);
    Ok((p, report))
}
