//! Training-free motion compiler (R3 Tier 1).
//!
//! `plan(world, character, actions, options)` turns a short list of [`Action`]s into one
//! continuous [`MotionClip`](crate::skeleton::MotionClip) for the user's own rig, consistent
//! with the scene (stage geometry from `SceneGeom::statics`) and the world rules (gravity
//! direction and magnitude). Pipeline: walk grid + A* (`nav`) → footholds (`footsteps`) →
//! gait parameters from Froude scaling (`gait`) → centre-of-mass trajectories from the
//! divergent component of motion / ballistics (`com`) → per-frame inverse kinematics with
//! contact enforcement (`ik`).
//!
//! All planning happens in a *ground frame*: +Z opposite gravity, +X the character's rest
//! facing projected on the ground plane, origin at the rest root. Results are converted back
//! to world space only at the edges.

pub mod actions;
pub mod com;
pub mod gait;
pub mod ik;
pub mod loco;
pub mod nav;
pub mod plan;

pub(crate) mod body;
pub(crate) mod footsteps;
pub(crate) mod frame;
pub(crate) mod limits;
pub(crate) mod prims;
pub(crate) mod realize;
pub(crate) mod seg;
pub(crate) mod swing;
pub(crate) mod whole;

pub use actions::{parse_actions, Action, Hand, Target};
pub use gait::{gait_for, Gait, GaitParams, Speed};
pub use plan::{
    best_of, can_reach, candidates, plan, CapsuleProxy, LoadedContact, Plan, PlanOptions,
    PlanSolution, ReachAnswer,
};
