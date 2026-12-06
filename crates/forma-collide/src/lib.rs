//! `forma-collide`: the collision layer of the `forma-dyn` articulated-dynamics core.
//!
//! It finds contacts in MuJoCo's conventions so the two engines can be compared contact by
//! contact: the same candidate pairs (filters, explicit pairs, excludes), the same geom order
//! and normal direction (from the geom with the smaller type to the other), the same contact
//! positions, frames, distances and mixed parameters. Analytic pairs transcribe MuJoCo 4.1's
//! colliders; convex pairs use an f64 GJK/EPA whose error is certified far below MuJoCo's
//! `ccd_tolerance`. Beyond the reference: signed distance and closest points between bodies,
//! ray casts and time of impact ([`query`]).
//!
//! Deterministic (same input → identical bytes; no fused multiply-add, `libm` for
//! transcendental functions), f64 throughout, and no allocation per pass after warm-up.
#![forbid(unsafe_code)]
#![allow(
    clippy::needless_range_loop,
    reason = "geometric kernels index several fixed arrays with one loop variable, as in the \
              reference colliders they transcribe"
)]

pub mod batch;
pub mod boxes;
pub mod broadphase;
pub mod collider;
pub mod contact;
pub mod convex;
pub mod decompose;
pub mod exact;
pub mod hfield;
pub mod manifold;
pub mod math;
pub mod mesh;
pub mod params;
pub mod patch;
pub mod primitive;
pub mod query;
pub mod sdf;
pub mod shape;
pub mod source;
pub mod trimesh;

pub use collider::{Candidate, CollideOptions, Collider};
pub use contact::{Contact, ContactKey, PreContact};
pub use shape::Shape;
pub use source::ContactSource;

/// Errors of the collision layer.
#[derive(Debug, Clone, PartialEq)]
pub enum CollideError {
    /// File access.
    Io(String),
    /// A mesh file that cannot be read or has no valid hull.
    Mesh(String),
    /// Input that is valid but not implemented (plane–SDF, SDF–SDF, `maxhullvert`).
    Unsupported(String),
    /// Inconsistent model or arguments.
    Invalid(String),
}

impl std::fmt::Display for CollideError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            CollideError::Io(s) => write!(f, "io: {s}"),
            CollideError::Mesh(s) => write!(f, "mesh: {s}"),
            CollideError::Unsupported(s) => write!(f, "unsupported: {s}"),
            CollideError::Invalid(s) => write!(f, "invalid: {s}"),
        }
    }
}

impl std::error::Error for CollideError {}

/// For the dynamics core's [`ContactSource`]: file and mesh errors are I/O errors there.
impl From<CollideError> for forma_dyn::DynError {
    fn from(e: CollideError) -> Self {
        match e {
            CollideError::Io(s) => forma_dyn::DynError::Io(s),
            CollideError::Mesh(s) => forma_dyn::DynError::Io(format!("mesh: {s}")),
            CollideError::Unsupported(s) => forma_dyn::DynError::Unsupported(s),
            CollideError::Invalid(s) => forma_dyn::DynError::Invalid(s),
        }
    }
}
