//! `forma-figure`: parametric, rigged, skinned human figures from measurable targets.
//!
//! The body model is the MakeHuman 1.2 CC0 asset family (base mesh hm08, macro and measure
//! targets, default skeleton and weights), read natively (`assets`). A [`spec::FigureSpec`]
//! states *measurable* targets (stature, mass, breadths, lengths) or distributions of them;
//! [`solve`] finds the morph that meets them and reports the residual; [`build`] returns a
//! [`figure::Figure`]: quad mesh, UVs, material slots, skeleton, normalised skin weights,
//! and measured anthropometry with segment masses and inertias.
//!
//! f64 throughout, deterministic (same spec and seed → identical bytes), no unsafe code.

#![forbid(unsafe_code)]

pub mod assets;
pub mod bvh;
pub mod clothes;
pub mod contact;
pub mod creature;
pub mod dermis;
pub mod export;
pub mod face;
pub mod features;
pub mod figure;
pub mod garment;
pub mod grasp;
pub mod growth;
pub mod hair;
pub mod limb;
pub mod math;
pub mod measure;
pub mod model;
pub mod person;
pub mod posture;
pub mod quality;
pub mod report;
pub mod rig;
pub mod rng;
pub mod segments;
pub mod skin;
pub mod solve;
pub mod spec;
pub mod subdiv;

pub use assets::Assets;
pub use figure::{build, Figure};
pub use spec::{Dist, FigureSpec, Sex};

/// Errors of this crate.
#[derive(Debug)]
pub enum FigError {
    /// Asset files missing or malformed.
    Assets(String),
    /// A specification that cannot be built (with the reason).
    Spec(String),
    /// I/O while exporting.
    Io(String),
}

impl std::fmt::Display for FigError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FigError::Assets(s) => write!(f, "ERR ASSETS {s}"),
            FigError::Spec(s) => write!(f, "ERR SPEC {s}"),
            FigError::Io(s) => write!(f, "ERR IO {s}"),
        }
    }
}

impl std::error::Error for FigError {}

pub type Result<T> = std::result::Result<T, FigError>;
