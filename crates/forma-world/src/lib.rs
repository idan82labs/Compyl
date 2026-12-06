//! Forma World: a physical world layer for Forma and a bridge to headless Blender.
//!
//! See `docs/world/PLAN.md`. Shared contracts live in [`types`], [`skeleton`], [`math`]
//! and [`geom`]; every other module is owned by one track.

pub mod assembly; // mech track
pub mod bridge;
pub mod cli; // CONTRACT CHANGE (studio)
pub mod expect; // track expect
pub mod film;
pub mod film_build;
pub mod geom;
pub mod graph;
pub mod idyn;
pub mod ingest;
pub mod lint;
pub mod mannequin;
pub mod math;
pub mod mcp;
pub mod model; // CONTRACT CHANGE (model)
pub mod motion;
pub mod oracle;
pub mod query; // track expect

pub mod relations;
pub mod rig;
pub mod rng;
pub mod sim;
pub mod skeleton;
pub mod surface;
pub mod types;
pub mod wbto;
pub mod world;

#[derive(Debug, thiserror::Error)]
pub enum WorldError {
    #[error("{0}")]
    Invalid(String),
    #[error("not found: {0}")]
    NotFound(String),
    #[error("io: {0}")]
    Io(#[from] std::io::Error),
    #[error("json: {0}")]
    Json(#[from] serde_json::Error),
    #[error("blender: {0}")]
    Blender(String),
    #[error("unsupported: {0}")]
    Unsupported(String),
}

pub type Result<T> = std::result::Result<T, WorldError>;
