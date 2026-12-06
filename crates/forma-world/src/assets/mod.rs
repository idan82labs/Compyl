//! Asset library: real, measured objects an agent can find and place in one line.
//!
//! - [`source`]: glTF/GLB/OBJ readers (materials referenced, never copied).
//! - [`facts`]: normalisation, dimensions, solid volume, mass, support surfaces, containers,
//!   grasp regions, collision proxy; [`rest`]: stable resting poses by simulation;
//!   [`lod`]: LOD chain; [`voxel`]: the solid proxy; [`priors`]: category size and density
//!   priors with sources.
//! - [`record`]: the sidecar record; [`ingest`]: pinned list + cache → library.
//!
//! See `docs/world/assets.md`.

pub mod afford;
pub mod body;
pub mod catalog;
pub mod facts;
pub mod front;
pub mod ingest;
pub mod lod;
pub mod place;
pub mod priors;
pub mod record;
pub mod rest;
pub mod scale;
pub mod scene;
pub mod source;
pub mod surface;
pub mod voxel;
