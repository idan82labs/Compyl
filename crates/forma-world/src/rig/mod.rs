//! Track H: turn any user's humanoid Blender armature into the engine's [`Character`],
//! with honest confidence.
//!
//! - [`roles`]: `map_roles(&RigDump, &Overrides) -> RoleReport` (names × topology ×
//!   geometry; ambiguity and refusals reported, never guessed silently).
//! - [`build`]: `build_character(&RigDump, &RoleReport, &BuildOptions) -> Character`.
//! - [`keys`]: `to_bone_keys` / `from_bone_keys` between motion clips and pose-bone keys.
//! - [`fixtures`]: synthetic rigs in several naming/topology styles, for tests.
//!
//! [`Character`]: crate::skeleton::Character

pub mod build;
pub mod fixtures;
pub mod keys;
pub mod names;
pub mod roles;
mod topo;

pub use build::{build_character, BuildOptions, BMI_DEFAULT};
pub use keys::{from_bone_keys, key_coverage, to_bone_keys, BoneKeys, BoneTrack};
pub use names::RigFamily;
pub use roles::{map_roles, Ambiguity, Overrides, RoleMatch, RoleReport};
