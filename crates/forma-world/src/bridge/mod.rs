//! Two-way bridge to stock headless Blender.
//!
//! * [`worker`] — supervisor for `blender/forma_bridge/worker.py` (JSON lines over stdio,
//!   one job directory, no code-execution command, restart on crash or hang).
//! * [`load`] — `scene.pull` output (`forma.scene/1`) → [`load::LoadedScene`].
//! * [`bake`] — verified motion → bake package (`forma.bake/1`) for `motion.push`,
//!   `physics.push` and `events.push`.
//! * [`schema`] — serde mirrors of both formats (specs in `docs/world/schema/`).
//!
//! Units everywhere: metres, seconds, Z up, right-handed. Quaternions in files are
//! `w, x, y, z`; in memory they are glam quaternions.

pub mod assembly;
pub mod bake;
pub mod buffers;
pub mod load;
pub mod materials;
pub mod model; // CONTRACT CHANGE (model): payload for model.build / model.render
pub mod schema;
pub mod sha256;
pub mod worker;

pub use bake::{read_bake, write_bake, ArmatureKeys, BakeInfo, BakePackage, ObjectTracks};
pub use load::{load_scene, LoadedObject, LoadedScene, SceneMeta, SkinnedMesh};
pub use schema::{BakeEvent, BakeProvenance, LintSummary};
pub use worker::{CallError, Reply, Worker, WorkerConfig, WorkerKind};
