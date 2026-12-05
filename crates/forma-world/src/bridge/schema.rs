//! Serde mirrors of the two bridge file formats.
//!
//! * `forma.scene/1` — written by the worker's `scene.pull` (`scene.json` + `buffers/*.bin`).
//!   Specified in `docs/world/schema/scene_manifest.md`. Only the fields the loader uses are
//!   typed; unknown fields are ignored so the worker can add fields without a version bump.
//! * `forma.bake/1` — written by [`crate::bridge::bake::write_bake`] (`bake.json` + `.bin`),
//!   read by the worker's `motion.push` / `physics.push`. Specified in
//!   `docs/world/schema/bake_package.md`.
//!
//! Matrices are row-major 4×4 (`m[r * 4 + c]`), lengths in metres, Z up. Quaternions in
//! files are `w, x, y, z`.

use serde::{Deserialize, Serialize};

pub const SCENE_SCHEMA: &str = "forma.scene/1";
pub const BAKE_SCHEMA: &str = "forma.bake/1";

/// A typed view into a binary buffer: little-endian, C order.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BufRef {
    pub buf: String,
    #[serde(default)]
    pub offset: u64,
    /// One of `<f8`, `<f4`, `<i4`, `<u4`, `<i2`, `<u2`.
    pub dtype: String,
    pub shape: Vec<u64>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BufferEntry {
    pub name: String,
    pub bytes: u64,
    pub sha256: String,
}

// ---------------------------------------------------------------------------------------
// forma.scene/1
// ---------------------------------------------------------------------------------------

#[derive(Clone, Debug, Default, Deserialize)]
pub struct SceneManifest {
    pub schema: String,
    #[serde(default)]
    pub source: SourceInfo,
    pub frame_of_reference: FrameOfReference,
    pub time: TimeInfo,
    pub physics: PhysicsInfo,
    #[serde(default)]
    pub objects: Vec<ObjectEntry>,
    #[serde(default)]
    pub meshes: Vec<MeshEntry>,
    #[serde(default)]
    pub materials: Vec<MaterialEntry>,
    #[serde(default)]
    pub cameras: Vec<CameraEntry>,
    #[serde(default)]
    pub lights: Vec<LightEntry>,
    #[serde(default)]
    pub armatures: Vec<ArmatureEntry>,
    #[serde(default)]
    pub skins: Vec<SkinEntry>,
    #[serde(default)]
    pub samples: Vec<SampleEntry>,
    #[serde(default)]
    pub warnings: Vec<serde_json::Map<String, serde_json::Value>>,
    #[serde(default)]
    pub buffers: Vec<BufferEntry>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct SourceInfo {
    #[serde(default)]
    pub blend_path_rel: Option<String>,
    #[serde(default)]
    pub blend_sha256: Option<String>,
    #[serde(default)]
    pub blend_dirty: bool,
    #[serde(default)]
    pub blender_version: Vec<u32>,
    #[serde(default)]
    pub scene: String,
    #[serde(default)]
    pub detail: String,
    #[serde(default)]
    pub frame: i32,
    #[serde(default)]
    pub pull_id: String,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct FrameOfReference {
    pub up: String,
    pub forward: String,
    pub bu_to_m: f64,
    #[serde(default)]
    pub unit_system: String,
    #[serde(default)]
    pub units_confidence: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct TimeInfo {
    pub fps: f64,
    pub frame_start: i32,
    pub frame_end: i32,
    #[serde(default = "one")]
    pub frame_step: i32,
    #[serde(default)]
    pub frame_current: i32,
}

fn one() -> i32 {
    1
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct PhysicsInfo {
    pub gravity_raw: [f64; 3],
    pub gravity_m_s2: [f64; 3],
    pub use_gravity: bool,
    #[serde(default)]
    pub rigidbody_world: Option<RigidBodyWorldEntry>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RigidBodyWorldEntry {
    pub enabled: bool,
    #[serde(default)]
    pub collection: Option<String>,
    #[serde(default = "one_f")]
    pub time_scale: f64,
    #[serde(default)]
    pub substeps_per_frame: u32,
    #[serde(default)]
    pub solver_iterations: u32,
}

fn one_f() -> f64 {
    1.0
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct ObjectEntry {
    pub name: String,
    #[serde(rename = "type")]
    pub kind: String,
    #[serde(default)]
    pub parent: Option<String>,
    pub matrix_world: Vec<f64>,
    #[serde(default)]
    pub visible_render: bool,
    #[serde(default)]
    pub collections: Vec<String>,
    #[serde(default)]
    pub is_instance: bool,
    #[serde(default)]
    pub instancer: Option<String>,
    #[serde(default)]
    pub mesh_ref: Option<String>,
    #[serde(default)]
    pub material_slots: Vec<Option<String>>,
    #[serde(default)]
    pub rigid_body: Option<RigidBodyEntry>,
    #[serde(default)]
    pub armature_binding: Option<ArmatureBinding>,
    #[serde(default)]
    pub animated: bool,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RigidBodyEntry {
    #[serde(rename = "type")]
    pub kind: String,
    pub enabled: bool,
    pub kinematic: bool,
    pub mass_kg: f64,
    pub friction: f64,
    pub restitution: f64,
    #[serde(default)]
    pub collision_shape: String,
    #[serde(default)]
    pub linear_damping: f64,
    #[serde(default)]
    pub angular_damping: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct ArmatureBinding {
    pub armature: String,
    #[serde(default)]
    pub skin_ref: Option<String>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct MeshEntry {
    pub id: String,
    pub n_verts: u64,
    pub n_tris: u64,
    pub positions: BufRef,
    pub triangles: BufRef,
    #[serde(default)]
    pub sha256: String,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct MaterialEntry {
    pub name: String,
    #[serde(default)]
    pub base_color_linear: Vec<f64>,
    #[serde(default)]
    pub metallic: f64,
    #[serde(default)]
    pub roughness: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct CameraEntry {
    pub object: String,
    #[serde(default)]
    pub is_scene_camera: bool,
    #[serde(rename = "type")]
    pub kind: String,
    pub lens_mm: f64,
    pub sensor_width_mm: f64,
    pub sensor_height_mm: f64,
    pub sensor_fit: String,
    pub shift: [f64; 2],
    pub clip_m: [f64; 2],
    #[serde(default)]
    pub ortho_scale_m: f64,
    pub resolution: [u32; 2],
    #[serde(default = "hundred")]
    pub resolution_percentage: u32,
    pub pixel_aspect: [f64; 2],
    pub matrix_world: Vec<f64>,
    #[serde(default)]
    pub samples_ref: Option<String>,
}

fn hundred() -> u32 {
    100
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct LightEntry {
    pub object: String,
    #[serde(rename = "type")]
    pub kind: String,
    pub color: [f64; 3],
    pub energy: f64,
    pub matrix_world: Vec<f64>,
    #[serde(default)]
    pub size_m: Option<f64>,
    #[serde(default)]
    pub size_y_m: Option<f64>,
    #[serde(default)]
    pub shadow_soft_size_m: f64,
    #[serde(default)]
    pub spot_size_rad: Option<f64>,
    #[serde(default)]
    pub spot_blend: Option<f64>,
    #[serde(default)]
    pub angle_rad: Option<f64>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct ArmatureEntry {
    pub object: String,
    #[serde(default)]
    pub rig_family: Option<RigFamilyEntry>,
    #[serde(default)]
    pub rest_fingerprint: Option<String>,
    pub armature_unit_m: f64,
    #[serde(default)]
    pub object_scale: [f64; 3],
    pub uniform_scale: bool,
    pub world_rigid: WorldRigid,
    #[serde(default)]
    pub parent: Option<String>,
    pub bones: Vec<BoneEntry>,
    #[serde(default)]
    pub sole_points: Vec<SolePoint>,
    #[serde(default)]
    pub skins: Vec<String>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct RigFamilyEntry {
    pub guess: String,
    #[serde(default)]
    pub score: f64,
    #[serde(default)]
    pub control_rig: bool,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct WorldRigid {
    pub location_m: [f64; 3],
    pub rotation_wxyz: [f64; 4],
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct SolePoint {
    pub bone: String,
    pub point_m: [f64; 3],
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct BoneEntry {
    pub name: String,
    #[serde(default)]
    pub parent: Option<String>,
    pub use_deform: bool,
    #[serde(default)]
    pub use_connect: bool,
    pub head_m: [f64; 3],
    pub tail_m: [f64; 3],
    pub matrix_local: Vec<f64>,
    #[serde(default)]
    pub constraints: Vec<serde_json::Value>,
    #[serde(default)]
    pub driven_channels: Vec<serde_json::Value>,
    #[serde(default)]
    pub capsule: Option<CapsuleEntry>,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct CapsuleEntry {
    pub radius_m: f64,
    pub volume_m3: f64,
}

#[derive(Clone, Debug, Default, Deserialize)]
pub struct SkinEntry {
    pub id: String,
    pub mesh_object: String,
    pub armature: String,
    pub joint_names: Vec<String>,
    pub max_influences: u64,
    pub n_verts: u64,
    pub n_tris: u64,
    pub rest_positions: BufRef,
    pub triangles: BufRef,
    pub joint_index: BufRef,
    pub joint_weight: BufRef,
}

/// One sampled series. `kind` is `object_matrix_world` (`names`, `data` `[F,N,4,4]`),
/// `camera` (`object`, `matrix_world` `[F,4,4]`, `lens_mm` `[F]`) or
/// `bone_matrix_armature` (`object`, `bones`, `data` `[F,B,4,4]`, armature-space metres).
#[derive(Clone, Debug, Default, Deserialize)]
pub struct SampleEntry {
    pub id: String,
    pub kind: String,
    #[serde(default)]
    pub object: Option<String>,
    pub frame_list: BufRef,
    #[serde(default)]
    pub names: Vec<String>,
    #[serde(default)]
    pub bones: Vec<String>,
    #[serde(default)]
    pub data: Option<BufRef>,
    #[serde(default)]
    pub matrix_world: Option<BufRef>,
    #[serde(default)]
    pub lens_mm: Option<BufRef>,
}

// ---------------------------------------------------------------------------------------
// forma.bake/1
// ---------------------------------------------------------------------------------------

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BakeManifest {
    pub schema: String,
    pub fps: f64,
    pub frame_start: i32,
    pub provenance: BakeProvenance,
    pub buffers: Vec<BufferEntry>,
    #[serde(default)]
    pub armatures: Vec<BakeArmatureEntry>,
    #[serde(default)]
    pub objects: Option<BakeObjectsEntry>,
    #[serde(default)]
    pub events: Vec<BakeEvent>,
}

/// Where the keys came from. `engine` is a free-form `name version` string.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BakeProvenance {
    pub engine: String,
    pub seed: u64,
    #[serde(default)]
    pub lint: Option<LintSummary>,
}

/// Summary of the motion-lint report the keys passed (or failed) before baking.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LintSummary {
    /// `pass`, `warn` or `fail`.
    pub worst: String,
    pub fails: usize,
    pub warns: usize,
    /// Distinct finding codes, sorted.
    pub codes: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BakeArmatureEntry {
    pub object: String,
    pub take: String,
    pub bones: Vec<String>,
    /// `<i4` `[F]`, host-timeline frame numbers, strictly increasing.
    pub frames: BufRef,
    /// `<f8` `[F,B,4]` unit quaternions `w,x,y,z`, bone rotation in its rest frame.
    pub rotation: BufRef,
    /// `<f8` `[F,B,3]` metres, bone translation in its rest frame (armature metres).
    pub location: BufRef,
    /// `<f8` `[F,4,4]` rigid `world_from_armature`, metres; absent = no root motion.
    #[serde(default)]
    pub root: Option<BufRef>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_fingerprint: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BakeObjectsEntry {
    pub names: Vec<String>,
    /// `<i4` `[F]`.
    pub frames: BufRef,
    /// `<f8` `[F,N,4,4]` rigid `world_from_local`, metres.
    pub matrices: BufRef,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BakeEvent {
    pub name: String,
    pub frame: i32,
    #[serde(default)]
    pub subject: Option<String>,
}
