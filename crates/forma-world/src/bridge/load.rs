//! `load_scene`: turn a `scene.pull` directory (`forma.scene/1`) into engine-ready data.
//!
//! What the loader does, and does not do:
//! * Units are already metres in the manifest; Z is up; gravity is taken from the scene.
//! * Every non-skinned mesh object (instances included) becomes a [`LoadedObject`] with a
//!   rigid `world_from_local` pose and a local [`TriMeshData`] that carries the object's
//!   scale and shear (so the pose stays rigid). Identical (mesh, scale) pairs share one
//!   `Arc`. Mirrored objects get their triangle winding flipped so normals stay outward.
//! * Skinned meshes are returned separately ([`SkinnedMesh`], armature-space rest
//!   positions plus weights); they are characters, not bodies.
//! * No mass properties and no role mapping: the loader reports what the file declares
//!   (rigid-body type, mass, friction, restitution) as hints only.

use std::collections::BTreeMap;
use std::path::Path;
use std::sync::Arc;

use super::buffers::Buffers;
use super::schema::{self, SceneManifest, SCENE_SCHEMA};
use crate::math::{Pose, Quat, M3, V3};
use crate::skeleton::{RigBone, RigDump};
use crate::types::{BodyKind, Trajectory, TriMeshData};
use crate::{Result, WorldError};

/// Scene-wide facts.
#[derive(Clone, Debug)]
pub struct SceneMeta {
    pub pull_id: String,
    pub scene: String,
    /// `full` or `physics`.
    pub detail: String,
    pub blender_version: Vec<u32>,
    pub blend_sha256: Option<String>,
    pub fps: f64,
    pub frame_start: i32,
    pub frame_end: i32,
    pub frame_current: i32,
    /// Metres per Blender unit (`unit_settings.scale_length` for metric scenes).
    pub bu_to_m: f64,
    pub unit_system: String,
    /// m/s² (scene gravity converted from Blender units). Zero when gravity is disabled.
    pub gravity: V3,
    /// As stored in the file (Blender units / s²).
    pub gravity_raw: V3,
    pub use_gravity: bool,
    pub rigid_body_world: Option<RigidBodyWorldInfo>,
}

#[derive(Clone, Debug)]
pub struct RigidBodyWorldInfo {
    pub enabled: bool,
    pub collection: Option<String>,
    pub time_scale: f64,
    pub substeps_per_frame: u32,
    pub solver_iterations: u32,
}

/// What the file declares about an object's rigid body. Hints, not decisions.
#[derive(Clone, Debug)]
pub struct RigidBodyHint {
    /// Blender's `ACTIVE` → `Dynamic`, `PASSIVE` → `Static`; "Animated" → `Kinematic`.
    pub kind: BodyKind,
    /// Raw Blender type (`ACTIVE`, `PASSIVE`).
    pub blender_type: String,
    pub enabled: bool,
    /// Declared mass, kg (Blender stores mass in kg regardless of unit scale).
    pub mass: f64,
    pub friction: f64,
    pub restitution: f64,
    pub collision_shape: String,
    pub linear_damping: f64,
    pub angular_damping: f64,
}

#[derive(Clone, Debug)]
pub struct LoadedObject {
    /// Unique name; instances are `instancer/object#persistent_id`.
    pub name: String,
    pub is_instance: bool,
    pub instancer: Option<String>,
    pub parent: Option<String>,
    pub collections: Vec<String>,
    pub visible_render: bool,
    /// Renders at all: `visible_render` and not excluded by a collection disabled for
    /// rendering (equals `visible_render` for pulls that predate the key).
    pub render_visible: bool,
    /// Object has animation data (keys, NLA or drivers).
    pub animated: bool,
    pub rigid_body: Option<RigidBodyHint>,
    /// Material slot names (empty slots omitted).
    pub materials: Vec<String>,
    /// Rigid `world_from_local` at the pulled frame.
    pub pose: Pose,
    /// Geometry in the pose's frame, metres, object scale/shear applied.
    pub mesh: Arc<TriMeshData>,
    /// Manifest mesh id (`mesh:N`).
    pub mesh_id: String,
    /// The object's matrix had a negative determinant (winding was flipped to compensate).
    pub mirrored: bool,
    /// Material slot names in slot order, `None` for empty slots (`tri_material` indexes
    /// into this list).
    pub material_slots: Vec<Option<String>>,
    /// Per-triangle material slot index (empty when the pull predates it).
    pub tri_material: Arc<Vec<u16>>,
    /// Per-triangle smooth-shading flag (`None` when the pull predates it).
    pub tri_smooth: Option<Arc<Vec<bool>>>,
    /// Edges marked sharp in the evaluated mesh (they split smooth shading in Blender).
    pub n_sharp_edges: u64,
    /// The evaluated mesh carries custom split normals.
    pub custom_normals: bool,
}

/// A mesh deformed by an armature, in the armature's rest space.
#[derive(Clone, Debug)]
pub struct SkinnedMesh {
    pub object: String,
    pub armature: String,
    /// Deform bone names; `influences` index into this list.
    pub joint_names: Vec<String>,
    /// Rest positions, armature space, metres.
    pub rest_positions: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    /// Per vertex: (joint index, normalised weight), at most 8, strongest first.
    pub influences: Vec<Vec<(u16, f32)>>,
    /// Material slot names of the mesh object, `None` for empty slots.
    pub material_slots: Vec<Option<String>>,
    /// Per-triangle material slot index (empty when the pull predates it).
    pub tri_material: Vec<u16>,
    /// Per-triangle smooth-shading flag (`None` when the pull predates it).
    pub tri_smooth: Option<Vec<bool>>,
    /// The mesh object renders (`hide_render` off).
    pub visible_render: bool,
    /// The armature modifier uses "Preserve Volume" (dual-quaternion skinning).
    pub preserve_volume: bool,
    /// The armature modifier also deforms by bone envelopes.
    pub use_bone_envelopes: bool,
    /// Render-visible modifier types that come after the armature modifier.
    pub modifiers_after: Vec<String>,
    /// Render-visible modifier types that come before the armature modifier.
    pub modifiers_before: Vec<String>,
    /// Number of shape keys on the mesh (they are not applied by the loader).
    pub shape_keys: u64,
    /// The mesh object is parented to its armature object.
    pub parented_to_armature: bool,
}

/// Armature facts that do not fit [`RigDump`].
#[derive(Clone, Debug)]
pub struct RigExtras {
    pub object: String,
    /// Metres per armature-space unit (scene unit × uniform object scale).
    pub armature_unit_m: f64,
    pub uniform_scale: bool,
    pub object_scale: V3,
    /// Echo into the bake package so the push can refuse a changed rest pose.
    pub rest_fingerprint: Option<String>,
    /// The family detector thinks this is a control rig (pushes go through a proxy).
    pub control_rig: bool,
    pub family_score: f64,
    pub skins: Vec<String>,
    /// Bones with more than one B-bone segment (Blender bends them along a curve when
    /// deforming), name → segments. Empty for pulls that predate the key.
    pub bbone_segments: BTreeMap<String, u32>,
}

#[derive(Clone, Debug)]
pub struct CameraDump {
    pub object: String,
    pub is_scene_camera: bool,
    /// `PERSP`, `ORTHO` or `PANO`.
    pub projection: String,
    pub lens_mm: f64,
    pub sensor_width_mm: f64,
    pub sensor_height_mm: f64,
    /// `AUTO`, `HORIZONTAL` or `VERTICAL`.
    pub sensor_fit: String,
    /// Lens shift as a fraction of the larger sensor dimension (Blender convention).
    pub shift: [f64; 2],
    /// Near and far clip, metres.
    pub clip_m: [f64; 2],
    pub ortho_scale_m: f64,
    /// Output resolution in pixels after `resolution_percentage`.
    pub resolution: [u32; 2],
    pub pixel_aspect: [f64; 2],
    /// Rigid `world_from_camera` at the pulled frame (camera looks down local -Z).
    pub pose: Pose,
    /// Sampled frames (empty when the pull did not sample cameras).
    pub frames: Vec<i32>,
    pub world_per_frame: Vec<Pose>,
    pub lens_per_frame: Vec<f64>,
}

#[derive(Clone, Debug)]
pub struct LightDump {
    pub object: String,
    /// `POINT`, `SUN`, `SPOT`, `AREA`.
    pub kind: String,
    /// Linear RGB.
    pub color: [f64; 3],
    /// Watts (W/m² for sun).
    pub energy: f64,
    pub pose: Pose,
    pub size_m: Option<f64>,
    pub size_y_m: Option<f64>,
    pub spot_size_rad: Option<f64>,
    /// Spot blend, 0..1.
    pub spot_blend: Option<f64>,
    /// Area shape: `SQUARE`, `RECTANGLE`, `DISK`, `ELLIPSE`.
    pub shape: Option<String>,
    /// Sun angular diameter, radians.
    pub sun_angle_rad: Option<f64>,
    /// Point/spot radius (`shadow_soft_size`), metres.
    pub radius_m: f64,
    /// Exposure in stops (`energy · 2^exposure` is emitted).
    pub exposure: f64,
    /// Area/point "Normalize" (power independent of size). `true` when not exported.
    pub normalize: bool,
    /// Blackbody tint multiplied into `color` when the light uses a temperature.
    pub temperature_color: Option<[f64; 3]>,
    /// The light object renders (`hide_render` off).
    pub visible_render: bool,
    /// Object scale (diagonal of the scale/shear factor of `matrix_world`); Blender scales
    /// area-light sizes by it.
    pub object_scale: [f64; 3],
    /// Area-light spread, radians (π = no restriction).
    pub spread_rad: Option<f64>,
    /// Square spot cone.
    pub spot_square: bool,
}

/// A material as the pull describes it (the renderer subset plus what was not captured).
#[derive(Clone, Debug)]
pub struct MaterialDump {
    pub name: String,
    /// Linear RGBA.
    pub base_color: [f64; 4],
    /// `viewport_color`, `principled_input` or `principled_linked_default`.
    pub base_color_source: String,
    pub metallic: f64,
    pub roughness: f64,
    /// Node feeding the material output's Surface (`BSDF_PRINCIPLED`, `EMISSION`, ...),
    /// `NONE` without nodes, `None` when not exported or unlinked.
    pub surface_node: Option<String>,
    /// Emission colour × strength, linear RGB.
    pub emission: [f64; 3],
    pub alpha: f64,
    pub transmission: f64,
    /// Inputs of the surface node that are driven by other nodes (textures, maths...).
    pub linked_inputs: Vec<String>,
    /// Every node type in the material's tree.
    pub node_types: Vec<String>,
    /// Colour of a non-principled surface node (Emission/Diffuse/Glossy colour).
    pub surface_color: Option<[f64; 3]>,
    pub surface_roughness: Option<f64>,
    /// Principled inputs outside the subset (`Coat Weight`, `Sheen Weight`, `IOR`, ...).
    pub lobes: BTreeMap<String, f64>,
    /// The manifest carried the shading block (pulls before it only have base colour).
    pub has_shading: bool,
}

/// The scene world (environment).
#[derive(Clone, Debug)]
pub struct WorldDump {
    pub name: String,
    /// Viewport/no-nodes colour, linear.
    pub color: [f64; 3],
    pub surface_node: Option<String>,
    pub background_color: Option<[f64; 3]>,
    pub background_strength: Option<f64>,
    pub linked_inputs: Vec<String>,
    pub node_types: Vec<String>,
}

/// Sampled bone poses of one armature, armature space, metres (rigid part).
#[derive(Clone, Debug)]
pub struct BoneSamples {
    pub object: String,
    pub frames: Vec<i32>,
    pub bones: Vec<String>,
    /// `armature_from_bone[f][b]`.
    pub armature_from_bone: Vec<Vec<Pose>>,
}

#[derive(Clone, Debug)]
pub struct LoadWarning {
    pub code: String,
    pub subject: String,
    pub message: String,
}

#[derive(Clone, Debug)]
pub struct LoadedScene {
    pub meta: SceneMeta,
    pub objects: Vec<LoadedObject>,
    pub skinned: Vec<SkinnedMesh>,
    pub rigs: Vec<RigDump>,
    /// Same order as `rigs`.
    pub rig_extras: Vec<RigExtras>,
    pub cameras: Vec<CameraDump>,
    pub lights: Vec<LightDump>,
    /// Sampled object world poses (animated objects by default), when the pull sampled.
    pub object_samples: Option<Trajectory>,
    pub sample_frames: Vec<i32>,
    pub bone_samples: Vec<BoneSamples>,
    /// Manifest warnings first, then the loader's own.
    pub warnings: Vec<LoadWarning>,
    /// Materials used by any object, sorted by name.
    pub materials: Vec<MaterialDump>,
    /// The scene world, when the scene has one and the pull exported it.
    pub world: Option<WorldDump>,
    /// film/2 surface data (materials track): textures, UVs, tangents, HDRI, render hints.
    pub surface: Option<Arc<super::materials::SurfaceDump>>,
}

impl LoadedScene {
    pub fn object(&self, name: &str) -> Option<&LoadedObject> {
        self.objects.iter().find(|o| o.name == name)
    }
    pub fn rig(&self, object: &str) -> Option<&RigDump> {
        self.rigs.iter().find(|r| r.object == object)
    }
    pub fn camera(&self, object: &str) -> Option<&CameraDump> {
        self.cameras.iter().find(|c| c.object == object)
    }
    pub fn material(&self, name: &str) -> Option<&MaterialDump> {
        self.materials.iter().find(|m| m.name == name)
    }
}

fn bad(msg: impl Into<String>) -> WorldError {
    WorldError::Invalid(msg.into())
}

/// Read a pull directory (`scene.json` + `buffers/`) or a path to its `scene.json`.
pub fn load_scene(path: &Path) -> Result<LoadedScene> {
    let manifest_path = if path.is_dir() {
        path.join("scene.json")
    } else {
        path.to_path_buf()
    };
    let dir = manifest_path
        .parent()
        .ok_or_else(|| bad("scene manifest has no parent directory"))?;
    let text = std::fs::read(&manifest_path)
        .map_err(|e| WorldError::NotFound(format!("{}: {e}", manifest_path.display())))?;
    let m: SceneManifest = serde_json::from_slice(&text)?;
    if m.schema != SCENE_SCHEMA {
        return Err(bad(format!(
            "scene manifest schema is {:?}, expected {SCENE_SCHEMA:?}",
            m.schema
        )));
    }
    // Render-side keys (materials, world, smoothing, light extras) are optional additions
    // to `forma.scene/1`; they are read from the raw JSON so older pulls still load.
    let raw: serde_json::Value = serde_json::from_slice(&text)?;
    let bufs = Buffers::load(&dir.join("buffers"), &m.buffers)?;
    let mut scene = build(&m, &raw, &bufs)?;
    scene.surface = super::materials::read(&raw, &bufs, dir)?.map(Arc::new); // materials
    Ok(scene)
}

fn build(m: &SceneManifest, raw: &serde_json::Value, bufs: &Buffers) -> Result<LoadedScene> {
    let extra = RenderExtras::read(raw, bufs)?;
    let mut warnings: Vec<LoadWarning> = m
        .warnings
        .iter()
        .map(|w| {
            let s = |k: &str| {
                w.get(k)
                    .and_then(|v| v.as_str())
                    .unwrap_or_default()
                    .to_string()
            };
            LoadWarning {
                code: s("code"),
                subject: s("subject"),
                message: s("message"),
            }
        })
        .collect();
    let fr = &m.frame_of_reference;
    if fr.up != "+Z" {
        return Err(bad(format!(
            "frame of reference up is {:?}, expected +Z",
            fr.up
        )));
    }
    if !(fr.bu_to_m.is_finite() && fr.bu_to_m > 0.0) {
        return Err(bad("bu_to_m must be positive"));
    }
    if !(m.time.fps.is_finite() && m.time.fps > 0.0) {
        return Err(bad("fps must be positive"));
    }
    let rbw = m
        .physics
        .rigidbody_world
        .as_ref()
        .map(|w| RigidBodyWorldInfo {
            enabled: w.enabled,
            collection: w.collection.clone(),
            time_scale: w.time_scale,
            substeps_per_frame: w.substeps_per_frame,
            solver_iterations: w.solver_iterations,
        });
    let g = m.physics.gravity_m_s2;
    let meta = SceneMeta {
        pull_id: m.source.pull_id.clone(),
        scene: m.source.scene.clone(),
        detail: m.source.detail.clone(),
        blender_version: m.source.blender_version.clone(),
        blend_sha256: m.source.blend_sha256.clone(),
        fps: m.time.fps,
        frame_start: m.time.frame_start,
        frame_end: m.time.frame_end,
        frame_current: m.time.frame_current,
        bu_to_m: fr.bu_to_m,
        unit_system: fr.unit_system.clone(),
        gravity: if m.physics.use_gravity {
            V3::new(g[0], g[1], g[2])
        } else {
            V3::ZERO
        },
        gravity_raw: V3::from_array(m.physics.gravity_raw),
        use_gravity: m.physics.use_gravity,
        rigid_body_world: rbw,
    };

    // Meshes (decoded lazily, cached per id).
    let mesh_by_id: BTreeMap<&str, &schema::MeshEntry> =
        m.meshes.iter().map(|e| (e.id.as_str(), e)).collect();
    let mut decoded: BTreeMap<String, (Vec<V3>, Vec<[u32; 3]>)> = BTreeMap::new();
    let mut shared: BTreeMap<(String, [i64; 9]), Arc<TriMeshData>> = BTreeMap::new();
    let mut objects = Vec::new();
    for o in &m.objects {
        if o.kind != "MESH" || o.armature_binding.is_some() {
            continue;
        }
        let Some(mid) = o.mesh_ref.as_deref() else {
            continue;
        };
        let me = mesh_by_id
            .get(mid)
            .ok_or_else(|| bad(format!("object {:?}: unknown mesh {mid:?}", o.name)))?;
        if me.n_tris == 0 {
            continue;
        }
        if !decoded.contains_key(mid) {
            decoded.insert(mid.to_string(), decode_mesh(bufs, me)?);
        }
        let (verts, tris) = &decoded[mid];
        let x = Affine::from_m16(&o.matrix_world, &o.name)?;
        if x.degenerate {
            warnings.push(LoadWarning {
                code: "OBJECT_DEGENERATE_SCALE".into(),
                subject: o.name.clone(),
                message: "object matrix has (near) zero scale; skipped".into(),
            });
            continue;
        }
        let key = (mid.to_string(), x.k_key());
        let mesh = match shared.get(&key) {
            Some(a) => Arc::clone(a),
            None => {
                let a = Arc::new(x.local_mesh(verts, tris));
                shared.insert(key, Arc::clone(&a));
                a
            }
        };
        let (tri_material, tri_smooth, n_sharp_edges, custom_normals) = match extra.meshes.get(mid)
        {
            Some(e) => (
                Arc::clone(&e.tri_material),
                e.tri_smooth.as_ref().map(Arc::clone),
                e.n_sharp_edges,
                e.custom_normals,
            ),
            None => (Arc::new(Vec::new()), None, 0, false),
        };
        let rigid_body = o.rigid_body.as_ref().map(|rb| RigidBodyHint {
            kind: if rb.kinematic {
                BodyKind::Kinematic
            } else if rb.kind == "PASSIVE" {
                BodyKind::Static
            } else {
                BodyKind::Dynamic
            },
            blender_type: rb.kind.clone(),
            enabled: rb.enabled,
            mass: rb.mass_kg,
            friction: rb.friction,
            restitution: rb.restitution,
            collision_shape: rb.collision_shape.clone(),
            linear_damping: rb.linear_damping,
            angular_damping: rb.angular_damping,
        });
        objects.push(LoadedObject {
            name: o.name.clone(),
            is_instance: o.is_instance,
            instancer: o.instancer.clone(),
            parent: o.parent.clone(),
            collections: o.collections.clone(),
            visible_render: o.visible_render,
            render_visible: extra
                .render_visible
                .get(&o.name)
                .copied()
                .unwrap_or(o.visible_render),
            animated: o.animated,
            rigid_body,
            materials: o.material_slots.iter().flatten().cloned().collect(),
            pose: x.pose,
            mesh,
            mesh_id: mid.to_string(),
            mirrored: x.mirrored,
            material_slots: o.material_slots.clone(),
            tri_material,
            tri_smooth,
            n_sharp_edges,
            custom_normals,
        });
    }

    let mut skinned = m
        .skins
        .iter()
        .map(|s| decode_skin(bufs, s))
        .collect::<Result<Vec<_>>>()?;
    for s in &mut skinned {
        if let Some(o) = m.objects.iter().find(|o| o.name == s.object) {
            s.material_slots = o.material_slots.clone();
            s.visible_render = extra
                .render_visible
                .get(&o.name)
                .copied()
                .unwrap_or(o.visible_render);
            s.parented_to_armature = o.parent.as_deref() == Some(s.armature.as_str());
        }
        if let Some(e) = extra.skins.get(&s.object) {
            s.tri_material.clone_from(&e.tri_material);
            s.tri_smooth.clone_from(&e.tri_smooth);
            s.preserve_volume = e.preserve_volume;
            s.use_bone_envelopes = e.use_bone_envelopes;
            s.modifiers_after.clone_from(&e.modifiers_after);
            s.modifiers_before.clone_from(&e.modifiers_before);
            s.shape_keys = e.shape_keys;
        }
    }

    let mut rigs = Vec::new();
    let mut rig_extras = Vec::new();
    for a in &m.armatures {
        let (rig, mut rx) = rig_dump(a)?;
        if let Some(b) = extra.bbones.get(&a.object) {
            rx.bbone_segments.clone_from(b);
        }
        rigs.push(rig);
        rig_extras.push(rx);
    }

    // Samples.
    let mut object_samples = None;
    let mut sample_frames = Vec::new();
    let mut bone_samples = Vec::new();
    let mut cam_samples: BTreeMap<String, CamSeries> = BTreeMap::new();
    for s in &m.samples {
        let frames: Vec<i32> = bufs
            .ints(&s.frame_list, &format!("{}.frame_list", s.id), &[])?
            .into_iter()
            .map(|f| i32::try_from(f).map_err(|_| bad("frame number out of range")))
            .collect::<Result<_>>()?;
        let nf = frames.len() as u64;
        match s.kind.as_str() {
            "object_matrix_world" => {
                let r = s
                    .data
                    .as_ref()
                    .ok_or_else(|| bad("object samples lack data"))?;
                let n = s.names.len() as u64;
                check_len0(r, nf, &s.id)?;
                let v = bufs.floats(r, &s.id, &[n, 4, 4])?;
                let poses = chunk_poses(&v, n as usize, &s.id)?;
                object_samples = Some(Trajectory {
                    fps: meta.fps,
                    names: s.names.clone(),
                    frames: poses,
                    events: Vec::new(),
                    how: None,
                });
                sample_frames = frames;
            }
            "bone_matrix_armature" => {
                let r = s
                    .data
                    .as_ref()
                    .ok_or_else(|| bad("bone samples lack data"))?;
                let n = s.bones.len() as u64;
                check_len0(r, nf, &s.id)?;
                let v = bufs.floats(r, &s.id, &[n, 4, 4])?;
                bone_samples.push(BoneSamples {
                    object: s.object.clone().unwrap_or_default(),
                    frames,
                    bones: s.bones.clone(),
                    armature_from_bone: chunk_poses(&v, n as usize, &s.id)?,
                });
            }
            "camera" => {
                let r = s
                    .matrix_world
                    .as_ref()
                    .ok_or_else(|| bad("camera samples lack matrix_world"))?;
                check_len0(r, nf, &s.id)?;
                let v = bufs.floats(r, &s.id, &[4, 4])?;
                let poses = chunk_poses(&v, 1, &s.id)?
                    .into_iter()
                    .flatten()
                    .collect::<Vec<_>>();
                let lens = match &s.lens_mm {
                    Some(l) => {
                        check_len0(l, nf, &s.id)?;
                        bufs.floats(l, &s.id, &[])?
                    }
                    None => Vec::new(),
                };
                cam_samples.insert(s.object.clone().unwrap_or_default(), (frames, poses, lens));
            }
            other => warnings.push(LoadWarning {
                code: "UNKNOWN_SAMPLE_KIND".into(),
                subject: s.id.clone(),
                message: format!("sample kind {other:?} ignored"),
            }),
        }
    }

    let cameras = m
        .cameras
        .iter()
        .map(|c| {
            let pose = Affine::from_m16(&c.matrix_world, &c.object)?.pose;
            let (frames, world_per_frame, lens_per_frame) =
                cam_samples.remove(&c.object).unwrap_or_default();
            let pct = f64::from(c.resolution_percentage) / 100.0;
            Ok(CameraDump {
                object: c.object.clone(),
                is_scene_camera: c.is_scene_camera,
                projection: c.kind.clone(),
                lens_mm: c.lens_mm,
                sensor_width_mm: c.sensor_width_mm,
                sensor_height_mm: c.sensor_height_mm,
                sensor_fit: c.sensor_fit.clone(),
                shift: c.shift,
                clip_m: c.clip_m,
                ortho_scale_m: c.ortho_scale_m,
                resolution: [
                    (f64::from(c.resolution[0]) * pct).round() as u32,
                    (f64::from(c.resolution[1]) * pct).round() as u32,
                ],
                pixel_aspect: c.pixel_aspect,
                pose,
                frames,
                world_per_frame,
                lens_per_frame,
            })
        })
        .collect::<Result<Vec<_>>>()?;
    let lights = m
        .lights
        .iter()
        .map(|l| {
            let lx = extra.lights.get(&l.object);
            let aff = Affine::from_m16(&l.matrix_world, &l.object)?;
            Ok(LightDump {
                object: l.object.clone(),
                kind: l.kind.clone(),
                color: l.color,
                energy: l.energy,
                pose: aff.pose,
                object_scale: [aff.k[0][0], aff.k[1][1], aff.k[2][2]],
                spread_rad: lx.and_then(|x| x.spread_rad),
                spot_square: lx.is_some_and(|x| x.spot_square),
                size_m: l.size_m,
                size_y_m: l.size_y_m,
                spot_size_rad: l.spot_size_rad,
                spot_blend: l.spot_blend,
                shape: lx.and_then(|x| x.shape.clone()),
                sun_angle_rad: l.angle_rad,
                radius_m: l.shadow_soft_size_m,
                exposure: lx.map_or(0.0, |x| x.exposure),
                normalize: lx.is_none_or(|x| x.normalize),
                temperature_color: lx.and_then(|x| x.temperature_color),
                visible_render: lx.is_none_or(|x| x.visible_render),
            })
        })
        .collect::<Result<Vec<_>>>()?;

    Ok(LoadedScene {
        meta,
        objects,
        skinned,
        rigs,
        rig_extras,
        cameras,
        lights,
        object_samples,
        sample_frames,
        bone_samples,
        warnings,
        materials: extra.materials,
        world: extra.world,
        surface: None,
    })
}

/// Sampled camera frames, world poses and focal lengths.
type CamSeries = (Vec<i32>, Vec<Pose>, Vec<f64>);

fn check_len0(r: &schema::BufRef, nf: u64, what: &str) -> Result<()> {
    if r.shape.first().copied() != Some(nf) {
        return Err(bad(format!("{what}: frame count mismatch")));
    }
    Ok(())
}

/// `v` is `[F, n, 4, 4]` row-major; returns rigid poses `[F][n]`.
fn chunk_poses(v: &[f64], n: usize, what: &str) -> Result<Vec<Vec<Pose>>> {
    if n == 0 {
        return Ok(Vec::new());
    }
    v.chunks_exact(16 * n)
        .map(|f| {
            f.chunks_exact(16)
                .map(|m| Affine::from_m16(m, what).map(|a| a.pose))
                .collect()
        })
        .collect()
}

fn decode_mesh(bufs: &Buffers, me: &schema::MeshEntry) -> Result<(Vec<V3>, Vec<[u32; 3]>)> {
    let p = bufs.floats(&me.positions, &me.id, &[3])?;
    let t = bufs.ints(&me.triangles, &me.id, &[3])?;
    let verts: Vec<V3> = p
        .chunks_exact(3)
        .map(|c| V3::new(c[0], c[1], c[2]))
        .collect();
    let tris = to_tris(&t, verts.len(), &me.id)?;
    Ok((verts, tris))
}

fn to_tris(t: &[i64], nv: usize, what: &str) -> Result<Vec<[u32; 3]>> {
    t.chunks_exact(3)
        .map(|c| {
            let mut out = [0u32; 3];
            for (o, &i) in out.iter_mut().zip(c) {
                if i < 0 || i as usize >= nv {
                    return Err(bad(format!("{what}: triangle index out of range")));
                }
                *o = i as u32;
            }
            Ok(out)
        })
        .collect()
}

fn decode_skin(bufs: &Buffers, s: &schema::SkinEntry) -> Result<SkinnedMesh> {
    let p = bufs.floats(&s.rest_positions, &s.id, &[3])?;
    let rest_positions: Vec<V3> = p
        .chunks_exact(3)
        .map(|c| V3::new(c[0], c[1], c[2]))
        .collect();
    let tris = to_tris(
        &bufs.ints(&s.triangles, &s.id, &[3])?,
        rest_positions.len(),
        &s.id,
    )?;
    let k = s.max_influences;
    if k == 0 && !rest_positions.is_empty() {
        return Ok(SkinnedMesh {
            object: s.mesh_object.clone(),
            armature: s.armature.clone(),
            joint_names: s.joint_names.clone(),
            influences: vec![Vec::new(); rest_positions.len()],
            rest_positions,
            tris,
            ..SkinnedMesh::empty_extras(s)
        });
    }
    let idx = bufs.ints(&s.joint_index, &s.id, &[k])?;
    let w = bufs.floats(&s.joint_weight, &s.id, &[k])?;
    if idx.len() != rest_positions.len() * k as usize || w.len() != idx.len() {
        return Err(bad(format!(
            "{}: weight arrays do not match the vertex count",
            s.id
        )));
    }
    let nj = s.joint_names.len() as i64;
    let mut influences = Vec::with_capacity(rest_positions.len());
    for (ic, wc) in idx.chunks_exact(k as usize).zip(w.chunks_exact(k as usize)) {
        let mut v = Vec::new();
        for (&i, &wt) in ic.iter().zip(wc) {
            if i < 0 || wt <= 0.0 {
                continue;
            }
            if i >= nj {
                return Err(bad(format!("{}: joint index out of range", s.id)));
            }
            v.push((i as u16, wt as f32));
        }
        influences.push(v);
    }
    Ok(SkinnedMesh {
        rest_positions,
        tris,
        influences,
        ..SkinnedMesh::empty_extras(s)
    })
}

impl SkinnedMesh {
    /// Binding facts with every optional render extra at its "not exported" value.
    fn empty_extras(s: &schema::SkinEntry) -> Self {
        Self {
            object: s.mesh_object.clone(),
            armature: s.armature.clone(),
            joint_names: s.joint_names.clone(),
            rest_positions: Vec::new(),
            tris: Vec::new(),
            influences: Vec::new(),
            material_slots: Vec::new(),
            tri_material: Vec::new(),
            tri_smooth: None,
            visible_render: true,
            preserve_volume: false,
            use_bone_envelopes: false,
            modifiers_after: Vec::new(),
            modifiers_before: Vec::new(),
            shape_keys: 0,
            parented_to_armature: false,
        }
    }
}

// ---------------------------------------------------------------------------------------
// Render extras: optional keys read from the raw manifest.
// ---------------------------------------------------------------------------------------

#[expect(
    clippy::rc_buffer,
    reason = "shared with `LoadedMesh`, whose fields are `Arc<Vec<_>>`"
)]
struct MeshExtras {
    tri_material: Arc<Vec<u16>>,
    tri_smooth: Option<Arc<Vec<bool>>>,
    n_sharp_edges: u64,
    custom_normals: bool,
}

struct SkinExtras {
    tri_material: Vec<u16>,
    tri_smooth: Option<Vec<bool>>,
    preserve_volume: bool,
    use_bone_envelopes: bool,
    modifiers_after: Vec<String>,
    modifiers_before: Vec<String>,
    shape_keys: u64,
}

struct LightExtras {
    shape: Option<String>,
    spread_rad: Option<f64>,
    spot_square: bool,
    exposure: f64,
    normalize: bool,
    temperature_color: Option<[f64; 3]>,
    visible_render: bool,
}

#[derive(Default)]
struct RenderExtras {
    meshes: BTreeMap<String, MeshExtras>,
    skins: BTreeMap<String, SkinExtras>,
    lights: BTreeMap<String, LightExtras>,
    render_visible: BTreeMap<String, bool>,
    bbones: BTreeMap<String, BTreeMap<String, u32>>,
    materials: Vec<MaterialDump>,
    world: Option<WorldDump>,
}

fn jf(v: &serde_json::Value, k: &str) -> Option<f64> {
    v.get(k).and_then(serde_json::Value::as_f64)
}

fn jb(v: &serde_json::Value, k: &str) -> Option<bool> {
    v.get(k).and_then(serde_json::Value::as_bool)
}

fn js(v: &serde_json::Value, k: &str) -> Option<String> {
    v.get(k).and_then(|x| x.as_str()).map(str::to_string)
}

fn jstrs(v: &serde_json::Value, k: &str) -> Vec<String> {
    v.get(k)
        .and_then(|x| x.as_array())
        .map(|a| {
            a.iter()
                .filter_map(|s| s.as_str().map(str::to_string))
                .collect()
        })
        .unwrap_or_default()
}

fn jrgb(v: &serde_json::Value, k: &str) -> Option<[f64; 3]> {
    let a = v.get(k)?.as_array()?;
    if a.len() < 3 {
        return None;
    }
    Some([a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?])
}

fn jbuf(v: &serde_json::Value, k: &str) -> Result<Option<schema::BufRef>> {
    match v.get(k) {
        None | Some(serde_json::Value::Null) => Ok(None),
        Some(x) => Ok(Some(serde_json::from_value(x.clone())?)),
    }
}

/// `<u2 [T]` buffer as u16 values, checked against the triangle count.
fn tri_u16(bufs: &Buffers, r: &schema::BufRef, n_tris: usize, what: &str) -> Result<Vec<u16>> {
    let v = bufs.ints(r, what, &[])?;
    if v.len() != n_tris {
        return Err(bad(format!("{what}: per-triangle array length mismatch")));
    }
    v.into_iter()
        .map(|x| u16::try_from(x).map_err(|_| bad(format!("{what}: value out of range"))))
        .collect()
}

impl RenderExtras {
    fn read(raw: &serde_json::Value, bufs: &Buffers) -> Result<Self> {
        let mut out = Self::default();
        let arr = |k: &str| {
            raw.get(k)
                .and_then(|x| x.as_array())
                .cloned()
                .unwrap_or_default()
        };
        for o in arr("objects") {
            if let (Some(n), Some(v)) = (js(&o, "name"), jb(&o, "visible_render_effective")) {
                out.render_visible.insert(n, v);
            }
        }
        for a in arr("armatures") {
            let Some(obj) = js(&a, "object") else {
                continue;
            };
            let mut segs = BTreeMap::new();
            for b in a
                .get("bones")
                .and_then(|x| x.as_array())
                .into_iter()
                .flatten()
            {
                let n = b
                    .get("bbone_segments")
                    .and_then(|x| x.as_u64())
                    .unwrap_or(1);
                if let (Some(name), true) = (js(b, "name"), n > 1) {
                    segs.insert(name, n as u32);
                }
            }
            out.bbones.insert(obj, segs);
        }
        for me in arr("meshes") {
            let (Some(id), Some(nt)) = (js(&me, "id"), me.get("n_tris").and_then(|x| x.as_u64()))
            else {
                continue;
            };
            let nt = nt as usize;
            let tri_material = match jbuf(&me, "tri_material")? {
                Some(r) => tri_u16(bufs, &r, nt, &id)?,
                None => Vec::new(),
            };
            let tri_smooth = match jbuf(&me, "tri_smooth")? {
                Some(r) => Some(Arc::new(
                    tri_u16(bufs, &r, nt, &id)?
                        .into_iter()
                        .map(|x| x != 0)
                        .collect(),
                )),
                None => None,
            };
            out.meshes.insert(
                id,
                MeshExtras {
                    tri_material: Arc::new(tri_material),
                    tri_smooth,
                    n_sharp_edges: me
                        .get("n_sharp_edges")
                        .and_then(|x| x.as_u64())
                        .unwrap_or(0),
                    custom_normals: jb(&me, "custom_normals").unwrap_or(false),
                },
            );
        }
        for sk in arr("skins") {
            let (Some(obj), Some(nt)) = (
                js(&sk, "mesh_object"),
                sk.get("n_tris").and_then(|x| x.as_u64()),
            ) else {
                continue;
            };
            let nt = nt as usize;
            let tri_material = match jbuf(&sk, "tri_material")? {
                Some(r) => tri_u16(bufs, &r, nt, &obj)?,
                None => Vec::new(),
            };
            let tri_smooth = match jbuf(&sk, "tri_smooth")? {
                Some(r) => Some(
                    tri_u16(bufs, &r, nt, &obj)?
                        .into_iter()
                        .map(|x| x != 0)
                        .collect(),
                ),
                None => None,
            };
            out.skins.insert(
                obj,
                SkinExtras {
                    tri_material,
                    tri_smooth,
                    preserve_volume: jb(&sk, "preserve_volume").unwrap_or(false),
                    use_bone_envelopes: jb(&sk, "use_bone_envelopes").unwrap_or(false),
                    modifiers_after: jstrs(&sk, "modifiers_after"),
                    modifiers_before: jstrs(&sk, "modifiers_before"),
                    shape_keys: sk.get("shape_keys").and_then(|x| x.as_u64()).unwrap_or(0),
                },
            );
        }
        for l in arr("lights") {
            let Some(obj) = js(&l, "object") else {
                continue;
            };
            let temperature_color = if jb(&l, "use_temperature").unwrap_or(false) {
                jrgb(&l, "temperature_color")
            } else {
                None
            };
            out.lights.insert(
                obj,
                LightExtras {
                    shape: js(&l, "shape"),
                    spread_rad: jf(&l, "spread_rad"),
                    spot_square: jb(&l, "use_square").unwrap_or(false),
                    exposure: jf(&l, "exposure").unwrap_or(0.0),
                    normalize: jb(&l, "normalize").unwrap_or(true),
                    temperature_color,
                    visible_render: jb(&l, "visible_render").unwrap_or(true),
                },
            );
        }
        for m in arr("materials") {
            let Some(name) = js(&m, "name") else {
                continue;
            };
            let bc = m
                .get("base_color_linear")
                .and_then(|x| x.as_array())
                .map(|a| {
                    a.iter()
                        .filter_map(serde_json::Value::as_f64)
                        .collect::<Vec<_>>()
                })
                .unwrap_or_default();
            let bcol = [
                bc.first().copied().unwrap_or(0.8),
                bc.get(1).copied().unwrap_or(0.8),
                bc.get(2).copied().unwrap_or(0.8),
                bc.get(3).copied().unwrap_or(1.0),
            ];
            let has_shading = m.get("surface_node").is_some();
            out.materials.push(MaterialDump {
                name,
                base_color: bcol,
                base_color_source: js(&m, "base_color_source").unwrap_or_default(),
                metallic: jf(&m, "metallic").unwrap_or(0.0),
                roughness: jf(&m, "roughness").unwrap_or(0.5),
                surface_node: js(&m, "surface_node"),
                emission: jrgb(&m, "emission_linear").unwrap_or([0.0; 3]),
                alpha: jf(&m, "alpha").unwrap_or(1.0),
                transmission: jf(&m, "transmission").unwrap_or(0.0),
                linked_inputs: jstrs(&m, "linked_inputs"),
                node_types: jstrs(&m, "node_types"),
                surface_color: jrgb(&m, "surface_color"),
                surface_roughness: jf(&m, "surface_roughness"),
                lobes: m
                    .get("lobes")
                    .and_then(|x| x.as_object())
                    .map(|o| {
                        o.iter()
                            .filter_map(|(k, v)| v.as_f64().map(|f| (k.clone(), f)))
                            .collect()
                    })
                    .unwrap_or_default(),
                has_shading,
            });
        }
        if let Some(w) = raw.get("world").filter(|w| w.is_object()) {
            out.world = Some(WorldDump {
                name: js(w, "name").unwrap_or_default(),
                color: jrgb(w, "color").unwrap_or([0.0; 3]),
                surface_node: js(w, "surface_node"),
                background_color: jrgb(w, "background_color"),
                background_strength: jf(w, "background_strength"),
                linked_inputs: jstrs(w, "linked_inputs"),
                node_types: jstrs(w, "node_types"),
            });
        }
        Ok(out)
    }
}

fn rig_dump(a: &schema::ArmatureEntry) -> Result<(RigDump, RigExtras)> {
    let q = a.world_rigid.rotation_wxyz;
    let world = Pose::from_parts(
        V3::from_array(a.world_rigid.location_m),
        Quat::from_xyzw(q[1], q[2], q[3], q[0]).normalize(),
    );
    let mut bones = Vec::with_capacity(a.bones.len());
    for b in &a.bones {
        let rest = Affine::from_m16(&b.matrix_local, &b.name)?.pose;
        bones.push(RigBone {
            name: b.name.clone(),
            parent: b.parent.clone(),
            head: V3::from_array(b.head_m),
            tail: V3::from_array(b.tail_m),
            rest,
            use_deform: b.use_deform,
            has_constraints: !b.constraints.is_empty(),
            skin_volume: b.capsule.as_ref().map(|c| c.volume_m3),
            skin_radius: b.capsule.as_ref().map(|c| c.radius_m),
        });
    }
    let family = a.rig_family.as_ref();
    let rig = RigDump {
        object: a.object.clone(),
        world_from_armature: world,
        bones,
        sole_points: a
            .sole_points
            .iter()
            .map(|s| (s.bone.clone(), V3::from_array(s.point_m)))
            .collect(),
        family_hint: family
            .map(|f| f.guess.clone())
            .filter(|g| !g.is_empty() && g != "GENERIC"),
    };
    let extra = RigExtras {
        object: a.object.clone(),
        armature_unit_m: a.armature_unit_m,
        uniform_scale: a.uniform_scale,
        object_scale: V3::from_array(a.object_scale),
        rest_fingerprint: a.rest_fingerprint.clone(),
        control_rig: family.is_some_and(|f| f.control_rig),
        family_score: family.map_or(0.0, |f| f.score),
        skins: a.skins.clone(),
        bbone_segments: BTreeMap::new(),
    };
    Ok((rig, extra))
}

/// A 4×4 affine split as `A = R · K` (Gram-Schmidt / QR): `R` a proper rotation, `K`
/// upper-triangular carrying scale, shear and (when `det < 0`) the mirror.
pub struct Affine {
    pub pose: Pose,
    /// Rows of `K`.
    pub k: [[f64; 3]; 3],
    pub mirrored: bool,
    pub degenerate: bool,
}

impl Affine {
    /// From a row-major 4×4 (translation in metres).
    pub fn from_m16(m: &[f64], what: &str) -> Result<Self> {
        if m.len() != 16 || m.iter().any(|x| !x.is_finite()) {
            return Err(bad(format!("{what}: matrix must be 16 finite numbers")));
        }
        let col = |c: usize| V3::new(m[c], m[4 + c], m[8 + c]);
        let (a0, a1, a2) = (col(0), col(1), col(2));
        let t = V3::new(m[3], m[7], m[11]);
        let det = a0.dot(a1.cross(a2));
        let n0 = a0.length();
        let degenerate = n0 < 1e-12 || det.abs() < 1e-18;
        if degenerate {
            return Ok(Self {
                pose: Pose::from_parts(t, Quat::IDENTITY),
                k: [[0.0; 3]; 3],
                mirrored: false,
                degenerate,
            });
        }
        let r0 = a0 / n0;
        let u1 = a1 - r0 * r0.dot(a1);
        let n1 = u1.length();
        if n1 < 1e-12 {
            return Ok(Self {
                pose: Pose::from_parts(t, Quat::IDENTITY),
                k: [[0.0; 3]; 3],
                mirrored: false,
                degenerate: true,
            });
        }
        let r1 = u1 / n1;
        let r2 = r0.cross(r1);
        let rot = M3::from_cols(r0, r1, r2);
        let q = Quat::from_mat3(&rot).normalize();
        let k = [
            [r0.dot(a0), r0.dot(a1), r0.dot(a2)],
            [0.0, r1.dot(a1), r1.dot(a2)],
            [0.0, 0.0, r2.dot(a2)],
        ];
        Ok(Self {
            pose: Pose::from_parts(t, q),
            k,
            mirrored: det < 0.0,
            degenerate: false,
        })
    }

    /// Sharing key: `K` quantised to 1e-6. Blender stores matrices in single precision, so
    /// equal scales come back differing by ~1e-7; instances whose `K` matches to 1e-6 share
    /// the first one's geometry (≤ 1 µm per metre of extent).
    fn k_key(&self) -> [i64; 9] {
        let mut out = [0i64; 9];
        for (i, v) in self.k.iter().flatten().enumerate() {
            out[i] = (v * 1e6).round() as i64;
        }
        out
    }

    fn apply_k(&self, v: V3) -> V3 {
        let k = &self.k;
        V3::new(
            k[0][0] * v.x + k[0][1] * v.y + k[0][2] * v.z,
            k[1][1] * v.y + k[1][2] * v.z,
            k[2][2] * v.z,
        )
    }

    fn local_mesh(&self, verts: &[V3], tris: &[[u32; 3]]) -> TriMeshData {
        let verts: Vec<V3> = verts.iter().map(|&v| self.apply_k(v)).collect();
        let tris: Vec<[u32; 3]> = if self.mirrored {
            tris.iter().map(|t| [t[0], t[2], t[1]]).collect()
        } else {
            tris.to_vec()
        };
        let watertight = closed_and_oriented(&tris);
        TriMeshData {
            verts,
            tris,
            watertight,
        }
    }
}

/// Every directed edge occurs exactly once and its reverse exactly once, and no triangle
/// repeats a vertex: the surface is closed, manifold and consistently oriented.
pub fn closed_and_oriented(tris: &[[u32; 3]]) -> bool {
    if tris.is_empty() {
        return false;
    }
    let mut edges: BTreeMap<(u32, u32), u32> = BTreeMap::new();
    for t in tris {
        if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] {
            return false;
        }
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let c = edges.entry((a, b)).or_insert(0);
            *c += 1;
            if *c > 1 {
                return false;
            }
        }
    }
    edges.keys().all(|&(a, b)| edges.contains_key(&(b, a)))
}

#[cfg(test)]
mod tests {
    use super::{closed_and_oriented, Affine};
    use crate::math::V3;

    #[test]
    fn affine_split_recovers_scale_and_mirror() {
        // Rotation 90° about Z, scale (2, 3, -1), translation (1, 2, 3).
        let m = [
            0.0, -3.0, 0.0, 1.0, //
            2.0, 0.0, 0.0, 2.0, //
            0.0, 0.0, -1.0, 3.0, //
            0.0, 0.0, 0.0, 1.0,
        ];
        let a = Affine::from_m16(&m, "t").expect("valid matrix");
        assert!(a.mirrored);
        let p = V3::new(0.3, -0.7, 1.1);
        let world = a.pose.transform_point(a.apply_k(p));
        let want = V3::new(-3.0 * p.y + 1.0, 2.0 * p.x + 2.0, -p.z + 3.0);
        assert!((world - want).length() < 1e-12, "{world:?} vs {want:?}");
    }

    #[test]
    fn closed_check() {
        let tet = [[0, 2, 1], [0, 1, 3], [1, 2, 3], [0, 3, 2]];
        assert!(closed_and_oriented(&tet));
        let open = [[0, 2, 1], [0, 1, 3], [1, 2, 3]];
        assert!(!closed_and_oriented(&open));
        let flipped = [[0, 1, 2], [0, 1, 3], [1, 2, 3], [0, 3, 2]];
        assert!(!closed_and_oriented(&flipped));
    }
}
