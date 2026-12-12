//! Producer side of the [`crate::film`] contract: a pulled Blender scene plus engine results
//! (simulated prop trajectories, planned character motion) → one renderer-ready
//! [`FrameScene`] per frame.
//!
//! - [`skin`]: linear-blend skinning of pulled skinned meshes from a [`PoseFrame`] or from
//!   Blender's sampled bones.
//! - [`FrameBuilder`]: rigid meshes posed (static ones built once and shared), characters
//!   skinned, materials, lights, world and camera converted, every approximation noted.
//! - [`raster`]: a dependency-free z-buffered ID/depth rasteriser over a `FrameScene`.
//! - [`shade`]: material, light and world conversions (unit table in its docs).
//!
//! Object IDs are assigned once per builder: every renderable mesh object of the scene
//! (rigid and skinned) sorted by name gets `1, 2, …`, so IDs are stable across frames.

pub mod camera;
mod mesh;
pub mod raster;
pub mod shade;
pub mod skin;
pub mod soft;

use std::collections::BTreeMap;
use std::sync::Arc;

use crate::bridge::load::{LoadedObject, LoadedScene, SkinnedMesh};
use crate::film::{FilmCamera, FrameMesh, FrameScene, SurfaceMaterial};
use crate::math::{Pose, V3};
use crate::skeleton::{Character, PoseFrame, RigDump};
use crate::types::Trajectory;
use crate::{Result, WorldError};

use mesh::ShadeLayout;
pub use skin::{RigPose, Skinned, Skinner};

/// Builder options. `Default` gives Blender's own render visibility and the pulled
/// animation for anything the engine does not drive.
#[derive(Clone, Debug)]
pub struct Options {
    /// Also emit objects and lights that are disabled for rendering.
    pub include_hidden: bool,
    /// Host frame of `object_poses.frames[0]`; `None` → the scene's `frame_start`.
    pub trajectory_frame_start: Option<i32>,
    /// Pose objects the engine does not drive from the pull's sampled animation.
    pub use_pulled_animation: bool,
    /// Pose armatures without a given character pose from the pull's sampled bones.
    pub use_pulled_bones: bool,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            include_hidden: false,
            trajectory_frame_start: None,
            use_pulled_animation: true,
            use_pulled_bones: true,
        }
    }
}

/// Which camera renders the frame.
#[derive(Clone, Debug)]
pub enum CameraChoice {
    /// The scene's active camera (else the first camera by name).
    Scene,
    /// A camera object by name.
    Named(String),
    /// A camera supplied by the caller (planned shots).
    Explicit(FilmCamera),
}

/// Per-frame inputs.
#[derive(Clone, Debug)]
pub struct FrameInputs<'a> {
    /// Host-timeline frame number.
    pub frame: i32,
    /// Simulated or planned rigid poses: column `i` is object `names[i]`, pose of the
    /// object's local frame (the frame of [`LoadedObject::mesh`]); row `frame - start`
    /// with `start` = [`Options::trajectory_frame_start`]. Rows outside the range clamp to
    /// the nearest row (noted).
    pub object_poses: Option<&'a Trajectory>,
    /// Characters to skin, matched to armatures by `Character::name`.
    pub characters: &'a [(&'a Character, &'a PoseFrame)],
    pub camera: CameraChoice,
}

#[expect(
    clippy::rc_buffer,
    reason = "shared with `film::FrameMesh`, whose fields are `Arc<Vec<_>>`"
)]
struct RigidEntry {
    name: String,
    object_id: u32,
    layout: ShadeLayout,
    /// Local positions after the shading split.
    local: Vec<V3>,
    local_normals: Option<Vec<[f32; 3]>>,
    tri_material: Arc<Vec<u32>>,
    rest: Pose,
    /// World data at `rest`, shared by every frame that leaves the object there.
    rest_positions: Arc<Vec<[f32; 3]>>,
    rest_normals: Option<Arc<Vec<[f32; 3]>>>,
    /// Column in the pulled object samples, when the object is sampled and moves.
    sample_col: Option<usize>,
    /// film/2 per-corner attributes (materials track).
    surface: Option<mesh::CornerSurface>,
}

#[expect(
    clippy::rc_buffer,
    reason = "shared with `film::FrameMesh`, whose fields are `Arc<Vec<_>>`"
)]
struct SkinEntry {
    object_id: u32,
    skinner: Skinner,
    rig: usize,
    layout: ShadeLayout,
    tri_material: Arc<Vec<u32>>,
}

/// Builds [`FrameScene`]s for one pulled scene. Cheap per frame: static geometry is
/// transformed once at construction and shared through `Arc`s.
pub struct FrameBuilder<'s> {
    scene: &'s LoadedScene,
    opts: Options,
    rigid: Vec<RigidEntry>,
    skins: Vec<SkinEntry>,
    materials: Vec<SurfaceMaterial>,
    lights_notes: Vec<String>,
    /// Notes that hold for every frame (material approximations, ignored modifiers...).
    static_notes: Vec<String>,
    world: crate::film::WorldLight,
}

fn to_f32(v: V3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

fn rotate_normals(q: &Pose, n: &[[f32; 3]]) -> Vec<[f32; 3]> {
    n.iter()
        .map(|a| to_f32(q.rotation * V3::new(f64::from(a[0]), f64::from(a[1]), f64::from(a[2]))))
        .collect()
}

/// Material slot list + per-triangle slot index → scene material indices.
#[expect(
    clippy::rc_buffer,
    reason = "shared with `film::FrameMesh`, whose fields are `Arc<Vec<_>>`"
)]
fn tri_materials(
    slots: &[Option<String>],
    tri_slot: &[u16],
    n_tris: usize,
    index: &BTreeMap<String, u32>,
    default_grey: u32,
) -> Arc<Vec<u32>> {
    let slot_mat: Vec<u32> = slots
        .iter()
        .map(|s| {
            s.as_ref()
                .and_then(|n| index.get(n).copied())
                .unwrap_or(default_grey)
        })
        .collect();
    if slot_mat.is_empty() {
        return Arc::new(vec![default_grey]);
    }
    if slot_mat.len() == 1 || tri_slot.len() != n_tris {
        return Arc::new(vec![slot_mat[0]]);
    }
    // Blender clamps out-of-range material indices to the last slot.
    let per: Vec<u32> = tri_slot
        .iter()
        .map(|&i| slot_mat[usize::from(i).min(slot_mat.len() - 1)])
        .collect();
    if per.iter().all(|&m| m == per[0]) {
        Arc::new(vec![per[0]])
    } else {
        Arc::new(per)
    }
}

impl<'s> FrameBuilder<'s> {
    pub fn new(scene: &'s LoadedScene, opts: Options) -> Result<Self> {
        let mut static_notes: Vec<String> = Vec::new();

        // Materials: every pulled material, then one default grey for empty slots.
        let mut materials: Vec<SurfaceMaterial> = Vec::new();
        let mut mat_index: BTreeMap<String, u32> = BTreeMap::new();
        for m in &scene.materials {
            let mut sm = shade::map_material(m);
            shade::apply_surface(&mut sm, scene.surface.as_deref()); // film/2 (materials)
            if let crate::types::Provenance::Estimated { reason } = &sm.how {
                static_notes.push(format!("MATERIAL_ESTIMATED:{}:{reason}", m.name));
            }
            mat_index.insert(m.name.clone(), materials.len() as u32);
            materials.push(sm);
        }
        let default_grey = materials.len() as u32;
        materials.push(SurfaceMaterial::default_grey("forma_default_grey"));

        // Object IDs over every renderable mesh object, sorted by name.
        let visible = |renders: bool| opts.include_hidden || renders;
        let rigid_objs: Vec<&LoadedObject> = scene
            .objects
            .iter()
            .filter(|o| visible(o.render_visible && o.visible_render))
            .collect();
        let skin_objs: Vec<&SkinnedMesh> = scene
            .skinned
            .iter()
            .filter(|s| visible(s.visible_render))
            .collect();
        let mut names: Vec<&str> = rigid_objs
            .iter()
            .map(|o| o.name.as_str())
            .chain(skin_objs.iter().map(|s| s.object.as_str()))
            .collect();
        names.sort_unstable();
        names.dedup();
        let id_of: BTreeMap<&str, u32> = names
            .iter()
            .enumerate()
            .map(|(i, n)| (*n, i as u32 + 1))
            .collect();
        let hidden = scene.objects.len() - rigid_objs.len() + scene.skinned.len() - skin_objs.len();
        if hidden > 0 {
            static_notes.push(format!("HIDDEN_FROM_RENDER_EXCLUDED:{hidden}"));
        }

        let sample_cols: BTreeMap<&str, usize> = scene
            .object_samples
            .as_ref()
            .map(|t| {
                t.names
                    .iter()
                    .enumerate()
                    .map(|(i, n)| (n.as_str(), i))
                    .collect()
            })
            .unwrap_or_default();

        let mut rigid = Vec::with_capacity(rigid_objs.len());
        for o in rigid_objs {
            let mesh = &o.mesh;
            let smooth = o.tri_smooth.as_deref().map(Vec::as_slice);
            if smooth.is_none() {
                static_notes.push(format!("SHADING_UNKNOWN_FLAT:{}", o.name));
            }
            if o.n_sharp_edges > 0 {
                static_notes.push(format!(
                    "SHARP_EDGES_NOT_SPLIT:{}:{}",
                    o.name, o.n_sharp_edges
                ));
            }
            if o.custom_normals {
                static_notes.push(format!("CUSTOM_NORMALS_IGNORED:{}", o.name));
            }
            let layout = ShadeLayout::new(mesh.verts.len(), &mesh.tris, smooth, false);
            let local = layout.expand(&mesh.verts);
            let local_normals = layout.normals(&local);
            let tri_material = tri_materials(
                &o.material_slots,
                &o.tri_material,
                mesh.tris.len(),
                &mat_index,
                default_grey,
            );
            let rest = o.pose;
            let rest_positions = Arc::new(
                local
                    .iter()
                    .map(|v| to_f32(rest.transform_point(*v)))
                    .collect(),
            );
            let rest_normals = local_normals
                .as_ref()
                .map(|n| Arc::new(rotate_normals(&rest, n)));
            let sample_col = sample_cols.get(o.name.as_str()).copied().filter(|&c| {
                scene.object_samples.as_ref().is_some_and(|t| {
                    t.frames.iter().any(|row| {
                        row.get(c).is_some_and(|p| {
                            (p.translation - rest.translation).length() > 1e-9
                                || p.rotation.dot(rest.rotation).abs() < 1.0 - 1e-12
                        })
                    })
                })
            });
            let surface = scene.surface.as_deref().and_then(|sd| {
                let c = sd.corners.get(&o.mesh_id)?;
                let (cs, codes) =
                    mesh::CornerSurface::new(c, sd.objects.get(&o.name), &sd.uv_names, &rest);
                static_notes.extend(codes.iter().map(|c| format!("MESH_SURFACE:{}:{c}", o.name)));
                Some(cs)
            });
            rigid.push(RigidEntry {
                surface,
                name: o.name.clone(),
                object_id: id_of[o.name.as_str()],
                layout,
                local,
                local_normals,
                tri_material,
                rest,
                rest_positions,
                rest_normals,
                sample_col,
            });
        }

        let mut skins = Vec::with_capacity(skin_objs.len());
        for s in skin_objs {
            let Some(rig) = scene.rigs.iter().position(|r| r.object == s.armature) else {
                static_notes.push(format!(
                    "SKIN_WITHOUT_RIG:{}:{} not pulled",
                    s.object, s.armature
                ));
                continue;
            };
            let mut skinner = Skinner::new(s, &scene.rigs[rig])?;
            if let Some(x) = scene.rig_extras.get(rig) {
                skinner.note_bbones(&scene.rigs[rig], &x.bbone_segments);
            }
            static_notes.extend(skinner.notes.iter().cloned());
            if !s.modifiers_before.is_empty() {
                static_notes.push(format!(
                    "SKIN_MODIFIERS_BEFORE_IGNORED:{}:{}",
                    s.object,
                    s.modifiers_before.join(",")
                ));
            }
            if !s.parented_to_armature {
                static_notes.push(format!(
                    "SKIN_NOT_PARENTED:{}: mesh assumed to keep its pulled offset to {}",
                    s.object, s.armature
                ));
            }
            if let Some(x) = scene.rig_extras.get(rig) {
                if !x.uniform_scale {
                    static_notes.push(format!(
                        "SKIN_NONUNIFORM_ARMATURE_SCALE:{}: skinned with a uniform scale",
                        s.object
                    ));
                }
            }
            let smooth = s.tri_smooth.as_deref();
            let layout = ShadeLayout::new(s.rest_positions.len(), &s.tris, smooth, true);
            let tri_material = tri_materials(
                &s.material_slots,
                &s.tri_material,
                s.tris.len(),
                &mat_index,
                default_grey,
            );
            skins.push(SkinEntry {
                object_id: id_of[s.object.as_str()],
                skinner,
                rig,
                layout,
                tri_material,
            });
        }

        let mut lights_notes = Vec::new();
        let mut world = shade::map_world(scene.world.as_ref(), &mut lights_notes);
        shade::apply_environment(&mut world, scene.surface.as_deref(), &mut lights_notes); // film/2
        static_notes.sort();
        static_notes.dedup();
        Ok(Self {
            scene,
            opts,
            rigid,
            skins,
            materials,
            lights_notes,
            static_notes,
            world,
        })
    }

    /// Object ID per mesh object name (stable for this builder).
    pub fn object_ids(&self) -> BTreeMap<String, u32> {
        self.rigid
            .iter()
            .map(|r| (r.name.clone(), r.object_id))
            .chain(
                self.skins
                    .iter()
                    .map(|s| (s.skinner.object.clone(), s.object_id)),
            )
            .collect()
    }

    fn pick_camera(
        &self,
        choice: &CameraChoice,
        frame: i32,
        notes: &mut Vec<String>,
    ) -> Result<FilmCamera> {
        let cams = &self.scene.cameras;
        let dump = match choice {
            CameraChoice::Explicit(c) => return Ok(c.clone()),
            CameraChoice::Named(n) => cams
                .iter()
                .find(|c| &c.object == n)
                .ok_or_else(|| WorldError::NotFound(format!("camera {n}")))?,
            CameraChoice::Scene => cams
                .iter()
                .find(|c| c.is_scene_camera)
                .or_else(|| cams.first())
                .ok_or_else(|| WorldError::NotFound("scene has no camera".into()))?,
        };
        camera::film_camera(dump, frame, notes)
    }

    /// Rigid pose of an object at `frame`: (pose, driven?) where driven means it may differ
    /// from the rest pose.
    fn object_pose(
        &self,
        r: &RigidEntry,
        frame: i32,
        poses: Option<&Trajectory>,
        notes: &mut Vec<String>,
    ) -> (Pose, bool) {
        if let Some(t) = poses {
            if let Some(col) = t.names.iter().position(|n| n == &r.name) {
                let start = self
                    .opts
                    .trajectory_frame_start
                    .unwrap_or(self.scene.meta.frame_start);
                let n = t.frames.len() as i64;
                if n > 0 {
                    let row = i64::from(frame) - i64::from(start);
                    let clamped = row.clamp(0, n - 1);
                    if clamped != row {
                        notes.push(format!(
                            "TRAJECTORY_CLAMPED:{}:frame {frame} outside rows 0..{n}",
                            r.name
                        ));
                    }
                    if let Some(p) = t.frames[clamped as usize].get(col) {
                        return (*p, true);
                    }
                }
            }
        }
        if self.opts.use_pulled_animation {
            if let (Some(col), Some(t)) = (r.sample_col, self.scene.object_samples.as_ref()) {
                if let Some(fi) = self.scene.sample_frames.iter().position(|&f| f == frame) {
                    if let Some(p) = t.frames.get(fi).and_then(|row| row.get(col)) {
                        return (*p, true);
                    }
                } else {
                    notes.push(format!(
                        "ANIMATION_FRAME_NOT_SAMPLED:{}:{frame}: pulled pose used",
                        r.name
                    ));
                }
            }
        }
        (r.rest, false)
    }

    /// Pulled sampled world pose of any object at `frame`.
    fn sampled_pose(&self, name: &str, frame: i32) -> Option<Pose> {
        if !self.opts.use_pulled_animation {
            return None;
        }
        let t = self.scene.object_samples.as_ref()?;
        let fi = self.scene.sample_frames.iter().position(|&f| f == frame)?;
        let col = t.names.iter().position(|n| n == name)?;
        t.frames.get(fi)?.get(col).copied()
    }

    /// Bone poses for a rig at `frame`, by priority: given character pose, pulled bone
    /// samples, rest at the pulled armature pose.
    fn rig_pose(
        &self,
        rig: &RigDump,
        frame: i32,
        characters: &[(&Character, &PoseFrame)],
        notes: &mut Vec<String>,
    ) -> Result<RigPose> {
        if let Some((ch, pf)) = characters.iter().find(|(c, _)| c.name == rig.object) {
            return RigPose::from_frame(rig, ch, pf);
        }
        // Armature object pose at this frame (sampled when animated).
        let root = self
            .sampled_pose(&rig.object, frame)
            .unwrap_or(rig.world_from_armature);
        if self.opts.use_pulled_bones {
            if let Some(bs) = self
                .scene
                .bone_samples
                .iter()
                .find(|b| b.object == rig.object && b.frames.contains(&frame))
            {
                return RigPose::from_samples(rig, bs, frame, root);
            }
        }
        notes.push(format!(
            "CHARACTER_AT_REST:{}: no pose given or sampled for frame {frame}",
            rig.object
        ));
        Ok(RigPose::rest(rig, root))
    }

    /// The snapshot for one frame.
    pub fn frame(&self, input: FrameInputs<'_>) -> Result<FrameScene> {
        let frame = input.frame;
        let mut notes: Vec<String> = Vec::new();
        let mut meshes = Vec::with_capacity(self.rigid.len() + self.skins.len());
        for r in &self.rigid {
            let (pose, driven) = self.object_pose(r, frame, input.object_poses, &mut notes);
            let (positions, normals) = if !driven {
                (
                    Arc::clone(&r.rest_positions),
                    r.rest_normals.as_ref().map(Arc::clone),
                )
            } else {
                (
                    Arc::new(
                        r.local
                            .iter()
                            .map(|v| to_f32(pose.transform_point(*v)))
                            .collect(),
                    ),
                    r.local_normals
                        .as_ref()
                        .map(|n| Arc::new(rotate_normals(&pose, n))),
                )
            };
            meshes.push(FrameMesh {
                name: r.name.clone(),
                object_id: r.object_id,
                positions,
                tris: Arc::clone(&r.layout.tris),
                normals,
                tri_material: Arc::clone(&r.tri_material),
                topology_key: r.layout.topology_key,
                deforming: driven,
                surface: r
                    .surface
                    .as_ref()
                    .map(|c| if driven { c.world(&pose) } else { c.rest() }),
            });
        }
        let mut poses: BTreeMap<usize, RigPose> = BTreeMap::new();
        for s in &self.skins {
            if let std::collections::btree_map::Entry::Vacant(e) = poses.entry(s.rig) {
                e.insert(self.rig_pose(
                    &self.scene.rigs[s.rig],
                    frame,
                    input.characters,
                    &mut notes,
                )?);
            }
            let rp = &poses[&s.rig];
            let p = s.skinner.positions_f64(rp)?;
            let p = s.layout.expand(&p);
            let normals = s.layout.normals(&p).map(Arc::new);
            meshes.push(FrameMesh {
                name: s.skinner.object.clone(),
                object_id: s.object_id,
                positions: Arc::new(p.iter().map(|v| to_f32(*v)).collect()),
                tris: Arc::clone(&s.layout.tris),
                normals,
                tri_material: Arc::clone(&s.tri_material),
                topology_key: s.layout.topology_key,
                deforming: true,
                surface: None,
            });
        }
        for (ch, _) in input.characters {
            if !self.scene.rigs.iter().any(|r| r.object == ch.name) {
                notes.push(format!("CHARACTER_WITHOUT_MESH:{}", ch.name));
            }
        }
        meshes.sort_by_key(|m| m.object_id);

        let mut lights = Vec::new();
        let mut light_notes = self.lights_notes.clone();
        for l in &self.scene.lights {
            if !(self.opts.include_hidden || l.visible_render) {
                continue;
            }
            let pose = self.sampled_pose(&l.object, frame).unwrap_or(l.pose);
            if let Some(x) = shade::map_light(l, pose, &mut light_notes) {
                lights.push(x);
            }
        }
        if lights.is_empty() && self.world.radiance == [0.0; 3] {
            light_notes.push("NO_LIGHT: no lights and a black world".into());
        }
        let camera = self.pick_camera(&input.camera, frame, &mut notes)?;
        let mut all = self.static_notes.clone();
        all.extend(light_notes);
        all.extend(notes);
        all.sort();
        all.dedup();
        Ok(FrameScene {
            frame,
            meshes,
            materials: self.materials.clone(),
            lights,
            world: self.world,
            camera,
            notes: all,
            images: shade::frame_images(self.scene.surface.as_deref()),
            environment: shade::frame_env(self.scene.surface.as_deref()),
            render_hints: self.scene.surface.as_ref().and_then(|s| s.hints),
        })
    }
}
