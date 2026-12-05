//! Linear-blend skinning of a pulled [`SkinnedMesh`].
//!
//! Blender's armature modifier (linear mode) moves a vertex `p` (armature space) to
//! `Σ wᵢ · Mᵢ · p / Σ wᵢ` with `Mᵢ = pose_matᵢ · rest_matᵢ⁻¹` over the deform bones named by
//! the vertex groups, and leaves vertices with no deform weight where they are. The world
//! position is then `world_from_armature · p'`. With the loader's metre-scaled armature
//! space (bone rests, rest positions and samples all carry `armature_unit_m`), the same
//! formula holds in metres with the rigid `world_from_armature`, so we skin directly in
//! world space: `Mᵢ = world_from_boneᵢ · rest_boneᵢ⁻¹`.
//!
//! Bone poses come from either
//! * a [`PoseFrame`] on a rig-built [`Character`] ([`RigPose::from_frame`]): joints take
//!   `Skeleton::fk`; every other bone (twist/helper/control bones, folded intermediates)
//!   follows its parent chain at its rest offset, which is exactly what `rig::build`
//!   assumes when it folds them; or
//! * Blender's own sampled bone matrices ([`RigPose::from_samples`]).

use std::collections::BTreeMap;

use crate::bridge::load::{BoneSamples, SkinnedMesh};
use crate::math::{Pose, M3, V3};
use crate::skeleton::{Character, PoseFrame, RigDump};
use crate::{Result, WorldError};

/// Rigid `world_from_bone` of every bone of one rig at one frame, in `RigDump::bones`
/// order, plus the armature object pose used for unweighted vertices.
#[derive(Clone, Debug)]
pub struct RigPose {
    pub world_from_armature: Pose,
    pub bones: Vec<Pose>,
}

/// Parent index per bone; errors when a parent is missing or listed after its child.
fn parent_indices(rig: &RigDump) -> Result<Vec<Option<usize>>> {
    let index: BTreeMap<&str, usize> = rig
        .bones
        .iter()
        .enumerate()
        .map(|(i, b)| (b.name.as_str(), i))
        .collect();
    rig.bones
        .iter()
        .enumerate()
        .map(|(i, b)| match b.parent.as_deref() {
            None => Ok(None),
            Some(p) => match index.get(p) {
                Some(&pi) if pi < i => Ok(Some(pi)),
                Some(_) => Err(WorldError::Invalid(format!(
                    "rig {}: bone {} is listed before its parent {p}",
                    rig.object, b.name
                ))),
                None => Err(WorldError::Invalid(format!(
                    "rig {}: bone {} has unknown parent {p}",
                    rig.object, b.name
                ))),
            },
        })
        .collect()
}

impl RigPose {
    /// Every bone at rest under `world_from_armature`.
    pub fn rest(rig: &RigDump, world_from_armature: Pose) -> Self {
        Self {
            world_from_armature,
            bones: rig
                .bones
                .iter()
                .map(|b| world_from_armature * b.rest)
                .collect(),
        }
    }

    /// Bone poses for a character frame. Joints are matched to bones by name; bones that are
    /// not joints keep their rest offset to their parent (roots: to the armature).
    pub fn from_frame(rig: &RigDump, character: &Character, frame: &PoseFrame) -> Result<Self> {
        let parents = parent_indices(rig)?;
        let fk = character.skeleton.fk(frame);
        let joint_of: BTreeMap<&str, usize> = character
            .skeleton
            .joints
            .iter()
            .enumerate()
            .map(|(j, jt)| (jt.name.as_str(), j))
            .collect();
        let mut bones: Vec<Pose> = Vec::with_capacity(rig.bones.len());
        for (i, b) in rig.bones.iter().enumerate() {
            let w = match joint_of.get(b.name.as_str()) {
                Some(&j) => fk[j],
                None => match parents[i] {
                    Some(p) => bones[p] * (rig.bones[p].rest.inverse() * b.rest),
                    None => frame.root * b.rest,
                },
            };
            bones.push(w);
        }
        for jt in &character.skeleton.joints {
            if !rig.bones.iter().any(|b| b.name == jt.name) {
                return Err(WorldError::NotFound(format!(
                    "joint {} is not a bone of rig {}",
                    jt.name, rig.object
                )));
            }
        }
        Ok(Self {
            world_from_armature: frame.root,
            bones,
        })
    }

    /// Bone poses from Blender's own sampled matrices at host `frame`. Bones missing from
    /// the samples follow their parent at rest offset.
    pub fn from_samples(
        rig: &RigDump,
        samples: &BoneSamples,
        frame: i32,
        world_from_armature: Pose,
    ) -> Result<Self> {
        let fi = samples
            .frames
            .iter()
            .position(|&f| f == frame)
            .ok_or_else(|| {
                WorldError::NotFound(format!("frame {frame} not sampled for {}", samples.object))
            })?;
        let row = &samples.armature_from_bone[fi];
        let by_name: BTreeMap<&str, usize> = samples
            .bones
            .iter()
            .enumerate()
            .map(|(i, n)| (n.as_str(), i))
            .collect();
        let parents = parent_indices(rig)?;
        let mut bones: Vec<Pose> = Vec::with_capacity(rig.bones.len());
        for (i, b) in rig.bones.iter().enumerate() {
            let w = match by_name.get(b.name.as_str()).and_then(|&k| row.get(k)) {
                Some(a) => world_from_armature * *a,
                None => match parents[i] {
                    Some(p) => bones[p] * (rig.bones[p].rest.inverse() * b.rest),
                    None => world_from_armature * b.rest,
                },
            };
            bones.push(w);
        }
        Ok(Self {
            world_from_armature,
            bones,
        })
    }
}

/// Rigid transform as a row-major 3×4 (fast point transform).
#[derive(Clone, Copy, Debug)]
struct Affine34 {
    r: M3,
    t: V3,
}

impl Affine34 {
    fn from_pose(p: &Pose) -> Self {
        Self {
            r: M3::from_quat(p.rotation),
            t: p.translation,
        }
    }
    #[inline]
    fn apply(&self, v: V3) -> V3 {
        self.r * v + self.t
    }
}

/// Result of skinning one mesh at one frame.
#[derive(Clone, Debug)]
pub struct Skinned {
    /// World-space positions, same order as `SkinnedMesh::rest_positions`.
    pub positions: Vec<[f32; 3]>,
    /// Angle-weighted smooth vertex normals of the deformed mesh (unit, world space).
    pub normals: Vec<[f32; 3]>,
}

/// A skinned mesh bound to a rig: weights flattened, bones resolved, ready per frame.
#[derive(Clone, Debug)]
pub struct Skinner {
    pub object: String,
    pub armature: String,
    rest: Vec<V3>,
    /// Per vertex `start..end` into `infl`.
    offsets: Vec<u32>,
    /// (rig bone index, weight normalised to sum 1).
    infl: Vec<(u32, f64)>,
    rest_inv: Vec<Pose>,
    tris: Vec<[u32; 3]>,
    /// Rig bone indices that carry weight on this mesh.
    weighted_bones: Vec<u32>,
    n_bones: usize,
    /// Machine-readable notes (unweighted vertices, dual quaternion, ...).
    pub notes: Vec<String>,
}

impl Skinner {
    /// Bind `mesh` to `rig` (joint names resolved to rig bones; weights renormalised).
    pub fn new(mesh: &SkinnedMesh, rig: &RigDump) -> Result<Self> {
        let index: BTreeMap<&str, usize> = rig
            .bones
            .iter()
            .enumerate()
            .map(|(i, b)| (b.name.as_str(), i))
            .collect();
        let mut joint_bone = Vec::with_capacity(mesh.joint_names.len());
        for n in &mesh.joint_names {
            let b = index.get(n.as_str()).copied().ok_or_else(|| {
                WorldError::NotFound(format!(
                    "skin {}: joint {n} is not a bone of {}",
                    mesh.object, rig.object
                ))
            })?;
            joint_bone.push(b as u32);
        }
        if mesh.influences.len() != mesh.rest_positions.len() {
            return Err(WorldError::Invalid(format!(
                "skin {}: {} weight rows for {} vertices",
                mesh.object,
                mesh.influences.len(),
                mesh.rest_positions.len()
            )));
        }
        let mut notes = Vec::new();
        let mut offsets = Vec::with_capacity(mesh.rest_positions.len() + 1);
        let mut infl = Vec::new();
        let mut unweighted = 0usize;
        offsets.push(0u32);
        for row in &mesh.influences {
            let sum: f64 = row.iter().map(|&(_, w)| f64::from(w)).sum();
            if sum > 1e-4 {
                for &(j, w) in row.iter().take(8) {
                    let b = *joint_bone.get(usize::from(j)).ok_or_else(|| {
                        WorldError::Invalid(format!("skin {}: joint index {j}", mesh.object))
                    })?;
                    infl.push((b, f64::from(w) / sum));
                }
            } else {
                unweighted += 1;
            }
            offsets.push(infl.len() as u32);
        }
        if unweighted > 0 {
            notes.push(format!(
                "SKIN_UNWEIGHTED:{}:{unweighted} vertices follow the armature object rigidly",
                mesh.object
            ));
        }
        if mesh.preserve_volume {
            notes.push(format!(
                "SKIN_DUAL_QUATERNION:{}: Blender uses Preserve Volume; skinned linearly",
                mesh.object
            ));
        }
        if mesh.use_bone_envelopes {
            notes.push(format!(
                "SKIN_ENVELOPES_IGNORED:{}: bone envelopes are not evaluated",
                mesh.object
            ));
        }
        if !mesh.modifiers_after.is_empty() {
            notes.push(format!(
                "SKIN_MODIFIERS_AFTER_IGNORED:{}:{}",
                mesh.object,
                mesh.modifiers_after.join(",")
            ));
        }
        if mesh.shape_keys > 0 {
            notes.push(format!(
                "SKIN_SHAPE_KEYS_IGNORED:{}:{}",
                mesh.object, mesh.shape_keys
            ));
        }
        let mut weighted_bones: Vec<u32> = infl.iter().map(|&(b, _)| b).collect();
        weighted_bones.sort_unstable();
        weighted_bones.dedup();
        Ok(Self {
            object: mesh.object.clone(),
            armature: mesh.armature.clone(),
            weighted_bones,
            rest: mesh.rest_positions.clone(),
            offsets,
            infl,
            rest_inv: rig.bones.iter().map(|b| b.rest.inverse()).collect(),
            tris: mesh.tris.clone(),
            n_bones: rig.bones.len(),
            notes,
        })
    }

    /// Note B-bones (bones Blender bends along a curve) that carry weight on this mesh:
    /// they are skinned as straight bones. `segments` is `RigExtras::bbone_segments`.
    pub fn note_bbones(&mut self, rig: &RigDump, segments: &BTreeMap<String, u32>) {
        let n = self
            .weighted_bones
            .iter()
            .filter(|&&b| segments.contains_key(&rig.bones[b as usize].name))
            .count();
        if n > 0 {
            self.notes.push(format!(
                "SKIN_BBONES_AS_STRAIGHT:{}:{n} weighted bones are B-bones in Blender",
                self.object
            ));
        }
    }

    pub fn vertex_count(&self) -> usize {
        self.rest.len()
    }

    pub fn tris(&self) -> &[[u32; 3]] {
        &self.tris
    }

    /// World positions only (no normals), `f64`.
    pub fn positions_f64(&self, pose: &RigPose) -> Result<Vec<V3>> {
        if pose.bones.len() != self.n_bones {
            return Err(WorldError::Invalid(format!(
                "skin {}: pose has {} bones, rig has {}",
                self.object,
                pose.bones.len(),
                self.n_bones
            )));
        }
        let mats: Vec<Affine34> = pose
            .bones
            .iter()
            .zip(&self.rest_inv)
            .map(|(w, ri)| Affine34::from_pose(&(*w * *ri)))
            .collect();
        let root = Affine34::from_pose(&pose.world_from_armature);
        let mut out = Vec::with_capacity(self.rest.len());
        for (v, p) in self.rest.iter().enumerate() {
            let (a, b) = (self.offsets[v] as usize, self.offsets[v + 1] as usize);
            if a == b {
                out.push(root.apply(*p));
                continue;
            }
            let mut acc = V3::ZERO;
            for &(bone, w) in &self.infl[a..b] {
                acc += mats[bone as usize].apply(*p) * w;
            }
            out.push(acc);
        }
        Ok(out)
    }

    /// Skin at `pose`: world positions (`f32`) and recomputed smooth normals.
    pub fn skin(&self, pose: &RigPose) -> Result<Skinned> {
        let p = self.positions_f64(pose)?;
        let normals = vertex_normals(&p, &self.tris);
        Ok(Skinned {
            positions: p.iter().map(|v| to_f32(*v)).collect(),
            normals,
        })
    }
}

pub(crate) fn to_f32(v: V3) -> [f32; 3] {
    [v.x as f32, v.y as f32, v.z as f32]
}

/// Corner angle at `a` of triangle `(a, b, c)`.
fn corner_angle(a: V3, b: V3, c: V3) -> f64 {
    let u = (b - a).normalize_or_zero();
    let w = (c - a).normalize_or_zero();
    u.dot(w).clamp(-1.0, 1.0).acos()
}

/// Angle-weighted vertex normals (Blender weights face normals by corner angle). Vertices
/// used by no triangle get `+Z`.
pub fn vertex_normals(p: &[V3], tris: &[[u32; 3]]) -> Vec<[f32; 3]> {
    vertex_normals_masked(p, tris, None)
}

/// As [`vertex_normals`], accumulating only triangles whose `mask` entry is `true`.
pub fn vertex_normals_masked(p: &[V3], tris: &[[u32; 3]], mask: Option<&[bool]>) -> Vec<[f32; 3]> {
    let mut acc = vec![V3::ZERO; p.len()];
    for (k, t) in tris.iter().enumerate() {
        if mask.is_some_and(|m| !m.get(k).copied().unwrap_or(true)) {
            continue;
        }
        let [a, b, c] = t.map(|i| i as usize);
        let (pa, pb, pc) = (p[a], p[b], p[c]);
        let n = (pb - pa).cross(pc - pa).normalize_or_zero();
        if n == V3::ZERO {
            continue;
        }
        acc[a] += n * corner_angle(pa, pb, pc);
        acc[b] += n * corner_angle(pb, pc, pa);
        acc[c] += n * corner_angle(pc, pa, pb);
    }
    acc.into_iter()
        .map(|n| to_f32(n.normalize_or(V3::Z)))
        .collect()
}
