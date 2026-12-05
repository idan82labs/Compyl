//! Push mapping: a motion clip on a rig-built character ⇄ per-bone Blender keys.
//!
//! Because the character's joints *are* the user's bones with folded intermediates held at
//! rest (`rig::build`), `PoseFrame.rot[j]`/`loc[j]` already are the pose-bone
//! `rotation_quaternion`/`location` of bone `j` in its own rest frame. This module only
//! renames, enforces quaternion sign continuity (consecutive dot ≥ 0, R7 §6.1) and carries
//! the armature object transform.
//!
//! Quaternions are glam `(x, y, z, w)`; Blender's `rotation_quaternion` is `(w, x, y, z)`.
//! Assumes default bone flags (inherit rotation, full inherit scale, local location); rigs
//! with other flags must go through Blender's `convert_local_to_pose` (R7 §6.1).

use std::collections::BTreeMap;

use crate::math::{Pose, Quat, V3};
use crate::skeleton::{Character, MotionClip, PoseFrame};
use crate::{Result, WorldError};

/// Keys for one pose bone, one entry per frame.
#[derive(Clone, Debug, PartialEq)]
pub struct BoneTrack {
    pub bone: String,
    pub rotation: Vec<Quat>,
    pub location: Vec<V3>,
}

/// Everything a push writes, frame-aligned.
#[derive(Clone, Debug, PartialEq)]
pub struct BoneKeys {
    pub fps: f64,
    /// Host-timeline frame of index 0.
    pub frame_start: i32,
    /// Armature object `world_from_armature` per frame.
    pub object: Vec<Pose>,
    pub bones: Vec<BoneTrack>,
}

impl BoneKeys {
    pub fn track(&self, bone: &str) -> Option<&BoneTrack> {
        self.bones.iter().find(|t| t.bone == bone)
    }
}

/// Clip → keys for every joint of the character, in skeleton order.
pub fn to_bone_keys(character: &Character, clip: &MotionClip) -> BoneKeys {
    let joints = &character.skeleton.joints;
    let mut bones: Vec<BoneTrack> = joints
        .iter()
        .map(|j| BoneTrack {
            bone: j.name.clone(),
            rotation: Vec::with_capacity(clip.frames.len()),
            location: Vec::with_capacity(clip.frames.len()),
        })
        .collect();
    for f in &clip.frames {
        for (j, t) in bones.iter_mut().enumerate() {
            let mut q = f.rot.get(j).copied().unwrap_or(Quat::IDENTITY);
            if let Some(prev) = t.rotation.last() {
                if prev.dot(q) < 0.0 {
                    q = -q;
                }
            }
            t.rotation.push(q);
            t.location.push(f.loc.get(j).copied().unwrap_or(V3::ZERO));
        }
    }
    BoneKeys {
        fps: clip.fps,
        frame_start: clip.frame_start,
        object: clip.frames.iter().map(|f| f.root).collect(),
        bones,
    }
}

/// Which character bones the keys cover: `(missing from keys, keyed but not in the
/// character)`. Missing bones are held at rest by [`from_bone_keys`]; extra ones ignored.
pub fn key_coverage(character: &Character, keys: &BoneKeys) -> (Vec<String>, Vec<String>) {
    let names: Vec<&str> = character
        .skeleton
        .joints
        .iter()
        .map(|j| j.name.as_str())
        .collect();
    let missing = names
        .iter()
        .filter(|n| keys.track(n).is_none())
        .map(|n| n.to_string())
        .collect();
    let extra = keys
        .bones
        .iter()
        .filter(|t| !names.contains(&t.bone.as_str()))
        .map(|t| t.bone.clone())
        .collect();
    (missing, extra)
}

/// Keys (e.g. pulled from an existing Blender action) → clip on this character, so the
/// motion can be linted. Contacts and phases are left empty.
pub fn from_bone_keys(character: &Character, keys: &BoneKeys) -> Result<MotionClip> {
    let nf = keys.object.len();
    for t in &keys.bones {
        if t.rotation.len() != nf || t.location.len() != nf {
            return Err(WorldError::Invalid(format!(
                "track {} has {} rotations / {} locations for {nf} frames",
                t.bone,
                t.rotation.len(),
                t.location.len()
            )));
        }
    }
    let by_name: BTreeMap<&str, &BoneTrack> =
        keys.bones.iter().map(|t| (t.bone.as_str(), t)).collect();
    let joints = &character.skeleton.joints;
    let frames = (0..nf)
        .map(|f| PoseFrame {
            root: keys.object[f],
            loc: joints
                .iter()
                .map(|j| {
                    by_name
                        .get(j.name.as_str())
                        .map_or(V3::ZERO, |t| t.location[f])
                })
                .collect(),
            rot: joints
                .iter()
                .map(|j| {
                    by_name
                        .get(j.name.as_str())
                        .map_or(Quat::IDENTITY, |t| t.rotation[f])
                })
                .collect(),
        })
        .collect();
    Ok(MotionClip {
        character: character.name.clone(),
        fps: keys.fps,
        frame_start: keys.frame_start,
        frames,
        contacts: Vec::new(),
        phases: Vec::new(),
        props: None,
        seed: 0,
    })
}
