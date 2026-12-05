//! Imported motion → a clip the lint can judge.
//!
//! A rig-built character keeps only its role bones; bones between two role bones (CMU
//! `upperneck`, `lwrist`; Rigify twist/ORG chains) are folded into the parent's rest offset.
//! Reading pose-bone keys per joint (`rig::from_bone_keys`) therefore freezes the folded
//! bones at rest and the head or hand lags behind the captured motion. This module takes the
//! *evaluated* armature-space pose of every bone instead (what Blender shows, or FK over the
//! whole rig) and solves each joint's local transform from its parent joint's evaluated pose:
//!
//! `T(loc_j)·R(rot_j) = rest_local_j⁻¹ · A_parent⁻¹ · A_j`
//!
//! so `Skeleton::fk` reproduces every mapped bone exactly, folded bones included. Joints
//! whose bone was not sampled are held at rest relative to their parent.

use crate::math::{Pose, Quat};
use crate::skeleton::{Character, MotionClip, PoseFrame};
use crate::{Result, WorldError};

/// Evaluated bone poses of one armature, frame-aligned.
#[derive(Clone, Debug)]
pub struct ArmaturePoses {
    pub fps: f64,
    /// Host-timeline frame of index 0.
    pub frame_start: i32,
    /// `world_from_armature` per frame.
    pub object: Vec<Pose>,
    /// Bone names, in the column order of `armature_from_bone`.
    pub bones: Vec<String>,
    /// `armature_from_bone[f][b]`.
    pub armature_from_bone: Vec<Vec<Pose>>,
}

/// Clip on `character` reproducing the evaluated poses. Contacts and phases are left empty,
/// so the lint judges it as imported motion.
pub fn clip_from_armature_poses(character: &Character, src: &ArmaturePoses) -> Result<MotionClip> {
    let nf = src.object.len();
    if src.armature_from_bone.len() != nf {
        return Err(WorldError::Invalid(format!(
            "{} pose rows for {nf} frames",
            src.armature_from_bone.len()
        )));
    }
    if let Some((f, row)) = src
        .armature_from_bone
        .iter()
        .enumerate()
        .find(|(_, r)| r.len() != src.bones.len())
    {
        return Err(WorldError::Invalid(format!(
            "frame {f} has {} bone poses for {} bones",
            row.len(),
            src.bones.len()
        )));
    }
    if !(src.fps.is_finite() && src.fps > 0.0) {
        return Err(WorldError::Invalid(format!(
            "fps {} is not positive",
            src.fps
        )));
    }
    let joints = &character.skeleton.joints;
    let col: Vec<Option<usize>> = joints
        .iter()
        .map(|j| src.bones.iter().position(|b| *b == j.name))
        .collect();
    let mut frames = Vec::with_capacity(nf);
    let mut prev: Vec<Quat> = vec![Quat::IDENTITY; joints.len()];
    for f in 0..nf {
        let row = &src.armature_from_bone[f];
        // Armature-space pose of every joint: sampled, or carried rigidly by its parent.
        let mut arm: Vec<Pose> = Vec::with_capacity(joints.len());
        let mut loc = Vec::with_capacity(joints.len());
        let mut rot = Vec::with_capacity(joints.len());
        for (j, jt) in joints.iter().enumerate() {
            let parent = jt.parent.map_or(Pose::IDENTITY, |p| arm[p]);
            let a = match col[j] {
                Some(c) => row[c],
                None => parent * jt.rest_local,
            };
            let local = jt.rest_local.inverse() * parent.inverse() * a;
            let mut q = local.rotation.normalize();
            if f > 0 && prev[j].dot(q) < 0.0 {
                q = -q;
            }
            prev[j] = q;
            loc.push(local.translation);
            rot.push(q);
            arm.push(a);
        }
        frames.push(PoseFrame {
            root: src.object[f],
            loc,
            rot,
        });
    }
    Ok(MotionClip {
        character: character.name.clone(),
        fps: src.fps,
        frame_start: src.frame_start,
        frames,
        contacts: Vec::new(),
        phases: Vec::new(),
        props: None,
        seed: 0,
    })
}
