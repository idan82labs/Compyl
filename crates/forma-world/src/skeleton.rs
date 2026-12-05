//! Shared contracts for characters and motion. Change only through the lead.
//!
//! The skeleton is the *user's own rig*: joint frames are the rig's rest bone frames
//! (Blender convention, local +Y from head to tail), so a planned pose maps back to the rig
//! without proportion changes. Joints are stored parents-first.

use std::collections::BTreeMap;

use crate::math::{Pose, Quat, V3};
use crate::types::{Provenance, Trajectory};

/// Canonical humanoid roles (VRM/Mecanim-style names).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Role {
    Hips,
    Spine,
    Chest,
    UpperChest,
    Neck,
    Head,
    LeftShoulder,
    LeftUpperArm,
    LeftLowerArm,
    LeftHand,
    RightShoulder,
    RightUpperArm,
    RightLowerArm,
    RightHand,
    LeftUpperLeg,
    LeftLowerLeg,
    LeftFoot,
    LeftToes,
    RightUpperLeg,
    RightLowerLeg,
    RightFoot,
    RightToes,
}

impl Role {
    /// Roles without which no motion can be planned.
    pub const REQUIRED: [Role; 15] = [
        Role::Hips,
        Role::Spine,
        Role::Head,
        Role::LeftUpperArm,
        Role::LeftLowerArm,
        Role::LeftHand,
        Role::RightUpperArm,
        Role::RightLowerArm,
        Role::RightHand,
        Role::LeftUpperLeg,
        Role::LeftLowerLeg,
        Role::LeftFoot,
        Role::RightUpperLeg,
        Role::RightLowerLeg,
        Role::RightFoot,
    ];
}

#[derive(Clone, Debug)]
pub struct Joint {
    /// Bone name in the user's rig.
    pub name: String,
    pub role: Option<Role>,
    /// Index of the parent joint; `None` for roots. Always smaller than this joint's index.
    pub parent: Option<usize>,
    /// Rest transform `parent_from_joint` (for roots: `armature_from_joint`).
    pub rest_local: Pose,
    /// Bone length along local +Y, metres.
    pub length: f64,
    /// Segment mass carried by this joint, kg (0 for helper joints).
    pub mass: f64,
    /// Segment centre of mass in the joint frame.
    pub com_local: V3,
    /// Collision capsule radius around the bone axis, metres (0 = no collider).
    pub radius: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactKind {
    Heel,
    Ball,
    Toe,
    Hand,
    Pelvis,
}

/// A point on the body that can bear load on the world.
#[derive(Clone, Debug)]
pub struct ContactPoint {
    pub joint: usize,
    /// Position in the joint frame.
    pub local: V3,
    pub kind: ContactKind,
}

#[derive(Clone, Debug, Default)]
pub struct Skeleton {
    pub joints: Vec<Joint>,
    pub roles: BTreeMap<Role, usize>,
    pub contacts: Vec<ContactPoint>,
}

/// Pose of the whole character at one frame.
#[derive(Clone, Debug)]
pub struct PoseFrame {
    /// `world_from_armature`.
    pub root: Pose,
    /// Per-joint translation in the joint's rest frame (Blender pose-bone `location`).
    /// Zero for every joint except the one carrying root motion.
    pub loc: Vec<V3>,
    /// Per-joint rotation in the joint's rest frame (Blender pose-bone rotation).
    pub rot: Vec<Quat>,
}

impl Skeleton {
    pub fn joint(&self, role: Role) -> Option<usize> {
        self.roles.get(&role).copied()
    }

    /// The rest pose as a frame.
    pub fn rest_frame(&self, root: Pose) -> PoseFrame {
        PoseFrame {
            root,
            loc: vec![V3::ZERO; self.joints.len()],
            rot: vec![Quat::IDENTITY; self.joints.len()],
        }
    }

    /// Forward kinematics: `world_from_joint` for every joint.
    ///
    /// `world_j = world_parent · rest_local_j · T(loc_j) · R(rot_j)`
    pub fn fk(&self, frame: &PoseFrame) -> Vec<Pose> {
        let mut out: Vec<Pose> = Vec::with_capacity(self.joints.len());
        for (i, j) in self.joints.iter().enumerate() {
            let parent = match j.parent {
                Some(p) => out[p],
                None => frame.root,
            };
            let loc = frame.loc.get(i).copied().unwrap_or(V3::ZERO);
            let rot = frame.rot.get(i).copied().unwrap_or(Quat::IDENTITY);
            out.push(parent * j.rest_local * Pose::from_parts(loc, rot));
        }
        out
    }

    /// World positions of all contact points for a frame.
    pub fn contact_positions(&self, world_from_joint: &[Pose]) -> Vec<V3> {
        self.contacts
            .iter()
            .map(|c| world_from_joint[c.joint].transform_point(c.local))
            .collect()
    }

    /// Whole-body centre of mass in world space (mass-weighted segment centres).
    pub fn com(&self, world_from_joint: &[Pose]) -> V3 {
        let mut m = 0.0;
        let mut s = V3::ZERO;
        for (j, w) in self.joints.iter().zip(world_from_joint) {
            if j.mass > 0.0 {
                s += w.transform_point(j.com_local) * j.mass;
                m += j.mass;
            }
        }
        if m > 0.0 {
            s / m
        } else {
            V3::ZERO
        }
    }

    pub fn total_mass(&self) -> f64 {
        self.joints.iter().map(|j| j.mass).sum()
    }
}

#[derive(Clone, Debug)]
pub struct Character {
    /// Armature object name (or mannequin name).
    pub name: String,
    pub skeleton: Skeleton,
    /// `world_from_armature` at the start frame.
    pub root_rest: Pose,
    /// Standing height, metres.
    pub height: f64,
    /// Hip-joint height above the soles when standing, metres (leg length).
    pub leg_length: f64,
    /// Unit vector the character faces at rest, in armature space (Blender: -Y).
    pub forward: V3,
    pub mass_how: Provenance,
    /// 0..1 confidence of the bone-role mapping.
    pub map_confidence: f64,
    pub notes: Vec<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PhaseKind {
    Stand,
    Walk,
    Run,
    /// No contact with anything: the centre of mass must follow gravity.
    Flight,
    Sit,
    Reach,
    Transition,
}

#[derive(Clone, Debug)]
pub struct Phase {
    pub kind: PhaseKind,
    /// Inclusive clip-frame indices.
    pub f0: usize,
    pub f1: usize,
}

/// A contact point held fixed on a surface for a span of frames.
#[derive(Clone, Debug)]
pub struct ContactSpan {
    /// Index into `Skeleton::contacts`.
    pub point: usize,
    /// Inclusive clip-frame indices.
    pub f0: usize,
    pub f1: usize,
    /// World position where the point is planted.
    pub anchor: V3,
    /// Body the point rests on, when known.
    pub surface: Option<String>,
}

#[derive(Clone, Debug)]
pub struct MotionClip {
    pub character: String,
    pub fps: f64,
    /// Host-timeline frame number of `frames[0]`.
    pub frame_start: i32,
    pub frames: Vec<PoseFrame>,
    pub contacts: Vec<ContactSpan>,
    pub phases: Vec<Phase>,
    /// Bodies moved by the action itself (carried or placed props), same fps and length.
    pub props: Option<Trajectory>,
    pub seed: u64,
}

/// What the bridge knows about one armature before roles are assigned. Filled by the
/// bridge loader, consumed by the rig module.
#[derive(Clone, Debug)]
pub struct RigBone {
    pub name: String,
    pub parent: Option<String>,
    /// Rest head and tail in armature space, metres.
    pub head: V3,
    pub tail: V3,
    /// Rest `armature_from_bone` (local +Y from head to tail).
    pub rest: Pose,
    pub use_deform: bool,
    pub has_constraints: bool,
    /// Volume of skin dominated by this bone, m³, when a skinned mesh was available.
    pub skin_volume: Option<f64>,
    /// Fitted capsule radius, metres, when a skinned mesh was available.
    pub skin_radius: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct RigDump {
    /// Armature object name.
    pub object: String,
    pub world_from_armature: Pose,
    pub bones: Vec<RigBone>,
    /// Lowest skinned vertices per foot/toe bone in armature space, for sole detection.
    pub sole_points: Vec<(String, V3)>,
    /// Rig family guess from the host (`MIXAMO`, `RIGIFY_GENERATED`, ...), if any.
    pub family_hint: Option<String>,
}
