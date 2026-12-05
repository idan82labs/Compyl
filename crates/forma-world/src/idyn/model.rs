//! The articulated model: a floating base plus one ball joint per kept skeleton joint, with
//! spatial inertias that carry their provenance.
//!
//! * **Bodies.** One body per skeleton joint that matters for dynamics: a joint is kept when
//!   its subtree holds mass or a contact point. The base is the joint carrying root motion
//!   (`Role::Hips`, else the first massive root). Its ancestors (e.g. an Unreal `root` bone)
//!   must be massless with no other massive or contact-bearing descendants; they are folded
//!   into the base pose. Bodies are stored in depth-first preorder (children in skeleton
//!   order), which is MuJoCo's body/DOF order for the exported MJCF.
//! * **Joints.** The base has a free joint; every other body a ball joint at its origin
//!   (the skeleton declares no other joint type). Pose-bone translations of non-base joints are
//!   not degrees of freedom here; a clip that uses them is flagged (`LOC_IGNORED`).
//! * **Mass and COM** come unchanged from `skeleton::Joint` (`mass`, `com_local`), so the
//!   model's total mass and COM equal the lint's.
//! * **Inertia** (about the COM, body axes): `I = m ℓ² (r_s² ŝŝᵀ + r_t² t̂t̂ᵀ + r_l² ŷŷᵀ)` with
//!   de Leva (1996) radii of gyration (R3 §3.1, males) for the role's segment, ℓ the bone
//!   length, ŷ the bone axis, ŝ the anteroposterior and t̂ the mediolateral axis of the rest
//!   pose (`DELEVA_GYRATION`). Joints without a tabulated role use the lint's solid cylinder
//!   (`CYLINDER_SEGMENT`), as does [`InertiaModel::LintCylinder`] for every body.
//! * **Helper bodies.** MuJoCo rejects moving bodies without mass, and a massless leaf makes
//!   the joint-space inertia singular. Kept joints with `mass = 0` (neck, toes, shoulders)
//!   therefore get a helper mass of `1e-6·M` as a thin cylinder (`HELPER_MASS`), and the
//!   ball joint of every helper body gets a joint armature of `1e-6·M·H²`
//!   (`HELPER_ARMATURE`): without it a helper leaf (toes) has no inertia, and a helper
//!   between two ball joints (a neck between chest and head) leaves a twist mode about the
//!   line through both joints with almost none, which makes forward simulation blow up.
//!   Both appear identically in the MJCF; their effect on torques is of order 1e-6 of
//!   body-weight torques.

use std::collections::BTreeMap;

use crate::math::{Pose, Quat, M3, V3};
use crate::skeleton::{Character, Role};
use crate::types::Provenance;
use crate::{Result, WorldError};

/// How segment inertia tensors are derived.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum InertiaModel {
    /// de Leva (1996) radii of gyration per role; cylinder fallback for other joints.
    #[default]
    DeLeva,
    /// The motion lint's solid cylinder about the bone axis for every segment, so that the
    /// centroidal angular momentum matches the lint exactly.
    LintCylinder,
}

/// Options for [`Model::build`].
#[derive(Clone, Debug)]
pub struct ModelOptions {
    pub inertia: InertiaModel,
    /// Gravity, m/s². Always pass `WorldRules::gravity`.
    pub gravity: V3,
    /// Helper mass for massless kept joints, as a fraction of the total mass.
    pub helper_mass_frac: f64,
    /// Armature for the ball joints of helper bodies, as a fraction of `M·H²`.
    pub helper_armature_frac: f64,
}

impl ModelOptions {
    pub fn new(gravity: V3) -> Self {
        Self {
            inertia: InertiaModel::DeLeva,
            gravity,
            helper_mass_frac: 1e-6,
            helper_armature_frac: 1e-6,
        }
    }
}

/// Joint connecting a body to its parent.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointType {
    /// 6 DoF: qpos `[x y z qw qx qy qz]`, qvel `[v_world; ω_local]`.
    Free,
    /// 3 DoF: qpos `[qw qx qy qz]` (rotation relative to the rest frame), qvel `ω_local`.
    Ball,
}

/// Anatomical axes of a segment in its own (joint) frame, taken from the rest pose: the
/// character's forward, left and up. Arm segments are first rotated from their rest
/// direction onto "hanging down" (anatomical position), so a T-pose elbow flexes about the
/// anatomical mediolateral axis, not about the rest-pose one.
#[derive(Clone, Copy, Debug)]
pub struct AnatAxes {
    /// Character forward (anteroposterior, +anterior).
    pub fwd: V3,
    /// Character left (mediolateral, +left).
    pub left: V3,
    /// Armature up (+superior).
    pub up: V3,
}

/// One rigid body of the model.
#[derive(Clone, Debug)]
pub struct Body {
    pub name: String,
    /// Skeleton joint index.
    pub joint: usize,
    pub role: Option<Role>,
    /// Parent body (model index); `None` for the base.
    pub parent: Option<usize>,
    pub children: Vec<usize>,
    pub jtype: JointType,
    /// `parent_from_body` at zero joint rotation (the skeleton's `rest_local`). Unused for
    /// the base, whose pose is a state variable.
    pub rest: Pose,
    pub mass: f64,
    /// Centre of mass in the body frame.
    pub com: V3,
    /// Inertia about the COM in body axes, kg·m².
    pub inertia: M3,
    pub inertia_how: Provenance,
    /// Joint-space armature added to the ball joint's diagonal inertia, kg·m².
    pub armature: f64,
    /// Skeleton contact points on this body.
    pub contacts: Vec<usize>,
    pub anat: AnatAxes,
    /// Bone length and capsule radius (collision proxies), m.
    pub length: f64,
    pub radius: f64,
    /// First index of this body's coordinates in qpos and in qvel.
    pub qpos_adr: usize,
    pub dof_adr: usize,
}

/// Floating-base articulated model of a character.
#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    pub bodies: Vec<Body>,
    /// Model body of every skeleton joint (`None` = pruned or folded into the base pose).
    pub body_of_joint: Vec<Option<usize>>,
    /// Skeleton joint carrying the floating base.
    pub base_joint: usize,
    pub gravity: V3,
    /// Total mass including helper masses, kg.
    pub mass: f64,
    /// Total skeleton mass, kg.
    pub skeleton_mass: f64,
    pub height: f64,
    pub nq: usize,
    pub nv: usize,
    pub inertia_model: InertiaModel,
    /// Machine-readable notes (`PRUNED:<n>`, `HELPER_MASS:<names>`, ...).
    pub notes: Vec<String>,
    /// Provenance of masses and COMs (the character's).
    pub mass_how: Provenance,
}

/// de Leva (1996) Table 4, males: radii of gyration (sagittal, transverse, longitudinal) as a
/// fraction of segment length (R3 §3.1).
pub fn de_leva_gyration(role: Role) -> Option<[f64; 3]> {
    use Role::*;
    Some(match role {
        Head | Neck => [0.303, 0.315, 0.261],
        Chest | UpperChest => [0.505, 0.320, 0.465],
        Spine => [0.482, 0.383, 0.468],
        Hips => [0.615, 0.551, 0.587],
        LeftUpperArm | RightUpperArm => [0.285, 0.269, 0.158],
        LeftLowerArm | RightLowerArm => [0.276, 0.265, 0.121],
        LeftHand | RightHand => [0.628, 0.513, 0.401],
        LeftUpperLeg | RightUpperLeg => [0.329, 0.329, 0.149],
        LeftLowerLeg | RightLowerLeg => [0.255, 0.249, 0.103],
        LeftFoot | RightFoot | LeftToes | RightToes => [0.257, 0.245, 0.124],
        LeftShoulder | RightShoulder => return None,
    })
}

fn outer(a: V3, b: V3) -> M3 {
    M3::from_cols(a * b.x, a * b.y, a * b.z)
}

/// The lint's solid cylinder about the bone axis (+Y): `I_axis = m r²/2`,
/// `I_perp = m (ℓ²/12 + r²/4)`.
pub fn cylinder_inertia(m: f64, length: f64, radius: f64) -> M3 {
    let r = radius.max(0.0);
    let ia = 0.5 * m * r * r;
    let ip = m * (length * length / 12.0 + r * r / 4.0);
    M3::from_diagonal(V3::new(ip, ia, ip))
}

impl Model {
    /// Total mass of the model's bodies in the subtree of `b`.
    pub fn subtree_mass(&self, b: usize) -> f64 {
        let mut m = self.bodies[b].mass;
        for &c in &self.bodies[b].children {
            m += self.subtree_mass(c);
        }
        m
    }

    /// Model body index by skeleton joint name.
    pub fn body_named(&self, name: &str) -> Option<usize> {
        self.bodies.iter().position(|b| b.name == name)
    }

    /// Body with the given role.
    pub fn body_role(&self, role: Role) -> Option<usize> {
        self.bodies.iter().position(|b| b.role == Some(role))
    }

    /// Build the model of `ch`.
    pub fn build(ch: &Character, opts: &ModelOptions) -> Result<Model> {
        let sk = &ch.skeleton;
        let nj = sk.joints.len();
        if nj == 0 {
            return Err(WorldError::Invalid("character has no joints".into()));
        }
        let total = sk.total_mass();
        if !(total > 0.0 && total.is_finite()) {
            return Err(WorldError::Invalid("skeleton has no mass".into()));
        }
        let mut children: Vec<Vec<usize>> = vec![Vec::new(); nj];
        for (i, j) in sk.joints.iter().enumerate() {
            if let Some(p) = j.parent {
                if p >= i {
                    return Err(WorldError::Invalid(format!(
                        "joint {} has parent {p} not before it",
                        j.name
                    )));
                }
                children[p].push(i);
            }
        }
        // Subtree "matters": mass or a contact point.
        let mut has_contact = vec![false; nj];
        for c in &sk.contacts {
            if c.joint < nj {
                has_contact[c.joint] = true;
            }
        }
        let mut sub_mass = vec![0.0; nj];
        let mut matters = vec![false; nj];
        for i in (0..nj).rev() {
            sub_mass[i] += sk.joints[i].mass.max(0.0);
            matters[i] = matters[i] || sk.joints[i].mass > 0.0 || has_contact[i];
            if let Some(p) = sk.joints[i].parent {
                sub_mass[p] += sub_mass[i];
                if matters[i] {
                    matters[p] = true;
                }
            }
        }
        // Base: Hips, else the first root whose subtree holds mass.
        let base = match sk.joint(Role::Hips) {
            Some(h) => h,
            None => (0..nj)
                .find(|&i| sk.joints[i].parent.is_none() && sub_mass[i] > 0.0)
                .ok_or_else(|| WorldError::Invalid("no massive root joint".into()))?,
        };
        // Ancestors of the base are folded into the base pose: they must not carry anything
        // the base subtree does not.
        let mut in_base = vec![false; nj];
        in_base[base] = true;
        for i in base + 1..nj {
            if let Some(p) = sk.joints[i].parent {
                if in_base[p] {
                    in_base[i] = true;
                }
            }
        }
        for i in 0..nj {
            if !in_base[i] && (sk.joints[i].mass > 0.0 || has_contact[i]) {
                return Err(WorldError::Unsupported(format!(
                    "joint '{}' carries mass or contacts outside the subtree of the base '{}'",
                    sk.joints[i].name, sk.joints[base].name
                )));
            }
        }

        // Anatomical axes from the rest pose (armature space).
        let rest = sk.fk(&sk.rest_frame(Pose::IDENTITY));
        let fwd_a = ch.forward.normalize_or(V3::NEG_Y);
        let up_a = (V3::Z - fwd_a * V3::Z.dot(fwd_a)).normalize_or(V3::Z);
        let left_a = up_a.cross(fwd_a);

        // Depth-first preorder from the base over joints that matter.
        let mut order: Vec<usize> = Vec::new();
        let mut stack = vec![base];
        while let Some(j) = stack.pop() {
            order.push(j);
            for &c in children[j].iter().rev() {
                if matters[c] {
                    stack.push(c);
                }
            }
        }
        let mut body_of_joint = vec![None; nj];
        for (b, &j) in order.iter().enumerate() {
            body_of_joint[j] = Some(b);
        }
        let helper_m = opts.helper_mass_frac * total;
        let mut bodies: Vec<Body> = Vec::with_capacity(order.len());
        let mut helpers = Vec::new();
        for (b, &j) in order.iter().enumerate() {
            let jt = &sk.joints[j];
            let rot = rest[j].rotation;
            let inv = rot.inverse();
            // Arms are measured from the anatomical position (hanging down): the rest arm
            // (T- or A-pose) is rotated onto −up by the shortest arc and the anatomical axes
            // are carried back with it.
            let to_anat = if jt.role.is_some_and(is_arm) {
                Quat::from_rotation_arc(rot.mul_vec3(V3::Y).normalize_or(-up_a), -up_a)
            } else {
                Quat::IDENTITY
            };
            let back = inv * to_anat.inverse();
            let anat = AnatAxes {
                fwd: back.mul_vec3(fwd_a),
                left: back.mul_vec3(left_a),
                up: back.mul_vec3(up_a),
            };
            let length = jt.length.max(0.0);
            let radius = jt.radius.max(0.0);
            let (mass, com, inertia, how) = if jt.mass > 0.0 {
                let (i, how) = segment_inertia(jt.mass, length, radius, jt.role, &anat, opts);
                (jt.mass, jt.com_local, i, how)
            } else {
                helpers.push(jt.name.clone());
                let l = length.max(0.01 * ch.height.max(0.1));
                let r = radius.max(0.005 * ch.height.max(0.1));
                (
                    helper_m,
                    V3::new(0.0, 0.5 * length, 0.0),
                    cylinder_inertia(helper_m, l, r),
                    Provenance::Estimated {
                        reason: "HELPER_MASS".into(),
                    },
                )
            };
            let parent = if b == 0 {
                None
            } else {
                jt.parent.and_then(|p| body_of_joint[p])
            };
            bodies.push(Body {
                name: jt.name.clone(),
                joint: j,
                role: jt.role,
                parent,
                children: Vec::new(),
                jtype: if b == 0 {
                    JointType::Free
                } else {
                    JointType::Ball
                },
                rest: jt.rest_local,
                mass,
                com,
                inertia,
                inertia_how: how,
                armature: 0.0,
                contacts: sk
                    .contacts
                    .iter()
                    .enumerate()
                    .filter(|(_, c)| c.joint == j)
                    .map(|(i, _)| i)
                    .collect(),
                anat,
                length,
                radius,
                qpos_adr: 0,
                dof_adr: 0,
            });
        }
        for b in 1..bodies.len() {
            if let Some(p) = bodies[b].parent {
                bodies[p].children.push(b);
            }
        }
        let (mut qa, mut da) = (0, 0);
        for b in bodies.iter_mut() {
            b.qpos_adr = qa;
            b.dof_adr = da;
            match b.jtype {
                JointType::Free => {
                    qa += 7;
                    da += 6;
                }
                JointType::Ball => {
                    qa += 4;
                    da += 3;
                }
            }
        }
        let mut model = Model {
            name: ch.name.clone(),
            body_of_joint,
            base_joint: base,
            gravity: opts.gravity,
            mass: bodies.iter().map(|b| b.mass).sum(),
            skeleton_mass: total,
            height: ch.height,
            nq: qa,
            nv: da,
            inertia_model: opts.inertia,
            notes: Vec::new(),
            mass_how: ch.mass_how.clone(),
            bodies,
        };
        // Armature for the ball joints of helper bodies.
        let arm = opts.helper_armature_frac * total * ch.height.max(0.1).powi(2);
        let mut armed = Vec::new();
        for b in 1..model.bodies.len() {
            if sk.joints[model.bodies[b].joint].mass <= 0.0 {
                model.bodies[b].armature = arm;
                armed.push(model.bodies[b].name.clone());
            }
        }
        let pruned = (0..nj)
            .filter(|&j| model.body_of_joint[j].is_none())
            .count();
        if pruned > 0 {
            model.notes.push(format!("PRUNED:{pruned}"));
        }
        if !helpers.is_empty() {
            model
                .notes
                .push(format!("HELPER_MASS:{}", helpers.join(",")));
        }
        if !armed.is_empty() {
            model
                .notes
                .push(format!("HELPER_ARMATURE:{}", armed.join(",")));
        }
        let mut folded = 0;
        let mut a = sk.joints[base].parent;
        while let Some(p) = a {
            folded += 1;
            a = sk.joints[p].parent;
        }
        if folded > 0 {
            model.notes.push(format!("BASE_ANCESTORS_FOLDED:{folded}"));
        }
        Ok(model)
    }

    /// Zero configuration: base at `base_pose`, all ball joints at rest.
    pub fn q_rest(&self, base_pose: Pose) -> Vec<f64> {
        let mut q = vec![0.0; self.nq];
        let t = base_pose.translation;
        q[0..3].copy_from_slice(&[t.x, t.y, t.z]);
        put_quat(&mut q[3..7], base_pose.rotation);
        for b in &self.bodies[1..] {
            put_quat(&mut q[b.qpos_adr..b.qpos_adr + 4], Quat::IDENTITY);
        }
        q
    }

    /// Provenance tag of the inertia model as a whole.
    pub fn inertia_how(&self) -> Provenance {
        let mut reasons: BTreeMap<String, ()> = BTreeMap::new();
        for b in &self.bodies {
            if let Provenance::Estimated { reason } = &b.inertia_how {
                reasons.insert(reason.clone(), ());
            }
        }
        let r: Vec<String> = reasons.into_keys().collect();
        Provenance::Estimated {
            reason: r.join("+"),
        }
    }
}

/// Arm segments below the shoulder girdle (a clavicle's rest pose is already anatomical).
fn is_arm(r: Role) -> bool {
    use Role::*;
    matches!(
        r,
        LeftUpperArm | LeftLowerArm | LeftHand | RightUpperArm | RightLowerArm | RightHand
    )
}

/// Write a quaternion as MuJoCo `[w x y z]`.
pub fn put_quat(dst: &mut [f64], q: Quat) {
    dst[0] = q.w;
    dst[1] = q.x;
    dst[2] = q.y;
    dst[3] = q.z;
}

/// Read a MuJoCo `[w x y z]` quaternion (normalised).
pub fn get_quat(src: &[f64]) -> Quat {
    Quat::from_xyzw(src[1], src[2], src[3], src[0]).normalize()
}

fn segment_inertia(
    m: f64,
    length: f64,
    radius: f64,
    role: Option<Role>,
    anat: &AnatAxes,
    opts: &ModelOptions,
) -> (M3, Provenance) {
    let cyl = || {
        (
            cylinder_inertia(m, length, radius),
            Provenance::Estimated {
                reason: "CYLINDER_SEGMENT".into(),
            },
        )
    };
    if opts.inertia == InertiaModel::LintCylinder {
        return cyl();
    }
    let Some(r) = role.and_then(de_leva_gyration) else {
        return cyl();
    };
    if length <= 0.0 {
        return cyl();
    }
    let y = V3::Y;
    let perp = |v: V3| v - y * v.dot(y);
    // Anteroposterior axis ⊥ bone; for a bone along the forward axis (a flat foot) the
    // in-plane remainder is the superior axis, which plays the same role.
    let fp = perp(anat.fwd);
    let s = if fp.length() > 1e-3 {
        fp.normalize()
    } else {
        perp(anat.up).normalize_or(V3::Z)
    };
    let t = y.cross(s);
    let l2 = length * length;
    let i =
        (outer(s, s) * (r[0] * r[0]) + outer(t, t) * (r[1] * r[1]) + outer(y, y) * (r[2] * r[2]))
            * (m * l2);
    (
        i,
        Provenance::Estimated {
            reason: "DELEVA_GYRATION".into(),
        },
    )
}
