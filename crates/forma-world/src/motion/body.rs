//! The character as the planner sees it: joints found through roles, lengths measured from
//! rest forward kinematics, foot soles and contact points measured from `Skeleton::contacts`.
//! Nothing here assumes the mannequin's proportions, joint count or rest pose.

use crate::math::{Pose, Quat, V3};
use crate::skeleton::{Character, ContactKind, Role, Skeleton};
use crate::{Result, WorldError};

pub(crate) const LEFT: usize = 0;
pub(crate) const RIGHT: usize = 1;

/// What the solver does with a joint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum JKind {
    Other,
    Hips,
    /// Index into `Rig::spine`.
    Spine(usize),
    Neck,
    Head,
    ULeg(usize),
    LLeg(usize),
    Foot(usize),
    Toes(usize),
    UArm(usize),
    LArm(usize),
    Hand(usize),
}

#[derive(Clone, Debug)]
pub(crate) struct Leg {
    pub upper: usize,
    pub lower: usize,
    pub foot: usize,
    pub toes: Option<usize>,
    /// Hip→knee and knee→ankle lengths.
    pub a: f64,
    pub b: f64,
    /// Upper-leg origin in the hips frame (helpers between are kept at rest).
    pub hip_in_hips: V3,
    /// Segment direction and hinge axis in the upper/lower joint frames.
    pub u_up: V3,
    pub h_up: V3,
    pub u_lo: V3,
    pub h_lo: V3,
}

#[derive(Clone, Debug)]
pub(crate) struct Arm {
    pub upper: usize,
    pub lower: usize,
    pub hand: usize,
    /// Shoulder→elbow length and elbow→palm-centre length (the hand stays rigid on the forearm).
    pub a: f64,
    pub b: f64,
    pub u_up: V3,
    pub h_up: V3,
    pub u_lo: V3,
    pub h_lo: V3,
    /// Palm centre in the hand frame.
    pub eff_hand: V3,
}

#[derive(Clone, Debug)]
pub(crate) struct Foot {
    /// Foot joint pose in the sole frame (sole: origin under the ankle, X heel→toe, Z up).
    pub foot_in_sole: Pose,
    pub toes_in_sole: Option<Pose>,
    /// Contact points of this foot: (index into `Skeleton::contacts`, sole coordinates, kind).
    pub pts: Vec<(usize, V3, ContactKind)>,
    /// Centroids in sole coordinates.
    pub heel: V3,
    pub ball: V3,
    pub toe: V3,
    /// Centre of the sole rectangle.
    pub center: V3,
    /// Sole outline samples (for support and clearance checks).
    pub samples: Vec<V3>,
    pub length: f64,
    pub ankle_h: f64,
    /// Toe contact centroid in the toes joint frame, when the toe points ride on a toes joint.
    pub toe_on_toes: Option<V3>,
    /// Heel-off pivot in sole coordinates: the toes joint when the toe points ride on it (so
    /// they stay planted exactly with the toes held flat), else the ball.
    pub roll: V3,
}

pub(crate) struct Rig<'a> {
    pub ch: &'a Character,
    pub sk: &'a Skeleton,
    pub kind: Vec<JKind>,
    /// True `armature_from_...` root in ground coordinates.
    pub root_g: Pose,
    /// Rest FK in ground coordinates after aligning the armature up with the world up.
    pub rest_al: Vec<Pose>,
    pub hips: usize,
    /// Spine-chain joints with the cumulative share of the trunk lean they carry.
    pub spine: Vec<(usize, f64)>,
    pub pelvis_share: f64,
    pub head: usize,
    pub legs: [Leg; 2],
    pub arms: [Arm; 2],
    pub feet: [Foot; 2],
    /// Ischial (seat) point in the hips frame.
    pub isch_local: V3,
    /// Whether `isch_local` came from a rig contact point (index) or was derived.
    pub pelvis_contact: Option<usize>,
    pub com_rest: V3,
    /// Rest centre-of-mass height above the soles.
    pub h_com: f64,
    pub height: f64,
    pub leg_len: f64,
    /// Rest facing angle in the ground frame (≈ 0).
    pub yaw_rest: f64,
    pub hip_width: f64,
    pub thigh_r: f64,
    /// Hips-frame anatomical axes (for joint-range measurement).
    pub hips_fwd_local: V3,
    pub hips_up_local: V3,
    pub chest_up_local: V3,
    pub head_up_local: V3,
}

fn ancestor_of(sk: &Skeleton, anc: usize, mut j: usize) -> bool {
    while let Some(p) = sk.joints[j].parent {
        if p == anc {
            return true;
        }
        j = p;
    }
    false
}

fn ortho(h: V3, u: V3) -> V3 {
    (h - u * h.dot(u)).normalize_or(u.any_orthonormal_vector())
}

fn need(sk: &Skeleton, r: Role) -> Result<usize> {
    sk.joint(r)
        .ok_or_else(|| WorldError::Invalid(format!("skeleton has no joint with role {r:?}")))
}

impl<'a> Rig<'a> {
    /// Measure a character. `world_from_ground` maps the planning frame into the world.
    pub fn new(ch: &'a Character, world_from_ground: Pose) -> Result<Self> {
        let sk = &ch.skeleton;
        let n = sk.joints.len();
        for r in Role::REQUIRED {
            need(sk, r)?;
        }
        if ch.leg_length <= 0.0 || ch.height <= 0.0 {
            return Err(WorldError::Invalid(format!(
                "character '{}' has non-positive height {:.3} or leg length {:.3}",
                ch.name, ch.height, ch.leg_length
            )));
        }
        if sk.total_mass() <= 0.0 {
            return Err(WorldError::Invalid(format!(
                "character '{}' has no segment masses",
                ch.name
            )));
        }
        let root_g = world_from_ground.inverse() * ch.root_rest;
        // Align the armature's up (+Z) with the world's up when they differ.
        let arm_up = root_g.rotation * V3::Z;
        let align = Quat::from_rotation_arc(arm_up.normalize(), V3::Z);
        let root_al = Pose::from_parts(root_g.translation, (align * root_g.rotation).normalize());
        let rest_al = sk.fk(&sk.rest_frame(root_al));
        let fwd_w = root_al.rotation * ch.forward;
        let fwd = V3::new(fwd_w.x, fwd_w.y, 0.0).normalize_or(V3::X);
        let yaw_rest = fwd.y.atan2(fwd.x);

        let hips = need(sk, Role::Hips)?;
        let head = need(sk, Role::Head)?;
        let neck = sk.joint(Role::Neck);
        let mut kind = vec![JKind::Other; n];
        kind[hips] = JKind::Hips;
        kind[head] = JKind::Head;
        if let Some(nk) = neck {
            kind[nk] = JKind::Neck;
        }
        let base_w = [
            (Role::Spine, 0.40),
            (Role::Chest, 0.35),
            (Role::UpperChest, 0.25),
        ];
        let present: Vec<(usize, f64)> = base_w
            .iter()
            .filter_map(|(r, w)| sk.joint(*r).map(|j| (j, *w)))
            .collect();
        let wsum: f64 = present.iter().map(|p| p.1).sum();
        let pelvis_share = 0.4;
        let mut cum = 0.0;
        let mut spine = Vec::new();
        for (k, (j, w)) in present.iter().enumerate() {
            cum += w / wsum;
            spine.push((*j, pelvis_share + (1.0 - pelvis_share) * cum));
            kind[*j] = JKind::Spine(k);
        }

        let side_roles = [
            [
                Role::LeftUpperLeg,
                Role::LeftLowerLeg,
                Role::LeftFoot,
                Role::LeftToes,
                Role::LeftUpperArm,
                Role::LeftLowerArm,
                Role::LeftHand,
            ],
            [
                Role::RightUpperLeg,
                Role::RightLowerLeg,
                Role::RightFoot,
                Role::RightToes,
                Role::RightUpperArm,
                Role::RightLowerArm,
                Role::RightHand,
            ],
        ];
        let mut legs = Vec::new();
        let mut arms = Vec::new();
        let mut feet = Vec::new();
        for (s, roles) in side_roles.iter().enumerate() {
            let upper = need(sk, roles[0])?;
            let lower = need(sk, roles[1])?;
            let foot = need(sk, roles[2])?;
            let toes = sk.joint(roles[3]).filter(|t| ancestor_of(sk, foot, *t));
            if !ancestor_of(sk, upper, lower) || !ancestor_of(sk, lower, foot) {
                return Err(WorldError::Invalid(format!(
                    "leg chain {:?}→{:?}→{:?} is not a parent chain",
                    roles[0], roles[1], roles[2]
                )));
            }
            if !ancestor_of(sk, hips, upper) {
                return Err(WorldError::Invalid(format!(
                    "{:?} is not below the hips",
                    roles[0]
                )));
            }
            let (hip, knee, ankle) = (
                rest_al[upper].translation,
                rest_al[lower].translation,
                rest_al[foot].translation,
            );
            let a = (knee - hip).length();
            let b = (ankle - knee).length();
            if a < 1e-4 || b < 1e-4 {
                return Err(WorldError::Invalid("degenerate leg bones".into()));
            }
            let dir = (ankle - hip).normalize();
            let perp = ortho(fwd, dir);
            let hinge = perp.cross(dir).normalize();
            let ru = rest_al[upper].rotation;
            let rl = rest_al[lower].rotation;
            let u_up = (ru.inverse() * (knee - hip)).normalize();
            let u_lo = (rl.inverse() * (ankle - knee)).normalize();
            legs.push(Leg {
                upper,
                lower,
                foot,
                toes,
                a,
                b,
                hip_in_hips: rest_al[hips].inverse_transform_point(hip),
                u_up,
                h_up: ortho(ru.inverse() * hinge, u_up),
                u_lo,
                h_lo: ortho(rl.inverse() * hinge, u_lo),
            });
            kind[upper] = JKind::ULeg(s);
            kind[lower] = JKind::LLeg(s);
            kind[foot] = JKind::Foot(s);
            if let Some(t) = toes {
                kind[t] = JKind::Toes(s);
            }

            // Arm.
            let ua = need(sk, roles[4])?;
            let la = need(sk, roles[5])?;
            let hd = need(sk, roles[6])?;
            if !ancestor_of(sk, ua, la) || !ancestor_of(sk, la, hd) {
                return Err(WorldError::Invalid(format!(
                    "arm chain {:?}→{:?}→{:?} is not a parent chain",
                    roles[4], roles[5], roles[6]
                )));
            }
            let hl = sk.joints[hd].length.max(0.02 * ch.height);
            let eff_hand = V3::new(0.0, 0.5 * hl, 0.0);
            let sh = rest_al[ua].translation;
            let el = rest_al[la].translation;
            let eff = rest_al[hd].transform_point(eff_hand);
            let ra = rest_al[ua].rotation;
            let rla = rest_al[la].rotation;
            let dir = (eff - sh).normalize();
            let perp = ortho(-fwd, dir);
            let hinge = perp.cross(dir).normalize();
            let u_up = (ra.inverse() * (el - sh)).normalize();
            let u_lo = (rla.inverse() * (eff - el)).normalize();
            arms.push(Arm {
                upper: ua,
                lower: la,
                hand: hd,
                a: (el - sh).length(),
                b: (eff - el).length(),
                u_up,
                h_up: ortho(ra.inverse() * hinge, u_up),
                u_lo,
                h_lo: ortho(rla.inverse() * hinge, u_lo),
                eff_hand,
            });
            kind[ua] = JKind::UArm(s);
            kind[la] = JKind::LArm(s);
            kind[hd] = JKind::Hand(s);

            feet.push(measure_foot(sk, &rest_al, foot, toes, fwd, ch.height)?);
        }

        let com_rest = sk.com(&rest_al);
        let sole_h = 0.5
            * (sole_height(&feet[0], &rest_al, legs[0].foot)
                + sole_height(&feet[1], &rest_al, legs[1].foot));
        let h_com = com_rest.z - sole_h;
        let thigh_r = {
            let r = sk.joints[legs[0].upper].radius;
            if r > 0.0 {
                r
            } else {
                0.04 * ch.height
            }
        };
        let hipl = rest_al[legs[0].upper].translation;
        let hipr = rest_al[legs[1].upper].translation;
        let pelvis_contact = sk
            .contacts
            .iter()
            .position(|c| c.kind == ContactKind::Pelvis);
        let isch_local = match pelvis_contact {
            Some(ci) => {
                let c = &sk.contacts[ci];
                let p = rest_al[c.joint].transform_point(c.local);
                rest_al[hips].inverse_transform_point(p)
            }
            None => {
                let p = (hipl + hipr) * 0.5 - V3::Z * thigh_r;
                rest_al[hips].inverse_transform_point(p)
            }
        };
        let chest = spine.last().map_or(hips, |s| s.0);
        let rh = rest_al[hips].rotation.inverse();
        Ok(Self {
            ch,
            sk,
            kind,
            root_g,
            hips,
            spine,
            pelvis_share,
            head,
            legs: [legs[0].clone(), legs[1].clone()],
            arms: [arms[0].clone(), arms[1].clone()],
            feet: [feet[0].clone(), feet[1].clone()],
            isch_local,
            pelvis_contact,
            com_rest,
            h_com,
            height: ch.height,
            leg_len: ch.leg_length,
            yaw_rest,
            hip_width: (hipl - hipr).length(),
            thigh_r,
            hips_fwd_local: rh * fwd,
            hips_up_local: rh * V3::Z,
            chest_up_local: rest_al[chest].rotation.inverse() * V3::Z,
            head_up_local: rest_al[head].rotation.inverse() * V3::Z,
            rest_al,
        })
    }

    /// Height-proportional scale, 1.0 for a 1.75 m character.
    pub fn scale(&self) -> f64 {
        self.height / 1.75
    }

    /// Rest orientation of joint `j` in the ground frame (aligned with world up).
    pub fn base(&self, j: usize) -> Quat {
        self.rest_al[j].rotation
    }

    /// Flat sole pose at rest for a foot.
    pub fn rest_sole(&self, side: usize) -> Pose {
        self.rest_al[self.legs[side].foot] * self.feet[side].foot_in_sole.inverse()
    }

    /// Ground-frame pose of a sole placed flat at `(x, y, h)` facing `yaw`, tilted to `n`.
    pub fn sole_at(&self, p: V3, yaw: f64, n: V3) -> Pose {
        let q = Quat::from_rotation_arc(V3::Z, n.normalize_or(V3::Z)) * Quat::from_rotation_z(yaw);
        Pose::from_parts(p, q.normalize())
    }
}

fn sole_height(f: &Foot, rest: &[Pose], foot: usize) -> f64 {
    (rest[foot] * f.foot_in_sole.inverse()).translation.z
}

fn measure_foot(
    sk: &Skeleton,
    rest: &[Pose],
    foot: usize,
    toes: Option<usize>,
    fwd: V3,
    height: f64,
) -> Result<Foot> {
    let on_foot = |j: usize| j == foot || ancestor_of(sk, foot, j);
    let mut world_pts = Vec::new();
    for (i, c) in sk.contacts.iter().enumerate() {
        if matches!(c.kind, ContactKind::Hand | ContactKind::Pelvis) || !on_foot(c.joint) {
            continue;
        }
        world_pts.push((i, rest[c.joint].transform_point(c.local), c.kind));
    }
    if world_pts.len() < 2 {
        return Err(WorldError::Unsupported(format!(
            "foot joint '{}' has {} contact point(s); at least heel and toe/ball are needed",
            sk.joints[foot].name,
            world_pts.len()
        )));
    }
    let centroid = |k: &[ContactKind]| -> Option<V3> {
        let v: Vec<V3> = world_pts
            .iter()
            .filter(|p| k.contains(&p.2))
            .map(|p| p.1)
            .collect();
        if v.is_empty() {
            None
        } else {
            Some(v.iter().fold(V3::ZERO, |a, b| a + *b) / v.len() as f64)
        }
    };
    let sole_z = world_pts.iter().map(|p| p.1.z).sum::<f64>() / world_pts.len() as f64;
    let back = centroid(&[ContactKind::Heel]);
    let front = centroid(&[ContactKind::Ball, ContactKind::Toe]);
    let axis = match (back, front) {
        (Some(b), Some(f)) => {
            let d = f - b;
            V3::new(d.x, d.y, 0.0).normalize_or(fwd)
        }
        _ => fwd,
    };
    let ankle = rest[foot].translation;
    let origin = V3::new(ankle.x, ankle.y, sole_z);
    let sole = Pose::from_parts(origin, Quat::from_rotation_z(axis.y.atan2(axis.x)));
    let loc = |p: V3| sole.inverse_transform_point(p);
    let pts: Vec<(usize, V3, ContactKind)> =
        world_pts.iter().map(|p| (p.0, loc(p.1), p.2)).collect();
    let cen = |k: &[ContactKind]| -> Option<V3> {
        let v: Vec<V3> = pts
            .iter()
            .filter(|p| k.contains(&p.2))
            .map(|p| p.1)
            .collect();
        if v.is_empty() {
            None
        } else {
            Some(v.iter().fold(V3::ZERO, |a, b| a + *b) / v.len() as f64)
        }
    };
    let xmin = pts.iter().map(|p| p.1.x).fold(f64::INFINITY, f64::min);
    let xmax = pts.iter().map(|p| p.1.x).fold(f64::NEG_INFINITY, f64::max);
    let hw0 = 0.022 * height;
    let ymin = pts.iter().map(|p| p.1.y).fold(-hw0, f64::min);
    let ymax = pts.iter().map(|p| p.1.y).fold(hw0, f64::max);
    let heel = cen(&[ContactKind::Heel]).unwrap_or(V3::new(xmin, 0.0, 0.0));
    let toe = cen(&[ContactKind::Toe]).unwrap_or(V3::new(xmax, 0.0, 0.0));
    let ball = cen(&[ContactKind::Ball]).unwrap_or(heel.lerp(toe, 0.73));
    let mut samples = Vec::new();
    for i in 0..5 {
        for k in 0..3 {
            let x = xmin + (xmax - xmin) * i as f64 / 4.0;
            let y = ymin + (ymax - ymin) * k as f64 / 2.0;
            samples.push(V3::new(x, y, 0.0));
        }
    }
    let toe_on_toes = toes.and_then(|t| {
        let v: Vec<V3> = sk
            .contacts
            .iter()
            .filter(|c| c.joint == t && c.kind == ContactKind::Toe)
            .map(|c| c.local)
            .collect();
        if v.is_empty() {
            None
        } else {
            Some(v.iter().fold(V3::ZERO, |a, b| a + *b) / v.len() as f64)
        }
    });
    let roll = match (toes, toe_on_toes) {
        (Some(t), Some(_)) => sole.inverse_transform_point(rest[t].translation),
        _ => ball,
    };
    Ok(Foot {
        roll,
        foot_in_sole: sole.inverse() * rest[foot],
        toes_in_sole: toes.map(|t| sole.inverse() * rest[t]),
        pts,
        heel,
        ball,
        toe,
        center: V3::new(0.5 * (xmin + xmax), 0.5 * (ymin + ymax), 0.0),
        samples,
        length: xmax - xmin,
        ankle_h: ankle.z - sole_z,
        toe_on_toes,
    })
}
