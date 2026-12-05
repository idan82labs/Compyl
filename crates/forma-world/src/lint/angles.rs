//! Anatomical joint angles from a posed skeleton, for M9 and posture words.
//!
//! Angles are computed from relative joint frames and joint positions, so they do not depend
//! on the world placement, on gravity, or on bone roll. The anatomical axes (forward, left,
//! up) are taken from the rig's rest pose: `Character::forward` and armature +Z, carried by
//! the Hips (pelvis) or trunk joint. Only roles that are present are measured; every joint
//! that cannot be measured is listed in [`AngleModel::missing`].
//!
//! Ranges: AAOS reference values, R3 §3.2. WARN threshold: the Soucie 2011 normative mean
//! when it lies within [AAOS, AAOS + 10°] (larger of F/M), otherwise the AAOS value; FAIL:
//! AAOS + 10°.
//!
//! Coverage: knee flexion/hyperextension, hip flexion/extension, abduction/adduction and
//! internal/external rotation, ankle dorsi/plantarflexion, elbow flexion, trunk and neck
//! flexion/extension, lateral bend and rotation, shoulder extension and cross-body adduction.
//! Not measured: elbow hyperextension, forearm pronation, wrist, shoulder rotation.

use crate::math::{Pose, Quat, V3};
use crate::skeleton::{Character, Role};

/// One measured degree of freedom with its range.
#[derive(Clone, Debug)]
pub struct DofSpec {
    /// Plain joint name, e.g. "left knee".
    pub joint: String,
    /// Name of the positive and negative directions, e.g. "flexion" / "hyperextension".
    pub pos_name: &'static str,
    pub neg_name: &'static str,
    /// Range of motion (AAOS), degrees, positive and negative side (∞ = not limited).
    pub rom_pos: f64,
    pub rom_neg: f64,
    /// WARN thresholds, degrees.
    pub warn_pos: f64,
    pub warn_neg: f64,
}

#[derive(Clone, Debug)]
enum End {
    Joint(usize),
    Tail(usize),
}

#[derive(Clone, Debug)]
enum Kind {
    Hinge {
        a: usize,
        b: usize,
        end: End,
        /// Hinge axis in the frame of joint `a`.
        axis: V3,
    },
    Angle {
        a: usize,
        b: usize,
        end: End,
    },
    HipFlex {
        pelvis: usize,
        hip: usize,
        knee: End,
        f: V3,
        u: V3,
    },
    HipAbd {
        pelvis: usize,
        hip: usize,
        knee: End,
        l: V3,
        side: f64,
    },
    Twist {
        base: usize,
        seg: usize,
        rest_rel: Quat,
        axis: V3,
        sign: f64,
    },
    Ankle {
        shank: usize,
        foot: usize,
        axis: V3,
        rest: f64,
    },
    TrunkFlex {
        base: usize,
        top: usize,
        rest_rel: Quat,
        f: V3,
        u: V3,
    },
    TrunkLat {
        base: usize,
        top: usize,
        rest_rel: Quat,
        l: V3,
        u: V3,
    },
    ShoulderExt {
        trunk: usize,
        arm: usize,
        elbow: End,
        f: V3,
    },
    ShoulderAdd {
        trunk: usize,
        arm: usize,
        elbow: End,
        l: V3,
        side: f64,
    },
}

/// Precomputed rest data for one character.
#[derive(Clone, Debug)]
pub struct AngleModel {
    pub specs: Vec<DofSpec>,
    kinds: Vec<Kind>,
    lengths: Vec<f64>,
    /// Joints that could not be measured, with the missing role, e.g. "left ankle (LeftFoot)".
    pub missing: Vec<String>,
}

fn warn_of(aaos: f64, soucie: Option<f64>, margin: f64) -> f64 {
    match soucie {
        Some(s) if s >= aaos && s <= aaos + margin => s,
        _ => aaos,
    }
}

fn spec(
    joint: &str,
    pos: &'static str,
    neg: &'static str,
    rp: (f64, Option<f64>),
    rn: (f64, Option<f64>),
) -> DofSpec {
    DofSpec {
        joint: joint.to_string(),
        pos_name: pos,
        neg_name: neg,
        rom_pos: rp.0,
        rom_neg: rn.0,
        warn_pos: warn_of(rp.0, rp.1, 10.0),
        warn_neg: warn_of(rn.0, rn.1, 10.0),
    }
}

/// Twist angle of `q` about unit `axis` (swing–twist), radians in (−π, π].
pub fn twist_angle(q: Quat, axis: V3) -> f64 {
    let p = V3::new(q.x, q.y, q.z).dot(axis);
    let mut a = 2.0 * p.atan2(q.w);
    if a > std::f64::consts::PI {
        a -= std::f64::consts::TAU;
    }
    if a <= -std::f64::consts::PI {
        a += std::f64::consts::TAU;
    }
    a
}

impl AngleModel {
    pub fn new(ch: &Character) -> Self {
        let sk = &ch.skeleton;
        let rest = sk.fk(&sk.rest_frame(Pose::IDENTITY));
        let f_a = ch.forward.normalize_or(V3::NEG_Y);
        let u_a = V3::Z;
        let l_a = u_a.cross(f_a).normalize_or(V3::X);
        let local = |j: usize, v: V3| rest[j].rotation.inverse().mul_vec3(v);
        let pos_of = |e: &End| match e {
            End::Joint(j) => rest[*j].translation,
            End::Tail(j) => rest[*j].transform_point(V3::new(0.0, sk.joints[*j].length, 0.0)),
        };
        let mut specs = Vec::new();
        let mut kinds = Vec::new();
        let mut missing = Vec::new();
        let r = |role: Role| sk.joint(role);
        let need = |name: &str, roles: &[Role], missing: &mut Vec<String>| -> bool {
            let absent: Vec<String> = roles
                .iter()
                .filter(|ro| sk.joint(**ro).is_none())
                .map(|ro| format!("{ro:?}"))
                .collect();
            if absent.is_empty() {
                true
            } else {
                missing.push(format!("{name} ({})", absent.join(",")));
                false
            }
        };
        let trunk_top = r(Role::UpperChest)
            .or_else(|| r(Role::Chest))
            .or_else(|| r(Role::Spine));

        for (side_name, side, ul, ll, ft, ua, la, hd) in [
            (
                "left",
                1.0,
                Role::LeftUpperLeg,
                Role::LeftLowerLeg,
                Role::LeftFoot,
                Role::LeftUpperArm,
                Role::LeftLowerArm,
                Role::LeftHand,
            ),
            (
                "right",
                -1.0,
                Role::RightUpperLeg,
                Role::RightLowerLeg,
                Role::RightFoot,
                Role::RightUpperArm,
                Role::RightLowerArm,
                Role::RightHand,
            ),
        ] {
            // Knee.
            let knee_name = format!("{side_name} knee");
            if need(&knee_name, &[ul, ll], &mut missing) {
                let (a, b) = (r(ul).unwrap_or(0), r(ll).unwrap_or(0));
                let end = r(ft).map_or(End::Tail(b), End::Joint);
                specs.push(spec(
                    &knee_name,
                    "flexion",
                    "hyperextension",
                    (135.0, Some(141.9)),
                    (0.0, Some(1.6)),
                ));
                kinds.push(Kind::Hinge {
                    a,
                    b,
                    end,
                    axis: local(a, l_a),
                });
            }
            // Hip.
            let hip_name = format!("{side_name} hip");
            if need(&hip_name, &[Role::Hips, ul], &mut missing) {
                let pelvis = r(Role::Hips).unwrap_or(0);
                let hip = r(ul).unwrap_or(0);
                let knee = r(ll).map_or(End::Tail(hip), End::Joint);
                let d_rest = (pos_of(&knee) - rest[hip].translation).normalize_or(-u_a);
                specs.push(spec(
                    &hip_name,
                    "flexion",
                    "extension",
                    (120.0, Some(133.8)),
                    (20.0, Some(18.1)),
                ));
                kinds.push(Kind::HipFlex {
                    pelvis,
                    hip,
                    knee: knee.clone(),
                    f: local(pelvis, f_a),
                    u: local(pelvis, u_a),
                });
                specs.push(spec(
                    &hip_name,
                    "abduction",
                    "adduction",
                    (40.0, None),
                    (20.0, None),
                ));
                kinds.push(Kind::HipAbd {
                    pelvis,
                    hip,
                    knee,
                    l: local(pelvis, l_a),
                    side,
                });
                specs.push(spec(
                    &hip_name,
                    "internal rotation",
                    "external rotation",
                    (45.0, None),
                    (45.0, None),
                ));
                kinds.push(Kind::Twist {
                    base: pelvis,
                    seg: hip,
                    rest_rel: rest[pelvis].rotation.inverse() * rest[hip].rotation,
                    axis: local(pelvis, d_rest),
                    sign: side,
                });
            }
            // Ankle.
            let ankle_name = format!("{side_name} ankle");
            if need(&ankle_name, &[ll, ft], &mut missing) {
                let (shank, foot) = (r(ll).unwrap_or(0), r(ft).unwrap_or(0));
                let axis = local(shank, l_a);
                let mut k = Kind::Ankle {
                    shank,
                    foot,
                    axis,
                    rest: 0.0,
                };
                let rest_val = eval_kind(&k, &rest, &lengths_of(ch));
                if let Kind::Ankle { rest, .. } = &mut k {
                    *rest = rest_val;
                }
                specs.push(spec(
                    &ankle_name,
                    "dorsiflexion",
                    "plantarflexion",
                    (20.0, Some(13.8)),
                    (50.0, Some(62.1)),
                ));
                kinds.push(k);
            }
            // Elbow.
            let elbow_name = format!("{side_name} elbow");
            if need(&elbow_name, &[ua, la], &mut missing) {
                let (a, b) = (r(ua).unwrap_or(0), r(la).unwrap_or(0));
                let end = r(hd).map_or(End::Tail(b), End::Joint);
                specs.push(spec(
                    &elbow_name,
                    "flexion",
                    "extension",
                    (150.0, Some(150.0)),
                    (f64::INFINITY, None),
                ));
                kinds.push(Kind::Angle { a, b, end });
            }
            // Shoulder.
            let sh_name = format!("{side_name} shoulder");
            if need(&sh_name, &[ua], &mut missing) {
                if let Some(trunk) = trunk_top {
                    let arm = r(ua).unwrap_or(0);
                    let elbow = r(la).map_or(End::Tail(arm), End::Joint);
                    specs.push(spec(
                        &sh_name,
                        "extension",
                        "-",
                        (60.0, None),
                        (f64::INFINITY, None),
                    ));
                    kinds.push(Kind::ShoulderExt {
                        trunk,
                        arm,
                        elbow: elbow.clone(),
                        f: local(trunk, f_a),
                    });
                    specs.push(spec(
                        &sh_name,
                        "cross-body adduction",
                        "-",
                        (40.0, None),
                        (f64::INFINITY, None),
                    ));
                    kinds.push(Kind::ShoulderAdd {
                        trunk,
                        arm,
                        elbow,
                        l: local(trunk, l_a),
                        side,
                    });
                } else {
                    missing.push(format!("{sh_name} (Chest,Spine)"));
                }
            }
        }
        // Trunk (pelvis → top of the spine) and neck (top of the spine → head).
        let base_top = [
            (
                "trunk",
                r(Role::Hips),
                trunk_top,
                "Hips/Spine",
                (80.0, 25.0, 35.0, 45.0),
            ),
            (
                "neck",
                trunk_top,
                r(Role::Head),
                "Spine/Head",
                (45.0, 45.0, 45.0, 60.0),
            ),
        ];
        for (name, base, top, roles, (flex, ext, lat, rot)) in base_top {
            match (base, top) {
                (Some(base), Some(top)) if base != top => {
                    let rest_rel = rest[base].rotation.inverse() * rest[top].rotation;
                    specs.push(spec(
                        name,
                        "flexion",
                        "extension",
                        (flex, None),
                        (ext, None),
                    ));
                    kinds.push(Kind::TrunkFlex {
                        base,
                        top,
                        rest_rel,
                        f: local(base, f_a),
                        u: local(base, u_a),
                    });
                    specs.push(spec(
                        name,
                        "lateral bend left",
                        "lateral bend right",
                        (lat, None),
                        (lat, None),
                    ));
                    kinds.push(Kind::TrunkLat {
                        base,
                        top,
                        rest_rel,
                        l: local(base, l_a),
                        u: local(base, u_a),
                    });
                    specs.push(spec(
                        name,
                        "rotation left",
                        "rotation right",
                        (rot, None),
                        (rot, None),
                    ));
                    kinds.push(Kind::Twist {
                        base,
                        seg: top,
                        rest_rel,
                        axis: local(base, u_a),
                        sign: 1.0,
                    });
                }
                _ => missing.push(format!("{name} ({roles})")),
            }
        }
        Self {
            specs,
            kinds,
            lengths: lengths_of(ch),
            missing,
        }
    }

    /// Joint angles in degrees, aligned with `specs`, for `world_from_joint` poses.
    pub fn eval(&self, poses: &[Pose]) -> Vec<f64> {
        self.kinds
            .iter()
            .map(|k| eval_kind(k, poses, &self.lengths).to_degrees())
            .collect()
    }

    /// Index of the first spec for `joint` whose positive direction is `pos_name`.
    pub fn find(&self, joint: &str, pos_name: &str) -> Option<usize> {
        self.specs
            .iter()
            .position(|s| s.joint == joint && s.pos_name == pos_name)
    }
}

fn lengths_of(ch: &Character) -> Vec<f64> {
    ch.skeleton.joints.iter().map(|j| j.length).collect()
}

fn end_pos(e: &End, poses: &[Pose], lengths: &[f64]) -> V3 {
    match e {
        End::Joint(j) => poses[*j].translation,
        End::Tail(j) => poses[*j].transform_point(V3::new(0.0, lengths[*j], 0.0)),
    }
}

/// Angle in radians.
fn eval_kind(k: &Kind, p: &[Pose], len: &[f64]) -> f64 {
    let rot = |j: usize, v: V3| p[j].rotation.mul_vec3(v);
    match k {
        Kind::Hinge { a, b, end, axis } => {
            let t = (p[*b].translation - p[*a].translation).normalize_or_zero();
            let s = (end_pos(end, p, len) - p[*b].translation).normalize_or_zero();
            t.cross(s).dot(rot(*a, *axis)).atan2(t.dot(s))
        }
        Kind::Angle { a, b, end } => {
            let t = p[*b].translation - p[*a].translation;
            let s = end_pos(end, p, len) - p[*b].translation;
            if t.length() < 1e-12 || s.length() < 1e-12 {
                0.0
            } else {
                t.angle_between(s)
            }
        }
        Kind::HipFlex {
            pelvis,
            hip,
            knee,
            f,
            u,
        } => {
            let d = (end_pos(knee, p, len) - p[*hip].translation).normalize_or_zero();
            d.dot(rot(*pelvis, *f)).atan2(-d.dot(rot(*pelvis, *u)))
        }
        Kind::HipAbd {
            pelvis,
            hip,
            knee,
            l,
            side,
        } => {
            let d = (end_pos(knee, p, len) - p[*hip].translation).normalize_or_zero();
            (side * d.dot(rot(*pelvis, *l))).clamp(-1.0, 1.0).asin()
        }
        Kind::Twist {
            base,
            seg,
            rest_rel,
            axis,
            sign,
        } => {
            let rel = p[*base].rotation.inverse() * p[*seg].rotation;
            let q = (rel * rest_rel.inverse()).normalize();
            sign * twist_angle(q, *axis)
        }
        Kind::Ankle {
            shank,
            foot,
            axis,
            rest,
        } => {
            let s = (p[*foot].translation - p[*shank].translation).normalize_or_zero();
            let tail = p[*foot].transform_point(V3::new(0.0, len[*foot], 0.0));
            let f = (tail - p[*foot].translation).normalize_or_zero();
            s.cross(f).dot(-rot(*shank, *axis)).atan2(s.dot(f)) - rest
        }
        Kind::TrunkFlex {
            base,
            top,
            rest_rel,
            f,
            u,
        } => {
            let rel = p[*base].rotation.inverse() * p[*top].rotation;
            let q = rel * rest_rel.inverse();
            let up = q.mul_vec3(*u);
            up.dot(*f).atan2(up.dot(*u))
        }
        Kind::TrunkLat {
            base,
            top,
            rest_rel,
            l,
            u,
        } => {
            let rel = p[*base].rotation.inverse() * p[*top].rotation;
            let q = rel * rest_rel.inverse();
            q.mul_vec3(*u).dot(*l).clamp(-1.0, 1.0).asin()
        }
        Kind::ShoulderExt {
            trunk,
            arm,
            elbow,
            f,
        } => {
            let d = (end_pos(elbow, p, len) - p[*arm].translation).normalize_or_zero();
            (-d.dot(rot(*trunk, *f))).clamp(0.0, 1.0).asin()
        }
        Kind::ShoulderAdd {
            trunk,
            arm,
            elbow,
            l,
            side,
        } => {
            let d = (end_pos(elbow, p, len) - p[*arm].translation).normalize_or_zero();
            (-side * d.dot(rot(*trunk, *l))).clamp(0.0, 1.0).asin()
        }
    }
}
