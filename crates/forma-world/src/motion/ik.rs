//! Inverse kinematics on the user's own skeleton.
//!
//! * [`local_rot_for_world`] turns a desired world rotation of a joint into its `rot` channel.
//! * [`two_bone`] is the analytic two-bone solver with a pole vector (knees forward, elbows
//!   back/out) and extension/flexion limits.
//! * `solve` builds a whole pose from a high-level posture: pelvis (ischial point, facing,
//!   lean), spine lean distributed over Spine/Chest/UpperChest, head look-at, legs to sole
//!   poses (with toe roll), arms to hand goals (neutral hang + swing, or a world point).
//! * `solve_com` places the pelvis so the *measured* mass-weighted centre of mass (from
//!   `Skeleton::com`) matches a target, iterating place → solve → measure → correct.

use crate::math::{Pose, Quat, M3, V3};

use super::body::{JKind, Rig};
use super::realize::EXT_CAP;

/// Hard extension limit of a two-bone chain (fraction of its length).
pub const EXT_HARD: f64 = 0.9999;
/// Knee and elbow flexion limits (R3 §3.2, AAOS): 135° and 150°.
pub const KNEE_FLEX_MAX: f64 = 135.0 * std::f64::consts::PI / 180.0;
pub const ELBOW_FLEX_MAX: f64 = 150.0 * std::f64::consts::PI / 180.0;

/// Rotation channel that gives joint `rest_local` (under `parent_world`) the world rotation
/// `desired`: `world = parent · rest_local · T(loc) · R(rot)`.
pub fn local_rot_for_world(parent_world: &Pose, rest_local: &Pose, desired: Quat) -> Quat {
    ((parent_world.rotation * rest_local.rotation).inverse() * desired).normalize()
}

/// Rotation mapping the orthonormalized frame `(u_from, h_from)` onto `(u_to, h_to)`.
pub fn frame_rot(u_from: V3, h_from: V3, u_to: V3, h_to: V3) -> Quat {
    let m = |u: V3, h: V3| {
        let u = u.normalize();
        let h = (h - u * h.dot(u)).normalize_or(u.any_orthonormal_vector());
        M3::from_cols(u, h, u.cross(h))
    };
    let r = m(u_to, h_to) * m(u_from, h_from).transpose();
    Quat::from_mat3(&r).normalize()
}

/// Result of the analytic two-bone solve.
#[derive(Clone, Copy, Debug)]
pub struct TwoBone {
    /// Middle joint (knee/elbow) position.
    pub mid: V3,
    /// Reached end position (equals the target when `clamped == 0`).
    pub end: V3,
    pub dir_upper: V3,
    pub dir_lower: V3,
    /// Hinge axis (unit), `perp × dir`.
    pub hinge: V3,
    /// Distance by which the target could not be reached (0 when reached).
    pub clamped: f64,
    /// Flexion angle at the middle joint (0 = straight), radians.
    pub flex: f64,
}

/// Two-bone IK from `root` to `target` with segment lengths `a`, `b`. The middle joint is
/// pushed towards `pole`. `max_ext` limits extension (fraction of `a + b`), `max_flex` the
/// middle-joint flexion.
pub fn two_bone(
    root: V3,
    target: V3,
    a: f64,
    b: f64,
    pole: V3,
    max_ext: f64,
    max_flex: f64,
) -> TwoBone {
    let dv = target - root;
    let d = dv.length();
    let dir = if d > 1e-9 {
        dv / d
    } else {
        -pole.normalize_or(V3::Z)
    };
    let interior_min = std::f64::consts::PI - max_flex;
    let d_min = (a * a + b * b - 2.0 * a * b * interior_min.cos())
        .max(0.0)
        .sqrt()
        .max((a - b).abs() + 1e-6);
    let d_max = (a + b) * max_ext;
    let dc = d.clamp(d_min, d_max);
    let perp = (pole - dir * pole.dot(dir)).normalize_or(dir.any_orthonormal_vector());
    let ca = ((a * a + dc * dc - b * b) / (2.0 * a * dc)).clamp(-1.0, 1.0);
    let sa = (1.0 - ca * ca).max(0.0).sqrt();
    let mid = root + (dir * ca + perp * sa) * a;
    let end = root + dir * dc;
    let dir_upper = (mid - root) / a;
    let dir_lower = (end - mid) / b;
    let cosk = dir_upper.dot(dir_lower).clamp(-1.0, 1.0);
    TwoBone {
        mid,
        end,
        dir_upper,
        dir_lower,
        hinge: perp.cross(dir).normalize_or(V3::Y),
        clamped: (d - dc).abs(),
        flex: cosk.acos(),
    }
}

/// Goal for one foot: a sole pose (`X` heel→toe, `Z` surface normal) in the ground frame.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FootGoal {
    pub sole: Pose,
    /// Load-bearing: the reach cap applies and the IK must land exactly.
    pub stance: bool,
    /// Swing phase `u ∈ [0, 1]` of a walking swing foot: shapes the swing reach limit and
    /// marks the frames the joint-space swing pass may rewrite.
    pub swing: Option<f64>,
    /// Toe-roll: world rotation keeping the toes flat, and the toe anchor.
    pub toes: Option<(Quat, Option<V3>)>,
    /// Weight of the flat-toes target (1 = flat on the ground, 0 = rest relative to the foot).
    pub toes_w: f64,
    /// Heel-off roll of a stance foot (the whole-body pass re-solves the roll angle).
    pub roll: Option<Roll>,
}

/// Heel-off roll of a stance foot: the sole is the flat `flat` rotated by an angle about
/// `axis` through `pivot`; `u ∈ [0, 1]` runs from heel-off to lift-off.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Roll {
    pub flat: Pose,
    pub pivot: V3,
    pub axis: V3,
    pub u: f64,
}

/// Goal for one hand: neutral hang swung by `swing` radians, blended (`w`) towards a point.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct HandGoal {
    pub swing: f64,
    pub point: Option<V3>,
    /// Rest the hand on the same-side thigh (blended by `w`).
    pub thigh: bool,
    pub w: f64,
}

/// High-level posture for one instant, ground frame.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Posture {
    /// Ischial (seat) point of the pelvis.
    pub isch: V3,
    pub yaw: f64,
    /// Extra transverse pelvis rotation (walking style).
    pub pelvis_yaw: f64,
    /// Total forward trunk lean (radians); the pelvis takes `Rig::pelvis_share` of it.
    pub lean: f64,
    /// Lateral lean towards the left (radians).
    pub side: f64,
    pub feet: [FootGoal; 2],
    pub hands: [HandGoal; 2],
    pub look: Option<V3>,
}

/// A solved pose.
#[derive(Clone, Debug)]
pub(crate) struct Solved {
    pub loc: V3,
    pub rot: Vec<Quat>,
    pub world: Vec<Pose>,
    pub com: V3,
    pub foot_err: [f64; 2],
}

fn axes(yaw: f64) -> (V3, V3) {
    (
        V3::new(yaw.cos(), yaw.sin(), 0.0),
        V3::new(-yaw.sin(), yaw.cos(), 0.0),
    )
}

/// Pelvis (hips joint) world pose for a posture.
pub(crate) fn hips_pose(rig: &Rig, p: &Posture) -> Pose {
    let (f, l) = axes(p.yaw);
    let ps = rig.pelvis_share;
    let q = Quat::from_axis_angle(l, ps * p.lean)
        * Quat::from_axis_angle(f, -ps * p.side)
        * Quat::from_rotation_z(p.yaw - rig.yaw_rest + p.pelvis_yaw)
        * rig.base(rig.hips);
    let q = q.normalize();
    Pose::from_parts(p.isch - q * rig.isch_local, q)
}

fn look_q(p: &Posture, from: V3, k: f64) -> Quat {
    let Some(t) = p.look else {
        return Quat::IDENTITY;
    };
    let d = t - from;
    let hd = (d.x * d.x + d.y * d.y).sqrt();
    if hd < 1e-6 && d.z.abs() < 1e-6 {
        return Quat::IDENTITY;
    }
    let mut dy = d.y.atan2(d.x) - p.yaw;
    while dy > std::f64::consts::PI {
        dy -= std::f64::consts::TAU;
    }
    while dy < -std::f64::consts::PI {
        dy += std::f64::consts::TAU;
    }
    let lim_y = 60f64.to_radians();
    let dy = dy.clamp(-lim_y, lim_y) * k;
    let dp = (-d.z)
        .atan2(hd)
        .clamp(-40f64.to_radians(), 50f64.to_radians())
        * k;
    let (_, l) = axes(p.yaw + dy);
    Quat::from_axis_angle(l, dp) * Quat::from_rotation_z(dy)
}

/// Solve the whole pose for a posture.
pub(crate) fn solve(rig: &Rig, p: &Posture) -> Solved {
    let sk = rig.sk;
    let n = sk.joints.len();
    let (f, l) = axes(p.yaw);
    let pitch = |a: f64| Quat::from_axis_angle(l, a);
    let sidel = |a: f64| Quat::from_axis_angle(f, -a);
    let yq = Quat::from_rotation_z(p.yaw - rig.yaw_rest);
    let hp = hips_pose(rig, p);

    // Legs first: they only depend on the pelvis and the sole goals.
    let mut leg_w = [(Quat::IDENTITY, Quat::IDENTITY); 2];
    let mut knees = [V3::ZERO; 2];
    let mut hips_j = [V3::ZERO; 2];
    let mut foot_target = [Pose::IDENTITY; 2];
    for s in 0..2 {
        let leg = &rig.legs[s];
        let goal = &p.feet[s];
        let fw = goal.sole * rig.feet[s].foot_in_sole;
        foot_target[s] = fw;
        let hip = hp.transform_point(leg.hip_in_hips);
        hips_j[s] = hip;
        let sole_fwd = goal.sole.rotation * V3::X;
        let pole = (V3::new(sole_fwd.x, sole_fwd.y, 0.0).normalize_or(f) + f).normalize_or(f);
        let mut tgt = fw.translation;
        if !goal.stance {
            // Swing feet out of reach (early swing, behind a fast-moving pelvis) are pulled in
            // smoothly instead of straightening the knee against a hard stop.
            let len = leg.a + leg.b;
            let c0 = EXT_CAP * len;
            let c1 = EXT_HARD * len;
            let d = (tgt - hip).length();
            if d > c0 {
                let dn = c0 + (c1 - c0) * ((d - c0) / (c1 - c0)).tanh();
                // Move the foot mostly up (not towards a riser in front of it), partly
                // towards the hip, until it is `dn` from the hip.
                let v = tgt - hip;
                let u = (V3::Z * 0.85 - v / d * 0.15).normalize();
                let b = v.dot(u);
                let disc = b * b - (d * d - dn * dn);
                if b < 0.0 && disc >= 0.0 {
                    tgt += u * (-b - disc.sqrt());
                } else {
                    tgt = hip + v * (dn / d);
                }
            }
        }
        let tb = two_bone(hip, tgt, leg.a, leg.b, pole, EXT_HARD, KNEE_FLEX_MAX);
        leg_w[s] = (
            frame_rot(leg.u_up, leg.h_up, tb.dir_upper, tb.hinge),
            frame_rot(leg.u_lo, leg.h_lo, tb.dir_lower, tb.hinge),
        );
        knees[s] = tb.mid;
    }

    // Trunk frame for the arms.
    let u_t = pitch(p.lean) * sidel(p.side) * V3::Z;
    let f_t = pitch(p.lean) * f;

    let mut rot = vec![Quat::IDENTITY; n];
    let mut world: Vec<Pose> = Vec::with_capacity(n);
    let mut loc = V3::ZERO;
    let mut arm_w = [(Quat::IDENTITY, Quat::IDENTITY); 2];
    let mut foot_err = [0.0; 2];
    #[expect(
        clippy::needless_range_loop,
        reason = "j indexes joints, their kinds and the output rotations together"
    )]
    for j in 0..n {
        let parent = match sk.joints[j].parent {
            Some(pi) => world[pi],
            None => rig.root_g,
        };
        let rest = parent * sk.joints[j].rest_local;
        let mut jl = V3::ZERO;
        match rig.kind[j] {
            JKind::Hips => {
                let lr = rest.inverse() * hp;
                jl = lr.translation;
                loc = jl;
                rot[j] = lr.rotation.normalize();
            }
            JKind::Spine(k) => {
                let c = rig.spine[k].1;
                let frac = (k as f64 + 1.0) / rig.spine.len() as f64;
                let tw = p.pelvis_yaw * (1.0 - 1.5 * frac);
                let d = pitch(c * p.lean)
                    * sidel(c * p.side)
                    * Quat::from_rotation_z(p.yaw - rig.yaw_rest + tw)
                    * rig.base(j);
                rot[j] = (rest.rotation.inverse() * d).normalize();
            }
            JKind::Neck => {
                let d = look_q(p, rest.translation, 0.5)
                    * pitch(0.75 * p.lean)
                    * sidel(0.75 * p.side)
                    * yq
                    * rig.base(j);
                rot[j] = (rest.rotation.inverse() * d).normalize();
            }
            JKind::Head => {
                let d = look_q(p, rest.translation, 1.0)
                    * pitch(0.5 * p.lean)
                    * sidel(0.5 * p.side)
                    * yq
                    * rig.base(j);
                rot[j] = (rest.rotation.inverse() * d).normalize();
            }
            JKind::ULeg(s) => rot[j] = (rest.rotation.inverse() * leg_w[s].0).normalize(),
            JKind::LLeg(s) => rot[j] = (rest.rotation.inverse() * leg_w[s].1).normalize(),
            JKind::Foot(s) => {
                rot[j] = (rest.rotation.inverse() * foot_target[s].rotation).normalize();
                if p.feet[s].stance {
                    foot_err[s] = (rest.translation - foot_target[s].translation).length();
                }
            }
            JKind::Toes(s) => {
                let g = &p.feet[s];
                if let (Some((qf, anchor)), true) = (g.toes, g.toes_w > 0.0) {
                    let mut d = qf;
                    if let (Some(tl), Some(anchor)) = (rig.feet[s].toe_on_toes, anchor) {
                        let pred = qf * tl;
                        let want = anchor - rest.translation;
                        if pred.length() > 1e-6 && want.length() > 1e-6 {
                            d = (Quat::from_rotation_arc(pred.normalize(), want.normalize()) * qf)
                                .normalize();
                        }
                    }
                    let rel = (rest.rotation.inverse() * d).normalize();
                    rot[j] = Quat::IDENTITY
                        .slerp(rel, g.toes_w.clamp(0.0, 1.0))
                        .normalize();
                }
            }
            JKind::UArm(s) => {
                let arm = &rig.arms[s];
                let sh = rest.translation;
                let out = if s == 0 { l } else { -l };
                let hang = (-u_t + out * 0.10 + f_t * 0.04).normalize();
                let g = &p.hands[s];
                let sw = Quat::from_axis_angle(-l, g.swing);
                let reach = 0.985 * (arm.a + arm.b);
                let t_hang = sh + (sw * hang) * reach;
                let goal = if g.thigh {
                    Some(
                        hips_j[s].lerp(knees[s], 0.62)
                            + V3::Z * (rig.thigh_r + 0.025 * rig.scale())
                            + out * 0.02 * rig.scale(),
                    )
                } else {
                    g.point
                };
                let tgt = match goal {
                    Some(gp) => t_hang.lerp(gp, g.w.clamp(0.0, 1.0)),
                    None => t_hang,
                };
                let pole = (-f_t * 1.0 + out * 0.7 - u_t * 0.3).normalize();
                let tb = two_bone(sh, tgt, arm.a, arm.b, pole, EXT_HARD, ELBOW_FLEX_MAX);
                arm_w[s] = (
                    frame_rot(arm.u_up, arm.h_up, tb.dir_upper, tb.hinge),
                    frame_rot(arm.u_lo, arm.h_lo, tb.dir_lower, tb.hinge),
                );
                rot[j] = (rest.rotation.inverse() * arm_w[s].0).normalize();
            }
            JKind::LArm(s) => rot[j] = (rest.rotation.inverse() * arm_w[s].1).normalize(),
            JKind::Hand(_) | JKind::Other => {}
        }
        let w = rest * Pose::from_parts(jl, rot[j]);
        world.push(w);
    }
    let com = sk.com(&world);
    Solved {
        loc,
        rot,
        world,
        com,
        foot_err,
    }
}

/// Palm-centre position of a hand in a solved pose.
pub(crate) fn hand_point(rig: &Rig, s: &Solved, side: usize) -> V3 {
    s.world[rig.arms[side].hand].transform_point(rig.arms[side].eff_hand)
}

/// Place the pelvis so the measured centre of mass equals `target`. With `fix_z`, the ischial
/// height is held and only the horizontal centre of mass is matched.
pub(crate) fn solve_com(
    rig: &Rig,
    p: &mut Posture,
    target: V3,
    fix_z: Option<f64>,
    offset: V3,
) -> Solved {
    p.isch = target - offset;
    if let Some(z) = fix_z {
        p.isch.z = z;
    }
    let mut prev: Option<(V3, V3)> = None;
    let mut gain = 1.0;
    let mut best: Option<(f64, Solved, V3)> = None;
    for _ in 0..24 {
        let s = solve(rig, p);
        let mut err = target - s.com;
        if fix_z.is_some() {
            err.z = 0.0;
        }
        let e = err.length();
        let done = e < 1e-10;
        if best.as_ref().is_none_or(|b| e < b.0) {
            best = Some((e, s.clone(), p.isch));
        }
        if done {
            return s;
        }
        if let Some((pi, pc)) = prev {
            let di = p.isch - pi;
            let dc = s.com - pc;
            let dd = di.length_squared();
            if dd > 1e-18 {
                gain = (dc.dot(di) / dd).clamp(0.2, 1.5);
            }
        }
        prev = Some((p.isch, s.com));
        p.isch += err / gain;
    }
    match best {
        Some((_, s, isch)) => {
            p.isch = isch;
            s
        }
        None => solve(rig, p),
    }
}

/// How far (along +Z) the pelvis may rise before a stance leg exceeds `ext` of its length.
/// Negative means it must drop. Swing feet out of reach are pulled in by [`solve`]; the
/// smoothing pass lowers the pelvis ahead of each touchdown.
pub(crate) fn pelvis_room(rig: &Rig, s: &Solved, p: &Posture, ext: f64) -> Option<f64> {
    let mut room: Option<f64> = None;
    for side in 0..2 {
        if !p.feet[side].stance {
            continue;
        }
        let leg = &rig.legs[side];
        let hip = s.world[leg.upper].translation;
        let ankle = (p.feet[side].sole * rig.feet[side].foot_in_sole).translation;
        let r = ext * (leg.a + leg.b);
        let v = hip - ankle;
        let disc = v.z * v.z - v.length_squared() + r * r;
        let up = if disc >= 0.0 {
            -v.z + disc.sqrt()
        } else {
            -v.z
        };
        room = Some(room.map_or(up, |x: f64| x.min(up)));
    }
    room
}
