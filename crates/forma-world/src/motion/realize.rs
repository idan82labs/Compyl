//! Turning an evaluated segment instant into a pose: centre-of-mass placement with the
//! stance-leg reach cap (Kovar-style root projection), and the trunk-lean solve used while the
//! pelvis is held (sitting down / standing up).

use crate::math::V3;

use super::body::Rig;
use super::ik::{pelvis_room, solve, solve_com, FootGoal, HandGoal, Posture, Solved};
use super::seg::{Eval, RootGoal};

/// Legs are kept below this fraction of their length (knee ≥ ~11° for equal segments); the
/// hard IK limit is 0.9999, leaving slack for the horizontal re-solve and resampling.
pub(crate) const EXT_CAP: f64 = 0.995;

/// Lean range for the lean solve, rad (−17° … 60°; R3 §2.10: max trunk flexion 60°).
pub(crate) const LEAN_MIN: f64 = -0.3;
pub(crate) const LEAN_MAX: f64 = 60.0 * std::f64::consts::PI / 180.0;

/// Realized pose plus what was decided.
#[derive(Clone, Debug)]
pub(crate) struct Realized {
    pub s: Solved,
    pub posture: Posture,
    /// Lean solve hit a bound.
    pub lean_fail: bool,
}

/// Initial guess of (centre of mass − ischial point).
pub(crate) fn rest_offset(rig: &Rig) -> V3 {
    let isch = rig.rest_al[rig.hips].transform_point(rig.isch_local);
    rig.com_rest - isch
}

/// Unconstrained centre-of-mass solve; returns the pose and the pelvis room.
pub(crate) fn probe(rig: &Rig, ev: &Eval, offset: &mut V3) -> (Solved, Posture, f64) {
    let mut p = ev.posture;
    match ev.root {
        RootGoal::Com(c) => {
            // On the ground the pelvis height follows the planned centre-of-mass height at the
            // standing offset (smooth; the free vertical solve jumps as the swing leg folds),
            // with the horizontal centre of mass on target. In flight the whole-body centre of
            // mass follows the ballistic arc exactly.
            let fix = if ev.flight {
                None
            } else {
                Some(c.z - rest_offset(rig).z)
            };
            let s = solve_com(rig, &mut p, c, fix, *offset);
            *offset = s.com - p.isch;
            let room = if ev.flight {
                0.0
            } else {
                pelvis_room(rig, &s, &p, EXT_CAP).map_or(0.0, |r| r.min(0.0))
            };
            (s, p, room)
        }
        RootGoal::Lean { front, origin } => {
            let (s, p, _) = solve_lean(rig, ev.posture, front, origin);
            (s, p, 0.0)
        }
    }
}

/// Final pose: centre of mass on target, pelvis lowered by `delta` (≤ 0) when given, or by
/// the exact local room when `None`.
pub(crate) fn realize(rig: &Rig, ev: &Eval, offset: &mut V3, delta: Option<f64>) -> Realized {
    match ev.root {
        RootGoal::Com(c) => {
            let (s, mut p, room) = probe(rig, ev, offset);
            let d = if ev.flight {
                0.0
            } else {
                delta.unwrap_or(room)
            };
            if d >= -1e-12 {
                return Realized {
                    s,
                    posture: p,
                    lean_fail: false,
                };
            }
            let mut z = p.isch.z + d;
            let mut s = solve_com(rig, &mut p, c, Some(z), *offset);
            // Lowering at a fixed centre of mass shifts the pelvis horizontally; re-check the
            // final pose against a reach between the cap and the hard limit.
            let guard = 0.5 * (EXT_CAP + super::ik::EXT_HARD);
            for _ in 0..4 {
                match pelvis_room(rig, &s, &p, guard) {
                    Some(r) if r < -1e-7 => {
                        z += r;
                        s = solve_com(rig, &mut p, c, Some(z), *offset);
                    }
                    _ => break,
                }
            }
            Realized {
                s,
                posture: p,
                lean_fail: false,
            }
        }
        RootGoal::Lean { front, origin } => {
            let (s, p, ok) = solve_lean(rig, ev.posture, front, origin);
            Realized {
                s,
                posture: p,
                lean_fail: !ok,
            }
        }
    }
}

/// Solve the trunk lean so that the centre of mass sits at `front` along the facing direction
/// from `origin`, with the pelvis held. Returns (pose, posture, within bounds).
pub(crate) fn solve_lean(
    rig: &Rig,
    mut p: Posture,
    front: f64,
    origin: V3,
) -> (Solved, Posture, bool) {
    let f = V3::new(p.yaw.cos(), p.yaw.sin(), 0.0);
    let g = |th: f64, p: &mut Posture| {
        p.lean = th;
        let s = solve(rig, p);
        ((s.com - origin).dot(f) - front, s)
    };
    let (mut a, mut b) = (LEAN_MIN, LEAN_MAX);
    let (mut fa, sa) = g(a, &mut p);
    let (mut fb, sb) = g(b, &mut p);
    if fa > 0.0 {
        p.lean = a;
        return (sa, p, false);
    }
    if fb < 0.0 {
        p.lean = b;
        return (sb, p, false);
    }
    let mut side = 0i8;
    let mut best = sb;
    for _ in 0..80 {
        let c = (b * fa - a * fb) / (fa - fb);
        let (fc, sc) = g(c, &mut p);
        best = sc;
        if fc.abs() < 1e-10 || (b - a).abs() < 1e-12 {
            break;
        }
        if fc * fb > 0.0 {
            b = c;
            fb = fc;
            if side == -1 {
                fa *= 0.5;
            }
            side = -1;
        } else {
            a = c;
            fa = fc;
            if side == 1 {
                fb *= 0.5;
            }
            side = 1;
        }
    }
    (best, p, true)
}

/// A standing posture over `feet` facing `yaw` with neutral arms.
pub(crate) fn standing(feet: &[crate::math::Pose; 2], yaw: f64, look: Option<V3>) -> Posture {
    let fg = |s: crate::math::Pose| FootGoal {
        sole: s,
        stance: true,
        swing: None,
        toes: None,
        toes_w: 0.0,
        roll: None,
    };
    Posture {
        isch: V3::ZERO,
        yaw,
        pelvis_yaw: 0.0,
        lean: 0.0,
        side: 0.0,
        feet: [fg(feet[0]), fg(feet[1])],
        hands: [HandGoal::default(), HandGoal::default()],
        look,
    }
}

/// Pose with the centre of mass over `hxy` and the stance legs at exactly `ext` of their
/// length (the pelvis is raised or lowered to get there). Returns the realized pose.
pub(crate) fn at_extension(rig: &Rig, mut p: Posture, hxy: V3, ext: f64) -> (Solved, Posture) {
    let h = 0.5 * (p.feet[0].sole.translation.z + p.feet[1].sole.translation.z);
    let target = V3::new(hxy.x, hxy.y, h + rig.h_com);
    let mut off = rest_offset(rig);
    let mut s = solve_com(rig, &mut p, target, None, off);
    off = s.com - p.isch;
    for _ in 0..4 {
        let room = pelvis_room(rig, &s, &p, ext).unwrap_or(0.0);
        if room.abs() < 1e-7 {
            break;
        }
        let z = p.isch.z + room;
        s = solve_com(rig, &mut p, target, Some(z), off);
    }
    (s, p)
}

/// Replace the T-/A-pose centre of mass by the neutral standing one (arms hanging, legs at
/// [`EXT_CAP`]): `com_rest` and `h_com` become the quiet-standing values every planner
/// targets.
pub(crate) fn calibrate(rig: &mut Rig) {
    let feet = [rig.rest_sole(0), rig.rest_sole(1)];
    let yaw = super::seg::mean_yaw(
        super::seg::sole_yaw(&feet[0]),
        super::seg::sole_yaw(&feet[1]),
    );
    let mut c = rig.com_rest;
    for _ in 0..3 {
        let (s, _) = at_extension(rig, standing(&feet, yaw, None), c, EXT_CAP);
        let h = 0.5 * (feet[0].translation.z + feet[1].translation.z);
        c = s.com;
        rig.com_rest = s.com;
        rig.h_com = s.com.z - h;
    }
}
