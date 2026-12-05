//! Interaction primitives (R3 §2.4): sit down, stand up, reach, jump.
//!
//! * Sit: the pelvis descends on a minimum-jerk path while the trunk lean is solved every
//!   instant so the measured centre of mass stays inside the feet polygon (≥ 3 cm from its
//!   rear edge) until the ischial point is on the seat; support then transfers to the seat.
//! * Stand: flexion-momentum (trunk forward until the centre of mass is 3 cm inside the feet
//!   with the pelvis still seated), seat-off and extension, phase fractions 0.28 / 0.72 of
//!   1.75 s·sqrt(g_E/g).
//! * Reach: minimum-jerk hand path (lifted over surfaces), Fitts timing, trunk lean when the
//!   arm alone is short, centre of mass held over the feet.
//! * Jump: crouch, push (take-off speed bounded by a leg-extension acceleration limit),
//!   exactly ballistic flight under the declared gravity, landing absorbed over a depth that
//!   bounds the peak ground force, recovery.

use crate::math::{Pose, G_EARTH, V3};
use crate::skeleton::PhaseKind;
use crate::{Result, WorldError};

use super::body::Rig;
use super::com::{ballistic, bump, min_speed_flight, minjerk, smoothstep, Quintic};
use super::footsteps::snap;
use super::frame::Stage;
use super::ik::{hand_point, FootGoal, HandGoal};
use super::realize::{at_extension, realize, rest_offset, solve_lean, standing};
use super::seg::{Eval, Phases, RawSpan, RootGoal, Seat, SpanPoint, State};

fn foot_spans(
    rig: &Rig,
    feet: &[Pose; 2],
    bodies: &[Option<usize>; 2],
    t0: f64,
    t1: f64,
) -> Vec<RawSpan> {
    let mut out = Vec::new();
    for s in 0..2 {
        for p in &rig.feet[s].pts {
            out.push(RawSpan {
                point: SpanPoint::Rig(p.0),
                t0,
                t1,
                anchor: feet[s].transform_point(p.1),
                body: bodies[s],
            });
        }
    }
    out
}

fn stance_goals(feet: &[Pose; 2]) -> [FootGoal; 2] {
    let g = |s: Pose| FootGoal {
        sole: s,
        stance: true,
        swing: None,
        toes: None,
        toes_w: 0.0,
        roll: None,
    };
    [g(feet[0]), g(feet[1])]
}

/// Rear edge of the feet polygon along `f`, measured from `origin`.
fn rear_edge(rig: &Rig, feet: &[Pose; 2], origin: V3, f: V3) -> f64 {
    let mut m = f64::INFINITY;
    for (s, foot) in feet.iter().enumerate() {
        for p in &rig.feet[s].pts {
            m = m.min((foot.transform_point(p.1) - origin).dot(f));
        }
    }
    m
}

// ------------------------------------------------------------------------------- sit

/// Sitting down (descent + transfer + hold), or a seated hold when the first two are zero.
#[derive(Clone, Debug)]
pub(crate) struct SitSeg {
    pub dur: f64,
    t_d: f64,
    t_t: f64,
    feet: [Pose; 2],
    yaw: f64,
    p0: V3,
    p1: V3,
    x0: f64,
    x_rear: f64,
    x_seat: f64,
    origin: V3,
    look: Option<V3>,
}

impl SitSeg {
    pub fn eval(&self, t: f64) -> Eval {
        let mut p = standing(&self.feet, self.yaw, self.look);
        let (isch, front, thigh_w, fwd_arm) = if t < self.t_d {
            let s = minjerk(t / self.t_d);
            // Arms reach forward as a counterweight and stay there until the seat is reached.
            (
                self.p0.lerp(self.p1, s),
                self.x0 + (self.x_rear - self.x0) * s,
                0.0,
                SIT_ARMS * smoothstep((s / 0.6).min(1.0)),
            )
        } else if t < self.t_d + self.t_t {
            let u = minjerk((t - self.t_d) / self.t_t.max(1e-6));
            (
                self.p1,
                self.x_rear + (self.x_seat - self.x_rear) * u,
                u,
                SIT_ARMS * (1.0 - u),
            )
        } else {
            (self.p1, self.x_seat, 1.0, 0.0)
        };
        p.isch = isch;
        for h in p.hands.iter_mut() {
            *h = HandGoal {
                swing: fwd_arm,
                point: None,
                thigh: true,
                w: thigh_w,
            };
        }
        Eval {
            posture: p,
            root: RootGoal::Lean {
                front,
                origin: self.origin,
            },
            flight: false,
            zmp: None,
            track_z: false,
        }
    }
}

/// Forward arm swing used as a counterweight while sitting down / standing up, rad.
const SIT_ARMS: f64 = 0.9;

/// Forward tilt of the shank when seated with the feet tucked, rad.
const SEAT_SHANK: f64 = 20.0 * std::f64::consts::PI / 180.0;

/// Seat geometry resolved for a character.
pub(crate) struct SeatPlan {
    /// Feet centre (ground x, y) and facing (away from the seat).
    pub feet_center: (f64, f64),
    pub yaw: f64,
    pub width: f64,
    /// Ischial target on the seat.
    pub isch: V3,
    /// Approach point further out in front.
    pub approach: (f64, f64),
    pub body: usize,
    pub notes: Vec<String>,
}

/// Work out where to put the feet and the pelvis for sitting on body `idx`.
pub(crate) fn plan_seat(
    rig: &Rig,
    stage: &Stage,
    top: &super::nav::TopSurface,
    idx: usize,
    from: V3,
    body_pts: &[V3],
) -> Result<SeatPlan> {
    let sc = rig.scale();
    let c = top.center;
    let floor = stage
        .down(from.x, from.y, from.z + 0.3 * rig.leg_len)
        .map_or(from.z, |h| h.h);
    let seat_h = c.z - floor;
    let knee_h = rig.feet[0].ankle_h + rig.legs[0].b;
    let ratio = seat_h / knee_h;
    if !(0.6..=1.4).contains(&ratio) {
        return Err(WorldError::Invalid(format!(
            "seat '{}' is {:.2} m high = {:.2}x knee height {:.2} m (allowed 0.6-1.4x)",
            stage.body_name(idx),
            seat_h,
            ratio,
            knee_h
        )));
    }
    if top.normal.z < 30f64.to_radians().cos() {
        return Err(WorldError::Invalid(format!(
            "seat '{}' top is tilted {:.0} deg (max 30)",
            stage.body_name(idx),
            top.normal.z.acos().to_degrees()
        )));
    }
    // Front: away from a backrest if there is one, else towards the character.
    let high: Vec<V3> = body_pts
        .iter()
        .copied()
        .filter(|p| p.z > c.z + 0.15 * sc)
        .collect();
    let mut front = if high.is_empty() {
        V3::new(from.x - c.x, from.y - c.y, 0.0)
    } else {
        let m = high.iter().fold(V3::ZERO, |a, b| a + *b) / high.len() as f64;
        V3::new(c.x - m.x, c.y - m.y, 0.0)
    };
    if front.length() < 1e-6 {
        front = V3::X;
    }
    let front = front.normalize();
    let inside =
        |t: f64| super::nav::poly_dist(&top.outline, (c.x + front.x * t, c.y + front.y * t)) <= 0.0;
    let edge = |dir: f64| {
        let (mut lo, mut hi) = (0.0, 3.0);
        for _ in 0..40 {
            let m = 0.5 * (lo + hi);
            if inside(dir * m) {
                lo = m;
            } else {
                hi = m;
            }
        }
        lo
    };
    let e_front = edge(1.0);
    let e_back = edge(-1.0);
    let leg = &rig.legs[0];
    let foot = &rig.feet[0];
    let hip_h = seat_h + rig.thigh_r;
    // Feet tucked under the knees (shank tilted forward by SEAT_SHANK, foot flat), knees just
    // past the seat's front edge: the pelvis then lands close enough behind the heels for the
    // centre of mass to stay over the feet during the descent.
    let knee_hh = foot.ankle_h + leg.b * SEAT_SHANK.cos();
    let dz = knee_hh - hip_h;
    if dz.abs() >= leg.a {
        return Err(WorldError::Invalid(format!(
            "seat height {seat_h:.2} m cannot be reached with thigh {:.2} m",
            leg.a
        )));
    }
    let dx = (leg.a * leg.a - dz * dz).sqrt();
    let knee_x = e_front + 0.05 * sc;
    let ankle_x = knee_x - leg.b * SEAT_SHANK.sin();
    let feet_x = ankle_x + foot.center.x;
    let isch_x = (knee_x - dx).clamp(-e_back + 0.05 * sc, e_front - 0.10 * sc);
    let isch = V3::new(c.x + front.x * isch_x, c.y + front.y * isch_x, c.z + 0.002);
    let fc = (c.x + front.x * feet_x, c.y + front.y * feet_x);
    let back_off = 0.35 * sc;
    Ok(SeatPlan {
        feet_center: fc,
        yaw: front.y.atan2(front.x),
        width: 0.85 * rig.hip_width,
        isch,
        approach: (fc.0 + front.x * back_off, fc.1 + front.y * back_off),
        body: idx,
        notes: vec![format!(
            "SEAT '{}' h={:.3} m ({:.2}x knee) front edge {:.2} m from centre, pelvis {:.2} m behind it",
            stage.body_name(idx),
            seat_h,
            ratio,
            e_front,
            e_front - isch_x
        )],
    })
}

/// Build the descent onto the seat from a standing state over the seat-front feet.
pub(crate) fn build_sit(
    rig: &Rig,
    state: &State,
    seat: &SeatPlan,
    g: f64,
    hold: f64,
) -> Result<(SitSeg, Vec<RawSpan>, Phases, State)> {
    let sc = (G_EARTH / g).sqrt();
    let yaw = state.yaw;
    let f = V3::new(yaw.cos(), yaw.sin(), 0.0);
    let origin = super::footsteps::feet_center(rig, &state.feet);
    // Standing pose now.
    let ev0 = Eval {
        posture: standing(&state.feet, yaw, state.look),
        root: RootGoal::Com(state.com),
        flight: false,
        zmp: None,
        track_z: false,
    };
    let mut off = rest_offset(rig);
    let r0 = realize(rig, &ev0, &mut off, None);
    let p0 = r0.posture.isch;
    let x0 = (r0.s.com - origin).dot(f);
    let x_rear = rear_edge(rig, &state.feet, origin, f) + 0.03;
    // Seated pose with a slight lean and hands on the thighs.
    let mut ps = standing(&state.feet, yaw, state.look);
    ps.isch = seat.isch;
    ps.lean = 0.10;
    for h in ps.hands.iter_mut() {
        *h = HandGoal {
            swing: 0.0,
            point: None,
            thigh: true,
            w: 1.0,
        };
    }
    let s_seat = super::ik::solve(rig, &ps);
    if s_seat.foot_err.iter().any(|e| *e > 1e-4) {
        return Err(WorldError::Invalid(format!(
            "seated pose cannot keep the feet planted (foot error {:.3} m)",
            s_seat.foot_err[0].max(s_seat.foot_err[1])
        )));
    }
    let x_seat = (s_seat.com - origin).dot(f);
    let t_d = 1.4 * sc;
    let t_t = 0.25 * sc;
    let seg = SitSeg {
        dur: t_d + t_t + hold,
        t_d,
        t_t,
        feet: state.feet,
        yaw,
        p0,
        p1: seat.isch,
        x0,
        x_rear,
        x_seat,
        origin,
        look: state.look,
    };
    // Feasibility: the lean stays within range and the feet stay planted.
    for i in 1..=20 {
        let t = seg.dur * i as f64 / 20.0;
        let ev = seg.eval(t);
        if let RootGoal::Lean { front, origin } = ev.root {
            let (s, _, ok) = solve_lean(rig, ev.posture, front, origin);
            if !ok {
                return Err(WorldError::Invalid(format!(
                    "sitting needs more than 60 deg trunk lean to keep the centre of mass over the feet at {:.0}% of the descent; seat too low or too deep",
                    100.0 * t / seg.dur
                )));
            }
            if s.foot_err.iter().any(|e| *e > 1e-3) {
                return Err(WorldError::Invalid(format!(
                    "sitting: feet cannot stay planted (error {:.3} m)",
                    s.foot_err[0].max(s.foot_err[1])
                )));
            }
        }
    }
    let mut spans = foot_spans(rig, &state.feet, &state.bodies, 0.0, seg.dur);
    spans.push(RawSpan {
        point: SpanPoint::Pelvis,
        t0: t_d,
        t1: seg.dur,
        anchor: seat.isch,
        body: Some(seat.body),
    });
    let phases = vec![
        (PhaseKind::Transition, 0.0, t_d + t_t),
        (PhaseKind::Sit, t_d + t_t, seg.dur),
    ];
    let mut end = state.clone();
    end.com = s_seat.com;
    end.vel = V3::ZERO;
    end.seat = Some(Seat {
        isch: seat.isch,
        body: seat.body,
        stand_isch: p0,
        stand_com: r0.s.com,
    });
    Ok((seg, spans, phases, end))
}

/// A seated hold of `dur` seconds.
pub(crate) fn seated_hold(
    rig: &Rig,
    state: &State,
    dur: f64,
) -> Result<(SitSeg, Vec<RawSpan>, Phases, State)> {
    let Some(seat) = &state.seat else {
        return Err(WorldError::Invalid("not seated".into()));
    };
    let yaw = state.yaw;
    let f = V3::new(yaw.cos(), yaw.sin(), 0.0);
    let origin = super::footsteps::feet_center(rig, &state.feet);
    let x = (state.com - origin).dot(f);
    let seg = SitSeg {
        dur,
        t_d: 0.0,
        t_t: 0.0,
        feet: state.feet,
        yaw,
        p0: seat.isch,
        p1: seat.isch,
        x0: x,
        x_rear: x,
        x_seat: x,
        origin,
        look: state.look,
    };
    let mut spans = foot_spans(rig, &state.feet, &state.bodies, 0.0, dur);
    spans.push(RawSpan {
        point: SpanPoint::Pelvis,
        t0: 0.0,
        t1: dur,
        anchor: seat.isch,
        body: Some(seat.body),
    });
    Ok((seg, spans, vec![(PhaseKind::Sit, 0.0, dur)], state.clone()))
}

// ------------------------------------------------------------------------------- stand up

#[derive(Clone, Debug)]
pub(crate) struct RiseSeg {
    pub dur: f64,
    t_a: f64,
    feet: [Pose; 2],
    yaw: f64,
    p1: V3,
    p_stand: V3,
    x_seat: f64,
    x_a: f64,
    x_stand: f64,
    origin: V3,
    look: Option<V3>,
}

impl RiseSeg {
    pub fn eval(&self, t: f64) -> Eval {
        let mut p = standing(&self.feet, self.yaw, self.look);
        let (isch, front, thigh_w, arm) = if t < self.t_a {
            let u = minjerk(t / self.t_a);
            (
                self.p1,
                self.x_seat + (self.x_a - self.x_seat) * u,
                1.0 - u,
                SIT_ARMS * u,
            )
        } else {
            let s = minjerk((t - self.t_a) / (self.dur - self.t_a));
            (
                self.p1.lerp(self.p_stand, s),
                self.x_a + (self.x_stand - self.x_a) * s,
                0.0,
                SIT_ARMS * (1.0 - s),
            )
        };
        p.isch = isch;
        for h in p.hands.iter_mut() {
            *h = HandGoal {
                swing: arm,
                point: None,
                thigh: true,
                w: thigh_w,
            };
        }
        Eval {
            posture: p,
            root: RootGoal::Lean {
                front,
                origin: self.origin,
            },
            flight: false,
            zmp: None,
            track_z: false,
        }
    }
}

pub(crate) fn build_rise(
    rig: &Rig,
    state: &State,
    g: f64,
) -> Result<(RiseSeg, Vec<RawSpan>, Phases, State)> {
    let Some(seat) = &state.seat else {
        return Err(WorldError::Invalid("stand up: not seated".into()));
    };
    let sc = (G_EARTH / g).sqrt();
    let yaw = state.yaw;
    let f = V3::new(yaw.cos(), yaw.sin(), 0.0);
    let origin = super::footsteps::feet_center(rig, &state.feet);
    let dur = 1.75 * sc;
    let seg = RiseSeg {
        dur,
        t_a: 0.28 * dur,
        feet: state.feet,
        yaw,
        p1: seat.isch,
        p_stand: seat.stand_isch,
        x_seat: (state.com - origin).dot(f),
        x_a: rear_edge(rig, &state.feet, origin, f) + 0.03,
        x_stand: (seat.stand_com - origin).dot(f),
        origin,
        look: state.look,
    };
    for i in 0..=20 {
        let t = dur * i as f64 / 20.0;
        let ev = seg.eval(t);
        if let RootGoal::Lean { front, origin } = ev.root {
            let (s, _, ok) = solve_lean(rig, ev.posture, front, origin);
            if !ok {
                return Err(WorldError::Invalid(format!(
                    "standing up needs more than 60 deg trunk lean at {:.0}% of the rise; move the feet back or raise the seat",
                    100.0 * t / dur
                )));
            }
            if s.foot_err.iter().any(|e| *e > 1e-3) {
                return Err(WorldError::Invalid(
                    "standing up: feet cannot stay planted".into(),
                ));
            }
        }
    }
    let mut spans = foot_spans(rig, &state.feet, &state.bodies, 0.0, dur);
    spans.push(RawSpan {
        point: SpanPoint::Pelvis,
        t0: 0.0,
        t1: seg.t_a,
        anchor: seat.isch,
        body: Some(seat.body),
    });
    let mut end = state.clone();
    end.com = seat.stand_com;
    end.vel = V3::ZERO;
    end.seat = None;
    Ok((seg, spans, vec![(PhaseKind::Transition, 0.0, dur)], end))
}

// ------------------------------------------------------------------------------- reach

#[derive(Clone, Debug)]
pub(crate) struct ReachSeg {
    pub dur: f64,
    t_r: f64,
    t_h: f64,
    feet: [Pose; 2],
    yaw: f64,
    com: V3,
    hand: usize,
    start: V3,
    target: V3,
    lift: f64,
    lean: f64,
    look: Option<V3>,
}

impl ReachSeg {
    fn path(&self, u: f64) -> V3 {
        let s = minjerk(u);
        self.start.lerp(self.target, s) + V3::Z * (self.lift * bump(u))
    }
    pub fn eval(&self, t: f64) -> Eval {
        let mut p = standing(&self.feet, self.yaw, self.look);
        let (pt, lean) = if t < self.t_r {
            let u = t / self.t_r;
            (self.path(u), self.lean * minjerk(u))
        } else if t < self.t_r + self.t_h {
            (self.target, self.lean)
        } else {
            let u = ((t - self.t_r - self.t_h) / self.t_r).min(1.0);
            (self.path(1.0 - u), self.lean * (1.0 - minjerk(u)))
        };
        p.lean = lean;
        p.hands[self.hand] = HandGoal {
            swing: 0.0,
            point: Some(pt),
            thigh: false,
            w: 1.0,
        };
        Eval {
            posture: p,
            root: RootGoal::Com(self.com),
            flight: false,
            zmp: None,
            track_z: false,
        }
    }
    pub fn hold_window(&self) -> (f64, f64) {
        (self.t_r, self.t_r + self.t_h)
    }
}

/// Smallest lean (0–60°: trunk flexion across a table) at which the hand reaches `target` from the stance in `state`, and
/// the residual distance at that lean.
pub(crate) fn reach_lean(rig: &Rig, state: &State, hand: usize, target: V3) -> (f64, f64) {
    let eval = |lean: f64| -> f64 {
        let mut p = standing(&state.feet, state.yaw, Some(target));
        p.lean = lean;
        p.hands[hand] = HandGoal {
            swing: 0.0,
            point: Some(target),
            thigh: false,
            w: 1.0,
        };
        let c = V3::new(
            state.com.x,
            state.com.y,
            0.5 * (state.feet[0].translation.z + state.feet[1].translation.z) + rig.h_com,
        );
        let ev = Eval {
            posture: p,
            root: RootGoal::Com(c),
            flight: false,
            zmp: None,
            track_z: false,
        };
        let mut off = rest_offset(rig);
        let r = realize(rig, &ev, &mut off, None);
        (hand_point(rig, &r.s, hand) - target).length()
    };
    let tol = 0.004;
    let mut best = (0.0, eval(0.0));
    if best.1 <= tol {
        return best;
    }
    let step = 5f64.to_radians();
    let mut prev = 0.0;
    for k in 1..=12 {
        let th = step * k as f64;
        let e = eval(th);
        if e < best.1 {
            best = (th, e);
        }
        if e <= tol {
            let (mut lo, mut hi) = (prev, th);
            for _ in 0..12 {
                let m = 0.5 * (lo + hi);
                if eval(m) <= tol {
                    hi = m;
                } else {
                    lo = m;
                }
            }
            return (hi, eval(hi));
        }
        prev = th;
    }
    best
}

/// Build a standing reach from `state`.
pub(crate) fn build_reach(
    rig: &Rig,
    stage: &Stage,
    state: &State,
    hand: usize,
    target: V3,
    lean: f64,
    hold: f64,
) -> Result<(ReachSeg, Vec<RawSpan>, Phases, State)> {
    let ev0 = Eval {
        posture: standing(&state.feet, state.yaw, Some(target)),
        root: RootGoal::Com(state.com),
        flight: false,
        zmp: None,
        track_z: false,
    };
    let mut off = rest_offset(rig);
    let r0 = realize(rig, &ev0, &mut off, None);
    let start = hand_point(rig, &r0.s, hand);
    let d = (target - start).length();
    let t_r = (0.15 + 0.12 * (2.0 * d / 0.02).max(1.0).log2()).max(0.4);
    // Lift the hand path over any surface it would pass through or skim.
    let mut lift: f64 = 0.0;
    for i in 1..20 {
        let u = i as f64 / 20.0;
        let p = start.lerp(target, minjerk(u));
        let b = bump(u);
        if b < 0.05 {
            continue;
        }
        if let Some(h) = stage.down(p.x, p.y, p.z + 0.5) {
            // only surfaces the straight path would come within 5 cm of from above/below
            if h.h > p.z - 0.05 && h.h < p.z + 0.5 {
                lift = lift.max((h.h + 0.05 - p.z) / b);
            }
        }
    }
    let lift = lift.min(0.5);
    let com = V3::new(
        state.com.x,
        state.com.y,
        0.5 * (state.feet[0].translation.z + state.feet[1].translation.z) + rig.h_com,
    );
    let seg = ReachSeg {
        dur: 2.0 * t_r + hold,
        t_r,
        t_h: hold,
        feet: state.feet,
        yaw: state.yaw,
        com,
        hand,
        start,
        target,
        lift,
        lean,
        look: Some(target),
    };
    let spans = foot_spans(rig, &state.feet, &state.bodies, 0.0, seg.dur);
    let phases = vec![
        (PhaseKind::Transition, 0.0, t_r),
        (PhaseKind::Reach, t_r, t_r + hold),
        (PhaseKind::Transition, t_r + hold, seg.dur),
    ];
    let mut end = state.clone();
    end.vel = V3::ZERO;
    end.look = Some(target);
    Ok((seg, spans, phases, end))
}

// ------------------------------------------------------------------------------- jump

#[derive(Clone, Debug)]
pub(crate) struct JumpSeg {
    pub dur: f64,
    crouch: Quintic,
    t_c: f64,
    t_p: f64,
    c_cr: V3,
    c_to: V3,
    v0: V3,
    t_f: f64,
    g: V3,
    t_l: f64,
    c_td: V3,
    v_td: V3,
    rise: Quintic,
    feet0: [Pose; 2],
    feet1: [Pose; 2],
    rel0: [V3; 2],
    rel1: [V3; 2],
    tuck: f64,
    yaw: f64,
    look: Option<V3>,
}

impl JumpSeg {
    pub fn takeoff(&self) -> f64 {
        self.t_c + self.t_p
    }
    pub fn touchdown(&self) -> f64 {
        self.t_c + self.t_p + self.t_f
    }
    /// Centre-of-mass target at `t`.
    pub fn com(&self, t: f64) -> V3 {
        let (t1, t2, t3) = (self.t_c, self.takeoff(), self.touchdown());
        let t4 = t3 + self.t_l;
        if t < t1 {
            self.crouch.eval(t).0
        } else if t < t2 {
            // Cubic Hermite from rest at c_cr to (c_to, v0).
            let tp = self.t_p;
            let u = (t - t1) / tp;
            let h00 = 2.0 * u * u * u - 3.0 * u * u + 1.0;
            let h01 = -2.0 * u * u * u + 3.0 * u * u;
            let h11 = u * u * u - u * u;
            self.c_cr * h00 + self.c_to * h01 + self.v0 * (h11 * tp)
        } else if t < t3 {
            ballistic(self.c_to, self.v0, self.g, t - t2).0
        } else if t < t4 {
            let tau = t - t3;
            let a = -self.v_td / self.t_l;
            self.c_td + self.v_td * tau + a * (0.5 * tau * tau)
        } else {
            self.rise.eval(t - t4).0
        }
    }
    pub fn eval(&self, rig: &Rig, t: f64) -> Eval {
        let (t1, t2, t3) = (self.t_c, self.takeoff(), self.touchdown());
        let c = self.com(t);
        let mut p = standing(&self.feet0, self.yaw, self.look);
        let mut flight = false;
        let (lean, arm) = if t < t1 {
            let u = minjerk(t / t1);
            (0.45 * u, -0.6 * u)
        } else if t < t2 {
            let u = smoothstep((t - t1) / self.t_p);
            (0.45 + (0.25 - 0.45) * u, -0.6 + 1.4 * u)
        } else if t < t3 {
            let u = (t - t2) / self.t_f;
            (
                0.25 + (0.15 - 0.25) * smoothstep(u),
                0.8 - 0.5 * smoothstep(u),
            )
        } else if t < t3 + self.t_l {
            let u = smoothstep((t - t3) / self.t_l);
            (0.15 + 0.30 * u, 0.3 + 0.3 * u)
        } else {
            let u = minjerk((t - t3 - self.t_l) / self.rise.dur);
            (0.45 * (1.0 - u), 0.6 * (1.0 - u))
        };
        p.lean = lean;
        for h in p.hands.iter_mut() {
            h.swing = arm;
        }
        if t >= t2 && t < t3 {
            if t > t2 {
                flight = true;
            }
            let u = (t - t2) / self.t_f;
            let s = minjerk(u);
            for side in 0..2 {
                let rel = flight_rel(
                    self.rel0[side],
                    self.rel1[side],
                    self.tuck,
                    self.v0 * self.t_f,
                    u,
                );
                let q = self.feet0[side]
                    .rotation
                    .slerp(self.feet1[side].rotation, s);
                p.feet[side] = FootGoal {
                    sole: Pose::from_parts(c + rel, q.normalize()),
                    stance: false,
                    swing: None,
                    toes: None,
                    toes_w: 0.0,
                    roll: None,
                };
            }
        } else if t >= t3 {
            p.feet = stance_goals(&self.feet1);
        }
        let zmp = if t < t2 {
            Some(super::footsteps::feet_center(rig, &self.feet0))
        } else if t >= t3 {
            Some(super::footsteps::feet_center(rig, &self.feet1))
        } else {
            None
        };
        Eval {
            posture: p,
            root: RootGoal::Com(c),
            flight,
            zmp,
            track_z: true,
        }
    }
}

/// Landing peak-force bound in body weights (the motion lint's landing bound, R3 M8).
const LAND_MAX_BW: f64 = 4.5;

/// Foot position relative to the centre of mass at flight fraction `u`: the take-off layout
/// blended into the landing layout, lifted by the tuck `16u²(1−u)²` (feet pull up right after
/// take-off), minus `span·u(1−u)²` where `span` is
/// the take-off velocity times the flight time. That last term makes the feet leave the
/// ground with zero velocity (the COM moves at `v0`, the feet trail it), so the take-off has
/// no velocity jump.
fn flight_rel(rel0: V3, rel1: V3, tuck: f64, span: V3, u: f64) -> V3 {
    let u = u.clamp(0.0, 1.0);
    let w = u * (1.0 - u) * (1.0 - u);
    let lift = 16.0 * u * u * (1.0 - u) * (1.0 - u);
    rel0.lerp(rel1, minjerk(u)) + V3::Z * (tuck * lift) - span * w
}

/// Plan a jump from the feet in `state` (already facing the jump) to land with the feet
/// centre at `land` (ground point on a surface).
pub(crate) fn build_jump(
    rig: &Rig,
    stage: &Stage,
    state: &State,
    land: V3,
    step_max: f64,
    notes: &mut Vec<String>,
) -> Result<(JumpSeg, Vec<RawSpan>, Phases, State)> {
    let g = stage.ground.g;
    let gv = stage.ground.gravity();
    let sc = (G_EARTH / g).sqrt();
    let yaw = state.yaw;
    let f = V3::new(yaw.cos(), yaw.sin(), 0.0);
    let c0 = super::footsteps::feet_center(rig, &state.feet);
    // Landing feet: same relative layout, translated.
    let mut feet1 = state.feet;
    let mut bodies1 = state.bodies;
    for s in 0..2 {
        let o = state.feet[s].translation - c0;
        let p = V3::new(land.x + o.x, land.y + o.y, land.z);
        let sn = snap(
            rig,
            stage,
            s,
            p.x,
            p.y,
            super::seg::sole_yaw(&state.feet[s]),
            land.z,
            step_max,
        )
        .map_err(|e| WorldError::Invalid(format!("jump landing: {e}")))?;
        feet1[s] = sn.sole;
        bodies1[s] = Some(sn.body);
    }
    let c1 = super::footsteps::feet_center(rig, &feet1);
    let sh = rig.scale();
    let mk = |feet: &[Pose; 2], lean: f64| {
        let mut p = standing(feet, yaw, state.look);
        p.lean = lean;
        p
    };
    let mut pto = mk(&state.feet, 0.25);
    for h in pto.hands.iter_mut() {
        h.swing = 0.8;
    }
    let (s_to, _) = at_extension(rig, pto, c0 + f * (0.05 * sh), 0.95);
    let mut pcr = mk(&state.feet, 0.45);
    for h in pcr.hands.iter_mut() {
        h.swing = -0.6;
    }
    let crouch_at = c0 - f * (0.02 * sh);
    let mut ptd = mk(&feet1, 0.15);
    for h in ptd.hands.iter_mut() {
        h.swing = 0.3;
    }
    let (s_td, _) = at_extension(rig, ptd, c1 + f * (0.03 * sh), 0.95);
    let (c_to, c_td) = (s_to.com, s_td.com);
    let d = c_td - c_to;
    let (t_min, _) = min_speed_flight(d, gv);
    let mut t_f = t_min;
    let v_of = |t: f64| d / t - gv * (0.5 * t);
    // At least 20° of elevation for a recognisable jump.
    for _ in 0..200 {
        let v = v_of(t_f);
        let hz = (v.x * v.x + v.y * v.y).sqrt();
        if v.z.atan2(hz) >= 20f64.to_radians() {
            break;
        }
        t_f *= 1.02;
    }
    // Feet relative to the centre of mass at take-off and touchdown.
    let rel0 = [
        state.feet[0].translation - c_to,
        state.feet[1].translation - c_to,
    ];
    let rel1 = [feet1[0].translation - c_td, feet1[1].translation - c_td];
    let tuck = 0.12 * rig.leg_len;
    // Clearance of every sole sample over the stage during flight.
    let clear = |t_f: f64| -> bool {
        let v0 = v_of(t_f);
        for i in 1..40 {
            let u = i as f64 / 40.0;
            let c = ballistic(c_to, v0, gv, u * t_f).0;
            let s = minjerk(u);
            for side in 0..2 {
                let rel = flight_rel(rel0[side], rel1[side], tuck, v0 * t_f, u);
                let q = state.feet[side].rotation.slerp(feet1[side].rotation, s);
                let sole = Pose::from_parts(c + rel, q);
                for pt in rig.feet[side].samples.iter() {
                    let w = sole.transform_point(*pt);
                    if let Some(h) = stage.down(w.x, w.y, w.z + 0.5 * rig.leg_len) {
                        // Soles leave and reach the ground at the ends of the flight.
                        let lim = if !(0.1..=0.92).contains(&u) {
                            -0.002
                        } else {
                            0.01
                        };
                        if w.z - h.h < lim {
                            return false;
                        }
                    }
                }
            }
        }
        true
    };
    let a_max = 2.1 * G_EARTH;
    let land_of = |t: f64| {
        let vl = (v_of(t) + gv * t).length();
        let d_land = (vl * vl / (0.667 * g)).clamp(0.10 * rig.leg_len, 0.45 * rig.leg_len);
        // The landing decelerates the COM uniformly over `d_land` (see `com`), so the normal
        // force is m(a + g); 20% margin for the whole-body pass.
        (1.2 * (vl * vl / (2.0 * d_land) + g) / g, vl, d_land)
    };
    let search = |t0: f64| {
        let mut t = t0;
        for _ in 0..40 {
            if clear(t) {
                return Some(t);
            }
            t *= 1.06;
        }
        None
    };
    let elevated = search(t_f);
    // Hop-off fallback: the slowest arc that clears (a drop-down is a step off the edge), among
    // those whose landing stays under the bound when any does.
    let clearing: Vec<f64> = (0..=120)
        .map(|i| t_min * (0.5 + 0.025 * i as f64))
        .filter(|t| clear(*t))
        .collect();
    let soft: Vec<f64> = clearing
        .iter()
        .copied()
        .filter(|t| land_of(*t).0 <= LAND_MAX_BW)
        .collect();
    let slow = if soft.is_empty() { &clearing } else { &soft }
        .iter()
        .copied()
        .min_by(|a, b| v_of(*a).length().total_cmp(&v_of(*b).length()));
    if elevated.is_none() && slow.is_none() {
        return Err(WorldError::Invalid(
            "jump: no flight arc clears the obstacles between take-off and landing".into(),
        ));
    }
    // Crouch depth: the shallowest countermovement whose push gives the needed speed.
    let mut chosen = None;
    let mut last = None;
    for ext in [0.70, 0.62, 0.55] {
        let (s_cr, _) = at_extension(rig, pcr, crouch_at, ext);
        let d_push = (c_to - s_cr.com).length();
        let v_max = (2.0 * d_push * (a_max - g)).max(0.0).sqrt();
        let ok = |t: &f64| v_of(*t).length() <= v_max && land_of(*t).0 <= LAND_MAX_BW;
        if let Some(t) = elevated.filter(ok).or(slow.filter(ok)) {
            chosen = Some((t, s_cr.com, d_push, v_max));
            break;
        }
        last = Some((s_cr.com, d_push, v_max));
    }
    let (t_sel, c_cr, d_push, v_max) = match (chosen, last) {
        (Some(c), _) => c,
        (None, Some((_, d_push, v_max))) => {
            let t = slow.or(elevated).unwrap_or(t_f);
            let (pk, vl, dl) = land_of(t);
            return Err(WorldError::Invalid(if v_of(t).length() > v_max {
                format!(
                    "jump needs take-off speed {:.2} m/s; legs give at most {:.2} m/s under g={:.2} (push {:.2} m)",
                    v_of(t).length(),
                    v_max,
                    g,
                    d_push
                )
            } else {
                format!(
                    "landing peak force {pk:.1} BW exceeds {LAND_MAX_BW} BW (touchdown {vl:.2} m/s, absorb {dl:.2} m); lower the drop"
                )
            }));
        }
        (None, None) => return Err(WorldError::Invalid("jump: no crouch".into())),
    };
    if Some(t_sel) != elevated {
        notes.push(format!(
            "JUMP hop-off: the 20 deg arc is not feasible (legs or landing); slowest clear arc {:.2} m/s",
            v_of(t_sel).length()
        ));
    }
    t_f = t_sel;
    let v0 = v_of(t_f);
    let dp = c_to - c_cr;
    let peak = |t_p: f64| {
        let a_start = (dp * 6.0 - v0 * (2.0 * t_p)) / (t_p * t_p);
        let a_end = (dp * -6.0 + v0 * (4.0 * t_p)) / (t_p * t_p);
        (a_start - gv).length().max((a_end - gv).length())
    };
    let (lo, hi) = (0.12, (0.6 * sc).max(0.12));
    let t0 = (2.0 * d_push / v0.length().max(1e-3)).clamp(lo, hi);
    let mut cands: Vec<f64> = (0..=200)
        .map(|i| lo + (hi - lo) * i as f64 / 200.0)
        .collect();
    cands.sort_by(|a, b| (a - t0).abs().total_cmp(&(b - t0).abs()));
    let t_p = cands
        .iter()
        .copied()
        .find(|t| peak(*t) <= a_max)
        .unwrap_or_else(|| {
            cands
                .iter()
                .copied()
                .min_by(|a, b| peak(*a).total_cmp(&peak(*b)))
                .unwrap_or(t0)
        });
    let a_push = peak(t_p);
    if a_push > a_max * 1.25 {
        return Err(WorldError::Invalid(format!(
            "jump push needs {:.1} m/s2 of leg acceleration (limit {:.1})",
            a_push,
            a_max * 1.25
        )));
    }
    let v_td = v0 + gv * t_f;
    let vl = v_td.length();
    let d_land = (vl * vl / (0.667 * g)).clamp(0.10 * rig.leg_len, 0.45 * rig.leg_len);
    let peak_bw = land_of(t_f).0;
    let t_l = 2.0 * d_land / vl.max(1e-3);
    let c_low = c_td + v_td * (0.5 * t_l);
    // Standing on the landing feet.
    let mut stand1 = State {
        feet: feet1,
        bodies: bodies1,
        com: V3::new(c1.x, c1.y, c1.z + rig.h_com),
        vel: V3::ZERO,
        yaw,
        seat: None,
        look: state.look,
    };
    let ev = Eval {
        posture: standing(&feet1, yaw, state.look),
        root: RootGoal::Com(V3::new(
            c1.x + (state.com.x - c0.x),
            c1.y + (state.com.y - c0.y),
            c1.z + rig.h_com,
        )),
        flight: false,
        zmp: None,
        track_z: false,
    };
    let mut off = rest_offset(rig);
    let r_stand = realize(rig, &ev, &mut off, None);
    stand1.com = r_stand.s.com;
    let t_c = 0.6 * sc;
    let t_r = 0.9 * sc;
    let hold = 0.3 * sc;
    let seg = JumpSeg {
        dur: t_c + t_p + t_f + t_l + t_r + hold,
        crouch: Quintic::pv(state.com, state.vel, c_cr, V3::ZERO, t_c),
        t_c,
        t_p,
        c_cr,
        c_to,
        v0,
        t_f,
        g: gv,
        t_l,
        c_td,
        v_td,
        rise: Quintic::pv(c_low, V3::ZERO, stand1.com, V3::ZERO, t_r),
        feet0: state.feet,
        feet1,
        rel0,
        rel1,
        tuck,
        yaw,
        look: state.look,
    };
    // The landing crouch must keep the feet planted.
    {
        let ev = seg.eval(rig, seg.touchdown() + t_l);
        let mut off = rest_offset(rig);
        let r = realize(rig, &ev, &mut off, None);
        let fe = r.s.foot_err[0].max(r.s.foot_err[1]);
        if fe > 1e-3 {
            return Err(WorldError::Invalid(format!(
                "landing crouch of {d_land:.2} m is deeper than the knees allow (foot error {fe:.3} m)"
            )));
        }
    }
    notes.push(format!(
        "JUMP flight {:.3} s v0 {:.2} m/s ({:.0} deg) of max {:.2}; push {:.2} m in {:.2} s; land {:.2} m/s absorbed over {:.2} m, peak ~{:.1} BW",
        t_f,
        v0.length(),
        v0.z.atan2((v0.x * v0.x + v0.y * v0.y).sqrt()).to_degrees(),
        v_max,
        d_push,
        t_p,
        vl,
        d_land,
        peak_bw
    ));
    let mut spans = foot_spans(rig, &state.feet, &state.bodies, 0.0, seg.takeoff());
    spans.extend(foot_spans(rig, &feet1, &bodies1, seg.touchdown(), seg.dur));
    let phases = vec![
        (PhaseKind::Transition, 0.0, seg.takeoff()),
        (PhaseKind::Flight, seg.takeoff(), seg.touchdown()),
        (PhaseKind::Transition, seg.touchdown(), seg.dur),
    ];
    Ok((seg, spans, phases, stand1))
}
