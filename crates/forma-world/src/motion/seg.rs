//! Shared segment plumbing: every action compiles into time segments that can be evaluated
//! at any instant into a [`Posture`] plus a root goal. Contact spans and phases are produced
//! in segment-local time and converted to frames by the compiler.

use crate::math::{Pose, V3};
use crate::skeleton::PhaseKind;

use super::ik::Posture;

/// Character state between segments (ground frame). Every segment starts and ends here, so
/// segments chain with continuous feet, centre of mass and velocity.
#[derive(Clone, Debug)]
pub(crate) struct State {
    /// Flat sole poses.
    pub feet: [Pose; 2],
    pub bodies: [Option<usize>; 2],
    /// Realized centre of mass.
    pub com: V3,
    pub vel: V3,
    pub yaw: f64,
    pub seat: Option<Seat>,
    pub look: Option<V3>,
}

/// Seated state.
#[derive(Clone, Debug)]
pub(crate) struct Seat {
    pub isch: V3,
    pub body: usize,
    /// Ischial point of the standing pose over the same feet (for standing up).
    pub stand_isch: V3,
    pub stand_com: V3,
}

/// Which body point a span is about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SpanPoint {
    /// Index into `Skeleton::contacts`.
    Rig(usize),
    /// The derived ischial (seat) point.
    Pelvis,
}

#[derive(Clone, Debug)]
pub(crate) struct RawSpan {
    pub point: SpanPoint,
    pub t0: f64,
    pub t1: f64,
    /// Ground-frame anchor.
    pub anchor: V3,
    pub body: Option<usize>,
}

/// How the pelvis is placed.
#[derive(Clone, Copy, Debug)]
pub(crate) enum RootGoal {
    /// Pelvis solved so the measured centre of mass equals this point.
    Com(V3),
    /// Pelvis (ischial point) fixed by the posture; the trunk lean is solved so the centre of
    /// mass sits at `front` along the facing direction from `origin`.
    Lean { front: f64, origin: V3 },
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Eval {
    pub posture: Posture,
    pub root: RootGoal,
    /// No body point touches anything: the centre of mass must be ballistic.
    pub flight: bool,
    /// Target zero-moment point (ground frame; `z` = height of the support plane), when the
    /// segment plans one. `None`: the planned centre of mass projected on the feet.
    pub zmp: Option<V3>,
    /// The vertical centre of mass is tracked exactly (jumps); otherwise the pelvis height
    /// follows the plan and the vertical centre of mass is whatever the limbs make it.
    pub track_z: bool,
}

pub(crate) type Phases = Vec<(PhaseKind, f64, f64)>;

/// Wrap an angle to (-π, π].
pub(crate) fn wrap(a: f64) -> f64 {
    let mut a = a % std::f64::consts::TAU;
    if a > std::f64::consts::PI {
        a -= std::f64::consts::TAU;
    }
    if a <= -std::f64::consts::PI {
        a += std::f64::consts::TAU;
    }
    a
}

/// Yaw of a sole pose (direction of its X axis in the ground plane).
pub(crate) fn sole_yaw(p: &Pose) -> f64 {
    let x = p.rotation * V3::X;
    x.y.atan2(x.x)
}

/// Circular mean of two angles.
pub(crate) fn mean_yaw(a: f64, b: f64) -> f64 {
    a + 0.5 * wrap(b - a)
}
