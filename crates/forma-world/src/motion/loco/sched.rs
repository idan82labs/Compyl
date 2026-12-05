//! Contact schedule and foot trajectories of the locomotion core.
//!
//! Every foot is a sequence of pieces over the whole clip, alternating stance and swing:
//!
//! * **Stance**: the sole is flat on its foothold. Before a lift-off the heel rises: the foot
//!   rolls about the toes joint (toes held flat, so the toe contact points do not move) with a
//!   minimum-jerk angle profile that starts and ends at rest (heel-off → toe-off). Contact
//!   spans: heel and ball points until heel-off, toe points (and points on the roll axis)
//!   until lift-off.
//! * **Swing**: from the rolled lift-off pose to the flat touchdown pose. Position, yaw, the
//!   unwinding of the roll pitch, the lift (`64u³(1−u)³`) and the toes' return to rest are all
//!   minimum-jerk shaped in the phase, so position, velocity and acceleration are continuous
//!   with the stance pieces on both ends (they are at rest there) — the foot trajectory is C²
//!   over the whole clip (Flash & Hogan 1985 minimum-jerk; heel-off/toe-off roll after Perry &
//!   Burnfield 2010, ch. 4).
//!
//! The support polygon at any instant is the hull of the contact points whose span covers it,
//! which is exactly what the clip declares to the lint.

use crate::math::{Pose, Quat, V3};
use crate::skeleton::ContactKind;

use super::super::body::Rig;
use super::super::com::{bump, minjerk};
use super::super::footsteps::pivot;
use super::super::frame::Stage;

/// Phase of a foot at one instant.
#[derive(Clone, Copy, Debug)]
pub(crate) struct FootAt {
    /// Sole pose (ground frame).
    pub sole: Pose,
    pub stance: bool,
    /// World rotation of the toes when they are held (flat), with weight.
    pub toes: Option<Quat>,
    pub toes_w: f64,
    /// Swing phase.
    pub swing: Option<f64>,
    /// Heel-off progress of a stance foot in `[0, 1]` (0 before heel-off), or the pre-lift-off
    /// progress of a stance that ends without heel-off: the leg's reach ramps down with it.
    pub rise: f64,
}

#[derive(Clone, Debug)]
pub(crate) struct Stance {
    pub t0: f64,
    pub t1: f64,
    pub sole: Pose,
    pub body: Option<usize>,
    /// Heel-off time and the roll angle (about the toes joint) reached at `t1`.
    pub heel_off: Option<(f64, f64)>,
    /// Toe rocker: from this time the whole foot also pivots about the toe-tip line, reaching
    /// this angle at lift-off (pre-swing; the toes segment leaves the floor except its tip).
    pub tip_off: Option<(f64, f64)>,
    /// Heel rocker: the foot lands on its heel pitched toes-up by this angle and rotates down
    /// about the heel line to flat at the given time (loading response).
    pub heel_on: Option<(f64, f64)>,
    /// Start of the knee-flexion ramp before a lift-off without heel-off (see `FootAt::rise`).
    pub pre_lift: Option<f64>,
}

#[derive(Clone, Debug)]
pub(crate) struct Swing {
    pub t0: f64,
    pub t1: f64,
    /// Flat sole of the previous stance, its roll angle and toe-rocker angle at lift-off.
    pub from: Pose,
    pub roll0: f64,
    pub tip0: f64,
    pub to: Pose,
    /// Heel-strike pitch (toes up) at touchdown, rad.
    pub land: f64,
    pub apex: f64,
    /// Toe-rocker pitch rate at lift-off, rad/s, and the velocity of the swing reference point
    /// (`FootRig::roll` in sole coordinates) it gives: the foot leaves the floor still rotating
    /// about its toe tip, and the swing takes both over (C² at lift-off).
    pub w0: f64,
    pub v0: V3,
}

/// End rate of the toe rocker at lift-off relative to its mean rate. The ankle plantarflexes
/// fastest around toe-off (Winter 2009, ch. 4), so the rotation does not stop at lift-off.
pub(crate) const TIP_RELEASE: f64 = 1.0;

/// Toe-rocker progress over `s ∈ [0, 1]`: quintic with zero rate and acceleration at the start,
/// rate `TIP_RELEASE` and zero acceleration at lift-off (`TIP_RELEASE = 0` is [`minjerk`]).
pub(crate) fn release(s: f64) -> f64 {
    let s = s.clamp(0.0, 1.0);
    let k = TIP_RELEASE;
    s * s * s * ((10.0 - 4.0 * k) + s * ((7.0 * k - 15.0) + s * (6.0 - 3.0 * k)))
}

/// Decaying hand-over from a start rate: h(0) = 0, h'(0) = 1, h''(0) = 0, and h, h', h'' = 0
/// at 1.
fn handover(u: f64) -> f64 {
    let u = u.clamp(0.0, 1.0);
    let v = 1.0 - u;
    u * v * v * v * (1.0 + 3.0 * u)
}

#[derive(Clone, Debug)]
pub(crate) enum Piece {
    Stance(Stance),
    Swing(Swing),
}

impl Piece {
    pub fn t1(&self) -> f64 {
        match self {
            Piece::Stance(s) => s.t1,
            Piece::Swing(s) => s.t1,
        }
    }
}

/// Lateral axis of a sole pointing to its right.
fn right(sole: &Pose) -> V3 {
    sole.rotation * V3::NEG_Y
}

/// Sole rolled heel-up by `th` about the foot's roll pivot.
pub(crate) fn rolled(rig: &Rig, side: usize, flat: &Pose, th: f64) -> Pose {
    if th == 0.0 {
        return *flat;
    }
    let q = Quat::from_axis_angle(right(flat), -th);
    pivot(flat.transform_point(rig.feet[side].roll), q, flat)
}

/// Heel line point (sole coordinates): the rearmost contact points.
pub(crate) fn heel_point(rig: &Rig, side: usize) -> V3 {
    V3::new(rig.feet[side].heel.x, 0.0, 0.0)
}

/// Sole pitched toes-up by `a` about the heel line (heel strike).
pub(crate) fn landed(rig: &Rig, side: usize, flat: &Pose, a: f64) -> Pose {
    if a == 0.0 {
        return *flat;
    }
    let q = Quat::from_axis_angle(right(flat), a);
    pivot(flat.transform_point(heel_point(rig, side)), q, flat)
}

/// Is contact point `idx` on the heel line (loaded during the heel rocker)?
pub(crate) fn on_heel(rig: &Rig, side: usize, idx: usize) -> bool {
    let f = &rig.feet[side];
    let p = &f.pts[idx];
    (p.1.x - f.heel.x).abs() < 0.002 && p.1.z.abs() < 0.002
}

/// Width of the toe tips as a fraction of the ball line (the toes span most of the forefoot:
/// about 80 % of the metatarsal-head width in adult feet), used where the toes carry a single
/// contact point.
pub(crate) const TOE_WIDTH: f64 = 0.8;

/// Heel width as a fraction of the ball line (adult heel breadth is about two thirds of the
/// forefoot breadth), used where the heel carries a single contact point.
pub(crate) const HEEL_WIDTH: f64 = 0.65;

/// Does the foot carry at most one contact point of this kind (a line without width)?
fn single(rig: &Rig, side: usize, kind: ContactKind) -> bool {
    rig.feet[side].pts.iter().filter(|p| p.2 == kind).count() < 2
}

/// Half the lateral spread of the ball contact points (0 without two ball points).
fn ball_half_width(rig: &Rig, side: usize) -> f64 {
    let ys: Vec<f64> = rig.feet[side]
        .pts
        .iter()
        .filter(|p| p.2 == ContactKind::Ball)
        .map(|p| p.1.y)
        .collect();
    if ys.len() < 2 {
        return 0.0;
    }
    let lo = ys.iter().copied().fold(f64::INFINITY, f64::min);
    let hi = ys.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    0.5 * (hi - lo)
}

/// Toe-tip line point (sole coordinates) of a foot: the foremost contact points.
pub(crate) fn tip_point(rig: &Rig, side: usize) -> V3 {
    let f = &rig.feet[side];
    V3::new(f.toe.x, 0.0, 0.0)
}

/// Sole after the heel-off roll `th` about the toes joint and the toe-rocker pivot `ph` about
/// the toe-tip line (both heel-up).
pub(crate) fn rolled_tip(rig: &Rig, side: usize, flat: &Pose, th: f64, ph: f64) -> Pose {
    let a = rolled(rig, side, flat, th);
    if ph == 0.0 {
        return a;
    }
    let q = Quat::from_axis_angle(right(flat), -ph);
    pivot(flat.transform_point(tip_point(rig, side)), q, &a)
}

/// Toes held flat: their rest rotation relative to the flat sole.
fn toes_flat(rig: &Rig, side: usize, flat: &Pose) -> Option<Quat> {
    rig.feet[side].toes_in_sole.map(|ts| (*flat * ts).rotation)
}

/// Does contact point `idx` (an index into `Rig::feet[side].pts`) stay planted during the
/// heel-off roll? Toe points riding on the toes joint and points on the roll axis do.
pub(crate) fn stays_in_roll(rig: &Rig, side: usize, idx: usize) -> bool {
    let f = &rig.feet[side];
    let p = &f.pts[idx];
    let on_toes = rig.legs[side]
        .toes
        .is_some_and(|tj| rig.sk.contacts[p.0].joint == tj && f.toe_on_toes.is_some());
    let on_axis = (p.1.x - f.roll.x).abs() < 0.002 && (p.1.z - f.roll.z).abs() < 0.002;
    on_toes || on_axis
}

/// Does contact point `idx` stay planted under the toe rocker (on the toe-tip line)?
pub(crate) fn stays_in_tip(rig: &Rig, side: usize, idx: usize) -> bool {
    let f = &rig.feet[side];
    let p = &f.pts[idx];
    stays_in_roll(rig, side, idx) && (p.1.x - f.toe.x).abs() < 0.002 && p.1.z.abs() < 0.002
}

/// Smooth climb/descent split of a swing: (horizontal, vertical) progress at `u`.
fn split(u: f64, climb: f64, scale: f64) -> (f64, f64) {
    let lim = 0.03 * scale;
    if climb > lim {
        (minjerk((u - 0.25) / 0.75), minjerk(u / 0.75))
    } else if climb < -lim {
        (minjerk(u / 0.75), minjerk((u - 0.25) / 0.75))
    } else {
        let s = minjerk(u);
        (s, s)
    }
}

impl Swing {
    /// Sets the lift-off rates from the toe rocker that ends this swing's stance (`tip_t0`: its
    /// start time).
    pub fn set_release(&mut self, rig: &Rig, side: usize, tip_t0: Option<f64>) {
        let Some(t0) = tip_t0.filter(|&t0| self.tip0 > 0.0 && self.t0 > t0) else {
            return;
        };
        self.w0 = self.tip0 * TIP_RELEASE / (self.t0 - t0);
        let eps = 1e-4;
        let r = rig.feet[side].roll;
        let a = rolled_tip(rig, side, &self.from, self.roll0, self.tip0).transform_point(r);
        let b = rolled_tip(rig, side, &self.from, self.roll0, self.tip0 - self.w0 * eps)
            .transform_point(r);
        self.v0 = (a - b) / eps;
    }

    /// Weight of the held (level) toes: 1 through mid-swing, back to rest relative to the foot
    /// before touchdown.
    pub fn toes_weight(&self, u: f64) -> f64 {
        if self.roll0 > 0.0 {
            1.0 - minjerk((u - 0.55) / 0.35)
        } else {
            0.0
        }
    }

    /// Rotation of the held toes away from level: the toe-rocker angle at lift-off, unwound
    /// over the first 30 % of the swing.
    pub fn toes_pitch(&self, u: f64) -> Quat {
        let ph = self.tip0 * (1.0 - minjerk(u / 0.3)) + self.w0 * (self.t1 - self.t0) * handover(u);
        let r = self
            .from
            .rotation
            .slerp(self.to.rotation, minjerk(u))
            .normalize()
            * V3::NEG_Y;
        Quat::from_axis_angle(r, -ph)
    }

    /// Sole pose at phase `u` and the flat (unpitched) sole rotation
    /// the toes are held level with.
    pub fn at(&self, rig: &Rig, side: usize, u: f64) -> (Pose, Quat) {
        let f = &rig.feet[side];
        let u = u.clamp(0.0, 1.0);
        let s = minjerk(u);
        // The foot stays plantarflexed through initial swing and levels by mid/terminal swing
        // (foot-floor angle, Perry & Burnfield 2010 ch. 4): keeps the swing knee flexed.
        // Heel up at lift-off unwinding by mid-swing; toes up for the heel strike in terminal
        // swing (foot dorsiflexed at initial contact; Perry & Burnfield 2010, ch. 4).
        let dur = self.t1 - self.t0;
        let pitch = (self.roll0 + self.tip0) * (1.0 - minjerk((u - 0.1) / 0.6))
            - self.land * minjerk((u - 0.4) / 0.6)
            + self.w0 * dur * handover(u);
        let qf = self.from.rotation.slerp(self.to.rotation, s).normalize();
        let flat_now = Pose::from_parts(V3::ZERO, qf);
        let q = (Quat::from_axis_angle(right(&flat_now), -pitch) * qf).normalize();
        // Reference point in sole coordinates: roll pivot at lift-off → heel at touchdown (the
        // point that lands), or the sole centre without a heel strike.
        let end = if self.land > 0.0 {
            heel_point(rig, side)
        } else {
            f.center
        };
        let r = f.roll.lerp(end, s);
        let lift_from = rolled_tip(rig, side, &self.from, self.roll0, self.tip0);
        let pa = lift_from.transform_point(r);
        let pb = landed(rig, side, &self.to, self.land).transform_point(r);
        // Climb of the flat footholds (not of the moving reference point, which would switch
        // branches mid-swing).
        let climb = self.to.translation.z - self.from.translation.z;
        let (sh, sv) = split(u, climb, rig.scale());
        let w = V3::new(
            pa.x + (pb.x - pa.x) * sh,
            pa.y + (pb.y - pa.y) * sh,
            pa.z + (pb.z - pa.z) * sv,
        ) + V3::Z * (self.apex * bump(u))
            + self.v0 * (dur * handover(u));
        (Pose::from_parts(w - q * r, q), qf)
    }
}

/// The two feet over the clip.
#[derive(Clone, Debug)]
pub(crate) struct Feet {
    pub pieces: [Vec<Piece>; 2],
}

impl Feet {
    fn piece(&self, side: usize, t: f64) -> &Piece {
        let p = &self.pieces[side];
        let i = p.partition_point(|x| x.t1() < t);
        &p[i.min(p.len() - 1)]
    }

    pub fn at(&self, rig: &Rig, side: usize, t: f64) -> FootAt {
        match self.piece(side, t) {
            Piece::Stance(s) => {
                let rise = match s.heel_off.map(|h| h.0).or(s.pre_lift) {
                    Some(th0) if t > th0 => ((t - th0) / (s.t1 - th0).max(1e-9)).min(1.0),
                    _ => 0.0,
                };
                let th = s.heel_off.map_or(0.0, |(_, ang)| ang * minjerk(rise));
                let ph = match s.tip_off {
                    Some((t0, ang)) if t > t0 => ang * release((t - t0) / (s.t1 - t0).max(1e-9)),
                    _ => 0.0,
                };
                let held = s.heel_off.is_some() && th > 0.0;
                let hs = match s.heel_on {
                    Some((tf, a)) if t < tf => {
                        a * (1.0 - minjerk((t - s.t0) / (tf - s.t0).max(1e-9)))
                    }
                    _ => 0.0,
                };
                // Toes: flat on the floor, then pitched with the toe rocker about their tip.
                let tq = Quat::from_axis_angle(right(&s.sole), -ph);
                FootAt {
                    sole: if hs > 0.0 {
                        landed(rig, side, &s.sole, hs)
                    } else {
                        rolled_tip(rig, side, &s.sole, th, ph)
                    },
                    stance: true,
                    toes: if held {
                        toes_flat(rig, side, &s.sole).map(|q| (tq * q).normalize())
                    } else {
                        None
                    },
                    toes_w: if held { 1.0 } else { 0.0 },
                    swing: None,
                    rise,
                }
            }
            Piece::Swing(w) => {
                let u = ((t - w.t0) / (w.t1 - w.t0).max(1e-9)).clamp(0.0, 1.0);
                // The toes stay level while the heel-off pitch unwinds (they are extended at
                // the MTP joint by the remaining pitch, which reaches zero at mid-swing).
                let (sole, qf) = w.at(rig, side, u);
                let held = (w.roll0 > 0.0)
                    .then(|| toes_flat(rig, side, &Pose::from_parts(V3::ZERO, qf)))
                    .flatten()
                    .map(|q| (w.toes_pitch(u) * q).normalize());
                FootAt {
                    sole,
                    stance: false,
                    toes: held,
                    toes_w: if held.is_some() {
                        w.toes_weight(u)
                    } else {
                        0.0
                    },
                    swing: Some(u),
                    rise: 0.0,
                }
            }
        }
    }

    /// Ground-frame points bearing load at `t`: the declared contact points, plus the back
    /// edge of the toe pad while a heel is up (see [`Feet::loaded_side`]).
    pub fn loaded(&self, rig: &Rig, t: f64) -> Vec<V3> {
        let mut out = self.loaded_side(rig, 0, t);
        out.extend(self.loaded_side(rig, 1, t));
        out
    }

    /// Loaded points of one foot at `t`. During heel-off these are the toe contact points and
    /// the toes segment's sole back to the toes joint (the toes are held flat on the ground):
    /// the support polygon is the toe pad, not the line through the toe tips.
    pub fn loaded_side(&self, rig: &Rig, side: usize, t: f64) -> Vec<V3> {
        let mut out = Vec::new();
        {
            if let Piece::Stance(s) = self.piece(side, t) {
                let rolling = matches!(s.heel_off, Some((th0, _)) if t > th0);
                let tipping = matches!(s.tip_off, Some((tt, _)) if t > tt);
                let heeling = matches!(s.heel_on, Some((tf, _)) if t < tf);
                let flat = s.sole;
                let f = &rig.feet[side];
                for (k, p) in f.pts.iter().enumerate() {
                    if rolling && !stays_in_roll(rig, side, k) {
                        continue;
                    }
                    if tipping && !stays_in_tip(rig, side, k) {
                        continue;
                    }
                    if heeling && !on_heel(rig, side, k) {
                        continue;
                    }
                    out.push(flat.transform_point(p.1));
                    // Toe pad: while the heel is up the toes segment lies flat, so its sole
                    // from the toes joint to the tip bears load, not just the tip points.
                    if rolling && !tipping && p.1.x > f.roll.x && f.toe_on_toes.is_some() {
                        out.push(flat.transform_point(V3::new(f.roll.x, p.1.y, p.1.z)));
                    }
                }
                // Lines carried by a single contact point still have the width of the foot
                // there: the toes base spans the ball line, the toe tips and the heel most of
                // it (see TOE_WIDTH, HEEL_WIDTH).
                let half = ball_half_width(rig, side);
                let mut line = |x: f64, y: f64, frac: f64| {
                    for sgn in [-1.0, 1.0] {
                        out.push(flat.transform_point(V3::new(x, y + sgn * frac * half, 0.0)));
                    }
                };
                if half > 0.0 {
                    if rolling && !tipping && f.toe_on_toes.is_some() {
                        line(f.roll.x, f.ball.y, 1.0);
                    }
                    if rolling && single(rig, side, ContactKind::Toe) {
                        line(f.toe.x, f.toe.y, TOE_WIDTH);
                    }
                    if heeling && single(rig, side, ContactKind::Heel) {
                        line(f.heel.x, f.heel.y, HEEL_WIDTH);
                    }
                }
            }
        }
        out
    }

    /// Contact spans in seconds: (contact index, t0, t1, anchor, body).
    pub fn spans(&self, rig: &Rig) -> Vec<(usize, f64, f64, V3, Option<usize>)> {
        let mut out = Vec::new();
        for side in 0..2 {
            for pc in &self.pieces[side] {
                let Piece::Stance(s) = pc else { continue };
                for (k, p) in rig.feet[side].pts.iter().enumerate() {
                    let end = match (s.heel_off, s.tip_off) {
                        (Some((th0, _)), _) if !stays_in_roll(rig, side, k) => th0,
                        (_, Some((tt, _))) if !stays_in_tip(rig, side, k) => tt,
                        _ => s.t1,
                    };
                    let start = match s.heel_on {
                        Some((tf, _)) if !on_heel(rig, side, k) => tf,
                        _ => s.t0,
                    };
                    if end > start {
                        out.push((p.0, start, end, s.sole.transform_point(p.1), s.body));
                    }
                }
            }
        }
        out
    }

    pub fn swings(&self) -> impl Iterator<Item = (usize, &Swing)> {
        (0..2).flat_map(move |s| {
            self.pieces[s].iter().filter_map(move |p| match p {
                Piece::Swing(w) => Some((s, w)),
                Piece::Stance(_) => None,
            })
        })
    }
}

/// World position of a sole-frame point `q` when the sole is at `sole` and the toes are held
/// at world rotation `held.0` with weight `held.1`: points ahead of the roll pivot ride on the
/// toes joint (when the rig has one), so they turn with the toes, not with the sole.
pub(crate) fn point_at(
    rig: &Rig,
    side: usize,
    sole: &Pose,
    held: Option<(Quat, f64)>,
    q: V3,
) -> V3 {
    let f = &rig.feet[side];
    match (held, f.toes_in_sole) {
        (Some((qt, w)), Some(ts)) if q.x > f.roll.x && w > 0.0 => {
            // Sole-equivalent rotation of the held toes (their rest offset removed).
            let held_sole = (qt * ts.rotation.inverse()).normalize();
            let qq = sole
                .rotation
                .slerp(held_sole, w.clamp(0.0, 1.0))
                .normalize();
            let piv = sole.transform_point(f.roll);
            piv + qq * (q - f.roll)
        }
        _ => sole.transform_point(q),
    }
}

/// Lift (m) needed so every sole sample and contact point of `side` clears the terrain by
/// `clear · bump(u)` along a swing without lift.
pub(crate) fn swing_apex(rig: &Rig, stage: &Stage, side: usize, w: &Swing, clear: f64) -> f64 {
    let f = &rig.feet[side];
    let flat = Swing {
        apex: 0.0,
        ..w.clone()
    };
    let from_h = w.from.translation.z.max(w.to.translation.z) + 0.3 * rig.leg_len + 0.1;
    let mut apex: f64 = clear;
    for i in 1..60 {
        let u = i as f64 / 60.0;
        let b = bump(u);
        if b < 0.05 {
            continue;
        }
        let (p, qf) = flat.at(rig, side, u);
        let held = (w.roll0 > 0.0)
            .then(|| toes_flat(rig, side, &Pose::from_parts(V3::ZERO, qf)))
            .flatten()
            .map(|q| (w.toes_pitch(u) * q).normalize());
        for q in f.samples.iter().chain(f.pts.iter().map(|x| &x.1)) {
            let wq = point_at(rig, side, &p, held.map(|h| (h, w.toes_weight(u))), *q);
            if let Some(hit) = stage.down(wq.x, wq.y, from_h) {
                let need = hit.h + clear * b - wq.z;
                if need > 0.0 {
                    apex = apex.max(need / b);
                }
            }
        }
    }
    apex.min(0.6 * rig.leg_len)
}
