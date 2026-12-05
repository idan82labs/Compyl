//! Joint-space swing legs.
//!
//! Between lift-off and touchdown a walking swing leg carries no contact, so instead of
//! tracking a world-space foot path (whose inverse kinematics produces high joint velocities
//! as the foot passes under the hip) its hip, knee, ankle and toe channels are interpolated
//! between the two exactly-solved stance frames that bracket the swing, plus a knee/hip
//! flexion bump for ground clearance. Clearance is verified on the stage through forward
//! kinematics; if it cannot be met the inverse-kinematics swing is kept.

use crate::math::{Pose, Quat, V3};
use crate::skeleton::PoseFrame;

use super::body::Rig;
use super::com::smoothstep;
use super::frame::Stage;

/// Clearance every foot point keeps above the stage inside a joint-space swing, m (scaled).
const CLEAR: f64 = 0.012;
/// Clearance shortfall tolerated next to lift-off and touchdown (the requirement there is
/// ~0), m: at most this far below the surface.
const END_SLACK: f64 = 0.001;
/// Required clearance per metre of horizontal distance still to travel to the touchdown spot.
const LAND_SLOPE: f64 = 0.5;

fn ground_fk(rig: &Rig, f: &PoseFrame) -> Vec<Pose> {
    let mut g = f.clone();
    g.root = rig.root_g;
    rig.sk.fk(&g)
}

fn knee_flex(rig: &Rig, w: &[Pose], side: usize) -> f64 {
    let leg = &rig.legs[side];
    let h = w[leg.upper].translation;
    let k = w[leg.lower].translation;
    let a = w[leg.foot].translation;
    (k - h)
        .normalize_or(V3::Z)
        .dot((a - k).normalize_or(V3::Z))
        .clamp(-1.0, 1.0)
        .acos()
}

/// Thigh flexion in the pelvis' sagittal plane (forward positive), rad.
fn thigh_flex(rig: &Rig, w: &[Pose], side: usize) -> f64 {
    let leg = &rig.legs[side];
    let r = w[rig.hips].rotation;
    let fwd = r * rig.hips_fwd_local;
    let up = r * rig.hips_up_local;
    let d = (w[leg.lower].translation - w[leg.upper].translation).normalize_or(-up);
    d.dot(fwd).atan2(-d.dot(up))
}

/// Lowest clearance of the foot's points over the stage (ground frame), m.
fn foot_clearance(rig: &Rig, stage: &Stage, w: &[Pose], side: usize) -> f64 {
    let f = &rig.feet[side];
    let leg = &rig.legs[side];
    let sole = w[leg.foot] * f.foot_in_sole.inverse();
    let mut pts: Vec<V3> = f
        .samples
        .iter()
        .filter(|q| q.x <= f.ball.x + 0.002 || f.toe_on_toes.is_none())
        .map(|q| sole.transform_point(*q))
        .collect();
    for c in rig.sk.contacts.iter() {
        if c.joint == leg.foot || Some(c.joint) == leg.toes {
            pts.push(w[c.joint].transform_point(c.local));
        }
    }
    let top = pts.iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
    let mut worst = f64::INFINITY;
    for p in pts {
        if let Some(h) = stage.down(p.x, p.y, top + 0.3 * rig.leg_len + 0.1) {
            worst = worst.min(p.z - h.h);
        }
    }
    worst
}

/// The same rotation with a non-negative scalar part (shortest-arc logarithm).
fn short(q: Quat) -> Quat {
    if q.w < 0.0 {
        -q
    } else {
        q
    }
}

/// Cubic Hermite basis (h00, h10, h01, h11) at `x ∈ [0, 1]`.
fn hermite_basis(x: f64) -> (f64, f64, f64, f64) {
    let (x2, x3) = (x * x, x * x * x);
    (
        2.0 * x3 - 3.0 * x2 + 1.0,
        x3 - 2.0 * x2 + x,
        -2.0 * x3 + 3.0 * x2,
        x3 - x2,
    )
}

/// Cubic Hermite from (p0, slope m0) to (p1, slope m1) over `x ∈ [0, 1]`.
fn hermite(x: f64, p0: f64, m0: f64, p1: f64, m1: f64) -> f64 {
    let (h00, h10, h01, h11) = hermite_basis(x.clamp(0.0, 1.0));
    h00 * p0 + h10 * m0 + h01 * p1 + h11 * m1
}

/// Signs of the hinge rotations (lower leg, upper leg) that flex the knee / the hip.
fn flex_signs(rig: &Rig, f: &PoseFrame, side: usize) -> (f64, f64) {
    let leg = &rig.legs[side];
    let w0 = ground_fk(rig, f);
    let k0 = knee_flex(rig, &w0, side);
    let mut g = f.clone();
    g.rot[leg.lower] = (g.rot[leg.lower] * Quat::from_axis_angle(leg.h_lo, 0.1)).normalize();
    let sk = if knee_flex(rig, &ground_fk(rig, &g), side) > k0 {
        1.0
    } else {
        -1.0
    };
    let hips = &w0[rig.hips];
    let fwd = hips.rotation * rig.hips_fwd_local;
    let kz = (w0[leg.lower].translation - w0[leg.upper].translation).dot(fwd);
    let mut g = f.clone();
    g.rot[leg.upper] = (g.rot[leg.upper] * Quat::from_axis_angle(leg.h_up, 0.1)).normalize();
    let w1 = ground_fk(rig, &g);
    let kz1 = (w1[leg.lower].translation - w1[leg.upper].translation).dot(fwd);
    let sh = if kz1 > kz { 1.0 } else { -1.0 };
    (sk, sh)
}

/// Shape of one joint-space swing.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Shape {
    /// Knee-flexion bump, rad (the thigh flexes by half of it).
    amp: f64,
    /// Swing fraction of peak knee flexion.
    knee_peak: f64,
    /// Swing fraction by which the knee reaches its touchdown angle (held after).
    knee_end: f64,
    /// Thigh-flexion bump per unit of knee bump.
    hip_gain: f64,
    /// Swing fraction of peak thigh flexion.
    hip_peak: f64,
    /// Swing fraction at which the foot and toes pass through their rest attitude.
    ankle_mid: f64,
}

/// Everything a swing interpolation needs, measured on the bracketing stance frames.
struct SwingFit {
    chans: Vec<usize>,
    ki: usize,
    hi: usize,
    q0: Vec<Quat>,
    m0: Vec<V3>,
    ra: Vec<V3>,
    rb: Vec<V3>,
    mb: Vec<V3>,
    k: [f64; 2],
    mk: [f64; 2],
    h: [f64; 2],
    mh: [f64; 2],
    res_k: Quat,
    res_h: Quat,
    rel_toes: Quat,
    s_knee: f64,
    s_hip: f64,
}

impl SwingFit {
    fn new(rig: &Rig, frames: &[PoseFrame], side: usize, f0: usize, f1: usize) -> Self {
        let n = frames.len();
        let leg = &rig.legs[side];
        let span = (f1 - f0) as f64;
        let chans: Vec<usize> = [Some(leg.upper), Some(leg.lower), Some(leg.foot), leg.toes]
            .into_iter()
            .flatten()
            .collect();
        let (s_knee, s_hip) = flex_signs(rig, &frames[f0], side);
        let at = |f: usize| -> Vec<Quat> { chans.iter().map(|&j| frames[f].rot[j]).collect() };
        let (fprev, fnext) = (f0.saturating_sub(1), (f1 + 1).min(n - 1));
        let (q0, q1, qp, qn) = (at(f0), at(f1), at(fprev), at(fnext));
        let wk = |f: usize| knee_flex(rig, &ground_fk(rig, &frames[f]), side);
        let wh = |f: usize| thigh_flex(rig, &ground_fk(rig, &frames[f]), side);
        let (k0, k1, h0, h1) = (wk(f0), wk(f1), wh(f0), wh(f1));
        let rel: Vec<Quat> = q0
            .iter()
            .zip(&q1)
            .map(|(a, b)| short((a.inverse() * *b).normalize()))
            .collect();
        let m0 = qp
            .iter()
            .zip(&q0)
            .map(|(a, b)| short((a.inverse() * *b).normalize()).to_scaled_axis() * span)
            .collect();
        let ra = q0
            .iter()
            .map(|q| short(q.inverse()).to_scaled_axis())
            .collect();
        let rb = q1.iter().map(|q| short(*q).to_scaled_axis()).collect();
        let mb = q1
            .iter()
            .zip(&qn)
            .map(|(a, b)| *a * (short((a.inverse() * *b).normalize()).to_scaled_axis() * span))
            .collect();
        let ki = chans.iter().position(|&j| j == leg.lower).unwrap_or(1);
        let hi = chans.iter().position(|&j| j == leg.upper).unwrap_or(0);
        let res_k = short(
            (Quat::from_axis_angle(leg.h_lo, s_knee * (k1 - k0)).inverse() * rel[ki]).normalize(),
        );
        let res_h = short(
            (Quat::from_axis_angle(leg.h_up, s_hip * (h1 - h0)).inverse() * rel[hi]).normalize(),
        );
        let rel_toes = leg
            .toes
            .and_then(|t| chans.iter().position(|&j| j == t))
            .map_or(Quat::IDENTITY, |ti| rel[ti]);
        SwingFit {
            rel_toes,
            chans,
            ki,
            hi,
            q0,
            m0,
            ra,
            rb,
            mb,
            k: [k0, k1],
            // A knee still extending (or a thigh still swinging back) at lift-off is not carried
            // into the swing: the flexion starts from rest instead of reversing.
            // Likewise at touchdown the curves arrive extending (a flexing loading response
            // after touchdown would otherwise force an undershoot and a faster extension).
            mk: [
                ((k0 - wk(fprev)) * span).max(0.0),
                ((wk(fnext) - k1) * span).min(0.0),
            ],
            h: [h0, h1],
            mh: [
                ((h0 - wh(fprev)) * span).max(0.0),
                ((wh(fnext) - h1) * span).min(0.0),
            ],
            res_k,
            res_h,
            s_knee,
            s_hip,
        }
    }

    /// Swing-leg channel rotations at swing fraction `v ∈ (0, 1)`.
    fn eval(&self, rig: &Rig, side: usize, sh: Shape, v: f64) -> Vec<Quat> {
        let leg = &rig.legs[side];
        let ([k0, k1], [h0, h1]) = (self.k, self.h);
        let kp = k0.max(k1) + sh.amp;
        let hp = h0.max(h1) + sh.hip_gain * sh.amp;
        let tp = sh.knee_peak;
        let knee = if v < tp {
            hermite(v / tp, k0, self.mk[0] * tp, kp, 0.0)
        } else {
            let m = if sh.knee_end < 1.0 {
                0.0
            } else {
                self.mk[1] * (1.0 - tp)
            };
            hermite(((v - tp) / (sh.knee_end - tp)).min(1.0), kp, 0.0, k1, m)
        };
        let hip = if v < sh.hip_peak {
            hermite(v / sh.hip_peak, h0, self.mh[0] * sh.hip_peak, hp, 0.0)
        } else {
            hermite(
                (v - sh.hip_peak) / (1.0 - sh.hip_peak),
                hp,
                0.0,
                h1,
                self.mh[1] * (1.0 - sh.hip_peak),
            )
        };
        (0..self.chans.len())
            .map(|ci| {
                let q0 = self.q0[ci];
                let q = if ci == self.ki {
                    q0 * Quat::from_axis_angle(leg.h_lo, self.s_knee * (knee - k0))
                        * Quat::IDENTITY.slerp(self.res_k, smoothstep(v))
                } else if ci == self.hi {
                    q0 * Quat::from_axis_angle(leg.h_up, self.s_hip * (hip - h0))
                        * Quat::IDENTITY.slerp(self.res_h, smoothstep(v))
                } else if Some(self.chans[ci]) == leg.toes {
                    // Toes: straight from the push-off bend to the touchdown attitude.
                    q0 * Quat::IDENTITY.slerp(self.rel_toes, smoothstep(v))
                } else if v < sh.ankle_mid {
                    // Foot and toes: push-off attitude → rest attitude → touchdown attitude.
                    let (_, h10, h01, _) = hermite_basis(v / sh.ankle_mid);
                    q0 * Quat::from_scaled_axis(
                        self.m0[ci] * (h10 * sh.ankle_mid) + self.ra[ci] * h01,
                    )
                } else {
                    let (_, _, h01, h11) = hermite_basis((v - sh.ankle_mid) / (1.0 - sh.ankle_mid));
                    Quat::from_scaled_axis(
                        self.rb[ci] * h01 + self.mb[ci] * (h11 * (1.0 - sh.ankle_mid)),
                    )
                };
                q.normalize()
            })
            .collect()
    }
}

/// Largest per-frame rotation (rad) of the given channels over frames `f0..=f1`.
fn max_step(frames: &[PoseFrame], chans: &[usize], f0: usize, f1: usize) -> f64 {
    let mut worst: f64 = 0.0;
    for f in f0 + 1..=f1 {
        for &j in chans {
            let d = frames[f].rot[j].dot(frames[f - 1].rot[j]).abs().min(1.0);
            worst = worst.max(2.0 * d.acos());
        }
    }
    worst
}

/// Shape chosen for each walking swing, per side in time order (`None`: kept as IK).
pub(crate) type Chosen = [Vec<Option<Shape>>; 2];

/// Replace the swing-leg channels of every walking swing (frames whose `swing[f][side]` is
/// set, bracketed by stance frames). Among the swing shapes whose foot clears the stage, the one
/// with the smallest per-frame joint rotation is used; with `hint` (the shapes chosen on another
/// track of the same plan) the hinted shape is used when it clears and beats the IK swing, so both
/// tracks carry the same motion. Returns (swings converted, swings kept as inverse-kinematics
/// swings, shapes chosen).
pub(crate) fn joint_space_swings(
    rig: &Rig,
    stage: &Stage,
    frames: &mut [PoseFrame],
    swing: &[[Option<f64>; 2]],
    hint: Option<&Chosen>,
) -> (usize, usize, Chosen) {
    let n = frames.len();
    let (mut done, mut kept) = (0, 0);
    let mut chosen: Chosen = [Vec::new(), Vec::new()];
    let sc = rig.scale();
    let mut shapes = Vec::new();
    for amp_deg in (4..=24).map(|i| 2.5 * i as f64) {
        for knee_peak in [0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5] {
            for knee_end in [1.0, 0.85] {
                for hip_gain in [0.3, 0.5, 0.8] {
                    for hip_peak in [0.45, 0.55, 0.65] {
                        for ankle_mid in [0.35, 0.5] {
                            shapes.push(Shape {
                                amp: amp_deg.to_radians(),
                                knee_peak,
                                knee_end,
                                hip_gain,
                                hip_peak,
                                ankle_mid,
                            });
                        }
                    }
                }
            }
        }
    }
    for side in 0..2 {
        let leg = &rig.legs[side];
        let mut f = 0;
        while f < n {
            if swing[f][side].is_none() {
                f += 1;
                continue;
            }
            let a = f;
            while f < n && swing[f][side].is_some() {
                f += 1;
            }
            let b = f - 1;
            if a == 0 || b + 1 >= n {
                kept += 1;
                chosen[side].push(None);
                continue;
            }
            let (f0, f1) = (a - 1, b + 1);
            let span = (f1 - f0) as f64;
            let fit = SwingFit::new(rig, frames, side, f0, f1);
            let orig: Vec<Vec<Quat>> = (a..=b)
                .map(|k| fit.chans.iter().map(|&j| frames[k].rot[j]).collect())
                .collect();
            let ik_cost = max_step(frames, &fit.chans, f0, f1);
            // Touchdown ankle position: near it the foot may descend onto its spot with less
            // clearance (it no longer travels over the ground).
            let land = ground_fk(rig, &frames[f1])[leg.foot].translation;
            let write = |frames: &mut [PoseFrame], sh: Shape| {
                for (k, fr) in frames.iter_mut().enumerate().take(b + 1).skip(a) {
                    let qs = fit.eval(rig, side, sh, (k - f0) as f64 / span);
                    for (ci, &j) in fit.chans.iter().enumerate() {
                        fr.rot[j] = qs[ci];
                    }
                }
            };
            let clears = |frames: &[PoseFrame]| {
                (a..=b).all(|k| {
                    let v = (k - f0) as f64 / span;
                    let w = ground_fk(rig, &frames[k]);
                    let c = foot_clearance(rig, stage, &w, side);
                    let ank = w[leg.foot].translation;
                    let d_land = V3::new(ank.x - land.x, ank.y - land.y, 0.0).length();
                    let need = (CLEAR * sc * (std::f64::consts::PI * v).sin().powi(2))
                        .min(LAND_SLOPE * d_land)
                        - END_SLACK;
                    c >= need
                })
            };
            let idx = chosen[side].len();
            let hinted = hint
                .and_then(|h| h[side].get(idx).copied().flatten())
                .filter(|&sh| {
                    write(frames, sh);
                    max_step(frames, &fit.chans, f0, f1) < ik_cost && clears(frames)
                });
            let best = hinted.or_else(|| {
                // Cheapest first: rank the shapes by their largest per-frame joint rotation,
                // keep those smoother than the inverse-kinematics swing, then take the first
                // whose foot clears the stage.
                let mut ranked: Vec<(f64, Shape)> = shapes
                    .iter()
                    .map(|&sh| {
                        write(frames, sh);
                        (max_step(frames, &fit.chans, f0, f1), sh)
                    })
                    .filter(|r| r.0 < ik_cost)
                    .collect();
                ranked.sort_by(|x, y| x.0.total_cmp(&y.0));
                ranked.into_iter().map(|r| r.1).find(|&sh| {
                    write(frames, sh);
                    clears(frames)
                })
            });
            chosen[side].push(best);
            if let Some(sh) = best {
                write(frames, sh);
                done += 1;
            } else {
                for (i, k) in (a..=b).enumerate() {
                    for (ci, &j) in fit.chans.iter().enumerate() {
                        frames[k].rot[j] = orig[i][ci];
                    }
                }
                kept += 1;
            }
        }
    }
    (done, kept, chosen)
}

/// Ground-frame joint poses of a frame (for re-measuring after the swing pass).
pub(crate) fn world_of(rig: &Rig, f: &PoseFrame) -> Vec<Pose> {
    ground_fk(rig, f)
}
