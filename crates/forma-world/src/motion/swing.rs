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
const CLEAR: f64 = 0.015;
/// Clearance shortfall tolerated next to lift-off and touchdown (the requirement there is
/// ~0), m: at most this far below the surface.
const END_SLACK: f64 = 0.001;
/// Upper bound of the preferred peak swing knee flexion, rad (normal ≈ 60°, Perry &
/// Burnfield 2010).
const KNEE_PEAK_MAX: f64 = 64.0 * std::f64::consts::PI / 180.0;
/// Preferred thigh-flexion overshoot above the larger of the lift-off and touchdown values,
/// rad (normal swing peaks ≈ 5° above heel strike).
const HIP_OVERSHOOT: f64 = 8.0 * std::f64::consts::PI / 180.0;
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
    let hips = &w0[rig.hips];
    let fwd = hips.rotation * rig.hips_fwd_local;
    let left = (hips.rotation * rig.hips_up_local).cross(fwd);
    // Signed knee flexion (positive when the shank swings behind the thigh line), so the
    // sign is right whatever the current angle (an unsigned angle is ambiguous near 0).
    let signed = |w: &[Pose]| {
        let th = w[leg.lower].translation - w[leg.upper].translation;
        let sh = w[leg.foot].translation - w[leg.lower].translation;
        th.cross(sh).dot(left).atan2(th.dot(sh))
    };
    let k0 = signed(&w0);
    let mut g = f.clone();
    g.rot[leg.lower] = (g.rot[leg.lower] * Quat::from_axis_angle(leg.h_lo, 0.1)).normalize();
    let sk = if signed(&ground_fk(rig, &g)) > k0 {
        1.0
    } else {
        -1.0
    };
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
        // Touchdown slopes are clamped to the Fritsch-Carlson bound (|m| ≤ 3·rise) so the
        // descent does not overshoot its peak: a fast thigh retraction after touchdown must
        // not turn into a high kick before it. Lift-off slopes are kept (velocity continuity
        // out of stance).
        let fc = |m: f64, rise: f64| m.clamp(-3.0 * rise.abs(), 3.0 * rise.abs());
        let knee = if v < tp {
            hermite(v / tp, k0, self.mk[0] * tp, kp, 0.0)
        } else {
            let m = if sh.knee_end < 1.0 {
                0.0
            } else {
                fc(self.mk[1] * (1.0 - tp), kp - k1)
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
                fc(self.mh[1] * (1.0 - sh.hip_peak), hp - h1),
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

/// Largest rotation (rad) of any channel between consecutive rows, per frame of spacing.
fn max_step_rows(rows: &[(usize, Vec<Quat>)]) -> f64 {
    let mut worst: f64 = 0.0;
    for w in rows.windows(2) {
        let df = (w[1].0 - w[0].0).max(1) as f64;
        for (a, b) in w[0].1.iter().zip(&w[1].1) {
            let d = a.dot(*b).abs().min(1.0);
            worst = worst.max(2.0 * d.acos() / df);
        }
    }
    worst
}

/// One walking swing of one leg: frames `a..=b` (bracketed by stance frames `a − 1`, `b + 1`)
/// and the joint-space shape used for it (`None`: kept as an inverse-kinematics swing).
#[derive(Clone, Debug)]
pub(crate) struct SwingRun {
    pub side: usize,
    pub a: usize,
    pub b: usize,
    pub shape: Option<Shape>,
}

/// Leg-chain channels (upper, lower, foot, toes) of a side.
pub(crate) fn leg_chain(rig: &Rig, side: usize) -> Vec<usize> {
    let leg = &rig.legs[side];
    [Some(leg.upper), Some(leg.lower), Some(leg.foot), leg.toes]
        .into_iter()
        .flatten()
        .collect()
}

#[expect(
    clippy::needless_range_loop,
    reason = "`side` indexes the inner array of every row"
)]
fn swing_runs(swing: &[[Option<f64>; 2]]) -> Vec<(usize, usize, usize)> {
    let n = swing.len();
    let mut out = Vec::new();
    for side in 0..2 {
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
            out.push((side, a, f - 1));
        }
    }
    out
}

/// Choose a joint-space shape for every walking swing (frames whose `swing[f][side]` is set,
/// bracketed by stance frames) and write it into `frames`. Among the shapes whose foot clears
/// the stage, the one with the smallest per-frame joint rotation is used; a swing for which no
/// shape is smoother than the inverse-kinematics swing and clears keeps the latter. Shapes are
/// ranked on a grid of at most 17 instants per swing, so the cost does not grow with the rate;
/// the chosen shape's clearance is verified on every frame.
pub(crate) fn plan_swings(
    rig: &Rig,
    stage: &Stage,
    frames: &mut [PoseFrame],
    swing: &[[Option<f64>; 2]],
    prev: &[SwingRun],
) -> Vec<SwingRun> {
    let n = frames.len();
    let sc = rig.scale();
    let mut shapes = Vec::new();
    for amp_deg in (2..=10).map(|i| 5.0 * i as f64) {
        for knee_peak in [0.2, 0.3, 0.4, 0.5] {
            for knee_end in [1.0, 0.85] {
                for hip_gain in [0.0, 0.15, 0.3, 0.5, 0.8] {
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
    let mut out = Vec::new();
    for (side, a, b) in swing_runs(swing) {
        let leg = &rig.legs[side];
        if a == 0 || b + 1 >= n {
            out.push(SwingRun {
                side,
                a,
                b,
                shape: None,
            });
            continue;
        }
        let (f0, f1) = (a - 1, b + 1);
        let span = (f1 - f0) as f64;
        let fit = SwingFit::new(rig, frames, side, f0, f1);
        // A swing that already carries a joint-space shape keeps one: re-chosen when another
        // clears, else the previous shape refit to the current brackets.
        let prev_shape = prev
            .iter()
            .find(|r| r.side == side && r.a == a && r.b == b)
            .and_then(|r| r.shape);
        let stride = ((f1 - f0) / 16).max(1);
        let mut grid: Vec<usize> = (f0..=f1).step_by(stride).collect();
        if grid.last() != Some(&f1) {
            grid.push(f1);
        }
        let ik_rows: Vec<(usize, Vec<Quat>)> = grid
            .iter()
            .map(|&k| (k, fit.chans.iter().map(|&j| frames[k].rot[j]).collect()))
            .collect();
        let ik_cost = max_step_rows(&ik_rows);
        let orig: Vec<Vec<Quat>> = (a..=b)
            .map(|k| fit.chans.iter().map(|&j| frames[k].rot[j]).collect())
            .collect();
        let land = ground_fk(rig, &frames[f1])[leg.foot].translation;
        let write = |frames: &mut [PoseFrame], sh: Shape, ks: &[usize]| {
            for &k in ks {
                let qs = fit.eval(rig, side, sh, (k - f0) as f64 / span);
                for (ci, &j) in fit.chans.iter().enumerate() {
                    frames[k].rot[j] = qs[ci];
                }
            }
        };
        let clears = |frames: &[PoseFrame], ks: &[usize]| {
            ks.iter().all(|&k| {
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
        // Normal swing (Perry & Burnfield 2010, ch. 6-8): peak knee flexion about 60° early
        // in swing, thigh flexion peaking only a little above its touchdown value. Shapes
        // within those bounds are tried first (smoothest first), the others only when none
        // of them clears.
        let ([k0, k1], [h0, h1]) = (fit.k, fit.h);
        let human = |sh: &Shape| {
            let kp = k0.max(k1) + sh.amp;
            let hp = h0.max(h1) + sh.hip_gain * sh.amp;
            (kp <= KNEE_PEAK_MAX || sh.amp <= 0.2) && hp <= h0.max(h1) + HIP_OVERSHOOT
        };
        let ends: [Vec<Quat>; 2] =
            [f0, f1].map(|k| fit.chans.iter().map(|&j| frames[k].rot[j]).collect());
        let rank = |pick: &dyn Fn(&Shape) -> bool| -> Vec<(f64, Shape)> {
            let mut v: Vec<(f64, Shape)> = shapes
                .iter()
                .filter(|sh| pick(sh))
                .map(|&sh| {
                    let rows: Vec<(usize, Vec<Quat>)> = grid
                        .iter()
                        .map(|&k| {
                            let q = if k == f0 {
                                ends[0].clone()
                            } else if k == f1 {
                                ends[1].clone()
                            } else {
                                fit.eval(rig, side, sh, (k - f0) as f64 / span)
                            };
                            (k, q)
                        })
                        .collect();
                    (max_step_rows(&rows), sh)
                })
                .filter(|r| r.0 < ik_cost || prev_shape.is_some())
                .collect();
            v.sort_by(|x, y| x.0.total_cmp(&y.0));
            v
        };
        let all: Vec<usize> = (a..=b).collect();
        let inner: Vec<usize> = grid.iter().copied().filter(|&k| k >= a && k <= b).collect();
        let first_clear = |frames: &mut [PoseFrame], list: Vec<(f64, Shape)>| {
            for (_, sh) in list {
                write(frames, sh, &inner);
                if !clears(frames, &inner) {
                    continue;
                }
                write(frames, sh, &all);
                if clears(frames, &all) {
                    return Some(sh);
                }
            }
            None
        };
        let mut best = first_clear(frames, rank(&human));
        if best.is_none() {
            // Then the others, least excess over those bounds first (2° bins), smoothest
            // within a bin.
            let mut rest = rank(&|sh: &Shape| !human(sh));
            let over = |sh: &Shape| {
                let hip = (sh.hip_gain * sh.amp - HIP_OVERSHOOT).max(0.0);
                let knee = (k0.max(k1) + sh.amp - KNEE_PEAK_MAX).max(0.0);
                (hip.max(knee) / 2f64.to_radians()).round() as i64
            };
            rest.sort_by(|x, y| over(&x.1).cmp(&over(&y.1)).then(x.0.total_cmp(&y.0)));
            best = first_clear(frames, rest);
        }
        if best.is_none() {
            if let Some(sh) = prev_shape {
                write(frames, sh, &all);
                best = Some(sh);
            }
        }
        if best.is_none() {
            for (i, k) in (a..=b).enumerate() {
                for (ci, &j) in fit.chans.iter().enumerate() {
                    frames[k].rot[j] = orig[i][ci];
                }
            }
        }
        out.push(SwingRun {
            side,
            a,
            b,
            shape: best,
        });
    }
    out
}

/// Re-fit every joint-space swing to its (possibly changed) bracketing stance frames and
/// write it into `frames`.
pub(crate) fn apply_swings(rig: &Rig, frames: &mut [PoseFrame], runs: &[SwingRun]) {
    for r in runs {
        let Some(sh) = r.shape else { continue };
        let (f0, f1) = (r.a - 1, r.b + 1);
        let span = (f1 - f0) as f64;
        let fit = SwingFit::new(rig, frames, r.side, f0, f1);
        for (k, fr) in frames.iter_mut().enumerate().take(r.b + 1).skip(r.a) {
            let qs = fit.eval(rig, r.side, sh, (k - f0) as f64 / span);
            for (ci, &j) in fit.chans.iter().enumerate() {
                fr.rot[j] = qs[ci];
            }
        }
    }
}

/// Ground-frame joint poses of a frame (for re-measuring after the swing pass).
pub(crate) fn world_of(rig: &Rig, f: &PoseFrame) -> Vec<Pose> {
    ground_fk(rig, f)
}
