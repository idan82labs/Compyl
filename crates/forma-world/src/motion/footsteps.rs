//! Footsteps and the locomotion segment (R3 §2.3 steps 4–7).
//!
//! * Footholds alternate left/right along the body path with step length and width from the
//!   gait, each snapped to real geometry (contact points and ≥ 85 % of the sole supported).
//!   Stair treads get exactly one foot each; turning in place uses ≤ 30° per step; walks end
//!   with a stop step that brings the trailing foot alongside.
//! * The locomotion segment schedules touchdowns and lift-offs, heel strike and heel-off
//!   (toe roll about the heel and ball axes), swing trajectories (minimum-jerk with a lift
//!   sized against the terrain under every sole sample), and a DCM centre-of-mass plan whose
//!   VRP runs heel → ball inside each stance foot and transfers between feet in double support.

use crate::math::{Pose, Quat, G_EARTH, V3};
use crate::rng::Rng;
use crate::skeleton::{ContactKind, PhaseKind};
use crate::{Result, WorldError};

use super::body::{Rig, LEFT, RIGHT};
use super::com::{bump, minjerk, smoothstep, Dcm};
use super::frame::Stage;
use super::gait::GaitParams;
use super::ik::{FootGoal, HandGoal, Posture, Roll};
use super::nav::{hull2, poly_dist};
use super::seg::{mean_yaw, sole_yaw, wrap, Eval, Phases, RawSpan, RootGoal, SpanPoint, State};

/// One planned foothold.
#[derive(Clone, Debug)]
pub(crate) struct StepPlan {
    pub side: usize,
    /// Flat sole pose at touchdown.
    pub sole: Pose,
    pub body: Option<usize>,
    /// Time from the previous touchdown to this one.
    pub period: f64,
    /// Double-support fraction after this touchdown.
    pub ds: f64,
    /// Heel-strike pitch at touchdown, rad.
    pub hs: f64,
    /// Heel-off pitch at the lift-off that starts this step, rad.
    pub to: f64,
    pub clearance: f64,
}

/// A snapped foothold.
#[derive(Clone, Debug)]
pub(crate) struct Snap {
    pub sole: Pose,
    pub body: usize,
}

/// Per sole sample: (surface height under it, is a contact point, body and normal of the hit).
type SampleHit = (f64, bool, Option<(usize, V3)>);

/// Snap a sole with origin at ground `(x, y)` facing `yaw` onto the stage near height `h_hint`.
#[expect(
    clippy::too_many_arguments,
    reason = "foothold query with explicit inputs"
)]
pub(crate) fn snap(
    rig: &Rig,
    stage: &Stage,
    side: usize,
    x: f64,
    y: f64,
    yaw: f64,
    h_hint: f64,
    step_max: f64,
) -> std::result::Result<Snap, String> {
    let foot = &rig.feet[side];
    let q = Quat::from_rotation_z(yaw);
    let from = h_hint + step_max + 0.05;
    let mut hs: Vec<SampleHit> = Vec::new();
    let pts = foot
        .samples
        .iter()
        .map(|p| (*p, false))
        .chain(foot.pts.iter().map(|p| (p.1, true)));
    for (p, is_contact) in pts {
        let w = V3::new(x, y, 0.0) + q * V3::new(p.x, p.y, 0.0);
        match stage.down(w.x, w.y, from) {
            Some(hit) if hit.h > h_hint - step_max - 0.05 => {
                hs.push((hit.h, is_contact, Some((hit.body, hit.n))))
            }
            _ => hs.push((f64::NEG_INFINITY, is_contact, None)),
        }
    }
    let top = hs.iter().map(|h| h.0).fold(f64::NEG_INFINITY, f64::max);
    if !top.is_finite() {
        return Err(format!("no surface under the foot at ({x:.2}, {y:.2})"));
    }
    let ok = |h: f64| h >= top - 0.01;
    let n_ok = hs.iter().filter(|h| !h.1 && ok(h.0)).count();
    let n_all = hs.iter().filter(|h| !h.1).count().max(1);
    let support = n_ok as f64 / n_all as f64;
    let contacts_ok = hs.iter().filter(|h| h.1).all(|h| ok(h.0));
    if support < 0.85 || !contacts_ok {
        return Err(format!(
            "foothold at ({x:.2}, {y:.2}) has {:.0}% sole support (needs 85% and every contact point)",
            support * 100.0
        ));
    }
    let (body, n) = hs
        .iter()
        .filter(|h| ok(h.0))
        .find_map(|h| h.2)
        .unwrap_or((0, V3::Z));
    let n = if n.z > 2f64.to_radians().cos() {
        V3::Z
    } else {
        n
    };
    Ok(Snap {
        sole: rig.sole_at(V3::new(x, y, top), yaw, n),
        body,
    })
}

/// Sole origin for a foot whose sole centre sits at `center ± w/2` (left positive) facing `yaw`.
pub(crate) fn place(
    rig: &Rig,
    side: usize,
    center: (f64, f64),
    yaw: f64,
    width: f64,
) -> (f64, f64) {
    let lat = if side == LEFT {
        0.5 * width
    } else {
        -0.5 * width
    };
    let (c, s) = (yaw.cos(), yaw.sin());
    let sc = rig.feet[side].center;
    let cx = center.0 - s * lat;
    let cy = center.1 + c * lat;
    (cx - (c * sc.x - s * sc.y), cy - (s * sc.x + c * sc.y))
}

/// Centre of the two sole centres.
pub(crate) fn feet_center(rig: &Rig, feet: &[Pose; 2]) -> V3 {
    (feet[0].transform_point(rig.feet[0].center) + feet[1].transform_point(rig.feet[1].center))
        * 0.5
}

fn turn_period(g: f64) -> f64 {
    0.55 * (G_EARTH / g).sqrt()
}

/// In-place repositioning: rotate to `yaw1` and move the feet centre to `c1`, at most 30° and
/// 0.25 m per step, finishing with both feet square. `first` forces the leading foot.
#[expect(
    clippy::too_many_arguments,
    reason = "planner entry point with explicit inputs"
)]
pub(crate) fn shuffle(
    rig: &Rig,
    stage: &Stage,
    feet: &[Pose; 2],
    c1: (f64, f64),
    yaw1: f64,
    width: f64,
    g: f64,
    first: Option<usize>,
    step_max: f64,
) -> Result<Vec<StepPlan>> {
    let c0 = feet_center(rig, feet);
    let yaw0 = mean_yaw(sole_yaw(&feet[0]), sole_yaw(&feet[1]));
    let dpsi = wrap(yaw1 - yaw0);
    let (dx, dy) = (c1.0 - c0.x, c1.1 - c0.y);
    let dist = (dx * dx + dy * dy).sqrt();
    // Already there and square?
    let cur_w = {
        let a = feet[0].transform_point(rig.feet[0].center);
        let b = feet[1].transform_point(rig.feet[1].center);
        let l = V3::new(-yaw0.sin(), yaw0.cos(), 0.0);
        (a - b).dot(l)
    };
    let feet_yaw_err = wrap(sole_yaw(&feet[0]) - yaw1)
        .abs()
        .max(wrap(sole_yaw(&feet[1]) - yaw1).abs());
    if dist < 0.01 && feet_yaw_err < 3f64.to_radians() && (cur_w - width).abs() < 0.03 {
        return Ok(Vec::new());
    }
    let n = ((dpsi.abs() / 30f64.to_radians()).ceil() as usize)
        .max((dist / 0.25).ceil() as usize)
        .max(1);
    let natural = if dpsi > 1e-3 {
        LEFT
    } else if dpsi < -1e-3 {
        RIGHT
    } else {
        let l = V3::new(-yaw0.sin(), yaw0.cos(), 0.0);
        if dx * l.x + dy * l.y >= 0.0 {
            LEFT
        } else {
            RIGHT
        }
    };
    let lead = first.unwrap_or(natural);
    let t = turn_period(g);
    let mut out = Vec::new();
    let mut heights = [feet[0].translation.z, feet[1].translation.z];
    let mut last_side = 1 - lead;
    for k in 1..=n + 1 {
        let side = if k % 2 == 1 { lead } else { 1 - lead };
        let kk = k.min(n);
        let u = kk as f64 / n as f64;
        let psi = yaw0 + dpsi * u;
        let c = (c0.x + dx * u, c0.y + dy * u);
        let (x, y) = place(rig, side, c, psi, width);
        let s = snap(rig, stage, side, x, y, psi, heights[side], step_max)
            .map_err(|e| WorldError::Invalid(format!("turn step: {e}")))?;
        heights[side] = s.sole.translation.z;
        out.push(StepPlan {
            side,
            sole: s.sole,
            body: Some(s.body),
            period: t,
            ds: 0.3,
            hs: 0.0,
            to: 0.0,
            clearance: 0.03 * rig.scale(),
        });
        last_side = side;
        if k == n + 1 {
            break;
        }
    }
    // Make sure both feet ended at the final pose: if n is even, the lead moved last at k = n+1.
    let _ = last_side;
    Ok(out)
}

/// Walking footholds along a ground polyline (with surface heights).
pub(crate) struct WalkSteps {
    pub steps: Vec<StepPlan>,
    pub notes: Vec<String>,
}

fn arc_sample(path: &[V3], s: f64) -> V3 {
    let mut acc = 0.0;
    for w in path.windows(2) {
        let d = ((w[1].x - w[0].x).powi(2) + (w[1].y - w[0].y).powi(2)).sqrt();
        if acc + d >= s || d <= 0.0 {
            let u = if d > 0.0 {
                ((s - acc) / d).clamp(0.0, 1.0)
            } else {
                0.0
            };
            return w[0].lerp(w[1], u);
        }
        acc += d;
    }
    path[path.len() - 1]
}

fn arc_len(path: &[V3]) -> f64 {
    path.windows(2)
        .map(|w| ((w[1].x - w[0].x).powi(2) + (w[1].y - w[0].y).powi(2)).sqrt())
        .sum()
}

/// Plan walking footholds from the current feet along `path`, ending square at the path end
/// (and turning to `final_yaw` when given).
#[expect(
    clippy::too_many_arguments,
    reason = "planner entry point with explicit inputs"
)]
pub(crate) fn walk_steps(
    rig: &Rig,
    stage: &Stage,
    start: &State,
    path: &[V3],
    final_yaw: Option<f64>,
    gait: &GaitParams,
    step_max: f64,
    mut noise: Option<(&mut Rng, f64)>,
) -> Result<WalkSteps> {
    let g = gait.g;
    let sc = (G_EARTH / g).sqrt();
    let mut notes = Vec::new();
    let mut steps: Vec<StepPlan> = Vec::new();
    let total = arc_len(path);
    let width = gait.step_width;
    let mut feet = start.feet;
    if total < 0.05 {
        if let Some(fy) = final_yaw {
            let c = feet_center(rig, &feet);
            steps.extend(shuffle(
                rig,
                stage,
                &feet,
                (c.x, c.y),
                fy,
                width.max(rig.hip_width * 0.6),
                g,
                None,
                step_max,
            )?);
        }
        return Ok(WalkSteps { steps, notes });
    }
    // Smoothed centre line: moving average over ±a (shrinking at the ends).
    let a = 0.30 * rig.scale();
    let ds = 0.02;
    let ns = ((total / ds).ceil() as usize).max(2);
    let dense: Vec<V3> = (0..=ns)
        .map(|i| arc_sample(path, total * i as f64 / ns as f64))
        .collect();
    let center = |s: f64| -> V3 {
        let w = a.min(s).min(total - s).max(0.0);
        if w < 1e-6 {
            return arc_sample(path, s);
        }
        let m = 8;
        let mut acc = V3::ZERO;
        for i in 0..=m {
            acc += arc_sample(path, s - w + 2.0 * w * i as f64 / m as f64);
        }
        acc / (m + 1) as f64
    };
    let heading = |s: f64| -> f64 {
        let e = 0.05;
        let (p0, p1) = (center((s - e).max(0.0)), center((s + e).min(total)));
        let d = p1 - p0;
        if d.x.abs() + d.y.abs() < 1e-9 {
            let d = dense[ns] - dense[0];
            d.y.atan2(d.x)
        } else {
            d.y.atan2(d.x)
        }
    };
    // Initial turn towards the path.
    let h0 = heading((0.3 * rig.scale()).min(total * 0.5));
    let yaw0 = mean_yaw(sole_yaw(&feet[0]), sole_yaw(&feet[1]));
    if wrap(h0 - yaw0).abs() > 25f64.to_radians() {
        let c = feet_center(rig, &feet);
        let turn = shuffle(
            rig,
            stage,
            &feet,
            (c.x, c.y),
            h0,
            width.max(rig.hip_width * 0.6),
            g,
            None,
            step_max,
        )?;
        for st in &turn {
            feet[st.side] = st.sole;
        }
        steps.extend(turn);
    }

    // Surface height runs along the centre line: risers and treads.
    let heights: Vec<f64> = (0..=ns)
        .map(|i| {
            let p = center(total * i as f64 / ns as f64);
            stage.surface(p.x, p.y).map_or(f64::NAN, |h| h.h)
        })
        .collect();
    let mut runs: Vec<(f64, f64, f64)> = Vec::new();
    let mut run_from = 0.0f64;
    for i in 1..=ns {
        let jump = (heights[i] - heights[i - 1]).abs();
        if jump.is_nan() {
            return Err(WorldError::Invalid(format!(
                "path leaves the stage near ({:.2}, {:.2})",
                dense[i].x, dense[i].y
            )));
        }
        if jump > step_max {
            let p = dense[i];
            return Err(WorldError::Invalid(format!(
                "step {jump:.2} m exceeds limit {step_max:.2} m at ({:.2}, {:.2}); use jump(to=...) or another route",
                p.x, p.y
            )));
        }
        if jump > 0.03 {
            // Locate the riser between the two samples by bisection on the surface height.
            let (mut lo, mut hi) = (
                total * (i - 1) as f64 / ns as f64,
                total * i as f64 / ns as f64,
            );
            for _ in 0..20 {
                let mid = 0.5 * (lo + hi);
                let p = center(mid);
                let h = stage.surface(p.x, p.y).map_or(f64::NAN, |h| h.h);
                if (h - heights[i - 1]).abs() < 0.015 {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            runs.push((run_from, 0.5 * (lo + hi), heights[i - 1]));
            run_from = 0.5 * (lo + hi);
        }
    }
    runs.push((run_from, total, heights[ns]));
    // Forced footholds at tread centres (runs between two risers).
    let foot_len = rig.feet[0].length;
    let mut anchors: Vec<(f64, bool)> = vec![(0.0, false)];
    let has_stairs = runs.len() > 1;
    if has_stairs {
        notes.push(format!(
            "STAIRS {} level change(s) on the path",
            runs.len() - 1
        ));
    }
    for (k, r) in runs.iter().enumerate() {
        let tread = k > 0 && k + 1 < runs.len();
        let len = r.1 - r.0;
        if tread {
            if len + 0.02 < foot_len * 0.9 {
                return Err(WorldError::Invalid(format!(
                    "tread {:.2} m is shorter than the foot ({:.2} m)",
                    len, foot_len
                )));
            }
            if len < 2.0 * gait.step_length {
                anchors.push((0.5 * (r.0 + r.1), true));
            }
        }
    }
    anchors.push((total, false));
    anchors.dedup_by(|a, b| (a.0 - b.0).abs() < 0.05);

    let stairs_t = (0.8 * sc).max(gait.step_time);
    let mut side = match steps.last() {
        Some(s) => 1 - s.side,
        None => RIGHT,
    };
    let mut prev_yaw = mean_yaw(sole_yaw(&feet[0]), sole_yaw(&feet[1]));
    let mut cur_h = [feet[0].translation.z, feet[1].translation.z];
    let max_turn = 30f64.to_radians();
    let mut positions: Vec<(f64, bool, f64)> = Vec::new();
    for w in anchors.windows(2) {
        let (s0, s1) = (w[0].0, w[1].0);
        let near_stairs = w[0].1 || w[1].1;
        let smax = if near_stairs {
            gait.step_length.min(0.55 * rig.leg_len)
        } else {
            gait.step_length
        };
        let len = s1 - s0;
        // Nearest whole number of steps; never more than 10 % longer than the gait step.
        let mut n = ((len / smax).round() as usize).max(1);
        if len / n as f64 > 1.1 * smax {
            n += 1;
        }
        loop {
            let mut ok = true;
            let mut py = if positions.is_empty() {
                prev_yaw
            } else {
                heading(positions[positions.len() - 1].0)
            };
            for k in 1..=n {
                let y = heading(s0 + len * k as f64 / n as f64);
                if wrap(y - py).abs() > max_turn {
                    ok = false;
                    break;
                }
                py = y;
            }
            if ok || n > 60 {
                break;
            }
            n += 1;
        }
        // Walkers shorten the last steps before a stop (about 60 % and 85 % of the gait step,
        // Jian et al. 1993, J. Biomech. 26(9)); elsewhere the steps are equal.
        let stop_here = w[1].0 >= total - 1e-9 && !near_stairs;
        let weights = |n: usize| -> Vec<f64> {
            (1..=n)
                .map(|k| match (stop_here, n - k) {
                    (true, 0) if n >= 2 => 0.6,
                    (true, 1) if n >= 3 => 0.85,
                    _ => 1.0,
                })
                .collect()
        };
        while stop_here && len / weights(n).iter().sum::<f64>() > 1.05 * smax && n < 200 {
            n += 1;
        }
        let wts = weights(n);
        let wsum: f64 = wts.iter().sum();
        let mut acc = 0.0;
        for (k, wk) in wts.iter().enumerate() {
            let forced = k + 1 == n && w[1].1;
            acc += wk;
            positions.push((s0 + len * acc / wsum, forced, len * wk / wsum));
        }
    }
    let nwalk = positions.len();
    for (idx, (s, forced, slen)) in positions.iter().enumerate() {
        let last = idx + 1 == nwalk;
        let mut placed: Option<Snap> = None;
        let mut err = String::new();
        let tries: &[f64] = if *forced {
            &[0.0, 0.003, -0.003, 0.006, -0.006]
        } else {
            &[
                0.0, 0.02, -0.02, 0.04, -0.04, 0.06, -0.06, 0.08, -0.08, 0.10, -0.10,
            ]
        };
        for dsft in tries {
            let ss = (s + dsft).clamp(0.0, total);
            let c = center(ss);
            let mut yaw = heading(ss);
            if last {
                yaw = heading(total);
            }
            let mut lw = width;
            let mut ls = 0.0;
            if let Some((rng, var)) = noise.as_mut() {
                if !*forced && !last && *var > 0.0 {
                    lw += 0.020 * *var * rng.normal();
                    ls += 0.015 * *var * rng.normal();
                    yaw += 2f64.to_radians() * *var * rng.normal();
                }
            }
            let c2 = (c.x + ls * yaw.cos(), c.y + ls * yaw.sin());
            let (x, y) = place(rig, side, c2, yaw, lw.max(0.5 * width));
            match snap(
                rig,
                stage,
                side,
                x,
                y,
                yaw,
                c.z.max(cur_h[side] - step_max),
                step_max,
            ) {
                Ok(sn) => {
                    placed = Some(sn);
                    break;
                }
                Err(e) => err = e,
            }
        }
        let Some(sn) = placed else {
            return Err(WorldError::Invalid(err));
        };
        let dh = sn.sole.translation.z - feet[1 - side].translation.z;
        if dh.abs() > step_max {
            return Err(WorldError::Invalid(format!(
                "step {:.2} m exceeds limit {:.2} m",
                dh.abs(),
                step_max
            )));
        }
        let stairs = dh.abs() > 0.03 || (sn.sole.translation.z - cur_h[side]).abs() > 0.03;
        // Shortened or lengthened steps keep the gait speed: T = s / v (within ±15 %).
        let flat_t = gait.step_time * (slen / gait.step_length).clamp(0.85, 1.15);
        let mut period = if stairs { stairs_t } else { flat_t };
        if let Some((rng, var)) = noise.as_mut() {
            if *var > 0.0 {
                period *= 1.0 + (0.02 * *var * rng.normal()).clamp(-0.06, 0.06);
            }
        }
        steps.push(StepPlan {
            side,
            sole: sn.sole,
            body: Some(sn.body),
            period,
            ds: if stairs { 0.25 } else { gait.double_support },
            hs: if stairs { 0.0 } else { gait.heel_strike },
            to: if stairs {
                10f64.to_radians()
            } else {
                gait.toe_off
            },
            clearance: if stairs { 0.06 } else { 0.05 } * rig.scale(),
        });
        cur_h[side] = sn.sole.translation.z;
        feet[side] = sn.sole;
        prev_yaw = sole_yaw(&sn.sole);
        side = 1 - side;
    }
    // Stop step: bring the trailing foot alongside.
    let end_yaw = heading(total);
    let c = center(total);
    let (x, y) = place(rig, side, (c.x, c.y), end_yaw, width);
    let sn = snap(rig, stage, side, x, y, end_yaw, c.z, step_max)
        .map_err(|e| WorldError::Invalid(format!("stop step: {e}")))?;
    steps.push(StepPlan {
        side,
        sole: sn.sole,
        body: Some(sn.body),
        period: gait.step_time,
        ds: 0.3,
        hs: 0.0,
        to: if nwalk > 0 { 0.5 * gait.toe_off } else { 0.0 },
        clearance: 0.04 * rig.scale(),
    });
    feet[side] = sn.sole;
    let _ = prev_yaw;
    if let Some(fy) = final_yaw {
        if wrap(fy - end_yaw).abs() > 15f64.to_radians() {
            let cc = feet_center(rig, &feet);
            let last_side = side;
            steps.extend(shuffle(
                rig,
                stage,
                &feet,
                (cc.x, cc.y),
                fy,
                width.max(rig.hip_width * 0.6),
                g,
                Some(1 - last_side),
                step_max,
            )?);
        }
    }
    notes.push(format!("FOOTHOLDS {} (walking {})", steps.len(), nwalk));
    Ok(WalkSteps { steps, notes })
}

// ----------------------------------------------------------------------------------------
// Locomotion segment.

#[derive(Clone, Debug)]
enum Piece {
    Stance {
        t0: f64,
        t1: f64,
        sole: Pose,
        hs: f64,
        t_flat: f64,
        t_heel: Option<f64>,
        to: f64,
    },
    Swing {
        t0: f64,
        t1: f64,
        path: SwingPath,
        toes_from: Option<Quat>,
    },
}

/// Swing-foot path: sole origin from lift-off to touchdown (min-jerk plus a lift bump), the
/// unpitched orientation interpolated, and the toe-off / heel-strike pitch unwound over the
/// first 40 % and wound up over the last 40 % so the toes clear early.
#[derive(Clone, Copy, Debug)]
struct SwingPath {
    from: Pose,
    to: Pose,
    from_flat: Quat,
    to_flat: Quat,
    /// Heel-up pitch at lift-off (rad, ≥ 0).
    pitch_lo: f64,
    /// Toe-up pitch at touchdown (rad, ≥ 0).
    pitch_td: f64,
    apex: f64,
    /// Sole-frame points the path is built around: the ball (last off) and heel (first on).
    ball: V3,
    heel: V3,
}

impl SwingPath {
    /// Sole pose at `u ∈ [0, 1]`. A reference point sliding from the ball to the heel moves
    /// on the min-jerk line plus the lift bump; the foot rotates about it.
    fn at(&self, u: f64) -> Pose {
        let u = u.clamp(0.0, 1.0);
        let s = minjerk(u);
        let qf = self.from_flat.slerp(self.to_flat, s).normalize();
        let a = -self.pitch_lo * (1.0 - smoothstep(u / 0.4))
            + self.pitch_td * smoothstep((u - 0.6) / 0.4);
        let q = (Quat::from_axis_angle(qf * V3::NEG_Y, a) * qf).normalize();
        let r = self.ball.lerp(self.heel, smoothstep(u));
        let (pa, pb) = (self.from.transform_point(r), self.to.transform_point(r));
        // Climbing: rise first, then advance; descending: advance first, then lower.
        let climb = pb.z - pa.z;
        let (sh, sv) = if climb > 0.03 {
            (minjerk((u - 0.3) / 0.7), smoothstep(u / 0.6))
        } else if climb < -0.03 {
            (minjerk(u / 0.8), smoothstep((u - 0.3) / 0.7))
        } else {
            (s, s)
        };
        let h = pa.lerp(pb, sh);
        let p = V3::new(h.x, h.y, pa.z + (pb.z - pa.z) * sv) + V3::Z * (self.apex * bump(u));
        Pose::from_parts(p - q * r, q)
    }
}

/// Half-width of the arm-swing / pelvis-rotation smoothing window, s.
const ARM_WINDOW: f64 = 0.25;
/// Taps per side of that window.
const ARM_TAPS: i32 = 6;

/// A walk / turn / stand / wait segment.
#[derive(Clone, Debug)]
pub(crate) struct Loco {
    pub dur: f64,
    dcm: Dcm,
    hk: Vec<(f64, f64)>,
    z_nom: f64,
    feet: [Vec<Piece>; 2],
    swing_amp: f64,
    half_step: f64,
    pelvis_amp: f64,
    look: Option<V3>,
}

/// Output of [`build_loco`].
pub(crate) struct LocoOut {
    pub loco: Loco,
    pub spans: Vec<RawSpan>,
    pub phases: Phases,
    pub end_feet: [Pose; 2],
    pub end_bodies: [Option<usize>; 2],
    pub end_com: V3,
    pub end_vel: V3,
    pub notes: Vec<String>,
}

/// Locomotion style and timing inputs.
pub(crate) struct LocoParams {
    pub omega: f64,
    pub z_nom: f64,
    pub hold: f64,
    pub settle: f64,
    pub swing_amp: f64,
    pub half_step: f64,
    pub pelvis_amp: f64,
    pub look: Option<V3>,
    pub kind: PhaseKind,
    /// Postural sway: (seed stream, stationary SD m, time constant s).
    pub sway: Option<(u64, f64, f64)>,
}

fn heel_ok(rig: &Rig, side: usize) -> bool {
    let f = &rig.feet[side];
    f.pts.iter().all(|p| {
        if p.2 == ContactKind::Heel {
            (p.1.x - f.heel.x).abs() < 0.002
        } else {
            p.1.x >= f.heel.x - 0.002
        }
    })
}

fn toe_roll_ok(rig: &Rig, side: usize) -> bool {
    let f = &rig.feet[side];
    let toes = rig.legs[side].toes;
    f.pts.iter().all(|p| {
        let on_toes = toes.is_some_and(|t| rig.sk.contacts[p.0].joint == t);
        p.1.x <= f.ball.x + 0.002 || on_toes
    })
}

pub(crate) fn pivot(p: V3, q: Quat, s: &Pose) -> Pose {
    Pose::from_parts(p + q * (s.translation - p), (q * s.rotation).normalize())
}

impl Piece {
    fn t1(&self) -> f64 {
        match self {
            Piece::Stance { t1, .. } | Piece::Swing { t1, .. } => *t1,
        }
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "stance timing fields passed explicitly"
)]
fn stance_pose(
    rig: &Rig,
    side: usize,
    t: f64,
    sole: &Pose,
    hs: f64,
    t0: f64,
    t_flat: f64,
    t_heel: Option<f64>,
    t1: f64,
    to: f64,
) -> FootGoal {
    let f = &rig.feet[side];
    let right = sole.rotation * V3::NEG_Y;
    let toes_flat = f.toes_in_sole.map(|ts| (*sole * ts).rotation);
    if hs > 0.0 && t < t_flat {
        let th = hs * (1.0 - smoothstep((t - t0) / (t_flat - t0).max(1e-6)));
        let q = Quat::from_axis_angle(right, th);
        return FootGoal {
            sole: pivot(sole.transform_point(f.heel), q, sole),
            stance: true,
            swing: None,
            toes: None,
            toes_w: 0.0,
            roll: None,
        };
    }
    if let Some(th0) = t_heel {
        if t > th0 && to > 0.0 {
            let th = to * smoothstep((t - th0) / (t1 - th0).max(1e-6));
            let q = Quat::from_axis_angle(right, -th);
            let anchor = match (f.toes_in_sole, f.toe_on_toes) {
                (Some(ts), Some(tl)) => Some((*sole * ts).transform_point(tl)),
                _ => None,
            };
            return FootGoal {
                sole: pivot(sole.transform_point(f.roll), q, sole),
                stance: true,
                swing: None,
                toes: toes_flat.map(|q| (q, anchor)),
                toes_w: 1.0,
                roll: Some(Roll {
                    flat: *sole,
                    pivot: sole.transform_point(f.roll),
                    axis: right,
                    u: ((t - th0) / (t1 - th0).max(1e-6)).clamp(0.0, 1.0),
                }),
            };
        }
    }
    FootGoal {
        sole: *sole,
        stance: true,
        swing: None,
        toes: None,
        toes_w: 0.0,
        roll: None,
    }
}

impl Loco {
    fn foot(&self, rig: &Rig, side: usize, t: f64) -> FootGoal {
        let pcs = &self.feet[side];
        let idx = pcs
            .iter()
            .position(|p| t <= p.t1())
            .unwrap_or(pcs.len() - 1);
        match &pcs[idx] {
            Piece::Stance {
                t0,
                t1,
                sole,
                hs,
                t_flat,
                t_heel,
                to,
            } => stance_pose(rig, side, t, sole, *hs, *t0, *t_flat, *t_heel, *t1, *to),
            Piece::Swing {
                t0,
                t1,
                path,
                toes_from,
            } => {
                let u = ((t - t0) / (t1 - t0).max(1e-6)).clamp(0.0, 1.0);
                FootGoal {
                    sole: path.at(u),
                    stance: false,
                    swing: Some(u),
                    toes: toes_from.map(|q| (q, None)),
                    toes_w: 1.0 - smoothstep(u / 0.4).powi(2),
                    roll: None,
                }
            }
        }
    }

    fn height(&self, t: f64) -> f64 {
        let k = &self.hk;
        if t <= k[0].0 {
            return k[0].1;
        }
        for w in k.windows(2) {
            if t <= w[1].0 {
                let u = (t - w[0].0) / (w[1].0 - w[0].0).max(1e-9);
                return w[0].1 + (w[1].1 - w[0].1) * smoothstep(u);
            }
        }
        k[k.len() - 1].1
    }

    pub fn eval(&self, rig: &Rig, t: f64) -> Eval {
        let feet = [self.foot(rig, LEFT, t), self.foot(rig, RIGHT, t)];
        let (x, _, _, r) = self.dcm.eval(t);
        let h = self.height(t);
        let com = V3::new(x.x, x.y, h + self.z_nom);
        let yaw = mean_yaw(sole_yaw(&feet[0].sole), sole_yaw(&feet[1].sole));
        // Arm swing and pelvis rotation follow the feet's fore-aft split, low-pass filtered
        // (raised-cosine window) so they stay smooth while a foot swings quickly.
        let hs = self.half_step.max(1e-3);
        let split = |t: f64| {
            let fe = [self.foot(rig, LEFT, t), self.foot(rig, RIGHT, t)];
            let y = mean_yaw(sole_yaw(&fe[0].sole), sole_yaw(&fe[1].sole));
            let fy = V3::new(y.cos(), y.sin(), 0.0);
            let p = |s: usize| (fe[s].sole * rig.feet[s].foot_in_sole).translation.dot(fy);
            ((p(RIGHT) - p(LEFT)) / (2.0 * hs)).clamp(-1.0, 1.0)
        };
        let (mut acc, mut wsum) = (0.0, 0.0);
        for i in -ARM_TAPS..=ARM_TAPS {
            let x = i as f64 / (ARM_TAPS + 1) as f64;
            let wgt = 0.5 + 0.5 * (std::f64::consts::PI * x).cos();
            acc += wgt * split((t + x * ARM_WINDOW).clamp(0.0, self.dur));
            wsum += wgt;
        }
        let sp = acc / wsum;
        let swing_l = self.swing_amp * sp;
        let swing_r = -self.swing_amp * sp;
        let pelvis_yaw = self.pelvis_amp * sp;
        Eval {
            posture: Posture {
                isch: com,
                yaw,
                pelvis_yaw,
                lean: 0.0,
                side: 0.0,
                feet,
                hands: [
                    HandGoal {
                        swing: swing_l,
                        ..Default::default()
                    },
                    HandGoal {
                        swing: swing_r,
                        ..Default::default()
                    },
                ],
                look: self.look,
            },
            root: RootGoal::Com(com),
            flight: false,
            zmp: Some(V3::new(r.x, r.y, h)),
            track_z: false,
        }
    }
}

/// Lift needed so every sole sample clears the terrain by `clearance` during a swing.
fn swing_apex(rig: &Rig, stage: &Stage, side: usize, path: &SwingPath, clearance: f64) -> f64 {
    let f = &rig.feet[side];
    let mut apex: f64 = clearance;
    let from_h = path.from.translation.z.max(path.to.translation.z) + 0.3 * rig.leg_len + 0.1;
    let flat = SwingPath { apex: 0.0, ..*path };
    for i in 1..40 {
        let u = i as f64 / 40.0;
        let p = flat.at(u);
        let b = bump(u);
        if b < 0.05 {
            continue;
        }
        let clr = clearance * b;
        for q in f.samples.iter().chain(f.pts.iter().map(|x| &x.1)) {
            // With a toe joint the toes stay level early in the swing (see `Loco::foot`);
            // the rigid sole points ahead of the ball do not describe them.
            let level = (path.to.translation.z - path.from.translation.z).abs() <= 0.03;
            if level && u < 0.4 && f.toe_on_toes.is_some() && q.x > f.ball.x + 0.002 {
                continue;
            }
            let w = p.transform_point(*q);
            if let Some(hit) = stage.down(w.x, w.y, from_h) {
                let need = hit.h + clr - w.z;
                if need > 0.0 {
                    apex = apex.max(need / b);
                }
            }
        }
    }
    apex.min(0.6 * rig.leg_len)
}

/// Build a locomotion segment from the start state through `steps`.
pub(crate) fn build_loco(
    rig: &Rig,
    stage: &Stage,
    start: &State,
    steps: &[StepPlan],
    prm: &LocoParams,
) -> Result<LocoOut> {
    let g = stage.ground.g;
    let sc = (G_EARTH / g).sqrt();
    let w = prm.omega;
    let mut notes = Vec::new();
    for k in 1..steps.len() {
        if steps[k].side == steps[k - 1].side {
            return Err(WorldError::Invalid(
                "internal: footsteps do not alternate".into(),
            ));
        }
    }
    let feet0 = start.feet;
    let center = |s: &Pose, side: usize| s.transform_point(rig.feet[side].center);
    let c_init = (center(&feet0[0], 0) + center(&feet0[1], 1)) * 0.5;
    let h_init = 0.5 * (feet0[0].translation.z + feet0[1].translation.z);
    let hull_of = |a: &Pose, sa: usize, b: &Pose, sb: usize| -> Vec<(f64, f64)> {
        let mut pts = Vec::new();
        for (p, s) in [(a, sa), (b, sb)] {
            for q in &rig.feet[s].pts {
                pts.push(p.transform_point(q.1));
            }
        }
        hull2(&pts)
    };
    let init_hull = hull_of(&feet0[0], 0, &feet0[1], 1);

    let mut hold = prm.hold;
    let mut tries = 0;
    loop {
        // ------------------------------------------------------------------ timeline
        let n = steps.len();
        let mut t_lo = vec![0.0; n];
        let mut t_td = vec![0.0; n];
        let mut dsd = vec![0.0; n];
        let ws = if n > 0 {
            (steps[0].period * steps[0].ds).max(0.2 * sc)
        } else {
            0.0
        };
        for k in 0..n {
            dsd[k] = if k + 1 < n {
                steps[k + 1].period * steps[k + 1].ds
            } else {
                steps[k].period * steps[k].ds
            };
            if k == 0 {
                t_lo[0] = hold + ws;
                t_td[0] = t_lo[0] + steps[0].period * (1.0 - steps[0].ds);
            } else {
                t_lo[k] = t_td[k - 1] + dsd[k - 1];
                t_td[k] = t_td[k - 1] + steps[k].period;
            }
        }
        let dur = if n > 0 {
            t_td[n - 1] + dsd[n - 1] + prm.settle
        } else {
            hold.max(prm.settle)
        };

        // Stances in order: Σ_0 = initial stance foot, Σ_{k+1} = step k.
        let s0 = if n > 0 { 1 - steps[0].side } else { LEFT };
        let mut feet_p: [Vec<Piece>; 2] = [Vec::new(), Vec::new()];
        let mut spans = Vec::new();
        let mut cur: [(Pose, f64, f64, Option<usize>); 2] = [
            (feet0[0], 0.0, 0.0, start.bodies[0]),
            (feet0[1], 0.0, 0.0, start.bodies[1]),
        ];
        let mut hs_of = [0.0f64; 2];
        let mut toes_q = [None; 2];
        let push_stance = |feet_p: &mut [Vec<Piece>; 2],
                           spans: &mut Vec<RawSpan>,
                           side: usize,
                           sole: Pose,
                           t0: f64,
                           t1: f64,
                           hs: f64,
                           t_flat: f64,
                           t_heel: Option<f64>,
                           to: f64,
                           body: Option<usize>| {
            let f = &rig.feet[side];
            for p in &f.pts {
                let (a, b) = match p.2 {
                    ContactKind::Heel => (t0, if to > 0.0 { t_heel.unwrap_or(t1) } else { t1 }),
                    _ => {
                        let start = if hs > 0.0 { t_flat } else { t0 };
                        let on_axis =
                            (p.1.x - f.roll.x).abs() < 0.002 && (p.1.z - f.roll.z).abs() < 0.002;
                        let on_toes = rig.legs[side]
                            .toes
                            .is_some_and(|tj| rig.sk.contacts[p.0].joint == tj);
                        let end = if to > 0.0 && !(on_axis || (on_toes && p.2 == ContactKind::Toe))
                        {
                            t_heel.unwrap_or(t1)
                        } else {
                            t1
                        };
                        (start, end)
                    }
                };
                if b > a {
                    spans.push(RawSpan {
                        point: SpanPoint::Rig(p.0),
                        t0: a,
                        t1: b,
                        anchor: sole.transform_point(p.1),
                        body,
                    });
                }
            }
            feet_p[side].push(Piece::Stance {
                t0,
                t1,
                sole,
                hs,
                t_flat,
                t_heel,
                to,
            });
        };
        for k in 0..n {
            let st = &steps[k];
            let side = st.side;
            // Lift-off of `side` at t_lo[k]: close its current stance.
            let (sole, a, _, body) = cur[side];
            let roll = st.to > 0.0 && toe_roll_ok(rig, side);
            // Gait initiation pushes off less, over a ramp as long as a walking one.
            let to = if !roll {
                0.0
            } else if k == 0 {
                0.5 * st.to
            } else {
                st.to
            };
            let t_heel = if roll {
                let th = if k == 0 {
                    t_lo[0] - 0.3 * st.period
                } else {
                    t_td[k - 1] - 0.35 * st.period
                };
                Some(th.clamp(a + 0.02, t_lo[k] - 0.05))
            } else {
                None
            };
            let hs = hs_of[side];
            let t_flat = cur[side].2;
            push_stance(
                &mut feet_p,
                &mut spans,
                side,
                sole,
                a,
                t_lo[k],
                hs,
                t_flat,
                t_heel,
                to,
                body,
            );
            toes_q[side] = rig.feet[side]
                .toes_in_sole
                .map(|ts| (sole * ts).rotation)
                .filter(|_| roll);
            // Swing.
            let lo_goal = stance_pose(
                rig, side, t_lo[k], &sole, hs, a, t_flat, t_heel, t_lo[k], to,
            );
            let hs_new = if st.hs > 0.0 && heel_ok(rig, side) {
                st.hs
            } else {
                0.0
            };
            let td_goal = stance_pose(
                rig,
                side,
                t_td[k],
                &st.sole,
                hs_new,
                t_td[k],
                t_td[k] + 0.4 * dsd[k],
                None,
                t_td[k] + 1.0,
                0.0,
            );
            let mut path = SwingPath {
                from: lo_goal.sole,
                to: td_goal.sole,
                from_flat: sole.rotation,
                to_flat: st.sole.rotation,
                pitch_lo: to,
                pitch_td: hs_new,
                apex: 0.0,
                ball: rig.feet[side].roll,
                heel: rig.feet[side].heel,
            };
            path.apex = swing_apex(rig, stage, side, &path, st.clearance);
            feet_p[side].push(Piece::Swing {
                t0: t_lo[k],
                t1: t_td[k],
                path,
                toes_from: toes_q[side],
            });
            hs_of[side] = hs_new;
            cur[side] = (st.sole, t_td[k], t_td[k] + 0.4 * dsd[k], st.body);
        }
        for side in 0..2 {
            let (sole, a, t_flat, body) = cur[side];
            push_stance(
                &mut feet_p,
                &mut spans,
                side,
                sole,
                a,
                dur,
                hs_of[side],
                t_flat,
                None,
                0.0,
                body,
            );
        }

        // ------------------------------------------------------------------ VRP knots
        let heel_in = |sole: &Pose, side: usize| {
            sole.transform_point(rig.feet[side].heel.lerp(rig.feet[side].ball, 0.15))
        };
        let ball_in = |sole: &Pose, side: usize| {
            sole.transform_point(rig.feet[side].ball.lerp(rig.feet[side].toe, 0.3))
        };
        let mut kt: Vec<f64> = Vec::new();
        let mut kr: Vec<V3> = Vec::new();
        let mut hk: Vec<(f64, f64)> = Vec::new();
        let push = |kt: &mut Vec<f64>, kr: &mut Vec<V3>, t: f64, r: V3| {
            if let Some(&last) = kt.last() {
                if t <= last + 1e-6 {
                    if let Some(lr) = kr.last_mut() {
                        *lr = r;
                    }
                    return;
                }
            }
            kt.push(t);
            kr.push(r);
        };
        push(&mut kt, &mut kr, 0.0, c_init);
        hk.push((0.0, h_init));
        if n == 0 {
            push(&mut kt, &mut kr, (0.3 * sc).min(0.5 * dur), c_init);
            hk.push((dur, h_init));
            // sway knots
            let mut rr = Vec::new();
            if let Some((seed, sd, tau)) = prm.sway {
                rr = sway_knots(seed, sd, tau, 0.3 * sc, dur - 0.4 * sc, &init_hull, c_init);
            }
            for (t, r) in rr {
                push(&mut kt, &mut kr, t, r);
            }
            push(&mut kt, &mut kr, dur, c_init);
        } else {
            push(&mut kt, &mut kr, hold, c_init);
            hk.push((hold, h_init));
            // Stances: their sole, side, whether they heel-strike / heel-off.
            let mut stances: Vec<(Pose, usize, bool, Option<f64>)> = Vec::new();
            stances.push((feet0[s0], s0, false, None));
            for st in steps.iter().take(n) {
                stances.push((st.sole, st.side, st.hs > 0.0 && heel_ok(rig, st.side), None));
            }
            // heel-off times from the pieces
            for (i, st) in stances.iter_mut().enumerate() {
                let side = st.1;
                for p in &feet_p[side] {
                    if let Piece::Stance {
                        sole,
                        t_heel: Some(th),
                        to,
                        ..
                    } = p
                    {
                        if *to > 0.0 && (sole.translation - st.0.translation).length() < 1e-9 {
                            st.3 = Some(*th);
                        }
                    }
                }
                let _ = i;
            }
            let vstart = |i: usize| -> V3 {
                let (s, side, hs, _) = &stances[i];
                if *hs {
                    heel_in(s, *side)
                } else {
                    center(s, *side)
                }
            };
            let vend = |i: usize| -> V3 {
                let (s, side, _, th) = &stances[i];
                if th.is_some() {
                    ball_in(s, *side)
                } else {
                    center(s, *side)
                }
            };
            // Weight shift onto Σ_0, single support on Σ_0.
            push(&mut kt, &mut kr, hold + ws, vstart(0));
            hk.push((hold + ws, stances[0].0.translation.z));
            for k in 0..n {
                // SS on Σ_k from t_lo[k] to t_td[k].
                let i = k;
                let ta = t_lo[k];
                let tb = t_td[k];
                push(&mut kt, &mut kr, ta, vstart(i));
                if let Some(th) = stances[i].3 {
                    if th > ta && th < tb {
                        push(&mut kt, &mut kr, th, vend(i));
                    }
                }
                push(&mut kt, &mut kr, tb, vend(i));
                hk.push((tb, stances[i].0.translation.z));
                // DS after touchdown k.
                let te = tb + dsd[k];
                if k + 1 == n {
                    let cf = (center(&stances[n].0, stances[n].1)
                        + center(&stances[n - 1].0, stances[n - 1].1))
                        * 0.5;
                    push(&mut kt, &mut kr, te, cf);
                    let hf = 0.5 * (stances[n].0.translation.z + stances[n - 1].0.translation.z);
                    hk.push((te, hf));
                    let mut rr = Vec::new();
                    if let Some((seed, sd, tau)) = prm.sway {
                        let fh = hull_of(
                            &stances[n].0,
                            stances[n].1,
                            &stances[n - 1].0,
                            stances[n - 1].1,
                        );
                        rr = sway_knots(seed, sd, tau, te + 0.3 * sc, dur - 0.5 * sc, &fh, cf);
                    }
                    for (t, r) in rr {
                        push(&mut kt, &mut kr, t, r);
                    }
                    push(&mut kt, &mut kr, dur, cf);
                    hk.push((dur, hf));
                } else {
                    push(&mut kt, &mut kr, te, vstart(i + 1));
                    hk.push((te, stances[i + 1].0.translation.z));
                }
            }
        }
        let dcm = Dcm::new(w, kt, kr, start.com, start.vel, true);
        let r0 = dcm.knots().1[0];
        let margin = poly_dist(&init_hull, (r0.x, r0.y));
        if margin > -0.01 && tries < 4 {
            tries += 1;
            hold *= 1.6;
            continue;
        }
        if margin > -0.01 {
            notes.push(format!(
                "WARN DCM start ZMP {:.3} m from the support edge",
                -margin
            ));
        }
        let (xe, ve, _, _) = dcm.eval(dur);
        let loco = Loco {
            dur,
            dcm,
            hk,
            z_nom: prm.z_nom,
            feet: feet_p,
            swing_amp: prm.swing_amp,
            half_step: prm.half_step,
            pelvis_amp: prm.pelvis_amp,
            look: prm.look,
        };
        let mut end_feet = feet0;
        let mut end_bodies = start.bodies;
        for st in steps {
            end_feet[st.side] = st.sole;
            end_bodies[st.side] = st.body;
        }
        let phases = vec![(prm.kind, 0.0, dur)];
        return Ok(LocoOut {
            loco,
            spans,
            phases,
            end_feet,
            end_bodies,
            end_com: V3::new(xe.x, xe.y, 0.0),
            end_vel: V3::new(ve.x, ve.y, 0.0),
            notes,
        });
    }
}

/// Ornstein–Uhlenbeck postural sway of the VRP, sampled as knots every 0.25 s and kept
/// 2 cm inside the support polygon.
fn sway_knots(
    seed: u64,
    sd: f64,
    tau: f64,
    t0: f64,
    t1: f64,
    hull: &[(f64, f64)],
    c: V3,
) -> Vec<(f64, V3)> {
    let mut out = Vec::new();
    if sd <= 0.0 || t1 <= t0 + 0.3 {
        return out;
    }
    let mut rng = Rng::stream(seed, 0x5357_4159);
    let dt = 0.25;
    let a = (-dt / tau).exp();
    let b = sd * (1.0 - a * a).sqrt();
    let mut x = V3::ZERO;
    let mut t = t0;
    while t < t1 {
        x = x * a + V3::new(rng.normal(), rng.normal(), 0.0) * b;
        let p = c + x;
        let p = if poly_dist(hull, (p.x, p.y)) < -0.02 {
            p
        } else {
            c
        };
        out.push((t, p));
        t += dt;
    }
    out
}
