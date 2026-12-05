//! The motion compiler: actions → segments → one continuous clip.
//!
//! Every segment is a continuous function of time. The compiler samples it at the internal
//! rate (≥ 120 Hz) to decide how far the pelvis must drop for leg reach (smoothed so it is
//! never less than required), then solves every *output* frame directly from the continuous
//! plan — legs re-solved per output frame, so planted points stay on their anchors exactly
//! rather than being interpolated between internal samples.

use crate::lint::{lint_clip, LintOptions};
use crate::math::{Pose, Quat, G_EARTH, V3};
use crate::rng::Rng;
use crate::skeleton::{
    Character, ContactKind, ContactPoint, ContactSpan, MotionClip, Phase, PhaseKind, PoseFrame,
};
use crate::types::{Finding, Provenance, Report, Severity, World};
use crate::{Result, WorldError};

use super::actions::{Action, Planner, Seg};
use super::body::Rig;
use super::footsteps::{feet_center, pivot, snap};
use super::frame::{Ground, Stage};
use super::gait::GaitParams;
use super::ik::{hand_point, pelvis_room, Posture, Solved};
use super::limits::{measure, rest_ankle, ROM};
use super::nav::NavLimits;
use super::prims::reach_lean;
use super::realize::{calibrate, probe, realize, rest_offset, standing, EXT_CAP};
use super::seg::{mean_yaw, sole_yaw, Eval, RootGoal, SpanPoint, State};
use super::swing::{apply_swings, leg_chain, plan_swings, world_of, SwingRun};
use super::whole::{body_kin, place, roll_angle, smooth_below, zmp_track, Fit, ZmpIn};

/// Options for [`plan`].
#[derive(Clone, Debug)]
pub struct PlanOptions {
    /// Seed for every stochastic choice.
    pub seed: u64,
    /// 0..1: scales step-time/length/width/yaw noise and postural sway (R3 §2.7 magnitudes).
    pub variation: f64,
    /// Output frame rate; defaults to `World::fps` (24 if unset).
    pub fps: Option<f64>,
    /// Internal sampling rate, Hz (at least 120).
    pub internal_hz: f64,
}

impl Default for PlanOptions {
    fn default() -> Self {
        Self {
            seed: 0,
            variation: 0.0,
            fps: None,
            internal_hz: 120.0,
        }
    }
}

/// Capsule proxy of one joint segment for the simulator (world coordinates).
#[derive(Clone, Debug)]
pub struct CapsuleProxy {
    pub joint: usize,
    pub a: V3,
    pub b: V3,
    pub radius: f64,
}

/// A compiled plan.
#[derive(Clone, Debug)]
pub struct Plan {
    /// Output clip at the world (or requested) frame rate.
    pub clip: MotionClip,
    /// The internal track (≥ 120 Hz), same plan, for dynamics checks.
    pub internal: MotionClip,
    /// Gait parameters, footholds, warnings.
    pub notes: Vec<String>,
    /// Joint-range and self-check findings.
    pub findings: Vec<Finding>,
    /// Per output frame, per joint with a radius: capsule endpoints and radius.
    pub capsules: Vec<Vec<CapsuleProxy>>,
    /// Contact points the planner derived because the rig has none (e.g. the ischial point).
    pub derived_points: Vec<ContactPoint>,
    /// Spans on `derived_points` (their `point` indexes `derived_points`, not the skeleton).
    pub derived_spans: Vec<ContactSpan>,
    /// Same spans for the internal track.
    pub derived_spans_internal: Vec<ContactSpan>,
    /// Gait of the last walk (or the auto gait).
    pub gait: Option<GaitParams>,
    /// Planned centre-of-mass target per output frame (world).
    pub com_plan: Vec<V3>,
    pub footholds: usize,
    /// Seconds.
    pub duration: f64,
    /// Reach checks: (hand 0=L/1=R, world target, output frame range of the hold).
    pub reach_holds: Vec<(usize, V3, usize, usize)>,
    /// The planner's own solution per internal sample (contact schedule, planned centre of
    /// mass, ZMP and contact forces) for consumers such as inverse dynamics, simulation and
    /// labelled data. Filled by the locomotion core; empty (`rate == 0`) for plans compiled by
    /// the segment compiler.
    pub solution: PlanSolution,
}

/// A contact point bearing load over a time interval (planned contact schedule).
#[derive(Clone, Debug)]
pub struct LoadedContact {
    /// Index into `Skeleton::contacts`.
    pub point: usize,
    /// Interval, seconds from the clip start (inclusive).
    pub t0: f64,
    pub t1: f64,
    /// World position where the point is planted, m.
    pub anchor: V3,
    /// Body it rests on, when known.
    pub surface: Option<String>,
}

/// The planner's internal solution. World frame, SI units; sample `k` is at `k / rate` seconds
/// from the clip start (the same instants as `Plan::internal`'s frames).
#[derive(Clone, Debug, Default)]
pub struct PlanSolution {
    /// Sample rate, Hz (0 when not available).
    pub rate: f64,
    /// Gravity used by the plan, m/s².
    pub gravity: V3,
    /// Total body mass of the planner's model, kg.
    pub mass: f64,
    /// Contact schedule: which contact points are loaded, from when to when.
    pub contacts: Vec<LoadedContact>,
    /// Planned whole-body centre of mass: position (m), velocity (m/s), acceleration (m/s²).
    /// Horizontal components come from the COM plan; vertical from the realized body.
    pub com: Vec<V3>,
    pub com_vel: Vec<V3>,
    pub com_acc: Vec<V3>,
    /// Planned zero-moment point / centre of pressure on the support plane (m), `None` with
    /// no contact.
    pub zmp: Vec<Option<V3>>,
    /// Planned contact force on each foot [left, right] (N): the total `m (c̈ − g)` shared
    /// between the feet so that their centres of pressure reproduce the planned ZMP.
    pub foot_force: Vec<[V3; 2]>,
}

/// Answer of [`can_reach`].
#[derive(Clone, Debug, PartialEq)]
pub enum ReachAnswer {
    /// From where the character stands (`lean` radians of trunk lean needed).
    Reachable {
        hand: usize,
        distance: f64,
        lean: f64,
    },
    /// After walking to `stand_at` (world, feet centre).
    AfterStepping {
        hand: usize,
        stand_at: V3,
        walk: f64,
        lean: f64,
    },
    /// Not at all: best residual distance, m.
    Unreachable { residual: f64 },
}

pub(crate) struct Ctx<'a> {
    pub rig: Rig<'a>,
    pub stage: Stage,
    pub ground: Ground,
    pub limits: NavLimits,
}

pub(crate) fn context<'a>(world: &World, ch: &'a Character) -> Result<Ctx<'a>> {
    let ground = Ground::new(
        world.rules.gravity,
        ch.root_rest.translation,
        ch.root_rest.rotation * ch.forward,
    )?;
    let stage = Stage::new(world, ground);
    if stage.is_empty() {
        return Err(WorldError::Invalid(
            "the world has no static bodies to stand on".into(),
        ));
    }
    let mut rig = Rig::new(ch, ground.pose)?;
    calibrate(&mut rig);
    let limits = NavLimits::for_character(rig.leg_len, rig.height);
    Ok(Ctx {
        rig,
        stage,
        ground,
        limits,
    })
}

pub(crate) fn initial_state(c: &Ctx) -> Result<State> {
    let rig = &c.rig;
    let mut feet = [rig.rest_sole(0), rig.rest_sole(1)];
    let mut bodies = [None, None];
    for s in 0..2 {
        let p = feet[s].translation;
        let yaw = sole_yaw(&feet[s]);
        let sn = snap(rig, &c.stage, s, p.x, p.y, yaw, p.z, c.limits.step_max).map_err(|e| {
            WorldError::Invalid(format!(
                "character '{}' is not standing on a surface: {e}",
                rig.ch.name
            ))
        })?;
        let dz = sn.sole.translation.z - p.z;
        if dz.abs() > 0.05 {
            return Err(WorldError::Invalid(format!(
                "character '{}' soles are {:.3} m {} '{}'; place it on the surface",
                rig.ch.name,
                dz.abs(),
                if dz < 0.0 { "above" } else { "below" },
                c.stage.body_name(sn.body)
            )));
        }
        feet[s] = sn.sole;
        bodies[s] = Some(sn.body);
    }
    let yaw = mean_yaw(sole_yaw(&feet[0]), sole_yaw(&feet[1]));
    let h = 0.5 * (feet[0].translation.z + feet[1].translation.z);
    let ev = Eval {
        posture: standing(&feet, yaw, None),
        root: RootGoal::Com(V3::new(rig.com_rest.x, rig.com_rest.y, h + rig.h_com)),
        flight: false,
        zmp: None,
        track_z: false,
    };
    let mut off = rest_offset(rig);
    let r = realize(rig, &ev, &mut off, None);
    Ok(State {
        feet,
        bodies,
        com: r.s.com,
        vel: V3::ZERO,
        yaw,
        seat: None,
        look: None,
    })
}

/// δ (≤ 0) per internal sample: never less lowering than required, with smooth vertical
/// motion. Per run of centre-of-mass-driven samples: a min filter of radius `w` (time margin),
/// then the smoothest curve below it ([`smooth_below`], time scale `tau`), clipped to it.
/// Each step keeps δ(t) ≤ room(t); flight samples get 0.
fn smooth_drops(
    room: &[f64],
    is_com: &[bool],
    flight: &[bool],
    w: usize,
    hz: f64,
    tau: f64,
) -> Vec<f64> {
    let n = room.len();
    let mut out = vec![0.0; n];
    let mut k = 0;
    while k < n {
        if !is_com[k] {
            k += 1;
            continue;
        }
        let a = k;
        while k < n && is_com[k] {
            k += 1;
        }
        let b = k - 1;
        let cl = |i: i64| -> usize { i.clamp(a as i64, b as i64) as usize };
        let m: Vec<f64> = (a..=b)
            .map(|i| {
                let mut v: f64 = 0.0;
                for j in (i as i64 - w as i64)..=(i as i64 + w as i64) {
                    v = v.min(room[cl(j)]);
                }
                v
            })
            .collect();
        let d = smooth_below(&m, tau, 1.0 / hz);
        for i in a..=b {
            out[i] = if flight[i] {
                0.0
            } else {
                d[i - a].min(m[i - a]).min(0.0)
            };
        }
    }
    out
}

/// Stance-foot miss (m) above which the whole-body pass lowers the pelvis.
const FOOT_TOL: f64 = 2.0e-4;
/// Passes of the whole-body correction (each: measure → ZMP track → place → refit swings).
const WHOLE_ITERS: usize = 5;

/// Pass at which the swing shapes are chosen again.
const REPLAN_SWINGS: usize = 2;

/// Time scale of the pelvis-drop smoothing at Earth gravity, s.
const DROP_TAU: f64 = 0.15;

/// Height of the support plane of a posture: mean of the stance soles (all soles if none).
fn support_z(p: &Posture) -> f64 {
    let st: Vec<f64> = p
        .feet
        .iter()
        .filter(|f| f.stance)
        .map(|f| f.sole.translation.z)
        .collect();
    if st.is_empty() {
        0.5 * (p.feet[0].sole.translation.z + p.feet[1].sole.translation.z)
    } else {
        st.iter().sum::<f64>() / st.len() as f64
    }
}

/// Gaussian smoothing width of the stylistic channels (arm swing, pelvis yaw), s.
const STYLE_SIGMA: f64 = 0.04;

/// Low-pass the stylistic scalar channels of the evaluated postures (arm swing angle and
/// transverse pelvis rotation): they are derived from discretely sampled foot positions and
/// carry sample-to-sample ripple that the joint-velocity checks see as pops.
fn smooth_style(evals: &mut [Eval], sigma: usize) {
    if sigma == 0 || evals.len() < 3 {
        return;
    }
    let n = evals.len() as i64;
    let r = 3 * sigma as i64;
    let w: Vec<f64> = (-r..=r)
        .map(|i| (-0.5 * (i as f64 / sigma as f64).powi(2)).exp())
        .collect();
    let get = |e: &Eval| {
        [
            e.posture.hands[0].swing,
            e.posture.hands[1].swing,
            e.posture.pelvis_yaw,
        ]
    };
    let src: Vec<[f64; 3]> = evals.iter().map(get).collect();
    for k in 0..n {
        let mut acc = [0.0; 3];
        let mut ws = 0.0;
        for i in -r..=r {
            let j = (k + i).clamp(0, n - 1) as usize;
            let wi = w[(i + r) as usize];
            for c in 0..3 {
                acc[c] += wi * src[j][c];
            }
            ws += wi;
        }
        let e = &mut evals[k as usize];
        e.posture.hands[0].swing = acc[0] / ws;
        e.posture.hands[1].swing = acc[1] / ws;
        e.posture.pelvis_yaw = acc[2] / ws;
    }
}

/// Gaussian smoothing width of the heel-off roll angles, s.
const ROLL_SIGMA: f64 = 0.025;

/// Gaussian smoothing of each contiguous run of roll angles (per side), edges clamped.
fn smooth_rolls(rolls: &mut [[Option<f64>; 2]], sigma: usize) {
    if sigma == 0 {
        return;
    }
    let r = 3 * sigma as i64;
    let w: Vec<f64> = (-r..=r)
        .map(|i| (-0.5 * (i as f64 / sigma as f64).powi(2)).exp())
        .collect();
    for side in 0..2 {
        let n = rolls.len();
        let mut k = 0;
        while k < n {
            if rolls[k][side].is_none() {
                k += 1;
                continue;
            }
            let a = k;
            while k < n && rolls[k][side].is_some() {
                k += 1;
            }
            let b = k - 1;
            let src: Vec<f64> = (a..=b).map(|i| rolls[i][side].unwrap_or(0.0)).collect();
            for (i, row) in rolls.iter_mut().enumerate().take(b + 1).skip(a) {
                let (mut acc, mut ws) = (0.0, 0.0);
                for d in -r..=r {
                    let j = (i as i64 + d).clamp(a as i64, b as i64) as usize - a;
                    let wi = w[(d + r) as usize];
                    acc += wi * src[j];
                    ws += wi;
                }
                row[side] = Some(acc / ws);
            }
        }
    }
}

pub(crate) fn frame_of(rig: &Rig, ch: &Character, s: &Solved) -> PoseFrame {
    let mut loc = vec![V3::ZERO; s.rot.len()];
    loc[rig.hips] = s.loc;
    PoseFrame {
        root: ch.root_rest,
        loc,
        rot: s.rot.clone(),
    }
}

pub(crate) fn span_frames(t0: f64, t1: f64, fps: f64) -> Option<(usize, usize)> {
    let f0 = (t0 * fps - 1e-9).ceil().max(0.0) as usize;
    let f1 = (t1 * fps + 1e-9).floor();
    if f1 < f0 as f64 {
        return None;
    }
    Some((f0, f1 as usize))
}

pub(crate) fn merge_spans(mut v: Vec<ContactSpan>) -> Vec<ContactSpan> {
    v.sort_by(|a, b| a.point.cmp(&b.point).then(a.f0.cmp(&b.f0)));
    let mut out: Vec<ContactSpan> = Vec::new();
    for s in v {
        if let Some(l) = out.last_mut() {
            if l.point == s.point && (l.anchor - s.anchor).length() < 1e-7 && s.f0 <= l.f1 + 1 {
                l.f1 = l.f1.max(s.f1);
                continue;
            }
        }
        out.push(s);
    }
    out.sort_by(|a, b| a.f0.cmp(&b.f0).then(a.point.cmp(&b.point)));
    out
}

fn phase_frames(
    kind: PhaseKind,
    t0: f64,
    t1: f64,
    fps: f64,
    last: usize,
) -> Option<(usize, usize)> {
    let (f0, f1) = if kind == PhaseKind::Flight {
        (
            (t0 * fps + 1e-9).floor() as i64 + 1,
            (t1 * fps - 1e-9).ceil() as i64 - 1,
        )
    } else {
        (
            (t0 * fps - 1e-9).ceil() as i64,
            (t1 * fps - 1e-9).ceil() as i64 - 1,
        )
    };
    let f1 = f1.min(last as i64);
    if f1 < f0 {
        None
    } else {
        Some((f0.max(0) as usize, f1 as usize))
    }
}

/// Compile actions into a plan.
pub fn plan(
    world: &World,
    character: &Character,
    actions: &[Action],
    opts: &PlanOptions,
) -> Result<Plan> {
    if super::loco::handles(actions) {
        return super::loco::plan_with_gates(world, character, actions, opts).map(|(p, _)| p);
    }
    let c = context(world, character)?;
    let rig = &c.rig;
    let fps = opts
        .fps
        .unwrap_or(if world.fps > 0.0 { world.fps } else { 24.0 });
    if !(fps > 0.0 && fps.is_finite()) {
        return Err(WorldError::Invalid(format!("fps {fps} is not positive")));
    }
    let hz_req = opts.internal_hz.max(120.0);
    let variation = opts.variation.clamp(0.0, 1.0);
    let st0 = initial_state(&c)?;
    let mut planner = Planner {
        world,
        rig,
        stage: &c.stage,
        limits: c.limits,
        variation,
        seed: opts.seed,
        notes: Vec::new(),
        gait: None,
        footholds: 0,
        stream: 0,
    };
    let mut segs: Vec<Seg> = Vec::new();
    let mut st = st0;
    for (i, a) in actions.iter().enumerate() {
        st = planner.action(&st, a, &mut segs).map_err(|e| match e {
            WorldError::Invalid(m) => {
                WorldError::Invalid(format!("action {} ({}): {m}", i + 1, short(a)))
            }
            WorldError::Unsupported(m) => {
                WorldError::Unsupported(format!("action {} ({}): {m}", i + 1, short(a)))
            }
            WorldError::NotFound(m) => {
                WorldError::NotFound(format!("action {} ({}): {m}", i + 1, short(a)))
            }
            other => other,
        })?;
    }
    if segs.is_empty() {
        planner.action(&st, &Action::Wait { seconds: 0.5 }, &mut segs)?;
    }
    let mut t = 0.0;
    for s in segs.iter_mut() {
        s.t0 = t;
        t += s.dur;
    }
    let total = t;
    let seg_at = |t: f64| -> &Seg {
        let i = segs.partition_point(|s| s.t0 <= t + 1e-12);
        &segs[i.saturating_sub(1)]
    };

    // ---------------------------------------------------------------- internal samples
    // The internal rate is an integer multiple of the output rate, so the output clip is a
    // subsample of the internal track (one motion, two sampling rates).
    let m = ((hz_req / fps) - 1e-9).ceil().max(1.0) as usize;
    let hz = fps * m as f64;
    let dt = 1.0 / hz;
    let n_out = (total * fps + 1e-9).floor() as usize;
    let n_int = n_out * m;
    let mut evals: Vec<Eval> = (0..=n_int)
        .map(|k| seg_at(k as f64 * dt).eval(rig, k as f64 * dt))
        .collect();
    smooth_style(&mut evals, (STYLE_SIGMA * hz).round() as usize);
    let mut off = rest_offset(rig);
    let mut room = Vec::with_capacity(evals.len());
    for ev in &evals {
        room.push(probe(rig, ev, &mut off).2);
    }
    let is_com: Vec<bool> = evals
        .iter()
        .map(|e| matches!(e.root, RootGoal::Com(_)))
        .collect();
    let flight: Vec<bool> = evals.iter().map(|e| e.flight).collect();
    let sc = (G_EARTH / c.ground.g).sqrt();
    let w = ((0.02 * sc * hz).round() as usize).max(1);
    // Pelvis-drop smoothing time scale (Froude-scaled with gravity).
    let tau = DROP_TAU * sc;
    let mut drop = smooth_drops(&room, &is_com, &flight, w, hz, tau);

    // Draft: every sample solved from the continuous plan.
    let mut lean_fail = 0;
    let mut post = Vec::with_capacity(evals.len());
    let mut sols = Vec::with_capacity(evals.len());
    let mut plan_com = Vec::with_capacity(evals.len());
    let mut off = rest_offset(rig);
    for (k, ev) in evals.iter().enumerate() {
        let d = if is_com[k] && !flight[k] {
            Some(drop[k])
        } else {
            Some(0.0)
        };
        let r = realize(rig, ev, &mut off, d);
        if r.lean_fail {
            lean_fail += 1;
        }
        plan_com.push(match ev.root {
            RootGoal::Com(cm) => cm,
            RootGoal::Lean { .. } => r.s.com,
        });
        post.push(r.posture);
        sols.push(r.s);
    }
    let mut frames: Vec<PoseFrame> = sols.iter().map(|s| frame_of(rig, character, s)).collect();
    let sw: Vec<[Option<f64>; 2]> = evals
        .iter()
        .map(|e| [e.posture.feet[0].swing, e.posture.feet[1].swing])
        .collect();
    let mut runs = plan_swings(rig, &c.stage, &mut frames, &sw, &[]);
    let chains = [leg_chain(rig, 0), leg_chain(rig, 1)];
    let held_of = |runs: &[SwingRun]| {
        let mut held = vec![[false; 2]; evals.len()];
        for r in runs.iter().filter(|r| r.shape.is_some()) {
            for h in held.iter_mut().take(r.b + 1).skip(r.a) {
                h[r.side] = true;
            }
        }
        held
    };
    let mut held = held_of(&runs);

    // Whole-body pass: the realized (forward-kinematics) centre of mass is moved, sample by
    // sample, onto the path whose zero-moment point follows the plan's, given the measured
    // vertical acceleration and angular-momentum rate of the realized motion.
    let free: Vec<bool> = (0..evals.len()).map(|k| is_com[k] && !flight[k]).collect();
    let contact: Vec<bool> = flight.iter().map(|f| !f).collect();
    let zmp_t: Vec<V3> = evals
        .iter()
        .enumerate()
        .map(|(k, e)| {
            e.zmp
                .unwrap_or_else(|| V3::new(plan_com[k].x, plan_com[k].y, support_z(&e.posture)))
        })
        .collect();
    let mass: f64 = rig.sk.joints.iter().map(|j| j.mass.max(0.0)).sum();
    // Ground pelvis height: the planned centre-of-mass height at the standing offset (as in
    // `probe`), lowered by the smoothed reach drop.
    let z_off = rest_offset(rig).z;
    let z_base: Vec<f64> = plan_com.iter().map(|p| p.z - z_off).collect();
    let mut lowest = drop.clone();
    for it in 0..WHOLE_ITERS {
        if it == REPLAN_SWINGS || it + 1 == WHOLE_ITERS {
            // The stance legs have changed (pelvis placement, heel-off roll): choose the swing
            // shapes again on the brackets they now have (and verify clearance once more
            // before the last pass).
            runs = plan_swings(rig, &c.stage, &mut frames, &sw, &runs);
            held = held_of(&runs);
        }
        let worlds: Vec<Vec<Pose>> = frames.iter().map(|f| world_of(rig, f)).collect();
        let bk = body_kin(rig.sk, &worlds, dt);
        let acc_z: Vec<f64> = bk.acc.iter().map(|a| a.z).collect();
        let tgt = zmp_track(&ZmpIn {
            free: &free,
            contact: &contact,
            cur: &bk.com,
            plan: &plan_com,
            zmp: &zmp_t,
            acc_z: &acc_z,
            ldot: &bk.ldot,
            mass,
            g: c.ground.g,
            dt,
        });
        // Heel-off roll angles from the current hips, smoothed along each roll.
        let mut rolls: Vec<[Option<f64>; 2]> = (0..evals.len())
            .map(|k| {
                let mut r = [None, None];
                for (side, rs) in r.iter_mut().enumerate() {
                    if let Some(rl) = post[k].feet[side].roll {
                        let hip = sols[k].world[rig.legs[side].upper].translation;
                        *rs = Some(roll_angle(rig, side, hip, &rl));
                    }
                }
                r
            })
            .collect();
        smooth_rolls(&mut rolls, (ROLL_SIGMA * hz).round() as usize);
        let mut need = drop.clone();
        for k in 0..evals.len() {
            if !free[k] {
                continue;
            }
            for (foot, phi) in post[k].feet.iter_mut().zip(rolls[k]) {
                if let (Some(rl), Some(phi)) = (foot.roll, phi) {
                    foot.sole = pivot(rl.pivot, Quat::from_axis_angle(rl.axis, -phi), &rl.flat);
                }
            }
            let keep: Vec<(usize, Quat)> = (0..2)
                .filter(|&side| held[k][side])
                .flat_map(|side| chains[side].iter().map(|&j| (j, frames[k].rot[j])))
                .collect::<Vec<_>>();
            let (fit, target) = if evals[k].track_z {
                (Fit::Xyz, V3::new(tgt[k].x, tgt[k].y, plan_com[k].z))
            } else {
                (Fit::Xy(z_base[k] + drop[k]), tgt[k])
            };
            let s = place(rig, &mut post[k], target, fit, &keep);
            if !evals[k].track_z {
                if let Some(r) = pelvis_room(rig, &s, &post[k], EXT_CAP) {
                    need[k] = (drop[k] + r).min(0.0);
                }
                // A stance foot the leg cannot reach (the pelvis moved away from it) asks for
                // a lower pelvis by the miss, so the planted point stays put.
                let miss = s.foot_err[0].max(s.foot_err[1]);
                if miss > FOOT_TOL {
                    need[k] = need[k].min(drop[k] - 1.5 * miss);
                }
            }
            frames[k] = frame_of(rig, character, &s);
            sols[k] = s;
        }
        apply_swings(rig, &mut frames, &runs);
        // The required drop only deepens over the passes: a pelvis lowered to reach a foot
        // would otherwise rise again next pass (there is room once it is lowered) and the
        // passes would alternate between reaching and missing.
        for (n, l) in need.iter_mut().zip(&lowest) {
            *n = n.min(*l);
        }
        lowest.clone_from(&need);
        drop = smooth_drops(&need, &is_com, &flight, w, hz, tau);
    }
    // The last refit moved the swing legs after their samples were placed: place those
    // samples once more with the refit channels held.
    for k in 0..evals.len() {
        if !free[k] || !(held[k][0] || held[k][1]) {
            continue;
        }
        let keep: Vec<(usize, Quat)> = (0..2)
            .filter(|&side| held[k][side])
            .flat_map(|side| chains[side].iter().map(|&j| (j, frames[k].rot[j])))
            .collect::<Vec<_>>();
        let target = sols[k].com;
        let fit = if evals[k].track_z {
            Fit::Xyz
        } else {
            Fit::Xy(post[k].isch.z)
        };
        let s = place(rig, &mut post[k], target, fit, &keep);
        frames[k] = frame_of(rig, character, &s);
        sols[k] = s;
    }
    let swing_js = runs.iter().filter(|r| r.shape.is_some()).count();
    let swing_ik = runs.len() - swing_js;
    let max_drop = drop.iter().fold(0.0f64, |a, b| a.min(*b));
    for (s, fr) in sols.iter_mut().zip(&frames) {
        s.world = world_of(rig, fr);
        s.com = rig.sk.com(&s.world);
        s.rot.clone_from(&fr.rot);
    }
    let frames_int = frames;
    let frames_out: Vec<PoseFrame> = frames_int.iter().step_by(m).cloned().collect();
    let sols_out: Vec<Solved> = sols.iter().step_by(m).cloned().collect();
    let com_out: Vec<V3> = plan_com.iter().step_by(m).copied().collect();

    // ---------------------------------------------------------------- contacts, phases
    let to_w = |p: V3| c.ground.to_world(p);
    let mut derived_points = Vec::new();
    if rig.pelvis_contact.is_none() {
        derived_points.push(ContactPoint {
            joint: rig.hips,
            local: rig.isch_local,
            kind: ContactKind::Pelvis,
        });
    }
    let build_spans = |rate: f64| -> (Vec<ContactSpan>, Vec<ContactSpan>) {
        let mut main = Vec::new();
        let mut der = Vec::new();
        for s in &segs {
            for r in &s.spans {
                let Some((f0, f1)) = span_frames(s.t0 + r.t0, s.t0 + r.t1, rate) else {
                    continue;
                };
                let surface = r.body.map(|b| c.stage.body_name(b).to_string());
                let (point, derived) = match r.point {
                    SpanPoint::Rig(i) => (i, false),
                    SpanPoint::Pelvis => match rig.pelvis_contact {
                        Some(ci) => (ci, false),
                        None => (0, true),
                    },
                };
                let cs = ContactSpan {
                    point,
                    f0,
                    f1,
                    anchor: to_w(r.anchor),
                    surface,
                };
                if derived {
                    der.push(cs);
                } else {
                    main.push(cs);
                }
            }
        }
        (merge_spans(main), merge_spans(der))
    };
    let (contacts, derived_spans) = build_spans(fps);
    let (contacts_int, derived_int) = build_spans(hz);
    let build_phases = |rate: f64, last: usize| -> Vec<Phase> {
        let mut out: Vec<Phase> = Vec::new();
        for s in &segs {
            for (k, a, b) in &s.phases {
                if let Some((f0, f1)) = phase_frames(*k, s.t0 + a, s.t0 + b, rate, last) {
                    if let Some(l) = out.last_mut() {
                        if l.kind == *k && f0 <= l.f1 + 1 {
                            l.f1 = l.f1.max(f1);
                            continue;
                        }
                    }
                    out.push(Phase { kind: *k, f0, f1 });
                }
            }
        }
        out
    };
    let phases = build_phases(fps, n_out);
    let phases_int = build_phases(hz, n_int);

    // ---------------------------------------------------------------- outputs
    let to_wpose = |p: &Pose| c.ground.pose * *p;
    let capsules = capsules_of(rig, &c.ground, &sols_out);
    let mut findings = rom_findings(rig, character, world, &sols_out);

    // Self-check: planted points on their anchors (FK on the output clip).
    let mut worst_drift: f64 = 0.0;
    for sp in &contacts {
        let cp = &rig.sk.contacts[sp.point];
        for s in sols_out.iter().take(sp.f1.min(n_out) + 1).skip(sp.f0) {
            let wp = to_wpose(&s.world[cp.joint]).transform_point(cp.local);
            worst_drift = worst_drift.max((wp - sp.anchor).length());
        }
    }
    if worst_drift > 1e-3 {
        findings.push(Finding {
            code: "MOTION_CONTACT_DRIFT".into(),
            severity: Severity::Warn,
            subject: character.name.clone(),
            frames: None,
            value: worst_drift,
            limit: 1e-3,
            unit: "m",
            message: format!(
                "a planted point moves {:.1} mm from its anchor",
                worst_drift * 1e3
            ),
            fix: Some("shorten steps or move the target closer".into()),
            how: Provenance::Exact,
        });
    }
    let max_foot_err = sols_out
        .iter()
        .map(|s| s.foot_err[0].max(s.foot_err[1]))
        .fold(0.0, f64::max);

    // Reach holds.
    let mut reach_holds = Vec::new();
    for s in &segs {
        if let Some((hand, tp, a, b)) = s.reach {
            if let Some((f0, f1)) = span_frames(s.t0 + a, s.t0 + b, fps) {
                let mut res: f64 = 0.0;
                for s in sols_out.iter().take(f1.min(n_out) + 1).skip(f0) {
                    res = res.max((hand_point(rig, s, hand) - tp).length());
                }
                planner.notes.push(format!(
                    "REACH residual {:.1} mm over frames {}-{}",
                    res * 1e3,
                    f0,
                    f1
                ));
                reach_holds.push((hand, to_w(tp), f0, f1));
            }
        }
    }

    let mut notes = vec![format!(
        "PLAN {} frames @ {} fps ({:.2} s), internal {} Hz, seed {}, variation {:.2}, g={:.3} m/s2",
        n_out + 1,
        fps,
        total,
        hz,
        opts.seed,
        variation,
        c.ground.g
    )];
    notes.extend(planner.notes);
    notes.push(format!(
        "CONTACTS {} spans; output = every {m}th internal sample; max foot IK error {:.2} mm; max planted drift {:.2} mm",
        contacts.len() + derived_spans.len(),
        max_foot_err * 1e3,
        worst_drift * 1e3
    ));
    notes.push(format!("SWING {swing_js} joint-space swings, {swing_ik} kept as inverse-kinematics swings (smoother, or no joint-space shape clears)"));
    notes.push(format!(
        "PELVIS lowered up to {:.1} cm for leg reach (stance legs <= 99% extended)",
        -max_drop * 100.0
    ));
    if lean_fail > 0 {
        notes.push(format!(
            "WARN trunk-lean solve hit its 60 deg bound on {lean_fail} frames"
        ));
    }
    if derived_points.is_empty() {
        notes.push("PELVIS contact uses the rig's own pelvis contact point".into());
    } else {
        notes.push("PELVIS contact is a derived ischial point (Plan::derived_points)".into());
    }
    let clip = MotionClip {
        character: character.name.clone(),
        fps,
        frame_start: world.frame_start,
        frames: frames_out,
        contacts,
        phases,
        props: None,
        seed: opts.seed,
    };
    let internal = MotionClip {
        character: character.name.clone(),
        fps: hz,
        frame_start: 0,
        frames: frames_int,
        contacts: contacts_int,
        phases: phases_int,
        props: None,
        seed: opts.seed,
    };
    Ok(Plan {
        clip,
        internal,
        notes,
        findings,
        capsules,
        derived_points,
        derived_spans,
        derived_spans_internal: derived_int,
        gait: planner.gait,
        com_plan: com_out.iter().map(|p| to_w(*p)).collect(),
        footholds: planner.footholds,
        duration: total,
        reach_holds,
        solution: PlanSolution::default(),
    })
}

/// Capsule proxies of every joint with a radius, per output frame (world coordinates).
pub(crate) fn capsules_of(rig: &Rig, ground: &Ground, sols: &[Solved]) -> Vec<Vec<CapsuleProxy>> {
    let to_wpose = |p: &Pose| ground.pose * *p;
    let mut capsules = Vec::with_capacity(sols.len());
    for s in sols {
        let mut v = Vec::new();
        for (j, jt) in rig.sk.joints.iter().enumerate() {
            if jt.radius > 0.0 {
                let wp = to_wpose(&s.world[j]);
                v.push(CapsuleProxy {
                    joint: j,
                    a: wp.translation,
                    b: wp.transform_point(V3::new(0.0, jt.length, 0.0)),
                    radius: jt.radius,
                });
            }
        }
        capsules.push(v);
    }
    capsules
}

/// Joint-range findings (`M9_ROM`) over the output frames.
pub(crate) fn rom_findings(
    rig: &Rig,
    character: &Character,
    world: &World,
    sols_out: &[Solved],
) -> Vec<Finding> {
    let ra = rest_ankle(rig);
    let mut findings = Vec::new();
    let side_name = |s: usize| match s {
        0 => "left_",
        1 => "right_",
        _ => "",
    };
    let mut worst: std::collections::BTreeMap<(usize, usize), (f64, usize, usize, usize)> =
        Default::default();
    for (f, s) in sols_out.iter().enumerate() {
        for (m, side, v) in measure(rig, &s.world, &ra) {
            if v > ROM[m].1 {
                let e = worst.entry((m, side)).or_insert((v, f, f, f));
                if v > e.0 {
                    e.0 = v;
                    e.3 = f;
                }
                e.1 = e.1.min(f);
                e.2 = e.2.max(f);
            }
        }
    }
    for ((m, side), (v, f0, f1, _fw)) in worst {
        let (name, warn, fail) = ROM[m];
        let sev = if v > fail {
            Severity::Fail
        } else {
            Severity::Warn
        };
        findings.push(Finding {
            code: "M9_ROM".into(),
            severity: sev,
            subject: format!("{}/{}{}", character.name, side_name(side), name),
            frames: Some((world.frame_start + f0 as i32, world.frame_start + f1 as i32)),
            value: v,
            limit: if sev == Severity::Fail { fail } else { warn },
            unit: "deg",
            message: format!(
                "{}{} reaches {:.0} deg (warn {:.0}, fail {:.0})",
                side_name(side),
                name,
                v,
                warn,
                fail
            ),
            fix: None,
            how: Provenance::Estimated {
                reason: "ROM_TABLE".into(),
            },
        });
    }
    findings
}

fn short(a: &Action) -> &'static str {
    match a {
        Action::Walk { .. } => "walk",
        Action::Turn { .. } => "turn",
        Action::Stand => "stand",
        Action::Wait { .. } => "wait",
        Action::Sit { .. } => "sit",
        Action::Reach { .. } => "reach",
        Action::Jump { .. } => "jump",
        Action::LookAt { .. } => "look",
    }
}

/// `n` seeded plans (seed stream of `opts.seed`; candidate 0 uses `opts.seed` itself). With
/// `variation == 0` a default of 0.5 is used so candidates differ.
pub fn candidates(
    world: &World,
    character: &Character,
    actions: &[Action],
    opts: &PlanOptions,
    n: usize,
) -> Result<Vec<Plan>> {
    let var = if opts.variation > 0.0 {
        opts.variation
    } else {
        0.5
    };
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let seed = if i == 0 {
            opts.seed
        } else {
            Rng::stream(opts.seed, i as u64).next_u64()
        };
        let o = PlanOptions {
            seed,
            variation: var,
            ..opts.clone()
        };
        out.push(plan(world, character, actions, &o)?);
    }
    Ok(out)
}

/// Plan the seeded candidates of [`candidates`] (`n ≥ 1`) one at a time and keep the one whose
/// output clip and internal track lint (default [`LintOptions`]) with the fewest `Fail`
/// findings, then the fewest `Warn`s; ties keep the earlier candidate. Stops at the first
/// candidate with neither. Returns that plan and the lint report of its output clip.
pub fn best_of(
    world: &World,
    character: &Character,
    actions: &[Action],
    opts: &PlanOptions,
    n: usize,
) -> Result<(Plan, Report)> {
    let var = if opts.variation > 0.0 {
        opts.variation
    } else {
        0.5
    };
    let lo = LintOptions::default();
    let count = |r: &Report, sev: Severity| r.findings.iter().filter(|f| f.severity == sev).count();
    let mut best: Option<((usize, usize), Plan, Report)> = None;
    for i in 0..n.max(1) {
        let seed = if i == 0 {
            opts.seed
        } else {
            Rng::stream(opts.seed, i as u64).next_u64()
        };
        let o = PlanOptions {
            seed,
            variation: var,
            ..opts.clone()
        };
        let p = plan(world, character, actions, &o)?;
        let out = lint_clip(world, character, &p.clip, &lo);
        let int = lint_clip(world, character, &p.internal, &lo);
        let score = (
            count(&out, Severity::Fail) + count(&int, Severity::Fail),
            count(&out, Severity::Warn) + count(&int, Severity::Warn),
        );
        if best.as_ref().is_none_or(|b| score < b.0) {
            best = Some((score, p, out));
        }
        if score == (0, 0) {
            break;
        }
    }
    match best {
        Some((_, p, r)) => Ok((p, r)),
        None => Err(WorldError::Invalid("best_of: no candidate".into())),
    }
}

/// Can the character's hand reach a world point? Tries the nearer-side hand from where the
/// character stands (with up to 60° lean), then after stepping.
pub fn can_reach(world: &World, character: &Character, point: V3) -> Result<ReachAnswer> {
    let c = context(world, character)?;
    let rig = &c.rig;
    let st = initial_state(&c)?;
    let tp = c.ground.to_ground(point);
    let fc = feet_center(rig, &st.feet);
    let l = V3::new(-st.yaw.sin(), st.yaw.cos(), 0.0);
    let hand = if (tp - fc).dot(l) >= 0.0 { 0 } else { 1 };
    let (lean, err) = reach_lean(rig, &st, hand, tp);
    if err <= 0.004 {
        let sh = c
            .ground
            .to_world(rig.rest_al[rig.arms[hand].upper].translation);
        return Ok(ReachAnswer::Reachable {
            hand,
            distance: (point - sh).length(),
            lean,
        });
    }
    let mut planner = Planner {
        world,
        rig,
        stage: &c.stage,
        limits: c.limits,
        variation: 0.0,
        seed: 0,
        notes: Vec::new(),
        gait: None,
        footholds: 0,
        stream: 0,
    };
    match planner.reach_stance(&st, hand, tp)? {
        Some((path, _, lean)) => {
            let walk = path
                .windows(2)
                .map(|w| ((w[1].x - w[0].x).powi(2) + (w[1].y - w[0].y).powi(2)).sqrt())
                .sum();
            let end = path.last().copied().unwrap_or(fc);
            Ok(ReachAnswer::AfterStepping {
                hand,
                stand_at: c.ground.to_world(end),
                walk,
                lean,
            })
        }
        None => Ok(ReachAnswer::Unreachable { residual: err }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drops_are_never_less_than_required() {
        let n = 400;
        let room: Vec<f64> = (0..n)
            .map(|i| -0.03 * ((i as f64 * 0.07).sin().max(0.0)).powi(3))
            .collect();
        let is_com = vec![true; n];
        let fl = vec![false; n];
        let d = smooth_drops(&room, &is_com, &fl, 3, 120.0, 0.12);
        for i in 0..n {
            assert!(d[i] <= room[i] + 1e-15, "{i}: {} > {}", d[i], room[i]);
        }
    }

    #[test]
    fn drops_have_bounded_vertical_acceleration() {
        // Periodic pits (a walk's double-support phases) of different depths.
        let hz = 120.0;
        let n = 720;
        let room: Vec<f64> = (0..n)
            .map(|i| {
                let t = i as f64 / hz;
                let ph = (t / 0.54).fract();
                let depth = 0.03 + 0.04 * ((t * 0.9).sin().abs());
                // Rounded pits (the reach room's shape around double support).
                let x = (ph - 0.5) / 0.15;
                if x.abs() < 1.0 {
                    -depth * (0.5 + 0.5 * (std::f64::consts::PI * x).cos())
                } else {
                    0.0
                }
            })
            .collect();
        let acc = 0.3 * 9.81;
        let d = smooth_drops(&room, &vec![true; n], &vec![false; n], 2, hz, DROP_TAU);
        let mut worst: f64 = 0.0;
        for i in 1..n - 1 {
            assert!(d[i] <= room[i] + 1e-15);
            worst = worst.max(((d[i + 1] - 2.0 * d[i] + d[i - 1]) * hz * hz).abs());
        }
        let wi = (1..n - 1)
            .max_by(|&a, &b| {
                let f = |i: usize| ((d[i + 1] - 2.0 * d[i] + d[i - 1]) * hz * hz).abs();
                f(a).total_cmp(&f(b))
            })
            .unwrap_or(1);
        assert!(
            worst <= acc * 1.001,
            "|d''| = {worst} > {acc} at {wi}: {:?}",
            &d[wi.saturating_sub(6)..(wi + 6).min(n)]
        );
    }
}
