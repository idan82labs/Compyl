//! Locomotion core: walking, turning and standing as one whole-clip continuous solve.
//!
//! Plans whose actions are all `walk`, `turn`, `stand`, `wait` or `look` are compiled here;
//! every other action list goes through the segment compiler in [`super::plan`].
//!
//! Architecture (each stage is checked numerically before the next one consumes it, see
//! [`Gates`]):
//!
//! 1. **Contact schedule** ([`sched`]): footholds from the walk grid and footstep planner
//!    (snapped to real geometry, ≥ 85 % sole support), a global timeline, and per-foot
//!    trajectories that are C² over the whole clip (stance flat, heel-off roll about the toes
//!    joint, minimum-jerk swing starting and ending at rest).
//! 2. **Pelvis height** (one QP over the clip): as close to a comfortable standing height as
//!    the stance legs allow (hip–ankle distance ≤ [`EXT_STANCE`] of the leg), with
//!    `|z̈| ≤ 0.3 g` so the vertical ground reaction stays near body weight.
//! 3. **Centre of mass** (one QP over the clip, the batch form of ZMP preview control:
//!    Kajita et al. 2003; Wieber 2006): horizontal COM as a quintic B-spline minimising jerk
//!    and the distance of the ZMP to a reference, with the ZMP of the linear inverted pendulum
//!    — corrected by the multibody ZMP error of the previous pass, Kajita's two-stage scheme —
//!    constrained inside the support polygon shrunk by a margin at every sample.
//! 4. **Whole body**: the pelvis is placed per sample so the whole-body COM of all segments
//!    equals the planned COM (secant iteration); the legs are two-bone IK on the foot
//!    trajectories with a fixed knee branch; arms counter-swing to the legs.
//! 5. **Sampling**: the output frames are a subsample of the internal track; the gates are
//!    re-measured on the frames themselves.
//!
//! Gravity enters through the LIPM (`g`), the pelvis acceleration bound (`0.3 g`) and Froude
//! time scaling of every duration (`sqrt(g_E / g)`), so a lunar walk is slower in cadence and
//! longer in stance because the world says so.

pub(crate) mod num;
pub(crate) mod sched;

use crate::math::{Pose, G_EARTH, V3};
use crate::rng::Rng;
use crate::skeleton::{Character, ContactSpan, MotionClip, Phase, PhaseKind, PoseFrame};
use crate::types::World;
use crate::{Result, WorldError};

use super::actions::{Action, Planner, Target};
use super::body::{Rig, LEFT, RIGHT};
use super::com::minjerk;
use super::footsteps::{feet_center, shuffle, walk_steps, StepPlan};
use super::gait::{gait_for, GaitParams, Speed};
use super::ik::{hips_pose, solve_com, FootGoal, HandGoal, Posture, Solved};
use super::nav::body_index;
use super::plan::{
    capsules_of, context, frame_of, initial_state, merge_spans, rom_findings, span_frames, Ctx,
    LoadedContact, Plan, PlanOptions, PlanSolution,
};
use super::seg::{mean_yaw, sole_yaw, wrap, State};
use num::{hull, poly_signed, shrink, Admm, Basis, Con, Set, DEG};
use sched::{swing_apex, Feet, Piece, Stance, Swing};

/// Stance legs are kept at most this fraction of their length (hip–ankle), so the knee
/// never locks or pops (≈ 16° knee flexion for equal thigh and shank).
pub const EXT_STANCE: f64 = 0.99;
/// Preferred stance extension when the height is free (quiet standing, mid-stance).
pub const EXT_PREF: f64 = 0.985;
/// Pelvis vertical acceleration bound, fraction of g.
pub const ACC_Z: f64 = 0.30;
/// Minimum toe clearance of a level-walking swing, m (per 1.75 m of stature): adults clear
/// the floor by 1.29 ± 0.45 cm at mid-swing (Winter 1992).
const WALK_MTC: f64 = 0.015;
/// Time over which a change of walking style (arm swing amplitude, pelvis rotation, step length)
/// is blended, s at g = 9.81 (scaled by √(9.81/g)).
const STYLE_BLEND: f64 = 0.5;
/// ZMP margin inside the support polygon the COM plan aims for, m (per 1.75 m of stature).
pub const ZMP_MARGIN: f64 = 0.02;
/// Largest heel-off roll angle (foot pitch at toe-off), rad. Normal walking reaches 50–60°
/// of foot-to-floor pitch at toe-off with the MTP joint extended about as much (Perry &
/// Burnfield 2010, ch. 4–5); the gait's own toe-off angle is used up to this cap.
pub const ROLL_MAX: f64 = 0.75;
/// Toe-rocker angle at toe-off, rad: in pre-swing the foot also pivots about the toe tip, so
/// the total foot pitch at toe-off is about `ROLL_MAX + TIP_MAX` ≈ 60° (Perry & Burnfield
/// 2010, ch. 4: forefoot and toe rockers).
pub const TIP_MAX: f64 = 0.30;
/// Heel rise starts at this fraction of the contralateral swing (terminal stance begins at
/// 31 % of the gait cycle, about half-way through single support; Perry & Burnfield 2010).
pub const HEEL_RISE: f64 = 0.5;

/// Most COM-plan / whole-body passes (two-stage preview iterations).
pub const MAX_PASSES: usize = 12;
/// The passes stop when the multibody ZMP correction changes by less than this, m (per 1.75 m
/// of stature).
pub const MB_TOL: f64 = 0.003;

/// Swing phase from which the swing leg's reach bounds the pelvis height.
pub const LATE_SWING: f64 = 0.6;
/// Swing-leg reach: hip–ankle distance is kept below this fraction of the leg (soft minimum
/// with a band of [`SWING_BAND`]), so the swing knee stays flexed and the knee never passes
/// the straight-leg singularity mid-swing (swing knee flexion peaks at 60–70° in normal
/// walking; Perry & Burnfield 2010, ch. 4).
pub const SWING_EXT: f64 = 0.965;
pub const SWING_BAND: f64 = 0.012;

/// Does the locomotion core handle this action list?
pub(crate) fn handles(actions: &[Action]) -> bool {
    !actions.is_empty()
        && actions.iter().all(|a| {
            matches!(
                a,
                Action::Walk { .. }
                    | Action::Turn { .. }
                    | Action::Stand
                    | Action::Wait { .. }
                    | Action::LookAt { .. }
            )
        })
}

/// Stage-gate measurements of one plan (all from the planner's own model).
#[derive(Clone, Debug, Default)]
pub struct Gates {
    /// Footholds and the worst sole support among them (fraction).
    pub footholds: usize,
    pub min_support: f64,
    /// Smallest signed ZMP margin of the plan (LIPM + multibody correction) at 1 kHz, m.
    pub zmp_margin_1khz: f64,
    /// Largest horizontal / vertical COM acceleration of the plan at 1 kHz, m/s².
    pub com_acc_h: f64,
    pub com_acc_v: f64,
    /// Largest friction coefficient the planned COM motion needs, |c̈_h| / (g + c̈_z), at 1 kHz
    /// (whole body; human walking uses about 0.2, Chang et al. 2003).
    pub mu_required: f64,
    /// Largest drift of a planted contact point from its anchor over the internal track, m.
    pub planted_drift: f64,
    /// Largest jump of the foot velocity (sole origin and toe tip) across lift-off or touchdown,
    /// m/s: the swing must take over the stance motion continuously.
    pub swing_end_jump: f64,
    /// Largest |model COM − planned COM| (horizontal), m.
    pub com_track: f64,
    /// Largest stance-foot IK miss, m.
    pub foot_miss: f64,
    /// Largest stance-leg extension (hip–ankle over leg length).
    pub max_ext: f64,
    /// Multibody ZMP margin at 1 kHz: the planned COM with the multibody correction measured
    /// on the final whole-body pass (point-mass segments, own masses, smoothed), m.
    pub zmp_margin_mb: f64,
    /// Diagnostic only: the same from raw central differences at the internal rate (noise
    /// dominated, see the control study) and at the output rate, m.
    pub zmp_margin_mb_raw: f64,
    pub zmp_margin_out: f64,
    /// Largest change of the multibody correction on the last pass, m, and passes run.
    pub mb_residual: f64,
    pub passes: usize,
    /// Peak vertical ground reaction over the output frames, body weights.
    pub grf_peak_out: f64,
    /// Smallest vertical ground reaction over the output frames, body weights.
    pub grf_min_out: f64,
    /// Largest joint angular velocity over the output frames, rad/s, and its joint.
    pub joint_w_out: f64,
    pub joint_w_name: String,
    /// Largest pelvis velocity change per output frame (normalised to 30 fps), m/s.
    pub pelvis_dv_out: f64,
    /// Interior-point iterations of the last COM solve and its constraint residual, m.
    pub qp_iters: usize,
    pub qp_viol: f64,
    /// Pelvis vertical excursion over walking (max − min of the ischial height on flat
    /// ground, m) — the human range is 2–5 cm.
    pub pelvis_excursion: f64,
}

/// One block of the timeline.
#[derive(Clone, Debug)]
enum Block {
    Steps {
        steps: Vec<StepPlan>,
        walk: bool,
        look: Option<V3>,
        gait: GaitParams,
    },
    Hold {
        secs: f64,
        look: Option<V3>,
    },
}

/// Footsteps of every action, chained through the state.
fn blocks(pl: &mut Planner, st0: &State, actions: &[Action]) -> Result<Vec<Block>> {
    let rig = pl.rig;
    let mut out = Vec::new();
    let mut st = st0.clone();
    let sc = (G_EARTH / pl.stage.ground.g).sqrt();
    for (i, a) in actions.iter().enumerate() {
        let wrap_err = |e: WorldError| match e {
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
        };
        let push_steps = |st: &mut State,
                          out: &mut Vec<Block>,
                          steps: Vec<StepPlan>,
                          walk: bool,
                          gait: GaitParams| {
            for s in &steps {
                st.feet[s.side] = s.sole;
                st.bodies[s.side] = s.body;
            }
            st.yaw = mean_yaw(sole_yaw(&st.feet[0]), sole_yaw(&st.feet[1]));
            if !steps.is_empty() {
                out.push(Block::Steps {
                    steps,
                    walk,
                    look: st.look,
                    gait,
                });
            }
        };
        match a {
            Action::Walk { to, speed } => {
                let goal = pl.point(to).map_err(wrap_err)?;
                let body = match to {
                    Target::Body(n) => body_index(pl.world, n),
                    Target::Point(_) => None,
                };
                let path = pl.path_to(&st, goal, body).map_err(wrap_err)?;
                let end = path.last().copied().unwrap_or(goal);
                let final_yaw = body.map(|_| (goal.y - end.y).atan2(goal.x - end.x));
                let gp = pl.gait(*speed).map_err(wrap_err)?;
                let stream = pl.next_stream();
                let mut rng = Rng::stream(pl.seed, stream);
                let noise = if pl.variation > 0.0 {
                    Some((&mut rng, pl.variation))
                } else {
                    None
                };
                let ws = walk_steps(
                    rig,
                    pl.stage,
                    &st,
                    &path,
                    final_yaw,
                    &gp,
                    pl.limits.step_max,
                    noise,
                )
                .map_err(wrap_err)?;
                pl.notes.extend(ws.notes);
                pl.footholds += ws.steps.len();
                push_steps(&mut st, &mut out, ws.steps, true, gp);
            }
            Action::Turn { to, angle } => {
                let target = match (to, angle) {
                    (_, Some(a)) => st.yaw + a,
                    (Some(t), None) => {
                        let p = pl.point(t).map_err(wrap_err)?;
                        let c = feet_center(rig, &st.feet);
                        (p.y - c.y).atan2(p.x - c.x)
                    }
                    (None, None) => st.yaw,
                };
                let total = match angle {
                    Some(a) => *a,
                    None => wrap(target - st.yaw),
                };
                let n = ((total.abs() / std::f64::consts::PI - 1e-9).ceil() as usize).max(1);
                let gp = gait_for(pl.stage.ground.g, rig.leg_len, rig.height, Speed::Auto);
                let width = gp.step_width.max(0.6 * rig.hip_width);
                for k in 0..n {
                    let y = st.yaw + total / n as f64;
                    let _ = k;
                    let c = feet_center(rig, &st.feet);
                    let steps = shuffle(
                        rig,
                        pl.stage,
                        &st.feet,
                        (c.x, c.y),
                        y,
                        width,
                        pl.stage.ground.g,
                        None,
                        pl.limits.step_max,
                    )
                    .map_err(wrap_err)?;
                    pl.footholds += steps.len();
                    push_steps(&mut st, &mut out, steps, false, gp.clone());
                }
            }
            Action::Stand => out.push(Block::Hold {
                secs: 0.6 * sc,
                look: st.look,
            }),
            Action::Wait { seconds } => out.push(Block::Hold {
                secs: seconds.max(0.05),
                look: st.look,
            }),
            Action::LookAt { target } => {
                st.look = match target {
                    Some(t) => Some(pl.point(t).map_err(wrap_err)?),
                    None => None,
                };
                out.push(Block::Hold {
                    secs: 0.6,
                    look: st.look,
                });
            }
            other => {
                return Err(WorldError::Unsupported(format!(
                    "action {} ({}): not a locomotion action",
                    i + 1,
                    short(other)
                )))
            }
        }
    }
    Ok(out)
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

/// The global timeline: feet pieces, phases (kind, t0, t1), look targets, total duration.
struct Timeline {
    feet: Feet,
    phases: Vec<(PhaseKind, f64, f64)>,
    looks: Vec<(f64, f64, Option<V3>)>,
    dur: f64,
    /// Walking style per interval: (t0, t1, arm swing amplitude rad, pelvis rotation rad,
    /// half step m).
    style: Vec<(f64, f64, f64, f64, f64)>,
    gait: Option<GaitParams>,
    min_support: f64,
}

#[expect(
    clippy::too_many_lines,
    reason = "one pass over the action blocks that keeps the per-foot state in scope"
)]
fn timeline(c: &Ctx, st0: &State, blocks: &[Block], rng: &mut Rng, var: f64) -> Timeline {
    let rig = &c.rig;
    let sc = (G_EARTH / c.ground.g).sqrt();
    let lead = 0.55 * sc;
    let settle_end = 0.8 * sc;
    let settle_mid = 0.35 * sc;
    let mut t = 0.0;
    // Per foot: current sole, stance start, body, heel rocker of that stance.
    #[expect(clippy::type_complexity, reason = "local per-foot state tuple")]
    let mut cur: [(Pose, f64, Option<usize>, Option<(f64, f64)>); 2] = [
        (st0.feet[0], 0.0, st0.bodies[0], None),
        (st0.feet[1], 0.0, st0.bodies[1], None),
    ];
    let mut pieces: [Vec<Piece>; 2] = [Vec::new(), Vec::new()];
    let mut phases = Vec::new();
    let mut looks = Vec::new();
    let mut style = Vec::new();
    let mut gait = None;
    let roll_ok =
        |side: usize| rig.feet[side].toe_on_toes.is_some() && rig.legs[side].toes.is_some();
    let nb = blocks.len();
    for (bi, b) in blocks.iter().enumerate() {
        let last = bi + 1 == nb;
        match b {
            Block::Hold { secs, look } => {
                looks.push((t, t + secs, *look));
                phases.push((PhaseKind::Stand, t, t + secs));
                t += secs;
            }
            Block::Steps {
                steps,
                walk,
                look,
                gait: gp,
            } => {
                let t_start = t;
                let n = steps.len();
                let mut t_lo = vec![0.0; n];
                let mut t_td = vec![0.0; n];
                let mut dsd = vec![0.0; n];
                for k in 0..n {
                    dsd[k] = if k + 1 < n {
                        steps[k + 1].period * steps[k + 1].ds
                    } else {
                        steps[k].period * steps[k].ds
                    };
                }
                for k in 0..n {
                    if k == 0 {
                        t_lo[0] = t + lead;
                        t_td[0] = t_lo[0] + steps[0].period * (1.0 - steps[0].ds);
                    } else {
                        t_lo[k] = t_td[k - 1] + dsd[k - 1];
                        t_td[k] = t_td[k - 1] + steps[k].period;
                    }
                }
                let settle = if last { settle_end } else { settle_mid };
                let t_end = t_td[n - 1] + dsd[n - 1] + settle;
                // Style noise per block (seeded): arm-swing amplitude and roll angle ±10 %.
                let jit = |r: &mut Rng| 1.0 + 0.1 * var * (2.0 * r.uniform() - 1.0);
                let arm = if *walk { gp.arm_swing * jit(rng) } else { 0.0 };
                let roll_scale = jit(rng);
                for k in 0..n {
                    let st = &steps[k];
                    let side = st.side;
                    let (sole, a, body, heel_on) = cur[side];
                    let a_flat = heel_on.map_or(a, |h| h.0);
                    // Heel-off: during the double support before lift-off and the end of the
                    // preceding single support.
                    let ang = if *walk && roll_ok(side) {
                        let full = st.to.min(ROLL_MAX) * roll_scale;
                        if k == 0 {
                            0.5 * full
                        } else {
                            full
                        }
                    } else {
                        0.0
                    };
                    let dur = if k == 0 {
                        0.5 * lead
                    } else {
                        dsd[k - 1] + HEEL_RISE * (t_td[k - 1] - t_lo[k - 1])
                    };
                    let th0 = (t_lo[k] - dur).max(a_flat + 0.05 * sc);
                    let room = th0 < t_lo[k] - 0.02;
                    let heel_off = (ang > 1e-3 && room).then_some((th0, ang));
                    // Without a heel-off (turning or shuffling steps) the knee still flexes
                    // over the same window before lift-off.
                    let pre_lift = (heel_off.is_none() && room).then_some(th0);
                    let ang = heel_off.map_or(0.0, |h| h.1);
                    // Toe rocker in pre-swing, once the other foot is loaded: it starts after a
                    // third of the double support, so the support polygon never loses the toe pad
                    // before it has gained the other foot (the ZMP is continuous).
                    let tip_off = heel_off.and_then(|(th0, _)| {
                        let t0 = if k == 0 {
                            t_lo[0] - 0.2 * lead
                        } else {
                            t_lo[k] - 0.67 * dsd[k - 1]
                        }
                        .max(th0);
                        let ph = TIP_MAX * roll_scale * ang / (ROLL_MAX * roll_scale).max(1e-9);
                        (t0 < t_lo[k] - 0.02 && ph > 1e-3).then_some((t0, ph))
                    });
                    let tip0 = tip_off.map_or(0.0, |h| h.1);
                    pieces[side].push(Piece::Stance(Stance {
                        t0: a,
                        t1: t_lo[k],
                        sole,
                        body,
                        heel_off,
                        tip_off,
                        heel_on,
                        pre_lift,
                    }));
                    let land = if *walk && st.hs > 0.0 { st.hs } else { 0.0 };
                    let mut sw = Swing {
                        t0: t_lo[k],
                        t1: t_td[k],
                        from: sole,
                        roll0: ang,
                        tip0,
                        to: st.sole,
                        land,
                        apex: 0.0,
                        w0: 0.0,
                        v0: V3::ZERO,
                    };
                    sw.set_release(rig, side, tip_off.map(|h| h.0));
                    // Level walking: minimum toe clearance as measured in adults (≈ 1.3 cm,
                    // Winter 1992); stairs keep the step plan's larger margin.
                    // A short (adjusting) step lifts the whole foot clear of the floor instead.
                    let travel = (st.sole.translation - sole.translation).truncate().length();
                    let clear = if *walk
                        && st.clearance <= 0.05 * rig.scale() + 1e-9
                        && travel >= 0.3 * rig.leg_len
                    {
                        WALK_MTC * rig.scale()
                    } else {
                        st.clearance
                    };
                    sw.apex = swing_apex(rig, &c.stage, side, &sw, clear);
                    pieces[side].push(Piece::Swing(sw));
                    // Foot flat at 70 % of the double support after touchdown (≈ 7 % of the
                    // gait cycle; Perry & Burnfield 2010, loading response).
                    let heel_on = (land > 0.0).then_some((t_td[k] + 0.7 * dsd[k], land));
                    cur[side] = (st.sole, t_td[k], st.body, heel_on);
                }
                phases.push((
                    if *walk {
                        PhaseKind::Walk
                    } else {
                        PhaseKind::Transition
                    },
                    t_start,
                    t_end,
                ));
                looks.push((t_start, t_end, *look));
                if *walk {
                    let hs = 0.5 * gp.step_length;
                    style.push((
                        t_start,
                        t_end,
                        arm,
                        5f64.to_radians() * (gp.speed / 1.35).min(1.0),
                        hs,
                    ));
                    gait = Some(gp.clone());
                }
                t = t_end;
            }
        }
    }
    let dur = t.max(0.2);
    for side in 0..2 {
        let (sole, a, body, heel_on) = cur[side];
        pieces[side].push(Piece::Stance(Stance {
            t0: a,
            t1: dur,
            sole,
            body,
            heel_off: None,
            tip_off: None,
            heel_on,
            pre_lift: None,
        }));
    }
    Timeline {
        feet: Feet { pieces },
        phases,
        looks,
        dur,
        style,
        gait,
        min_support: 1.0,
    }
}

/// Per-sample quantities of the schedule.
struct Sample {
    t: f64,
    feet: [sched::FootAt; 2],
    /// Support polygon (ground xy hull of the loaded points) and its plane height.
    poly: Vec<(f64, f64)>,
    zs: f64,
    /// Mean height of the stance soles (flat), for the preferred pelvis height.
    zfeet: f64,
}

fn sample(rig: &Rig, feet: &Feet, t: f64) -> Sample {
    let fa = [feet.at(rig, LEFT, t), feet.at(rig, RIGHT, t)];
    let pts = feet.loaded(rig, t);
    let zs = pts.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let poly = hull(pts.iter().map(|p| (p.x, p.y)).collect());
    let st: Vec<f64> = (0..2)
        .filter(|&s| fa[s].stance)
        .map(|s| match &feet.pieces[s][feet_piece(feet, s, t)] {
            Piece::Stance(x) => x.sole.translation.z,
            Piece::Swing(_) => fa[s].sole.translation.z,
        })
        .collect();
    let zfeet = if st.is_empty() {
        0.5 * (fa[0].sole.translation.z + fa[1].sole.translation.z)
    } else {
        st.iter().sum::<f64>() / st.len() as f64
    };
    Sample {
        t,
        feet: fa,
        poly,
        zs: if zs.is_finite() { zs } else { zfeet },
        zfeet,
    }
}

fn feet_piece(feet: &Feet, side: usize, t: f64) -> usize {
    let p = &feet.pieces[side];
    p.partition_point(|x| x.t1() < t).min(p.len() - 1)
}

/// The posture of one sample before the pelvis is placed.
fn posture_at(
    s: &Sample,
    yaw: f64,
    pelvis_yaw: f64,
    swing: [f64; 2],
    look: Option<V3>,
    isch: V3,
) -> Posture {
    let fg = |f: &sched::FootAt| FootGoal {
        sole: f.sole,
        stance: f.stance,
        swing: f.swing,
        toes: f.toes.map(|q| (q, None)),
        toes_w: f.toes_w,
        roll: None,
    };
    Posture {
        isch,
        yaw,
        pelvis_yaw,
        lean: 0.0,
        side: 0.0,
        feet: [fg(&s.feet[0]), fg(&s.feet[1])],
        hands: [
            HandGoal {
                swing: swing[0],
                ..Default::default()
            },
            HandGoal {
                swing: swing[1],
                ..Default::default()
            },
        ],
        look,
    }
}

/// Pull swing feet in (mostly upward) so the hip–ankle distance stays below `SWING_EXT` of
/// the leg in mid-swing: a smooth soft minimum of the planned distance, applied with the pelvis at
/// `p.isch`. Smooth in time because the hip and the planned ankle are.
fn swing_reach(rig: &Rig, s: &Sample, p: &mut Posture) {
    let hp = hips_pose(rig, p);
    for side in 0..2 {
        if p.feet[side].stance {
            continue;
        }
        let leg = &rig.legs[side];
        let len = leg.a + leg.b;
        let hip = hp.transform_point(leg.hip_in_hips);
        let ankle = (p.feet[side].sole * rig.feet[side].foot_in_sole).translation;
        let v = ankle - hip;
        let d = v.length();
        // The cap follows the terminal-swing ramp of `leg_ext` back to the stance reach.
        let cap = leg_ext(&s.feet[side]).unwrap_or(SWING_EXT).max(SWING_EXT);
        let (c, w) = (cap * len, SWING_BAND * len);
        // soft-min(d, c) = −w·ln(e^(−d/w) + e^(−c/w)), evaluated stably.
        let m = d.min(c);
        let dn = m - w * ((-(d - m) / w).exp() + (-(c - m) / w).exp()).ln();
        if d - dn < 1e-9 || d < 1e-9 {
            continue;
        }
        let u = (V3::Z * 0.85 - v / d * 0.15).normalize();
        let b = v.dot(u);
        let disc = b * b - (d * d - dn * dn);
        let shift = if b < 0.0 && disc >= 0.0 {
            u * (-b - disc.sqrt())
        } else {
            v * (dn / d - 1.0)
        };
        // Faded in after lift-off and out over the terminal swing (the stance reach bounds
        // hold at the contacts), so the foot path stays C² across the contact switches.
        let u = p.feet[side].swing.unwrap_or(0.5);
        let wt = minjerk(u / 0.2) * (1.0 - minjerk((u - LATE_SWING) / (1.0 - LATE_SWING)));
        p.feet[side].sole.translation += shift * wt;
    }
}

/// Hip–ankle reach allowed for one leg at a sample, as a fraction of the leg (thigh + shank);
/// `None` when the leg does not bound the pelvis height.
///
/// * Flat stance: [`EXT_STANCE`].
/// * Heel-off: ramps to [`SWING_EXT`] at toe-off, so the knee is already flexed when the foot
///   leaves the ground (≈ 35–40° at toe-off in normal walking; Perry & Burnfield 2010, ch. 4).
/// * Initial and mid swing: free — the swing foot is raised behind the body instead
///   ([`swing_reach`]), which is what flexes the swing knee.
/// * Terminal swing (phase ≥ [`LATE_SWING`]): from [`SWING_EXT`] back to [`EXT_STANCE`] at
///   touchdown, so the pelvis is low enough when the foot lands (the knee extends).
pub(crate) fn leg_ext(f: &sched::FootAt) -> Option<f64> {
    let (swing_ext, ext_st) = (SWING_EXT, EXT_STANCE);
    match f.swing {
        Some(u) if u < LATE_SWING => None,
        Some(u) => {
            let k = minjerk((u - LATE_SWING) / (1.0 - LATE_SWING));
            Some(swing_ext + (ext_st - swing_ext) * k)
        }
        None => Some(ext_st + (swing_ext - ext_st) * minjerk(f.rise)),
    }
}

/// Upper bound of the ischial height per sample from the legs' reach ([`leg_ext`] of each,
/// scaled by `scale` ≤ 1 for quiet standing).
fn reach_limit(rig: &Rig, s: &Sample, p: &Posture, scale: f64) -> Option<f64> {
    let mut lim: Option<f64> = None;
    let mut q = *p;
    q.isch = V3::ZERO;
    let hp = hips_pose(rig, &q);
    for side in 0..2 {
        let leg = &rig.legs[side];
        let o = hp.transform_point(leg.hip_in_hips);
        let ankle = (p.feet[side].sole * rig.feet[side].foot_in_sole).translation;
        let Some(ext) = leg_ext(&s.feet[side]) else {
            continue;
        };
        let r = ext * scale * (leg.a + leg.b);
        let dx = p.isch.x + o.x - ankle.x;
        let dy = p.isch.y + o.y - ankle.y;
        let dh2 = dx * dx + dy * dy;
        let z = if dh2 < r * r {
            ankle.z - o.z + (r * r - dh2).sqrt()
        } else {
            ankle.z - o.z
        };
        lim = Some(lim.map_or(z, |l: f64| l.min(z)));
    }
    lim
}

/// A support polygon shrunk by the planning margin (halved until the result is a polygon).
fn shrunk(poly: &[(f64, f64)], margin: f64) -> Vec<(f64, f64)> {
    let mut mm = margin;
    let mut p = shrink(poly, mm);
    while p.len() < 3 && mm > 1e-3 {
        mm *= 0.5;
        p = shrink(poly, mm);
    }
    if p.len() < 3 {
        poly.to_vec()
    } else {
        p
    }
}

/// Multibody ZMP (point-mass segments) on the plane `zs` from segment positions at three
/// consecutive samples.
fn zmp_mb(
    masses: &[(usize, f64)],
    seg: [&[V3]; 3],
    dt: f64,
    g: f64,
    zs: f64,
) -> Option<(f64, f64, f64)> {
    let (mut fz, mut nx, mut ny) = (0.0, 0.0, 0.0);
    for (k, &(_, m)) in masses.iter().enumerate() {
        let p = seg[1][k];
        let a = (seg[2][k] - p * 2.0 + seg[0][k]) / (dt * dt);
        let w = m * (a.z + g);
        fz += w;
        nx += w * p.x - m * (p.z - zs) * a.x;
        ny += w * p.y - m * (p.z - zs) * a.y;
    }
    (fz > 1e-9).then(|| (nx / fz, ny / fz, fz))
}

fn seg_points(rig: &Rig, masses: &[(usize, f64)], world: &[Pose]) -> Vec<V3> {
    masses
        .iter()
        .map(|&(j, _)| world[j].transform_point(rig.sk.joints[j].com_local))
        .collect()
}

/// Plan a locomotion-only action list (see the module docs).
pub fn plan_with_gates(
    world: &World,
    character: &Character,
    actions: &[Action],
    opts: &PlanOptions,
) -> Result<(Plan, Gates)> {
    let c = context(world, character)?;
    let rig = &c.rig;
    let g = c.ground.g;
    let sc = (G_EARTH / g).sqrt();
    let fps = opts
        .fps
        .unwrap_or(if world.fps > 0.0 { world.fps } else { 24.0 });
    if !(fps > 0.0 && fps.is_finite()) {
        return Err(WorldError::Invalid(format!("fps {fps} is not positive")));
    }
    let variation = opts.variation.clamp(0.0, 1.0);
    let st0 = initial_state(&c)?;
    let mut pl = Planner {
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
    let bl = blocks(&mut pl, &st0, actions)?;
    let mut rng = Rng::stream(opts.seed, 0x10c0);
    let tl = timeline(&c, &st0, &bl, &mut rng, variation);
    let mut gates = Gates {
        footholds: pl.footholds,
        min_support: tl.min_support,
        ..Gates::default()
    };

    // ------------------------------------------------------------------ sampling grid
    let m = ((opts.internal_hz.max(120.0) / fps) - 1e-9).ceil().max(1.0) as usize;
    let hz = fps * m as f64;
    let dt = 1.0 / hz;
    let n_out = (tl.dur * fps + 1e-9).floor() as usize;
    let n_int = n_out * m;
    let t_end = n_int as f64 * dt;
    let samples: Vec<Sample> = (0..=n_int)
        .map(|k| sample(rig, &tl.feet, k as f64 * dt))
        .collect();
    let ns = samples.len();

    // Heading: smoothed circular mean of the two soles' yaw.
    let mut yaw_raw = Vec::with_capacity(ns);
    for s in &samples {
        let y = mean_yaw(sole_yaw(&s.feet[0].sole), sole_yaw(&s.feet[1].sole));
        let y = match yaw_raw.last() {
            Some(&p) => p + wrap(y - p),
            None => y,
        };
        yaw_raw.push(y);
    }
    let bs = Basis::new(t_end.max(dt), 0.025 * sc);
    let ts: Vec<f64> = samples.iter().map(|s| s.t).collect();
    let yaw_c = bs.fit(&ts, &yaw_raw, 1e-4 * sc.powi(6));
    let yaw: Vec<f64> = ts.iter().map(|&t| bs.row(t).dot(0, &yaw_c)).collect();
    // Arm swing / pelvis rotation from the feet's fore-aft split (C² because the feet are). The
    // per-block style (seeded jitter, standing blocks without swing) is piecewise constant; each
    // change is spread over STYLE_BLEND with a minimum-jerk ramp so the arms stay C².
    let style_raw = |t: f64| {
        tl.style
            .iter()
            .find(|s| t >= s.0 && t <= s.1)
            .map_or((0.0, 0.0, 0.3), |s| (s.2, s.3, s.4))
    };
    let mut cuts: Vec<f64> = tl.style.iter().flat_map(|s| [s.0, s.1]).collect();
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let jumps: Vec<(f64, [f64; 3])> = cuts
        .iter()
        .map(|&b| {
            let (l, r) = (style_raw(b - 1e-9), style_raw(b + 1e-9));
            (b, [r.0 - l.0, r.1 - l.1, r.2 - l.2])
        })
        .filter(|(_, d)| d.iter().any(|v| v.abs() > 1e-12))
        .collect();
    let base = style_raw(f64::NEG_INFINITY);
    let blend = STYLE_BLEND * sc;
    let style_at = |t: f64| {
        let mut v = [base.0, base.1, base.2];
        for (b, d) in &jumps {
            let w = minjerk((t - b) / blend + 0.5);
            for i in 0..3 {
                v[i] += d[i] * w;
            }
        }
        (v[0], v[1], v[2])
    };
    let mut arms = Vec::with_capacity(ns);
    let mut pyaw = Vec::with_capacity(ns);
    for (k, s) in samples.iter().enumerate() {
        let f = V3::new(yaw[k].cos(), yaw[k].sin(), 0.0);
        let p = |side: usize| {
            (s.feet[side].sole * rig.feet[side].foot_in_sole)
                .translation
                .dot(f)
        };
        let (amp, pam, hs) = style_at(s.t);
        let x = ((p(RIGHT) - p(LEFT)) / (2.0 * hs.max(0.05))).tanh();
        arms.push([amp * x, -amp * x]);
        pyaw.push(pam * x);
    }
    // The split follows the swing foot's minimum-jerk profile, whose harmonics would reach the
    // hands; the arms and pelvis keep the stride-frequency swing (≈ 1 Hz) and drop content above
    // ≈ 2.5 Hz (jerk-penalised fit, as for the heading).
    let arm_c = bs.fit(
        &ts,
        &arms.iter().map(|a| a[0]).collect::<Vec<_>>(),
        1e-5 * sc.powi(6),
    );
    let pyaw_c = bs.fit(&ts, &pyaw, 1e-5 * sc.powi(6));
    for (k, &t) in ts.iter().enumerate() {
        let r = bs.row(t);
        let a = r.dot(0, &arm_c);
        arms[k] = [a, -a];
        pyaw[k] = r.dot(0, &pyaw_c);
    }
    let look_at = |t: f64| {
        tl.looks
            .iter()
            .find(|l| t >= l.0 && t <= l.1)
            .and_then(|l| l.2)
    };

    // Rest offsets: the standing pose on the initial feet.
    let masses: Vec<(usize, f64)> = rig
        .sk
        .joints
        .iter()
        .enumerate()
        .filter(|(_, j)| j.mass > 0.0)
        .map(|(i, j)| (i, j.mass))
        .collect();
    let mtot: f64 = masses.iter().map(|m| m.1).sum();

    // Preferred ischial height above the feet: standing at EXT_PREF on the initial feet.
    let mut p0c = posture_at(&samples[0], yaw[0], 0.0, [0.0; 2], None, V3::ZERO);
    let fc = feet_center(rig, &st0.feet);
    let mut isch0 = st0.com - super::realize::rest_offset(rig);
    let mut off = st0.com - isch0;
    // Converge the standing pose: COM over the feet centre, legs at EXT_PREF.
    let mut s0: Option<Solved> = None;
    for _ in 0..4 {
        p0c.isch.x = isch0.x;
        p0c.isch.y = isch0.y;
        let z = reach_limit(rig, &samples[0], &p0c, EXT_PREF / EXT_STANCE).unwrap_or(isch0.z);
        let mut p = p0c;
        let s = solve_com(rig, &mut p, V3::new(fc.x, fc.y, 0.0), Some(z), off);
        off = s.com - p.isch;
        isch0 = p.isch;
        s0 = Some(s);
    }
    let s0 = s0.ok_or_else(|| WorldError::Invalid("standing pose".into()))?;
    let h0 = isch0.z - samples[0].zfeet;
    let com_z_off = s0.com.z - isch0.z;

    // ------------------------------------------------------------------ passes
    let mut isch_xy: Vec<(f64, f64)> = vec![(isch0.x, isch0.y); ns];
    let mut e_corr: Vec<(f64, f64)> = vec![(0.0, 0.0); ns];
    let mut zc: Vec<f64> = vec![s0.com.z; ns];
    let mut zc_dd: Vec<f64> = vec![0.0; ns];
    // The same as splines (evaluated between samples by the 1 kHz gate and the solution).
    let mut e_coef = [vec![0.0; bs.n], vec![0.0; bs.n]];
    let mut zc_coef = vec![s0.com.z; bs.n];
    let mut e_final = [vec![0.0; bs.n], vec![0.0; bs.n]];
    let mut com_xy = vec![(fc.x, fc.y); ns];
    let mut cx_coef = [vec![0.0; bs.n], vec![0.0; bs.n]];
    let mut hz_coef = vec![0.0; bs.n];
    let mut sols: Vec<Solved> = Vec::with_capacity(ns);
    let mut postures: Vec<Posture> = Vec::with_capacity(ns);
    let margin_t = ZMP_MARGIN * rig.scale();
    let passes: usize = MAX_PASSES;
    let mut polys_s: Vec<Vec<(f64, f64)>> = Vec::with_capacity(ns);
    for s in &samples {
        polys_s.push(shrunk(&s.poly, margin_t));
    }
    let switches: Vec<f64> = {
        let mut v = Vec::new();
        for side in 0..2 {
            for pc in &tl.feet.pieces[side] {
                if let Piece::Stance(st) = pc {
                    v.extend([st.t0, st.t1]);
                    v.extend(st.heel_off.map(|h| h.0));
                    v.extend(st.tip_off.map(|h| h.0));
                    v.extend(st.heel_on.map(|h| h.0));
                }
            }
        }
        v.retain(|t| *t > 0.0 && *t < t_end);
        v
    };
    for pass in 0..passes {
        // ---------------- horizontal COM
        let mut q = Admm::new(2, bs.n);
        bs.gram(3, 2e-7 * sc.powi(6), &mut q.p);
        for (k, s) in samples.iter().enumerate() {
            let r = bs.row(s.t);
            let hzk = if pass == 0 {
                (s.zfeet + h0 + com_z_off - s.zs) / g
            } else {
                (zc[k] - s.zs) / (g + zc_dd[k])
            };
            let coef: [f64; DEG + 1] = std::array::from_fn(|i| r.d[0][i] - hzk * r.d[2][i]);
            let cen = centroid(&polys_s[k]);
            q.add_ls_vec(
                r.first,
                &coef,
                0.2 * dt,
                [cen.0 - e_corr[k].0, cen.1 - e_corr[k].1],
            );
            q.cons.push(Con {
                first: r.first,
                coef,
                off: [e_corr[k].0, e_corr[k].1],
                set: Set::Poly(polys_s[k].clone()),
            });
        }
        // Contact switches fall between samples: constrain both sides of every switch too, so
        // the ZMP is inside the support polygon at every instant, not only on the grid.
        for &ts in &switches {
            for t in [ts - 1e-4, ts + 1e-4] {
                if !(0.0..=t_end).contains(&t) {
                    continue;
                }
                let sw = sample(rig, &tl.feet, t);
                if sw.poly.len() < 3 {
                    continue;
                }
                let r = bs.row(t);
                let hzk = if pass == 0 {
                    (sw.zfeet + h0 + com_z_off - sw.zs) / g
                } else {
                    (r.dot(0, &zc_coef) - sw.zs) / (g + r.dot(2, &zc_coef))
                };
                let coef: [f64; DEG + 1] = std::array::from_fn(|i| r.d[0][i] - hzk * r.d[2][i]);
                let e = (r.dot(0, &e_coef[0]), r.dot(0, &e_coef[1]));
                q.cons.push(Con {
                    first: r.first,
                    coef,
                    off: [e.0, e.1],
                    set: Set::Poly(shrunk(&sw.poly, margin_t)),
                });
            }
        }
        let c0 = s0.com;
        q.add_ls(&bs.row(0.0), 0, 1e4, [c0.x, c0.y]);
        for (t, k) in [(0.0, 1), (0.0, 2), (t_end, 1), (t_end, 2)] {
            q.add_ls_unit(&bs.row(t), k, 1e3, [0.0, 0.0]);
        }
        // Interior point first; the first-order splitting method as the fallback.
        let out = match q.solve_ipm(80, 1e-7) {
            Some(o) => o,
            None => q
                .solve(1.0, 8000, 1e-4)
                .ok_or_else(|| WorldError::Invalid("centre-of-mass plan is singular".into()))?,
        };
        gates.qp_iters = out.iters;
        gates.qp_viol = out.viol;
        cx_coef = out.a;
        for (k, s) in samples.iter().enumerate() {
            let r = bs.row(s.t);
            com_xy[k] = (r.dot(0, &cx_coef[0]), r.dot(0, &cx_coef[1]));
        }

        if pass == 0 {
            // First pelvis estimate: the standing COM−pelvis offset carried along the heading.
            let d0 = V3::new(s0.com.x - isch0.x, s0.com.y - isch0.y, 0.0);
            let (c0y, s0y) = (yaw[0].cos(), yaw[0].sin());
            let d0l = (c0y * d0.x + s0y * d0.y, -s0y * d0.x + c0y * d0.y);
            for k in 0..ns {
                let (cy, sy) = (yaw[k].cos(), yaw[k].sin());
                isch_xy[k] = (
                    com_xy[k].0 - (cy * d0l.0 - sy * d0l.1),
                    com_xy[k].1 - (sy * d0l.0 + cy * d0l.1),
                );
            }
        }
        // The pelvis height bound depends on where the whole-body pass puts the pelvis
        // horizontally: refine once on the first pass (the first estimate carries the standing
        // COM–pelvis offset only).
        let inner = if pass == 0 { 2 } else { 1 };
        for _sub in 0..inner {
            // ---------------- pelvis height
            let mut q = Admm::new(1, bs.n);
            bs.gram(3, 1e-7 * sc.powi(6), &mut q.p);
            let w_ref = dt;
            let amax = ACC_Z * g;
            let mut hmax = vec![f64::INFINITY; ns];
            for (k, s) in samples.iter().enumerate() {
                let mut p = posture_at(s, yaw[k], pyaw[k], arms[k], None, V3::ZERO);
                p.isch = V3::new(isch_xy[k].0, isch_xy[k].1, 0.0);
                if let Some(l) = reach_limit(rig, s, &p, 1.0) {
                    hmax[k] = l;
                }
                let r = bs.row(s.t);
                q.add_ls(&r, 0, w_ref, [s.zfeet + h0, 0.0]);
                q.cons.push(Con {
                    first: r.first,
                    coef: r.d[0],
                    off: [0.0; 2],
                    set: Set::Interval(f64::NEG_INFINITY, hmax[k]),
                });
                q.cons.push(Con {
                    first: r.first,
                    coef: r.d[2],
                    off: [0.0; 2],
                    set: Set::Interval(-amax, amax),
                });
            }
            let wb = 1e3;
            for (t, k) in [(0.0, 1), (0.0, 2), (t_end, 1), (t_end, 2)] {
                q.add_ls_unit(&bs.row(t), k, wb, [0.0, 0.0]);
            }
            let out = q
                .solve_ipm(80, 1e-7)
                .ok_or_else(|| WorldError::Invalid("pelvis height plan is singular".into()))?;
            hz_coef.clone_from(&out.a[0]);

            // ---------------- whole body
            sols.clear();
            postures.clear();
            let mut off_k = off;
            for (k, s) in samples.iter().enumerate() {
                let hzv = bs.row(s.t).dot(0, &hz_coef);
                let mut p = posture_at(
                    s,
                    yaw[k],
                    pyaw[k],
                    arms[k],
                    look_at(s.t),
                    V3::new(isch_xy[k].0, isch_xy[k].1, hzv),
                );
                let target = V3::new(com_xy[k].0, com_xy[k].1, hzv + off_k.z);
                swing_reach(rig, s, &mut p);
                let sol = solve_com(rig, &mut p, target, Some(hzv), off_k);
                off_k = sol.com - p.isch;
                isch_xy[k] = (p.isch.x, p.isch.y);
                sols.push(sol);
                postures.push(p);
            }
        }
        // ---------------- multibody correction for the next pass
        let segs: Vec<Vec<V3>> = sols
            .iter()
            .map(|s| seg_points(rig, &masses, &s.world))
            .collect();
        // Model COM height and its acceleration from a smoothing spline (finite differences
        // at the internal rate are noise), then the multibody correction e = ZMP_mb − ZMP_lipm
        // per sample, smoothed the same way and under-relaxed (Kajita et al. 2003 two-stage
        // preview: the second stage corrects the COM plan by the multibody ZMP error).
        let ts: Vec<f64> = samples.iter().map(|s| s.t).collect();
        let zraw: Vec<f64> = sols.iter().map(|s| s.com.z).collect();
        let zfit = bs.fit(&ts, &zraw, 1e-9 * sc.powi(6));
        let mut ex = vec![0.0; ns];
        let mut ey = vec![0.0; ns];
        let mut ok = vec![false; ns];
        for k in 1..ns.saturating_sub(1) {
            let zs = samples[k].zs;
            let Some(pm) = zmp_mb(&masses, [&segs[k - 1], &segs[k], &segs[k + 1]], dt, g, zs)
            else {
                continue;
            };
            let cm = [sols[k - 1].com, sols[k].com, sols[k + 1].com];
            let acc = (cm[2] - cm[1] * 2.0 + cm[0]) / (dt * dt);
            let pl_x = cm[1].x - (cm[1].z - zs) * acc.x / (g + acc.z);
            let pl_y = cm[1].y - (cm[1].z - zs) * acc.y / (g + acc.z);
            if (g + acc.z) > 0.2 * g {
                ex[k] = pm.0 - pl_x;
                ey[k] = pm.1 - pl_y;
                ok[k] = true;
            }
        }
        let (tk, exk, eyk): (Vec<f64>, Vec<f64>, Vec<f64>) = {
            let mut a = (Vec::new(), Vec::new(), Vec::new());
            for k in 0..ns {
                if ok[k] {
                    a.0.push(ts[k]);
                    a.1.push(ex[k]);
                    a.2.push(ey[k]);
                }
            }
            a
        };
        let exf = bs.fit(&tk, &exk, 1e-9 * sc.powi(6));
        let eyf = bs.fit(&tk, &eyk, 1e-9 * sc.powi(6));
        let relax = if pass == 0 { 1.0 } else { 0.5 };
        let mut dm: f64 = 0.0;
        for k in 0..ns {
            let r = bs.row(ts[k]);
            let d = ((r.dot(0, &exf) - e_corr[k].0).powi(2)
                + (r.dot(0, &eyf) - e_corr[k].1).powi(2))
            .sqrt();
            dm = dm.max(d);
        }
        e_final = [exf.clone(), eyf.clone()];
        zc_coef = zfit.clone();
        gates.mb_residual = dm;
        gates.passes = pass + 1;
        if (pass > 0 && dm < MB_TOL * rig.scale()) || pass + 1 == passes {
            // Converged (or out of passes): keep the correction the COM plan used, so the plan
            // and its gates stay consistent; the residual is reported.
            for k in 0..ns {
                let r = bs.row(ts[k]);
                zc[k] = r.dot(0, &zc_coef);
                zc_dd[k] = r.dot(2, &zc_coef);
            }
            break;
        }
        for i in 0..bs.n {
            e_coef[0][i] += relax * (exf[i] - e_coef[0][i]);
            e_coef[1][i] += relax * (eyf[i] - e_coef[1][i]);
        }
        for k in 0..ns {
            let r = bs.row(ts[k]);
            zc[k] = r.dot(0, &zc_coef);
            zc_dd[k] = r.dot(2, &zc_coef);
            e_corr[k] = (r.dot(0, &e_coef[0]), r.dot(0, &e_coef[1]));
        }
    }

    // ------------------------------------------------------------------ gates
    // COM plan at 1 kHz (LIPM with the measured height and the multibody correction).
    {
        let n1k = (t_end * 1000.0).floor() as usize;
        let mut worst = f64::INFINITY;
        let mut worst_mb = f64::INFINITY;
        let (mut ah, mut av) = (0.0f64, 0.0f64);
        let mut mu: f64 = 0.0;
        for i in 0..=n1k {
            let t = i as f64 / 1000.0;
            let s = sample(rig, &tl.feet, t);
            let r = bs.row(t);
            let (x, y) = (r.dot(0, &cx_coef[0]), r.dot(0, &cx_coef[1]));
            let (xa, ya) = (r.dot(2, &cx_coef[0]), r.dot(2, &cx_coef[1]));
            let hd = (r.dot(0, &zc_coef) - s.zs) / (g + r.dot(2, &zc_coef));
            let p = (
                x - hd * xa + r.dot(0, &e_coef[0]),
                y - hd * ya + r.dot(0, &e_coef[1]),
            );
            let m = poly_signed(&s.poly, p);
            let pf = (
                x - hd * xa + r.dot(0, &e_final[0]),
                y - hd * ya + r.dot(0, &e_final[1]),
            );
            worst_mb = worst_mb.min(poly_signed(&s.poly, pf));
            worst = worst.min(m);
            let a_h = (xa * xa + ya * ya).sqrt();
            ah = ah.max(a_h);
            av = av.max(r.dot(2, &hz_coef).abs());
            let mu_t = a_h / (g + r.dot(2, &zc_coef)).max(1e-6);
            mu = mu.max(mu_t);
        }
        gates.zmp_margin_1khz = worst;
        gates.zmp_margin_mb = worst_mb;
        gates.com_acc_h = ah;
        gates.com_acc_v = av;
        gates.mu_required = mu;
    }
    // Planted points and swing ends.
    let spans = tl.feet.spans(rig);
    let mut drift: f64 = 0.0;
    for &(ci, t0, t1, anchor, _) in &spans {
        let cp = &rig.sk.contacts[ci];
        for (k, s) in sols.iter().enumerate() {
            let t = k as f64 * dt;
            if t < t0 - 1e-9 || t > t1 + 1e-9 {
                continue;
            }
            drift = drift.max((s.world[cp.joint].transform_point(cp.local) - anchor).length());
        }
    }
    gates.planted_drift = drift;
    let mut sw_end: f64 = 0.0;
    for (side, w) in tl.feet.swings() {
        let e = 1e-5;
        let tip = sched::tip_point(rig, side);
        let pts = |t: f64| {
            let s = tl.feet.at(rig, side, t).sole;
            [s.translation, s.transform_point(tip)]
        };
        for tb in [w.t0, w.t1] {
            let (a, b, c, d) = (
                pts(tb - 2.0 * e),
                pts(tb - e),
                pts(tb + e),
                pts(tb + 2.0 * e),
            );
            for i in 0..2 {
                let jump = ((d[i] - c[i]) - (b[i] - a[i])).length() / e;
                sw_end = sw_end.max(jump);
            }
        }
    }
    gates.swing_end_jump = sw_end;
    let mut track: f64 = 0.0;
    let mut miss: f64 = 0.0;
    let mut ext: f64 = 0.0;
    for (k, s) in sols.iter().enumerate() {
        track =
            track.max(((s.com.x - com_xy[k].0).powi(2) + (s.com.y - com_xy[k].1).powi(2)).sqrt());
        miss = miss.max(s.foot_err[0].max(s.foot_err[1]));
        for side in 0..2 {
            if postures[k].feet[side].stance {
                let leg = &rig.legs[side];
                let hip = s.world[leg.upper].translation;
                let ankle = s.world[leg.foot].translation;
                ext = ext.max((hip - ankle).length() / (leg.a + leg.b));
            }
        }
    }
    gates.com_track = track;
    gates.foot_miss = miss;
    gates.max_ext = ext;
    // Multibody ZMP on the internal track and on the output frames.
    let mb_margin = |stride: usize| -> (f64, f64, f64, f64) {
        let h = dt * stride as f64;
        let idx: Vec<usize> = (0..ns).step_by(stride).collect();
        let segs: Vec<Vec<V3>> = idx
            .iter()
            .map(|&k| seg_points(rig, &masses, &sols[k].world))
            .collect();
        let (mut worst, mut fmax, mut fmin, mut dvmax) =
            (f64::INFINITY, 0.0f64, f64::INFINITY, 0.0f64);
        for i in 1..idx.len().saturating_sub(1) {
            let k = idx[i];
            let s = &samples[k];
            if let Some(pm) = zmp_mb(&masses, [&segs[i - 1], &segs[i], &segs[i + 1]], h, g, s.zs) {
                worst = worst.min(poly_signed(&s.poly, (pm.0, pm.1)));
                fmax = fmax.max(pm.2 / (mtot * g));
                fmin = fmin.min(pm.2 / (mtot * g));
            }
            let pv = |j: usize| sols[idx[j]].world[rig.hips].translation;
            let v1 = (pv(i + 1) - pv(i)) / h;
            let v0 = (pv(i) - pv(i - 1)) / h;
            dvmax = dvmax.max((v1 - v0).length() * h * 30.0);
        }
        (worst, fmax, fmin, dvmax)
    };
    gates.zmp_margin_mb_raw = mb_margin(1).0;
    let (zo, fo, fmin, dv) = mb_margin(m);
    gates.zmp_margin_out = zo;
    gates.grf_peak_out = fo;
    gates.grf_min_out = fmin;
    gates.pelvis_dv_out = dv;
    // Joint angular velocity on the output frames.
    {
        let mut worst = (0.0, String::new());
        let idx: Vec<usize> = (0..ns).step_by(m).collect();
        for j in 0..rig.sk.joints.len() {
            for w in idx.windows(2) {
                let (a, b) = (sols[w[0]].rot[j], sols[w[1]].rot[j]);
                let d = (a.inverse() * b).normalize();
                let ang = 2.0 * d.w.abs().min(1.0).acos();
                let v = ang * fps;
                if v > worst.0 {
                    worst = (v, rig.sk.joints[j].name.clone());
                }
            }
        }
        gates.joint_w_out = worst.0;
        gates.joint_w_name = worst.1;
    }
    // Pelvis excursion over walking phases on level ground.
    {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for (kind, a, b) in &tl.phases {
            if *kind != PhaseKind::Walk {
                continue;
            }
            for (k, s) in samples.iter().enumerate() {
                if s.t < a + 1.0 * sc || s.t > b - 1.0 * sc {
                    continue;
                }
                let z = postures[k].isch.z - s.zfeet;
                lo = lo.min(z);
                hi = hi.max(z);
            }
        }
        gates.pelvis_excursion = if hi > lo { hi - lo } else { 0.0 };
    }

    // ------------------------------------------------------------------ output
    let frames_int: Vec<PoseFrame> = sols.iter().map(|s| frame_of(rig, character, s)).collect();
    let frames_out: Vec<PoseFrame> = frames_int.iter().step_by(m).cloned().collect();
    let sols_out: Vec<Solved> = sols.iter().step_by(m).cloned().collect();
    let to_w = |p: V3| c.ground.to_world(p);
    let build_spans = |rate: f64| -> Vec<ContactSpan> {
        let mut v = Vec::new();
        for &(ci, t0, t1, anchor, body) in &spans {
            let Some((f0, f1)) = span_frames(t0, t1.min(t_end), rate) else {
                continue;
            };
            v.push(ContactSpan {
                point: ci,
                f0,
                f1,
                anchor: to_w(anchor),
                surface: body.map(|b| c.stage.body_name(b).to_string()),
            });
        }
        merge_spans(v)
    };
    let build_phases = |rate: f64, last: usize| -> Vec<Phase> {
        let mut out: Vec<Phase> = Vec::new();
        for (kind, a, b) in &tl.phases {
            let f0 = (a * rate - 1e-9).ceil().max(0.0) as usize;
            let f1 = (((b * rate) - 1e-9).ceil() as usize)
                .saturating_sub(1)
                .min(last);
            if f1 < f0 {
                continue;
            }
            out.push(Phase {
                kind: *kind,
                f0,
                f1,
            });
        }
        if let Some(l) = out.last_mut() {
            l.f1 = last;
        }
        out
    };
    let contacts = build_spans(fps);
    let contacts_int = build_spans(hz);
    let phases = build_phases(fps, n_out);
    let phases_int = build_phases(hz, n_int);
    let findings = rom_findings(rig, character, world, &sols_out);
    let capsules = capsules_of(rig, &c.ground, &sols_out);
    let mut notes = vec![format!(
        "PLAN {} frames @ {} fps ({:.2} s), internal {} Hz, seed {}, variation {:.2}, g={:.3} m/s2 [locomotion core]",
        n_out + 1,
        fps,
        tl.dur,
        hz,
        opts.seed,
        variation,
        g
    )];
    notes.append(&mut pl.notes);
    notes.push(format!(
        "GATES footholds {} | ZMP plan margin {:.1} mm @1kHz, multibody {:.1} mm @1kHz ({} passes, residual {:.1} mm; raw differences {:.1} mm internal / {:.1} mm frames) | COM acc h {:.2} v {:.2} m/s2, friction {:.3} | planted drift {:.3} mm | swing end jump {:.4} m/s | COM track {:.2} mm | foot miss {:.3} mm | max stance ext {:.4} | GRF {:.2}..{:.2} BW | joint w {:.1} rad/s ({}) | pelvis dv {:.3} m/s | pelvis excursion {:.1} cm | QP {} it viol {:.2} mm",
        gates.footholds,
        gates.zmp_margin_1khz * 1e3,
        gates.zmp_margin_mb * 1e3,
        gates.passes,
        gates.mb_residual * 1e3,
        gates.zmp_margin_mb_raw * 1e3,
        gates.zmp_margin_out * 1e3,
        gates.com_acc_h,
        gates.com_acc_v,
        gates.mu_required,
        gates.planted_drift * 1e3,
        gates.swing_end_jump,
        gates.com_track * 1e3,
        gates.foot_miss * 1e3,
        gates.max_ext,
        gates.grf_min_out,
        gates.grf_peak_out,
        gates.joint_w_out,
        gates.joint_w_name,
        gates.pelvis_dv_out,
        gates.pelvis_excursion * 100.0,
        gates.qp_iters,
        gates.qp_viol * 1e3,
    ));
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
    let com_plan = (0..=n_out)
        .map(|f| {
            let k = f * m;
            to_w(V3::new(com_xy[k].0, com_xy[k].1, zc[k]))
        })
        .collect();
    // Planner solution per internal sample (world frame).
    let solution = {
        let gw = c.ground.vec_to_world(V3::new(0.0, 0.0, -g));
        let mut sol = PlanSolution {
            rate: hz,
            gravity: gw,
            mass: mtot,
            ..PlanSolution::default()
        };
        sol.contacts = spans
            .iter()
            .map(|&(ci, t0, t1, anchor, body)| LoadedContact {
                point: ci,
                t0,
                t1: t1.min(t_end),
                anchor: to_w(anchor),
                surface: body.map(|b| c.stage.body_name(b).to_string()),
            })
            .collect();
        for (k, s) in samples.iter().enumerate() {
            let r = bs.row(s.t);
            let vz = r.dot(1, &zc_coef);
            let pos = V3::new(r.dot(0, &cx_coef[0]), r.dot(0, &cx_coef[1]), zc[k]);
            let vel = V3::new(r.dot(1, &cx_coef[0]), r.dot(1, &cx_coef[1]), vz);
            let acc = V3::new(r.dot(2, &cx_coef[0]), r.dot(2, &cx_coef[1]), zc_dd[k]);
            sol.com.push(to_w(pos));
            sol.com_vel.push(c.ground.vec_to_world(vel));
            sol.com_acc.push(c.ground.vec_to_world(acc));
            let f_tot = (acc - V3::new(0.0, 0.0, -g)) * mtot;
            if s.poly.is_empty() {
                sol.zmp.push(None);
                sol.foot_force.push([V3::ZERO; 2]);
                continue;
            }
            let hd = (zc[k] - s.zs) / (g + zc_dd[k]);
            let p = V3::new(
                pos.x - hd * acc.x + e_corr[k].0,
                pos.y - hd * acc.y + e_corr[k].1,
                s.zs,
            );
            sol.zmp.push(Some(to_w(p)));
            // Share of each foot: by where the ZMP lies between the feet's loaded centroids.
            let cen = |side: usize| -> Option<V3> {
                let pts = tl.feet.loaded_side(rig, side, s.t);
                (!pts.is_empty())
                    .then(|| pts.iter().fold(V3::ZERO, |a, b| a + *b) / pts.len() as f64)
            };
            let lam = match (cen(LEFT), cen(RIGHT)) {
                (Some(l), Some(rr)) => {
                    let d = V3::new(rr.x - l.x, rr.y - l.y, 0.0);
                    let dd = d.length_squared();
                    if dd > 1e-12 {
                        (V3::new(p.x - l.x, p.y - l.y, 0.0).dot(d) / dd).clamp(0.0, 1.0)
                    } else {
                        0.5
                    }
                }
                (Some(_), None) => 0.0,
                (None, Some(_)) => 1.0,
                (None, None) => 0.5,
            };
            sol.foot_force.push([
                c.ground.vec_to_world(f_tot * (1.0 - lam)),
                c.ground.vec_to_world(f_tot * lam),
            ]);
        }
        sol
    };
    let plan = Plan {
        clip,
        internal,
        notes,
        findings,
        capsules,
        derived_points: Vec::new(),
        derived_spans: Vec::new(),
        derived_spans_internal: Vec::new(),
        gait: tl.gait,
        com_plan,
        footholds: pl.footholds,
        duration: tl.dur,
        reach_holds: Vec::new(),
        solution,
    };
    Ok((plan, gates))
}

fn centroid(p: &[(f64, f64)]) -> (f64, f64) {
    if p.is_empty() {
        return (0.0, 0.0);
    }
    let n = p.len() as f64;
    (
        p.iter().map(|q| q.0).sum::<f64>() / n,
        p.iter().map(|q| q.1).sum::<f64>() / n,
    )
}
