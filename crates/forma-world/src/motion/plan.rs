//! The motion compiler: actions → segments → one continuous clip.
//!
//! Every segment is a continuous function of time. The compiler samples it at the internal
//! rate (≥ 120 Hz) to decide how far the pelvis must drop for leg reach (smoothed so it is
//! never less than required), then solves every *output* frame directly from the continuous
//! plan — legs re-solved per output frame, so planted points stay on their anchors exactly
//! rather than being interpolated between internal samples.

use crate::math::{Pose, G_EARTH, V3};
use crate::rng::Rng;
use crate::skeleton::{
    Character, ContactKind, ContactPoint, ContactSpan, MotionClip, Phase, PhaseKind, PoseFrame,
};
use crate::types::{Finding, Provenance, Severity, World};
use crate::{Result, WorldError};

use super::actions::{Action, Planner, Seg};
use super::body::Rig;
use super::footsteps::{feet_center, snap};
use super::frame::{Ground, Stage};
use super::gait::GaitParams;
use super::ik::{hand_point, Solved};
use super::limits::{measure, rest_ankle, ROM};
use super::nav::NavLimits;
use super::prims::reach_lean;
use super::realize::{calibrate, probe, realize, rest_offset, standing};
use super::seg::{mean_yaw, sole_yaw, Eval, RootGoal, SpanPoint, State};
use super::swing::{joint_space_swings, world_of};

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

struct Ctx<'a> {
    rig: Rig<'a>,
    stage: Stage,
    ground: Ground,
    limits: NavLimits,
}

fn context<'a>(world: &World, ch: &'a Character) -> Result<Ctx<'a>> {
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

fn initial_state(c: &Ctx) -> Result<State> {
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

/// δ (≤ 0) per internal sample: never less lowering than required, with bounded vertical
/// acceleration. Per run of centre-of-mass-driven samples: a min filter of radius `w`, the
/// parabolic lower envelope `min_s [m(s) + ½·acc·(t − s)²]` (curvature ≤ `acc`, so the pelvis
/// never drops faster than gravity-scaled bounds allow), then a box filter of radius `w`.
/// Each step keeps δ(t) ≤ room(t).
fn smooth_drops(
    room: &[f64],
    is_com: &[bool],
    flight: &[bool],
    w: usize,
    hz: f64,
    acc: f64,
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
        let lo = m.iter().fold(0.0f64, |x, y| x.min(*y));
        let reach = ((2.0 * -lo / acc).sqrt() * hz).ceil() as i64 + 1;
        let env: Vec<f64> = (0..m.len() as i64)
            .map(|i| {
                let mut v: f64 = 0.0;
                for j in (i - reach).max(0)..=(i + reach).min(m.len() as i64 - 1) {
                    let dt = (i - j) as f64 / hz;
                    v = v.min(m[j as usize] + 0.5 * acc * dt * dt);
                }
                v
            })
            .collect();
        for i in a..=b {
            let mut sum = 0.0;
            for j in (i as i64 - w as i64)..=(i as i64 + w as i64) {
                sum += env[cl(j) - a];
            }
            out[i] = if flight[i] {
                0.0
            } else {
                sum / (2 * w + 1) as f64
            };
        }
    }
    out
}

fn frame_of(rig: &Rig, ch: &Character, s: &Solved) -> PoseFrame {
    let mut loc = vec![V3::ZERO; s.rot.len()];
    loc[rig.hips] = s.loc;
    PoseFrame {
        root: ch.root_rest,
        loc,
        rot: s.rot.clone(),
    }
}

fn span_frames(t0: f64, t1: f64, fps: f64) -> Option<(usize, usize)> {
    let f0 = (t0 * fps - 1e-9).ceil().max(0.0) as usize;
    let f1 = (t1 * fps + 1e-9).floor();
    if f1 < f0 as f64 {
        return None;
    }
    Some((f0, f1 as usize))
}

fn merge_spans(mut v: Vec<ContactSpan>) -> Vec<ContactSpan> {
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
    let c = context(world, character)?;
    let rig = &c.rig;
    let fps = opts
        .fps
        .unwrap_or(if world.fps > 0.0 { world.fps } else { 24.0 });
    if !(fps > 0.0 && fps.is_finite()) {
        return Err(WorldError::Invalid(format!("fps {fps} is not positive")));
    }
    let hz = opts.internal_hz.max(120.0);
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
    let n_int = (total * hz + 1e-9).floor() as usize;
    let evals: Vec<Eval> = (0..=n_int)
        .map(|k| seg_at(k as f64 / hz).eval(rig, k as f64 / hz))
        .collect();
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
    let drop = smooth_drops(&room, &is_com, &flight, w, hz, 0.2 * c.ground.g);
    let max_drop = drop.iter().fold(0.0f64, |a, b| a.min(*b));
    let delta_at = |t: f64| -> f64 {
        let x = t * hz;
        let i = (x.floor() as usize).min(n_int);
        let j = (i + 1).min(n_int);
        let u = (x - i as f64).clamp(0.0, 1.0);
        drop[i] * (1.0 - u) + drop[j] * u
    };

    type Track = (
        Vec<PoseFrame>,
        Vec<Solved>,
        Vec<V3>,
        usize,
        Vec<[Option<f64>; 2]>,
    );
    let solve_track = |times: &[f64], evs: Option<&[Eval]>| -> Track {
        let mut off = rest_offset(rig);
        let mut swings = Vec::with_capacity(times.len());
        let mut frames = Vec::with_capacity(times.len());
        let mut sols = Vec::with_capacity(times.len());
        let mut coms = Vec::with_capacity(times.len());
        let mut lean_fail = 0;
        for (k, &tt) in times.iter().enumerate() {
            let ev = match evs {
                Some(e) => e[k],
                None => seg_at(tt).eval(rig, tt),
            };
            swings.push([ev.posture.feet[0].swing, ev.posture.feet[1].swing]);
            let d = if matches!(ev.root, RootGoal::Com(_)) && !ev.flight {
                Some(delta_at(tt))
            } else {
                None
            };
            let r = realize(rig, &ev, &mut off, d.or(Some(0.0)));
            if r.lean_fail {
                lean_fail += 1;
            }
            coms.push(match ev.root {
                RootGoal::Com(cm) => cm,
                RootGoal::Lean { .. } => r.s.com,
            });
            frames.push(frame_of(rig, character, &r.s));
            sols.push(r.s);
        }
        (frames, sols, coms, lean_fail, swings)
    };
    let t_int: Vec<f64> = (0..=n_int).map(|k| k as f64 / hz).collect();
    let (mut frames_int, _, _, _, sw_int) = solve_track(&t_int, Some(&evals));
    let n_out = (total * fps + 1e-9).floor() as usize;
    let t_out: Vec<f64> = (0..=n_out).map(|f| f as f64 / fps).collect();
    let (mut frames_out, mut sols_out, com_out, lean_fail, sw_out) = solve_track(&t_out, None);
    // Swing shapes are chosen on the output track (where per-frame smoothness is judged) and
    // reused on the internal track so both carry the same motion.
    let (swing_js, swing_ik, chosen) =
        joint_space_swings(rig, &c.stage, &mut frames_out, &sw_out, None);
    joint_space_swings(rig, &c.stage, &mut frames_int, &sw_int, Some(&chosen));
    for (s, fr) in sols_out.iter_mut().zip(&frames_out) {
        s.world = world_of(rig, fr);
    }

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
    let mut capsules = Vec::with_capacity(sols_out.len());
    for s in &sols_out {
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

    // Joint ranges.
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
        "CONTACTS {} spans; legs re-solved per output frame; max foot IK error {:.2} mm; max planted drift {:.2} mm",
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
    })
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

/// Can the character's hand reach a world point? Tries the nearer-side hand from where the
/// character stands (with up to 45° lean), then after stepping.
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
        let d = smooth_drops(&room, &is_com, &fl, 3, 120.0, 3.0);
        for i in 0..n {
            assert!(d[i] <= room[i] + 1e-15, "{i}: {} > {}", d[i], room[i]);
        }
    }
}
