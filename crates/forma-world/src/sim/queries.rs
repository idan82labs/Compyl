//! Outcome queries: `settle`, `drop`, `predict`, and (re-exported) the dynamic oracle.
//!
//! # Verdicts and thresholds
//!
//! Measured per dynamic body between its start pose and its pose when the run stops
//! (all dynamic bodies asleep, or the time cap):
//!
//! | quantity | definition |
//! |---|---|
//! | `disp` | distance moved by the centre of mass, m |
//! | `tilt` | angle between the body axis that pointed "up" (`up_of(gravity)`) at the start and "up" now, rad; yaw about the gravity axis is not tilt |
//! | `drop` | centre-of-mass height lost along `up`, m |
//!
//! Verdicts, first match wins:
//!
//! 1. `falls`: `drop > max(fall_min, bounding-box diagonal)` (it lost more height than
//!    tipping over in place can explain) **and** it no longer touches any body it touched
//!    after the first step (it left its support; a body that starts in the air has none).
//!    A sled still sliding down its ramp is therefore not falling; a book that ends on the
//!    floor below its table is.
//! 2. `still_moving`: awake at the time cap with fastest-point speed > `moving_speed`.
//! 3. `topples`: `tilt > tilt` (0.1 rad). Not evaluated for spheres (rotationally symmetric).
//! 4. `slides`: `disp > rest_disp` (0.01 m). Includes rolling.
//! 5. `rests`.
//!
//! `rest_disp` = 1 cm and `tilt` = 0.1 rad are the SceneSmith STB stability thresholds
//! (R2 §"Stability"; displacement < 1 cm and rotation < 0.1 rad after settling).
//! `moving_speed` = 0.05 m/s is the engine's sleep threshold (R4). `fall_min` = 5 cm.

use std::sync::Arc;

use super::engine::{Engine, SimProfile};
use super::forces::ForceField;
use super::run::{steps_for, InitialVelocity, Runner, SimOptions};
use crate::math::{up_of, Pose, Quat, V3};
use crate::types::{
    BodyKind, ContactEvent, Finding, Provenance, Report, Severity, Trajectory, World,
};
use crate::{Result, WorldError};

pub use super::dynamic::{stable, stable_with, StableOptions, StableReport};

/// Outcome of one body after settling.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Verdict {
    Rests,
    Slides,
    Topples,
    Falls,
    StillMoving,
}

impl Verdict {
    pub const ALL: [Verdict; 5] = [
        Verdict::Rests,
        Verdict::Slides,
        Verdict::Topples,
        Verdict::Falls,
        Verdict::StillMoving,
    ];

    pub fn tag(self) -> &'static str {
        match self {
            Verdict::Rests => "rests",
            Verdict::Slides => "slides",
            Verdict::Topples => "topples",
            Verdict::Falls => "falls",
            Verdict::StillMoving => "still_moving",
        }
    }

    /// Finding code, `None` for `rests`.
    pub fn code(self) -> Option<&'static str> {
        match self {
            Verdict::Rests => None,
            Verdict::Slides => Some("SIM_SLIDES"),
            Verdict::Topples => Some("SIM_TOPPLES"),
            Verdict::Falls => Some("SIM_FALLS"),
            Verdict::StillMoving => Some("SIM_UNSETTLED"),
        }
    }

    pub fn severity(self) -> Severity {
        match self {
            Verdict::Rests => Severity::Pass,
            Verdict::Slides | Verdict::StillMoving => Severity::Warn,
            Verdict::Topples | Verdict::Falls => Severity::Fail,
        }
    }

    pub fn index(self) -> usize {
        match self {
            Verdict::Rests => 0,
            Verdict::Slides => 1,
            Verdict::Topples => 2,
            Verdict::Falls => 3,
            Verdict::StillMoving => 4,
        }
    }
}

/// Verdict thresholds (see module docs).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SettleThresholds {
    pub rest_disp: f64,
    pub tilt: f64,
    pub fall_min: f64,
    pub moving_speed: f64,
}

impl Default for SettleThresholds {
    fn default() -> Self {
        Self {
            rest_disp: 0.01,
            tilt: 0.1,
            fall_min: 0.05,
            moving_speed: 0.05,
        }
    }
}

/// Options for [`settle`], [`drop`] and [`predict`].
#[derive(Clone, Debug)]
pub struct SettleOptions {
    pub profile: SimProfile,
    /// Time cap, seconds.
    pub max_time: f64,
    /// Recorded in the provenance.
    pub seed: u64,
    pub thresholds: SettleThresholds,
    pub fields: Vec<Arc<dyn ForceField>>,
    pub initial: Vec<InitialVelocity>,
    /// Keep the per-frame trajectory (at the world's fps) in the report.
    pub record: bool,
    /// Record contact events (always on for `drop` and `predict`).
    pub contact_events: bool,
}

impl Default for SettleOptions {
    fn default() -> Self {
        Self {
            profile: SimProfile::accurate(),
            max_time: 10.0,
            seed: 0,
            thresholds: SettleThresholds::default(),
            fields: Vec::new(),
            initial: Vec::new(),
            record: false,
            contact_events: false,
        }
    }
}

/// Per-body result of [`settle`].
#[derive(Clone, Debug, PartialEq)]
pub struct BodySettle {
    pub name: String,
    /// Index into `World::bodies`.
    pub index: usize,
    pub verdict: Verdict,
    pub disp: f64,
    /// Total rotation angle, rad.
    pub rotation: f64,
    pub tilt: f64,
    pub drop: f64,
    /// Height loss above which this body counts as falling, m.
    pub fall_limit: f64,
    pub final_pose: Pose,
    /// Fastest-point speed at the end, m/s.
    pub final_speed: f64,
    pub asleep: bool,
    /// Host-timeline frame at which the body first exceeded a rest threshold.
    pub onset_frame: Option<i32>,
    /// Host-timeline frame of the last motion above `moving_speed`.
    pub end_frame: Option<i32>,
}

#[derive(Clone, Debug)]
pub struct SettleReport {
    /// Dynamic bodies only, in world order.
    pub bodies: Vec<BodySettle>,
    /// Simulated seconds when the run stopped.
    pub t_end: f64,
    pub steps: u64,
    pub all_asleep: bool,
    pub findings: Vec<Finding>,
    pub trajectory: Option<Trajectory>,
    pub events: Vec<ContactEvent>,
    pub how: Provenance,
}

impl SettleReport {
    pub fn body(&self, name: &str) -> Option<&BodySettle> {
        self.bodies.iter().find(|b| b.name == name)
    }
    pub fn report(&self) -> Report {
        Report {
            findings: self.findings.clone(),
        }
    }
}

/// Start-of-run reference for one dynamic body.
#[derive(Clone, Copy, Debug)]
pub(crate) struct RestRef {
    pub index: usize,
    pub com0: V3,
    pub rot0: Quat,
    pub up: V3,
    pub symmetric: bool,
    pub fall_limit: f64,
}

#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Measure {
    pub disp: f64,
    pub rotation: f64,
    pub tilt: f64,
    pub drop: f64,
}

/// Rotation angle of a unit quaternion, rad (portable math only).
pub fn quat_angle(q: Quat) -> f64 {
    let v = V3::new(q.x, q.y, q.z).length();
    2.0 * libm::atan2(v, q.w.abs())
}

/// Angle between two unit vectors, rad (portable math only).
pub fn vec_angle(a: V3, b: V3) -> f64 {
    libm::atan2(a.cross(b).length(), a.dot(b))
}

/// Reference poses for every dynamic body: the bodies' declared rest poses in `reference`
/// (normally the simulated world itself; `drop` passes the un-raised world).
pub(crate) fn rest_refs(engine: &Engine, reference: &World, th: &SettleThresholds) -> Vec<RestRef> {
    let up = up_of(engine.rules().gravity);
    (0..engine.world_len())
        .filter(|&i| engine.bodies()[i].kind == BodyKind::Dynamic)
        .filter_map(|i| {
            let b = reference.bodies.get(i)?;
            Some(RestRef {
                index: i,
                com0: b.rest.transform_point(b.mass.com_local),
                rot0: b.rest.rotation,
                up,
                symmetric: engine.bodies()[i].symmetric,
                fall_limit: th.fall_min.max(engine.bodies()[i].extent),
            })
        })
        .collect()
}

pub(crate) fn measure(engine: &Engine, r: &RestRef) -> Measure {
    let com = engine.com_world(r.index);
    let rot = engine.pose(r.index).rotation;
    let local_up = r.rot0.inverse() * r.up;
    Measure {
        disp: (com - r.com0).length(),
        rotation: quat_angle(r.rot0.inverse() * rot),
        tilt: if r.symmetric {
            0.0
        } else {
            vec_angle(rot * local_up, r.up)
        },
        drop: (r.com0 - com).dot(r.up),
    }
}

/// Bodies each reference body touches now (contact separation ≤ 1 mm or impulse > 0).
pub(crate) fn contacts_of(engine: &Engine, refs: &[RestRef]) -> Vec<Vec<usize>> {
    let pairs = engine.touching(1e-3);
    refs.iter()
        .map(|r| {
            pairs
                .keys()
                .filter_map(|&(a, b)| {
                    if a == r.index {
                        Some(b)
                    } else if b == r.index {
                        Some(a)
                    } else {
                        None
                    }
                })
                .collect()
        })
        .collect()
}

/// Still touching one of its initial supports.
pub(crate) fn kept_support(initial: &[usize], now: &[usize]) -> bool {
    now.iter().any(|x| initial.contains(x))
}

pub(crate) fn classify(
    m: &Measure,
    r: &RestRef,
    moving: bool,
    kept_support: bool,
    th: &SettleThresholds,
) -> Verdict {
    if m.drop > r.fall_limit && !kept_support {
        Verdict::Falls
    } else if moving {
        Verdict::StillMoving
    } else if !r.symmetric && m.tilt > th.tilt {
        Verdict::Topples
    } else if m.disp > th.rest_disp {
        Verdict::Slides
    } else {
        Verdict::Rests
    }
}

fn host_fps(world: &World) -> f64 {
    if world.fps > 0.0 {
        world.fps
    } else {
        24.0
    }
}

fn run_opts(o: &SettleOptions, duration: f64, events: bool) -> SimOptions {
    SimOptions {
        duration,
        profile: o.profile.clone(),
        seed: o.seed,
        initial: o.initial.clone(),
        fields: o.fields.clone(),
        contact_events: events,
        ..SimOptions::default()
    }
}

/// Run until every dynamic body sleeps or `max_time`, then classify each dynamic body.
pub fn settle(world: &World, opts: &SettleOptions) -> Result<SettleReport> {
    settle_inner(world, world, opts, opts.contact_events)
}

fn settle_inner(
    world: &World,
    reference: &World,
    opts: &SettleOptions,
    events: bool,
) -> Result<SettleReport> {
    if !(opts.max_time.is_finite() && opts.max_time > 0.0) {
        return Err(WorldError::Invalid(format!(
            "bad max_time {}",
            opts.max_time
        )));
    }
    let mut run = Runner::new(world, &run_opts(opts, opts.max_time, events))?;
    let th = opts.thresholds;
    let refs = rest_refs(&run.engine, reference, &th);
    let fps = host_fps(world);
    let total = steps_for(opts.max_time, opts.profile.dt);
    let mut onset: Vec<Option<usize>> = vec![None; refs.len()];
    let mut last_moving: Vec<Option<usize>> = vec![None; refs.len()];
    let mut frames: Vec<Vec<Pose>> = Vec::new();
    let mut frame = 0usize;
    let sample = |run: &Runner,
                  frame: usize,
                  onset: &mut [Option<usize>],
                  lm: &mut [Option<usize>],
                  frames: &mut Vec<Vec<Pose>>| {
        for (k, r) in refs.iter().enumerate() {
            let m = measure(&run.engine, r);
            if onset[k].is_none() && (m.disp > th.rest_disp || (!r.symmetric && m.tilt > th.tilt)) {
                onset[k] = Some(frame);
            }
            if !run.engine.is_sleeping(r.index) && run.engine.point_speed(r.index) > th.moving_speed
            {
                lm[k] = Some(frame);
            }
        }
        if opts.record {
            frames.push(run.poses());
        }
    };
    sample(&run, 0, &mut onset, &mut last_moving, &mut frames);
    let mut all_asleep = refs.is_empty();
    let mut initial: Vec<Vec<usize>> = vec![Vec::new(); refs.len()];
    for step in 0..total {
        run.step();
        if step == 0 {
            initial = contacts_of(&run.engine, &refs);
        }
        let t = run.engine.time();
        while (frame + 1) as f64 / fps <= t + 1e-9 {
            frame += 1;
            sample(&run, frame, &mut onset, &mut last_moving, &mut frames);
        }
        all_asleep = refs.iter().all(|r| run.engine.is_sleeping(r.index));
        if all_asleep {
            break;
        }
    }
    let t_end = run.engine.time();
    let how = Provenance::Simulated {
        seed: opts.seed,
        dt: opts.profile.dt,
    };
    let host = |f: usize| world.frame_start + f as i32;
    let mut bodies = Vec::with_capacity(refs.len());
    let mut findings = Vec::new();
    let now = contacts_of(&run.engine, &refs);
    for (k, r) in refs.iter().enumerate() {
        let m = measure(&run.engine, r);
        let asleep = run.engine.is_sleeping(r.index);
        let speed = run.engine.point_speed(r.index);
        let moving = !asleep && speed > th.moving_speed;
        let kept = kept_support(&initial[k], &now[k]);
        let verdict = classify(&m, r, moving, kept, &th);
        let b = BodySettle {
            name: run.engine.bodies()[r.index].name.clone(),
            index: r.index,
            verdict,
            disp: m.disp,
            rotation: m.rotation,
            tilt: m.tilt,
            drop: m.drop,
            fall_limit: r.fall_limit,
            final_pose: run.engine.pose(r.index),
            final_speed: speed,
            asleep,
            onset_frame: onset[k].map(host),
            end_frame: last_moving[k].map(host),
        };
        if let Some(f) = settle_finding(&b, &th, t_end, &how) {
            findings.push(f);
        }
        bodies.push(b);
    }
    let trajectory = opts.record.then(|| Trajectory {
        fps,
        names: world.bodies.iter().map(|b| b.name.clone()).collect(),
        frames,
        events: run.events.clone(),
        how: Some(how.clone()),
    });
    Ok(SettleReport {
        bodies,
        t_end,
        steps: run.engine.steps(),
        all_asleep,
        findings,
        trajectory,
        events: run.events,
        how,
    })
}

/// Clip a message to 100 characters.
pub(crate) fn clip(mut s: String) -> String {
    if s.chars().count() > 100 {
        s = s.chars().take(99).collect::<String>();
        s.push('…');
    }
    s
}

fn settle_finding(
    b: &BodySettle,
    th: &SettleThresholds,
    t_end: f64,
    how: &Provenance,
) -> Option<Finding> {
    let code = b.verdict.code()?;
    let frames = match (b.onset_frame, b.end_frame) {
        (Some(a), Some(e)) => Some((a.min(e), a.max(e))),
        (Some(a), None) => Some((a, a)),
        (None, Some(e)) => Some((e, e)),
        (None, None) => None,
    };
    let (value, limit, unit, message, fix) = match b.verdict {
        Verdict::Falls => (
            b.drop,
            b.fall_limit,
            "m",
            format!(
                "{} falls {:.2} m off its support [simulated]",
                b.name, b.drop
            ),
            "move it fully onto a support or widen the support",
        ),
        Verdict::Topples => (
            b.tilt,
            th.tilt,
            "rad",
            format!(
                "{} topples: tilts {:.0} deg from upright [simulated]",
                b.name,
                b.tilt.to_degrees()
            ),
            "lower its centre of mass, widen its base or level the surface",
        ),
        Verdict::Slides => (
            b.disp,
            th.rest_disp,
            "m",
            format!(
                "{} slides {:.3} m before resting [simulated]",
                b.name, b.disp
            ),
            "level the surface or use a higher-friction material",
        ),
        Verdict::StillMoving => (
            b.final_speed,
            th.moving_speed,
            "m/s",
            format!(
                "{} still moving at {:.2} m/s after {:.1} s [simulated]",
                b.name, b.final_speed, t_end
            ),
            "check for perpetual rolling or sliding; extend the run or add support",
        ),
        Verdict::Rests => return None,
    };
    Some(Finding {
        code: code.to_string(),
        severity: b.verdict.severity(),
        subject: b.name.clone(),
        frames,
        value,
        limit,
        unit,
        message: clip(message),
        fix: Some(fix.to_string()),
        how: how.clone(),
    })
}

/// Result of [`drop`].
#[derive(Clone, Debug)]
pub struct DropReport {
    pub body: String,
    pub height: f64,
    /// Free-fall time to fall `height` under `|gravity|` with no air: `√(2h/g)` [exact].
    pub free_fall_time: Option<f64>,
    /// First contact the dropped body makes, with its impact impulse [simulated].
    pub first_contact: Option<ContactEvent>,
    pub settle: SettleReport,
}

/// Raise `body` by `height` along `up_of(gravity)` (orientation unchanged), release it from
/// rest and settle the scene. Verdicts compare the final poses with the bodies' poses as
/// placed in `world` (before raising): a mug dropped onto the spot it was placed on and
/// landing upright `rests`; one that bounces away `slides`, tips over `topples`, or ends
/// up below its placement `falls`.
pub fn drop(world: &World, body: &str, height: f64, opts: &SettleOptions) -> Result<DropReport> {
    let i = world
        .bodies
        .iter()
        .position(|b| b.name == body)
        .ok_or_else(|| WorldError::NotFound(format!("body '{body}'")))?;
    if world.bodies[i].kind != BodyKind::Dynamic {
        return Err(WorldError::Invalid(format!("body '{body}' is not dynamic")));
    }
    if !(height.is_finite() && height >= 0.0) {
        return Err(WorldError::Invalid(format!("bad drop height {height}")));
    }
    let mut w = world.clone();
    let up = up_of(w.rules.gravity);
    w.bodies[i].rest.translation += up * height;
    let settle = settle_inner(&w, world, opts, true)?;
    let first_contact = settle
        .events
        .iter()
        .find(|e| e.began && (e.a == body || e.b == body))
        .cloned();
    let g = w.rules.gravity.length();
    Ok(DropReport {
        body: body.to_string(),
        height,
        free_fall_time: (g > 0.0).then(|| (2.0 * height / g).sqrt()),
        first_contact,
        settle,
    })
}

/// What happens to a body at a point in time.
#[derive(Clone, Debug, PartialEq)]
pub enum PredictedKind {
    ContactBegins {
        other: String,
        impulse: f64,
    },
    ContactEnds {
        other: String,
    },
    /// Centre of mass first moved more than `rest_disp`.
    StartsMoving,
    /// Tilt first exceeded the topple threshold.
    Tips,
    /// Lost more height than its fall limit and no longer touches its initial supports.
    Falls,
    /// The engine put the body to sleep.
    ComesToRest,
}

#[derive(Clone, Debug, PartialEq)]
pub struct PredictedEvent {
    /// Seconds from the start.
    pub t: f64,
    /// Host-timeline frame.
    pub frame: i32,
    pub body: String,
    pub kind: PredictedKind,
}

/// Simulate `horizon` seconds and return the ordered list of events (contacts begin/end,
/// starts moving, tips, falls, comes to rest). Ties keep generation order.
pub fn predict(world: &World, horizon: f64, opts: &SettleOptions) -> Result<Vec<PredictedEvent>> {
    if !(horizon.is_finite() && horizon >= 0.0) {
        return Err(WorldError::Invalid(format!("bad horizon {horizon}")));
    }
    let mut run = Runner::new(world, &run_opts(opts, horizon, true))?;
    let th = opts.thresholds;
    let refs = rest_refs(&run.engine, world, &th);
    let fps = host_fps(world);
    let frame_of = |t: f64| world.frame_start + (t * fps + 1e-9).floor() as i32;
    let mut out = Vec::new();
    let mut flags = vec![(false, false, false, false); refs.len()]; // moved, tipped, fell, asleep
    let mut initial: Vec<Vec<usize>> = vec![Vec::new(); refs.len()];
    for step in 0..steps_for(horizon, opts.profile.dt) {
        run.step();
        if step == 0 {
            initial = contacts_of(&run.engine, &refs);
        }
        let t = run.engine.time();
        let falling: Vec<bool> = if refs
            .iter()
            .enumerate()
            .any(|(k, r)| !flags[k].2 && measure(&run.engine, r).drop > r.fall_limit)
        {
            let now = contacts_of(&run.engine, &refs);
            (0..refs.len())
                .map(|k| !kept_support(&initial[k], &now[k]))
                .collect()
        } else {
            vec![false; refs.len()]
        };
        for (k, r) in refs.iter().enumerate() {
            let m = measure(&run.engine, r);
            let name = &run.engine.bodies()[r.index].name;
            let f = &mut flags[k];
            let mut push = |kind| {
                out.push(PredictedEvent {
                    t,
                    frame: frame_of(t),
                    body: name.clone(),
                    kind,
                })
            };
            if !f.0 && m.disp > th.rest_disp {
                f.0 = true;
                push(PredictedKind::StartsMoving);
            }
            if !f.1 && !r.symmetric && m.tilt > th.tilt {
                f.1 = true;
                push(PredictedKind::Tips);
            }
            if !f.2 && m.drop > r.fall_limit && falling[k] {
                f.2 = true;
                push(PredictedKind::Falls);
            }
            let asleep = run.engine.is_sleeping(r.index);
            if asleep && !f.3 {
                push(PredictedKind::ComesToRest);
            }
            f.3 = asleep;
        }
    }
    // Contact events (impulses final only after the run), each reported once from the
    // lower-index body's side; then a stable sort by time.
    let mut all: Vec<PredictedEvent> = run
        .events
        .iter()
        .map(|e| PredictedEvent {
            t: e.t,
            frame: frame_of(e.t),
            body: e.a.clone(),
            kind: if e.began {
                PredictedKind::ContactBegins {
                    other: e.b.clone(),
                    impulse: e.impulse,
                }
            } else {
                PredictedKind::ContactEnds { other: e.b.clone() }
            },
        })
        .collect();
    all.extend(out);
    all.sort_by(|a, b| a.t.total_cmp(&b.t));
    Ok(all)
}
