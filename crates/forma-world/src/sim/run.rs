//! `simulate`: one deterministic rollout of a [`World`] into a [`Trajectory`].

use std::collections::BTreeMap;
use std::sync::Arc;

use super::engine::{BuildOptions, CapsuleSpec, Engine, SimProfile};
use super::forces::ForceField;
use crate::math::{Pose, V3};
use crate::types::{BodyKind, ContactEvent, Provenance, Trajectory, World};
use crate::{Result, WorldError};

/// Initial velocity of a dynamic body at t = 0 (world frame, about the centre of mass).
#[derive(Clone, Debug)]
pub struct InitialVelocity {
    pub body: String,
    pub linvel: V3,
    pub angvel: V3,
}

/// Shape of one kinematic capsule of an animated character.
#[derive(Clone, Debug)]
pub struct CharacterCapsule {
    pub name: String,
    pub radius: f64,
    /// Half length of the core segment.
    pub half_height: f64,
    /// Segment axis in the capsule's local frame.
    pub axis: V3,
    pub friction: f64,
}

/// Animated character as kinematic capsules with prescribed per-frame world poses.
/// `frames[f][k]` is the pose of `capsules[k]` at track frame `f` (time `f / fps`).
#[derive(Clone, Debug, Default)]
pub struct CapsuleTrack {
    pub fps: f64,
    pub capsules: Vec<CharacterCapsule>,
    pub frames: Vec<Vec<Pose>>,
}

/// Options for [`simulate`].
#[derive(Clone, Debug)]
pub struct SimOptions {
    /// Simulated seconds.
    pub duration: f64,
    /// Output frames per second (frame 0 is t = 0).
    pub fps: f64,
    pub profile: SimProfile,
    /// Recorded in the provenance; the rollout itself has no randomness.
    pub seed: u64,
    /// Bodies whose poses are prescribed per drive frame (time `f / drives.fps`), linearly
    /// interpolated (slerp for rotation) to the step rate and held after the last frame.
    /// A driven `Dynamic` body is built as kinematic; driving a `Static` body is an error.
    pub drives: Option<Trajectory>,
    /// Extra kinematic capsules (animated character).
    pub capsules: Option<CapsuleTrack>,
    pub initial: Vec<InitialVelocity>,
    /// Per-step custom forces (see [`super::forces`]).
    pub fields: Vec<Arc<dyn ForceField>>,
    /// Record contact begin/end events.
    pub contact_events: bool,
    /// Two colliders "touch" when some contact point has separation ≤ this, metres.
    pub contact_eps: f64,
    /// A begin event's impulse is the solver's normal impulse summed over this many seconds
    /// after contact begins (or until the contact ends). Includes `m·g·window` of support for
    /// a body that comes to rest.
    pub impact_window: f64,
}

impl Default for SimOptions {
    fn default() -> Self {
        Self {
            duration: 5.0,
            fps: 24.0,
            profile: SimProfile::accurate(),
            seed: 0,
            drives: None,
            capsules: None,
            initial: Vec::new(),
            fields: Vec::new(),
            contact_events: true,
            contact_eps: 1e-3,
            impact_window: 1.0 / 30.0,
        }
    }
}

impl SimOptions {
    /// Defaults with the world's fps, step (`WorldRules::dt`) and seed.
    pub fn for_world(world: &World) -> Self {
        Self {
            fps: if world.fps > 0.0 { world.fps } else { 24.0 },
            profile: SimProfile::for_rules(&world.rules),
            seed: world.rules.seed,
            ..Self::default()
        }
    }
}

/// Sample a trajectory column at time `t`, interpolating between frames and clamping at the ends.
pub fn sample(traj: &Trajectory, col: usize, t: f64) -> Option<Pose> {
    let n = traj.frames.len();
    if n == 0 {
        return None;
    }
    let f = if traj.fps > 0.0 { t * traj.fps } else { 0.0 };
    if f <= 0.0 {
        return traj.frames[0].get(col).copied();
    }
    let i0 = f.floor() as usize;
    if i0 + 1 >= n {
        return traj.frames[n - 1].get(col).copied();
    }
    let a = f - i0 as f64;
    let p0 = traj.frames[i0].get(col)?;
    let p1 = traj.frames[i0 + 1].get(col)?;
    Some(lerp_pose(p0, p1, a))
}

/// Pose interpolation that returns the endpoints exactly at `a = 0` and `a = 1`.
pub fn lerp_pose(p0: &Pose, p1: &Pose, a: f64) -> Pose {
    if a <= 0.0 {
        *p0
    } else if a >= 1.0 {
        *p1
    } else {
        p0.lerp(p1, a)
    }
}

struct ActivePair {
    event: Option<usize>,
    t0: f64,
}

/// Shared stepping loop for simulate / settle / predict / ensembles.
pub(crate) struct Runner {
    pub engine: Engine,
    drives: Option<Trajectory>,
    /// (engine index, drive column)
    drive_map: Vec<(usize, usize)>,
    capsules: Option<CapsuleTrack>,
    capsule_base: usize,
    fields: Vec<Arc<dyn ForceField>>,
    track_contacts: bool,
    contact_eps: f64,
    impact_window: f64,
    active: BTreeMap<(usize, usize), ActivePair>,
    pub events: Vec<ContactEvent>,
}

impl Runner {
    pub fn new(world: &World, opts: &SimOptions) -> Result<Self> {
        let mut build = BuildOptions::default();
        let mut drive_map_names = Vec::new();
        if let Some(d) = &opts.drives {
            if d.fps <= 0.0 && d.frames.len() > 1 {
                return Err(WorldError::Invalid("drive trajectory needs fps > 0".into()));
            }
            for (col, n) in d.names.iter().enumerate() {
                if d.frames.iter().any(|f| f.len() <= col) {
                    return Err(WorldError::Invalid(format!(
                        "drive trajectory frame missing column for '{n}'"
                    )));
                }
                build.force_kinematic.push(n.clone());
                drive_map_names.push((n.clone(), col));
            }
        }
        if let Some(c) = &opts.capsules {
            if c.fps <= 0.0 && c.frames.len() > 1 {
                return Err(WorldError::Invalid("capsule track needs fps > 0".into()));
            }
            for (k, cap) in c.capsules.iter().enumerate() {
                let start = c
                    .frames
                    .first()
                    .and_then(|f| f.get(k))
                    .copied()
                    .ok_or_else(|| {
                        WorldError::Invalid(format!("capsule '{}' has no frame 0 pose", cap.name))
                    })?;
                if c.frames.iter().any(|f| f.len() <= k) {
                    return Err(WorldError::Invalid(format!(
                        "capsule track frame missing pose for '{}'",
                        cap.name
                    )));
                }
                build.capsules.push(CapsuleSpec {
                    name: cap.name.clone(),
                    radius: cap.radius,
                    half_height: cap.half_height,
                    axis: cap.axis,
                    start,
                    friction: cap.friction,
                });
            }
        }
        let mut engine = Engine::with_options(world, &opts.profile, &build)?;
        let mut drive_map = Vec::new();
        for (n, col) in drive_map_names {
            let i = engine
                .index_of(&n)
                .ok_or_else(|| WorldError::NotFound(format!("driven body '{n}'")))?;
            drive_map.push((i, col));
        }
        if let Some(d) = &opts.drives {
            for &(i, col) in &drive_map {
                if let Some(p) = sample(d, col, 0.0) {
                    engine.teleport(i, p);
                }
            }
        }
        for iv in &opts.initial {
            let i = engine
                .index_of(&iv.body)
                .filter(|&i| i < engine.world_len())
                .ok_or_else(|| WorldError::NotFound(format!("body '{}'", iv.body)))?;
            if engine.bodies()[i].kind != BodyKind::Dynamic {
                return Err(WorldError::Invalid(format!(
                    "initial velocity on non-dynamic body '{}'",
                    iv.body
                )));
            }
            engine.set_velocity(i, iv.linvel, iv.angvel);
        }
        let capsule_base = engine.world_len();
        Ok(Self {
            engine,
            drives: opts.drives.clone(),
            drive_map,
            capsules: opts.capsules.clone(),
            capsule_base,
            fields: opts.fields.clone(),
            track_contacts: opts.contact_events,
            contact_eps: opts.contact_eps,
            impact_window: opts.impact_window,
            active: BTreeMap::new(),
            events: Vec::new(),
        })
    }

    /// One step: kinematic targets for the end of the step, forces, engine step, contacts.
    pub fn step(&mut self) {
        let t1 = (self.engine.steps() + 1) as f64 * self.engine.profile().dt;
        if let Some(d) = &self.drives {
            for &(i, col) in &self.drive_map {
                if let Some(p) = sample(d, col, t1) {
                    self.engine.set_kinematic_target(i, p);
                }
            }
        }
        if let Some(c) = &self.capsules {
            for k in 0..c.capsules.len() {
                let n = c.frames.len();
                let f = (t1 * c.fps).max(0.0);
                let i0 = (f.floor() as usize).min(n - 1);
                let i1 = (i0 + 1).min(n - 1);
                let p = lerp_pose(&c.frames[i0][k], &c.frames[i1][k], f - i0 as f64);
                self.engine.set_kinematic_target(self.capsule_base + k, p);
            }
        }
        self.engine.step(&self.fields);
        if self.track_contacts {
            self.update_contacts();
        }
    }

    fn update_contacts(&mut self) {
        let t = self.engine.time();
        let now = self.engine.touching(self.contact_eps);
        let ended: Vec<(usize, usize)> = self
            .active
            .keys()
            .filter(|k| !now.contains_key(k))
            .copied()
            .collect();
        for key in ended {
            self.active.remove(&key);
            let (a, b) = self.names(key);
            self.events.push(ContactEvent {
                t,
                a,
                b,
                point: V3::ZERO,
                normal: V3::ZERO,
                impulse: 0.0,
                began: false,
            });
        }
        for (key, s) in now {
            match self.active.get_mut(&key) {
                Some(ap) => {
                    if let Some(ei) = ap.event {
                        if t - ap.t0 <= self.impact_window + 1e-12 {
                            self.events[ei].impulse += s.impulse;
                        } else {
                            ap.event = None;
                        }
                    }
                }
                None => {
                    let (a, b) = self.names(key);
                    self.events.push(ContactEvent {
                        t,
                        a,
                        b,
                        point: s.point,
                        normal: s.normal,
                        impulse: s.impulse,
                        began: true,
                    });
                    self.active.insert(
                        key,
                        ActivePair {
                            event: Some(self.events.len() - 1),
                            t0: t,
                        },
                    );
                }
            }
        }
    }

    fn names(&self, key: (usize, usize)) -> (String, String) {
        let b = self.engine.bodies();
        (b[key.0].name.clone(), b[key.1].name.clone())
    }

    /// Poses of the world bodies.
    pub fn poses(&self) -> Vec<Pose> {
        (0..self.engine.world_len())
            .map(|i| self.engine.pose(i))
            .collect()
    }
}

/// Number of whole steps that cover `duration`.
pub(crate) fn steps_for(duration: f64, dt: f64) -> u64 {
    if duration <= 0.0 {
        return 0;
    }
    (duration / dt - 1e-9).ceil().max(0.0) as u64
}

/// Run the world for `opts.duration` seconds.
///
/// Output: poses of every world body (extra capsules excluded) at `opts.fps`, interpolated
/// between engine steps; contact begin/end events in time order; `Provenance::Simulated`.
pub fn simulate(world: &World, opts: &SimOptions) -> Result<Trajectory> {
    if !(opts.fps.is_finite() && opts.fps > 0.0) {
        return Err(WorldError::Invalid(format!(
            "output fps must be > 0, got {}",
            opts.fps
        )));
    }
    if !(opts.duration.is_finite() && opts.duration >= 0.0) {
        return Err(WorldError::Invalid(format!(
            "bad duration {}",
            opts.duration
        )));
    }
    let mut run = Runner::new(world, opts)?;
    let dt = opts.profile.dt;
    let n_frames = (opts.duration * opts.fps + 1e-9).floor() as usize + 1;
    let mut frames = Vec::with_capacity(n_frames);
    let mut prev = run.poses();
    let mut t_prev = 0.0;
    frames.push(prev.clone());
    let total = steps_for(opts.duration, dt);
    for _ in 0..total {
        run.step();
        let cur = run.poses();
        let t_cur = run.engine.time();
        while frames.len() < n_frames {
            let tj = frames.len() as f64 / opts.fps;
            if tj > t_cur + 1e-9 {
                break;
            }
            let a = ((tj - t_prev) / (t_cur - t_prev)).clamp(0.0, 1.0);
            let a = if (1.0 - a).abs() < 1e-9 { 1.0 } else { a };
            frames.push(
                prev.iter()
                    .zip(&cur)
                    .map(|(p0, p1)| lerp_pose(p0, p1, a))
                    .collect(),
            );
        }
        prev = cur;
        t_prev = t_cur;
    }
    while frames.len() < n_frames {
        frames.push(prev.clone());
    }
    Ok(Trajectory {
        fps: opts.fps,
        names: world.bodies.iter().map(|b| b.name.clone()).collect(),
        frames,
        events: run.events,
        how: Some(Provenance::Simulated {
            seed: opts.seed,
            dt,
        }),
    })
}
