//! Engine wrapper: Rapier state built from a [`World`].
//!
//! One rigid body per [`crate::types::Body`] (`Static` → fixed, `Dynamic` → dynamic,
//! `Kinematic` → kinematic position-based), one collider per body (a `Compound` shape becomes
//! one compound collider), and the body's mass, centre of mass and inertia passed **explicitly**
//! from `Body::mass` (the engine never derives them; see [`super::mass`]). Friction and
//! restitution come from `Body::material`, combined per contact pair as the static oracle
//! does (`world::materials`): geometric mean for friction, arithmetic mean for restitution.
//! Gravity is `WorldRules::gravity`.
//!
//! Solver settings follow `docs/world/research/R4_physics_engine.md` §0: the default
//! (`Simplified`) friction model, contact clustering on, one PGS and one stabilisation pass
//! per substep, and the profile table in [`SimProfile`].
//!
//! **Deviation from R4:** contact *recycling* is **off** by default (R4 kept it on after
//! measuring no effect on the incline test). Measured here (`accurate` profile): with
//! recycling on, a block on a plane tilting at 1°/s tipped at 34.5° instead of the analytic
//! 26.6° (stale contact anchors), and a 10-cube stack drifted 11.6 mm instead of 1.0 mm.
//! With recycling off both are within R4's tolerances. Clustering made no difference.

use std::collections::BTreeMap;
use std::sync::Arc;

use rapier3d_f64::parry::query::{cast_shapes, ShapeCastOptions};
use rapier3d_f64::prelude::{
    ActiveHooks, CoefficientCombineRule, Collider, ColliderBuilder, ColliderHandle, ColliderSet,
    ContactModificationContext, FrictionModel, PhysicsHooks, PhysicsWorld, RigidBodyBuilder,
    RigidBodyHandle, RigidBodySet, SharedShape, TriMeshFlags,
};

use super::forces::{drag_coefficient, BodyView, DragShape, ForceField, Wrench};
use super::mass::engine_mass_props;
use super::queries::quat_angle;
use crate::math::{Pose, Quat, M3, V3};
use crate::types::{Body, BodyKind, ColliderShape, TriMeshData, World, WorldRules};
use crate::{Result, WorldError};

/// Exact engine version string used in labels and provenance notes.
pub const ENGINE: &str = "rapier3d-f64@0.36.1";

/// Solver profile (R4 §0).
///
/// | profile | dt | substeps | h | contacts | use |
/// |---|---|---|---|---|---|
/// | `accurate` | 1/240 | 4 | 1/960 | 60 Hz, static 120 Hz | single answers, validation |
/// | `fast` | 1/60 | 4 | 1/240 | engine default 30 Hz, static 60 Hz | previews, throughput; **not** stability verdicts |
/// | `stiff-stack` | 1/60 | 8 | 1/480 | 60 Hz, static 120 Hz | ensembles (the dynamic oracle), tall stacks |
///
/// `fast` is too soft for stacks: unperturbed, it makes clear-cut stable offset stacks slide
/// or topple (see [`super::ensemble::EnsembleOptions::settle`]), so ensembles use `stiff-stack`.
///
/// Above 60 Hz the contacts are only stable with ≥ 8 substeps at 1/60 (R4 §2 iv).
#[derive(Clone, Debug, PartialEq)]
pub struct SimProfile {
    pub name: &'static str,
    /// Step, seconds. Poses, drives and forces are updated once per step.
    pub dt: f64,
    /// Solver substeps per step (`num_solver_iterations`); the integration step is `dt/substeps`.
    pub substeps: usize,
    /// Contact natural frequency, Hz (`None` = engine default 30 Hz).
    pub contact_hz: Option<f64>,
    /// Natural frequency of contacts with fixed bodies, Hz (`None` = engine default 60 Hz).
    pub static_contact_hz: Option<f64>,
    /// Let resting bodies sleep (needed to detect "settled"). A body is only *reported*
    /// asleep once its rest is confirmed (see [`Engine`] "Sleep and rest confirmation").
    pub can_sleep: bool,
    /// Smallest unbalanced acceleration, as a fraction of `|g|`, that the engine's sleep
    /// window must reveal: a body may start sleeping only after moving slower than
    /// `sleep_accel·|g|·0.5 s` for 0.5 s (≈ 0.0098 m/s on Earth instead of the engine's
    /// fixed 0.1 m/s). See [`Engine`].
    pub sleep_accel: f64,
    /// Rest confirmation tolerance, metres: a sleeping body is confirmed at rest only if its
    /// farthest point moved less than this over a full confirmation window (woken, simulated
    /// until it sleeps again). One tenth of the 1 cm rest threshold of the verdicts.
    pub rest_tolerance: f64,
    /// Gyroscopic torque `ω × Iω` on dynamic bodies.
    pub gyroscopic: bool,
    /// Enable continuous collision detection on dynamic bodies whose smallest collider
    /// half-extent is below this many metres (thin props tunnel otherwise).
    pub ccd_below: f64,
    /// Reuse contact manifolds between full narrow-phase updates. Off by default: it made
    /// slow tipping 8° late and stacks drift (see module docs).
    pub contact_recycling: bool,
    /// Drop speculative contacts that a swept test over the step proves cannot close
    /// (see [`SpeculativeGate`]). On in every profile.
    pub gate_speculative: bool,
}

impl SimProfile {
    pub fn accurate() -> Self {
        Self {
            name: "accurate",
            dt: 1.0 / 240.0,
            substeps: 4,
            contact_hz: Some(60.0),
            static_contact_hz: Some(120.0),
            can_sleep: true,
            sleep_accel: 2e-3,
            rest_tolerance: 1e-3,
            gyroscopic: true,
            ccd_below: 0.02,
            contact_recycling: false,
            gate_speculative: true,
        }
    }

    pub fn fast() -> Self {
        Self {
            name: "fast",
            dt: 1.0 / 60.0,
            substeps: 4,
            contact_hz: None,
            static_contact_hz: None,
            can_sleep: true,
            sleep_accel: 2e-3,
            rest_tolerance: 1e-3,
            gyroscopic: true,
            ccd_below: 0.02,
            contact_recycling: false,
            gate_speculative: true,
        }
    }

    pub fn stiff_stack() -> Self {
        Self {
            name: "stiff-stack",
            dt: 1.0 / 60.0,
            substeps: 8,
            contact_hz: Some(60.0),
            static_contact_hz: Some(120.0),
            can_sleep: true,
            sleep_accel: 2e-3,
            rest_tolerance: 1e-3,
            gyroscopic: true,
            ccd_below: 0.02,
            contact_recycling: false,
            gate_speculative: true,
        }
    }

    /// `accurate` with the step taken from `WorldRules::dt`.
    pub fn for_rules(rules: &WorldRules) -> Self {
        let mut p = Self::accurate();
        if rules.dt.is_finite() && rules.dt > 0.0 {
            p.dt = rules.dt;
        }
        p
    }

    pub fn with_dt(mut self, dt: f64) -> Self {
        self.dt = dt;
        self
    }

    pub fn without_sleep(mut self) -> Self {
        self.can_sleep = false;
        self
    }

    /// Integration step `dt / substeps`.
    pub fn h(&self) -> f64 {
        self.dt / self.substeps.max(1) as f64
    }

    /// e.g. `rapier3d-f64@0.36.1/accurate(dt=1/240,h=1/960)`.
    pub fn label(&self) -> String {
        format!(
            "{ENGINE}/{}(dt=1/{:.0},h=1/{:.0})",
            self.name,
            1.0 / self.dt,
            1.0 / self.h()
        )
    }

    fn validate(&self) -> Result<()> {
        if !(self.dt.is_finite() && self.dt > 0.0 && self.substeps >= 1) {
            return Err(WorldError::Invalid(format!(
                "bad sim profile: dt {} substeps {}",
                self.dt, self.substeps
            )));
        }
        Ok(())
    }
}

impl Default for SimProfile {
    fn default() -> Self {
        Self::accurate()
    }
}

/// An extra kinematic capsule (e.g. one limb of an animated character).
#[derive(Clone, Debug)]
pub struct CapsuleSpec {
    pub name: String,
    pub radius: f64,
    /// Half length of the capsule's core segment.
    pub half_height: f64,
    /// Segment axis in the capsule's local frame (unit).
    pub axis: V3,
    /// Pose at t = 0.
    pub start: Pose,
    pub friction: f64,
}

/// Extra construction options.
#[derive(Clone, Debug, Default)]
pub struct BuildOptions {
    /// Bodies to build as kinematic regardless of their declared kind (prescribed motion).
    pub force_kinematic: Vec<String>,
    /// Extra kinematic capsules appended after the world bodies.
    pub capsules: Vec<CapsuleSpec>,
}

/// One engine body (world body or extra capsule).
#[derive(Clone, Debug)]
pub struct EngineBody {
    pub name: String,
    /// Effective kind in the engine (a driven dynamic body becomes `Kinematic`).
    pub kind: BodyKind,
    pub handle: RigidBodyHandle,
    pub collider: ColliderHandle,
    pub mass: f64,
    pub com_local: V3,
    /// Inertia about the centre of mass, local axes (zero for non-dynamic bodies).
    pub inertia_local: M3,
    pub drag: DragShape,
    /// Rotationally symmetric collider (sphere): tilt is meaningless.
    pub symmetric: bool,
    /// Diagonal of the local collider bounding box, metres.
    pub extent: f64,
}

/// A touching collider pair after a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PairSample {
    /// Sum of normal impulses the solver applied over the last step, N·s.
    pub impulse: f64,
    /// Deepest contact point, world.
    pub point: V3,
    /// Unit normal from the lower-index body to the higher-index body.
    pub normal: V3,
    /// Signed separation of the deepest point (negative = penetration), metres.
    pub dist: f64,
}

/// Rapier state for one run.
///
/// # Sleep and rest confirmation
///
/// The engine puts a body to sleep (velocity zeroed, no longer simulated) after its
/// farthest point has moved slower than a threshold for 0.5 s. A body released at rest just
/// past an unstable balance (a box 0.05° past its tipping angle) accelerates from zero so
/// slowly that it stays under the engine's default threshold (0.1 m/s) for the whole window
/// and was frozen mid-topple at 27° with sleeping on (it falls to 90° with sleeping off).
/// Two measures, both on by default:
///
/// 1. **Gravity-scaled threshold.** The sleep speed is `sleep_accel·|g|·0.5 s` (0.0098 m/s on
///    Earth, 0.0016 m/s on the Moon), so any unbalanced acceleration above `sleep_accel·|g|`
///    (2e-3 g) leaves the window before it ends. Measured: the 0.05° and 0.1° topples then
///    complete on every profile; stacks still fall asleep, 0.02–0.15 s later.
/// 2. **Rest confirmation.** Each time a body falls asleep unconfirmed, its farthest-point
///    motion since the previous window start (its pose at t = 0, then at each sleep) is
///    measured. It is confirmed at rest, and only then reported asleep
///    ([`Self::is_sleeping`]), when that motion is below `REST_NOISE` (1 µm), or below
///    `rest_tolerance` (1 mm) **and** not larger than over the previous window. Otherwise it
///    is woken at once and the window repeats from the new pose. Sleeping zeroes the
///    velocity, so each window starts from rest: a settling body's motion shrinks from window
///    to window (measured on resting stacks: 2e-5 → 2e-7 → 2e-9 m on `accurate`, 9e-4 →
///    1e-4 → 1e-5 m on `fast`), while an unstable balance grows by `cosh(λ·0.5 s)` per window
///    (×8.9 for a 0.2 × 0.4 m box, λ = 5.7/s). Bodies are therefore declared at rest only in
///    equilibrium, to within the balance offset that moves less than 1 µm in a window
///    (2.7e-7 rad for that box). Cost: usually one extra 0.5 s window per settle; none when
///    the placement does not move at all.
/// 3. **Bounded motion.** The engine has no rolling resistance, so a ball in a bowl rolls
///    back and forth for ever (measured: 3 cm amplitude, peaks not decaying over 10 s);
///    measure 1 alone never lets it sleep. The awake bodies are also put to sleep, all at
///    once as the engine does with an island (freezing one box of a swaying stack jolts the
///    rest: measured, a 10-box `fast` stack then collapsed), when for each of them over its
///    last four 0.5 s windows its centre of mass stayed within `BOUNDED_REGION` (5 cm), its
///    farthest-point speed stayed below `BOUNDED_SPEED` (0.3 m/s) and the later two windows'
///    peak is at most `BOUNDED_GROWTH` (1.1) × the earlier two's: an unstable balance grows
///    ×8.9 per window and a slide from rest ×1.5, so neither qualifies. Such a sleep is then
///    confirmed as in measure 2 with `BOUNDED_REGION` as the tolerance: the first is never
///    confirmed (the body restarts from rest where it is, which sends an unstable body away),
///    a second one is when the motion since the restart is within 5 cm and not growing. The
///    frozen pose is within the oscillation's amplitude of the well's bottom (measured: the
///    bowl ball rests 1 mm from it at 3.5 s; the old default threshold froze it 1.9 cm up
///    the side mid-swing). Off while a kinematic body moves (motion there is prescribed) and
///    with sleeping off. Spheres' rotation does not count as motion in either confirmation.
pub struct Engine {
    phys: PhysicsWorld,
    gate: SpeculativeGate,
    bodies: Vec<EngineBody>,
    n_world: usize,
    rules: WorldRules,
    profile: SimProfile,
    steps: u64,
    /// Per body: start pose of the running confirmation window (the rest pose at t = 0, then
    /// the pose at each unconfirmed sleep).
    probe: Vec<Option<Pose>>,
    /// Per body: farthest-point motion over the previous window.
    last_moved: Vec<Option<f64>>,
    /// Per body: asleep and confirmed at rest.
    confirmed: Vec<bool>,
    /// Per body: motion windows of the bounded-motion test (see the type docs).
    watch: Vec<MotionWatch>,
    /// Per body: put to sleep by the bounded-motion test (confirmed with `BOUNDED_REGION`).
    bounded: Vec<bool>,
}

impl Engine {
    pub fn new(world: &World, profile: &SimProfile) -> Result<Self> {
        Self::with_options(world, profile, &BuildOptions::default())
    }

    pub fn with_options(world: &World, profile: &SimProfile, opts: &BuildOptions) -> Result<Self> {
        profile.validate()?;
        for n in &opts.force_kinematic {
            match world.body(n) {
                None => return Err(WorldError::NotFound(format!("driven body '{n}'"))),
                Some(b) if b.kind == BodyKind::Static => {
                    return Err(WorldError::Invalid(format!(
                        "body '{n}' is static and cannot be driven"
                    )))
                }
                Some(_) => {}
            }
        }
        let mut phys = PhysicsWorld::new();
        phys.gravity = world.rules.gravity;
        let ip = &mut phys.integration_parameters;
        ip.dt = profile.dt;
        ip.num_solver_iterations = profile.substeps;
        ip.friction_model = FrictionModel::Simplified;
        ip.contact_recycling = profile.contact_recycling;
        if let Some(hz) = profile.contact_hz {
            ip.contact_softness.natural_frequency = hz;
        }
        if let Some(hz) = profile.static_contact_hz {
            ip.static_contact_softness.natural_frequency = hz;
        }

        let mut bodies = Vec::with_capacity(world.bodies.len() + opts.capsules.len());
        for (i, b) in world.bodies.iter().enumerate() {
            let kind = if opts.force_kinematic.iter().any(|n| n == &b.name) {
                BodyKind::Kinematic
            } else {
                b.kind
            };
            bodies.push(insert_body(&mut phys, profile, i, b, kind)?);
        }
        for (k, c) in opts.capsules.iter().enumerate() {
            bodies.push(insert_capsule(&mut phys, world.bodies.len() + k, c)?);
        }
        let n_bodies = bodies.len();
        let probe = bodies
            .iter()
            .map(|b| Some(*phys.bodies[b.handle].position()))
            .collect();
        let gate = SpeculativeGate {
            enabled: profile.gate_speculative,
            dt: profile.dt,
            substeps: profile.substeps,
            gravity: world.rules.gravity,
            keep_within: SpeculativeGate::KEEP_WITHIN,
        };
        Ok(Self {
            phys,
            gate,
            bodies,
            n_world: world.bodies.len(),
            rules: world.rules.clone(),
            profile: profile.clone(),
            steps: 0,
            probe,
            last_moved: vec![None; n_bodies],
            confirmed: vec![false; n_bodies],
            watch: vec![MotionWatch::default(); n_bodies],
            bounded: vec![false; n_bodies],
        })
    }

    pub fn profile(&self) -> &SimProfile {
        &self.profile
    }
    pub fn rules(&self) -> &WorldRules {
        &self.rules
    }
    /// Number of world bodies (extra capsules come after them).
    pub fn world_len(&self) -> usize {
        self.n_world
    }
    pub fn bodies(&self) -> &[EngineBody] {
        &self.bodies
    }
    pub fn index_of(&self, name: &str) -> Option<usize> {
        self.bodies.iter().position(|b| b.name == name)
    }
    pub fn steps(&self) -> u64 {
        self.steps
    }
    /// Simulated time, seconds (`steps · dt`, no accumulated rounding).
    pub fn time(&self) -> f64 {
        self.steps as f64 * self.profile.dt
    }
    /// Escape hatch for tests and future features (joints): the raw engine.
    pub fn physics(&self) -> &PhysicsWorld {
        &self.phys
    }
    pub fn physics_mut(&mut self) -> &mut PhysicsWorld {
        &mut self.phys
    }

    pub fn pose(&self, i: usize) -> Pose {
        *self.phys.bodies[self.bodies[i].handle].position()
    }
    pub fn com_world(&self, i: usize) -> V3 {
        self.pose(i).transform_point(self.bodies[i].com_local)
    }
    pub fn linvel(&self, i: usize) -> V3 {
        self.phys.bodies[self.bodies[i].handle].linvel()
    }
    pub fn angvel(&self, i: usize) -> V3 {
        self.phys.bodies[self.bodies[i].handle].angvel()
    }
    /// Asleep and confirmed at rest (an unconfirmed sleeper is woken in the same step).
    pub fn is_sleeping(&self, i: usize) -> bool {
        self.phys.bodies[self.bodies[i].handle].is_sleeping()
    }
    /// Speed of the body's fastest bounding-box point: `|v| + |ω|·extent/2`.
    pub fn point_speed(&self, i: usize) -> f64 {
        self.linvel(i).length() + self.angvel(i).length() * 0.5 * self.bodies[i].extent
    }

    /// Set initial (or current) velocities of a dynamic body, wakes it.
    pub fn set_velocity(&mut self, i: usize, lin: V3, ang: V3) {
        let rb = &mut self.phys.bodies[self.bodies[i].handle];
        rb.set_linvel(lin, true);
        rb.set_angvel(ang, true);
    }

    /// Move a body instantly (no velocity change). Use before the first step only.
    pub fn teleport(&mut self, i: usize, pose: Pose) {
        self.phys.bodies[self.bodies[i].handle].set_position(pose, true);
    }

    /// Pose a kinematic body must reach at the end of the next step.
    pub fn set_kinematic_target(&mut self, i: usize, pose: Pose) {
        self.phys.bodies[self.bodies[i].handle].set_next_kinematic_position(pose);
    }

    /// Kinetic + gravitational potential energy of one dynamic body (zero potential at the
    /// world origin, measured along `up_of(gravity)`).
    pub fn energy(&self, i: usize) -> f64 {
        let rb = &self.phys.bodies[self.bodies[i].handle];
        let m = self.bodies[i].mass;
        let v = rb.linvel();
        let w = rb.angvel();
        let ke_lin = 0.5 * m * v.length_squared();
        let wl = self.pose(i).rotation.inverse() * w;
        let ke_rot = 0.5 * wl.dot(self.bodies[i].inertia_local * wl);
        let pe = -m * self.rules.gravity.dot(self.com_world(i));
        ke_lin + ke_rot + pe
    }

    /// Advance one step: apply world-rule forces (drag, wind) and `fields`, then step.
    pub fn step(&mut self, fields: &[Arc<dyn ForceField>]) {
        let t = self.time();
        let rho = self.rules.air_density;
        let wind = self.rules.wind;
        let dt = self.profile.dt;
        for i in 0..self.bodies.len() {
            if self.bodies[i].kind != BodyKind::Dynamic {
                continue;
            }
            let eb = &self.bodies[i];
            let rb = &self.phys.bodies[eb.handle];
            let pose = *rb.position();
            let view = BodyView {
                index: i,
                name: &eb.name,
                kind: eb.kind,
                pose,
                com_world: pose.transform_point(eb.com_local),
                linvel: rb.linvel(),
                angvel: rb.angvel(),
                mass: eb.mass,
            };
            let mut w = Wrench::default();
            if rho > 0.0 {
                w.force += eb.drag.force(&pose, view.linvel, wind, rho, eb.mass, dt);
            }
            for f in fields {
                if let Some(x) = f.wrench(t, &view) {
                    w.force += x.force;
                    w.torque += x.torque;
                }
            }
            let rb = &mut self.phys.bodies[self.bodies[i].handle];
            rb.reset_forces(false);
            rb.reset_torques(false);
            if w.force != V3::ZERO {
                rb.add_force(w.force, true);
            }
            if w.torque != V3::ZERO {
                rb.add_torque(w.torque, true);
            }
        }
        self.phys.step_with_events(&self.gate, &());
        self.steps += 1;
        self.watch_bounded();
        self.confirm_rest();
    }

    /// Bounded-motion test (see the type docs): puts the awake bodies to sleep once each one's
    /// motion over its last `BOUNDED_WINDOWS` windows is slow, confined and not growing.
    fn watch_bounded(&mut self) {
        if !self.profile.can_sleep {
            return;
        }
        let t = self.time();
        let dt = self.profile.dt;
        // Bodies may be carried by a moving kinematic body (a driven prop, a character's
        // capsule): motion there is prescribed, not decaying. Such scenes keep only the
        // engine's own sleep test.
        let driven = (0..self.bodies.len()).any(|i| {
            self.bodies[i].kind == BodyKind::Kinematic && {
                let rb = &self.phys.bodies[self.bodies[i].handle];
                rb.linvel() != V3::ZERO || rb.angvel() != V3::ZERO
            }
        });
        for i in 0..self.bodies.len() {
            if self.bodies[i].kind != BodyKind::Dynamic {
                continue;
            }
            let h = self.bodies[i].handle;
            let c = self.com_world(i);
            if self.phys.bodies[h].is_sleeping() {
                self.watch[i].restart(t, c, true);
                continue;
            }
            let speed = self.point_speed(i);
            let window = self.phys.bodies[h].activation().time_until_sleep;
            let w = &mut self.watch[i];
            w.peak = w.peak.max(speed);
            w.lo = w.lo.min(c);
            w.hi = w.hi.max(c);
            if t - w.start < window - 0.5 * dt {
                continue;
            }
            w.past.push((w.peak, w.lo, w.hi));
            if w.past.len() > BOUNDED_WINDOWS {
                w.past.remove(0);
            }
            let fire = w.past.len() == BOUNDED_WINDOWS && {
                let (early, late) = w.past.split_at(BOUNDED_WINDOWS / 2);
                let peak = |s: &[(f64, V3, V3)]| s.iter().fold(0.0f64, |m, x| m.max(x.0));
                let (lo, hi) = w
                    .past
                    .iter()
                    .fold((w.past[0].1, w.past[0].2), |(lo, hi), x| {
                        (lo.min(x.1), hi.max(x.2))
                    });
                peak(late) < BOUNDED_SPEED
                    && peak(late) <= BOUNDED_GROWTH * peak(early)
                    && (hi - lo).length() <= BOUNDED_REGION
            };
            w.restart(t, c, false);
            w.ready = fire;
        }
        // All awake bodies at once, as the engine sleeps a whole island: freezing one body
        // of a moving group (a swaying stack) would jolt the others.
        let awake: Vec<usize> = (0..self.bodies.len())
            .filter(|&i| {
                self.bodies[i].kind == BodyKind::Dynamic
                    && !self.phys.bodies[self.bodies[i].handle].is_sleeping()
            })
            .collect();
        if driven || awake.is_empty() || !awake.iter().all(|&i| self.watch[i].ready) {
            return;
        }
        for i in awake {
            self.phys.bodies[self.bodies[i].handle].sleep();
            self.bounded[i] = true;
            self.watch[i].ready = false;
        }
    }

    /// Rest confirmation (see the type docs): runs after every engine step.
    fn confirm_rest(&mut self) {
        for i in 0..self.bodies.len() {
            if self.bodies[i].kind != BodyKind::Dynamic {
                continue;
            }
            let h = self.bodies[i].handle;
            if !self.phys.bodies[h].is_sleeping() {
                if self.confirmed[i] {
                    // Woken by the engine (contact, or a neighbour in its island woken for
                    // confirmation): confirm afresh from here. The confirmed window's motion
                    // stays the reference, so a body that keeps still is confirmed again at
                    // its next sleep instead of waiting for its island to pass together.
                    self.confirmed[i] = false;
                    self.probe[i] = Some(self.pose(i));
                }
                continue;
            }
            if self.confirmed[i] {
                continue;
            }
            let now = self.pose(i);
            let turn = if self.bodies[i].symmetric {
                0.0
            } else {
                0.5 * self.bodies[i].extent
            };
            let moved = self.probe[i].map_or(f64::INFINITY, |p0| {
                (now.translation - p0.translation).length()
                    + quat_angle(p0.rotation.inverse() * now.rotation) * turn
            });
            let not_growing = self.last_moved[i].is_some_and(|m| moved <= m);
            let tolerance = if self.bounded[i] {
                BOUNDED_REGION
            } else {
                self.profile.rest_tolerance
            };
            self.bounded[i] = false;
            if moved < REST_NOISE || (moved < tolerance && not_growing) {
                self.confirmed[i] = true;
                self.last_moved[i] = Some(moved);
            } else {
                self.last_moved[i] = moved.is_finite().then_some(moved);
                self.probe[i] = Some(now);
                self.phys.bodies[h].wake_up(true);
            }
        }
    }

    /// Snapshot of the whole engine state (physics sets and the rest-confirmation
    /// bookkeeping) for [`Self::restore`]. Pure copy; stepping is unaffected.
    pub fn checkpoint(&self) -> EngineCheckpoint {
        let p = &self.phys;
        EngineCheckpoint {
            islands: p.islands.clone(),
            broad_phase: p.broad_phase.clone(),
            narrow_phase: p.narrow_phase.clone(),
            bodies: p.bodies.clone(),
            colliders: p.colliders.clone(),
            impulse_joints: p.impulse_joints.clone(),
            multibody_joints: p.multibody_joints.clone(),
            soft_bodies: p.soft_bodies.clone(),
            ccd_solver: p.ccd_solver.clone(),
            steps: self.steps,
            probe: self.probe.clone(),
            last_moved: self.last_moved.clone(),
            confirmed: self.confirmed.clone(),
            watch: self.watch.clone(),
            bounded: self.bounded.clone(),
        }
    }

    /// Puts the engine back in the state of `cp` (taken from this engine). The pipelines'
    /// workspaces are recreated.
    pub fn restore(&mut self, cp: &EngineCheckpoint) {
        let p = &mut self.phys;
        p.islands = cp.islands.clone();
        p.broad_phase = cp.broad_phase.clone();
        p.narrow_phase = cp.narrow_phase.clone();
        p.bodies = cp.bodies.clone();
        p.colliders = cp.colliders.clone();
        p.impulse_joints = cp.impulse_joints.clone();
        p.multibody_joints = cp.multibody_joints.clone();
        p.soft_bodies = cp.soft_bodies.clone();
        p.ccd_solver = cp.ccd_solver.clone();
        p.physics_pipeline = rapier3d_f64::prelude::PhysicsPipeline::new();
        p.collision_pipeline = rapier3d_f64::prelude::CollisionPipeline::new();
        self.steps = cp.steps;
        self.probe = cp.probe.clone();
        self.last_moved = cp.last_moved.clone();
        self.confirmed = cp.confirmed.clone();
        self.watch = cp.watch.clone();
        self.bounded = cp.bounded.clone();
    }

    /// Collider pairs touching in the last step: the solver applied a normal impulse between
    /// them, or some contact point has separation ≤ `eps`. Keyed by
    /// `(lower body index, higher body index)`.
    pub fn touching(&self, eps: f64) -> BTreeMap<(usize, usize), PairSample> {
        let mut out = BTreeMap::new();
        for pair in self.phys.contact_pairs() {
            let (Some(c1), Some(c2)) = (
                self.phys.colliders.get(pair.collider1),
                self.phys.colliders.get(pair.collider2),
            ) else {
                continue;
            };
            let (i1, i2) = (c1.user_data as usize, c2.user_data as usize);
            // Soft-body colliders (see `sim::soft`) carry no engine body index.
            if i1 >= self.bodies.len() || i2 >= self.bodies.len() {
                continue;
            }
            let mut best: Option<(f64, V3, V3)> = None;
            for m in pair.manifolds() {
                for p in &m.points {
                    if best.as_ref().is_some_and(|b| b.0 <= p.dist) {
                        continue;
                    }
                    let local = m
                        .subshape_poses
                        .as_ref()
                        .and_then(|s| s.pos1)
                        .map_or(p.local_p1, |sp| sp.transform_point(p.local_p1));
                    best = Some((p.dist, c1.position().transform_point(local), m.data.normal));
                }
            }
            let Some((dist, point, normal)) = best else {
                continue;
            };
            let impulse = pair.total_impulse_magnitude();
            if !(impulse > 0.0 || dist <= eps) {
                continue;
            }
            let (key, normal) = if i1 <= i2 {
                ((i1, i2), normal)
            } else {
                ((i2, i1), -normal)
            };
            out.insert(
                key,
                PairSample {
                    impulse,
                    point,
                    normal,
                    dist,
                },
            );
        }
        out
    }
}

/// Full engine state captured by [`Engine::checkpoint`].
#[derive(Clone)]
pub struct EngineCheckpoint {
    islands: rapier3d_f64::prelude::IslandManager,
    broad_phase: rapier3d_f64::prelude::BroadPhaseBvh,
    narrow_phase: rapier3d_f64::prelude::NarrowPhase,
    bodies: RigidBodySet,
    colliders: ColliderSet,
    impulse_joints: rapier3d_f64::prelude::ImpulseJointSet,
    multibody_joints: rapier3d_f64::prelude::MultibodyJointSet,
    soft_bodies: rapier3d_f64::prelude::SoftBodySet,
    ccd_solver: rapier3d_f64::prelude::CCDSolver,
    steps: u64,
    probe: Vec<Option<Pose>>,
    last_moved: Vec<Option<f64>>,
    confirmed: Vec<bool>,
    watch: Vec<MotionWatch>,
    bounded: Vec<bool>,
}

/// Gate on speculative contacts (engine hook, run on every contact manifold of a pair with a
/// dynamic body, once per step, before the solver sees it).
///
/// **Why.** Rapier emits a solver contact for every point closer than its prediction
/// distance (2 cm) and solves it with a separation that is *linearised*: the contact normal
/// and the two contact points are frozen at the start of the step and the separation is
/// tracked along that frozen normal through the substeps. Near a convex edge or vertex the
/// frozen plane lies outside the true surface, so a body sliding or falling *past* the edge
/// sees its linearised separation go negative although the true gap never closes, and the
/// solver pushes it sideways along the frozen normal. Measured (`accurate`, sphere r 3 cm
/// falling 0.4 m past a box edge): 0.39–0.85 m/s sideways for gaps of 0.25–2 mm, nothing at
/// ≥ 3 mm; the same with a box or a trimesh collider, and with the prediction distance cut
/// to 2 mm (0.33–0.40 m/s), so neither the collider type nor the prediction distance is the
/// cause.
///
/// **What.** A manifold whose solver contacts all have separation ≤ [`Self::KEEP_WITHIN`]
/// (touching or penetrating; every resting contact) is never touched. Otherwise the pair is
/// swept over the coming step (a linear shape cast of both colliders with their predicted
/// mean velocities `v + a·dt·(n+1)/2n`, `a` = gravity plus user force per mass, over `dt`);
/// when the shapes cannot come within `KEEP_WITHIN + margins` of each other the speculative
/// points (separation > `KEEP_WITHIN`) are dropped. The margins bound what a linear sweep
/// ignores: rotation (`|ω|·dt·r`, `r` the collider's farthest point from the centre of mass)
/// and the curvature of the gravity parabola (`|a|·dt²/8`). Pairs with a kinematic body are
/// never gated (its motion over the step is prescribed, not predictable from velocity).
///
/// **Limit.** Velocity changes caused *during* the step by other contacts are not predicted,
/// so a body knocked towards a surface it was not approaching can penetrate it by at most
/// `Δv·dt` before the (non-speculative) contact pushes it out on the next step; thin fast
/// bodies keep CCD (`ccd_below`), which does not use speculative contacts.
struct SpeculativeGate {
    enabled: bool,
    dt: f64,
    substeps: usize,
    gravity: V3,
    keep_within: f64,
}

/// Free-flight motion of one collider over a step, as the integrator will produce it.
struct Flight {
    /// Collider pose at the start of the step.
    pose: Pose,
    /// Centre of mass (world) at the start of the step.
    com: V3,
    v: V3,
    /// Linear acceleration (gravity and user force).
    a: V3,
    w: V3,
    /// Farthest point of the collider from the centre of mass.
    r: f64,
}

impl Flight {
    /// Pose after time `t` of free flight with velocity updated every `h` (semi-implicit
    /// substeps): `x(kh) = x0 + v·kh + a·h²·k(k+1)/2`, rotation about the centre of mass at
    /// constant `ω`.
    fn pose_at(&self, k: usize, h: f64) -> Pose {
        let kf = k as f64;
        let t = kf * h;
        let dx = self.v * t + self.a * (h * h * kf * (kf + 1.0) * 0.5);
        let ang = self.w * t;
        let q = match ang.try_normalize() {
            Some(axis) => Quat::from_axis_angle(axis, ang.length()),
            None => Quat::IDENTITY,
        };
        let rel = self.pose.translation - self.com;
        Pose::from_parts(
            self.com + dx + q * rel,
            (q * self.pose.rotation).normalize(),
        )
    }
}

impl SpeculativeGate {
    /// Separations at or below this are contacts, not predictions, and are always kept (m).
    pub const KEEP_WITHIN: f64 = 1e-4;

    /// Free flight of one collider; `None` = motion not predictable (kinematic): keep.
    fn flight(&self, bodies: &RigidBodySet, co: &Collider) -> Option<Flight> {
        let pose = *co.position();
        let fixed = |pose: Pose| Flight {
            pose,
            com: pose.translation,
            v: V3::ZERO,
            a: V3::ZERO,
            w: V3::ZERO,
            r: 0.0,
        };
        let Some(h) = co.parent() else {
            return Some(fixed(pose));
        };
        let rb = bodies.get(h)?;
        // Kinematic motion is prescribed and a soft body's surface deforms: neither is
        // predictable from the body's velocity, so their contacts are kept.
        if rb.is_kinematic() || rb.is_soft_frame() {
            return None;
        }
        if !rb.is_dynamic() {
            return Some(fixed(pose));
        }
        let mut a = self.gravity * rb.gravity_scale();
        let m = rb.mass();
        if m > 0.0 {
            a += rb.user_force() / m;
        }
        let com = rb.center_of_mass();
        let aabb = co.compute_aabb();
        let r = (aabb.mins - com)
            .abs()
            .max((aabb.maxs - com).abs())
            .length();
        Some(Flight {
            pose,
            com,
            v: rb.linvel(),
            a,
            w: rb.angvel(),
            r,
        })
    }

    /// Linear sweep of the pair from substep `k0` over `k` substeps (`(k0, k)`) of length
    /// `h`: chord velocities, margins for rotation and for the chord's deviation from the path.
    fn sweep(
        &self,
        (f1, co1): (&Flight, &Collider),
        (f2, co2): (&Flight, &Collider),
        (k0, k): (usize, usize),
        h: f64,
    ) -> bool {
        let span = k as f64 * h;
        let (p1a, p1b) = (f1.pose_at(k0, h), f1.pose_at(k0 + k, h));
        let (p2a, p2b) = (f2.pose_at(k0, h), f2.pose_at(k0 + k, h));
        // Centre-of-mass chord velocities; rotation over the span goes into the margin.
        let c1 = |p: &Pose| p.transform_point(p1a.inverse_transform_point(f1.com));
        let c2 = |p: &Pose| p.transform_point(p2a.inverse_transform_point(f2.com));
        let v1 = (c1(&p1b) - c1(&p1a)) / span;
        let v2 = (c2(&p2b) - c2(&p2a)) / span;
        // The integrator's path is a polyline through `x_j = x0 + v·jh + a·h²·j(j+1)/2`; its
        // largest offset from the chord over `k` substeps is `|a|·h²·⌊k/2⌋·⌈k/2⌉/2` (zero for
        // one substep). Rotation about the centre of mass moves a point by at most `|ω|·span·r`.
        let off = (h * h * (k / 2) as f64 * k.div_ceil(2) as f64) * 0.5;
        let bend = |f: &Flight| f.a.length() * off + f.w.length() * span * f.r;
        let opts = ShapeCastOptions {
            max_time_of_impact: span,
            target_distance: self.keep_within + bend(f1) + bend(f2),
            stop_at_penetration: true,
            compute_impact_geometry_on_penetration: false,
        };
        // An unsupported shape pair counts as touching (no claim without a sweep).
        !matches!(
            cast_shapes(&p1a, v1, co1.shape(), &p2a, v2, co2.shape(), opts),
            Ok(None)
        )
    }

    /// Can colliders `c1` and `c2` come within `keep_within` of each other during the step?
    /// One sweep over the whole step first; only when it cannot rule contact out, one sweep
    /// per substep (the integrator's exact piecewise-linear path).
    fn may_touch(
        &self,
        bodies: &RigidBodySet,
        colliders: &ColliderSet,
        c1: ColliderHandle,
        c2: ColliderHandle,
    ) -> bool {
        let (Some(co1), Some(co2)) = (colliders.get(c1), colliders.get(c2)) else {
            return true;
        };
        let (Some(f1), Some(f2)) = (self.flight(bodies, co1), self.flight(bodies, co2)) else {
            return true;
        };
        let n = self.substeps.max(1);
        let h = self.dt / n as f64;
        let (a, b) = ((&f1, co1), (&f2, co2));
        if !self.sweep(a, b, (0, n), h) {
            return false;
        }
        n == 1 || (0..n).any(|k| self.sweep(a, b, (k, 1), h))
    }
}

impl PhysicsHooks for SpeculativeGate {
    fn modify_solver_contacts(&self, ctx: &mut ContactModificationContext) {
        if !self.enabled {
            return;
        }
        let speculative = ctx
            .rigid()
            .is_some_and(|m| m.solver_contacts.iter().any(|c| c.dist > self.keep_within));
        if !speculative || self.may_touch(ctx.bodies, ctx.colliders, ctx.collider1, ctx.collider2) {
            return;
        }
        let keep = self.keep_within;
        if let Some(m) = ctx.rigid_mut() {
            m.solver_contacts.retain(|c| c.dist <= keep);
        }
    }
}

/// Farthest-point motion over a confirmation window below which a body counts as unmoved
/// (solver noise; measured windows on resting stacks fall to 1e-9 m within two windows).
const REST_NOISE: f64 = 1e-6;

/// Lowest sleep threshold (engine units, m/s): bodies in (near-)zero gravity can still sleep.
const SLEEP_SPEED_FLOOR: f64 = 5e-4;

/// Bounded-motion test: number of consecutive windows (0.5 s each) examined.
const BOUNDED_WINDOWS: usize = 4;
/// Bounded-motion test: highest farthest-point speed in the later half, m/s.
const BOUNDED_SPEED: f64 = 0.3;
/// Bounded-motion test: the later half's peak speed may exceed the earlier half's by this
/// factor at most (an unstable balance grows ×8.9 per window, a slide from rest ×1.5).
const BOUNDED_GROWTH: f64 = 1.1;
/// Bounded-motion test: largest extent of the centre of mass's path over the windows, and
/// the confirmation tolerance after a bounded-motion sleep, metres.
const BOUNDED_REGION: f64 = 0.05;

/// Motion windows of one body for the bounded-motion test.
#[derive(Clone, Debug, Default)]
struct MotionWatch {
    /// Start time, peak farthest-point speed and centre-of-mass bounds of the running window.
    start: f64,
    peak: f64,
    lo: V3,
    hi: V3,
    /// Completed windows, oldest first: `(peak, lo, hi)`.
    past: Vec<(f64, V3, V3)>,
    /// The last completed window passed the test.
    ready: bool,
}

impl MotionWatch {
    fn restart(&mut self, t: f64, com: V3, forget: bool) {
        self.start = t;
        self.peak = 0.0;
        self.lo = com;
        self.hi = com;
        if forget {
            self.past.clear();
            self.ready = false;
        }
    }
}

fn insert_body(
    phys: &mut PhysicsWorld,
    profile: &SimProfile,
    index: usize,
    b: &Body,
    kind: BodyKind,
) -> Result<EngineBody> {
    let shape = shared_shape(&b.collider, &b.mesh, &b.name)?;
    let aabb = shape.compute_local_aabb();
    let half = (aabb.maxs - aabb.mins) * 0.5;
    let extent = (aabb.maxs - aabb.mins).length();
    let sphere_r = match b.collider {
        ColliderShape::Sphere { r } => Some(r),
        _ => None,
    };
    let rb = match kind {
        BodyKind::Static => RigidBodyBuilder::fixed(),
        BodyKind::Kinematic => RigidBodyBuilder::kinematic_position_based(),
        BodyKind::Dynamic => RigidBodyBuilder::dynamic()
            .can_sleep(profile.can_sleep)
            .gyroscopic_forces_enabled(profile.gyroscopic)
            .ccd_enabled(half.min_element() < profile.ccd_below),
    }
    .pose(b.rest)
    .user_data(index as u128);
    let mut cb = ColliderBuilder::new(shape)
        .friction(b.material.friction)
        .restitution(b.material.restitution)
        .friction_combine_rule(CoefficientCombineRule::GeometricMean)
        .restitution_combine_rule(CoefficientCombineRule::Average)
        .user_data(index as u128);
    if kind == BodyKind::Dynamic && profile.gate_speculative {
        // Every pair with a dynamic body passes through the speculative-contact gate.
        cb = cb.active_hooks(ActiveHooks::MODIFY_SOLVER_CONTACTS);
    }
    let (mass, com_local, inertia_local) = if kind == BodyKind::Dynamic {
        cb = cb.mass_properties(engine_mass_props(&b.name, &b.mass)?);
        (b.mass.mass, b.mass.com_local, b.mass.inertia_local)
    } else {
        cb = cb.density(0.0);
        (0.0, b.mass.com_local, M3::ZERO)
    };
    let (handle, collider) = phys.insert(rb, cb);
    if kind == BodyKind::Dynamic {
        // The engine's sleep test is `drift·0.5 < threshold·dt` per step for 0.5 s, i.e. a
        // farthest-point speed below 2·threshold; see `SimProfile::sleep_accel`.
        let act = phys.bodies[handle].activation_mut();
        let v = profile.sleep_accel * phys.gravity.length() * act.time_until_sleep;
        act.normalized_linear_threshold = (0.5 * v).max(SLEEP_SPEED_FLOOR);
    }
    Ok(EngineBody {
        name: b.name.clone(),
        kind,
        handle,
        collider,
        mass,
        com_local,
        inertia_local,
        drag: DragShape {
            cd: drag_coefficient(&b.collider),
            half,
            sphere_r,
        },
        symmetric: sphere_r.is_some(),
        extent,
    })
}

fn insert_capsule(phys: &mut PhysicsWorld, index: usize, c: &CapsuleSpec) -> Result<EngineBody> {
    if !(c.radius > 0.0 && c.half_height >= 0.0) {
        return Err(WorldError::Invalid(format!(
            "capsule '{}' needs radius > 0 and half_height >= 0",
            c.name
        )));
    }
    let axis = c.axis.try_normalize().unwrap_or(V3::Z);
    let shape = SharedShape::capsule(-axis * c.half_height, axis * c.half_height, c.radius);
    let aabb = shape.compute_local_aabb();
    let rb = RigidBodyBuilder::kinematic_position_based()
        .pose(c.start)
        .user_data(index as u128);
    let cb = ColliderBuilder::new(shape)
        .friction(c.friction)
        .friction_combine_rule(CoefficientCombineRule::GeometricMean)
        .density(0.0)
        .user_data(index as u128);
    let (handle, collider) = phys.insert(rb, cb);
    Ok(EngineBody {
        name: c.name.clone(),
        kind: BodyKind::Kinematic,
        handle,
        collider,
        mass: 0.0,
        com_local: V3::ZERO,
        inertia_local: M3::ZERO,
        drag: DragShape {
            cd: 0.82,
            half: (aabb.maxs - aabb.mins) * 0.5,
            sphere_r: None,
        },
        symmetric: false,
        extent: (aabb.maxs - aabb.mins).length(),
    })
}

/// Engine shape for a collider description. `TriMesh` uses the body's mesh.
pub fn shared_shape(
    shape: &ColliderShape,
    mesh: &Arc<TriMeshData>,
    name: &str,
) -> Result<SharedShape> {
    match shape {
        ColliderShape::Compound(parts) => {
            let mut flat = Vec::new();
            flatten(parts, Pose::IDENTITY, mesh, name, &mut flat)?;
            if flat.is_empty() {
                return Err(WorldError::Invalid(format!(
                    "body '{name}': empty compound"
                )));
            }
            Ok(SharedShape::compound(flat))
        }
        other => leaf_shape(other, mesh, name),
    }
}

fn flatten(
    parts: &[(Pose, ColliderShape)],
    parent: Pose,
    mesh: &Arc<TriMeshData>,
    name: &str,
    out: &mut Vec<(Pose, SharedShape)>,
) -> Result<()> {
    for (p, s) in parts {
        let pose = parent * *p;
        match s {
            ColliderShape::Compound(sub) => flatten(sub, pose, mesh, name, out)?,
            ColliderShape::TriMesh => {
                return Err(WorldError::Unsupported(format!(
                    "body '{name}': a TriMesh inside a Compound is not supported"
                )))
            }
            leaf => out.push((pose, leaf_shape(leaf, mesh, name)?)),
        }
    }
    Ok(())
}

fn leaf_shape(shape: &ColliderShape, mesh: &Arc<TriMeshData>, name: &str) -> Result<SharedShape> {
    let bad = |what: &str| WorldError::Invalid(format!("body '{name}': {what}"));
    match shape {
        ColliderShape::Box { half } => {
            if half.min_element() <= 0.0 {
                return Err(bad("box half extents must be positive"));
            }
            Ok(SharedShape::cuboid(half.x, half.y, half.z))
        }
        ColliderShape::Sphere { r } => {
            if *r <= 0.0 {
                return Err(bad("sphere radius must be positive"));
            }
            Ok(SharedShape::ball(*r))
        }
        ColliderShape::Capsule {
            half_height,
            r,
            axis,
        } => {
            if *r <= 0.0 || *half_height < 0.0 {
                return Err(bad("capsule needs r > 0 and half_height >= 0"));
            }
            let a = axis
                .try_normalize()
                .ok_or_else(|| bad("capsule axis is zero"))?;
            Ok(SharedShape::capsule(
                -a * *half_height,
                a * *half_height,
                *r,
            ))
        }
        ColliderShape::Convex { points } => {
            SharedShape::convex_hull(points).ok_or_else(|| bad("degenerate convex hull"))
        }
        ColliderShape::TriMesh => {
            if mesh.tris.is_empty() {
                return Err(bad("TriMesh collider with an empty mesh"));
            }
            // ORIENTED (consistent outward winding) is only claimed for watertight meshes.
            let mut flags = TriMeshFlags::FIX_INTERNAL_EDGES;
            if mesh.watertight {
                flags |= TriMeshFlags::ORIENTED;
            }
            SharedShape::trimesh_with_flags(mesh.verts.clone(), mesh.tris.clone(), flags)
                .map_err(|e| bad(&format!("trimesh: {e:?}")))
        }
        ColliderShape::Compound(_) => Err(bad("nested compound")),
    }
}
