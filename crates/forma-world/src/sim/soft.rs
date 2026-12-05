//! Soft objects in the deterministic engine: cloth, rope and soft props on the pinned
//! library's soft bodies (`rapier3d-f64@0.36.1`, `dynamics::soft_body`), solved in the same
//! step as the rigid bodies (two-way contacts and attachments).
//!
//! # From material to solver
//! The library parameterizes every constraint family by a natural frequency and a damping
//! ratio *normalized by the constraint's effective mass* (`SoftBodyMaterial` docs), so a
//! physical stiffness `k` maps to `f = √(k·w)/2π`, `w = Σ ∇C·M⁻¹·∇C` the constraint's inverse
//! effective mass. A frequency far above the substep rate saturates (rigid constraint).
//!
//! * **Cloth.** Particles at the mesh vertices with lumped masses (one third of each adjacent
//!   triangle's area × areal density: total mass exact). Structural edges along every triangle
//!   edge, one frequency per edge from `k_e = 0.8·Y·(A₁+A₂)/|e|²` (0.8 makes a right-triangle
//!   grid reproduce the tensile rigidity `Y` along its axes; `Estimated`). Bending: a dihedral
//!   constraint across every interior edge with hinge stiffness `k_θ = c·B·|e|²/(A₁+A₂)`; `c` is
//!   calibrated per mesh so that a uniform cylindrical bend of the flat rest mesh stores the
//!   continuum energy `½Bκ²·area` (mean over the two in-plane axes; `c = 2` for a non-flat rest
//!   mesh). The library takes one bending frequency per body: the median over the hinges. No
//!   shape matching (it would hold the sheet's global shape). With cotton at a 2.5 cm edge the
//!   stretch frequencies are ~10² × the substep rate: **the sheet is inextensible to within the
//!   solver's convergence**; the fabric's real stretch under drape loads (< 0.3 %) is not
//!   resolved. Contact skin (collision half-thickness) `max(thickness/2, edge/10)`.
//! * **Rope.** Particles every segment along the centre line, lumped `ρ_L·s` masses,
//!   tension-only edges with `k = EA/s`, collision through its segments (a "wire") with the
//!   rope's radius as skin. **Bending is not modelled**: the library's rope bending is a
//!   distance constraint across two segments, whose stiffness vanishes for small angles, so a
//!   value from `EI` would be meaningless; ropes are perfectly flexible (right for catenaries,
//!   wrong for stiff cables).
//! * **Soft props.** The closed mesh is filled with tetrahedra (`SoftBodyBuilder::volumetric`),
//!   corotational elasticity from the elastomer's Young's modulus and Poisson ratio, lumped
//!   masses from the cell volumes.
//!
//! # World rules
//! Gravity is the engine's. With `WorldRules::air_density > 0`, cloth triangles feel normal
//! pressure drag `−½ρ·C_n·A·(v_rel·n)|v_rel·n|·n` (`C_n = 1.17`, flat plate normal to the flow,
//! Hoerner) and rope segments cross-flow drag `−½ρ·C_d·d·s·|v⊥|v⊥` (`C_d = 1.2`, cylinder),
//! `v_rel = v − wind`, split equally over the vertices, held over the step and clamped like the
//! rigid drag (impulse ≤ `m·|v_rel|`). No lift, no skin friction. Custom [`ForceField`]s act on
//! rigid bodies only.
//!
//! # Sleeping
//! A soft body sleeps as a unit with its island once its fastest particle stays under
//! `sleep_accel·|g|·0.5 s` (the rigid bodies' threshold, `SimProfile::sleep_accel`) for 0.5 s;
//! the library's default would be 0.1 m/s. A cloth in wind is woken every step. A contact
//! buzz can keep the fastest particle above that speed for ever (measured: a cloth draped on a
//! sphere); so a second test, as the rigid engine's bounded-motion one, sleeps the object once
//! every particle's path over four half-second windows fits in 2 mm and its peak speed is not
//! growing. Dynamic bodies touching an awake soft object are kept awake with it. A soft object
//! and the dynamic bodies attached to it sleep and wake as one group, chains included (an
//! asleep rope does not hold what hangs from it). Rest windows survive a sleep shorter than
//! one window (the rigid engine wakes a body once to confirm its rest).
//!
//! # Determinism
//! The library is built without `parallel` here, so every step runs on the calling thread in
//! a fixed order; forces are summed in a fixed order. Same inputs → bit-identical particles,
//! whatever the process's thread count (tested in `tests/soft_determinism.rs`).
//!
//! [`ForceField`]: super::forces::ForceField

use std::sync::Arc;

use rapier3d_f64::prelude::{
    CoefficientCombineRule, ColliderBuilder, ColliderHandle, Group, InteractionGroups,
    InteractionTestMode, RigidBodyHandle, SoftBodyBuilder, SoftBodyCellModel, SoftBodyHandle,
    SoftBodyMaterial, SpringCoefficients,
};

use super::engine::{Engine, EngineCheckpoint, ENGINE};
use super::run::{lerp_pose, steps_for, Runner, SimOptions};
use crate::math::{Pose, V3};
use crate::types::{BodyKind, Provenance, Report, Trajectory, World};
use crate::world::soft::{
    disc_mesh, grid_mesh, Anchor, ClothShape, ClothSpec, Fidelity, PinAt, RopeSpec, SoftObject,
    SoftPropSpec, SoftScene,
};
use crate::world::soft_materials::SoftMaterial;
use crate::{Result, WorldError};

/// Collider user data of every soft-body collider: never an engine body index.
pub const SOFT_COLLIDER_TAG: u128 = u128::MAX;

/// Normal drag coefficient of a cloth triangle (flat plate normal to the flow).
pub const CLOTH_CN: f64 = 1.17;
/// Cross-flow drag coefficient of a rope segment (long cylinder).
pub const ROPE_CD: f64 = 1.2;
/// Stretch calibration of a right-triangle grid (see module docs).
const STRETCH_CAL: f64 = 0.8;
/// Shrink-wrap iterations of a soft prop's cell cover (the raw cover is blocky and about one
/// cell larger than the mesh).
const PROP_COVER_SMOOTHING: u32 = 8;
/// Extra Gauss-Seidel sweeps per substep of every cloth: with the library's default (3) a
/// cloth draped on a sphere keeps a 2.5 mm contact buzz at the apex and never sleeps; 10 does
/// not cure it, 20 does (measured, docs/world/soft.md).
pub const CLOTH_EXTRA_PGS: usize = 20;
/// Most extra Gauss-Seidel sweeps per substep chosen from an attached load.
pub const MAX_EXTRA_PGS: usize = 200;
/// Edge damping ratio (critical).
const EDGE_ZETA: f64 = 1.0;

/// Options of a soft run: the rigid run's options plus the fidelity.
#[derive(Clone, Debug)]
pub struct SoftOptions {
    /// Profile, duration, fps, seed, drives, character capsules, fields. Contact events are
    /// not recorded in soft runs (the checkpoint does not cover them).
    pub sim: SimOptions,
    pub fidelity: Fidelity,
}

impl SoftOptions {
    pub fn for_world(world: &World) -> Self {
        Self {
            sim: SimOptions::for_world(world),
            fidelity: Fidelity::default(),
        }
    }
}

/// What kind of soft object.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SoftKind {
    Cloth,
    Rope,
    Prop,
}

/// Solver settings chosen for one object (reported with every answer).
#[derive(Clone, Debug, PartialEq)]
pub struct SolverSettings {
    pub fidelity: Fidelity,
    pub particles: usize,
    /// Mean structural edge (cloth), segment (rope) or boundary edge (prop) length, m.
    pub edge: f64,
    /// Median structural-edge natural frequency, Hz (saturates above ~substep rate).
    pub edge_hz: f64,
    /// Bending frequency, Hz (0 for ropes and props).
    pub bend_hz: f64,
    /// Bending calibration factor `c` (cloth).
    pub bend_cal: f64,
    /// Collision skin (half-thickness or rope radius), m.
    pub skin: f64,
    pub self_contacts: bool,
    pub dt: f64,
    pub substeps: usize,
    /// Extra PGS iterations per substep requested for the body.
    pub extra_pgs: usize,
}

impl SolverSettings {
    /// One-line label, e.g. `rapier3d-f64@0.36.1/soft preview dt=1/240 sub=4 n=2601 h=0.025m`.
    pub fn label(&self) -> String {
        format!(
            "{ENGINE}/soft {} dt=1/{:.0} sub={} n={} h={:.3}m edge={:.0}Hz bend={:.1}Hz skin={:.1}mm self={}",
            self.fidelity.name(),
            1.0 / self.dt,
            self.substeps,
            self.particles,
            self.edge,
            self.edge_hz,
            self.bend_hz,
            self.skin * 1e3,
            self.self_contacts
        )
    }
}

/// One soft object as built.
#[derive(Clone, Debug)]
pub struct SoftObjectInfo {
    pub name: String,
    pub kind: SoftKind,
    pub handle: SoftBodyHandle,
    pub material: SoftMaterial,
    /// Render/collision surface triangles (cloth, prop); empty for ropes.
    pub tris: Arc<Vec<[u32; 3]>>,
    /// Rope segments (empty otherwise).
    pub segments: Vec<[u32; 2]>,
    /// Structural edges with rest length and physical stiffness `k` (N/m).
    pub edges: Vec<([u32; 2], f64, f64)>,
    /// Particles held in the world.
    pub pinned: Vec<u32>,
    /// Particles attached to engine bodies `(particle, engine body index)`.
    pub attached: Vec<(u32, usize)>,
    /// Particle masses, kg.
    pub masses: Vec<f64>,
    pub mass: f64,
    pub settings: SolverSettings,
    /// Mass of the attached dynamic bodies, kg (sets the sweep count with the touching ones).
    pub attached_load: f64,
    /// Sweeps per substep before any load (see [`CLOTH_EXTRA_PGS`]).
    pub base_pgs: usize,
    /// Stable hash of the triangle (or segment) list.
    pub topology_key: u64,
}

impl SoftObjectInfo {
    pub fn is_held(&self) -> bool {
        !self.pinned.is_empty() || !self.attached.is_empty()
    }
}

/// Particle positions of every soft object at one instant (same order as
/// [`SoftSim::objects`]).
#[derive(Clone, Debug, PartialEq)]
pub struct SoftFrame {
    pub t: f64,
    pub positions: Vec<Vec<V3>>,
}

/// State captured by [`SoftSim::checkpoint`].
#[derive(Clone)]
pub struct SoftCheckpoint {
    engine: EngineCheckpoint,
    rest: Vec<RestWatch>,
}

/// A running simulation of a world with soft objects.
pub struct SoftSim {
    runner: Runner,
    objects: Vec<SoftObjectInfo>,
    seed: u64,
    rest: Vec<RestWatch>,
}

/// Rest windows of one soft object (see [`SoftSim::watch_rest`]).
#[derive(Clone, Debug, Default)]
struct RestWatch {
    start: f64,
    peak: f64,
    lo: Vec<V3>,
    hi: Vec<V3>,
    /// Completed windows, oldest first: `(peak speed, per-particle lo, per-particle hi)`.
    past: Vec<(f64, Vec<V3>, Vec<V3>)>,
    /// The last completed window passed the test.
    ready: bool,
    /// When the object last fell asleep (cleared on waking).
    slept: Option<f64>,
}

/// Bounded-motion rest test of soft objects: number of 0.5 s windows examined.
const REST_WINDOWS: usize = 4;
/// Largest extent of any particle's path over those windows, m. Contact with a curved body
/// leaves a buzz of a few tenths of a millimetre per step that the speed-based sleep never
/// lets through; bounded positions are the honest test of "at rest".
pub const REST_REGION: f64 = 2e-3;
/// The later half's peak speed may exceed the earlier half's by this factor at most.
const REST_GROWTH: f64 = 1.1;

impl SoftSim {
    /// Builds the rigid engine (with drives and character capsules from `opts.sim`) and inserts
    /// every soft object. An empty [`SoftScene`] leaves the engine exactly as `simulate` builds
    /// it.
    pub fn new(world: &World, scene: &SoftScene, opts: &SoftOptions) -> Result<Self> {
        let mut sim_opts = opts.sim.clone();
        sim_opts.contact_events = false;
        let mut runner = Runner::new(world, &sim_opts)?;
        let mut objects = Vec::with_capacity(scene.objects.len());
        for o in &scene.objects {
            let mat = o.material()?;
            let built = match o {
                SoftObject::Cloth(c) => build_cloth(c, &mat, opts.fidelity)?,
                SoftObject::Rope(r) => build_rope(r, &mat, opts.fidelity)?,
                SoftObject::Prop(p) => build_prop(p, &mat, opts.fidelity)?,
            };
            objects.push(insert(&mut runner.engine, objects.len(), o, mat, built)?);
        }
        let rest = vec![RestWatch::default(); objects.len()];
        Ok(Self {
            runner,
            objects,
            seed: opts.sim.seed,
            rest,
        })
    }

    pub fn engine(&self) -> &Engine {
        &self.runner.engine
    }
    pub fn engine_mut(&mut self) -> &mut Engine {
        &mut self.runner.engine
    }
    pub fn objects(&self) -> &[SoftObjectInfo] {
        &self.objects
    }
    pub fn object(&self, name: &str) -> Option<usize> {
        self.objects.iter().position(|o| o.name == name)
    }
    pub fn time(&self) -> f64 {
        self.runner.engine.time()
    }
    pub fn seed(&self) -> u64 {
        self.seed
    }
    /// `Provenance::Simulated` of every answer from this run.
    pub fn how(&self) -> Provenance {
        Provenance::Simulated {
            seed: self.seed,
            dt: self.runner.engine.profile().dt,
        }
    }

    /// One engine step: aerodynamic forces on the soft objects, then the shared rigid/soft
    /// step (drives and capsules move first, as in `simulate`).
    pub fn step(&mut self) {
        self.sync_attached_sleep();
        self.apply_air();
        self.runner.step();
        self.couple();
        self.watch_rest();
    }

    /// A soft object and the dynamic bodies it is attached to sleep and wake together: an
    /// asleep rope does not hold the sign hanging from it (measured: the sign fell), and an
    /// asleep body does not follow the rope pulling it. Repeated until nothing changes, so a
    /// chain (rope → sign → rope → weight) wakes in one step.
    fn sync_attached_sleep(&mut self) {
        if self.objects.iter().all(|o| o.attached.is_empty()) {
            return;
        }
        let eng = &mut self.runner.engine;
        let held: Vec<(SoftBodyHandle, Vec<RigidBodyHandle>)> = self
            .objects
            .iter()
            .map(|o| {
                let hs = o
                    .attached
                    .iter()
                    .filter(|a| eng.bodies()[a.1].kind == BodyKind::Dynamic)
                    .map(|a| eng.bodies()[a.1].handle)
                    .collect();
                (o.handle, hs)
            })
            .collect();
        let phys = eng.physics_mut();
        for _ in 0..=held.len() {
            let mut changed = false;
            for (sh, bodies) in &held {
                let Some(root) = phys.soft_bodies.get(*sh).map(|sb| sb.root_body()) else {
                    continue;
                };
                // The root proxy's state is current; the soft body's flag lags one step.
                let soft_awake = !phys.bodies[root].is_sleeping();
                let any_awake = bodies.iter().any(|h| !phys.bodies[*h].is_sleeping());
                if soft_awake || any_awake {
                    if !soft_awake {
                        phys.soft_bodies[*sh].wake_up();
                        phys.bodies[root].wake_up(true);
                        changed = true;
                    }
                    for h in bodies {
                        if phys.bodies[*h].is_sleeping() {
                            phys.bodies[*h].wake_up(true);
                            changed = true;
                        }
                    }
                }
            }
            if !changed {
                break;
            }
        }
    }

    /// Dynamic bodies near an awake soft object (bounding boxes within the skin + 1 cm): their
    /// mass joins the attached load in the sweep count, and they are kept awake while it is (a
    /// box asleep on a cloth that still sags would be left hanging, then fall through).
    fn couple(&mut self) {
        let eng = &mut self.runner.engine;
        let bodies: Vec<(usize, RigidBodyHandle, ColliderHandle)> = eng
            .bodies()
            .iter()
            .enumerate()
            .filter(|(_, eb)| eb.kind == BodyKind::Dynamic)
            .map(|(i, eb)| (i, eb.handle, eb.collider))
            .collect();
        if bodies.is_empty() {
            return;
        }
        for o in &self.objects {
            let phys = eng.physics_mut();
            let Some(sb) = phys.soft_bodies.get(o.handle) else {
                continue;
            };
            if sb.is_sleeping() {
                continue;
            }
            let pad = o.settings.skin + 0.01;
            let (lo, hi) = sb
                .particle_positions()
                .fold((V3::splat(f64::MAX), V3::splat(f64::MIN)), |(l, h), p| {
                    (l.min(p), h.max(p))
                });
            let (lo, hi) = (lo - V3::splat(pad), hi + V3::splat(pad));
            let mut load = o.attached_load;
            let mut near = Vec::new();
            for &(i, h, c) in &bodies {
                if o.attached.iter().any(|a| a.1 == i) {
                    continue;
                }
                let Some(co) = phys.colliders.get(c) else {
                    continue;
                };
                let a = co.compute_aabb();
                if a.mins.cmpgt(hi).any() || a.maxs.cmplt(lo).any() {
                    continue;
                }
                load += phys.bodies[h].mass();
                near.push(h);
            }
            let mean = o.mass / o.masses.len().max(1) as f64;
            let want = pgs_for(o.base_pgs, load / mean.max(1e-12));
            if let Some(sb) = phys.soft_bodies.get_mut(o.handle) {
                if sb.particle_settings().additional_pgs_iterations != want {
                    sb.set_additional_pgs_iterations(want);
                }
            }
            for h in near {
                if phys.bodies[h].is_sleeping() {
                    phys.bodies[h].wake_up(true);
                }
            }
        }
    }

    /// Puts an awake soft object to sleep once every particle's path over the last
    /// [`REST_WINDOWS`] half-second windows fits in [`REST_REGION`] and its peak speed is not
    /// growing (the rigid engine's bounded-motion test, per particle). Not in wind, not when
    /// sleeping is off.
    fn watch_rest(&mut self) {
        let window = 0.5;
        if !self.runner.engine.profile().can_sleep || self.runner.engine.rules().wind != V3::ZERO {
            return;
        }
        let t = self.time();
        let dt = self.runner.engine.profile().dt;
        for k in 0..self.objects.len() {
            let h = self.objects[k].handle;
            let (x, speed, asleep) = {
                let sb = &self.runner.engine.physics().soft_bodies[h];
                let x: Vec<V3> = sb.particle_positions().collect();
                let v = sb
                    .particle_velocities()
                    .map(|v| v.length())
                    .fold(0.0, f64::max);
                (x, v, sb.is_sleeping())
            };
            let w = &mut self.rest[k];
            if asleep {
                w.slept.get_or_insert(t);
                w.ready = false;
                continue;
            }
            // Woken after a sleep shorter than one window (the rigid engine wakes a body once
            // to confirm its rest, and the group wakes with it): nothing moved while asleep,
            // so the windows before it still count. After a longer sleep they are stale.
            let woke = w.slept.take();
            if woke.is_some_and(|ts| t - ts > window) || w.lo.len() != x.len() {
                *w = RestWatch {
                    start: t,
                    peak: 0.0,
                    lo: x.clone(),
                    hi: x,
                    past: Vec::new(),
                    ready: false,
                    slept: None,
                };
                continue;
            }
            if woke.is_some() {
                // Just woken: restart the current window from here.
                w.start = t;
                w.peak = 0.0;
                w.lo = x.clone();
                w.hi = x;
                continue;
            }
            w.peak = w.peak.max(speed);
            for (i, p) in x.iter().enumerate() {
                w.lo[i] = w.lo[i].min(*p);
                w.hi[i] = w.hi[i].max(*p);
            }
            if t - w.start < window - 0.5 * dt {
                continue;
            }
            w.past.push((w.peak, w.lo.clone(), w.hi.clone()));
            if w.past.len() > REST_WINDOWS {
                w.past.remove(0);
            }
            let fire = w.past.len() == REST_WINDOWS && {
                let (early, late) = w.past.split_at(REST_WINDOWS / 2);
                let peak = |s: &[(f64, Vec<V3>, Vec<V3>)]| s.iter().fold(0.0f64, |m, x| m.max(x.0));
                let extent = (0..x.len())
                    .map(|i| {
                        let (lo, hi) = w
                            .past
                            .iter()
                            .fold((w.past[0].1[i], w.past[0].2[i]), |(l, h), p| {
                                (l.min(p.1[i]), h.max(p.2[i]))
                            });
                        (hi - lo).length()
                    })
                    .fold(0.0f64, f64::max);
                extent <= REST_REGION && peak(late) <= REST_GROWTH * peak(early)
            };
            w.start = t;
            w.peak = 0.0;
            w.lo = x.clone();
            w.hi = x;
            w.ready = fire;
        }
        self.sleep_ready_groups();
    }

    /// Puts to sleep every group of soft objects linked through shared attached dynamic
    /// bodies whose awake members all passed the rest test, with those bodies (see
    /// [`Self::sync_attached_sleep`]: a group sleeps and wakes as one).
    fn sleep_ready_groups(&mut self) {
        let n = self.objects.len();
        if !self.rest.iter().any(|w| w.ready) {
            return;
        }
        let eng = &self.runner.engine;
        let held: Vec<Vec<RigidBodyHandle>> = self
            .objects
            .iter()
            .map(|o| {
                o.attached
                    .iter()
                    .filter(|a| eng.bodies()[a.1].kind == BodyKind::Dynamic)
                    .map(|a| eng.bodies()[a.1].handle)
                    .collect()
            })
            .collect();
        let mut done = vec![false; n];
        for k in 0..n {
            if done[k] || !self.rest[k].ready {
                continue;
            }
            // The group of k: objects sharing an attached body, transitively.
            let mut group = vec![k];
            let mut i = 0;
            while i < group.len() {
                let a = group[i];
                for b in 0..n {
                    if !group.contains(&b) && held[a].iter().any(|h| held[b].contains(h)) {
                        group.push(b);
                    }
                }
                i += 1;
            }
            group.sort_unstable();
            for &g in &group {
                done[g] = true;
            }
            let phys = self.runner.engine.physics();
            let all = group.iter().all(|&g| {
                let root = phys.soft_bodies[self.objects[g].handle].root_body();
                self.rest[g].ready || phys.bodies[root].is_sleeping()
            });
            if !all {
                continue;
            }
            let mut sleep: Vec<RigidBodyHandle> = Vec::new();
            for &g in &group {
                sleep.push(phys.soft_bodies[self.objects[g].handle].root_body());
                sleep.extend(held[g].iter().copied());
            }
            let phys = self.runner.engine.physics_mut();
            for h in sleep {
                if let Some(rb) = phys.bodies.get_mut(h) {
                    rb.sleep();
                }
            }
            for &g in &group {
                self.rest[g].ready = false;
            }
        }
    }

    /// Steps until `t` (seconds) is reached.
    pub fn run_until(&mut self, t: f64) {
        let dt = self.runner.engine.profile().dt;
        while self.time() < t - 0.5 * dt {
            self.step();
        }
    }

    /// Current particle positions of object `k`.
    pub fn positions(&self, k: usize) -> Vec<V3> {
        let sb = &self.runner.engine.physics().soft_bodies[self.objects[k].handle];
        sb.particle_positions().collect()
    }

    /// Current particle velocities of object `k`.
    pub fn velocities(&self, k: usize) -> Vec<V3> {
        let sb = &self.runner.engine.physics().soft_bodies[self.objects[k].handle];
        sb.particle_velocities().collect()
    }

    pub fn frame(&self) -> SoftFrame {
        SoftFrame {
            t: self.time(),
            positions: (0..self.objects.len()).map(|k| self.positions(k)).collect(),
        }
    }

    /// Whether object `k` is asleep (the library's sleep, with the threshold set above).
    pub fn is_sleeping(&self, k: usize) -> bool {
        self.runner.engine.physics().soft_bodies[self.objects[k].handle].is_sleeping()
    }

    /// Fastest particle speed of object `k`, m/s.
    pub fn max_speed(&self, k: usize) -> f64 {
        self.velocities(k)
            .iter()
            .map(|v| v.length())
            .fold(0.0, f64::max)
    }

    /// Total linear momentum of object `k` (pinned particles excluded), kg·m/s.
    pub fn momentum(&self, k: usize) -> V3 {
        let sb = &self.runner.engine.physics().soft_bodies[self.objects[k].handle];
        sb.particles()
            .iter()
            .filter(|p| !p.is_pinned())
            .fold(V3::ZERO, |s, p| s + p.velocity() * p.mass())
    }

    /// Kinetic plus gravitational potential energy of object `k` (potential zero at the world
    /// origin), J. Elastic energy is not included.
    pub fn energy(&self, k: usize) -> f64 {
        let g = self.runner.engine.rules().gravity;
        let sb = &self.runner.engine.physics().soft_bodies[self.objects[k].handle];
        sb.particles()
            .iter()
            .map(|p| {
                0.5 * p.mass() * p.velocity().length_squared() - p.mass() * g.dot(p.position())
            })
            .sum()
    }

    /// Force the attachments of object `k` exert on the particles over the last substep, N
    /// (sum of attachment impulses / substep).
    pub fn attachment_force(&self, k: usize) -> V3 {
        let sb = &self.runner.engine.physics().soft_bodies[self.objects[k].handle];
        let h = self.runner.engine.profile().h();
        sb.particle_attachments()
            .iter()
            .fold(V3::ZERO, |s, a| s + a.impulse() / h)
    }

    /// Per-attachment `(particle, force on the particle)` of object `k`, N.
    pub fn attachment_forces(&self, k: usize) -> Vec<(u32, V3)> {
        let sb = &self.runner.engine.physics().soft_bodies[self.objects[k].handle];
        let h = self.runner.engine.profile().h();
        sb.particle_attachments()
            .iter()
            .map(|a| (a.particle, a.impulse() / h))
            .collect()
    }

    /// Tension of structural edge `j` of object `k` over the last substep, N (positive when
    /// resisting stretch).
    pub fn edge_force(&self, k: usize, j: usize) -> f64 {
        let sb = &self.runner.engine.physics().soft_bodies[self.objects[k].handle];
        sb.edges()[j].impulse() / self.runner.engine.profile().h()
    }

    pub fn checkpoint(&self) -> SoftCheckpoint {
        SoftCheckpoint {
            engine: self.runner.engine.checkpoint(),
            rest: self.rest.clone(),
        }
    }

    pub fn restore(&mut self, cp: &SoftCheckpoint) {
        self.runner.engine.restore(&cp.engine);
        self.rest = cp.rest.clone();
    }

    /// Poses of the world bodies.
    pub fn poses(&self) -> Vec<Pose> {
        self.runner.poses()
    }

    fn apply_air(&mut self) {
        let rules = self.runner.engine.rules().clone();
        let dt = self.runner.engine.profile().dt;
        let (rho, wind) = (rules.air_density, rules.wind);
        if rho <= 0.0 {
            return;
        }
        let phys = self.runner.engine.physics_mut();
        for o in &self.objects {
            let Some(sb) = phys.soft_bodies.get_mut(o.handle) else {
                continue;
            };
            let x: Vec<V3> = sb.particle_positions().collect();
            let v: Vec<V3> = sb.particle_velocities().collect();
            let mut f = vec![V3::ZERO; x.len()];
            match o.kind {
                SoftKind::Cloth => {
                    for t in o.tris.iter() {
                        let [a, b, c] = t.map(|i| i as usize);
                        let cr = (x[b] - x[a]).cross(x[c] - x[a]);
                        let l = cr.length();
                        if l <= 1e-15 {
                            continue;
                        }
                        let n = cr / l;
                        let vrel = (v[a] + v[b] + v[c]) / 3.0 - wind;
                        let vn = vrel.dot(n);
                        let force = n * (-0.5 * rho * CLOTH_CN * 0.5 * l * vn * vn.abs());
                        for i in [a, b, c] {
                            f[i] += force / 3.0;
                        }
                    }
                }
                SoftKind::Rope => {
                    let d = 2.0 * o.settings.skin;
                    for s in &o.segments {
                        let [a, b] = s.map(|i| i as usize);
                        let e = x[b] - x[a];
                        let len = e.length();
                        if len <= 1e-15 {
                            continue;
                        }
                        let tdir = e / len;
                        let vrel = (v[a] + v[b]) * 0.5 - wind;
                        let vp = vrel - tdir * vrel.dot(tdir);
                        let force = vp * (-0.5 * rho * ROPE_CD * d * len * vp.length());
                        f[a] += force * 0.5;
                        f[b] += force * 0.5;
                    }
                }
                SoftKind::Prop => {}
            }
            sb.reset_forces(false);
            for (i, fi) in f.iter().enumerate() {
                let s = (v[i] - wind).length();
                let cap = o.masses[i] * s / dt;
                let fl = fi.length();
                let fi = if fl > cap && fl > 0.0 {
                    *fi * (cap / fl)
                } else {
                    *fi
                };
                if fi != V3::ZERO {
                    sb.add_particle_force(i, fi, false);
                }
            }
            if wind != V3::ZERO && sb.is_sleeping() {
                sb.wake_up();
            }
        }
    }
}

/// Geometry and parameters of one object before insertion.
struct Built {
    kind: SoftKind,
    builder: SoftBodyBuilder,
    tris: Vec<[u32; 3]>,
    segments: Vec<[u32; 2]>,
    edges: Vec<([u32; 2], f64, f64)>,
    masses: Vec<f64>,
    positions: Vec<V3>,
    /// Rect cloth corners.
    corners: Option<[u32; 4]>,
    settings: SolverSettings,
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

fn hz(k: f64, w: f64) -> f64 {
    (k * w).max(0.0).sqrt() / std::f64::consts::TAU
}

fn fnv(words: impl Iterator<Item = u32>) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for w in words {
        for b in w.to_le_bytes() {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x100_0000_01b3);
        }
    }
    h
}

/// Unique edges of a triangle list with their adjacent triangles (first, second).
fn edge_table(tris: &[[u32; 3]]) -> Vec<([u32; 2], usize, Option<usize>)> {
    let mut map: std::collections::BTreeMap<[u32; 2], usize> = std::collections::BTreeMap::new();
    let mut out: Vec<([u32; 2], usize, Option<usize>)> = Vec::new();
    for (ti, t) in tris.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            let key = [a.min(b), a.max(b)];
            match map.get(&key) {
                Some(&e) => {
                    if out[e].2.is_none() {
                        out[e].2 = Some(ti);
                    }
                }
                None => {
                    map.insert(key, out.len());
                    out.push((key, ti, None));
                }
            }
        }
    }
    out
}

fn tri_area(x: &[V3], t: &[u32; 3]) -> f64 {
    let [a, b, c] = t.map(|i| x[i as usize]);
    0.5 * (b - a).cross(c - a).length()
}

fn opposite(t: &[u32; 3], e: [u32; 2]) -> u32 {
    t.iter()
        .copied()
        .find(|v| *v != e[0] && *v != e[1])
        .unwrap_or(t[0])
}

/// Magnitudes of the dihedral-angle gradients of hinge `(x3, x4)` with wings `x1`, `x2`
/// (Bridson et al. 2003; valid in the flat configuration).
fn hinge_gradients(x1: V3, x2: V3, x3: V3, x4: V3) -> Option<[V3; 4]> {
    let e = x4 - x3;
    let el = e.length();
    let n1 = (x1 - x3).cross(x1 - x4);
    let n2 = (x2 - x4).cross(x2 - x3);
    let (q1, q2) = (n1.length_squared(), n2.length_squared());
    if el <= 1e-15 || q1 <= 1e-30 || q2 <= 1e-30 {
        return None;
    }
    let (m1, m2) = (n1 / q1, n2 / q2);
    let eh = e / el;
    let u1 = m1 * el;
    let u2 = m2 * el;
    let u3 = m1 * (x1 - x4).dot(eh) + m2 * (x2 - x4).dot(eh);
    let u4 = -(m1 * (x1 - x3).dot(eh)) - m2 * (x2 - x3).dot(eh);
    Some([u1, u2, u3, u4])
}

/// Bending calibration `c` of a flat mesh (see module docs); `None` if not flat.
fn bend_calibration(
    x: &[V3],
    tris: &[[u32; 3]],
    hinges: &[([u32; 2], usize, Option<usize>)],
) -> Option<f64> {
    let n0 = {
        let t = tris.first()?;
        let [a, b, c] = t.map(|i| x[i as usize]);
        (b - a).cross(c - a).try_normalize()?
    };
    for t in tris {
        let [a, b, c] = t.map(|i| x[i as usize]);
        let n = (b - a).cross(c - a).try_normalize()?;
        if n.cross(n0).length() > 1e-9 {
            return None;
        }
    }
    let (e1, e2) = crate::world::soft::horizontal_axes(n0);
    let origin = x[0];
    let area: f64 = tris.iter().map(|t| tri_area(x, t)).sum();
    let mut cs = Vec::new();
    for axis in [e1, e2] {
        // Bend around the in-plane axis ⟂ `axis`: coordinate s along `axis`.
        let s: Vec<f64> = x.iter().map(|p| (*p - origin).dot(axis)).collect();
        let span =
            s.iter().fold(f64::MIN, |m, v| m.max(*v)) - s.iter().fold(f64::MAX, |m, v| m.min(*v));
        let kappa = 1e-3 / span.max(1e-6);
        let bent: Vec<V3> = x
            .iter()
            .zip(&s)
            .map(|(p, si)| {
                let flat = *p - axis * *si;
                flat + axis * (libm::sin(kappa * si) / kappa)
                    + n0 * ((1.0 - libm::cos(kappa * si)) / kappa)
            })
            .collect();
        let mut e_disc = 0.0;
        for (e, t1, t2) in hinges {
            let Some(t2) = t2 else { continue };
            let (ta, tb) = (&tris[*t1], &tris[*t2]);
            let na = {
                let [a, b, c] = ta.map(|i| bent[i as usize]);
                (b - a).cross(c - a).normalize()
            };
            let nb = {
                let [a, b, c] = tb.map(|i| bent[i as usize]);
                (b - a).cross(c - a).normalize()
            };
            let th = na.cross(nb).length().atan2(na.dot(nb).abs());
            let el2 = (x[e[0] as usize] - x[e[1] as usize]).length_squared();
            let a12 = tri_area(x, ta) + tri_area(x, tb);
            e_disc += 0.5 * el2 / a12 * th * th;
        }
        let e_cont = 0.5 * kappa * kappa * area;
        if e_disc > 0.0 {
            cs.push(e_cont / e_disc);
        }
    }
    if cs.is_empty() {
        None
    } else {
        Some(cs.iter().sum::<f64>() / cs.len() as f64)
    }
}

fn surface_template(mat: &SoftMaterial) -> ColliderBuilder {
    ColliderBuilder::ball(0.01)
        .friction(mat.friction.value)
        .friction_combine_rule(CoefficientCombineRule::GeometricMean)
        .restitution(0.0)
        .restitution_combine_rule(CoefficientCombineRule::Average)
        .user_data(SOFT_COLLIDER_TAG)
}

fn build_cloth(spec: &ClothSpec, mat: &SoftMaterial, fid: Fidelity) -> Result<Built> {
    let (x, tris, corners) = match &spec.shape {
        ClothShape::Rect { corner, u, v } => {
            let (x, t, (nu, nv)) =
                grid_mesh(*corner, *u, *v, fid.cloth_edge(), fid.cloth_max_vertices());
            let id = |i: usize, j: usize| (i * nv + j) as u32;
            (
                x,
                t,
                Some([id(0, 0), id(nu - 1, 0), id(0, nv - 1), id(nu - 1, nv - 1)]),
            )
        }
        ClothShape::Disc {
            center,
            normal,
            radius,
        } => {
            let (x, t) = disc_mesh(
                *center,
                *normal,
                *radius,
                fid.cloth_edge(),
                fid.cloth_max_vertices(),
            );
            (x, t, None)
        }
        ClothShape::Mesh { verts, tris } => {
            if tris
                .iter()
                .any(|t| t.iter().any(|&i| i as usize >= verts.len()))
            {
                return Err(WorldError::Invalid(format!(
                    "cloth '{}': triangle index out of range",
                    spec.name
                )));
            }
            (verts.clone(), tris.clone(), None)
        }
    };
    if tris.is_empty() {
        return Err(WorldError::Invalid(format!(
            "cloth '{}' has no triangles",
            spec.name
        )));
    }
    let rho_a = mat.density.value;
    let mut masses = vec![0.0; x.len()];
    for t in &tris {
        let a = tri_area(&x, t);
        for &i in t {
            masses[i as usize] += rho_a * a / 3.0;
        }
    }
    // Isolated vertices get a tiny mass so the solver never sees zero.
    let min_m = masses
        .iter()
        .copied()
        .filter(|m| *m > 0.0)
        .fold(f64::MAX, f64::min);
    for m in &mut masses {
        if *m <= 0.0 {
            *m = min_m.min(1e-6);
        }
    }
    let table = edge_table(&tris);
    let y = mat.stretch.value;
    let mut edges = Vec::with_capacity(table.len());
    let mut edge_soft = Vec::with_capacity(table.len());
    let mut hz_e = Vec::with_capacity(table.len());
    let mut mean_edge = 0.0;
    for (j, (e, t1, t2)) in table.iter().enumerate() {
        let l = (x[e[0] as usize] - x[e[1] as usize]).length();
        mean_edge += l;
        let a12 = tri_area(&x, &tris[*t1]) + t2.map_or(0.0, |t| tri_area(&x, &tris[t]));
        let k = STRETCH_CAL * y * a12 / (l * l).max(1e-18);
        let w = 1.0 / masses[e[0] as usize] + 1.0 / masses[e[1] as usize];
        let f = hz(k, w);
        hz_e.push(f);
        edge_soft.push((j as u32, SpringCoefficients::new(f, EDGE_ZETA)));
        edges.push((*e, l, k));
    }
    mean_edge /= table.len().max(1) as f64;
    // Bending.
    let cal = bend_calibration(&x, &tris, &table).unwrap_or(2.0);
    let b = mat.bending.value;
    let mut dihedrals = Vec::new();
    let mut hz_b = Vec::new();
    for (e, t1, t2) in &table {
        let Some(t2) = t2 else { continue };
        let (c, d) = (opposite(&tris[*t1], *e), opposite(&tris[*t2], *e));
        dihedrals.push([e[0], e[1], c, d]);
        let (x1, x2, x3, x4) = (
            x[c as usize],
            x[d as usize],
            x[e[0] as usize],
            x[e[1] as usize],
        );
        if let Some(u) = hinge_gradients(x1, x2, x3, x4) {
            let inv = [c, d, e[0], e[1]].map(|i| 1.0 / masses[i as usize]);
            let w: f64 = (0..4).map(|k| u[k].length_squared() * inv[k]).sum();
            let a12 = tri_area(&x, &tris[*t1]) + tri_area(&x, &tris[*t2]);
            let k = cal * b * (x4 - x3).length_squared() / a12;
            hz_b.push(hz(k, w));
        }
    }
    let bend_hz = median(hz_b);
    let edge_hz = median(hz_e);
    let thickness = spec.thickness.unwrap_or(mat.thickness.value);
    let skin = (0.5 * thickness).max(0.1 * mean_edge);
    let material = SoftBodyMaterial {
        edge_softness: SpringCoefficients::new(edge_hz, EDGE_ZETA),
        bend_softness: SpringCoefficients::new(bend_hz, mat.damping.value),
        deformation_damping: mat.internal_damping.value,
        ..SoftBodyMaterial::default()
    };
    let mut builder = SoftBodyBuilder::new(x.clone())
        .masses(masses.clone())
        .surface(tris.clone())
        .edges(edges.iter().map(|e| e.0).collect())
        .dihedrals(dihedrals)
        .material(material)
        .particle_radius(skin)
        .surface_collider(surface_template(mat))
        .self_contacts(spec.self_collision)
        .oriented(false);
    builder.edge_softness = edge_soft;
    let settings = SolverSettings {
        fidelity: fid,
        particles: x.len(),
        edge: mean_edge,
        edge_hz,
        bend_hz,
        bend_cal: cal,
        skin,
        self_contacts: spec.self_collision,
        dt: 0.0,
        substeps: 0,
        extra_pgs: 0,
    };
    Ok(Built {
        kind: SoftKind::Cloth,
        builder,
        tris,
        segments: Vec::new(),
        edges,
        masses,
        positions: x,
        corners,
        settings,
    })
}

/// `n` points equally spaced in arc length along a polyline.
fn resample(points: &[V3], n: usize) -> Vec<V3> {
    let total: f64 = points.windows(2).map(|w| (w[1] - w[0]).length()).sum();
    let mut out = Vec::with_capacity(n);
    let mut seg = 0usize;
    let mut acc = 0.0;
    for i in 0..n {
        let target = total * i as f64 / (n - 1) as f64;
        while seg + 1 < points.len() - 1 && acc + (points[seg + 1] - points[seg]).length() < target
        {
            acc += (points[seg + 1] - points[seg]).length();
            seg += 1;
        }
        let l = (points[seg + 1] - points[seg]).length();
        let a = if l > 0.0 {
            ((target - acc) / l).clamp(0.0, 1.0)
        } else {
            0.0
        };
        out.push(points[seg] + (points[seg + 1] - points[seg]) * a);
    }
    out[0] = points[0];
    out[n - 1] = points[points.len() - 1];
    out
}

fn build_rope(spec: &RopeSpec, mat: &SoftMaterial, fid: Fidelity) -> Result<Built> {
    if spec.points.len() < 2 {
        return Err(WorldError::Invalid(format!(
            "rope '{}' needs two points",
            spec.name
        )));
    }
    let length = spec.length();
    if length <= 0.0 {
        return Err(WorldError::Invalid(format!(
            "rope '{}' has zero length",
            spec.name
        )));
    }
    let nseg = ((length / fid.rope_segment()).ceil() as usize).max(2);
    let x = resample(&spec.points, nseg + 1);
    let s = length / nseg as f64;
    let rho_l = mat.density.value;
    let mut masses = vec![rho_l * s; x.len()];
    masses[0] *= 0.5;
    masses[nseg] *= 0.5;
    let segments: Vec<[u32; 2]> = (0..nseg as u32).map(|i| [i, i + 1]).collect();
    let k = mat.stretch.value / s;
    let mut edges = Vec::with_capacity(nseg);
    let mut soft = Vec::with_capacity(nseg);
    let mut hz_e = Vec::with_capacity(nseg);
    for (j, sg) in segments.iter().enumerate() {
        let l = (x[sg[1] as usize] - x[sg[0] as usize]).length();
        let w = 1.0 / masses[sg[0] as usize] + 1.0 / masses[sg[1] as usize];
        let f = hz(k, w);
        hz_e.push(f);
        soft.push((j as u32, SpringCoefficients::new(f, EDGE_ZETA)));
        edges.push((*sg, l, k));
    }
    let edge_hz = median(hz_e);
    let radius = spec.radius.unwrap_or(0.5 * mat.thickness.value).max(1e-4);
    let material = SoftBodyMaterial {
        edge_softness: SpringCoefficients::new(edge_hz, EDGE_ZETA),
        bend_softness: SpringCoefficients::new(0.0, 1.0),
        deformation_damping: mat.internal_damping.value,
        ..SoftBodyMaterial::default()
    };
    let mut builder = SoftBodyBuilder::new(x.clone())
        .masses(masses.clone())
        .edges(segments.clone())
        .wire(segments.clone())
        .tension_only()
        .material(material)
        .particle_radius(radius)
        .surface_collider(surface_template(mat));
    builder.edge_softness = soft;
    let settings = SolverSettings {
        fidelity: fid,
        particles: x.len(),
        edge: s,
        edge_hz,
        bend_hz: 0.0,
        bend_cal: 0.0,
        skin: radius,
        self_contacts: false,
        dt: 0.0,
        substeps: 0,
        extra_pgs: 0,
    };
    Ok(Built {
        kind: SoftKind::Rope,
        builder,
        tris: Vec::new(),
        segments,
        edges,
        masses,
        positions: x,
        corners: None,
        settings,
    })
}

fn build_prop(spec: &SoftPropSpec, mat: &SoftMaterial, fid: Fidelity) -> Result<Built> {
    // Cells no larger than a quarter of the prop's smallest extent (the library's cover of the
    // mesh grows by about one cell).
    let (lo, hi) = spec
        .verts
        .iter()
        .fold((V3::splat(f64::MAX), V3::splat(f64::MIN)), |(l, h), p| {
            (l.min(*p), h.max(*p))
        });
    let ext = hi - lo;
    let cell = fid.cell_size().min(ext.x.min(ext.y).min(ext.z) / 4.0);
    let mesh_volume: f64 = spec
        .tris
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|i| spec.verts[i as usize]);
            a.dot(b.cross(c)) / 6.0
        })
        .sum();
    let mut params = rapier3d_f64::parry::transformation::VolumeMeshParameters::new(cell);
    params.cover_smoothing = PROP_COVER_SMOOTHING;
    params.cover_subdivisions = 0;
    let builder =
        SoftBodyBuilder::volumetric_with(&spec.verts, &spec.tris, &params).ok_or_else(|| {
            WorldError::Invalid(format!(
            "soft prop '{}': the mesh is empty, open, or encloses nothing at cell size {cell} m",
            spec.name
        ))
        })?;
    let x = builder.positions.clone();
    let rho = mat.density.value;
    let mut masses = vec![0.0; x.len()];
    for c in &builder.cells {
        let [a, b, cc, d] = c.map(|i| x[i as usize]);
        let vol = ((b - a).cross(cc - a).dot(d - a) / 6.0).abs();
        for &i in c {
            masses[i as usize] += rho * vol / 4.0;
        }
    }
    let min_m = masses
        .iter()
        .copied()
        .filter(|m| *m > 0.0)
        .fold(f64::MAX, f64::min);
    for m in &mut masses {
        if *m <= 0.0 {
            *m = min_m;
        }
    }
    // Total mass from the mesh's own enclosed volume (the cell cover is larger).
    let total: f64 = masses.iter().sum();
    if mesh_volume > 0.0 && total > 0.0 {
        let k = rho * mesh_volume / total;
        for m in &mut masses {
            *m *= k;
        }
    }
    let material = SoftBodyMaterial {
        young_modulus: mat.stretch.value,
        poisson_ratio: mat.poisson.value,
        elastic_damping_ratio: mat.damping.value,
        ..SoftBodyMaterial::default()
    };
    // Contact skin a quarter cell (the library's default, half a cell, floats the prop).
    let skin = 0.25 * cell;
    let builder = builder
        .particle_radius(skin)
        .masses(masses.clone())
        .cell_model(SoftBodyCellModel::Corotational)
        .material(material)
        .surface_collider(surface_template(mat));
    let tris = boundary_faces(&builder.cells);
    let mut edge_set = std::collections::BTreeSet::new();
    for c in &builder.cells {
        for i in 0..4 {
            for j in i + 1..4 {
                edge_set.insert([c[i].min(c[j]), c[i].max(c[j])]);
            }
        }
    }
    let edges: Vec<([u32; 2], f64, f64)> = edge_set
        .into_iter()
        .map(|e| (e, (x[e[0] as usize] - x[e[1] as usize]).length(), 0.0))
        .collect();
    let mean = edges.iter().map(|e| e.1).sum::<f64>() / edges.len().max(1) as f64;
    let settings = SolverSettings {
        fidelity: fid,
        particles: x.len(),
        edge: mean,
        edge_hz: 0.0,
        bend_hz: 0.0,
        bend_cal: 0.0,
        skin,
        self_contacts: false,
        dt: 0.0,
        substeps: 0,
        extra_pgs: 0,
    };
    Ok(Built {
        kind: SoftKind::Prop,
        builder,
        tris,
        segments: Vec::new(),
        edges,
        masses,
        positions: x,
        corners: None,
        settings,
    })
}

/// Faces used by exactly one tetrahedron, wound outward (cells are positively oriented).
fn boundary_faces(cells: &[[u32; 4]]) -> Vec<[u32; 3]> {
    let mut count: std::collections::BTreeMap<[u32; 3], ([u32; 3], u32)> =
        std::collections::BTreeMap::new();
    for c in cells {
        // Faces opposite each vertex, oriented away from it.
        for f in [
            [c[1], c[2], c[3]],
            [c[0], c[3], c[2]],
            [c[0], c[1], c[3]],
            [c[0], c[2], c[1]],
        ] {
            let mut key = f;
            key.sort_unstable();
            count.entry(key).or_insert((f, 0)).1 += 1;
        }
    }
    count
        .into_values()
        .filter(|(_, n)| *n == 1)
        .map(|(f, _)| f)
        .collect()
}

/// Particle indices a pin selects.
fn select(at: &PinAt, b: &Built, name: &str) -> Result<Vec<u32>> {
    let n = b.positions.len();
    let nearest = |p: V3| {
        let mut best = (f64::MAX, 0u32);
        for (i, x) in b.positions.iter().enumerate() {
            let d = (*x - p).length_squared();
            if d < best.0 {
                best = (d, i as u32);
            }
        }
        best.1
    };
    Ok(match at {
        PinAt::Vertex(i) => {
            if *i as usize >= n {
                return Err(WorldError::Invalid(format!(
                    "'{name}': pin vertex {i} out of range"
                )));
            }
            vec![*i]
        }
        PinAt::Nearest(p) => vec![nearest(*p)],
        PinAt::Within(p, r) => {
            let v: Vec<u32> = (0..n as u32)
                .filter(|&i| (b.positions[i as usize] - *p).length() <= *r)
                .collect();
            if v.is_empty() {
                vec![nearest(*p)]
            } else {
                v
            }
        }
        PinAt::Corners => b.corners.map(|c| c.to_vec()).ok_or_else(|| {
            WorldError::Invalid(format!("'{name}': corner pins need a rectangular cloth"))
        })?,
        PinAt::Start if b.kind == SoftKind::Rope => vec![0],
        PinAt::End if b.kind == SoftKind::Rope => vec![(n - 1) as u32],
        PinAt::Fraction(f) if b.kind == SoftKind::Rope => {
            vec![(f.clamp(0.0, 1.0) * (n - 1) as f64).round() as u32]
        }
        _ => {
            return Err(WorldError::Invalid(format!(
                "'{name}': pin {at:?} only applies to ropes"
            )))
        }
    })
}

fn insert(
    engine: &mut Engine,
    group_slot: usize,
    obj: &SoftObject,
    mat: SoftMaterial,
    mut b: Built,
) -> Result<SoftObjectInfo> {
    let profile = engine.profile().clone();
    let mut pinned = Vec::new();
    let mut attach: Vec<(u32, usize)> = Vec::new();
    for pin in obj.pins() {
        let sel = select(&pin.at, &b, obj.name())?;
        match &pin.anchor {
            Anchor::World => pinned.extend(sel),
            Anchor::Body(name) => {
                let i = engine
                    .index_of(name)
                    .ok_or_else(|| WorldError::NotFound(format!("pin anchor body '{name}'")))?;
                attach.extend(sel.into_iter().map(|p| (p, i)));
            }
        }
    }
    pinned.sort_unstable();
    pinned.dedup();
    let sleep = {
        let g = engine.rules().gravity.length();
        (0.5 * profile.sleep_accel * g * 0.5).max(5e-4)
    };
    let mut builder = std::mem::take(&mut b.builder);
    builder = builder
        .pinned_particles(pinned.clone())
        .can_sleep(profile.can_sleep)
        .user_data(0);
    // Iterations from the load: a constraint chain carrying a body `r` times heavier than its
    // particles needs about `r/10` Gauss-Seidel sweeps per substep to keep the residual stretch
    // near 1 % (measured on a hanging rope: 0.7 % at r = 900 with 100 sweeps; see docs).
    let mean_particle = b.masses.iter().sum::<f64>() / b.masses.len().max(1) as f64;
    let mut held: Vec<usize> = attach.iter().map(|a| a.1).collect();
    held.sort_unstable();
    held.dedup();
    let load: f64 = held
        .iter()
        .map(|&i| {
            let rb = &engine.physics().bodies[engine.bodies()[i].handle];
            if rb.is_dynamic() {
                rb.mass()
            } else {
                0.0
            }
        })
        .sum();
    let base = match b.kind {
        SoftKind::Cloth => CLOTH_EXTRA_PGS,
        _ => builder.particle_settings.additional_pgs_iterations,
    };
    let ratio = load / mean_particle.max(1e-12);
    let extra_pgs = pgs_for(base, ratio);
    builder.particle_settings.additional_pgs_iterations = extra_pgs;
    // No contacts between the object and the bodies it is attached to: the attachment holds the
    // particle on the body's surface, where a contact would push it out again.
    if !held.is_empty() {
        let bit = Group::from_bits_truncate(1 << (31 - (group_slot % 16)));
        if let Some(t) = builder.collider_template.as_mut() {
            *t = t.clone().collision_groups(InteractionGroups::new(
                bit,
                Group::ALL,
                InteractionTestMode::And,
            ));
        }
        let handles: Vec<_> = held.iter().map(|&i| engine.bodies()[i].collider).collect();
        let phys = engine.physics_mut();
        for h in handles {
            if let Some(co) = phys.colliders.get_mut(h) {
                let g = co.collision_groups();
                co.set_collision_groups(InteractionGroups::new(
                    g.memberships,
                    g.filter & !bit,
                    g.test_mode,
                ));
            }
        }
    }
    let velocity = match obj {
        SoftObject::Cloth(c) => c.velocity,
        _ => V3::ZERO,
    };
    let phys = engine.physics_mut();
    let handle = phys
        .soft_bodies
        .insert(builder, &mut phys.bodies, &mut phys.colliders);
    let sb = &mut phys.soft_bodies[handle];
    if velocity != V3::ZERO {
        for i in 0..sb.num_particles() {
            if !sb.particles()[i].is_pinned() {
                sb.set_particle_velocity(i, velocity);
            }
        }
    }
    let root = sb.root_body();
    if let Some(rb) = phys.bodies.get_mut(root) {
        rb.activation_mut().normalized_linear_threshold = sleep;
    }
    // Attachments to engine bodies (two-way point constraints).
    let handles: Vec<_> = engine.bodies().iter().map(|eb| eb.handle).collect();
    let phys = engine.physics_mut();
    for &(p, i) in &attach {
        let h = handles[i];
        if let Some(sb) = phys.soft_bodies.get_mut(handle) {
            sb.attach_particle(p as usize, h, &phys.bodies);
        }
    }
    let mut settings = b.settings.clone();
    settings.dt = profile.dt;
    settings.substeps = profile.substeps;
    settings.extra_pgs = extra_pgs;
    let topology_key = match b.kind {
        SoftKind::Rope => fnv(b.segments.iter().flat_map(|s| s.iter().copied())),
        _ => fnv(b.tris.iter().flat_map(|t| t.iter().copied())),
    } ^ (b.positions.len() as u64);
    let mass = b.masses.iter().sum();
    Ok(SoftObjectInfo {
        name: obj.name().to_string(),
        kind: b.kind,
        handle,
        material: mat,
        tris: Arc::new(b.tris),
        segments: b.segments,
        edges: b.edges,
        pinned,
        attached: attach,
        masses: b.masses,
        mass,
        settings,
        attached_load: load,
        base_pgs: base,
        topology_key,
    })
}

/// Sweeps per substep for a load `ratio` times the mean particle mass: `ratio/10`, at least
/// `base`, at most [`MAX_EXTRA_PGS`].
fn pgs_for(base: usize, ratio: f64) -> usize {
    base.max(((ratio / 10.0).ceil() as usize).min(MAX_EXTRA_PGS))
}

/// A finished soft run: soft frames at the output rate, rigid poses, findings.
#[derive(Clone, Debug)]
pub struct SoftRun {
    pub fps: f64,
    pub objects: Vec<SoftObjectInfo>,
    /// `frames[f]`: particle positions at `f / fps`.
    pub frames: Vec<SoftFrame>,
    /// World-body poses at the same frames.
    pub rigid: Trajectory,
    /// Time each object first fell asleep (`None`: never).
    pub slept_at: Vec<Option<f64>>,
    pub findings: Report,
    pub how: Provenance,
}

/// Runs `world` with `scene` for `opts.sim.duration` seconds, sampling particles and rigid
/// poses at `opts.sim.fps` (linear interpolation between steps), then lints the result
/// (`sim::soft_lint::lint_run`).
pub fn simulate_soft(world: &World, scene: &SoftScene, opts: &SoftOptions) -> Result<SoftRun> {
    simulate_soft_sim(world, scene, opts).map(|(run, _)| run)
}

/// [`simulate_soft`], also returning the simulation in its final state for queries
/// (`sim::soft_lint::{touches, max_sag, is_settled}`) and further stepping.
pub fn simulate_soft_sim(
    world: &World,
    scene: &SoftScene,
    opts: &SoftOptions,
) -> Result<(SoftRun, SoftSim)> {
    let fps = opts.sim.fps;
    if !(fps.is_finite() && fps > 0.0) {
        return Err(WorldError::Invalid(format!(
            "output fps must be > 0, got {fps}"
        )));
    }
    let mut sim = SoftSim::new(world, scene, opts)?;
    let dt = opts.sim.profile.dt;
    let n_frames = (opts.sim.duration * fps + 1e-9).floor() as usize + 1;
    let mut frames = Vec::with_capacity(n_frames);
    let mut poses = Vec::with_capacity(n_frames);
    let mut prev = sim.frame();
    let mut prev_pose = sim.poses();
    frames.push(prev.clone());
    poses.push(prev_pose.clone());
    let mut slept_at = vec![None; sim.objects().len()];
    let total = steps_for(opts.sim.duration, dt);
    let mut finder = super::soft_lint::RunWatch::new(&sim);
    for _ in 0..total {
        sim.step();
        let cur = sim.frame();
        let cur_pose = sim.poses();
        for (k, s) in slept_at.iter_mut().enumerate() {
            if s.is_none() && sim.is_sleeping(k) {
                *s = Some(cur.t);
            }
        }
        while frames.len() < n_frames {
            let tj = frames.len() as f64 / fps;
            if tj > cur.t + 1e-9 {
                break;
            }
            let a = ((tj - prev.t) / (cur.t - prev.t)).clamp(0.0, 1.0);
            let a = if (1.0 - a).abs() < 1e-9 { 1.0 } else { a };
            let positions = prev
                .positions
                .iter()
                .zip(&cur.positions)
                .map(|(p0, p1)| {
                    p0.iter()
                        .zip(p1)
                        .map(|(x0, x1)| *x0 + (*x1 - *x0) * a)
                        .collect()
                })
                .collect();
            frames.push(SoftFrame { t: tj, positions });
            poses.push(
                prev_pose
                    .iter()
                    .zip(&cur_pose)
                    .map(|(p0, p1)| lerp_pose(p0, p1, a))
                    .collect(),
            );
            finder.observe_frame(
                &sim,
                frames.len() - 1,
                frames.last().map(|f| &f.positions[..]).unwrap_or(&[]),
            );
        }
        prev = cur;
        prev_pose = cur_pose;
    }
    while frames.len() < n_frames {
        frames.push(SoftFrame {
            t: frames.len() as f64 / fps,
            positions: prev.positions.clone(),
        });
        poses.push(prev_pose.clone());
    }
    let findings = finder.finish(&sim, world.frame_start);
    let run = SoftRun {
        fps,
        objects: sim.objects().to_vec(),
        frames,
        rigid: Trajectory {
            fps,
            names: world.bodies.iter().map(|b| b.name.clone()).collect(),
            frames: poses,
            events: Vec::new(),
            how: Some(sim.how()),
        },
        slept_at,
        findings,
        how: sim.how(),
    };
    Ok((run, sim))
}
