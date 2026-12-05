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

use rapier3d_f64::prelude::{
    CoefficientCombineRule, ColliderBuilder, ColliderHandle, FrictionModel, PhysicsWorld,
    RigidBodyBuilder, RigidBodyHandle, SharedShape, TriMeshFlags,
};

use super::forces::{drag_coefficient, BodyView, DragShape, ForceField, Wrench};
use super::mass::engine_mass_props;
use crate::math::{Pose, M3, V3};
use crate::types::{Body, BodyKind, ColliderShape, TriMeshData, World, WorldRules};
use crate::{Result, WorldError};

/// Exact engine version string used in labels and provenance notes.
pub const ENGINE: &str = "rapier3d-f64@0.36.1";

/// Solver profile (R4 §0).
///
/// | profile | dt | substeps | h | contacts | use |
/// |---|---|---|---|---|---|
/// | `accurate` | 1/240 | 4 | 1/960 | 60 Hz, static 120 Hz | single answers, validation |
/// | `fast` | 1/60 | 4 | 1/240 | engine default 30 Hz, static 60 Hz | ensembles |
/// | `stiff-stack` | 1/60 | 8 | 1/480 | 60 Hz, static 120 Hz | tall stacks |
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
    /// Let resting bodies sleep (needed to detect "settled").
    pub can_sleep: bool,
    /// Gyroscopic torque `ω × Iω` on dynamic bodies.
    pub gyroscopic: bool,
    /// Enable continuous collision detection on dynamic bodies whose smallest collider
    /// half-extent is below this many metres (thin props tunnel otherwise).
    pub ccd_below: f64,
    /// Reuse contact manifolds between full narrow-phase updates. Off by default: it made
    /// slow tipping 8° late and stacks drift (see module docs).
    pub contact_recycling: bool,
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
            gyroscopic: true,
            ccd_below: 0.02,
            contact_recycling: false,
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
            gyroscopic: true,
            ccd_below: 0.02,
            contact_recycling: false,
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
            gyroscopic: true,
            ccd_below: 0.02,
            contact_recycling: false,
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
pub struct Engine {
    phys: PhysicsWorld,
    bodies: Vec<EngineBody>,
    n_world: usize,
    rules: WorldRules,
    profile: SimProfile,
    steps: u64,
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
        Ok(Self {
            phys,
            bodies,
            n_world: world.bodies.len(),
            rules: world.rules.clone(),
            profile: profile.clone(),
            steps: 0,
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
        self.phys.step();
        self.steps += 1;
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
    let (mass, com_local, inertia_local) = if kind == BodyKind::Dynamic {
        cb = cb.mass_properties(engine_mass_props(&b.name, &b.mass)?);
        (b.mass.mass, b.mass.com_local, b.mass.inertia_local)
    } else {
        cb = cb.density(0.0);
        (0.0, b.mass.com_local, M3::ZERO)
    };
    let (handle, collider) = phys.insert(rb, cb);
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
