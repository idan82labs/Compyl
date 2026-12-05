//! Shared contracts. Every track compiles against these; change them only through the lead.
//!
//! Conventions: right-handed, Z-up, metres, kilograms, seconds, radians. A [`Pose`] is
//! `world_from_local`. Nothing here hides uncertainty: values that are not exact carry a
//! [`Provenance`].

use std::sync::Arc;

use crate::math::{Pose, M3, V3};

/// How a value was obtained. Shown to the agent on every answer.
#[derive(Clone, Debug, PartialEq)]
pub enum Provenance {
    /// Closed-form from exact geometry (e.g. mass properties of a watertight mesh).
    Exact,
    /// Result of a simulation run; reproducible from the seed and step.
    Simulated { seed: u64, dt: f64 },
    /// A fallback or assumption; `reason` is a short machine code such as `OPEN_MESH_HULL`.
    Estimated { reason: String },
}

impl Provenance {
    /// Short tag for text replies: `exact`, `simulated`, `estimated`.
    pub fn tag(&self) -> &'static str {
        match self {
            Provenance::Exact => "exact",
            Provenance::Simulated { .. } => "simulated",
            Provenance::Estimated { .. } => "estimated",
        }
    }
}

/// Triangle mesh in a body's local frame.
#[derive(Clone, Debug, Default)]
pub struct TriMeshData {
    pub verts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    /// True when the mesh is closed and consistently oriented (mass properties are exact).
    pub watertight: bool,
}

/// Mass properties about the centre of mass, in the body's local frame.
#[derive(Clone, Debug)]
pub struct MassProps {
    pub mass: f64,
    pub volume: f64,
    pub com_local: V3,
    /// Inertia tensor about the centre of mass, local axes, kg·m².
    pub inertia_local: M3,
    pub how: Provenance,
}

/// Physical surface/bulk material.
#[derive(Clone, Debug)]
pub struct PhysMaterial {
    pub name: String,
    /// kg/m³
    pub density: f64,
    /// Coulomb friction coefficient (static ≈ kinetic in v1).
    pub friction: f64,
    /// Coefficient of restitution, 0..1.
    pub restitution: f64,
    pub how: Provenance,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyKind {
    /// Never moves (floor, walls, furniture declared fixed).
    Static,
    /// Moved by physics.
    Dynamic,
    /// Moved by animation; pushes dynamic bodies, is not pushed back.
    Kinematic,
}

/// Collision shape in the body's local frame.
#[derive(Clone, Debug)]
pub enum ColliderShape {
    Box {
        half: V3,
    },
    Sphere {
        r: f64,
    },
    /// Capsule along local `axis` (unit), centred at the origin.
    Capsule {
        half_height: f64,
        r: f64,
        axis: V3,
    },
    /// Convex hull of these points.
    Convex {
        points: Vec<V3>,
    },
    /// Exact triangles. Valid for static and kinematic bodies; dynamic bodies should use
    /// `Convex` or `Compound`.
    TriMesh,
    Compound(Vec<(Pose, ColliderShape)>),
}

#[derive(Clone, Debug)]
pub struct Body {
    /// Unique, as the user knows it (Blender object name or Forma part name).
    pub name: String,
    pub kind: BodyKind,
    pub mesh: Arc<TriMeshData>,
    /// Pose at the start frame.
    pub rest: Pose,
    pub collider: ColliderShape,
    pub mass: MassProps,
    pub material: PhysMaterial,
    /// Machine-readable notes for the agent, e.g. `MASS_EST`, `ROLE_GUESSED`.
    pub notes: Vec<String>,
}

/// The rules of this world. Everything downstream reads gravity from here.
#[derive(Clone, Debug)]
pub struct WorldRules {
    /// m/s². Default (0, 0, -9.80665).
    pub gravity: V3,
    /// Uniform wind velocity, m/s.
    pub wind: V3,
    /// Air density kg/m³ for quadratic drag; 0 disables drag.
    pub air_density: f64,
    /// Simulation step, seconds. Default 1/240.
    pub dt: f64,
    /// Master seed for every stochastic choice.
    pub seed: u64,
}

impl Default for WorldRules {
    fn default() -> Self {
        Self {
            gravity: V3::new(0.0, 0.0, -crate::math::G_EARTH),
            wind: V3::ZERO,
            air_density: 0.0,
            dt: 1.0 / 240.0,
            seed: 0,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct World {
    pub rules: WorldRules,
    pub bodies: Vec<Body>,
    pub characters: Vec<crate::skeleton::Character>,
    /// Frames per second of the host timeline.
    pub fps: f64,
    /// First frame number on the host timeline.
    pub frame_start: i32,
}

impl World {
    pub fn body(&self, name: &str) -> Option<&Body> {
        self.bodies.iter().find(|b| b.name == name)
    }
    pub fn character(&self, name: &str) -> Option<&crate::skeleton::Character> {
        self.characters.iter().find(|c| c.name == name)
    }
}

/// Sampled rigid-body motion. `frames[f][i]` is the pose of `names[i]` at frame `f`.
#[derive(Clone, Debug, Default)]
pub struct Trajectory {
    pub fps: f64,
    pub names: Vec<String>,
    pub frames: Vec<Vec<Pose>>,
    pub events: Vec<ContactEvent>,
    pub how: Option<Provenance>,
}

#[derive(Clone, Debug)]
pub struct ContactEvent {
    /// Seconds from the start of the trajectory.
    pub t: f64,
    pub a: String,
    pub b: String,
    pub point: V3,
    /// Unit normal pointing from `a` to `b`.
    pub normal: V3,
    /// N·s; 0 for end events.
    pub impulse: f64,
    pub began: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    Pass,
    Warn,
    Fail,
}

/// One itemized, located, numeric diagnostic.
#[derive(Clone, Debug)]
pub struct Finding {
    /// Stable code, e.g. `M1_SKATE`, `STABLE_TOPPLE`, `CAM_OCCLUDED`.
    pub code: String,
    pub severity: Severity,
    /// Body, character, bone or camera the finding is about.
    pub subject: String,
    /// Inclusive host-timeline frame range, when the finding is local in time.
    pub frames: Option<(i32, i32)>,
    pub value: f64,
    pub limit: f64,
    pub unit: &'static str,
    /// One line, ≤ 100 characters.
    pub message: String,
    /// Suggested fix, when one is known.
    pub fix: Option<String>,
    pub how: Provenance,
}

#[derive(Clone, Debug, Default)]
pub struct Report {
    pub findings: Vec<Finding>,
}

impl Report {
    pub fn worst(&self) -> Severity {
        self.findings
            .iter()
            .map(|f| f.severity)
            .max()
            .unwrap_or(Severity::Pass)
    }
    pub fn fails(&self) -> usize {
        self.findings
            .iter()
            .filter(|f| f.severity == Severity::Fail)
            .count()
    }
}
