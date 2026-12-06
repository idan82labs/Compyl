//! The compiled model: an immutable kinematic tree with inertias, joints, degrees of freedom,
//! fixed tendons, actuators, equality constraints (as loaded) and collision geometry ([`crate::geom`]).
//!
//! Layout follows MuJoCo's compiled `mjModel` so that every array can be compared one for
//! one against MuJoCo (the S0 gate):
//! * body 0 is the world; bodies are in depth-first order, every parent precedes its children;
//! * each body carries `jntnum` joints, applied in order about their anchors (a body with
//!   several joints is a *composite* joint, e.g. two hinges for a universal joint);
//! * qpos per joint: free `[x y z qw qx qy qz]`, ball `[qw qx qy qz]`, hinge/slide one scalar
//!   measured from the joint's reference (`qpos0`);
//! * qvel per joint: free `[v_world(3); ω_local(3)]` (linear velocity of the body origin in
//!   world axes, angular velocity in body axes), ball `ω_local(3)`, hinge/slide one scalar;
//! * body inertia is stored in principal axes: centre of mass `ipos` and orientation `iquat` in
//!   the body frame, principal moments `inertia`.

use crate::constraint::Constraint;
pub use crate::geom::{ContactExclude, ContactPair, Geom, GeomType, MeshAsset};
use crate::math::{Quat, V3};

/// Joint type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointType {
    Free,
    Ball,
    Slide,
    Hinge,
}

impl JointType {
    pub fn nq(self) -> usize {
        match self {
            JointType::Free => 7,
            JointType::Ball => 4,
            _ => 1,
        }
    }
    pub fn nv(self) -> usize {
        match self {
            JointType::Free => 6,
            JointType::Ball => 3,
            _ => 1,
        }
    }
}

/// Numerical integrator (MuJoCo's `opt.integrator`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Integrator {
    /// Semi-implicit Euler; implicit in joint damping (MuJoCo `Euler`).
    Euler,
    /// Classic 4th-order Runge–Kutta with MuJoCo's Munthe-Kaas correction for rotations.
    Rk4,
    /// Velocity-implicit in damping and actuator velocity terms, plus the gyroscopic term of
    /// free rigid subtrees (MuJoCo `implicitfast`).
    ImplicitFast,
    /// Lie-group variational integrator (trapezoidal discrete Lagrangian, implicit): symplectic,
    /// second order, conserves the momentum of free trees under internal forces exactly
    /// ([`crate::variational`]). Not a MuJoCo integrator; set programmatically.
    Variational,
}

/// Disable flags that affect the smooth dynamics (a subset of MuJoCo's `mjtDisableBit`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Disable {
    pub gravity: bool,
    pub spring: bool,
    pub damper: bool,
    pub actuation: bool,
    pub clampctrl: bool,
    pub eulerdamp: bool,
    /// Contacts (not simulated in this slice; recorded for the collision adapter).
    pub contact: bool,
    /// All constraints (equality, limits, friction loss, contacts).
    pub constraint: bool,
    pub equality: bool,
    pub limit: bool,
    pub frictionloss: bool,
    /// MuJoCo's `solref[0] ≥ 2·timestep` safety clamp (soft mode only).
    pub refsafe: bool,
    /// MuJoCo's `filterparent` flag: when set (disabled), contacts between a body and its
    /// parent are no longer filtered out (collision layer).
    pub filterparent: bool,
    /// MuJoCo's `multiccd` disable flag (bit 19 in 4.1): when set, convex pairs produce a
    /// single contact point instead of a multi-point manifold (collision layer).
    pub multiccd: bool,
}

/// Simulation options.
#[derive(Clone, Debug)]
pub struct Options {
    pub timestep: f64,
    pub gravity: V3,
    pub integrator: Integrator,
    pub disable: Disable,
    /// How holonomic constraints and limits are enforced.
    pub constraint_mode: ConstraintMode,
    /// Position-projection tolerance (m or rad, absolute, plus a few ulps of the coordinates).
    pub projection_tol: f64,
    /// Maximum Newton iterations of the position projection.
    pub projection_iters: usize,
    /// Which post-step projections run in [`ConstraintMode::Hard`].
    pub projection: Projection,
    /// Step-size control in [`ConstraintMode::Hard`] with full projection (Euler,
    /// implicitfast, RK4): a step whose position correction (SHAKE-type for the first-order
    /// integrators, the plain projection for RK4) is larger than this fraction of the step's
    /// own motion, `‖Δq‖_M > substep_tol · ‖h q̇‖_M`, or whose correction or projection does
    /// not converge (unless the constraints are inconsistent, which no step size fixes), is
    /// rejected and replaced by two half steps (recursively). The correction
    /// is the local error of linearising the constraints over the step, so a large ratio
    /// means the step does not resolve the constraint geometry: typically a closed loop
    /// passing close to a singular (dead-centre) configuration within one step. `∞`
    /// disables it.
    pub substep_tol: f64,
    /// RK4 only, with [`Options::substep_tol`]: the largest accepted velocity-projection
    /// correction relative to the velocity, `‖Δq̇‖_M / ‖q̇‖_M` (`ConWork::vel_rel`). On a step
    /// that resolves the constraint geometry it is at roundoff to 1e-9; where a closed loop
    /// passes a dead centre within one step it reaches 1e-4, and that one step changes the
    /// momentum of a free-floating mechanism by that order. **Off (`∞`) by default:** at
    /// 1e-6 the free-floating parallelogram keeps its momentum to the unpinned tree's level
    /// (`tests/constraint_physics.rs`), but halving steps at a dead centre degrades the
    /// redundant parallelogram's trajectory (`verify_parallelogram_redundant`: 9.4e-9 →
    /// 6.0e-7 rad); both measured in `DYNAMICS.md` §3.1.3. The underlying limit is the
    /// acceleration solve near a dead centre, not this control.
    pub substep_vel_tol: f64,
    /// Maximum number of halvings of one step (a step at this depth is accepted as it is).
    pub substep_max_depth: usize,
    /// MuJoCo's `opt.solmix` (`mjtSolMix`): mixing of `solref`/`solimp` of two geoms of equal
    /// priority. [`SOLMIX_AVERAGE`] (default) or [`SOLMIX_SERIES`].
    pub solmix: u8,
    /// MuJoCo's `opt.fricmix` (`mjtFricMix`): mixing of friction at equal priority.
    /// [`FRICMIX_MAX`] (default), [`FRICMIX_GEOMETRIC`] or [`FRICMIX_MIN`].
    pub fricmix: u8,
    /// Friction cone of contacts with `condim > 1` (MuJoCo `opt.cone`). Default elliptic
    /// ([`ContactProfile::forma`]); MuJoCo's default is pyramidal.
    pub cone: Cone,
    /// Ratio of frictional to normal impedance (MuJoCo `opt.impratio`). Default 100
    /// ([`ContactProfile::forma`]); MuJoCo's default is 1.
    pub impratio: f64,
    /// Reference velocity of the contact rows ([`ContactDamping`]). Default
    /// [`ContactDamping::Step`]; MuJoCo's model is [`ContactDamping::Solref`].
    pub contact_damping: ContactDamping,
    /// Termination of the convex constraint solve ([`crate::solver`]): it stops when the
    /// scaled cost improvement or gradient norm falls below this (MuJoCo `opt.tolerance`,
    /// default 1e-8). `0` is the accuracy mode: Newton iterations continue until the cost
    /// stops decreasing at rounding level (or `iterations` is reached).
    pub tolerance: f64,
    /// Maximum Newton iterations of the convex solve (MuJoCo `opt.iterations`, default 100).
    pub iterations: usize,
    /// Maximum iterations of the exact line search (MuJoCo `opt.ls_iterations`, default 50).
    pub ls_iterations: usize,
    /// Line-search tolerance relative to the initial slope (MuJoCo `opt.ls_tolerance`,
    /// default 0.01).
    pub ls_tolerance: f64,
}

/// The damping part of a contact row's reference acceleration `aref`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactDamping {
    /// MuJoCo's soft model: `aref = −B·v − K·d·(dist − margin)` on every row, with `B`, `K`
    /// from `solref` (friction rows: `K = 0`, `B` from `solreffriction`). Its friction rows
    /// relax the slip velocity over the time constant (`1/B` ≈ 10 ms at the default
    /// `solref`) while the sticking force follows the free acceleration at once; when the
    /// load reverses during that lag the friction force does positive work (a thrown box
    /// gains up to 2.2e-6 of its energy while in contact; docs/world/DYNAMICS.md §3.1.2).
    Solref,
    /// Velocity level (the engine default): every contact row targets zero velocity at the end
    /// of the step, `aref = −J v/h`, plus a gap term on the normal: inside the speculative band
    /// (`0 ≤ dist < margin`) `−dist/h²` (the normal velocity may close the gap in this step
    /// but not cross it), in penetration the spring `−K·d·dist` (`K` from `solref`). Over a
    /// step the friction rows do work `h²·fᵀy ≤ 0` (`y = J a − aref`, `J v⁺ = h·y`; the
    /// friction cost φ is convex with its minimum at `y = 0` and `f = −∇φ(y)`, so
    /// `fᵀy ≤ φ(0) − φ(y) ≤ 0`): friction never adds energy. The normal and friction rows are
    /// decoupled; the friction bound is `friction · f_n` at a fixed point over solves. The surface is at `dist = 0`; `margin` is only the band in which a
    /// contact acts before touchdown.
    Step,
}

/// Defaults of the contact parameters that MJCF leaves unspecified, and the contact model.
/// [`ContactProfile::forma`] is the engine default, the set under which every contact gate
/// passes; [`ContactProfile::mujoco_defaults`] reproduces MuJoCo for parity runs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactProfile {
    pub cone: Cone,
    pub impratio: f64,
    pub damping: ContactDamping,
    /// Default geom `solref`.
    pub solref: [f64; 2],
    /// Default geom `solimp`.
    pub solimp: [f64; 5],
    /// Default geom `margin` (per geom; a contact pair's margin is the sum of its geoms').
    pub margin: f64,
}

impl ContactProfile {
    /// The engine default: elliptic cones, `impratio` 100, velocity-level contact rows, a
    /// penetration spring of time constant 5 ms, impedance 0.99 → 0.999 over 1 mm (each step
    /// a row removes 99 % of its velocity error, not MuJoCo's 90 %), a 1 cm default margin per
    /// geom. A pair's margin is the sum of its geoms' (MuJoCo 4.1), so the speculative band of
    /// two default geoms (planes included) is 2 cm; against a geom with margin 0 it is 1 cm.
    pub const fn forma() -> Self {
        ContactProfile {
            cone: Cone::Elliptic,
            impratio: 100.0,
            damping: ContactDamping::Step,
            solref: [0.005, 1.0],
            solimp: [0.99, 0.999, 0.001, 0.5, 2.0],
            margin: 0.01,
        }
    }

    /// MuJoCo's defaults: pyramidal cones, `impratio` 1, its soft model, `solref` (0.02, 1),
    /// `solimp` (0.9, 0.95, 0.001, 0.5, 2), no margin.
    pub const fn mujoco_defaults() -> Self {
        ContactProfile {
            cone: Cone::Pyramidal,
            impratio: 1.0,
            damping: ContactDamping::Solref,
            solref: [0.02, 1.0],
            solimp: [0.9, 0.95, 0.001, 0.5, 2.0],
            margin: 0.0,
        }
    }
}

impl Default for ContactProfile {
    fn default() -> Self {
        Self::forma()
    }
}

/// Friction cone model of the convex constraint solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Cone {
    /// `2(condim − 1)` unilateral edge rows (MuJoCo's default).
    Pyramidal,
    /// One elliptic cone per contact.
    Elliptic,
}

/// `opt.solmix`: arithmetic average (MuJoCo's `mjSOLMIX_AVERAGE`, default).
pub const SOLMIX_AVERAGE: u8 = 0;
/// `opt.solmix`: series compliance (`mjSOLMIX_SERIES`).
pub const SOLMIX_SERIES: u8 = 1;
/// `opt.fricmix`: maximum (`mjFRICMIX_MAX`, default).
pub const FRICMIX_MAX: u8 = 0;
/// `opt.fricmix`: geometric mean (`mjFRICMIX_GEOMETRIC`).
pub const FRICMIX_GEOMETRIC: u8 = 1;
/// `opt.fricmix`: minimum (`mjFRICMIX_MIN`).
pub const FRICMIX_MIN: u8 = 2;

/// Post-step projections of [`ConstraintMode::Hard`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Projection {
    /// Position then velocity projection (default).
    Full,
    /// Velocity projection only: the classic velocity-level baseline (positions drift).
    VelocityOnly,
    /// Neither: acceleration-level constraint solve only.
    None,
}

/// Enforcement of holonomic constraints and joint limits.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConstraintMode {
    /// Exact: acceleration-level constraint solve with the tree factor, then a position
    /// projection and a velocity projection after every step (default).
    Hard,
    /// MuJoCo's soft equality model (`solref`/`solimp` impedance, regularised solve, no
    /// projection), for comparison only. With contacts, friction loss or a limit row present,
    /// every row goes through the convex solve (MuJoCo's soft limits, `dist < margin`).
    MujocoSoft,
}

impl Default for Options {
    fn default() -> Self {
        Options {
            timestep: 0.002,
            gravity: [0.0, 0.0, -9.81],
            integrator: Integrator::Euler,
            disable: Disable::default(),
            constraint_mode: ConstraintMode::Hard,
            projection_tol: 1e-12,
            projection_iters: 12,
            projection: Projection::Full,
            substep_tol: 0.05,
            substep_vel_tol: f64::INFINITY,
            substep_max_depth: 6,
            solmix: SOLMIX_AVERAGE,
            fricmix: FRICMIX_MAX,
            cone: ContactProfile::forma().cone,
            impratio: ContactProfile::forma().impratio,
            contact_damping: ContactProfile::forma().damping,
            tolerance: 1e-8,
            iterations: 100,
            ls_iterations: 50,
            ls_tolerance: 0.01,
        }
    }
}

/// One rigid body.
#[derive(Clone, Debug)]
pub struct Body {
    pub name: String,
    /// Parent body; the world (0) is its own parent.
    pub parent: usize,
    /// Root of the kinematic tree this body belongs to (a child of the world); 0 for the world.
    pub root: usize,
    /// Position and orientation of the body frame in the parent frame (at qpos0 / zero joint).
    pub pos: V3,
    pub quat: Quat,
    /// Centre of mass and principal-axes orientation in the body frame.
    pub ipos: V3,
    pub iquat: Quat,
    pub mass: f64,
    /// Principal moments of inertia about the centre of mass.
    pub inertia: V3,
    pub jntadr: usize,
    pub jntnum: usize,
    pub dofadr: usize,
    pub dofnum: usize,
    /// Mass of the subtree rooted here.
    pub subtreemass: f64,
    /// Gravity compensation fraction (MuJoCo `gravcomp`).
    pub gravcomp: f64,
}

/// One joint.
#[derive(Clone, Debug)]
pub struct Joint {
    pub name: String,
    pub jtype: JointType,
    pub body: usize,
    pub qposadr: usize,
    pub dofadr: usize,
    /// Anchor in the body frame.
    pub pos: V3,
    /// Unit axis in the body frame (hinge/slide).
    pub axis: V3,
    pub stiffness: f64,
    pub limited: bool,
    pub range: [f64; 2],
    /// Solver parameters of the limit (MuJoCo `solreflimit`, `solimplimit`), kept for the
    /// soft-constraint comparison mode.
    pub solref: [f64; 2],
    pub solimp: [f64; 5],
    /// Limit rows exist while the distance to the limit is below this (MuJoCo `margin`).
    pub margin: f64,
    /// Joint-level actuator force limit (MuJoCo `actuatorfrclimited`/`actuatorfrcrange`):
    /// the total `qfrc_actuator` of a hinge or slide dof is clamped to `actfrcrange`.
    pub actfrclimited: bool,
    pub actfrcrange: [f64; 2],
}

/// One degree of freedom.
#[derive(Clone, Debug)]
pub struct Dof {
    pub body: usize,
    pub jnt: usize,
    /// Parent dof in the tree, `None` for a dof attached to the world.
    pub parent: Option<usize>,
    pub armature: f64,
    pub damping: f64,
    /// Coulomb friction loss: a row of the convex constraint solve ([`crate::solver`]),
    /// which runs with contacts or in [`ConstraintMode::MujocoSoft`]; not simulated by the
    /// hard solve.
    pub frictionloss: f64,
    /// Solver parameters of the friction-loss row (MuJoCo `solreffriction`, `solimpfriction`).
    pub solref_friction: [f64; 2],
    pub solimp_friction: [f64; 5],
}

/// A fixed tendon: `length = Σ coef_k · qpos[joint_k]` (hinge/slide joints only).
#[derive(Clone, Debug)]
pub struct Tendon {
    pub name: String,
    /// (joint index, coefficient)
    pub wraps: Vec<(usize, f64)>,
    pub stiffness: f64,
    pub damping: f64,
    /// Spring dead-band `[lower, upper]` (MuJoCo `springlength`).
    pub lengthspring: [f64; 2],
    pub limited: bool,
    pub range: [f64; 2],
    /// Limit solver parameters (`solreflimit`, `solimplimit`) and margin.
    pub solref: [f64; 2],
    pub solimp: [f64; 5],
    pub margin: f64,
}

/// Actuator transmission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Transmission {
    /// Hinge or slide joint.
    Joint(usize),
    /// Fixed tendon.
    Tendon(usize),
}

/// Activation dynamics (MuJoCo `dyntype`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DynType {
    None,
    /// `act_dot = ctrl`.
    Integrator,
    /// `act_dot = (ctrl − act)/τ`, explicit Euler update.
    Filter,
    /// The same filter integrated exactly over a step.
    FilterExact,
}

/// Gain type (MuJoCo `gaintype`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GainType {
    Fixed,
    Affine,
}

/// Bias type (MuJoCo `biastype`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BiasType {
    None,
    Affine,
}

/// One actuator with MuJoCo semantics:
/// `force = gain · input + bias`, `input = ctrl` (no activation) or `act`;
/// fixed gain `gainprm[0]`, affine gain/bias `p0 + p1·length + p2·velocity`;
/// `length = gear·(transmission length)`, generalised force `= gear·J_trnᵀ·force`.
#[derive(Clone, Debug)]
pub struct Actuator {
    pub name: String,
    pub trn: Transmission,
    pub gear: f64,
    pub dyntype: DynType,
    pub gaintype: GainType,
    pub biastype: BiasType,
    pub dynprm: [f64; 3],
    pub gainprm: [f64; 3],
    pub biasprm: [f64; 3],
    pub ctrllimited: bool,
    pub ctrlrange: [f64; 2],
    pub forcelimited: bool,
    pub forcerange: [f64; 2],
    pub actlimited: bool,
    pub actrange: [f64; 2],
    /// Use the next-step activation in the force (MuJoCo `actearly`).
    pub actearly: bool,
    /// Address in `act` (`None` without activation dynamics).
    pub actadr: Option<usize>,
}

/// A named frame on a body.
#[derive(Clone, Debug)]
pub struct Site {
    pub name: String,
    pub body: usize,
    pub pos: V3,
    pub quat: Quat,
}

/// A stored state.
#[derive(Clone, Debug)]
pub struct Keyframe {
    pub name: String,
    pub qpos: Vec<f64>,
    pub qvel: Vec<f64>,
    pub ctrl: Vec<f64>,
    pub act: Vec<f64>,
}

/// The compiled model.
#[derive(Clone, Debug)]
pub struct Model {
    pub name: String,
    pub opt: Options,
    pub nq: usize,
    pub nv: usize,
    pub nu: usize,
    pub na: usize,
    pub bodies: Vec<Body>,
    pub joints: Vec<Joint>,
    pub dofs: Vec<Dof>,
    pub qpos0: Vec<f64>,
    pub qpos_spring: Vec<f64>,
    pub tendons: Vec<Tendon>,
    pub actuators: Vec<Actuator>,
    /// Holonomic constraints: MJCF `<equality>` elements, plus any added through the API.
    pub constraints: Vec<Constraint>,
    /// Collision geometry, grouped by body in MuJoCo's order (see [`crate::geom`]).
    pub geoms: Vec<Geom>,
    /// Per body, the range `(first, count)` of its geoms in `geoms`.
    pub body_geoms: Vec<(usize, usize)>,
    /// Mesh assets referenced by [`Geom::mesh`].
    pub meshes: Vec<MeshAsset>,
    /// Explicit contact pairs (`<contact><pair>`).
    pub contact_pairs: Vec<ContactPair>,
    /// Excluded body pairs (`<contact><exclude>`).
    pub contact_excludes: Vec<ContactExclude>,
    pub sites: Vec<Site>,
    pub keyframes: Vec<Keyframe>,
    /// Sparse lower-triangular structure of the joint-space inertia: row `i` holds the
    /// ancestors of dof `i` in increasing order, then `i` itself (MuJoCo's `M_rowadr`,
    /// `M_rownnz`, `M_colind`).
    pub m_rowadr: Vec<usize>,
    pub m_rownnz: Vec<usize>,
    pub m_colind: Vec<usize>,
    /// Joints driven by an actuator (Euler's implicit-damping switch, as in MuJoCo).
    pub jnt_actuated: Vec<bool>,
    /// Free joints whose subtree has no other degree of freedom (implicitfast gyroscopic block).
    pub jnt_free_rigid: Vec<bool>,
    /// Items the loader read but this slice does not simulate (e.g. contact pairs, sensors).
    pub ignored: Vec<String>,
    /// Mean inverse translational / rotational inertia seen at each body's COM at qpos0
    /// (MuJoCo `body_invweight0`; used only by [`ConstraintMode::MujocoSoft`]).
    pub body_invweight0: Vec<[f64; 2]>,
    /// Mean inverse inertia per dof at qpos0 (MuJoCo `dof_invweight0`).
    pub dof_invweight0: Vec<f64>,
    /// Inverse inertia seen by each fixed tendon at qpos0 (MuJoCo `tendon_invweight0`).
    pub tendon_invweight0: Vec<f64>,
    /// Mean diagonal of the joint-space inertia at qpos0 (MuJoCo `stat.meaninertia`): the
    /// scale of the convex solve's termination test.
    pub meaninertia: f64,
}

impl Model {
    pub fn nbody(&self) -> usize {
        self.bodies.len()
    }
    pub fn njnt(&self) -> usize {
        self.joints.len()
    }
    /// Number of stored entries of the sparse inertia matrix.
    pub fn nc(&self) -> usize {
        self.m_colind.len()
    }

    pub fn body_id(&self, name: &str) -> Option<usize> {
        self.bodies.iter().position(|b| b.name == name)
    }
    pub fn joint_id(&self, name: &str) -> Option<usize> {
        self.joints.iter().position(|j| j.name == name)
    }
    pub fn actuator_id(&self, name: &str) -> Option<usize> {
        self.actuators.iter().position(|a| a.name == name)
    }
    pub fn site_id(&self, name: &str) -> Option<usize> {
        self.sites.iter().position(|s| s.name == name)
    }

    /// Total mass of all bodies.
    pub fn total_mass(&self) -> f64 {
        self.bodies.iter().map(|b| b.mass).sum()
    }

    /// Fill the derived structure (dof tree, sparsity, subtree masses, roots, flags).
    /// Called by the loaders after bodies, joints and dofs are in place; call it again after
    /// editing the tree by hand.
    pub fn finalize(&mut self) {
        self.nq = self.joints.iter().map(|j| j.jtype.nq()).sum();
        self.nv = self.dofs.len();
        self.nu = self.actuators.len();
        self.na = self.actuators.iter().filter(|a| a.actadr.is_some()).count();
        let nb = self.bodies.len();
        // roots
        for i in 0..nb {
            let p = self.bodies[i].parent;
            self.bodies[i].root = if i == 0 {
                0
            } else if p == 0 {
                i
            } else {
                self.bodies[p].root
            };
        }
        // subtree masses
        for b in self.bodies.iter_mut() {
            b.subtreemass = b.mass;
        }
        for i in (1..nb).rev() {
            let p = self.bodies[i].parent;
            let m = self.bodies[i].subtreemass;
            if p != i {
                self.bodies[p].subtreemass += m;
            }
        }
        if nb > 0 {
            // the world's own mass is not part of any tree, but MuJoCo reports the sum
            self.bodies[0].subtreemass =
                self.bodies.iter().skip(1).map(|b| b.mass).sum::<f64>() + self.bodies[0].mass;
        }
        // dof parents: previous dof in the same body, else last dof of the nearest ancestor
        // with dofs
        for i in 0..nb {
            let b = &self.bodies[i];
            let (adr, num) = (b.dofadr, b.dofnum);
            for k in 0..num {
                let d = adr + k;
                let parent = if k > 0 {
                    Some(d - 1)
                } else {
                    let mut p = self.bodies[i].parent;
                    let mut found = None;
                    while p != 0 {
                        let pb = &self.bodies[p];
                        if pb.dofnum > 0 {
                            found = Some(pb.dofadr + pb.dofnum - 1);
                            break;
                        }
                        p = pb.parent;
                    }
                    found
                };
                self.dofs[d].parent = parent;
            }
        }
        // sparse inertia structure
        self.m_rowadr.clear();
        self.m_rownnz.clear();
        self.m_colind.clear();
        for i in 0..self.nv {
            let mut anc = Vec::new();
            let mut j = self.dofs[i].parent;
            while let Some(p) = j {
                anc.push(p);
                j = self.dofs[p].parent;
            }
            anc.reverse();
            self.m_rowadr.push(self.m_colind.len());
            self.m_rownnz.push(anc.len() + 1);
            self.m_colind.extend(anc);
            self.m_colind.push(i);
        }
        // actuated joints
        self.jnt_actuated = vec![false; self.joints.len()];
        for a in &self.actuators {
            if let Transmission::Joint(j) = a.trn {
                self.jnt_actuated[j] = true;
            }
        }
        // free rigid subtrees
        self.jnt_free_rigid = vec![false; self.joints.len()];
        for (j, jn) in self.joints.iter().enumerate() {
            if jn.jtype != JointType::Free || self.bodies[jn.body].jntnum != 1 {
                continue;
            }
            let root = jn.body;
            let mut dofs_in_tree = 0;
            for (bi, b) in self.bodies.iter().enumerate() {
                if bi != 0
                    && self.bodies[bi].root == self.bodies[root].root
                    && self.is_descendant(bi, root)
                {
                    dofs_in_tree += b.dofnum;
                }
            }
            self.jnt_free_rigid[j] = dofs_in_tree == 6;
        }
    }

    /// `true` if body `b` is `anc` or one of its descendants.
    pub fn is_descendant(&self, mut b: usize, anc: usize) -> bool {
        loop {
            if b == anc {
                return true;
            }
            if b == 0 {
                return false;
            }
            b = self.bodies[b].parent;
        }
    }
}
