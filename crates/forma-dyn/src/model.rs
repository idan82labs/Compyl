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
    /// Step-size control of first-order integrators in [`ConstraintMode::Hard`] with full
    /// projection: a step whose SHAKE-type position correction is larger than this fraction
    /// of the step's own motion, `‖Δq‖_M > substep_tol · ‖h q̇‖_M`, or whose correction does
    /// not converge, is rejected and replaced by two half steps (recursively). The correction
    /// is the local error of linearising the constraints over the step, so a large ratio
    /// means the step does not resolve the constraint geometry: typically a closed loop
    /// passing close to a singular (dead-centre) configuration within one step. `∞`
    /// disables it.
    pub substep_tol: f64,
    /// Maximum number of halvings of one step (a step at this depth is accepted as it is).
    pub substep_max_depth: usize,
    /// MuJoCo's `opt.solmix` (`mjtSolMix`): mixing of `solref`/`solimp` of two geoms of equal
    /// priority. [`SOLMIX_AVERAGE`] (default) or [`SOLMIX_SERIES`].
    pub solmix: u8,
    /// MuJoCo's `opt.fricmix` (`mjtFricMix`): mixing of friction at equal priority.
    /// [`FRICMIX_MAX`] (default), [`FRICMIX_GEOMETRIC`] or [`FRICMIX_MIN`].
    pub fricmix: u8,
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
    /// projection), for comparison only. Limits are not enforced in this mode.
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
            substep_max_depth: 6,
            solmix: SOLMIX_AVERAGE,
            fricmix: FRICMIX_MAX,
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
    /// Coulomb friction loss (a constraint in MuJoCo; recorded, not yet simulated).
    pub frictionloss: f64,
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
