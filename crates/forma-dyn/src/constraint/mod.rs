//! Holonomic constraints and joint limits, enforced exactly.
//!
//! # Kinds
//!
//! * [`ConstraintKind::Connect`]: a point of body 1 coincides with a point of body 2 (3 rows,
//!   a spherical loop closure).
//! * [`ConstraintKind::Weld`]: body 2 keeps a fixed pose relative to body 1 (6 rows).
//! * [`ConstraintKind::Hinge`]: a revolute loop closure: a common point and a common axis
//!   (5 rows).
//! * [`ConstraintKind::Coupling`]: a scalar law between two joint coordinates,
//!   `g = (q_a − q_a⁰) − f(q_b − q_b⁰) = 0`, with `f` one of [`Coupling`] (gear, rack, screw,
//!   belt, linear, polynomial, cam table, Geneva), or `q_a − q_a⁰ = f(0)` with no `b`.
//! * Joint and fixed-tendon limits `lo ≤ q ≤ hi` (unilateral rows, built on the fly).
//!
//! # Method ([`ConstraintMode::Hard`], the default)
//!
//! 1. **Acceleration level, inside the dynamics.** With the tree factor `M = LᵀDL` from the
//!    position stage, `Y = M⁻¹Jᵀ` is formed by sparse back-substitution, `A = J M⁻¹ Jᵀ`, and the
//!    multipliers solve `A λ = −J̇q̇ − J q̈₀` (`q̈₀` the unconstrained acceleration), so
//!    `q̈ = q̈₀ + Y λ` and the generalised constraint force is `Jᵀλ`. This is the range-space
//!    (Schur-complement) form of the KKT system `[M Jᵀ; J 0]` (Featherstone, *Rigid Body
//!    Dynamics Algorithms*, 2008, §8.1–8.3). Redundant rows (e.g. the out-of-plane row of a
//!    planar loop) are handled by proximal iterations `(A + μI) λₖ₊₁ = b + μ λₖ`, which
//!    converge to the solution nearest the start (Carpentier, Budhiraja, Mansard, "Proximal
//!    and sparse resolution of constrained dynamic equations", RSS 2021). Unilateral rows
//!    (limits) are resolved by an active set (`λ ≥ 0`, `J q̈ + J̇q̇ ≥ 0`, complementary).
//! 2. **Position projection after each step.** Newton iterations on `g(q) = 0` in the
//!    `M`-metric: `Δq = −M⁻¹Jᵀ(J M⁻¹ Jᵀ)⁻¹ g` until `|g| ≤ tol` (Ascher, Chin, Petzold, Reich,
//!    "Stabilization of constrained mechanical systems with DAEs and invariant manifolds",
//!    1995; Hairer, Lubich, Wanner, *Geometric Numerical Integration*, §IV.4; Cline & Pai,
//!    "Post-stabilization for rigid body simulation with contact and constraints", ICRA 2003).
//!    Violated limits are projected back to their bound.
//! 3. **Velocity projection.** `q̇ ← q̇ − M⁻¹Jᵀ(J M⁻¹ Jᵀ)⁻¹ J q̇` at the projected position, with
//!    limit rows included only where the joint sits on its bound and moves outward (an
//!    inelastic stop).
//!
//! No Baumgarte terms are used: drift is removed by the projection, not by feedback.
//!
//! [`ConstraintMode::MujocoSoft`] instead reproduces MuJoCo's soft equality model (impedance
//! from `solref`/`solimp`, regulariser from `invweight0`), for side-by-side comparison.

use crate::data::Data;
use crate::forward::{integrate_pos, normalize_quat};
use crate::jac::{add_point_jac, bias_acc, point_kin};
use crate::math::{self, add3, cross, dot3, mat_vec, mul_quat, neg_quat, sub3, Quat, V3};
use crate::model::{ConstraintMode, Integrator, JointType, Model, Projection};
use crate::spatial::Motion;
use crate::{smooth, DynError, Result};

/// A periodic, twice continuously differentiable lift table (cubic spline through equally
/// spaced samples over one period), e.g. a cam profile `lift(θ)`.
#[derive(Clone, Debug)]
pub struct CamTable {
    period: f64,
    y: Vec<f64>,
    /// Second derivatives at the knots.
    m2: Vec<f64>,
}

impl CamTable {
    /// Periodic cubic spline through `values[i]` at `x = i · period / n`.
    pub fn periodic(values: Vec<f64>, period: f64) -> Result<CamTable> {
        let n = values.len();
        if n < 4 || period.is_nan() || period <= 0.0 || values.iter().any(|v| !v.is_finite()) {
            return Err(DynError::Invalid(
                "cam table needs at least 4 finite samples and a positive period".into(),
            ));
        }
        let h = period / n as f64;
        // cyclic tridiagonal system M[i-1] + 4 M[i] + M[i+1] = 6/h² (y[i+1] − 2y[i] + y[i-1]);
        // strictly diagonally dominant, so Gauss–Seidel contracts by at least 1/2 per sweep
        let rhs: Vec<f64> = (0..n)
            .map(|i| {
                6.0 / (h * h) * (values[(i + 1) % n] - 2.0 * values[i] + values[(i + n - 1) % n])
            })
            .collect();
        let mut m2 = vec![0.0; n];
        for _ in 0..400 {
            let mut change = 0.0f64;
            for i in 0..n {
                let v = (rhs[i] - m2[(i + n - 1) % n] - m2[(i + 1) % n]) / 4.0;
                change = change.max((v - m2[i]).abs());
                m2[i] = v;
            }
            let scale = m2.iter().fold(0.0f64, |a, b| a.max(b.abs()));
            if change <= 1e-17 * scale.max(1e-300) {
                break;
            }
        }
        Ok(CamTable {
            period,
            y: values,
            m2,
        })
    }

    /// `(f, f', f'')` at `x`.
    pub fn eval(&self, x: f64) -> (f64, f64, f64) {
        let n = self.y.len();
        let h = self.period / n as f64;
        let t = x.rem_euclid(self.period) / h;
        let i = (t.floor() as usize).min(n - 1);
        let s = t - i as f64;
        let (y0, y1) = (self.y[i], self.y[(i + 1) % n]);
        let (m0, m1) = (self.m2[i], self.m2[(i + 1) % n]);
        let r = 1.0 - s;
        let f = r * y0 + s * y1 + h * h / 6.0 * ((r * r * r - r) * m0 + (s * s * s - s) * m1);
        let fp = (y1 - y0) / h + h / 6.0 * (-(3.0 * r * r - 1.0) * m0 + (3.0 * s * s - 1.0) * m1);
        let fpp = r * m0 + s * m1;
        (f, fp, fpp)
    }
}

/// A scalar coupling law `y = f(x)` between joint displacements (from `qpos0`). Angles in
/// radians, lengths in metres.
#[derive(Clone, Debug)]
pub enum Coupling {
    /// `θ_a = ratio · θ_b` (an external gear pair has a negative ratio).
    Gear { ratio: f64 },
    /// Rack (slide `a`) and pinion (hinge `b`) of pitch radius `radius`: `x_a = radius · θ_b`.
    Rack { radius: f64 },
    /// Lead screw: `x_a = lead / 2π · θ_b`.
    Screw { lead: f64 },
    /// Belt or chain between pulleys of radii `r_a`, `r_b`: `r_a θ_a = r_b θ_b` (a crossed
    /// belt has one negative radius).
    Belt { r_a: f64, r_b: f64 },
    /// `y = k x + c`.
    Linear { k: f64, c: f64 },
    /// `y = Σ c_k x^k`, k = 0..4 (MuJoCo's joint equality).
    Polynomial { coef: [f64; 5] },
    /// Cam with follower: `y = lift(x)`, a periodic C² table.
    Cam(CamTable),
    /// External Geneva drive with `n ≥ 3` slots: during engagement
    /// (`|θ| ≤ π/2 − π/n` about each crossing of the centre line, `θ` the driver angle)
    /// `φ = atan2(s sin θ, 1 − s cos θ)` with `s = sin(π/n)`; between engagements the wheel
    /// dwells. The wheel advances `2π/n` per driver revolution; `φ` is C¹ (its second
    /// derivative jumps at engagement, as in the real mechanism).
    Geneva { n: u32 },
}

impl Coupling {
    /// `(f, f', f'')` at `x`.
    pub fn eval(&self, x: f64) -> (f64, f64, f64) {
        match self {
            Coupling::Gear { ratio } => (ratio * x, *ratio, 0.0),
            Coupling::Rack { radius } => (radius * x, *radius, 0.0),
            Coupling::Screw { lead } => {
                let k = lead / (2.0 * math::PI);
                (k * x, k, 0.0)
            }
            Coupling::Belt { r_a, r_b } => {
                let k = r_b / r_a;
                (k * x, k, 0.0)
            }
            Coupling::Linear { k, c } => (k * x + c, *k, 0.0),
            Coupling::Polynomial { coef } => {
                let (mut f, mut fp, mut fpp) = (0.0, 0.0, 0.0);
                for c in coef.iter().rev() {
                    fpp = fpp * x + 2.0 * fp;
                    fp = fp * x + f;
                    f = f * x + c;
                }
                (f, fp, fpp)
            }
            Coupling::Cam(t) => t.eval(x),
            Coupling::Geneva { n } => {
                let n = f64::from(*n);
                let two_pi = 2.0 * math::PI;
                let k = (x / two_pi).round();
                let th = x - two_pi * k;
                let s = math::sin(math::PI / n);
                let beta = 0.5 * math::PI - math::PI / n;
                let base = two_pi * k / n;
                if th > beta {
                    (base + math::PI / n, 0.0, 0.0)
                } else if th < -beta {
                    (base - math::PI / n, 0.0, 0.0)
                } else {
                    let (st, ct) = (math::sin(th), math::cos(th));
                    let f = math::atan2(s * st, 1.0 - s * ct);
                    let num = s * (ct - s);
                    let den = 1.0 - 2.0 * s * ct + s * s;
                    let dnum = -s * st;
                    let dden = 2.0 * s * st;
                    (base + f, num / den, (dnum * den - num * dden) / (den * den))
                }
            }
        }
    }
}

/// What a constraint ties together.
#[derive(Clone, Debug)]
pub enum ConstraintKind {
    /// Point `anchor1` (body1 frame) coincides with point `anchor2` (body2 frame).
    Connect {
        body1: usize,
        body2: usize,
        anchor1: V3,
        anchor2: V3,
    },
    /// The point `anchor` of body2 sits at `relpos` in body1's frame, and body2's orientation
    /// is body1's composed with `relquat` (MuJoCo's weld semantics).
    Weld {
        body1: usize,
        body2: usize,
        anchor: V3,
        relpos: V3,
        relquat: Quat,
    },
    /// Revolute loop closure: points `anchor1`/`anchor2` coincide and unit axes
    /// `axis1`/`axis2` (body frames) stay parallel.
    Hinge {
        body1: usize,
        body2: usize,
        anchor1: V3,
        anchor2: V3,
        axis1: V3,
        axis2: V3,
    },
    /// Joint-coordinate coupling (hinge or slide joints).
    Coupling {
        a: usize,
        b: Option<usize>,
        law: Coupling,
    },
}

impl ConstraintKind {
    /// Number of scalar rows.
    pub fn dim(&self) -> usize {
        match self {
            ConstraintKind::Connect { .. } => 3,
            ConstraintKind::Weld { .. } => 6,
            ConstraintKind::Hinge { .. } => 5,
            ConstraintKind::Coupling { .. } => 1,
        }
    }
}

/// One holonomic constraint.
#[derive(Clone, Debug)]
pub struct Constraint {
    pub name: String,
    pub kind: ConstraintKind,
    pub active: bool,
    /// MuJoCo soft-constraint parameters (used only by [`ConstraintMode::MujocoSoft`]).
    pub solref: [f64; 2],
    pub solimp: [f64; 5],
}

impl Constraint {
    fn new(name: &str, kind: ConstraintKind) -> Constraint {
        Constraint {
            name: name.to_string(),
            kind,
            active: true,
            solref: [0.02, 1.0],
            solimp: [0.9, 0.95, 0.001, 0.5, 2.0],
        }
    }

    /// Ball-joint loop closure at the world point `p` (taken at `qpos0`).
    pub fn connect(m: &Model, name: &str, body1: usize, body2: usize, p: &V3) -> Constraint {
        let d = poses0(m);
        Constraint::new(
            name,
            ConstraintKind::Connect {
                body1,
                body2,
                anchor1: to_local(&d, body1, p),
                anchor2: to_local(&d, body2, p),
            },
        )
    }

    /// Revolute loop closure through the world point `p` about the world axis `axis`
    /// (taken at `qpos0`).
    pub fn hinge(
        m: &Model,
        name: &str,
        body1: usize,
        body2: usize,
        p: &V3,
        axis: &V3,
    ) -> Constraint {
        let d = poses0(m);
        let mut a = *axis;
        math::normalize3(&mut a);
        Constraint::new(
            name,
            ConstraintKind::Hinge {
                body1,
                body2,
                anchor1: to_local(&d, body1, p),
                anchor2: to_local(&d, body2, p),
                axis1: math::mat_t_vec(&d.xmat[body1], &a),
                axis2: math::mat_t_vec(&d.xmat[body2], &a),
            },
        )
    }

    /// Weld body2 to body1 at their relative pose at `qpos0`.
    pub fn weld(m: &Model, name: &str, body1: usize, body2: usize) -> Constraint {
        let (relpos, relquat) = crate::compile::weld_relpose(m, body1, body2, &[0.0; 3]);
        Constraint::new(
            name,
            ConstraintKind::Weld {
                body1,
                body2,
                anchor: [0.0; 3],
                relpos,
                relquat,
            },
        )
    }

    /// Coupling `q_a − q_a⁰ = law(q_b − q_b⁰)`.
    pub fn coupling(name: &str, a: usize, b: Option<usize>, law: Coupling) -> Constraint {
        Constraint::new(name, ConstraintKind::Coupling { a, b, law })
    }
}

fn poses0(m: &Model) -> Data {
    let mut d = Data::new(m);
    d.qpos.copy_from_slice(&m.qpos0);
    smooth::kinematics(m, &mut d);
    d
}

fn to_local(d: &Data, b: usize, p: &V3) -> V3 {
    math::mat_t_vec(&d.xmat[b], &sub3(p, &d.xpos[b]))
}

impl Model {
    /// Add a constraint (after loading). Validates body and joint references. Create
    /// [`Data`] after the last call.
    pub fn add_constraint(&mut self, c: Constraint) -> Result<usize> {
        let nb = self.nbody();
        let bad = |s: &str| Err(DynError::Invalid(format!("constraint '{}': {s}", c.name)));
        match &c.kind {
            ConstraintKind::Connect { body1, body2, .. }
            | ConstraintKind::Weld { body1, body2, .. }
            | ConstraintKind::Hinge { body1, body2, .. } => {
                if *body1 >= nb || *body2 >= nb || body1 == body2 {
                    return bad("body ids");
                }
            }
            ConstraintKind::Coupling { a, b, law } => {
                for j in std::iter::once(*a).chain(*b) {
                    if j >= self.njnt()
                        || !matches!(self.joints[j].jtype, JointType::Hinge | JointType::Slide)
                    {
                        return bad("couplings join hinge or slide joints");
                    }
                }
                if let Coupling::Geneva { n } = law {
                    if *n < 3 {
                        return bad("Geneva drive needs n >= 3");
                    }
                }
                if let Coupling::Belt { r_a, .. } = law {
                    if *r_a == 0.0 {
                        return bad("belt radius r_a is zero");
                    }
                }
            }
        }
        self.constraints.push(c);
        Ok(self.constraints.len() - 1)
    }

    fn n_limit_rows(&self) -> usize {
        self.joints
            .iter()
            .filter(|j| j.limited && matches!(j.jtype, JointType::Hinge | JointType::Slide))
            .count()
            + self.tendons.iter().filter(|t| t.limited).count()
    }
}

/// Origin of a constraint row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RowSrc {
    /// Row `k` of constraint `id`.
    Equality {
        id: usize,
        k: usize,
    },
    /// Lower / upper limit of joint `j`.
    JointLower(usize),
    JointUpper(usize),
    /// Lower / upper limit of fixed tendon `t`.
    TendonLower(usize),
    TendonUpper(usize),
}

/// One scalar constraint row.
#[derive(Clone, Copy, Debug)]
pub struct Row {
    pub src: RowSrc,
    /// Residual `g` (equalities: 0 when satisfied; limits: distance to the bound, ≥ 0 when
    /// feasible).
    pub pos: f64,
    /// `J̇q̇` (acceleration builds only).
    pub jdotv: f64,
    pub unilateral: bool,
    /// Magnitude of the coordinates entering `g`, for the rounding allowance of the tolerance.
    pub scale: f64,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Build {
    Acceleration,
    Position,
    Velocity,
}

/// Workspace and results of the constraint layer (allocated once by [`Data::new`]).
#[derive(Clone, Debug, Default)]
pub struct ConWork {
    /// Rows of the last acceleration solve.
    pub rows: Vec<Row>,
    /// Multipliers of the last acceleration solve, per row of `rows` (N or N·m in row
    /// units; the generalised force is `Data::qfrc_constraint`).
    pub force: Vec<f64>,
    /// Newton iterations of the last position projection, and the largest equality residual
    /// before and after it.
    pub proj_iters: usize,
    pub residual_before: f64,
    pub residual_after: f64,
    /// Largest equality velocity residual `|J q̇|` before the last velocity projection.
    pub vel_residual_before: f64,
    /// Size of the last SHAKE-type position correction relative to the step's own motion,
    /// `‖Δq‖_M / ‖h q̇‖_M` (0 when no correction ran).
    pub shake_rel: f64,
    /// Whether the last SHAKE-type correction converged (true when none ran).
    pub shake_converged: bool,
    j: Vec<f64>,
    /// `Z = L⁻ᵀ Jᵀ` per row (with `M = LᵀDL`) and `W = D⁻¹ Z`, so that `J M⁻¹ Jᵀ = Zᵀ W`; the
    /// dofs on which each row of `Z` is non-zero (descending, `zpat[r].len` entries from
    /// `zidx[r·nv]`).
    z: Vec<f64>,
    zw: Vec<f64>,
    zidx: Vec<usize>,
    zpat: Vec<Pat>,
    mark: Vec<bool>,
    /// Up to four rows of `Z` interleaved per dof, for the grouped sweep of [`form_z`].
    ztmp: Vec<[f64; 4]>,
    /// Active block of `A + R` and of `b` in [`solve_rows`].
    aa: Vec<f64>,
    bb: Vec<f64>,
    a: Vec<f64>,
    l: Vec<f64>,
    b: Vec<f64>,
    x: Vec<f64>,
    xprev: Vec<f64>,
    g: Vec<f64>,
    rdiag: Vec<f64>,
    active: Vec<bool>,
    idx: Vec<usize>,
    jtmp: Vec<f64>,
    dq: Vec<f64>,
    cacc: Vec<Motion>,
    prow: Vec<Row>,
    /// Equality rows of the step's acceleration solve, kept for the SHAKE-type position
    /// correction of first-order integrators: their count, `J` and `Z` (with sparsity).
    neq0: usize,
    j0: Vec<f64>,
    z0: Vec<f64>,
    z0idx: Vec<usize>,
    z0pat: Vec<Pat>,
    /// Generalised-force scratch.
    f: Vec<f64>,
    f2: Vec<f64>,
    /// Equality residuals at the start of the step; the correction that the velocity follows
    /// keeps them, and any violation the step started with is removed afterwards by the
    /// plain projection, which does not change the velocity.
    g0: Vec<f64>,
    /// Joints whose limit row the acceleration solve includes because the step would carry
    /// them across the limit (first-order integrators, hard mode).
    spec: Vec<bool>,
    /// Joints with a limit row in the current solve.
    limrow: Vec<bool>,
    dq_total: Vec<f64>,
}

impl ConWork {
    pub fn new(m: &Model) -> ConWork {
        let nv = m.nv;
        let neq: usize = m.constraints.iter().map(|c| c.kind.dim()).sum();
        let r = neq + m.n_limit_rows();
        ConWork {
            rows: Vec::with_capacity(r),
            force: vec![0.0; r],
            proj_iters: 0,
            residual_before: 0.0,
            residual_after: 0.0,
            vel_residual_before: 0.0,
            shake_rel: 0.0,
            shake_converged: true,
            j: vec![0.0; r * nv],
            z: vec![0.0; r * nv],
            zw: vec![0.0; r * nv],
            zidx: vec![0; r * nv],
            zpat: vec![Pat::default(); r],
            mark: vec![false; nv],
            ztmp: vec![[0.0; 4]; nv],
            aa: vec![0.0; r * r],
            bb: vec![0.0; r],
            a: vec![0.0; r * r],
            l: vec![0.0; r * r],
            b: vec![0.0; r],
            x: vec![0.0; r],
            xprev: vec![0.0; r],
            g: vec![0.0; r],
            rdiag: vec![0.0; r],
            active: vec![false; r],
            idx: Vec::with_capacity(r),
            jtmp: vec![0.0; 9 * nv],
            dq: vec![0.0; nv],
            cacc: vec![[0.0; 6]; m.nbody()],
            prow: Vec::with_capacity(r),
            neq0: 0,
            j0: vec![0.0; r * nv],
            z0: vec![0.0; r * nv],
            z0idx: vec![0; r * nv],
            z0pat: vec![Pat::default(); r],
            f: vec![0.0; nv],
            f2: vec![0.0; nv],
            g0: vec![0.0; r],
            spec: vec![false; m.joints.len()],
            limrow: vec![false; m.joints.len()],
            dq_total: vec![0.0; nv],
        }
    }
}

fn enabled(m: &Model) -> bool {
    !m.opt.disable.constraint && m.nv > 0
}

fn equality_on(m: &Model) -> bool {
    !m.opt.disable.equality
}

fn limits_on(m: &Model) -> bool {
    !m.opt.disable.limit && m.opt.constraint_mode == ConstraintMode::Hard
}

fn has_rows(m: &Model) -> bool {
    (equality_on(m) && m.constraints.iter().any(|c| c.active))
        || (limits_on(m) && m.n_limit_rows() > 0)
}

/// Perpendicular unit pair of a unit vector (deterministic choice).
fn perp_pair(a: &V3) -> (V3, V3) {
    let (ax, ay, az) = (a[0].abs(), a[1].abs(), a[2].abs());
    let helper = if ax <= ay && ax <= az {
        [1.0, 0.0, 0.0]
    } else if ay <= az {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let mut b = cross(a, &helper);
    math::normalize3(&mut b);
    let c = cross(a, &b);
    (b, c)
}

fn joint_coord(m: &Model, d: &Data, j: usize) -> (f64, f64, usize) {
    let jt = &m.joints[j];
    (d.qpos[jt.qposadr], m.qpos0[jt.qposadr], jt.dofadr)
}

fn push_row(w: &mut ConWork, rows: &mut Vec<Row>, nv: usize, jrow_from_tmp: usize, row: Row) {
    let r = rows.len();
    let (dst, src) = (
        &mut w.j[r * nv..(r + 1) * nv],
        &w.jtmp[jrow_from_tmp * nv..(jrow_from_tmp + 1) * nv],
    );
    dst.copy_from_slice(src);
    rows.push(row);
}

/// Build the rows into `rows` and their Jacobians into `w.j`. Requires kinematics and
/// com_pos (and fixed-tendon lengths for tendon limits); acceleration builds also com_vel and
/// `w.cacc`.
fn build_rows(m: &Model, d: &Data, w: &mut ConWork, rows: &mut Vec<Row>, build: Build) {
    let nv = m.nv;
    rows.clear();
    let accel = build == Build::Acceleration;
    if equality_on(m) {
        for (id, c) in m.constraints.iter().enumerate() {
            if !c.active {
                continue;
            }
            match &c.kind {
                ConstraintKind::Connect {
                    body1,
                    body2,
                    anchor1,
                    anchor2,
                } => {
                    let p1 = add3(&mat_vec(&d.xmat[*body1], anchor1), &d.xpos[*body1]);
                    let p2 = add3(&mat_vec(&d.xmat[*body2], anchor2), &d.xpos[*body2]);
                    let g = sub3(&p1, &p2);
                    let jt = &mut w.jtmp[..3 * nv];
                    jt.fill(0.0);
                    add_point_jac(m, d, *body1, &p1, 1.0, jt, None);
                    add_point_jac(m, d, *body2, &p2, -1.0, jt, None);
                    let acc = if accel {
                        let k1 = point_kin(m, d, &w.cacc, *body1, &p1);
                        let k2 = point_kin(m, d, &w.cacc, *body2, &p2);
                        sub3(&k1.acc, &k2.acc)
                    } else {
                        [0.0; 3]
                    };
                    let scale = math::norm3(&p1).max(math::norm3(&p2));
                    for k in 0..3 {
                        let row = Row {
                            src: RowSrc::Equality { id, k },
                            pos: g[k],
                            jdotv: acc[k],
                            unilateral: false,
                            scale,
                        };
                        push_row(w, rows, nv, k, row);
                    }
                }
                ConstraintKind::Weld {
                    body1,
                    body2,
                    anchor,
                    relpos,
                    relquat,
                } => {
                    let p1 = add3(&mat_vec(&d.xmat[*body1], relpos), &d.xpos[*body1]);
                    let p2 = add3(&mat_vec(&d.xmat[*body2], anchor), &d.xpos[*body2]);
                    let g = sub3(&p1, &p2);
                    // orientation error neg(q2)·q1·relquat as a world rotation vector
                    let mut qe = mul_quat(
                        &neg_quat(&d.xquat[*body2]),
                        &mul_quat(&d.xquat[*body1], relquat),
                    );
                    if qe[0] < 0.0 {
                        qe = [-qe[0], -qe[1], -qe[2], -qe[3]];
                    }
                    let e = mat_vec(&d.xmat[*body2], &[2.0 * qe[1], 2.0 * qe[2], 2.0 * qe[3]]);
                    let jt = &mut w.jtmp[..6 * nv];
                    jt.fill(0.0);
                    {
                        let (jp, jr) = jt.split_at_mut(3 * nv);
                        add_point_jac(m, d, *body1, &p1, 1.0, jp, Some(&mut *jr));
                        add_point_jac(m, d, *body2, &p2, -1.0, jp, Some(jr));
                    }
                    let (acc, alpha) = if accel {
                        let k1 = point_kin(m, d, &w.cacc, *body1, &p1);
                        let k2 = point_kin(m, d, &w.cacc, *body2, &p2);
                        (sub3(&k1.acc, &k2.acc), sub3(&k1.alpha, &k2.alpha))
                    } else {
                        ([0.0; 3], [0.0; 3])
                    };
                    let scale = math::norm3(&p1).max(math::norm3(&p2)).max(1.0);
                    for k in 0..6 {
                        let (pos, jd) = if k < 3 {
                            (g[k], acc[k])
                        } else {
                            (e[k - 3], alpha[k - 3])
                        };
                        let row = Row {
                            src: RowSrc::Equality { id, k },
                            pos,
                            jdotv: jd,
                            unilateral: false,
                            scale,
                        };
                        push_row(w, rows, nv, k, row);
                    }
                }
                ConstraintKind::Hinge {
                    body1,
                    body2,
                    anchor1,
                    anchor2,
                    axis1,
                    axis2,
                } => {
                    let p1 = add3(&mat_vec(&d.xmat[*body1], anchor1), &d.xpos[*body1]);
                    let p2 = add3(&mat_vec(&d.xmat[*body2], anchor2), &d.xpos[*body2]);
                    let g = sub3(&p1, &p2);
                    let (pb, pc) = perp_pair(axis1);
                    let a2 = mat_vec(&d.xmat[*body2], axis2);
                    let bw = mat_vec(&d.xmat[*body1], &pb);
                    let cw = mat_vec(&d.xmat[*body1], &pc);
                    // jtmp = [translation (3) | rotation of body1 (3) | rotation of body2 (3)]
                    let jt = &mut w.jtmp[..9 * nv];
                    jt.fill(0.0);
                    {
                        let (jp, rest) = jt.split_at_mut(3 * nv);
                        let (jr1, jr2) = rest.split_at_mut(3 * nv);
                        add_point_jac(m, d, *body1, &p1, 1.0, jp, Some(jr1));
                        add_point_jac(m, d, *body2, &p2, -1.0, jp, Some(&mut *jr2));
                        for v in jr2.iter_mut() {
                            *v = -*v;
                        }
                    }
                    let kin = if accel {
                        Some((
                            point_kin(m, d, &w.cacc, *body1, &p1),
                            point_kin(m, d, &w.cacc, *body2, &p2),
                        ))
                    } else {
                        None
                    };
                    let acc = kin
                        .as_ref()
                        .map_or([0.0; 3], |(k1, k2)| sub3(&k1.acc, &k2.acc));
                    let scale = math::norm3(&p1).max(math::norm3(&p2)).max(1.0);
                    for k in 0..3 {
                        let row = Row {
                            src: RowSrc::Equality { id, k },
                            pos: g[k],
                            jdotv: acc[k],
                            unilateral: false,
                            scale,
                        };
                        push_row(w, rows, nv, k, row);
                    }
                    for (k, v1) in [(3usize, bw), (4usize, cw)] {
                        // g = a2·v1, ġ = (a2 × v1)·(ω2 − ω1)
                        let n = cross(&a2, &v1);
                        let r = rows.len();
                        for i in 0..nv {
                            let mut s = 0.0;
                            for (c, nc) in n.iter().enumerate() {
                                s += nc * (w.jtmp[(6 + c) * nv + i] - w.jtmp[(3 + c) * nv + i]);
                            }
                            w.j[r * nv + i] = s;
                        }
                        let jd = kin.as_ref().map_or(0.0, |(k1, k2)| {
                            let ndot = add3(
                                &cross(&cross(&k2.omega, &a2), &v1),
                                &cross(&a2, &cross(&k1.omega, &v1)),
                            );
                            dot3(&ndot, &sub3(&k2.omega, &k1.omega))
                                + dot3(&n, &sub3(&k2.alpha, &k1.alpha))
                        });
                        rows.push(Row {
                            src: RowSrc::Equality { id, k },
                            pos: dot3(&a2, &v1),
                            jdotv: jd,
                            unilateral: false,
                            scale: 1.0,
                        });
                    }
                }
                ConstraintKind::Coupling { a, b, law } => {
                    let (qa, qa0, da) = joint_coord(m, d, *a);
                    let r = rows.len();
                    let jr = &mut w.j[r * nv..(r + 1) * nv];
                    jr.fill(0.0);
                    jr[da] = 1.0;
                    let (pos, jd, scale) = match b {
                        None => {
                            let (f, _, _) = law.eval(0.0);
                            ((qa - qa0) - f, 0.0, qa.abs() + qa0.abs() + f.abs())
                        }
                        Some(b) => {
                            let (qb, qb0, db) = joint_coord(m, d, *b);
                            let (f, fp, fpp) = law.eval(qb - qb0);
                            jr[db] -= fp;
                            let vb = d.qvel[db];
                            (
                                (qa - qa0) - f,
                                -fpp * vb * vb,
                                qa.abs() + qa0.abs() + f.abs(),
                            )
                        }
                    };
                    let jdotv = if accel { jd } else { 0.0 };
                    rows.push(Row {
                        src: RowSrc::Equality { id, k: 0 },
                        pos,
                        jdotv,
                        unilateral: false,
                        scale,
                    });
                }
            }
        }
    }
    if limits_on(m) {
        let tol = m.opt.projection_tol;
        // Rows within a 1e-6 band of their limit are candidates (the active set decides
        // whether they act). In the acceleration solve this includes a joint resting on its
        // limit whose velocity, zeroed by the last velocity projection, carries a roundoff
        // sign (otherwise it is left free to accelerate into the stop for a whole step); in the
        // position projection a row projected onto its limit stays in the active set while the
        // equality rows converge, instead of dropping out and being pushed back in.
        // Soft mode follows MuJoCo: a limit row exists while the limit is violated. Joints
        // flagged in `w.spec` (first-order integrators, see `fwd_constraint`) would cross
        // their limit within the step and are included wherever they are.
        const BAND: f64 = 1e-6;
        let soft = m.opt.constraint_mode == ConstraintMode::MujocoSoft;
        let take = |dist: f64, outward_vel: f64, allow: f64, forced: bool| match build {
            Build::Acceleration if soft => dist < 0.0,
            Build::Acceleration => forced || (dist <= BAND + allow && outward_vel >= -1e-9),
            Build::Position => dist < BAND + allow,
            Build::Velocity => dist <= allow && outward_vel > 0.0,
        };
        for (jid, jt) in m.joints.iter().enumerate() {
            if !jt.limited || !matches!(jt.jtype, JointType::Hinge | JointType::Slide) {
                continue;
            }
            let forced = w.spec[jid];
            let q = d.qpos[jt.qposadr];
            let v = d.qvel[jt.dofadr];
            let (lo, hi) = (jt.range[0], jt.range[1]);
            let (dist, sgn, src) = if q - lo <= hi - q {
                (q - lo, 1.0, RowSrc::JointLower(jid))
            } else {
                (hi - q, -1.0, RowSrc::JointUpper(jid))
            };
            let allow = tol + 8.0 * f64::EPSILON * q.abs();
            if take(dist, -sgn * v, allow, forced) {
                let r = rows.len();
                let jr = &mut w.j[r * nv..(r + 1) * nv];
                jr.fill(0.0);
                jr[jt.dofadr] = sgn;
                rows.push(Row {
                    src,
                    pos: dist,
                    jdotv: 0.0,
                    unilateral: true,
                    scale: q.abs(),
                });
            }
        }
        for (t, ten) in m.tendons.iter().enumerate() {
            if !ten.limited {
                continue;
            }
            let l = d.ten_length[t];
            let jrow = &d.ten_j[t * nv..(t + 1) * nv];
            let v: f64 = jrow.iter().zip(&d.qvel).map(|(a, b)| a * b).sum();
            let (lo, hi) = (ten.range[0], ten.range[1]);
            let (dist, sgn, src) = if l - lo <= hi - l {
                (l - lo, 1.0, RowSrc::TendonLower(t))
            } else {
                (hi - l, -1.0, RowSrc::TendonUpper(t))
            };
            let allow = tol + 8.0 * f64::EPSILON * l.abs();
            if take(dist, -sgn * v, allow, false) {
                let r = rows.len();
                for i in 0..nv {
                    w.j[r * nv + i] = sgn * jrow[i];
                }
                rows.push(Row {
                    src,
                    pos: dist,
                    jdotv: 0.0,
                    unilateral: true,
                    scale: l.abs(),
                });
            }
        }
    }
}

/// `Σ a_i b_i` with four partial sums (a fixed order, so results are reproducible).
#[inline]
fn dot(a: &[f64], b: &[f64]) -> f64 {
    let n = a.len().min(b.len());
    let (a, b) = (&a[..n], &b[..n]);
    let mut s = [0.0f64; 4];
    let (ca, cb) = (a.chunks_exact(4), b.chunks_exact(4));
    let (ra, rb) = (ca.remainder(), cb.remainder());
    for (x, y) in ca.zip(cb) {
        s[0] += x[0] * y[0];
        s[1] += x[1] * y[1];
        s[2] += x[2] * y[2];
        s[3] += x[3] * y[3];
    }
    let mut t = (s[0] + s[2]) + (s[1] + s[3]);
    for (x, y) in ra.iter().zip(rb) {
        t += x * y;
    }
    t
}

/// `Σ x_i y_i` over the indices `idx`.
#[inline]
fn sparse_dot(idx: &[usize], x: &[f64], y: &[f64]) -> f64 {
    let mut s = 0.0;
    for &i in idx {
        s += x[i] * y[i];
    }
    s
}

/// Sparsity of one row of `Z = L⁻ᵀ Jᵀ`: its non-zero pattern (the dofs of the `J` row and all
/// their ancestors, in descending order), the pattern's length and its end (largest index + 1).
#[derive(Clone, Copy, Debug, Default)]
struct Pat {
    len: usize,
    hi: usize,
}

/// `Z = L⁻ᵀ Jᵀ` for the first `nr` rows, the scaled rows `W = D⁻¹ Z` (so that
/// `J M⁻¹ Jᵀ = Zᵀ W`), and the pattern of each row. `L⁻ᵀ` only fills ancestors, so a row's
/// pattern is the ancestor closure of its `J` row's non-zeros, and the sweep visits only those
/// dofs. Consecutive rows of one equality constraint (up to four) share a pattern and are
/// swept together.
fn form_z(m: &Model, d: &Data, w: &mut ConWork, rows: &[Row], nr: usize) {
    let nv = m.nv;
    let (colind, rowadr, rownnz) = (&m.m_colind, &m.m_rowadr, &m.m_rownnz);
    let (l, dinv) = (&d.qld, &d.qld_diaginv);
    let mut r0 = 0;
    while r0 < nr {
        // the group: rows r0..r1 of one constraint
        let mut r1 = r0 + 1;
        if let RowSrc::Equality { id, .. } = rows[r0].src {
            while r1 < nr
                && r1 - r0 < 4
                && matches!(rows[r1].src, RowSrc::Equality { id: i, .. } if i == id)
            {
                r1 += 1;
            }
        }
        let g = r1 - r0;
        let jg = &w.j[r0 * nv..r1 * nv];
        let t = &mut w.ztmp;
        let idx = &mut w.zidx[r0 * nv..(r0 + 1) * nv];
        let mut n = 0;
        for i in (0..nv).rev() {
            let mut v = [0.0; 4];
            for k in 0..g {
                v[k] = jg[k * nv + i];
            }
            t[i] = v;
            if v != [0.0; 4] || w.mark[i] {
                w.mark[i] = false;
                idx[n] = i;
                n += 1;
                if let Some(p) = m.dofs[i].parent {
                    w.mark[p] = true;
                }
            }
        }
        let pat = Pat {
            len: n,
            hi: if n > 0 { idx[0] + 1 } else { 0 },
        };
        for &i in &idx[..n] {
            let xi = t[i];
            let dg = rownnz[i] - 1;
            if dg > 0 && xi != [0.0; 4] {
                let adr = rowadr[i];
                for (&c, &lv) in colind[adr..adr + dg].iter().zip(&l[adr..adr + dg]) {
                    let tc = &mut t[c];
                    for k in 0..4 {
                        tc[k] -= lv * xi[k];
                    }
                }
            }
        }
        for k in 0..g {
            let r = r0 + k;
            let (z, zw) = (
                &mut w.z[r * nv..(r + 1) * nv],
                &mut w.zw[r * nv..(r + 1) * nv],
            );
            for i in 0..nv {
                z[i] = t[i][k];
                zw[i] = t[i][k] * dinv[i];
            }
            w.zpat[r] = pat;
            if k > 0 {
                w.zidx.copy_within(r0 * nv..r0 * nv + n, r * nv);
            }
        }
        r0 = r1;
    }
}

/// `x · y` for a row `x` of `Z` (pattern `px`, indices `ix`) and a row `y` of `W` or `Z` with
/// pattern `py`: dense over the common range, or over `x`'s pattern when it is much sparser
/// than that range.
#[inline]
fn zw_dot(x: &[f64], ix: &[usize], px: Pat, y: &[f64], py: Pat) -> f64 {
    let h = px.hi.min(py.hi);
    if 4 * px.len < h {
        sparse_dot(&ix[..px.len], x, y)
    } else {
        dot(&x[..h], &y[..h])
    }
}

/// `Z`, `W` (see [`form_z`]) and `A = J M⁻¹ Jᵀ = Zᵀ D⁻¹ Z` for the first `nr` rows.
fn form_a(m: &Model, d: &Data, w: &mut ConWork, rows: &[Row], nr: usize) {
    let nv = m.nv;
    form_z(m, d, w, rows, nr);
    for r in 0..nr {
        let (zr, pr) = (&w.z[r * nv..(r + 1) * nv], w.zpat[r]);
        let ir = &w.zidx[r * nv..(r + 1) * nv];
        for c in 0..=r {
            let s = zw_dot(zr, ir, pr, &w.zw[c * nv..(c + 1) * nv], w.zpat[c]);
            w.a[r * nr + c] = s;
            w.a[c * nr + r] = s;
        }
    }
}

/// In-place Cholesky of the `n × n` row-major matrix `l` (lower triangle).
fn cholesky(l: &mut [f64], n: usize) -> bool {
    for i in 0..n {
        let (top, rest) = l.split_at_mut(i * n);
        let ri = &mut rest[..n];
        for j in 0..i {
            let rj = &top[j * n..j * n + j + 1];
            let s = ri[j] - dot(&ri[..j], &rj[..j]);
            ri[j] = s / rj[j];
        }
        let s = ri[i] - dot(&ri[..i], &ri[..i]);
        if s.is_nan() || s <= 0.0 {
            return false;
        }
        ri[i] = s.sqrt();
    }
    true
}

fn chol_solve(l: &[f64], n: usize, x: &mut [f64]) {
    for i in 0..n {
        let s = x[i] - dot(&l[i * n..i * n + i], &x[..i]);
        x[i] = s / l[i * n + i];
    }
    for i in (0..n).rev() {
        let mut s = x[i];
        for k in i + 1..n {
            s -= l[k * n + i] * x[k];
        }
        x[i] = s / l[i * n + i];
    }
}

/// Solve the square, possibly singular system `A x = b` (first `n` rows of `w.a`, `w.b`)
/// into `w.x` by proximal iterations `(A + μI) x_{k+1} = b + μ x_k` with an LU factor
/// (partial pivoting) of `A + μI`, `μ = 1e-9·max|A_ii|`. Returns false if the factor fails.
fn solve_general(w: &mut ConWork, n: usize) -> bool {
    let maxdiag = (0..n).fold(0.0f64, |a, i| a.max(w.a[i * n + i].abs()));
    if maxdiag.is_nan() || maxdiag <= 0.0 || maxdiag.is_infinite() {
        return false;
    }
    let mu = 1e-9 * maxdiag;
    let l = &mut w.l[..n * n];
    l.copy_from_slice(&w.a[..n * n]);
    for i in 0..n {
        l[i * n + i] += mu;
    }
    w.idx.clear();
    for k in 0..n {
        let p = (k..n)
            .max_by(|&a, &b| l[a * n + k].abs().total_cmp(&l[b * n + k].abs()))
            .unwrap_or(k);
        if l[p * n + k] == 0.0 {
            return false;
        }
        w.idx.push(p);
        if p != k {
            for c in 0..n {
                l.swap(k * n + c, p * n + c);
            }
        }
        let piv = l[k * n + k];
        for r in k + 1..n {
            let f = l[r * n + k] / piv;
            l[r * n + k] = f;
            for c in k + 1..n {
                l[r * n + c] -= f * l[k * n + c];
            }
        }
    }
    w.xprev[..n].fill(0.0);
    let mut last = f64::INFINITY;
    for _it in 0..80 {
        for i in 0..n {
            w.g[i] = w.b[i] + mu * w.xprev[i];
        }
        for k in 0..n {
            w.g.swap(k, w.idx[k]);
        }
        for r in 0..n {
            let mut s = w.g[r];
            for c in 0..r {
                s -= l[r * n + c] * w.g[c];
            }
            w.g[r] = s;
        }
        for r in (0..n).rev() {
            let mut s = w.g[r];
            for c in r + 1..n {
                s -= l[r * n + c] * w.g[c];
            }
            w.g[r] = s / l[r * n + r];
        }
        w.xprev[..n].copy_from_slice(&w.g[..n]);
        let (mut res, mut scale) = (0.0f64, 0.0f64);
        for i in 0..n {
            let mut r = w.b[i];
            let mut s = w.b[i].abs();
            for c in 0..n {
                let t = w.a[i * n + c] * w.xprev[c];
                r -= t;
                s += t.abs();
            }
            res = res.max(r.abs());
            scale = scale.max(s);
        }
        if res <= 1e-14 * scale || res > 0.5 * last {
            break;
        }
        last = res;
    }
    w.x[..n].copy_from_slice(&w.xprev[..n]);
    true
}

/// Solve `(A + diag(R)) x = b` over the first `nr` rows (`w.a`, `w.b`, `w.rdiag`), with
/// proximal iterations for rank deficiency and an active set for unilateral rows (`x ≥ 0`,
/// `A x − b ≥ 0`, complementary). Result in `w.x`.
fn solve_rows(w: &mut ConWork, rows: &[Row], nr: usize) {
    let n = nr;
    w.x[..n].fill(0.0);
    if n == 0 {
        return;
    }
    let maxdiag = (0..n).fold(0.0f64, |a, i| a.max(w.a[i * n + i] + w.rdiag[i]));
    if maxdiag.is_nan() || maxdiag <= 0.0 {
        return;
    }
    let mu = 1e-9 * maxdiag;
    // start from the unilateral rows that the unconstrained motion violates (b > 0 means
    // A·0 < b), then drop one negative multiplier or add one violated row per pass
    for i in 0..n {
        w.active[i] = !rows[i].unilateral || w.b[i] > 0.0;
    }
    for _pass in 0..=2 * n {
        w.idx.clear();
        for i in 0..n {
            if w.active[i] {
                w.idx.push(i);
            }
        }
        let k = w.idx.len();
        // the active block of A + R (kept for the residual) and of A + R + μI (factored)
        let (aa, bb) = (&mut w.aa[..k * k], &mut w.bb[..k]);
        for (p, &i) in w.idx.iter().enumerate() {
            let (src, dst) = (&w.a[i * n..(i + 1) * n], &mut aa[p * k..(p + 1) * k]);
            for (o, &j) in dst.iter_mut().zip(&w.idx) {
                *o = src[j];
            }
            dst[p] += w.rdiag[i];
            bb[p] = w.b[i];
        }
        let l = &mut w.l[..k * k];
        l.copy_from_slice(aa);
        for p in 0..k {
            l[p * k + p] += mu;
        }
        let ok = cholesky(l, k);
        w.x[..n].fill(0.0);
        if ok {
            // proximal iterations x ← (A + R + μI)⁻¹ (b + μ x), from x = 0, until the residual
            // of (A + R) x = b reaches roundoff or stops shrinking
            let (xp, g) = (&mut w.xprev[..k], &mut w.g[..k]);
            xp.fill(0.0);
            let mut last = f64::INFINITY;
            for _it in 0..80 {
                for p in 0..k {
                    g[p] = bb[p] + mu * xp[p];
                }
                chol_solve(&w.l[..k * k], k, g);
                xp.copy_from_slice(g);
                let (mut res, mut scale) = (0.0f64, 0.0f64);
                for p in 0..k {
                    let row = &aa[p * k..(p + 1) * k];
                    let (mut r, mut s) = (bb[p], bb[p].abs());
                    for (a, x) in row.iter().zip(&*xp) {
                        let t = a * x;
                        r -= t;
                        s += t.abs();
                    }
                    res = res.max(r.abs());
                    scale = scale.max(s);
                }
                if res <= 1e-14 * scale || res > 0.5 * last {
                    break;
                }
                last = res;
            }
            for (p, &i) in w.idx.iter().enumerate() {
                w.x[i] = xp[p];
            }
        }
        // active set: drop the most negative unilateral multiplier, else re-add the most
        // violated inactive unilateral row
        let mut worst = (usize::MAX, 0.0f64);
        for i in 0..n {
            if rows[i].unilateral && w.active[i] && w.x[i] < worst.1 {
                worst = (i, w.x[i]);
            }
        }
        if worst.0 != usize::MAX {
            w.active[worst.0] = false;
            continue;
        }
        let mut viol = (usize::MAX, 0.0f64);
        for i in 0..n {
            if rows[i].unilateral && !w.active[i] {
                let s = dot(&w.a[i * n..(i + 1) * n], &w.x[..n]) - w.b[i];
                let tol = 1e-12 * w.b[i].abs().max(1e-12);
                if s < -tol && s < viol.1 {
                    viol = (i, s);
                }
            }
        }
        if viol.0 != usize::MAX {
            w.active[viol.0] = true;
            continue;
        }
        break;
    }
}

/// `f = Jᵀ x` over the first `nr` rows of `j` (each row non-zero only below `pat[r].hi`).
fn jt_x(j: &[f64], pat: &[Pat], x: &[f64], nr: usize, nv: usize, f: &mut [f64]) {
    f.fill(0.0);
    for r in 0..nr {
        let xr = x[r];
        if xr != 0.0 {
            let h = pat[r].hi;
            for (o, jv) in f[..h].iter_mut().zip(&j[r * nv..r * nv + h]) {
                *o += xr * jv;
            }
        }
    }
}

/// `out += M⁻¹ Jᵀ x` for the first `nr` rows of `j`, after [`form_z`] on those rows:
/// `M⁻¹ Jᵀ x = L⁻¹ (W x)` with `W = D⁻¹ L⁻ᵀ Jᵀ`, so only the second half of the solve is
/// needed. Leaves `Jᵀ x` in `w.f`.
fn apply_y(m: &Model, d: &Data, w: &mut ConWork, nr: usize, out: &mut [f64]) {
    let nv = m.nv;
    jt_x(&w.j, &w.zpat, &w.x, nr, nv, &mut w.f);
    jt_x(&w.zw, &w.zpat, &w.x, nr, nv, &mut w.f2);
    smooth::solve_l(m, &d.qld, &mut w.f2);
    for (o, t) in out.iter_mut().zip(&w.f2) {
        *o += t;
    }
}

/// MuJoCo's soft-equality regulariser `R` and right-hand side `aref − J q̈₀` for the rows
/// (`mj_diagApprox`, `mj_makeImpedance`, `mj_referenceConstraint`, non-discrete integrators).
fn soft_terms(m: &Model, d: &Data, w: &mut ConWork, rows: &[Row]) {
    let nv = m.nv;
    let h = m.opt.timestep;
    let mut r = 0;
    while r < rows.len() {
        let RowSrc::Equality { id, .. } = rows[r].src else {
            w.rdiag[r] = 0.0;
            r += 1;
            continue;
        };
        let c = &m.constraints[id];
        let dim = c.kind.dim();
        let pos = if dim == 1 {
            rows[r].pos.abs()
        } else {
            rows[r..r + dim]
                .iter()
                .map(|x| x.pos * x.pos)
                .sum::<f64>()
                .sqrt()
        };
        let mut solref = c.solref;
        if solref[0] > 0.0 && !m.opt.disable.refsafe {
            solref[0] = solref[0].max(2.0 * h);
        }
        let ci = |x: f64| x.clamp(1e-4, 0.9999);
        let si = [
            ci(c.solimp[0]),
            ci(c.solimp[1]),
            c.solimp[2].max(0.0),
            ci(c.solimp[3]),
            c.solimp[4].max(1.0),
        ];
        let dmax = si[1];
        let (k, bd) = if solref[0] > 0.0 {
            (
                1.0 / (dmax * dmax * solref[0] * solref[0] * solref[1] * solref[1])
                    .max(math::MINVAL),
                2.0 / (dmax * solref[0]).max(math::MINVAL),
            )
        } else {
            (
                -solref[0] / (dmax * dmax).max(math::MINVAL),
                -solref[1] / dmax.max(math::MINVAL),
            )
        };
        let imp = impedance(&si, pos);
        for i in r..r + dim {
            let da = match &c.kind {
                ConstraintKind::Connect { body1, body2, .. }
                | ConstraintKind::Hinge { body1, body2, .. } => {
                    m.body_invweight0[*body1][0] + m.body_invweight0[*body2][0]
                }
                ConstraintKind::Weld { body1, body2, .. } => {
                    let t = usize::from(i - r > 2);
                    m.body_invweight0[*body1][t] + m.body_invweight0[*body2][t]
                }
                ConstraintKind::Coupling { a, b, .. } => {
                    m.dof_invweight0[m.joints[*a].dofadr]
                        + b.map_or(0.0, |b| m.dof_invweight0[m.joints[b].dofadr])
                }
            };
            w.rdiag[i] = ((1.0 - imp) * da / imp).max(math::MINVAL);
            let jrow = &w.j[i * nv..(i + 1) * nv];
            let vel: f64 = jrow.iter().zip(&d.qvel).map(|(a, b)| a * b).sum();
            let ja0: f64 = jrow.iter().zip(&d.qacc_smooth).map(|(a, b)| a * b).sum();
            // MuJoCo subtracts J̇q̇ only for connect and weld rows
            let jd = if matches!(c.kind, ConstraintKind::Coupling { .. }) {
                0.0
            } else {
                rows[i].jdotv
            };
            w.b[i] = -bd * vel - k * imp * rows[i].pos - jd - ja0;
        }
        r += dim;
    }
}

/// MuJoCo's impedance curve `d(|g|)` (`getimpedance` with zero margin).
fn impedance(si: &[f64; 5], pos: f64) -> f64 {
    if si[0] == si[1] || si[2] <= math::MINVAL {
        return 0.5 * (si[0] + si[1]);
    }
    if pos == 0.0 {
        return si[0];
    }
    let ad = pos.abs();
    if ad >= si[2] {
        return si[1];
    }
    let x = ad / si[2];
    if x >= 1.0 || x <= 0.0 {
        return if x >= 1.0 { si[1] } else { si[0] };
    }
    let p = si[4];
    let y = if p == 1.0 {
        x
    } else if p == 2.0 {
        let (a, b) = if si[3] == 0.5 {
            (2.0, 2.0)
        } else {
            (1.0 / si[3], 1.0 / (1.0 - si[3]))
        };
        if x <= si[3] {
            a * x * x
        } else {
            1.0 - b * (1.0 - x) * (1.0 - x)
        }
    } else if x <= si[3] {
        x.powf(p) / si[3].powf(p - 1.0)
    } else {
        1.0 - (1.0 - x).powf(p) / (1.0 - si[3]).powf(p - 1.0)
    };
    si[0] + y * (si[1] - si[0])
}

/// Constrained acceleration: fills `qacc`, `qfrc_constraint` and the row multipliers in
/// [`Data::con`]. Requires the position, velocity and acceleration stages (`qacc_smooth`).
pub fn fwd_constraint(m: &Model, d: &mut Data) {
    d.qfrc_constraint.fill(0.0);
    d.qacc.copy_from_slice(&d.qacc_smooth);
    let mut w = std::mem::take(&mut d.con);
    let mut rows = std::mem::take(&mut w.rows);
    rows.clear();
    w.neq0 = 0;
    w.spec.fill(false);
    let h = crate::forward::timestep(m, d);
    // First-order integrators in hard mode treat limit rows at the velocity level: the step
    // may not carry a joint past its limit (`dist + h·J q̇_{n+1} ≥ 0`, an inelastic stop within
    // the step), and a joint that the solved step would carry across its limit is added to
    // the rows and the solve repeated. Otherwise a joint driven hard into its stop penetrates
    // by up to `h²|q̈|` every step and the position projection pulls it back without a
    // matching velocity change, which feeds energy into closed loops.
    let speculative = m.opt.constraint_mode == ConstraintMode::Hard
        && matches!(
            m.opt.integrator,
            Integrator::Euler | Integrator::ImplicitFast
        );
    if enabled(m) && has_rows(m) {
        bias_acc(m, d, &mut w.cacc);
        for _pass in 0..4 {
            d.qfrc_constraint.fill(0.0);
            d.qacc.copy_from_slice(&d.qacc_smooth);
            build_rows(m, d, &mut w, &mut rows, Build::Acceleration);
            let nr = rows.len();
            let nv = m.nv;
            if nr == 0 {
                break;
            }
            form_a(m, d, &mut w, &rows, nr);
            if m.opt.constraint_mode == ConstraintMode::MujocoSoft {
                soft_terms(m, d, &mut w, &rows);
            } else {
                for i in 0..nr {
                    let jr = &w.j[i * nv..i * nv + w.zpat[i].hi];
                    let ja0 = dot(jr, &d.qacc_smooth);
                    w.b[i] = if speculative && rows[i].unilateral {
                        let jv = dot(jr, &d.qvel);
                        -(rows[i].pos / h + jv) / h - ja0
                    } else {
                        -rows[i].jdotv - ja0
                    };
                    w.rdiag[i] = 0.0;
                }
            }
            // keep J, Z of the equality rows and their residuals for the post-step correction
            let neq = rows
                .iter()
                .take_while(|r| matches!(r.src, RowSrc::Equality { .. }))
                .count();
            w.neq0 = neq;
            w.j0[..neq * nv].copy_from_slice(&w.j[..neq * nv]);
            w.z0[..neq * nv].copy_from_slice(&w.z[..neq * nv]);
            w.z0idx[..neq * nv].copy_from_slice(&w.zidx[..neq * nv]);
            w.z0pat[..neq].copy_from_slice(&w.zpat[..neq]);
            for (g, r) in w.g0.iter_mut().zip(&rows[..neq]) {
                *g = r.pos;
            }
            solve_rows(&mut w, &rows, nr);
            let mut qacc = std::mem::take(&mut d.qacc);
            apply_y(m, d, &mut w, nr, &mut qacc);
            d.qacc = qacc;
            d.qfrc_constraint.copy_from_slice(&w.f);
            w.force[..nr].copy_from_slice(&w.x[..nr]);
            if !speculative || !limits_on(m) {
                break;
            }
            // joints that this step would carry across a limit and that have no row yet
            w.limrow.fill(false);
            for r in &rows {
                if let RowSrc::JointLower(j) | RowSrc::JointUpper(j) = r.src {
                    w.limrow[j] = true;
                }
            }
            let mut added = false;
            for (jid, jt) in m.joints.iter().enumerate() {
                if !jt.limited
                    || w.spec[jid]
                    || w.limrow[jid]
                    || !matches!(jt.jtype, JointType::Hinge | JointType::Slide)
                {
                    continue;
                }
                let (q, k) = (d.qpos[jt.qposadr], jt.dofadr);
                let qn = q + h * (d.qvel[k] + h * d.qacc[k]);
                let allow = m.opt.projection_tol + 8.0 * f64::EPSILON * q.abs();
                if qn < jt.range[0] - allow || qn > jt.range[1] + allow {
                    w.spec[jid] = true;
                    added = true;
                }
            }
            if !added {
                break;
            }
        }
    }
    w.rows = rows;
    d.con = w;
}

/// Largest equality residual `|g|` at the current `qpos` (runs kinematics).
pub fn max_residual(m: &Model, d: &mut Data) -> f64 {
    smooth::kinematics(m, d);
    smooth::com_pos(m, d);
    let mut w = std::mem::take(&mut d.con);
    let mut rows = std::mem::take(&mut w.prow);
    build_rows(m, d, &mut w, &mut rows, Build::Position);
    let r = rows
        .iter()
        .filter(|r| matches!(r.src, RowSrc::Equality { .. }))
        .fold(0.0f64, |a, r| a.max(r.pos.abs()));
    w.prow = rows;
    d.con = w;
    r
}

/// Whether [`crate::forward::step`] controls the step size: hard constraints with full
/// projection, a first-order integrator, equality rows, and a finite
/// [`crate::model::Options::substep_tol`].
pub fn adaptive(m: &Model) -> bool {
    enabled(m)
        && m.opt.constraint_mode == ConstraintMode::Hard
        && m.opt.projection == Projection::Full
        && m.opt.substep_tol.is_finite()
        && m.opt.substep_max_depth > 0
        && matches!(
            m.opt.integrator,
            Integrator::Euler | Integrator::ImplicitFast
        )
        && m.constraints.iter().any(|c| c.active)
        && !m.opt.disable.equality
}

/// Equality-constraint rows at the current position stage (kinematics and com_pos):
/// residuals into `g`, the dense `n × nv` Jacobian into `j`; returns `n`. Empty when
/// constraints or equalities are disabled.
pub(crate) fn equality_rows(m: &Model, d: &mut Data, g: &mut Vec<f64>, j: &mut Vec<f64>) -> usize {
    g.clear();
    j.clear();
    if !enabled(m) || !equality_on(m) || !m.constraints.iter().any(|c| c.active) {
        return 0;
    }
    let nv = m.nv;
    let mut w = std::mem::take(&mut d.con);
    let mut rows = std::mem::take(&mut w.prow);
    build_rows(m, d, &mut w, &mut rows, Build::Position);
    for (r, row) in rows.iter().enumerate() {
        if matches!(row.src, RowSrc::Equality { .. }) {
            g.push(row.pos);
            j.extend_from_slice(&w.j[r * nv..(r + 1) * nv]);
        }
    }
    w.prow = rows;
    d.con = w;
    g.len()
}

/// Position and velocity projection after a step ([`ConstraintMode::Hard`] only). The metric
/// is the `M` factor of the step's position stage.
pub fn post_step(m: &Model, d: &mut Data) {
    if !enabled(m) || m.opt.constraint_mode != ConstraintMode::Hard || !has_rows(m) {
        return;
    }
    if m.opt.projection == Projection::None {
        return;
    }
    let iters = if m.opt.projection == Projection::Full {
        m.opt.projection_iters
    } else {
        0
    };
    let nv = m.nv;
    let mut w = std::mem::take(&mut d.con);
    let mut rows = std::mem::take(&mut w.prow);
    let tol = m.opt.projection_tol;
    let within = |r: &Row| {
        let allow = tol + 8.0 * f64::EPSILON * r.scale;
        if r.unilateral {
            r.pos >= -allow
        } else {
            r.pos.abs() <= allow
        }
    };
    w.proj_iters = 0;
    w.residual_before = -1.0;
    w.shake_rel = 0.0;
    w.shake_converged = true;
    // First-order integrators: SHAKE-type correction. The step's constraint force acts along
    // M⁻¹J(q_n)ᵀ; the correction keeps that direction and solves g(q_{n+1}) = g(q_n) for its
    // size (Newton with the matrix J(q_k) M⁻¹ J(q_n)ᵀ, as in SHAKE; Hairer, Lubich & Wanner,
    // GNI §VII.1), and the velocity receives the same impulse (Δq/h). Together with the velocity projection below this is a RATTLE-type step,
    // which keeps the energy of closed loops bounded where a plain projection after a
    // semi-implicit Euler step pumps it up at the rate (ωh)² per step. A violation present at
    // the start of the step (an inconsistent initial state) is left to the plain projection
    // below, so it is removed without turning into velocity.
    let first_order = matches!(
        m.opt.integrator,
        Integrator::Euler | Integrator::ImplicitFast
    );
    if first_order && iters > 0 && w.neq0 > 0 {
        let neq = w.neq0;
        w.dq_total.fill(0.0);
        w.shake_converged = false;
        let mut prev_g = f64::INFINITY;
        for it in 0..=iters {
            smooth::kinematics(m, d);
            smooth::com_pos(m, d);
            smooth::tendon_transmission(m, d);
            build_rows(m, d, &mut w, &mut rows, Build::Position);
            let n = rows
                .iter()
                .take_while(|r| matches!(r.src, RowSrc::Equality { .. }))
                .count();
            if n != neq {
                break;
            }
            let res = rows[..n].iter().fold(0.0f64, |a, r| a.max(r.pos.abs()));
            if it == 0 {
                w.residual_before = res;
            }
            let res_g = rows[..n]
                .iter()
                .zip(&w.g0)
                .fold(0.0f64, |a, (r, g0)| a.max((r.pos - g0).abs()));
            let done = rows[..n]
                .iter()
                .zip(&w.g0)
                .all(|(r, g0)| (r.pos - g0).abs() <= tol + 8.0 * f64::EPSILON * r.scale);
            if done {
                w.shake_converged = true;
                break;
            }
            if it == iters {
                break;
            }
            if it > 0 && (res_g > prev_g || !res_g.is_finite()) {
                break; // diverging: leave the rest to the plain projection below
            }
            prev_g = res_g;
            // Newton matrix of x ↦ g(q_k + M⁻¹J(q_n)ᵀ x): J(q_k) M⁻¹ J(q_n)ᵀ = Z_kᵀ D⁻¹ Z_n
            // (not symmetric)
            form_z(m, d, &mut w, &rows, n);
            for r in 0..n {
                let (wr, pr) = (&w.zw[r * nv..(r + 1) * nv], w.zpat[r]);
                for c in 0..n {
                    let (zc, ic) = (&w.z0[c * nv..(c + 1) * nv], &w.z0idx[c * nv..(c + 1) * nv]);
                    w.a[r * n + c] = zw_dot(zc, ic, w.z0pat[c], wr, pr);
                }
                w.b[r] = w.g0[r] - rows[r].pos;
            }
            if !solve_general(&mut w, n) {
                break;
            }
            let mut dq = std::mem::take(&mut w.dq);
            jt_x(&w.j0, &w.z0pat, &w.x, n, nv, &mut dq);
            smooth::solve_m(m, d, &mut dq);
            integrate_pos(m, &mut d.qpos, &dq, 1.0);
            normalize_quat(m, &mut d.qpos);
            for (t, x) in w.dq_total.iter_mut().zip(&dq) {
                *t += x;
            }
            w.dq = dq;
            w.proj_iters = it + 1;
        }
        let h = crate::forward::timestep(m, d);
        let mut mx = std::mem::take(&mut w.f);
        smooth::mul_m(m, &d.qm, &w.dq_total, &mut mx);
        let num = dot(&mx, &w.dq_total);
        smooth::mul_m(m, &d.qm, &d.qvel, &mut mx);
        let den = h * h * dot(&mx, &d.qvel);
        w.f = mx;
        w.shake_rel = if num > 0.0 { (num / den).sqrt() } else { 0.0 };
        for (v, x) in d.qvel.iter_mut().zip(&w.dq_total) {
            *v += x / h;
        }
    }
    for it in 0..=iters {
        smooth::kinematics(m, d);
        smooth::com_pos(m, d);
        smooth::tendon_transmission(m, d);
        build_rows(m, d, &mut w, &mut rows, Build::Position);
        let res = rows
            .iter()
            .filter(|r| !r.unilateral)
            .fold(0.0f64, |a, r| a.max(r.pos.abs()));
        if it == 0 && w.residual_before < 0.0 {
            w.residual_before = res;
        }
        w.residual_after = res;
        if rows.iter().all(within) || it == iters {
            break;
        }
        let nr = rows.len();
        form_a(m, d, &mut w, &rows, nr);
        for i in 0..nr {
            w.b[i] = -rows[i].pos;
            w.rdiag[i] = 0.0;
        }
        solve_rows(&mut w, &rows, nr);
        let mut dq = std::mem::take(&mut w.dq);
        dq.fill(0.0);
        apply_y(m, d, &mut w, nr, &mut dq);
        integrate_pos(m, &mut d.qpos, &dq, 1.0);
        normalize_quat(m, &mut d.qpos);
        w.dq = dq;
        w.proj_iters += 1;
    }
    // velocity projection at the projected position
    build_rows(m, d, &mut w, &mut rows, Build::Velocity);
    let nr = rows.len();
    w.vel_residual_before = 0.0;
    if nr > 0 {
        form_a(m, d, &mut w, &rows, nr);
        for i in 0..nr {
            let jv: f64 = w.j[i * nv..(i + 1) * nv]
                .iter()
                .zip(&d.qvel)
                .map(|(a, b)| a * b)
                .sum();
            if !rows[i].unilateral {
                w.vel_residual_before = w.vel_residual_before.max(jv.abs());
            }
            w.b[i] = -jv;
            w.rdiag[i] = 0.0;
        }
        solve_rows(&mut w, &rows, nr);
        let mut qv = std::mem::take(&mut d.qvel);
        apply_y(m, d, &mut w, nr, &mut qv);
        d.qvel = qv;
    }
    w.prow = rows;
    d.con = w;
}
