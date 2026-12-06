//! Global implicit solve (slice 2): backward Euler written as the minimisation of the
//! incremental potential
//!
//! ```text
//!   E(x) = Σ_i m_i |x_i − x̃_i|² / (2 h²) + Ψ(x),    x̃ = x_n + h v_n + h² g (+ explicit forces)
//! ```
//!
//! over the dynamic particles, by Newton's method with a backtracking (Armijo) line search.
//! Ψ is the sum of the element energies that the XPBD kernels use as constraints with
//! compliance α (Ψ_e = Σ_k C_k² / (2 α_k)), so the two solvers share one model:
//! orthotropic membranes, quadratic hinges, bilateral springs with α > 0, and St. Venant–
//! Kirchhoff tets with the det F − 1 term. Element Hessians are Gauss–Newton (Σ ∇C ∇Cᵀ / α)
//! plus the second-derivative terms that are positive semi-definite (stretch in tension), so
//! the system matrix is symmetric positive definite and the step is a descent direction.
//!
//! Linear solves: sparse supernodal LLᵀ (faer) with an AMD ordering computed once per active
//! set, run sequentially so results are identical at any thread count; or preconditioned
//! conjugate gradients (block Jacobi) for comparison.
#![allow(
    clippy::needless_range_loop,
    reason = "dense small-matrix kernels read clearer with indices"
)]

use crate::model::{dihedral, Dist, Membrane, Model, Tet, TriBend};
use crate::real::{Real, V3};
use dyn_stack::{MemBuffer, MemStack};
use faer::linalg::cholesky::llt::factor::LltRegularization;
use faer::sparse::linalg::cholesky::{
    factorize_symbolic_cholesky, SymbolicCholesky, SymmetricOrdering,
};
use faer::sparse::{SparseColMatRef, SymbolicSparseColMatRef};
use faer::{Conj, MatMut, Par, Side};

/// Linear solver used inside each Newton iteration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Linear {
    /// Sparse direct LLᵀ.
    Cholesky,
    /// Conjugate gradients with a 3×3 block-Jacobi preconditioner.
    Pcg { max_iters: usize, rel_tol: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NewtonOptions {
    pub max_iters: usize,
    /// Stop when the largest particle update of an iteration is below `tol · h` (m), i.e. the
    /// velocity is converged to `tol` m/s.
    pub tol: f64,
    pub line_search: bool,
    pub linear: Linear,
    /// Membrane element Hessian: see [`MembraneHessian`].
    pub hessian: MembraneHessian,
    /// If > 0: stop when the acceleration residual max_i |∇E_i| / m_i (m/s², the unbalanced
    /// force per unit mass at every dynamic particle; body DOFs likewise) is below this,
    /// checked before each step (Longva et al. 2023, §8.3; 1 coarse, 0.01 fine). Otherwise
    /// the step criterion `tol` applies.
    pub accel_tol: f64,
    /// Barrier activation distance of contacts solved inside Newton (m).
    pub contact_dhat: f64,
    /// Obstacle contact (barrier + lagged friction) inside the solve instead of a projection
    /// after it.
    pub obstacles: bool,
    /// Unilateral limits (tethers, long-range) inside the solve as one-sided springs.
    pub limits: bool,
    /// Stiffness of a hard (α = 0) limit inside the solve (N/m).
    pub limit_stiffness: f64,
    /// Smooth-Coulomb friction: tangential speed (m/s) below which friction acts as a viscous
    /// stick (IPC's ε_v).
    pub friction_eps_v: f64,
    /// Stiffness-proportional (Rayleigh) damping of membranes and bending with the materials'
    /// damping times, as a quadratic potential (β/2h) Δxᵀ H(xₙ) Δx per element. Off by default:
    /// measured on the walking figure it produces crossings and a failed factorisation once
    /// the figure stops (Δx includes each element's finite rotation, which H(xₙ) penalises at
    /// second order); a corotated form is needed.
    pub damping: bool,
    /// Self-contact (vertex–triangle and edge–edge pairs from the broad phase) as barriers
    /// inside the solve, with a conservative step bound (no pair can reach zero distance within
    /// a step). The post-solve self-contact passes are then skipped; the freeze stays as a guard.
    pub self_contact: bool,
    /// Multiplier on the barrier stiffness κ (all contact kinds).
    pub barrier_scale: f64,
}

impl Default for NewtonOptions {
    fn default() -> Self {
        NewtonOptions {
            max_iters: 50,
            tol: 1e-9,
            line_search: true,
            linear: Linear::Cholesky,
            hessian: MembraneHessian::Exact,
            accel_tol: 0.0,
            contact_dhat: 1e-3,
            obstacles: true,
            limits: true,
            limit_stiffness: 1e5,
            friction_eps_v: 1e-4,
            damping: false,
            self_contact: true,
            barrier_scale: 1.0,
        }
    }
}

/// What an element evaluation must produce.
#[derive(Clone, Copy, PartialEq)]
enum Want {
    Energy,
    GaussNewton,
    Projected,
    Exact,
    Bounded,
}

/// How the membrane's element Hessians enter the Newton system.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MembraneHessian {
    /// Gauss–Newton plus the stretch curvature in tension (always positive semi-definite).
    GaussNewton,
    /// The exact element Hessian projected to positive semi-definite per element (projected
    /// Newton).
    Projected,
    /// Project-on-demand Newton (Longva et al. 2023, "Pitfalls of projection: a study of
    /// Newton-type solvers for incremental potentials", Algorithm 1): the exact element
    /// Hessian; a failed factorisation re-assembles with projection and keeps projecting for
    /// 3 more iterations; an iteration whose line search cut the step projects the next one.
    /// Per-element projection drops the negative curvature of compressed elements, which
    /// leaves Newton converging linearly in drapes (measured: ≥ 50 iterations against 13 at
    /// the first contact of the 41² sphere drape).
    Exact,
    /// Kinetic Newton (Longva et al. 2023, Algorithm 2): the exact element Hessian with the
    /// inertia term regularised as M / (β h)²; β halves on a failed factorisation (without
    /// re-assembly) or a step cut below α = 0.3, and doubles (to 1) after α > 0.9.
    Kinetic,
    /// The exact element Hessian with its negative curvature bounded by the element's share
    /// of the inertia term instead of removed: with D_e = diag(m_v / (valence_v h²)) over the
    /// element's vertices (Σ_e D_e = M / h²), the eigenvalues of D_e^{-1/2} H_e D_e^{-1/2}
    /// are clamped at −(1 − ε), so Σ_e H_e' + M/h² ⪰ ε M/h² is positive definite by
    /// construction while compressed elements keep most of their negative curvature.
    Bounded,
}

/// Fraction ε of each element's inertia share kept positive under `MembraneHessian::Bounded`.
const BOUND_EPS: f64 = 0.1;

/// Applies the inertia-bounded eigenvalue floor to a 9 × 9 element Hessian (stride `S`).
fn bound_membrane(l: &mut Local, share: [f64; 3]) {
    let smax = share.iter().fold(0.0f64, |a, &b| a.max(b));
    if smax <= 0.0 {
        return;
    }
    let d: [f64; 3] = share.map(|v| if v > 0.0 { v } else { smax });
    let mut a = [0.0; 81];
    for r in 0..9 {
        for c in 0..9 {
            a[r * 9 + c] = l.h[r * S + c] / (d[r / 3] * d[c / 3]).sqrt();
        }
    }
    eig_floor(&mut a, 9, -(1.0 - BOUND_EPS));
    for r in 0..9 {
        for c in 0..9 {
            l.h[r * S + c] = a[r * 9 + c] * (d[r / 3] * d[c / 3]).sqrt();
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct NewtonStats {
    pub solves: u64,
    pub newton_iters: u64,
    pub cg_iters: u64,
    pub line_search_cuts: u64,
    /// Solves that stopped at `max_iters` before reaching `tol`.
    pub unconverged: u64,
    /// Largest update of the last iteration of the last solve, as a velocity (m/s).
    pub last_residual_v: f64,
    pub symbolic_factorisations: u64,
    /// Factorisations that needed a diagonal shift (rounding with barrier terms).
    pub shifted_factorisations: u64,
    /// Obstacle contact candidates of the last solve.
    pub obstacle_candidates: usize,
    /// Self-contact pairs inside the barrier distance at the start of the last solve.
    pub self_active: usize,
    /// Line-search steps shortened by the conservative contact step bound.
    pub ccd_limited: u64,
    /// Iterations assembled with the projected membrane Hessian under `MembraneHessian::Exact`
    /// (after an indefinite factorisation or a cut step).
    pub filtered_iters: u64,
    /// Contact potential (barrier energy of bodies, obstacles and self-contact, J) at the end
    /// of the last solve: energy stored in the contact layer, outside the kinetic, gravity
    /// and elastic terms.
    pub contact_energy: f64,
    /// Acceleration residual (m/s²) at the last iterate of the last solve.
    pub last_residual_a: f64,
    /// Kinetic Newton: factorisations retried with a smaller β.
    pub kinetic_retries: u64,
    /// Seconds spent assembling, factorising/solving and line-searching.
    pub t_assemble: f64,
    pub t_linear: f64,
    pub t_line_search: f64,
}

/// Which bilateral springs the Newton solve owns (the rest stay with the XPBD passes).
pub fn newton_owns_dist<R: Real>(d: &Dist<R>, opts: &NewtonOptions) -> bool {
    if d.unilateral {
        opts.limits
    } else {
        d.alpha > R::ZERO
    }
}

type V = [f64; 3];

#[inline]
fn v3<R: Real>(p: V3<R>) -> V {
    [p.x.to_f64(), p.y.to_f64(), p.z.to_f64()]
}
#[inline]
fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
#[inline]
fn add(a: V, b: V) -> V {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
#[inline]
fn scale(a: V, s: f64) -> V {
    [a[0] * s, a[1] * s, a[2] * s]
}
#[inline]
fn dot(a: V, b: V) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
#[inline]
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
#[inline]
fn norm(a: V) -> f64 {
    dot(a, a).sqrt()
}

const MAXV: usize = 6;
const S: usize = 3 * MAXV;

/// Local element contribution: up to 6 vertices, gradient per vertex and a dense Hessian.
struct Local {
    hess: bool,
    n: usize,
    ids: [u32; MAXV],
    e: f64,
    g: [V; MAXV],
    /// h[(3a + r) * S + 3b + c]
    h: [f64; S * S],
}

impl Local {
    fn new(ids: &[u32]) -> Local {
        let mut l = Local {
            hess: true,
            n: ids.len(),
            ids: [0; MAXV],
            e: 0.0,
            g: [[0.0; 3]; MAXV],
            h: [0.0; S * S],
        };
        l.ids[..ids.len()].copy_from_slice(ids);
        l
    }
    /// Adds s · u uᵀ for a per-vertex vector u (Gauss–Newton term of one constraint).
    fn add_outer(&mut self, u: &[V], s: f64) {
        if !self.hess {
            return;
        }
        let n = self.n;
        for a in 0..n {
            for r in 0..3 {
                let ua = u[a][r] * s;
                if ua == 0.0 {
                    continue;
                }
                for b in 0..n {
                    for c in 0..3 {
                        self.h[(3 * a + r) * S + 3 * b + c] += ua * u[b][c];
                    }
                }
            }
        }
    }
    /// Adds Σ_ab w_a w_b ⊗ P (P a 3×3 matrix, w per-vertex weights).
    fn add_kron(&mut self, w: &[f64], p: &[[f64; 3]; 3]) {
        if !self.hess {
            return;
        }
        let n = self.n;
        for a in 0..n {
            for b in 0..n {
                let s = w[a] * w[b];
                if s == 0.0 {
                    continue;
                }
                for r in 0..3 {
                    for c in 0..3 {
                        self.h[(3 * a + r) * S + 3 * b + c] += s * p[r][c];
                    }
                }
            }
        }
    }
    /// One constraint C with per-vertex gradient u and compliance α: energy, gradient and
    /// Gauss–Newton Hessian.
    fn constraint(&mut self, c: f64, u: &[V], alpha: f64) {
        let k = 1.0 / alpha;
        self.e += 0.5 * k * c * c;
        for a in 0..self.n {
            self.g[a] = add(self.g[a], scale(u[a], k * c));
        }
        self.add_outer(u, k);
    }
}

fn mat_vec(m: &[[f64; 3]; 3], v: V) -> V {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// Replaces the symmetric n × n matrix `a` (row-major) by its projection onto the positive
/// semi-definite cone (negative eigenvalues set to zero), by cyclic Jacobi rotations.
fn psd_project(a: &mut [f64], n: usize) {
    eig_floor(a, n, 0.0);
}

/// Replaces the symmetric n × n matrix `a` by V max(Λ, floor) Vᵀ (cyclic Jacobi).
fn eig_floor(a: &mut [f64], n: usize, floor: f64) {
    let mut v = vec![0.0; n * n];
    for i in 0..n {
        v[i * n + i] = 1.0;
    }
    let mut m = a.to_vec();
    for _sweep in 0..30 {
        let mut off = 0.0;
        let mut diag = 0.0;
        for i in 0..n {
            diag += m[i * n + i] * m[i * n + i];
            for j in i + 1..n {
                off += m[i * n + j] * m[i * n + j];
            }
        }
        if off <= 1e-30 * diag || off == 0.0 {
            break;
        }
        for p in 0..n {
            for q in p + 1..n {
                let apq = m[p * n + q];
                if apq == 0.0 {
                    continue;
                }
                let theta = (m[q * n + q] - m[p * n + p]) / (2.0 * apq);
                let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
                let t = if theta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (t * t + 1.0).sqrt();
                let s = t * c;
                for k in 0..n {
                    let (mkp, mkq) = (m[k * n + p], m[k * n + q]);
                    m[k * n + p] = c * mkp - s * mkq;
                    m[k * n + q] = s * mkp + c * mkq;
                }
                for k in 0..n {
                    let (mpk, mqk) = (m[p * n + k], m[q * n + k]);
                    m[p * n + k] = c * mpk - s * mqk;
                    m[q * n + k] = s * mpk + c * mqk;
                }
                for k in 0..n {
                    let (vkp, vkq) = (v[k * n + p], v[k * n + q]);
                    v[k * n + p] = c * vkp - s * vkq;
                    v[k * n + q] = s * vkp + c * vkq;
                }
            }
        }
    }
    // a = V max(Λ, floor) Vᵀ
    for i in 0..n {
        for j in 0..n {
            let mut acc = 0.0;
            for k in 0..n {
                let lam = if floor.is_nan() {
                    m[k * n + k].abs()
                } else {
                    m[k * n + k].max(floor)
                };
                if lam != 0.0 {
                    acc += v[i * n + k] * lam * v[j * n + k];
                }
            }
            a[i * n + j] = acc;
        }
    }
}

fn proj_perp(n: V, s: f64) -> [[f64; 3]; 3] {
    let mut p = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            p[r][c] = s * ((if r == c { 1.0 } else { 0.0 }) - n[r] * n[c]);
        }
    }
    p
}

fn membrane_local<R: Real>(m: &Membrane<R>, x: &[V], want: Want) -> Local {
    let mut l = Local::new(&m.v);
    l.hess = want != Want::Energy;
    let p = [x[m.v[0] as usize], x[m.v[1] as usize], x[m.v[2] as usize]];
    let c: [[f64; 2]; 3] = [
        [m.c[0][0].to_f64(), m.c[0][1].to_f64()],
        [m.c[1][0].to_f64(), m.c[1][1].to_f64()],
        [m.c[2][0].to_f64(), m.c[2][1].to_f64()],
    ];
    let col = |k: usize| {
        add(
            add(scale(p[0], c[0][k]), scale(p[1], c[1][k])),
            scale(p[2], c[2][k]),
        )
    };
    let (f0, f1) = (col(0), col(1));
    let (l0, l1) = (norm(f0), norm(f1));
    if l0 <= 1e-300 || l1 <= 1e-300 {
        return l;
    }
    let n0 = scale(f0, 1.0 / l0);
    let n1 = scale(f1, 1.0 / l1);
    let cr = dot(n0, n1);
    let gs0 = scale(sub(n1, scale(n0, cr)), 1.0 / l0);
    let gs1 = scale(sub(n0, scale(n1, cr)), 1.0 / l1);
    let zero = [0.0; 3];
    let parts = [(n0, zero), (zero, n1), (gs0, gs1)];
    let vals = [l0 - 1.0, l1 - 1.0, cr];
    static COMP: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    let comp = *COMP.get_or_init(|| {
        std::env::var("COMP_SCALE")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(1.0)
    });
    let alpha_k = |k: usize| {
        let a = m.alpha[k].to_f64();
        if k < 2 && vals[k] < 0.0 {
            a / comp
        } else {
            a
        }
    };
    for (k, (a, b)) in parts.iter().enumerate() {
        let mut u = [[0.0; 3]; 4];
        for i in 0..3 {
            u[i] = add(scale(*a, c[i][0]), scale(*b, c[i][1]));
        }
        l.constraint(vals[k], &u, alpha_k(k));
    }
    if !matches!(want, Want::Projected | Want::Exact | Want::Bounded) {
        // Gauss–Newton, plus the positive semi-definite stretch curvature in tension
        for (k, (lk, nk)) in [(l0, n0), (l1, n1)].iter().enumerate() {
            let ck = vals[k];
            if ck > 0.0 {
                let w = [c[0][k], c[1][k], c[2][k], 0.0];
                let s = ck / alpha_k(k) / lk;
                l.add_kron(&w, &proj_perp(*nk, s));
            }
        }
        return l;
    }
    // exact curvature terms Σ_k (C_k/α_k) ∇²C_k in F-space, then projected to positive
    // semi-definite (projected Newton): stretch (I − n nᵀ)/|f|, shear from n0·n1
    let p0 = proj_perp(n0, 1.0);
    let p1 = proj_perp(n1, 1.0);
    let s0 = vals[0] / alpha_k(0);
    let s1 = vals[1] / alpha_k(1);
    let s2 = vals[2] / m.alpha[2].to_f64();
    // F-space blocks d²/df_a df_b (3×3 each)
    let mut ff = [[[[0.0; 3]; 3]; 2]; 2];
    let p0n1 = mat_vec(&p0, n1);
    let p1n0 = mat_vec(&p1, n0);
    for r in 0..3 {
        for c in 0..3 {
            ff[0][0][r][c] = s0 * p0[r][c] / l0
                - s2 / (l0 * l0) * (cr * p0[r][c] + n0[r] * p0n1[c] + p0n1[r] * n0[c]);
            ff[1][1][r][c] = s1 * p1[r][c] / l1
                - s2 / (l1 * l1) * (cr * p1[r][c] + n1[r] * p1n0[c] + p1n0[r] * n1[c]);
            let mut pp = 0.0;
            for k in 0..3 {
                pp += p0[r][k] * p1[k][c];
            }
            ff[0][1][r][c] = s2 * pp / (l0 * l1);
            ff[1][0][c][r] = ff[0][1][r][c];
        }
    }
    let mut extra = [0.0; 81];
    for i in 0..3 {
        for j in 0..3 {
            for (a, ca) in [c[i][0], c[i][1]].iter().enumerate() {
                for (b, cb) in [c[j][0], c[j][1]].iter().enumerate() {
                    let w = ca * cb;
                    if w == 0.0 {
                        continue;
                    }
                    for r in 0..3 {
                        for q in 0..3 {
                            extra[(3 * i + r) * 9 + 3 * j + q] += w * ff[a][b][r][q];
                        }
                    }
                }
            }
        }
    }
    // full local Hessian = GN part (already in l.h) + curvature; project the sum
    let mut full = [0.0; 81];
    for r in 0..9 {
        for q in 0..9 {
            full[r * 9 + q] = l.h[r * S + q] + extra[r * 9 + q];
        }
    }
    if want == Want::Projected {
        static ABS: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
        if *ABS.get_or_init(|| std::env::var("ABS_FILTER").is_ok()) {
            eig_floor(&mut full, 9, f64::NAN);
        } else {
            psd_project(&mut full, 9);
        }
    }
    for r in 0..9 {
        for q in 0..9 {
            l.h[r * S + q] = full[r * 9 + q];
        }
    }
    l
}

/// `kin`: kinematic (pinned) flags. An edge whose neighbouring triangle is entirely pinned is a
/// clamped edge: the mid-edge slope there is the rigid side's (C¹ continuity), so the jump counts
/// twice (Morley / basic-plate-triangle clamped boundary); elsewhere the mid-edge slope is the
/// average of the two sides.
fn tribend_local<R: Real>(tb: &TriBend<R>, x: &[V], kin: &[bool], want: Want) -> Local {
    // vertices: own 0..3, then the opposite vertices present (boundary edges skipped)
    let mut ids = [0u32; MAXV];
    ids[..3].copy_from_slice(&tb.v[..3]);
    let mut slot = [usize::MAX; 3];
    let mut n = 3;
    for i in 0..3 {
        if tb.v[3 + i] != u32::MAX {
            ids[n] = tb.v[3 + i];
            slot[i] = n;
            n += 1;
        }
    }
    let mut l = Local::new(&ids[..n]);
    l.hess = want != Want::Energy;
    let p = |i: u32| {
        let q = x[i as usize];
        V3::new(q[0], q[1], q[2])
    };
    let mut th = [0.0; 3];
    let mut grad = [[[0.0; 3]; MAXV]; 3];
    for i in 0..3 {
        if slot[i] == usize::MAX {
            continue;
        }
        let (a, b, c) = ((i + 1) % 3, (i + 2) % 3, i);
        let (t, g) = dihedral(p(tb.v[a]), p(tb.v[b]), p(tb.v[c]), p(tb.v[3 + i]));
        let clamped = kin[tb.v[a] as usize] && kin[tb.v[b] as usize] && kin[tb.v[3 + i] as usize];
        let f = if clamped { 2.0 } else { 1.0 };
        th[i] = f * (t - tb.rest[i].to_f64());
        for (k, &loc) in [a, b, c, slot[i]].iter().enumerate() {
            grad[i][loc] = [f * g[k].x, f * g[k].y, f * g[k].z];
        }
    }
    let gm: [[f64; 3]; 3] = [
        [
            tb.g[0][0].to_f64(),
            tb.g[0][1].to_f64(),
            tb.g[0][2].to_f64(),
        ],
        [
            tb.g[1][0].to_f64(),
            tb.g[1][1].to_f64(),
            tb.g[1][2].to_f64(),
        ],
        [
            tb.g[2][0].to_f64(),
            tb.g[2][1].to_f64(),
            tb.g[2][2].to_f64(),
        ],
    ];
    for i in 0..3 {
        let gi: f64 = (0..3).map(|j| gm[i][j] * th[j]).sum();
        l.e += 0.5 * th[i] * gi;
        for a in 0..n {
            l.g[a] = add(l.g[a], scale(grad[i][a], gi));
        }
    }
    if !l.hess {
        return l;
    }
    // Gauss–Newton: Σ_ij G_ij ∇θ_i ∇θ_jᵀ (positive semi-definite because G is)
    for i in 0..3 {
        for j in 0..3 {
            let gij = gm[i][j];
            if gij == 0.0 {
                continue;
            }
            for a in 0..n {
                for r in 0..3 {
                    let ua = grad[i][a][r] * gij;
                    if ua == 0.0 {
                        continue;
                    }
                    for b in 0..n {
                        for c in 0..3 {
                            l.h[(3 * a + r) * S + 3 * b + c] += ua * grad[j][b][c];
                        }
                    }
                }
            }
        }
    }
    l
}

fn dist_local<R: Real>(d: &Dist<R>, x: &[V], want: Want, k_hard: f64) -> Local {
    let mut l = Local::new(&d.v);
    l.hess = want != Want::Energy;
    let e = sub(x[d.v[0] as usize], x[d.v[1] as usize]);
    let len = norm(e);
    if len <= 1e-300 {
        return l;
    }
    let n = scale(e, 1.0 / len);
    let c = len - d.rest.to_f64();
    if d.unilateral && c <= 0.0 {
        return l;
    }
    let alpha = if d.alpha > R::ZERO {
        d.alpha.to_f64()
    } else {
        1.0 / k_hard
    };
    let mut u = [[0.0; 3]; 4];
    u[0] = n;
    u[1] = scale(n, -1.0);
    l.constraint(c, &u, alpha);
    if c > 0.0 {
        l.add_kron(&[1.0, -1.0, 0.0, 0.0], &proj_perp(n, c / alpha / len));
    }
    l
}

fn tet_local<R: Real>(t: &Tet<R>, x: &[V], want: Want) -> Local {
    let mut l = Local::new(&t.v);
    l.hess = want != Want::Energy;
    let p = [
        x[t.v[0] as usize],
        x[t.v[1] as usize],
        x[t.v[2] as usize],
        x[t.v[3] as usize],
    ];
    let dm = [v3(t.dm_inv.r[0]), v3(t.dm_inv.r[1]), v3(t.dm_inv.r[2])];
    let d = [sub(p[1], p[0]), sub(p[2], p[0]), sub(p[3], p[0])];
    let mut f = [[0.0; 3]; 3];
    for (j, fj) in f.iter_mut().enumerate() {
        *fj = add(
            add(scale(d[0], dm[0][j]), scale(d[1], dm[1][j])),
            scale(d[2], dm[2][j]),
        );
    }
    // vertex weights of column j: b[i][j] = ∂f_j/∂p_i (a scalar times the identity)
    let mut b = [[0.0; 3]; 4];
    for j in 0..3 {
        for k in 0..3 {
            b[k + 1][j] = dm[k][j];
        }
        b[0][j] = -(dm[0][j] + dm[1][j] + dm[2][j]);
    }
    let grads = |dc: [V; 3]| {
        let mut u = [[0.0; 3]; 4];
        for (i, ui) in u.iter_mut().enumerate() {
            *ui = add(
                add(scale(dc[0], b[i][0]), scale(dc[1], b[i][1])),
                scale(dc[2], b[i][2]),
            );
        }
        u
    };
    const PAIRS: [(usize, usize); 6] = [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)];
    let alpha_d = t.alpha_d.to_f64();
    for &(a, bb) in PAIRS.iter() {
        let c = 0.5 * (dot(f[a], f[bb]) - if a == bb { 1.0 } else { 0.0 });
        let mut dc = [[0.0; 3]; 3];
        dc[a] = add(dc[a], scale(f[bb], 0.5));
        dc[bb] = add(dc[bb], scale(f[a], 0.5));
        let alpha = if a == bb { alpha_d } else { 0.5 * alpha_d };
        l.constraint(c, &grads(dc), alpha);
        if a == bb && c > 0.0 {
            // ∂²(½|f_a|²)/∂f_a² = I, positive semi-definite in tension
            let w = [b[0][a], b[1][a], b[2][a], b[3][a]];
            let s = c / alpha;
            l.add_kron(&w, &[[s, 0.0, 0.0], [0.0, s, 0.0], [0.0, 0.0, s]]);
        }
    }
    let det = dot(f[0], cross(f[1], f[2]));
    l.constraint(
        det - 1.0,
        &grads([cross(f[1], f[2]), cross(f[2], f[0]), cross(f[0], f[1])]),
        t.alpha_h.to_f64(),
    );
    l
}

/// IPC log barrier and its first two derivatives: B(d) = −(d − d̂)² ln(d/d̂) for 0 < d < d̂.
fn barrier(d: f64, dh: f64) -> (f64, f64, f64) {
    if d >= dh {
        return (0.0, 0.0, 0.0);
    }
    let l = (d / dh).ln();
    let e = d - dh;
    (
        -e * e * l,
        -2.0 * e * l - e * e / d,
        -2.0 * l - 4.0 * e / d + e * e / (d * d),
    )
}

/// A damped element: its vertices, the Gauss–Newton Hessian at the step start and β/h.
struct Damped {
    n: usize,
    ids: [u32; MAXV],
    h: Vec<f64>,
    c: f64,
}

impl Damped {
    /// ½ c Δᵀ H Δ and the gradient c H Δ (per local coordinate), Δ = x − xₙ.
    fn eval(&self, x: &[V], xn: &[V]) -> (f64, [f64; S]) {
        let m = 3 * self.n;
        let mut d = [0.0; S];
        for a in 0..self.n {
            let i = self.ids[a] as usize;
            for r in 0..3 {
                d[3 * a + r] = x[i][r] - xn[i][r];
            }
        }
        let mut g = [0.0; S];
        let mut e = 0.0;
        for r in 0..m {
            let mut acc = 0.0;
            for c in 0..m {
                acc += self.h[r * m + c] * d[c];
            }
            g[r] = self.c * acc;
            e += 0.5 * self.c * d[r] * acc;
        }
        (e, g)
    }
}

/// Distance of a self-contact pair (VT: [v, a, b, c]; EE: [a0, a1, b0, b1]) with its unit
/// direction and the per-vertex coefficients of ∂d/∂x_k = coef_k · n (closest-point parameters
/// held fixed: the envelope theorem).
fn pair_distance(ee: bool, p: [V; 4]) -> (f64, V, [f64; 4]) {
    let pv = |a: V| V3::new(a[0], a[1], a[2]);
    let (diff, coef) = if ee {
        let (s, t) = crate::collide::closest_segments(pv(p[0]), pv(p[1]), pv(p[2]), pv(p[3]));
        let a = add(p[0], scale(sub(p[1], p[0]), s));
        let b = add(p[2], scale(sub(p[3], p[2]), t));
        (sub(a, b), [1.0 - s, s, -(1.0 - t), -t])
    } else {
        let w = crate::collide::closest_bary(pv(p[0]), pv(p[1]), pv(p[2]), pv(p[3]));
        let c = add(add(scale(p[1], w[0]), scale(p[2], w[1])), scale(p[3], w[2]));
        (sub(p[0], c), [1.0, -w[0], -w[1], -w[2]])
    };
    let d = norm(diff);
    let n = if d > 1e-300 {
        scale(diff, 1.0 / d)
    } else {
        [0.0, 0.0, 1.0]
    };
    (d, n, coef)
}

/// A self-contact pair inside the solve.
struct SelfPair {
    v: [u32; 4],
    ee: bool,
    thick: f64,
    kappa: f64,
}

/// An obstacle contact inside the Newton solve (normal force and normal lagged from the start
/// of the solve, as in IPC's friction).
struct ObsContact {
    o: u32,
    d: u32,
    kappa: f64,
    lam: f64,
    n: V,
    vo: V,
    mu: f64,
}

fn obs_query<R: Real>(o: &dyn crate::collide::Collider<R>, x: V) -> (f64, V, V) {
    let (hit, vel) = o.query(V3::from_f64(x));
    (hit.phi.to_f64(), v3(hit.n), v3(vel))
}

/// Smooth-Coulomb friction (IPC f0, f1) on the tangential displacement relative to the surface.
fn friction_f(y: f64, epsh: f64) -> (f64, f64) {
    if y < epsh {
        let r = y / epsh;
        (y * r - y * r * r / 3.0 + epsh / 3.0, 2.0 * r - r * r)
    } else {
        (y, 1.0)
    }
}

fn tangential(c: &ObsContact, x: V, xn: V, h: f64) -> V {
    let u = sub(sub(x, xn), scale(c.vo, h));
    sub(u, scale(c.n, dot(c.n, u)))
}

fn friction_terms(c: &ObsContact, x: V, xn: V, h: f64, epsh: f64) -> (V, [[f64; 3]; 3]) {
    let ut = tangential(c, x, xn, h);
    let y = norm(ut);
    let (_, f1) = friction_f(y, epsh);
    let k = c.mu * c.lam;
    let ratio = if y > 1e-300 { f1 / y } else { 2.0 / epsh };
    let g = scale(ut, k * ratio);
    let p = proj_perp(c.n, k * ratio);
    (g, p)
}

#[expect(
    clippy::too_many_arguments,
    reason = "a contact energy needs the contact, its obstacle, both positions and three scalars"
)]
fn obs_energy<R: Real>(
    c: &ObsContact,
    o: &dyn crate::collide::Collider<R>,
    x: V,
    xn: V,
    radius: f64,
    dhat: f64,
    h: f64,
    epsh: f64,
) -> f64 {
    let (phi, _, _) = obs_query(o, x);
    let dd = phi - radius;
    if dd <= 0.0 {
        return f64::INFINITY;
    }
    let mut e = c.kappa * barrier(dd, dhat).0;
    if c.lam > 0.0 && c.mu > 0.0 {
        let y = norm(tangential(c, x, xn, h));
        e += c.mu * c.lam * friction_f(y, epsh).0;
    }
    e
}

/// A rigid body taking part in the joint solve (see `NewtonSolver::solve_joint`).
pub struct JointBody<R: Real> {
    pub geom: crate::collide::Geom<R>,
    pub mass: f64,
    /// Body-frame principal inertia.
    pub inertia: [f64; 3],
    /// Predicted pose (after the rigid side's `begin_substep`).
    pub p_pred: [f64; 3],
    pub q_pred: crate::real::Quat<f64>,
    /// Current iterate; the result on return.
    pub p: [f64; 3],
    pub q: crate::real::Quat<f64>,
    trial_p: [f64; 3],
    trial_q: crate::real::Quat<f64>,
    kappa: f64,
    cand: Vec<u32>,
}

impl<R: Real> JointBody<R> {
    pub fn new(
        geom: crate::collide::Geom<R>,
        mass: f64,
        inertia: [f64; 3],
        p: [f64; 3],
        q: crate::real::Quat<f64>,
    ) -> Self {
        JointBody {
            geom,
            mass,
            inertia,
            p_pred: p,
            q_pred: q,
            p,
            q,
            trial_p: p,
            trial_q: q,
            kappa: 0.0,
            cand: Vec::new(),
        }
    }
    fn reach(&self) -> f64 {
        self.geom.bound().map(|v| v.to_f64()).unwrap_or(1.0)
    }
    fn distance_at(&self, x: [f64; 3], p: [f64; 3], q: crate::real::Quat<f64>) -> (f64, [f64; 3]) {
        let local = q
            .conj()
            .rotate(crate::real::V3::new(x[0] - p[0], x[1] - p[1], x[2] - p[2]));
        let hit = self
            .geom
            .sdf(crate::real::V3::from_f64([local.x, local.y, local.z]));
        let n = q.rotate(crate::real::V3::new(
            hit.n.x.to_f64(),
            hit.n.y.to_f64(),
            hit.n.z.to_f64(),
        ));
        (hit.phi.to_f64(), [n.x, n.y, n.z])
    }
    fn distance(&self, x: [f64; 3]) -> (f64, [f64; 3]) {
        self.distance_at(x, self.p, self.q)
    }
    /// World-frame rotation vector from the predicted orientation to `q`.
    fn rot_from_pred(q: crate::real::Quat<f64>, qp: crate::real::Quat<f64>) -> [f64; 3] {
        let mut dq = q.qmul(qp.conj());
        if dq.w < 0.0 {
            dq = crate::real::Quat {
                w: -dq.w,
                v: dq.v * -1.0,
            };
        }
        let s = dq.v.norm();
        if s < 1e-300 {
            return [0.0; 3];
        }
        let ang = 2.0 * s.atan2(dq.w);
        [dq.v.x * ang / s, dq.v.y * ang / s, dq.v.z * ang / s]
    }
    fn world_inertia(&self) -> [[f64; 3]; 3] {
        let r = self.q_pred.to_m3();
        let mut out = [[0.0; 3]; 3];
        for a in 0..3 {
            for b in 0..3 {
                let mut v = 0.0;
                for k in 0..3 {
                    v += r.r[a].get(k) * self.inertia[k] * r.r[b].get(k);
                }
                out[a][b] = v;
            }
        }
        out
    }
    fn inertia_terms(&self, inv_h2: f64) -> ([f64; 6], [[f64; 6]; 6]) {
        let mut g = [0.0; 6];
        let mut hm = [[0.0; 6]; 6];
        let mh = self.mass * inv_h2;
        let th = Self::rot_from_pred(self.q, self.q_pred);
        let iw = self.world_inertia();
        for k in 0..3 {
            g[k] = mh * (self.p[k] - self.p_pred[k]);
            hm[k][k] = mh;
            for c in 0..3 {
                g[3 + k] += iw[k][c] * th[c] * inv_h2;
                hm[3 + k][3 + c] = iw[k][c] * inv_h2;
            }
        }
        (g, hm)
    }
    fn inertia_energy(&self, p: [f64; 3], q: crate::real::Quat<f64>, inv_h2: f64) -> f64 {
        let dp = sub(p, self.p_pred);
        let th = Self::rot_from_pred(q, self.q_pred);
        let iw = self.world_inertia();
        let mut e = 0.5 * self.mass * inv_h2 * dot(dp, dp);
        for a in 0..3 {
            for b in 0..3 {
                e += 0.5 * th[a] * iw[a][b] * th[b] * inv_h2;
            }
        }
        e
    }
    fn barrier_energy(
        &self,
        x: &[V],
        part: &[u32],
        radius: &[f64],
        dhat: f64,
        p: [f64; 3],
        q: crate::real::Quat<f64>,
    ) -> f64 {
        let mut e = 0.0;
        let _ = part;
        for &ci in &self.cand {
            let i = ci as usize;
            let (phi, _) = self.distance_at(x[i], p, q);
            let dd = phi - radius[i];
            if dd <= 0.0 {
                return f64::INFINITY;
            }
            e += self.kappa * barrier(dd, dhat).0;
        }
        e
    }
    fn energy(&self, x: &[V], part: &[u32], radius: &[f64], dhat: f64, inv_h2: f64) -> f64 {
        self.inertia_energy(self.p, self.q, inv_h2)
            + self.barrier_energy(x, part, radius, dhat, self.p, self.q)
    }
    fn energy_trial(&self, x: &[V], part: &[u32], radius: &[f64], dhat: f64, inv_h2: f64) -> f64 {
        self.inertia_energy(self.trial_p, self.trial_q, inv_h2)
            + self.barrier_energy(x, part, radius, dhat, self.trial_p, self.trial_q)
    }
    fn set_trial(&mut self, d: &[f64], alpha: f64) {
        self.trial_p = [
            self.p[0] + alpha * d[0],
            self.p[1] + alpha * d[1],
            self.p[2] + alpha * d[2],
        ];
        let w = crate::real::V3::new(alpha * d[3], alpha * d[4], alpha * d[5]);
        let ang = w.norm();
        let dq = if ang < 1e-300 {
            crate::real::Quat::identity()
        } else {
            crate::real::Quat::from_axis_angle(w * (1.0 / ang), ang)
        };
        self.trial_q = dq.qmul(self.q).normalized();
    }
    fn accept(&mut self) {
        self.p = self.trial_p;
        self.q = self.trial_q;
    }
}

/// Dense Gaussian elimination with partial pivoting on an m × (m + 1) augmented matrix.
fn gauss_solve(a: &mut [f64], m: usize) -> Vec<f64> {
    let w = m + 1;
    for c in 0..m {
        let mut piv = c;
        for r in c + 1..m {
            if a[r * w + c].abs() > a[piv * w + c].abs() {
                piv = r;
            }
        }
        if piv != c {
            for k in 0..w {
                a.swap(c * w + k, piv * w + k);
            }
        }
        let d = a[c * w + c];
        if d == 0.0 {
            continue;
        }
        for r in c + 1..m {
            let f = a[r * w + c] / d;
            if f != 0.0 {
                for k in c..w {
                    a[r * w + k] -= f * a[c * w + k];
                }
            }
        }
    }
    let mut x = vec![0.0; m];
    for r in (0..m).rev() {
        let mut v = a[r * w + m];
        for k in r + 1..m {
            v -= a[r * w + k] * x[k];
        }
        let d = a[r * w + r];
        x[r] = if d != 0.0 { v / d } else { 0.0 };
    }
    x
}

const NONE: u32 = u32::MAX;

/// Newton solver state: active-set numbering, the fixed sparsity pattern of the upper
/// triangle, the symbolic factorisation and scratch vectors (no allocation per solve once the
/// active set is stable).
#[derive(Default)]
pub struct NewtonSolver {
    pub options: NewtonOptions,
    pub stats: NewtonStats,
    dof: Vec<u32>,
    part: Vec<u32>,
    /// Upper-triangle CSC of the 3n × 3n matrix.
    col_ptr: Vec<usize>,
    row_idx: Vec<usize>,
    vals: Vec<f64>,
    /// For each dof column: the row dofs (≤ column, sorted; the last is the column itself).
    cols: Vec<Vec<u32>>,
    symbolic: Option<SymbolicCholesky<usize>>,
    l_vals: Vec<f64>,
    mem: Option<MemBuffer>,
    x: Vec<V>,
    xt: Vec<V>,
    xtrial: Vec<V>,
    grad: Vec<f64>,
    step: Vec<f64>,
    mass: Vec<f64>,
    // PCG scratch
    r: Vec<f64>,
    z: Vec<f64>,
    pv: Vec<f64>,
    ap: Vec<f64>,
    bj: Vec<[[f64; 3]; 3]>,
    /// Element energies at the current iterate (same order as `elements`).
    e_elem: Vec<f64>,
    pattern_limits: Option<bool>,
    /// Set by the linear solvers when `strict_pd` is on and the matrix is not positive
    /// definite (no shift is tried then; the caller re-assembles with projected Hessians).
    strict_pd: bool,
    indefinite: bool,
    /// Per particle: m / (membrane valence · h²), for `MembraneHessian::Bounded`.
    share: Vec<f64>,
}

impl NewtonSolver {
    pub fn new(options: NewtonOptions) -> NewtonSolver {
        NewtonSolver {
            options,
            ..Default::default()
        }
    }

    fn elements<R: Real>(
        model: &Model<R>,
        opts: &NewtonOptions,
        x: &[V],
        want: Want,
        share: &[f64],
        mut f: impl FnMut(Local),
    ) {
        for m in &model.membranes.items {
            let mut l = membrane_local(m, x, want);
            if want == Want::Bounded {
                bound_membrane(&mut l, m.v.map(|i| share[i as usize]));
            }
            f(l);
        }
        let nobend = std::env::var("NOBEND").is_ok();
        for t in model.tribends.iter().filter(|_| !nobend) {
            f(tribend_local(t, x, &model.kinematic, want));
        }
        for d in &model.dists.items {
            if newton_owns_dist(d, opts) {
                f(dist_local(d, x, want, opts.limit_stiffness));
            }
        }
        for t in &model.tets.items {
            f(tet_local(t, x, want));
        }
    }

    /// Rebuilds numbering and pattern when the set of dynamic particles changed.
    fn prepare<R: Real>(&mut self, model: &Model<R>, w: &[R]) {
        let n = w.len();
        let same = self.dof.len() == n
            && (0..n).all(|i| (self.dof[i] != NONE) == (w[i] > R::ZERO))
            && self.pattern_limits == Some(self.options.limits);
        if same && self.symbolic.is_some() {
            return;
        }
        self.pattern_limits = Some(self.options.limits);
        self.dof = vec![NONE; n];
        self.part.clear();
        for (i, wi) in w.iter().enumerate() {
            if *wi > R::ZERO {
                self.dof[i] = self.part.len() as u32;
                self.part.push(i as u32);
            }
        }
        let nd = self.part.len();
        let mut cols: Vec<Vec<u32>> = vec![Vec::new(); nd];
        let mut add_elem = |ids: &[u32]| {
            for &a in ids {
                for &b in ids {
                    let (da, db) = (self.dof[a as usize], self.dof[b as usize]);
                    if da == NONE || db == NONE || da > db {
                        continue;
                    }
                    cols[db as usize].push(da);
                }
            }
        };
        for m in &model.membranes.items {
            add_elem(&m.v);
        }
        for t in &model.tribends {
            let ids: Vec<u32> = t.v.iter().copied().filter(|&v| v != u32::MAX).collect();
            add_elem(&ids);
        }
        for d in &model.dists.items {
            if newton_owns_dist(d, &self.options) {
                add_elem(&d.v);
            }
        }
        for t in &model.tets.items {
            add_elem(&t.v);
        }
        for (j, c) in cols.iter_mut().enumerate() {
            c.push(j as u32);
            c.sort_unstable();
            c.dedup();
        }
        let mut col_ptr = Vec::with_capacity(3 * nd + 1);
        let mut row_idx = Vec::new();
        col_ptr.push(0);
        for (j, c) in cols.iter().enumerate() {
            for bcol in 0..3 {
                for &i in c {
                    if (i as usize) < j {
                        for a in 0..3 {
                            row_idx.push(3 * i as usize + a);
                        }
                    } else {
                        for a in 0..=bcol {
                            row_idx.push(3 * j + a);
                        }
                    }
                }
                col_ptr.push(row_idx.len());
            }
        }
        self.cols = cols;
        self.vals = vec![0.0; row_idx.len()];
        let m3 = 3 * nd;
        self.x = vec![[0.0; 3]; n];
        self.xt = vec![[0.0; 3]; n];
        self.xtrial = vec![[0.0; 3]; n];
        self.grad = vec![0.0; m3];
        self.step = vec![0.0; m3];
        self.mass = vec![0.0; nd];
        self.r = vec![0.0; m3];
        self.z = vec![0.0; m3];
        self.pv = vec![0.0; m3];
        self.ap = vec![0.0; m3];
        self.bj = vec![[[0.0; 3]; 3]; nd];
        if nd == 0 {
            // nothing dynamic in the cloth: only rigid bodies (if any) are solved
            self.col_ptr = col_ptr;
            self.row_idx = row_idx;
            self.symbolic = None;
            return;
        }
        let sym = SymbolicSparseColMatRef::new_checked(3 * nd, 3 * nd, &col_ptr, None, &row_idx);
        let symbolic = factorize_symbolic_cholesky(
            sym,
            Side::Upper,
            SymmetricOrdering::Amd,
            Default::default(),
        )
        .expect("symbolic factorisation");
        self.l_vals = vec![0.0; symbolic.len_val()];
        let req = symbolic
            .factorize_numeric_llt_scratch::<f64>(Par::Seq, Default::default())
            .or(symbolic.solve_in_place_scratch::<f64>(1, Par::Seq));
        self.mem = Some(MemBuffer::new(req));
        self.symbolic = Some(symbolic);
        self.col_ptr = col_ptr;
        self.row_idx = row_idx;
        self.stats.symbolic_factorisations += 1;
        let m3 = 3 * nd;
        self.x = vec![[0.0; 3]; n];
        self.xt = vec![[0.0; 3]; n];
        self.xtrial = vec![[0.0; 3]; n];
        self.grad = vec![0.0; m3];
        self.step = vec![0.0; m3];
        self.mass = vec![0.0; nd];
        self.r = vec![0.0; m3];
        self.z = vec![0.0; m3];
        self.pv = vec![0.0; m3];
        self.ap = vec![0.0; m3];
        self.bj = vec![[[0.0; 3]; 3]; nd];
    }

    /// Index into `vals` of entry (3i + a, 3j + b), i ≤ j (dof indices), a ≤ b when i = j.
    #[inline]
    fn slot(&self, i: u32, j: u32, a: usize, b: usize) -> usize {
        let c = &self.cols[j as usize];
        let base = self.col_ptr[3 * j as usize + b];
        if i == j {
            base + 3 * (c.len() - 1) + a
        } else {
            let pos = c.binary_search(&i).expect("pattern");
            base + 3 * pos + a
        }
    }

    fn scatter(&mut self, l: &Local) {
        for p in 0..l.n {
            let dp = self.dof[l.ids[p] as usize];
            if dp == NONE {
                continue;
            }
            for r in 0..3 {
                self.grad[3 * dp as usize + r] += l.g[p][r];
            }
            for q in 0..l.n {
                let dq = self.dof[l.ids[q] as usize];
                if dq == NONE || dp > dq {
                    continue;
                }
                for a in 0..3 {
                    for b in 0..3 {
                        if dp == dq && a > b {
                            continue;
                        }
                        let s = self.slot(dp, dq, a, b);
                        self.vals[s] += l.h[(3 * p + a) * S + 3 * q + b];
                    }
                }
            }
        }
    }

    /// E(x_new) − E(x) evaluated term by term (inertia in product form, elements against the
    /// stored energies of the current iterate), so the difference is not lost to rounding
    /// of the two totals.
    fn energy_change<R: Real>(&self, model: &Model<R>, inv_h2: f64) -> f64 {
        let mut de = 0.0;
        for (d, &pi) in self.part.iter().enumerate() {
            let (a, b, t) = (
                self.xtrial[pi as usize],
                self.x[pi as usize],
                self.xt[pi as usize],
            );
            // |a − t|² − |b − t|² = (a − b)·(a + b − 2t)
            de += 0.5 * self.mass[d] * inv_h2 * dot(sub(a, b), sub(add(a, b), scale(t, 2.0)));
        }
        let mut k = 0;
        Self::elements(model, &self.options, &self.xtrial, Want::Energy, &[], |l| {
            de += l.e - self.e_elem[k];
            k += 1;
        });
        de
    }

    /// Minimises the incremental potential. The current positions must hold x̃ for dynamic
    /// particles (the prediction, including `h² g`) and the prescribed positions for the
    /// others; `w` holds inverse masses (0 = fixed). The iteration starts from x̃ − h² g (the
    /// inertial guess without the gravity drop, which would otherwise pull every free particle
    /// away from its fixed neighbours by h² g). Writes the minimiser back into `model.x`.
    pub fn solve<R: Real>(&mut self, model: &Model<R>, w: &[R], h: f64, g: [f64; 3]) {
        self.solve_joint(model, w, h, g, &mut [], &[], &[]);
    }

    /// The same solve with rigid bodies as unknowns of the same Newton system (joint
    /// rigid–cloth solve): each body adds its translation and a world-frame rotation increment,
    /// its inertia ½ m|p − p̃|²/h² + ½ θᵀĨθ/h² (θ: rotation from the predicted orientation), and a
    /// log barrier κ_b B(d) on the distance d = φ_b(x_i) − r_i of every nearby cloth vertex to its
    /// surface (B(d) = −(d − d̂)² ln(d/d̂) for d < d̂, as in incremental potential contact), with the
    /// exact gradients with respect to the vertex, the body translation and rotation, and a
    /// Gauss–Newton Hessian. The line search rejects any step with d ≤ 0. The coupled system is
    /// solved by block elimination: the cloth block is factorised once per iteration and solved
    /// for 6B + 1 right-hand sides, the bodies' dense Schur complement is solved, then back-
    /// substituted. No friction in the joint contact (stated gap). On return each body holds its
    /// new pose.
    #[expect(
        clippy::too_many_arguments,
        reason = "the solve's inputs: model, masses, step, gravity and the three contact sets"
    )]
    pub fn solve_joint<R: Real>(
        &mut self,
        model: &Model<R>,
        w: &[R],
        h: f64,
        g: [f64; 3],
        bodies: &mut [JointBody<R>],
        obstacles: &[&dyn crate::collide::Collider<R>],
        self_pairs: &[crate::selfcol::Pair<R>],
    ) {
        self.prepare(model, w);
        if self.part.is_empty() && bodies.is_empty() {
            return;
        }
        let n = w.len();
        for i in 0..n {
            self.x[i] = v3(model.x.get(i));
        }
        self.xt.copy_from_slice(&self.x);
        let drop = scale(g, h * h);
        for (d, &pi) in self.part.iter().enumerate() {
            self.mass[d] = 1.0 / w[pi as usize].to_f64();
            self.x[pi as usize] = sub(self.x[pi as usize], drop);
        }
        let inv_h2 = 1.0 / (h * h);
        if self.options.hessian == MembraneHessian::Bounded {
            self.share.clear();
            self.share.resize(n, 0.0);
            let mut val = vec![0u32; n];
            for m in &model.membranes.items {
                for &v in &m.v {
                    val[v as usize] += 1;
                }
            }
            for (d, &pi) in self.part.iter().enumerate() {
                let i = pi as usize;
                if val[i] > 0 {
                    self.share[i] = self.mass[d] * inv_h2 / val[i] as f64;
                }
            }
        }
        let gl = norm(g);
        let dhat = self.options.contact_dhat;
        let curv_mode: u32 = std::env::var("CURV")
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(0);
        // candidates per body (fixed for this solve) and feasibility of the start
        let radius: Vec<f64> = (0..n).map(|i| model.contact[i].radius.to_f64()).collect();
        for b in bodies.iter_mut() {
            b.kappa = self.options.barrier_scale * (b.mass * gl.max(1.0)) / dhat;
            let bound = b.geom.bound().map(|v| v.to_f64()).unwrap_or(f64::INFINITY);
            b.cand.clear();
            // every particle near the body, dynamic or not: fixed and sleeping particles still
            // support the body (they then act on the body's unknowns only)
            for i in 0..n {
                let reach = bound + radius[i] + dhat + 0.05;
                if norm(sub(self.x[i], b.p)) <= reach {
                    b.cand.push(i as u32);
                }
            }
            // restore feasibility: a dynamic vertex already inside the barrier's zero is moved
            // out (a fixed one moves the body instead, by the barrier)
            for &ci in &b.cand {
                let i = ci as usize;
                if self.dof[i] == NONE {
                    continue;
                }
                let (phi, nw) = b.distance(self.x[i]);
                let dd = phi - radius[i];
                if dd <= 0.1 * dhat {
                    self.x[i] = add(self.x[i], scale(nw, 0.1 * dhat - dd));
                }
            }
        }
        // obstacle contacts: candidates, feasibility, lagged friction (normal force and normal
        // from the start of the solve)
        let mut oc: Vec<ObsContact> = Vec::new();
        if self.options.obstacles {
            for (oi, o) in obstacles.iter().enumerate() {
                let bound = o.bounds().map(|(c, b)| (v3(c), b.to_f64()));
                for (d, &pi) in self.part.iter().enumerate() {
                    let i = pi as usize;
                    let travel = norm(sub(self.xt[i], self.x[i])) + 0.02;
                    if let Some((centre, b)) = bound {
                        if norm(sub(self.x[i], centre)) > b + radius[i] + dhat + travel {
                            continue;
                        }
                    }
                    let (phi, nw, vo) = obs_query(*o, self.x[i]);
                    let mut dd = phi - radius[i];
                    if dd > dhat + travel {
                        continue;
                    }
                    if dd <= 0.1 * dhat {
                        self.x[i] = add(self.x[i], scale(nw, 0.1 * dhat - dd));
                        dd = 0.1 * dhat;
                    }
                    let kappa = self.options.barrier_scale * self.mass[d] * gl.max(1.0) / dhat;
                    let lam = if dd < dhat {
                        kappa * barrier(dd, dhat).1.abs()
                    } else {
                        0.0
                    };
                    let mu = 0.5 * (o.mu_k().to_f64() + model.contact[i].mu_k.to_f64());
                    oc.push(ObsContact {
                        o: oi as u32,
                        d: d as u32,
                        kappa,
                        lam,
                        n: nw,
                        vo,
                        mu,
                    });
                }
            }
        }
        let mut sp: Vec<SelfPair> = Vec::new();
        if self.options.self_contact {
            for p in self_pairs {
                let ids = p.v.map(|i| i as usize);
                // at least one dynamic particle
                if ids.iter().all(|&i| self.dof[i] == NONE) {
                    continue;
                }
                let mut m = 0.0;
                let mut c = 0.0;
                for &i in &ids {
                    if self.dof[i] != NONE {
                        m += self.mass[self.dof[i] as usize];
                        c += 1.0;
                    }
                }
                sp.push(SelfPair {
                    v: p.v,
                    ee: p.ee,
                    thick: p.thick.to_f64(),
                    kappa: self.options.barrier_scale * (m / c) * gl.max(1.0) / dhat,
                });
            }
            let mut active = 0;
            for q in &sp {
                let pts = q.v.map(|i| self.x[i as usize]);
                if pair_distance(q.ee, pts).0 - q.thick < dhat {
                    active += 1;
                }
            }
            self.stats.self_active = active;
        }
        let xn: Vec<V> = self
            .part
            .iter()
            .map(|&pi| v3(model.x_prev[pi as usize]))
            .collect();
        // damping: element Hessians at the start-of-step positions (all particles)
        let xs0: Vec<V> = (0..n).map(|i| v3(model.x_prev[i])).collect();
        let mut damped: Vec<Damped> = Vec::new();
        if self.options.damping {
            let mut push = |l: Local, beta: f64| {
                if beta <= 0.0 {
                    return;
                }
                let m = 3 * l.n;
                let mut hh = vec![0.0; m * m];
                for r in 0..m {
                    for c in 0..m {
                        hh[r * m + c] = l.h[r * S + c];
                    }
                }
                damped.push(Damped {
                    n: l.n,
                    ids: l.ids,
                    h: hh,
                    c: beta / h,
                });
            };
            for m in &model.membranes.items {
                push(membrane_local(m, &xs0, Want::GaussNewton), m.beta.to_f64());
            }
            for t in &model.tribends {
                push(
                    tribend_local(t, &xs0, &model.kinematic, Want::GaussNewton),
                    t.beta.to_f64(),
                );
            }
        }
        let epsh = self.options.friction_eps_v * h;
        self.stats.obstacle_candidates = oc.len();
        let nb = bodies.len();
        if std::env::var("JOINT_TRACE").is_ok() {
            for b in bodies.iter() {
                let mut dmin = f64::INFINITY;
                for &ci in &b.cand {
                    let i = ci as usize;
                    dmin = dmin.min(b.distance(self.x[i]).0 - radius[i]);
                }
                eprintln!(
                    "joint: body at {:?} candidates {} min distance {dmin:.4e}",
                    b.p,
                    b.cand.len()
                );
            }
        }
        self.stats.solves += 1;
        let mut converged = false;
        let mut last = 0.0;
        let mut filter = false;
        let mut countdown = 0u32;
        let mut beta: f64 = 1.0;
        let kinetic = self.options.hessian == MembraneHessian::Kinetic;
        let mut gb = vec![0.0; 6 * nb];
        let mut hbb = vec![0.0; 36 * nb * nb];
        let mut hcb: Vec<(u32, usize, [[f64; 6]; 3])> = Vec::new();
        let mut db = vec![0.0; 6 * nb];
        for _it in 0..self.options.max_iters {
            self.stats.newton_iters += 1;
            static SHIFT: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
            let shift_only = *SHIFT.get_or_init(|| std::env::var("EXACT_SHIFT").is_ok());
            if shift_only {
                filter = false;
            }
            self.strict_pd =
                (self.options.hessian == MembraneHessian::Exact && !filter && !shift_only)
                    || kinetic;
            self.indefinite = false;
            if self.options.hessian == MembraneHessian::Exact && filter {
                self.stats.filtered_iters += 1;
            }
            let ta = std::time::Instant::now();
            // assemble gradient and Hessian
            self.grad.iter_mut().for_each(|g| *g = 0.0);
            self.vals.iter_mut().for_each(|v| *v = 0.0);
            for (d, &pi) in self.part.iter().enumerate() {
                let dx = sub(self.x[pi as usize], self.xt[pi as usize]);
                let mh = self.mass[d] * inv_h2;
                for (r, dxr) in dx.iter().enumerate() {
                    self.grad[3 * d + r] += mh * dxr;
                    let s = self.slot(d as u32, d as u32, r, r);
                    self.vals[s] += mh;
                }
            }
            let xs = std::mem::take(&mut self.x);
            let share = std::mem::take(&mut self.share);
            let mut ee = std::mem::take(&mut self.e_elem);
            ee.clear();
            let want = match self.options.hessian {
                MembraneHessian::GaussNewton => Want::GaussNewton,
                MembraneHessian::Projected => Want::Projected,
                MembraneHessian::Exact if filter => Want::Projected,
                MembraneHessian::Exact => Want::Exact,
                MembraneHessian::Bounded => Want::Bounded,
                MembraneHessian::Kinetic => Want::Exact,
            };
            let opts = self.options;
            Self::elements(model, &opts, &xs, want, &share, |l| {
                ee.push(l.e);
                self.scatter(&l)
            });
            self.e_elem = ee;
            self.x = xs;
            self.share = share;
            // bodies: inertia and barrier contacts
            gb.iter_mut().for_each(|v| *v = 0.0);
            hbb.iter_mut().for_each(|v| *v = 0.0);
            hcb.clear();
            for (bi, b) in bodies.iter().enumerate() {
                let (gi, hi) = b.inertia_terms(inv_h2);
                for k in 0..6 {
                    gb[6 * bi + k] += gi[k];
                    for c in 0..6 {
                        hbb[(6 * bi + k) * 6 * nb + 6 * bi + c] += hi[k][c];
                    }
                }
                for &ci in &b.cand {
                    let i = ci as usize;
                    let d = self.dof[i];
                    let (phi, nw) = b.distance(self.x[i]);
                    let dd = phi - radius[i];
                    if dd >= dhat {
                        continue;
                    }
                    let (_, b1, b2) = barrier(dd.max(1e-300), dhat);
                    let r = sub(self.x[i], b.p);
                    let rxn = cross(r, nw);
                    let jb = [-nw[0], -nw[1], -nw[2], -rxn[0], -rxn[1], -rxn[2]];
                    let f = b.kappa * b1;
                    let hh = b.kappa * b2;
                    for k in 0..6 {
                        gb[6 * bi + k] += f * jb[k];
                    }
                    if d != NONE {
                        for k in 0..3 {
                            self.grad[3 * d as usize + k] += f * nw[k];
                        }
                        for a in 0..3 {
                            for c in a..3 {
                                let s = self.slot(d, d, a, c);
                                self.vals[s] += hh * nw[a] * nw[c];
                            }
                        }
                        let mut blk = [[0.0; 6]; 3];
                        for a in 0..3 {
                            for c in 0..6 {
                                blk[a][c] = hh * nw[a] * jb[c];
                            }
                        }
                        hcb.push((d, bi, blk));
                    }
                    for k in 0..6 {
                        for c in 0..6 {
                            hbb[(6 * bi + k) * 6 * nb + 6 * bi + c] += hh * jb[k] * jb[c];
                        }
                    }
                }
            }
            // self-contact barriers (block-diagonal Hessian approximation: fixed pattern)
            for q in &sp {
                let pts = q.v.map(|i| self.x[i as usize]);
                let (d, nw, coef) = pair_distance(q.ee, pts);
                let de = d - q.thick;
                if de >= dhat || de <= 0.0 {
                    continue;
                }
                let (_, b1, b2) = barrier(de, dhat);
                for k in 0..4 {
                    let dk = self.dof[q.v[k] as usize];
                    if dk == NONE {
                        continue;
                    }
                    for a in 0..3 {
                        self.grad[3 * dk as usize + a] += q.kappa * b1 * coef[k] * nw[a];
                        for c in a..3 {
                            let sl = self.slot(dk, dk, a, c);
                            self.vals[sl] += q.kappa * b2 * coef[k] * coef[k] * nw[a] * nw[c];
                        }
                    }
                }
            }
            // Rayleigh damping (constant quadratic potential per element)
            for dm in &damped {
                let (_, gl) = dm.eval(&self.x, &xs0);
                let mut l = Local::new(&dm.ids[..dm.n]);
                let m3 = 3 * dm.n;
                for a in 0..dm.n {
                    l.g[a] = [gl[3 * a], gl[3 * a + 1], gl[3 * a + 2]];
                }
                for r in 0..m3 {
                    for c in 0..m3 {
                        l.h[r * S + c] = dm.c * dm.h[r * m3 + c];
                    }
                }
                self.scatter(&l);
            }
            // obstacle barrier and lagged friction (particle diagonal blocks only)
            for c in &oc {
                let d = c.d as usize;
                let i = self.part[d] as usize;
                let (phi, nw, _) = obs_query(obstacles[c.o as usize], self.x[i]);
                let dd = phi - radius[i];
                if dd < dhat {
                    let (_, b1, b2) = barrier(dd.max(1e-300), dhat);
                    // full barrier Hessian κ (B'' ∇φ∇φᵀ + B' ∇²φ), ∇²φ by central differences
                    // of the obstacle normal, projected to positive semi-definite
                    let mut hm = [0.0f64; 9];
                    for a in 0..3 {
                        for q in 0..3 {
                            hm[3 * a + q] = c.kappa * b2 * nw[a] * nw[q];
                        }
                    }
                    if curv_mode > 0 {
                        let eps = 1e-6;
                        for q in 0..3 {
                            let mut xp = self.x[i];
                            let mut xm = self.x[i];
                            xp[q] += eps;
                            xm[q] -= eps;
                            let np = obs_query(obstacles[c.o as usize], xp).1;
                            let nm = obs_query(obstacles[c.o as usize], xm).1;
                            for a in 0..3 {
                                hm[3 * a + q] += 0.5 * c.kappa * b1 * (np[a] - nm[a]) / (2.0 * eps);
                                hm[3 * q + a] += 0.5 * c.kappa * b1 * (np[a] - nm[a]) / (2.0 * eps);
                            }
                        }
                        if curv_mode == 2 {
                            psd_project(&mut hm, 3);
                        }
                    }
                    for a in 0..3 {
                        self.grad[3 * d + a] += c.kappa * b1 * nw[a];
                        for q in a..3 {
                            let sl = self.slot(c.d, c.d, a, q);
                            self.vals[sl] += hm[3 * a + q];
                        }
                    }
                }
                if c.lam > 0.0 && c.mu > 0.0 {
                    let (gf, hf) = friction_terms(c, self.x[i], xn[d], h, epsh);
                    for a in 0..3 {
                        self.grad[3 * d + a] += gf[a];
                        for q in a..3 {
                            let sl = self.slot(c.d, c.d, a, q);
                            self.vals[sl] += hf[a][q];
                        }
                    }
                }
            }
            let tl = std::time::Instant::now();
            self.stats.t_assemble += (tl - ta).as_secs_f64();
            // acceleration residual: unbalanced force per unit mass
            let mut ra: f64 = 0.0;
            for d in 0..self.part.len() {
                let gn = norm([self.grad[3 * d], self.grad[3 * d + 1], self.grad[3 * d + 2]]);
                ra = ra.max(gn / self.mass[d]);
            }
            for (bi, b) in bodies.iter().enumerate() {
                let gn = norm([gb[6 * bi], gb[6 * bi + 1], gb[6 * bi + 2]]);
                ra = ra.max(gn / b.mass);
            }
            self.stats.last_residual_a = ra;
            if self.options.accel_tol > 0.0 && ra <= self.options.accel_tol {
                converged = true;
                break;
            }
            // Kinetic Newton: inertia term as M / (β h)², i.e. (1/β² − 1) M/h² added
            let add_inertia = |s: &mut Self, hbb: &mut [f64], bodies: &[JointBody<R>], f: f64| {
                if f == 0.0 {
                    return;
                }
                for d in 0..s.part.len() {
                    for r in 0..3 {
                        let sl = s.slot(d as u32, d as u32, r, r);
                        s.vals[sl] += f * s.mass[d] * inv_h2;
                    }
                }
                for (bi, b) in bodies.iter().enumerate() {
                    let iw = b.world_inertia();
                    for k in 0..3 {
                        let r = 6 * bi + k;
                        hbb[r * 6 * nb + r] += f * b.mass * inv_h2;
                        let r = 6 * bi + 3 + k;
                        hbb[r * 6 * nb + r] += f * iw[k][k] * inv_h2;
                    }
                }
            };
            if kinetic {
                add_inertia(self, &mut hbb, &*bodies, 1.0 / (beta * beta) - 1.0);
            }
            loop {
                // solve H d = −g
                for (s, g) in self.step.iter_mut().zip(self.grad.iter()) {
                    *s = -*g;
                }
                self.indefinite = false;
                if nb == 0 {
                    match self.options.linear {
                        Linear::Cholesky => self.solve_direct(),
                        Linear::Pcg { max_iters, rel_tol } => self.solve_pcg(max_iters, rel_tol),
                    }
                } else {
                    self.solve_direct_joint(nb, &gb, &hbb, &hcb, &mut db);
                }
                if !(kinetic && self.indefinite) {
                    break;
                }
                let nbeta = 0.5 * beta;
                add_inertia(
                    self,
                    &mut hbb,
                    &*bodies,
                    1.0 / (nbeta * nbeta) - 1.0 / (beta * beta),
                );
                beta = nbeta;
                self.stats.kinetic_retries += 1;
            }
            let tls = std::time::Instant::now();
            self.stats.t_linear += (tls - tl).as_secs_f64();
            if self.indefinite {
                // exact membrane Hessian not positive definite here: re-assemble projected
                // for this and the next 3 iterations
                filter = true;
                countdown = 3;
                continue;
            }
            let cuts0 = self.stats.line_search_cuts;
            let exact_iter = self.options.hessian == MembraneHessian::Exact && !filter;
            // line search on E
            let mut gd: f64 = self
                .grad
                .iter()
                .zip(self.step.iter())
                .map(|(g, s)| g * s)
                .sum();
            for k in 0..6 * nb {
                gd += gb[k] * db[k];
            }
            let e_bodies: f64 = bodies
                .iter()
                .map(|b| b.energy(&self.x, &self.part, &radius, dhat, inv_h2))
                .sum();
            let mut alpha: f64 = 1.0;
            let mut ccd_cap: f64 = 1.0;
            // conservative contact step bound: along a linear motion a pair's distance drops by
            // at most the sum of its two sides' largest displacements, so a step within 0.8 of
            // the current gap cannot reach zero (no root finding)
            if !sp.is_empty() {
                let disp = |i: u32| {
                    let dk = self.dof[i as usize];
                    if dk == NONE {
                        0.0
                    } else {
                        let k = 3 * dk as usize;
                        norm([self.step[k], self.step[k + 1], self.step[k + 2]])
                    }
                };
                let mut amax: f64 = 1.0;
                for q in &sp {
                    let pts = q.v.map(|i| self.x[i as usize]);
                    let gap = pair_distance(q.ee, pts).0 - q.thick;
                    let (s1, s2) = if q.ee {
                        (
                            disp(q.v[0]).max(disp(q.v[1])),
                            disp(q.v[2]).max(disp(q.v[3])),
                        )
                    } else {
                        (
                            disp(q.v[0]),
                            disp(q.v[1]).max(disp(q.v[2])).max(disp(q.v[3])),
                        )
                    };
                    let rate = s1 + s2;
                    if rate > 0.0 && gap > 0.0 {
                        amax = amax.min(0.8 * gap / rate);
                    }
                }
                if amax < 1.0 {
                    self.stats.ccd_limited += 1;
                    alpha = amax;
                }
                ccd_cap = amax;
            }
            let mut accepted = false;
            for _ls in 0..40 {
                self.xtrial.copy_from_slice(&self.x);
                for (d, &pi) in self.part.iter().enumerate() {
                    let s = [self.step[3 * d], self.step[3 * d + 1], self.step[3 * d + 2]];
                    self.xtrial[pi as usize] = add(self.x[pi as usize], scale(s, alpha));
                }
                for (bi, b) in bodies.iter_mut().enumerate() {
                    b.set_trial(&db[6 * bi..6 * bi + 6], alpha);
                }
                if !self.options.line_search && nb == 0 {
                    accepted = true;
                    break;
                }
                let mut de = self.energy_change(model, inv_h2);
                for dm in &damped {
                    de += dm.eval(&self.xtrial, &xs0).0 - dm.eval(&self.x, &xs0).0;
                }
                for q in &sp {
                    let e = |x: &[V]| {
                        let pts = q.v.map(|i| x[i as usize]);
                        let de = pair_distance(q.ee, pts).0 - q.thick;
                        if de <= 0.0 {
                            f64::INFINITY
                        } else {
                            q.kappa * barrier(de, dhat).0
                        }
                    };
                    de += e(&self.xtrial) - e(&self.x);
                }
                if !oc.is_empty() {
                    let mut e_new = 0.0;
                    let mut e_old = 0.0;
                    for c in &oc {
                        let d = c.d as usize;
                        let i = self.part[d] as usize;
                        e_new += obs_energy(
                            c,
                            obstacles[c.o as usize],
                            self.xtrial[i],
                            xn[d],
                            radius[i],
                            dhat,
                            h,
                            epsh,
                        );
                        e_old += obs_energy(
                            c,
                            obstacles[c.o as usize],
                            self.x[i],
                            xn[d],
                            radius[i],
                            dhat,
                            h,
                            epsh,
                        );
                    }
                    de += e_new - e_old;
                }
                if nb > 0 {
                    let mut e_t = 0.0;
                    for b in bodies.iter() {
                        e_t += b.energy_trial(&self.xtrial, &self.part, &radius, dhat, inv_h2);
                    }
                    de += e_t - e_bodies;
                }
                // Armijo; a full step whose predicted decrease is at the rounding floor of the
                // energy terms is taken as is (the gradient is then converged in practice)
                let floor = 1e-14 * self.e_elem.iter().map(|e| e.abs()).sum::<f64>();
                if de.is_finite() && (de <= 1e-4 * alpha * gd || (alpha == 1.0 && -gd <= floor)) {
                    accepted = true;
                    break;
                }
                alpha *= 0.5;
                self.stats.line_search_cuts += 1;
            }
            self.stats.t_line_search += tls.elapsed().as_secs_f64();
            let mut maxd: f64 = 0.0;
            if accepted {
                for d in 0..self.part.len() {
                    let s = [self.step[3 * d], self.step[3 * d + 1], self.step[3 * d + 2]];
                    maxd = maxd.max(alpha * norm(s));
                }
                std::mem::swap(&mut self.x, &mut self.xtrial);
                for (bi, b) in bodies.iter_mut().enumerate() {
                    b.accept();
                    let reach = b.reach();
                    maxd = maxd.max(alpha * norm([db[6 * bi], db[6 * bi + 1], db[6 * bi + 2]]));
                    maxd = maxd.max(
                        alpha * reach * norm([db[6 * bi + 3], db[6 * bi + 4], db[6 * bi + 5]]),
                    );
                }
            }
            last = maxd / h;
            if let Ok(r) = std::env::var("NEWTON_TRACE") {
                // NEWTON_TRACE=from:to (solve numbers)
                let mut it = r.split(':').map(|v| v.parse::<u64>().unwrap_or(0));
                let (lo, hi) = (it.next().unwrap_or(0), it.next().unwrap_or(2));
                if (lo..=hi).contains(&self.stats.solves) {
                    let nact = oc
                        .iter()
                        .filter(|c| {
                            let i = self.part[c.d as usize] as usize;
                            obs_query(obstacles[c.o as usize], self.x[i]).0 - radius[i] < dhat
                        })
                        .count();
                    // where the largest step is: particle, its obstacle gap and its contact
                    let (mut arg, mut big) = (0usize, 0.0f64);
                    for d in 0..self.part.len() {
                        let sn =
                            norm([self.step[3 * d], self.step[3 * d + 1], self.step[3 * d + 2]]);
                        if sn > big {
                            big = sn;
                            arg = d;
                        }
                    }
                    let pi = self.part[arg] as usize;
                    let gap = obstacles
                        .iter()
                        .map(|o| obs_query(*o, self.x[pi]).0 - radius[pi])
                        .fold(f64::INFINITY, f64::min);
                    let incand = oc.iter().any(|c| c.d as usize == arg);
                    eprintln!(
                        "solve {} it {_it}: exact {exact_iter} alpha {alpha:.3e} ccd_cap {ccd_cap:.3e} step/h {last:.3e} decrement(gd) {gd:.3e} cuts {} active obstacle contacts {nact} | argmax p{pi} gap {gap:.3e} cand {incand} step {:?}",
                        self.stats.solves, self.stats.line_search_cuts,
                        [self.step[3 * arg], self.step[3 * arg + 1], self.step[3 * arg + 2]].map(|v| (v * 1e9).round() / 1e9)
                    );
                }
            }
            // a cut or failed step under the exact Hessian: the next iteration is filtered
            filter = self.options.hessian == MembraneHessian::Exact
                && (self.stats.line_search_cuts > cuts0 || !accepted || countdown > 0);
            countdown = countdown.saturating_sub(1);
            if kinetic {
                if alpha < 0.3 {
                    beta *= 0.5;
                } else if alpha > 0.9 {
                    beta = (2.0 * beta).min(1.0);
                }
            }
            if !accepted && exact_iter {
                continue;
            }
            let step_converged = self.options.accel_tol <= 0.0 && last <= self.options.tol;
            if !accepted || step_converged {
                converged = step_converged;
                break;
            }
        }
        if !converged {
            self.stats.unconverged += 1;
        }
        self.stats.last_residual_v = last;
        let mut ec = 0.0;
        for b in bodies.iter() {
            ec += b.barrier_energy(&self.x, &self.part, &radius, dhat, b.p, b.q);
        }
        for c in &oc {
            let i = self.part[c.d as usize] as usize;
            let dd = obs_query(obstacles[c.o as usize], self.x[i]).0 - radius[i];
            ec += if dd <= 0.0 {
                f64::INFINITY
            } else {
                c.kappa * barrier(dd, dhat).0
            };
        }
        for q in &sp {
            let pts = q.v.map(|i| self.x[i as usize]);
            let de = pair_distance(q.ee, pts).0 - q.thick;
            ec += if de <= 0.0 {
                f64::INFINITY
            } else {
                q.kappa * barrier(de, dhat).0
            };
        }
        self.stats.contact_energy = ec;
        for &pi in &self.part {
            let p = self.x[pi as usize];
            model.x.set(pi as usize, V3::from_f64([p[0], p[1], p[2]]));
        }
    }

    /// Joint linear solve by block elimination (see `solve_joint`). On entry `self.step` holds
    /// −g_cloth; `gb` the bodies' gradient, `hbb` their dense Hessian, `hcb` the cloth–body
    /// coupling blocks. On return `self.step` and `db` hold the Newton step.
    fn solve_direct_joint(
        &mut self,
        nb: usize,
        gb: &[f64],
        hbb: &[f64],
        hcb: &[(u32, usize, [[f64; 6]; 3])],
        db: &mut [f64],
    ) {
        let nd3 = 3 * self.part.len();
        let nc = 1 + 6 * nb;
        if nd3 == 0 {
            let m6 = 6 * nb;
            let mut aug = vec![0.0; m6 * (m6 + 1)];
            for r in 0..m6 {
                for c in 0..m6 {
                    aug[r * (m6 + 1) + c] = hbb[r * m6 + c];
                }
                aug[r * (m6 + 1) + m6] = -gb[r];
            }
            db.copy_from_slice(&gauss_solve(&mut aug, m6));
            return;
        }
        let mut rhs = vec![0.0; nd3 * nc];
        rhs[..nd3].copy_from_slice(&self.step);
        for (d, bi, blk) in hcb {
            for a in 0..3 {
                for c in 0..6 {
                    rhs[(1 + 6 * bi + c) * nd3 + 3 * *d as usize + a] += blk[a][c];
                }
            }
        }
        let symbolic = self.symbolic.as_ref().expect("symbolic");
        let sym =
            SymbolicSparseColMatRef::new_checked(nd3, nd3, &self.col_ptr, None, &self.row_idx);
        let a = SparseColMatRef::new(sym, &self.vals);
        let req = symbolic
            .factorize_numeric_llt_scratch::<f64>(Par::Seq, Default::default())
            .or(symbolic.solve_in_place_scratch::<f64>(nc, Par::Seq));
        let mut mem = MemBuffer::new(req);
        // positive definite in exact arithmetic; if rounding makes a pivot non-positive (barrier
        // terms many orders above the rest), retry with a growing diagonal shift
        let dmax = (0..nd3)
            .map(|c| self.vals[self.col_ptr[c + 1] - 1].abs())
            .fold(0.0, f64::max);
        let mut shift = 0.0;
        let mut vals_shifted = self.vals.clone();
        let llt = loop {
            if shift > 0.0 {
                vals_shifted.copy_from_slice(&self.vals);
                for c in 0..nd3 {
                    vals_shifted[self.col_ptr[c + 1] - 1] += shift;
                }
                self.stats.shifted_factorisations += 1;
            }
            let a = SparseColMatRef::new(sym, &vals_shifted);
            let r = symbolic.factorize_numeric_llt::<f64>(
                &mut self.l_vals,
                a,
                Side::Upper,
                LltRegularization::default(),
                Par::Seq,
                MemStack::new(&mut mem),
                Default::default(),
            );
            if r.is_err() && self.strict_pd {
                self.indefinite = true;
                return;
            }
            if r.is_ok() || shift > dmax {
                break r.expect("system matrix is positive definite");
            }
            shift = if shift == 0.0 {
                1e-12 * dmax
            } else {
                shift * 100.0
            };
        };
        let _ = a;
        let y = MatMut::from_column_major_slice_mut(&mut rhs, nd3, nc);
        llt.solve_in_place_with_conj(Conj::No, y, Par::Seq, MemStack::new(&mut mem));
        // Schur complement S = H_bb − H_cbᵀ Y_b, r = −g_b − H_cbᵀ Y_0
        let m6 = 6 * nb;
        let mut aug = vec![0.0; m6 * (m6 + 1)];
        for r in 0..m6 {
            for c in 0..m6 {
                aug[r * (m6 + 1) + c] = hbb[r * m6 + c];
            }
            aug[r * (m6 + 1) + m6] = -gb[r];
        }
        for (d, bi, blk) in hcb {
            for a in 0..3 {
                let row = 3 * *d as usize + a;
                for c in 0..6 {
                    let rr = 6 * bi + c;
                    let hv = blk[a][c];
                    for cc in 0..m6 {
                        aug[rr * (m6 + 1) + cc] -= hv * rhs[(1 + cc) * nd3 + row];
                    }
                    aug[rr * (m6 + 1) + m6] -= hv * rhs[row];
                }
            }
        }
        let sol = gauss_solve(&mut aug, m6);
        db.copy_from_slice(&sol);
        for row in 0..nd3 {
            let mut v = rhs[row];
            for (k, dbk) in db.iter().enumerate() {
                v -= rhs[(1 + k) * nd3 + row] * dbk;
            }
            self.step[row] = v;
        }
    }

    fn solve_direct(&mut self) {
        let nd3 = 3 * self.part.len();
        let symbolic = self.symbolic.as_ref().expect("symbolic");
        let sym =
            SymbolicSparseColMatRef::new_checked(nd3, nd3, &self.col_ptr, None, &self.row_idx);
        let a = SparseColMatRef::new(sym, &self.vals);
        let mem = self.mem.as_mut().expect("workspace");
        let _ = a;
        // positive definite in exact arithmetic; on a rounding-induced non-positive pivot,
        // retry with a growing diagonal shift (counted in the stats)
        let dmax = (0..nd3)
            .map(|c| self.vals[self.col_ptr[c + 1] - 1].abs())
            .fold(0.0, f64::max);
        let mut shift = 0.0;
        let mut vals_shifted = std::borrow::Cow::Borrowed(&self.vals[..]);
        let llt = loop {
            let a = SparseColMatRef::new(sym, &vals_shifted);
            let r = symbolic.factorize_numeric_llt::<f64>(
                &mut self.l_vals,
                a,
                Side::Upper,
                LltRegularization::default(),
                Par::Seq,
                MemStack::new(mem),
                Default::default(),
            );
            match r {
                Ok(l) => break l,
                Err(_) if self.strict_pd => {
                    self.indefinite = true;
                    return;
                }
                Err(e) => {
                    if shift > dmax {
                        panic!("system matrix is positive definite: {e:?}");
                    }
                    shift = if shift == 0.0 {
                        1e-12 * dmax
                    } else {
                        shift * 100.0
                    };
                    let mut v = self.vals.clone();
                    for c in 0..nd3 {
                        v[self.col_ptr[c + 1] - 1] += shift;
                    }
                    vals_shifted = std::borrow::Cow::Owned(v);
                    self.stats.shifted_factorisations += 1;
                }
            }
        };
        let rhs = MatMut::from_column_major_slice_mut(&mut self.step, nd3, 1);
        llt.solve_in_place_with_conj(Conj::No, rhs, Par::Seq, MemStack::new(mem));
    }

    /// y = A x with the upper-triangle storage.
    fn matvec(col_ptr: &[usize], row_idx: &[usize], vals: &[f64], x: &[f64], y: &mut [f64]) {
        y.iter_mut().for_each(|v| *v = 0.0);
        for c in 0..x.len() {
            for k in col_ptr[c]..col_ptr[c + 1] {
                let r = row_idx[k];
                let v = vals[k];
                y[r] += v * x[c];
                if r != c {
                    y[c] += v * x[r];
                }
            }
        }
    }

    fn solve_pcg(&mut self, max_iters: usize, rel_tol: f64) {
        let nd = self.part.len();
        // 3×3 diagonal blocks, inverted
        for d in 0..nd {
            let mut b = [[0.0; 3]; 3];
            for (r, br) in b.iter_mut().enumerate() {
                for (c, v) in br.iter_mut().enumerate() {
                    let (a, bb) = if r <= c { (r, c) } else { (c, r) };
                    *v = self.vals[self.slot(d as u32, d as u32, a, bb)];
                }
            }
            self.bj[d] = inv3(&b);
        }
        let rhs = std::mem::take(&mut self.step);
        let mut x = vec![0.0; rhs.len()];
        self.r.copy_from_slice(&rhs);
        let bnorm = rhs.iter().map(|v| v * v).sum::<f64>().sqrt();
        if bnorm == 0.0 {
            self.step = x;
            return;
        }
        let apply = |bj: &[[[f64; 3]; 3]], r: &[f64], z: &mut [f64]| {
            for (d, m) in bj.iter().enumerate() {
                for i in 0..3 {
                    z[3 * d + i] =
                        m[i][0] * r[3 * d] + m[i][1] * r[3 * d + 1] + m[i][2] * r[3 * d + 2];
                }
            }
        };
        apply(&self.bj, &self.r, &mut self.z);
        self.pv.copy_from_slice(&self.z);
        let mut rz: f64 = self.r.iter().zip(&self.z).map(|(a, b)| a * b).sum();
        for _ in 0..max_iters {
            self.stats.cg_iters += 1;
            Self::matvec(
                &self.col_ptr,
                &self.row_idx,
                &self.vals,
                &self.pv,
                &mut self.ap,
            );
            let pap: f64 = self.pv.iter().zip(&self.ap).map(|(a, b)| a * b).sum();
            if pap <= 0.0 {
                if self.strict_pd {
                    self.indefinite = true;
                    self.step = x;
                    return;
                }
                break;
            }
            let a = rz / pap;
            for i in 0..x.len() {
                x[i] += a * self.pv[i];
                self.r[i] -= a * self.ap[i];
            }
            let rn = self.r.iter().map(|v| v * v).sum::<f64>().sqrt();
            if rn <= rel_tol * bnorm {
                break;
            }
            apply(&self.bj, &self.r, &mut self.z);
            let rz2: f64 = self.r.iter().zip(&self.z).map(|(a, b)| a * b).sum();
            let beta = rz2 / rz;
            rz = rz2;
            for i in 0..x.len() {
                self.pv[i] = self.z[i] + beta * self.pv[i];
            }
        }
        self.step = x;
    }
}

fn inv3(m: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let c = |r: usize, s: usize| {
        let (r1, r2) = ((r + 1) % 3, (r + 2) % 3);
        let (s1, s2) = ((s + 1) % 3, (s + 2) % 3);
        m[r1][s1] * m[r2][s2] - m[r1][s2] * m[r2][s1]
    };
    let det = m[0][0] * c(0, 0) + m[0][1] * c(0, 1) + m[0][2] * c(0, 2);
    let mut o = [[0.0; 3]; 3];
    for (r, orow) in o.iter_mut().enumerate() {
        for (s, v) in orow.iter_mut().enumerate() {
            *v = c(s, r) / det;
        }
    }
    o
}

/// Total plate-bending energy of the model's [`TriBend`] elements at its current positions
/// (diagnostics and derivation checks).
pub fn tribend_energy<R: Real>(model: &Model<R>) -> f64 {
    let x: Vec<V> = (0..model.n()).map(|i| v3(model.x.get(i))).collect();
    model
        .tribends
        .iter()
        .map(|t| tribend_local(t, &x, &model.kinematic, Want::Energy).e)
        .sum()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Finite-difference check of every element's gradient against its energy.
    #[test]
    fn element_gradients_match_finite_differences() {
        use crate::material::{Fabric, Solid};
        use crate::mesh::{ClothMesh, Frame, TetMesh};
        use crate::model::{ClothOptions, SceneBuilder};
        let mut b = SceneBuilder::new();
        b.add_cloth(
            &ClothMesh::grid(0.2, 0.2, 4, 4, Frame::horizontal([0.0, 0.0, 0.0])),
            &Fabric::cotton(),
            &ClothOptions::default(),
        );
        b.add_solid(
            &TetMesh::block([0.0, 0.0, 1.0], [0.1, 0.1, 0.1], [1, 1, 1]),
            &Solid::rubber(),
            "s",
        );
        let model = b.build::<f64>();
        let n = model.n();
        // a deterministic deformation
        let mut x: Vec<V> = (0..n)
            .map(|i| {
                let p = v3(model.x.get(i));
                let t = i as f64;
                [
                    p[0] * 1.01 + 1e-3 * (t * 1.3).sin(),
                    p[1] * 0.99 + 1e-3 * (t * 0.7).cos(),
                    p[2] + 2e-3 * (t * 2.1).sin(),
                ]
            })
            .collect();
        let mut check = |name: &str, f: &dyn Fn(&[V]) -> Local| {
            let l = f(&x);
            for a in 0..l.n {
                let vi = l.ids[a] as usize;
                for r in 0..3 {
                    let h = 1e-7;
                    let x0 = x[vi][r];
                    x[vi][r] = x0 + h;
                    let ep = f(&x).e;
                    x[vi][r] = x0 - h;
                    let em = f(&x).e;
                    x[vi][r] = x0;
                    let fd = (ep - em) / (2.0 * h);
                    let g = l.g[a][r];
                    assert!(
                        (fd - g).abs() <= 1e-5 * g.abs().max(1e-3 * l.e.abs().max(1e-12)) + 1e-9,
                        "{name}: vertex {a} comp {r}: analytic {g:e}, finite difference {fd:e}"
                    );
                }
            }
        };
        let m0 = model.membranes.items[3];
        check("membrane", &|x| membrane_local(&m0, x, Want::GaussNewton));
        let b0 = model.tribends[4];
        let kin = vec![false; n];
        check("tribend", &|x| {
            tribend_local(&b0, x, &kin, Want::GaussNewton)
        });
        let t0 = model.tets.items[1];
        check("tet", &|x| tet_local(&t0, x, Want::GaussNewton));
    }

    /// The exact (unprojected) membrane Hessian is the derivative of the gradient, in
    /// compression and in tension.
    #[test]
    fn membrane_exact_hessian_matches_finite_differences() {
        use crate::material::Fabric;
        use crate::mesh::{ClothMesh, Frame};
        use crate::model::{ClothOptions, SceneBuilder};
        let mut b = SceneBuilder::new();
        b.add_cloth(
            &ClothMesh::grid(0.2, 0.2, 4, 4, Frame::horizontal([0.0, 0.0, 0.0])),
            &Fabric::cotton(),
            &ClothOptions::default(),
        );
        let model = b.build::<f64>();
        for (sx, sy) in [(0.93, 0.97), (1.04, 1.02), (0.95, 1.03)] {
            let x: Vec<V> = (0..model.n())
                .map(|i| {
                    let p = v3(model.x.get(i));
                    let t = i as f64;
                    [
                        p[0] * sx + 1e-3 * (t * 1.3).sin(),
                        p[1] * sy + 1e-3 * (t * 0.7).cos(),
                        p[2] + 4e-3 * (t * 2.1).sin(),
                    ]
                })
                .collect();
            let m0 = model.membranes.items[3];
            let l = membrane_local(&m0, &x, Want::Exact);
            let hmax = (0..9).map(|r| l.h[r * S + r].abs()).fold(0.0, f64::max);
            for b in 0..3 {
                for q in 0..3 {
                    let vi = l.ids[b] as usize;
                    let eps = 1e-7;
                    let mut xp = x.clone();
                    let mut xm = x.clone();
                    xp[vi][q] += eps;
                    xm[vi][q] -= eps;
                    let gp = membrane_local(&m0, &xp, Want::Exact).g;
                    let gm = membrane_local(&m0, &xm, Want::Exact).g;
                    for a in 0..3 {
                        for r in 0..3 {
                            let fd = (gp[a][r] - gm[a][r]) / (2.0 * eps);
                            let an = l.h[(3 * a + r) * S + 3 * b + q];
                            assert!(
                                (fd - an).abs() <= 1e-5 * hmax,
                                "stretch ({sx},{sy}) H[{a}{r},{b}{q}]: analytic {an:e}, finite difference {fd:e}"
                            );
                        }
                    }
                }
            }
        }
    }
}
