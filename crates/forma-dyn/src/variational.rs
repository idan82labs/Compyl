//! Lie-group variational integrator ([`crate::model::Integrator::Variational`]).
//!
//! # Discrete mechanics
//!
//! The configuration space is the product of the joints' groups: `ℝ` for hinges and slides,
//! `SO(3)` for balls, `ℝ³ × SO(3)` for free joints. The increment over a step is the one every
//! integrator of this crate uses, `q_{k+1} = q_k ⊕ hξ_k` ([`crate::forward::integrate_pos`]):
//! additive for hinges, slides and free-joint translation (world axes), and `R_{k+1} =
//! R_k exp(hξ̂)` for rotations (body axes). `ξ_k ∈ ℝ^nv` is the discrete velocity, in the same
//! (left-trivialised) coordinates as `qvel`.
//!
//! The discrete Lagrangian is the trapezoidal rule along that increment (Marsden & West,
//! *Discrete mechanics and variational integrators*, Acta Numerica 2001, §2–3; on Lie groups:
//! Lee, Leok & McClamroch, 2007; Bou-Rabee & Marsden, 2009):
//!
//! `L_d(q_k, q_{k+1}) = (h/2)·[T(q_k, ξ_k) + T(q_{k+1}, ξ_k)] − (h/2)·[V(q_k) + V(q_{k+1})]`
//!
//! with `T(q, ξ) = ½ ξᵀM(q)ξ`. Gravity and joint/tendon springs form `V`; every other force
//! (dampers, actuators, applied forces, constraint forces) enters as a discrete
//! Lagrange–d'Alembert force `F⁻ = F⁺ = (h/2)·τ_k`, held at its value at the step's start
//! (controls and applied forces are held over a step, as in MuJoCo), except the dof dampers,
//! which are trapezoidal: `F⁺` carries `−D q̇_{k+1}`, solved for with `M(q_{k+1}) + (h/2)D`
//! in step 3. In position–momentum form, with the left-trivialised momentum `p = M(q) q̇`:
//!
//! 1. Solve for `ξ`: `B_lᵀ(hξ)·M̄ξ = p_k + (h/2)·[T_q(q_k, ξ) + c(q_k) + τ_k]`, where
//!    `M̄ = ½(M(q_k) + M(q_k ⊕ hξ))`, `c = −∂V/∂q`, and `T_q(q, ξ)` is the trivialised
//!    derivative of `T` in `q` at fixed `ξ`.
//! 2. `q_{k+1} = q_k ⊕ hξ`.
//! 3. `p_{k+1} = B_rᵀ(hξ)·M̄ξ + (h/2)·[T_q(q_{k+1}, ξ) + c(q_{k+1}) + τ_k]`, and
//!    `q̇_{k+1} = M(q_{k+1})⁻¹ p_{k+1}`.
//!
//! `B_l` and `B_r` are the identity except on rotational 3-blocks, where they are the inverse
//! left and right Jacobians of `SO(3)` at `hξ` (`log(exp(a) exp(φ)) ≈ φ + J_l⁻¹(φ)a`,
//! `log(exp(φ) exp(a)) ≈ φ + J_r⁻¹(φ)a`).
//!
//! # What it conserves
//!
//! `L_d` is invariant under rigid motions of a floating base (the increment is equivariant
//! and `T` is invariant), so by the discrete Noether theorem the momentum map
//! `J(q, p)` — the spatial momentum of each free tree — is conserved **exactly** whenever the
//! forces `τ` have no component along the symmetry (internal joint torques, joint dampers,
//! loop-closure forces). Exact means: up to rounding and the tolerance of the solve in step 1,
//! which is iterated to a few ulps. The method is symplectic, second order and symmetric; its
//! energy error stays bounded over long runs instead of drifting (backward error analysis,
//! Hairer, Lubich & Wanner, *Geometric Numerical Integration*, ch. IX).
//!
//! # Trivialised derivative of the kinetic energy
//!
//! With every spatial quantity in one frame, varying dof `i` moves the motion subspaces it
//! carries by `∂S_j/∂q_i = S_i × S_j` and the inertias it carries by
//! `∂I_b/∂q_i = S_i ×* I_b − I_b S_i ×`. The two contributions cancel except for one term:
//!
//! `∂T/∂q_i = −(S_i × U_i) · Σ_{b ∈ subtree} I_b V_b`
//!
//! where `V_b` are the body velocities for `ξ` and `U_i` is the velocity of the frame that dof
//! `i` moves relative to (the parent body's, plus the joints earlier in the same body, plus a
//! free joint's own translation for its rotational dofs). Checked against finite differences
//! in `tests/variational.rs`.
//!
//! # Constraints
//!
//! Equality constraints `g(q) = 0` enter the discrete action with multipliers, which gives the
//! RATTLE-type constrained variational integrator (Marsden & West §3.5; Leyendecker, Marsden &
//! Ortiz, ZAMM 2008): step 1 gains `+ J(q_k)ᵀλ` with `λ` chosen so that `g(q_{k+1}) = 0`, and
//! step 3 gains `+ J(q_{k+1})ᵀμ` with `μ` chosen so that `J(q_{k+1}) q̇_{k+1} = 0`. Both are
//! solved to rounding (Newton in `λ` inside the fixed-point iteration of step 1; a direct
//! solve for `μ`). The method stays symplectic, and loop-closure forces, being internal, keep
//! the momentum map exact. Joint and tendon limits are not part of the discrete action: they
//! act only through the hard post-step projection (an inelastic stop), as for RK4.

use crate::data::Data;
use crate::math::{self, V3};
use crate::model::{JointType, Model};
use crate::smooth;
use crate::spatial::{add6, cross_motion, dot6, mul_inert_vec, scl6, Force, Motion};

/// Workspace of the variational step (sized on first use).
#[derive(Clone, Debug, Default)]
pub struct VarWork {
    p: Vec<f64>,
    xi: Vec<f64>,
    xi_new: Vec<f64>,
    rhs0: Vec<f64>,
    b: Vec<f64>,
    tq: Vec<f64>,
    tau: Vec<f64>,
    damp0: Vec<f64>,
    c: Vec<f64>,
    qpos0: Vec<f64>,
    qm0: Vec<f64>,
    mbar: Vec<f64>,
    mbar_di: Vec<f64>,
    cdof0: Vec<Motion>,
    cinert0: Vec<[f64; 10]>,
    cvel: Vec<Motion>,
    s: Vec<Force>,
    sg: Vec<Force>,
    u: Vec<Motion>,
    g: Vec<f64>,
    j0: Vec<f64>,
    j1: Vec<f64>,
    lambda: Vec<f64>,
    lzero: Vec<f64>,
    rhs: Vec<f64>,
    cols: Vec<f64>,
    amat: Vec<f64>,
    /// Largest equality residual at the last Newton step of the step's solve.
    pub gres: f64,
    /// Fixed-point iterations of the last step's implicit solve.
    pub iters: usize,
    /// Largest change of `ξ` in the last iteration, relative to `max|ξ|`.
    pub last_change: f64,
}

/// Maximum fixed-point iterations of step 1.
const MAX_ITERS: usize = 60;

impl VarWork {
    fn ensure(&mut self, m: &Model) {
        let (nv, nb, nq, nc) = (m.nv, m.nbody(), m.nq, m.nc());
        if self.p.len() == nv && self.cvel.len() == nb && self.qpos0.len() == nq {
            return;
        }
        let z = |n: usize| vec![0.0; n];
        self.p = z(nv);
        self.xi = z(nv);
        self.xi_new = z(nv);
        self.rhs0 = z(nv);
        self.b = z(nv);
        self.tq = z(nv);
        self.tau = z(nv);
        self.damp0 = z(nv);
        self.c = z(nv);
        self.qpos0 = z(nq);
        self.qm0 = z(nc);
        self.mbar = z(nc);
        self.mbar_di = z(nv);
        self.cdof0 = vec![[0.0; 6]; nv];
        self.cinert0 = vec![[0.0; 10]; nb];
        self.cvel = vec![[0.0; 6]; nb];
        self.s = vec![[0.0; 6]; nb];
        self.sg = vec![[0.0; 6]; nb];
        self.u = vec![[0.0; 6]; nv];
        self.rhs = z(nv);
    }
}

/// `∂T/∂q` at fixed `ξ` (trivialised), for the motion subspaces `cdof` and inertias `cinert`
/// of one configuration; also the generalised gravity force at that configuration in `grav`
/// when given.
#[expect(
    clippy::too_many_arguments,
    reason = "the per-configuration arrays and the workspace are passed separately"
)]
fn kinetic_dq_raw(
    m: &Model,
    cdof: &[Motion],
    cinert: &[[f64; 10]],
    xi: &[f64],
    cvel: &mut [Motion],
    s: &mut [Force],
    sg: &mut [Force],
    u: &mut [Motion],
    out: &mut [f64],
    grav: Option<&mut [f64]>,
) {
    let nb = m.nbody();
    cvel[0] = [0.0; 6];
    let g = m.opt.gravity;
    let a0: Motion = if m.opt.disable.gravity {
        [0.0; 6]
    } else {
        [0.0, 0.0, 0.0, -g[0], -g[1], -g[2]]
    };
    for i in 1..nb {
        let b = &m.bodies[i];
        let mut v = cvel[b.parent];
        for jid in b.jntadr..b.jntadr + b.jntnum {
            let j = &m.joints[jid];
            let da = j.dofadr;
            let (groups, sizes): (usize, usize) = match j.jtype {
                JointType::Free => (2, 3),
                JointType::Ball => (1, 3),
                _ => (1, 1),
            };
            for gi in 0..groups {
                let a = da + gi * sizes;
                let mut dv = [0.0; 6];
                for k in a..a + sizes {
                    u[k] = v;
                    dv = add6(&dv, &scl6(&cdof[k], xi[k]));
                }
                v = add6(&v, &dv);
            }
        }
        cvel[i] = v;
        s[i] = mul_inert_vec(&cinert[i], &v);
        sg[i] = mul_inert_vec(&cinert[i], &a0);
    }
    s[0] = [0.0; 6];
    sg[0] = [0.0; 6];
    for i in (1..nb).rev() {
        let p = m.bodies[i].parent;
        if p > 0 {
            let (si, gi) = (s[i], sg[i]);
            s[p] = add6(&s[p], &si);
            sg[p] = add6(&sg[p], &gi);
        }
    }
    for k in 0..m.nv {
        let b = m.dofs[k].body;
        out[k] = -dot6(&s[b], &cross_motion(&cdof[k], &u[k]));
    }
    if let Some(gr) = grav {
        for k in 0..m.nv {
            gr[k] = -dot6(&cdof[k], &sg[m.dofs[k].body]);
        }
    }
}

/// `∂T/∂q` (trivialised, at fixed velocity `xi`) at the configuration of `d` (its position
/// stage must be current). Exposed for tests.
pub fn kinetic_dq(m: &Model, d: &Data, xi: &[f64], out: &mut [f64]) {
    let nb = m.nbody();
    let (mut cvel, mut s, mut sg) = (vec![[0.0; 6]; nb], vec![[0.0; 6]; nb], vec![[0.0; 6]; nb]);
    let mut u = vec![[0.0; 6]; m.nv];
    kinetic_dq_raw(
        m, &d.cdof, &d.cinert, xi, &mut cvel, &mut s, &mut sg, &mut u, out, None,
    );
}

fn skew_sq_apply(phi: &V3, x: &V3, a: f64, b: f64) -> V3 {
    // (I + a[φ]× + b[φ]×²) x
    let px = math::cross(phi, x);
    let ppx = math::cross(phi, &px);
    [
        x[0] + a * px[0] + b * ppx[0],
        x[1] + a * px[1] + b * ppx[1],
        x[2] + a * px[2] + b * ppx[2],
    ]
}

/// `J_r(φ) x` (right Jacobian of `SO(3)`).
fn jr_apply(phi: &V3, x: &V3) -> V3 {
    let t2 = math::dot3(phi, phi);
    let t = t2.sqrt();
    // (1 − cos t)/t² = 2 sin²(t/2)/t² has no cancellation; (t − sin t)/t³ uses its series
    // below 0.1 (next term ≈ 2.5e-16)
    let sh = math::sin(0.5 * t);
    let a = if t > 0.0 { -2.0 * sh * sh / t2 } else { -0.5 };
    let b = if t < 0.1 {
        1.0 / 6.0 - t2 * (1.0 / 120.0 - t2 * (1.0 / 5040.0 - t2 / 362_880.0))
    } else {
        (t - math::sin(t)) / (t2 * t)
    };
    skew_sq_apply(phi, x, a, b)
}

/// `J_l⁻¹(φ) x` (inverse left Jacobian of `SO(3)`).
fn jl_inv_apply(phi: &V3, x: &V3) -> V3 {
    let t2 = math::dot3(phi, phi);
    let t = t2.sqrt();
    // 1/t² − cot(t/2)/(2t): series below 0.1 (next term ≈ 1e-18), where the closed form
    // cancels
    let g = if t < 0.1 {
        1.0 / 12.0
            + t2 * (1.0 / 720.0
                + t2 * (1.0 / 30_240.0 + t2 * (1.0 / 1_209_600.0 + t2 / 47_900_160.0)))
    } else {
        1.0 / t2 - (1.0 + math::cos(t)) / (2.0 * t * math::sin(t))
    };
    skew_sq_apply(phi, x, -0.5, g)
}

/// Apply `f` to every rotational 3-block of `x` (balls, free-joint rotations), with `φ = h·ξ`
/// of that block.
fn rot_blocks(m: &Model, xi: &[f64], h: f64, x: &mut [f64], f: fn(&V3, &V3) -> V3) {
    for j in &m.joints {
        let a = match j.jtype {
            JointType::Free => j.dofadr + 3,
            JointType::Ball => j.dofadr,
            _ => continue,
        };
        let phi = [h * xi[a], h * xi[a + 1], h * xi[a + 2]];
        let y = f(&phi, &[x[a], x[a + 1], x[a + 2]]);
        x[a..a + 3].copy_from_slice(&y);
    }
}

/// Conservative generalised force `c(q) = −∂V/∂q` at the configuration of `d`: gravity (in
/// `grav`) plus joint and tendon springs. Requires the position stage.
fn conservative(m: &Model, d: &mut Data, grav: &[f64], out: &mut [f64]) {
    // springs only depend on positions; `passive` also writes dampers, which are not used here
    smooth::passive(m, d);
    for k in 0..m.nv {
        out[k] = grav[k] + d.qfrc_spring[k];
    }
}

/// Solve the dense `n × n` system `(a + μI) x = b` in place (partial pivoting), with
/// `μ = 1e-12·max|aᵢᵢ|`: redundant constraint rows (a planar loop's out-of-plane row) give
/// zero rows and columns, whose multipliers the shift sets to 0; elsewhere the shift only
/// slows the Newton iteration by a factor 1e-12. False if singular all the same.
fn dense_solve(a: &mut [f64], b: &mut [f64], n: usize) -> bool {
    let mu = 1e-12 * (0..n).fold(0.0f64, |x, i| x.max(a[i * n + i].abs()));
    for i in 0..n {
        a[i * n + i] += mu;
    }
    for k in 0..n {
        let p = (k..n)
            .max_by(|&x, &y| a[x * n + k].abs().total_cmp(&a[y * n + k].abs()))
            .unwrap_or(k);
        if a[p * n + k] == 0.0 || !a[p * n + k].is_finite() {
            return false;
        }
        if p != k {
            for c in 0..n {
                a.swap(k * n + c, p * n + c);
            }
            b.swap(k, p);
        }
        for r in k + 1..n {
            let f = a[r * n + k] / a[k * n + k];
            for c in k..n {
                a[r * n + c] -= f * a[k * n + c];
            }
            b[r] -= f * b[k];
        }
    }
    for k in (0..n).rev() {
        let mut v = b[k];
        for c in k + 1..n {
            v -= a[k * n + c] * b[c];
        }
        b[k] = v / a[k * n + k];
    }
    true
}

/// `out = r + Jᵀλ` (dense `J`, `n` rows).
fn add_jt(j: &[f64], lambda: &[f64], nv: usize, r: &[f64], out: &mut [f64]) {
    out.copy_from_slice(r);
    for (row, l) in lambda.iter().enumerate() {
        for (o, x) in out.iter_mut().zip(&j[row * nv..(row + 1) * nv]) {
            *o += x * l;
        }
    }
}

/// One variational step of length `h`. Expects [`crate::forward::forward`] already called at
/// the step's start (as the other integrators do).
pub fn step(m: &Model, d: &mut Data, h: f64) {
    let nv = m.nv;
    let mut w = std::mem::take(&mut d.var);
    w.ensure(m);
    // forces of the step's start that are not part of V, T or the equality constraints:
    // τ = qfrc_smooth + bias − springs (the acceleration-level constraint force is not used)
    for k in 0..nv {
        w.tau[k] = d.qfrc_smooth[k] + d.qfrc_bias[k] - d.qfrc_spring[k];
        // the dof-damper part of τ, `−D q̇_k`, is replaced in F⁺ by `−D q̇_{k+1}`
        w.damp0[k] = if m.opt.disable.damper {
            0.0
        } else {
            m.dofs[k].damping * d.qvel[k]
        };
    }
    w.qpos0.copy_from_slice(&d.qpos);
    w.qm0.copy_from_slice(&d.qm);
    w.cdof0.copy_from_slice(&d.cdof);
    w.cinert0.copy_from_slice(&d.cinert);
    smooth::mul_m(m, &d.qm, &d.qvel, &mut w.p);
    let (mut g, mut j0, mut j1) = (
        std::mem::take(&mut w.g),
        std::mem::take(&mut w.j0),
        std::mem::take(&mut w.j1),
    );
    let neq = crate::constraint::equality_rows(m, d, &mut g, &mut j0);
    w.lambda.clear();
    w.lambda.resize(neq, 0.0);
    // c(q_k) and the constant part of the right-hand side
    let mut grav = std::mem::take(&mut w.b);
    kinetic_dq_raw(
        m,
        &w.cdof0,
        &w.cinert0,
        &d.qvel,
        &mut w.cvel,
        &mut w.s,
        &mut w.sg,
        &mut w.u,
        &mut w.tq,
        Some(&mut grav),
    );
    let mut c = std::mem::take(&mut w.c);
    conservative(m, d, &grav, &mut c);
    for k in 0..nv {
        w.rhs0[k] = w.p[k] + 0.5 * h * (c[k] + w.tau[k]);
    }
    w.xi.copy_from_slice(&d.qvel);
    let mut iters = 0;
    let mut change = f64::INFINITY;
    let mut prev_change = f64::INFINITY;
    let mut rhs = std::mem::take(&mut w.rhs);
    let mut cols = std::mem::take(&mut w.cols);
    let mut amat = std::mem::take(&mut w.amat);
    w.gres = 0.0;
    while iters < MAX_ITERS {
        iters += 1;
        // r = rhs0 + (h/2) T_q(q_k, ξ); M̄ at q_k ⊕ hξ
        kinetic_dq_raw(
            m,
            &w.cdof0,
            &w.cinert0,
            &w.xi,
            &mut w.cvel,
            &mut w.s,
            &mut w.sg,
            &mut w.u,
            &mut w.tq,
            None,
        );
        for k in 0..nv {
            rhs[k] = w.rhs0[k] + 0.5 * h * w.tq[k];
        }
        d.qpos.copy_from_slice(&w.qpos0);
        crate::forward::integrate_pos(m, &mut d.qpos, &w.xi, h);
        smooth::kinematics(m, d);
        smooth::com_pos(m, d);
        smooth::crb(m, d);
        for (a, (x, y)) in w.mbar.iter_mut().zip(w.qm0.iter().zip(&d.qm)) {
            *a = 0.5 * (x + y);
        }
        let (mut mb, mut di) = (std::mem::take(&mut w.mbar), std::mem::take(&mut w.mbar_di));
        smooth::factor_ldl(m, &mut mb, &mut di);
        // ξ(λ) = M̄⁻¹ J_r(hξ) (r + J_kᵀλ)
        let xi_of = |lambda: &[f64], out: &mut [f64]| {
            add_jt(&j0, lambda, nv, &rhs, out);
            rot_blocks(m, &w.xi, h, out, jr_apply);
            smooth::solve_ldl(m, &mb, &di, out);
        };
        // size of the summands of ξ (the unconstrained part), for the convergence test
        let mut xscale = 0.0f64;
        if neq > 0 {
            w.lzero.clear();
            w.lzero.resize(neq, 0.0);
            xi_of(&w.lzero, &mut w.xi_new);
            xscale = w.xi_new.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        }
        xi_of(&w.lambda, &mut w.xi_new);
        if neq > 0 {
            // one Newton step on λ for g(q_k ⊕ hξ(λ)) = 0, with dg/dλ ≈ h J(q̂) M̄⁻¹ J_r J_kᵀ
            d.qpos.copy_from_slice(&w.qpos0);
            crate::forward::integrate_pos(m, &mut d.qpos, &w.xi_new, h);
            smooth::kinematics(m, d);
            smooth::com_pos(m, d);
            crate::constraint::equality_rows(m, d, &mut g, &mut j1);
            w.gres = g.iter().fold(0.0f64, |a, x| a.max(x.abs()));
            cols.resize(neq * nv, 0.0);
            for col in 0..neq {
                let cc = &mut cols[col * nv..(col + 1) * nv];
                cc.copy_from_slice(&j0[col * nv..(col + 1) * nv]);
                rot_blocks(m, &w.xi, h, cc, jr_apply);
                smooth::solve_ldl(m, &mb, &di, cc);
            }
            amat.resize(neq * neq, 0.0);
            for r in 0..neq {
                for col in 0..neq {
                    amat[r * neq + col] = h * j1[r * nv..(r + 1) * nv]
                        .iter()
                        .zip(&cols[col * nv..(col + 1) * nv])
                        .map(|(a, b)| a * b)
                        .sum::<f64>();
                }
                g[r] = -g[r];
            }
            if dense_solve(&mut amat, &mut g, neq) {
                for (l, dl) in w.lambda.iter_mut().zip(&g) {
                    *l += dl;
                }
            }
            xi_of(&w.lambda, &mut w.xi_new);
        }
        w.mbar = mb;
        w.mbar_di = di;
        let scale = w
            .xi_new
            .iter()
            .fold(xscale, |a, x| a.max(x.abs()))
            .max(f64::MIN_POSITIVE);
        change =
            w.xi.iter()
                .zip(&w.xi_new)
                .fold(0.0f64, |a, (x, y)| a.max((x - y).abs()))
                / scale;
        std::mem::swap(&mut w.xi, &mut w.xi_new);
        // converged, or at the rounding floor: the contraction (≈ 1e-3 per iteration) stops
        // and the iterates cycle. Two floors: relative to ξ (the scale is the larger of ξ and
        // its unconstrained part, of which ξ is a sum), and in position, h·|Δξ| against the
        // rounding of q — the constraint residual is only known to ε·|q|, which the Newton
        // step in λ turns into velocity noise ε·|q|/h.
        let dpos = h * change * scale;
        let qs = w.qpos0.iter().fold(1.0f64, |a, x| a.max(x.abs()));
        let converged = change <= 2.0 * f64::EPSILON || dpos <= 2.0 * f64::EPSILON * qs;
        let at_floor = change >= 0.5 * prev_change
            && (change <= 1024.0 * f64::EPSILON || dpos <= 64.0 * f64::EPSILON * qs);
        if converged || at_floor {
            break;
        }
        prev_change = change;
    }
    w.iters = iters;
    w.last_change = change;
    // final configuration and momentum
    d.qpos.copy_from_slice(&w.qpos0);
    crate::forward::integrate_pos(m, &mut d.qpos, &w.xi, h);
    smooth::fwd_position(m, d);
    for (a, (x, y)) in w.mbar.iter_mut().zip(w.qm0.iter().zip(&d.qm)) {
        *a = 0.5 * (x + y);
    }
    let mut pn = std::mem::take(&mut w.xi_new);
    smooth::mul_m(m, &w.mbar, &w.xi, &mut pn);
    rot_blocks(m, &w.xi, h, &mut pn, jl_inv_apply);
    kinetic_dq_raw(
        m,
        &d.cdof,
        &d.cinert,
        &w.xi,
        &mut w.cvel,
        &mut w.s,
        &mut w.sg,
        &mut w.u,
        &mut w.tq,
        Some(&mut grav),
    );
    conservative(m, d, &grav, &mut c);
    for k in 0..nv {
        pn[k] += 0.5 * h * (w.tq[k] + c[k] + w.tau[k] + w.damp0[k]);
    }
    // F⁺ with the dof dampers at the new velocity: A = M(q_{k+1}) + (h/2)·D
    w.mbar.copy_from_slice(&d.qm);
    if !m.opt.disable.damper {
        for k in 0..nv {
            let adr = m.m_rowadr[k] + m.m_rownnz[k] - 1;
            w.mbar[adr] += 0.5 * h * m.dofs[k].damping;
        }
    }
    let (mut mb, mut di) = (std::mem::take(&mut w.mbar), std::mem::take(&mut w.mbar_di));
    smooth::factor_ldl(m, &mut mb, &mut di);
    if neq > 0 {
        // p_{k+1} += J₁ᵀμ with J₁ A⁻¹ p_{k+1} = 0
        crate::constraint::equality_rows(m, d, &mut g, &mut j1);
        cols.resize(neq * nv, 0.0);
        for col in 0..neq {
            let cc = &mut cols[col * nv..(col + 1) * nv];
            cc.copy_from_slice(&j1[col * nv..(col + 1) * nv]);
            smooth::solve_ldl(m, &mb, &di, cc);
        }
        rhs.copy_from_slice(&pn);
        smooth::solve_ldl(m, &mb, &di, &mut rhs);
        amat.resize(neq * neq, 0.0);
        for r in 0..neq {
            let jr = &j1[r * nv..(r + 1) * nv];
            for col in 0..neq {
                amat[r * neq + col] = jr
                    .iter()
                    .zip(&cols[col * nv..(col + 1) * nv])
                    .map(|(a, b)| a * b)
                    .sum::<f64>();
            }
            g[r] = -jr.iter().zip(&rhs).map(|(a, b)| a * b).sum::<f64>();
        }
        if dense_solve(&mut amat, &mut g, neq) {
            for (r, mu) in g.iter().enumerate() {
                for (p, x) in pn.iter_mut().zip(&j1[r * nv..(r + 1) * nv]) {
                    *p += x * mu;
                }
            }
        }
    }
    let mut v = std::mem::take(&mut d.qvel);
    v.copy_from_slice(&pn);
    smooth::solve_ldl(m, &mb, &di, &mut v);
    d.qvel = v;
    w.mbar = mb;
    w.mbar_di = di;
    w.xi_new = pn;
    w.b = grav;
    w.c = c;
    w.g = g;
    w.j0 = j0;
    w.j1 = j1;
    w.rhs = rhs;
    w.cols = cols;
    w.amat = amat;
    d.var = w;
}
