//! Articulated-body algorithm (Featherstone 2008, §7.3, Table 7.1), in the same com-based
//! ground coordinates as the rest of the tree algorithms (no inter-body transforms).
//!
//! A body with several joints is one composite joint whose motion subspace is the set of its
//! dofs' `cdof` columns (`nd ≤ 6`); its velocity-product acceleration is
//! `c = Σ cdof_dot · q̇` over those dofs. Armature adds to the joint-space block `D`.
//! O(n) and independent of the `LᵀDL` path, so `ABA ∘ RNEA = I` and
//! `ABA = M⁻¹(τ − c)` are genuine cross-checks.

use crate::data::Data;
use crate::model::Model;
use crate::spatial::{cross_force, inert_to_6x6, mul_inert_vec, Motion};

/// Workspace for [`aba`].
#[derive(Clone, Debug)]
pub struct AbaWork {
    ia: Vec<[f64; 36]>,
    pa: Vec<[f64; 6]>,
    c: Vec<Motion>,
    /// `U = I^A S`, one 6-vector per dof.
    u: Vec<[f64; 6]>,
    /// `D⁻¹` per body (nd × nd, row-major in a 36 array).
    dinv: Vec<[f64; 36]>,
    /// `u = τ − Sᵀ p^A` per dof.
    uu: Vec<f64>,
    acc: Vec<Motion>,
}

impl AbaWork {
    pub fn new(m: &Model) -> AbaWork {
        let nb = m.nbody();
        AbaWork {
            ia: vec![[0.0; 36]; nb],
            pa: vec![[0.0; 6]; nb],
            c: vec![[0.0; 6]; nb],
            u: vec![[0.0; 6]; m.nv],
            dinv: vec![[0.0; 36]; nb],
            uu: vec![0.0; m.nv],
            acc: vec![[0.0; 6]; nb],
        }
    }
}

#[inline]
fn mat6_vec(a: &[f64; 36], v: &[f64; 6]) -> [f64; 6] {
    let mut r = [0.0; 6];
    for i in 0..6 {
        let row = &a[6 * i..6 * i + 6];
        r[i] = row[0] * v[0]
            + row[1] * v[1]
            + row[2] * v[2]
            + row[3] * v[3]
            + row[4] * v[4]
            + row[5] * v[5];
    }
    r
}

/// Invert a small symmetric positive definite `n × n` matrix (row-major in `a`) by Cholesky.
fn spd_inverse(a: &[f64; 36], n: usize) -> [f64; 36] {
    let mut l = [0.0; 36];
    for i in 0..n {
        for j in 0..=i {
            let mut s = a[6 * i + j];
            for k in 0..j {
                s -= l[6 * i + k] * l[6 * j + k];
            }
            if i == j {
                l[6 * i + i] = s.max(crate::math::MINVAL).sqrt();
            } else {
                l[6 * i + j] = s / l[6 * j + j];
            }
        }
    }
    // inverse of L, then Lᵀ⁻¹ L⁻¹
    let mut li = [0.0; 36];
    for i in 0..n {
        li[6 * i + i] = 1.0 / l[6 * i + i];
        for j in 0..i {
            let mut s = 0.0;
            for k in j..i {
                s -= l[6 * i + k] * li[6 * k + j];
            }
            li[6 * i + j] = s / l[6 * i + i];
        }
    }
    let mut inv = [0.0; 36];
    for i in 0..n {
        for j in 0..n {
            let mut s = 0.0;
            for k in i.max(j)..n {
                s += li[6 * k + i] * li[6 * k + j];
            }
            inv[6 * i + j] = s;
        }
    }
    inv
}

/// Forward dynamics by the articulated-body algorithm: `qacc = M⁻¹(tau − c(q, q̇) + Jᵀ f_ext)`
/// where `f_ext` are the bodies' `xfrc_applied`. Requires the position stage
/// (`kinematics`, `com_pos`) and `com_vel`. `tau` excludes the bias force.
pub fn aba(m: &Model, d: &mut Data, tau: &[f64], qacc: &mut [f64]) {
    let nb = m.nbody();
    let w = &mut d.aba;
    // pass 1: articulated inertias start as rigid ones; bias forces
    for i in 1..nb {
        let b = &m.bodies[i];
        w.ia[i] = inert_to_6x6(&d.cinert[i]);
        let iv = mul_inert_vec(&d.cinert[i], &d.cvel[i]);
        let mut p = cross_force(&d.cvel[i], &iv);
        let x = &d.xfrc_applied[i];
        if x.iter().any(|v| *v != 0.0) {
            let r = crate::math::sub3(&d.xipos[i], &d.subtree_com[b.root]);
            let f = [x[0], x[1], x[2]];
            let t = crate::math::add3(&[x[3], x[4], x[5]], &crate::math::cross(&r, &f));
            for k in 0..3 {
                p[k] -= t[k];
                p[3 + k] -= f[k];
            }
        }
        w.pa[i] = p;
        let mut c = [0.0; 6];
        for k in b.dofadr..b.dofadr + b.dofnum {
            let v = d.qvel[k];
            for (cc, cd) in c.iter_mut().zip(d.cdof_dot[k].iter()) {
                *cc += cd * v;
            }
        }
        w.c[i] = c;
    }
    // pass 2: leaves to root
    for i in (1..nb).rev() {
        let b = &m.bodies[i];
        let (da, nd) = (b.dofadr, b.dofnum);
        if nd > 0 {
            let mut dm = [0.0; 36];
            for k in 0..nd {
                w.u[da + k] = mat6_vec(&w.ia[i], &d.cdof[da + k]);
                w.uu[da + k] = tau[da + k] - crate::spatial::dot6(&d.cdof[da + k], &w.pa[i]);
            }
            for r in 0..nd {
                for c in 0..nd {
                    dm[6 * r + c] = crate::spatial::dot6(&d.cdof[da + r], &w.u[da + c]);
                }
                dm[6 * r + r] += m.dofs[da + r].armature;
            }
            w.dinv[i] = spd_inverse(&dm, nd);
        }
        let p = b.parent;
        if p == 0 {
            continue;
        }
        // I^a = I^A − U D⁻¹ Uᵀ ; p^a = p^A + I^a c + U D⁻¹ u
        let mut ia = w.ia[i];
        let mut dinv_u = [0.0; 6];
        if nd > 0 {
            for r in 0..nd {
                let mut s = 0.0;
                for c in 0..nd {
                    s += w.dinv[i][6 * r + c] * w.uu[da + c];
                }
                dinv_u[r] = s;
            }
            for r in 0..6 {
                for c in 0..6 {
                    let mut s = 0.0;
                    for k in 0..nd {
                        let mut t = 0.0;
                        for l in 0..nd {
                            t += w.dinv[i][6 * k + l] * w.u[da + l][c];
                        }
                        s += w.u[da + k][r] * t;
                    }
                    ia[6 * r + c] -= s;
                }
            }
        }
        let iac = mat6_vec(&ia, &w.c[i]);
        let mut pa = w.pa[i];
        for r in 0..6 {
            let mut s = iac[r];
            for k in 0..nd {
                s += w.u[da + k][r] * dinv_u[k];
            }
            pa[r] += s;
        }
        for k in 0..36 {
            w.ia[p][k] += ia[k];
        }
        for k in 0..6 {
            w.pa[p][k] += pa[k];
        }
    }
    // pass 3: root to leaves
    let a0: Motion = if m.opt.disable.gravity {
        [0.0; 6]
    } else {
        let g = m.opt.gravity;
        [0.0, 0.0, 0.0, -g[0], -g[1], -g[2]]
    };
    w.acc[0] = a0;
    for i in 1..nb {
        let b = &m.bodies[i];
        let (da, nd) = (b.dofadr, b.dofnum);
        let mut a = w.acc[b.parent];
        for k in 0..6 {
            a[k] += w.c[i][k];
        }
        if nd > 0 {
            let mut rhs = [0.0; 6];
            for k in 0..nd {
                rhs[k] = w.uu[da + k] - crate::spatial::dot6(&w.u[da + k], &a);
            }
            for r in 0..nd {
                let mut s = 0.0;
                for c in 0..nd {
                    s += w.dinv[i][6 * r + c] * rhs[c];
                }
                qacc[da + r] = s;
            }
            for k in 0..nd {
                let q = qacc[da + k];
                for c in 0..6 {
                    a[c] += d.cdof[da + k][c] * q;
                }
            }
        }
        w.acc[i] = a;
    }
}
