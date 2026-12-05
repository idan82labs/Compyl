//! Constraint projection kernels (XPBD, Macklin, Müller, Chentanez, "XPBD: Position-Based
//! Simulation of Compliant Constrained Dynamics", MIG 2016), one function per element type.
//!
//! **Frozen gradients.** Every kernel takes its correction *directions* from the positions at
//! the start of the substep (`xp`) and its constraint *value* from the current positions. For a
//! translation- and rotation-invariant constraint C, Σ_i ∇_i C = 0 and Σ_i x_i × ∇_i C = 0 at
//! the configuration where the gradient is taken, so with directions taken at `xp` every
//! correction satisfies Σ m Δx = 0 and Σ m xp × Δx = 0 exactly. With v = (x − xp)/h this makes
//! the step conserve linear momentum and the angular momentum Σ m x × v to rounding, whatever
//! the iteration count (the same property that makes SHAKE/RATTLE momentum-conserving).
//!
//! Each kernel is written for one element and touches only that element's vertices, so a colour
//! of elements runs in parallel without conflicts; the WGSL kernels in `gpu/` are the same
//! functions line by line.

use crate::model::{Dist, Hinge, Membrane, RodBT, RodSS, Tet};
use crate::real::{AtomicV3s, Quat, Real, V3};

/// Inputs shared by all kernels in one pass.
pub struct Ctx<'a, R: Real> {
    pub x: &'a AtomicV3s<R>,
    pub xp: &'a [V3<R>],
    pub w: &'a [R],
    /// 1/h².
    pub inv_h2: R,
    /// 1/h.
    pub inv_h: R,
    /// Take correction directions at the substep start (momentum-exact) or at the current
    /// positions (textbook XPBD).
    pub frozen: bool,
}

/// One scalar XPBD update. `gdotdx` is Σ ∇C·(x − xp) for the damping term.
#[inline]
fn dlambda<R: Real>(c: R, alpha: R, beta: R, lam: R, wgg: R, gdotdx: R, ctx: &Ctx<R>) -> R {
    let at = alpha * ctx.inv_h2;
    let gamma = beta * ctx.inv_h;
    let den = (R::ONE + gamma) * wgg + at;
    if den <= R::ZERO {
        return R::ZERO;
    }
    -(c + at * lam + gamma * gdotdx) / den
}

/// Membrane: warp stretch, weft stretch, shear, solved in sequence on one triangle.
pub fn membrane<R: Real>(m: &Membrane<R>, lam: &mut [R; 3], ctx: &Ctx<R>) {
    let id = [m.v[0] as usize, m.v[1] as usize, m.v[2] as usize];
    let w = [ctx.w[id[0]], ctx.w[id[1]], ctx.w[id[2]]];
    if w[0] + w[1] + w[2] <= R::ZERO {
        return;
    }
    let mut p = [ctx.x.get(id[0]), ctx.x.get(id[1]), ctx.x.get(id[2])];
    let q = [ctx.xp[id[0]], ctx.xp[id[1]], ctx.xp[id[2]]];
    let col = |p: &[V3<R>; 3], k: usize| p[0] * m.c[0][k] + p[1] * m.c[1][k] + p[2] * m.c[2][k];
    let r = if ctx.frozen { q } else { p };
    let f0r = col(&r, 0);
    let f1r = col(&r, 1);
    let (l0r, l1r) = (f0r.norm(), f1r.norm());
    if l0r <= R::EPS || l1r <= R::EPS {
        return;
    }
    let n0 = f0r * (R::ONE / l0r);
    let n1 = f1r * (R::ONE / l1r);
    let cr = n0.dot(n1);
    let gs0 = (n1 - n0 * cr) * (R::ONE / l0r);
    let gs1 = (n0 - n1 * cr) * (R::ONE / l1r);
    // gradient of each part w.r.t. vertex i is (c_i0 a + c_i1 b)
    let parts: [(V3<R>, V3<R>); 3] = [(n0, V3::zero()), (V3::zero(), n1), (gs0, gs1)];
    for (k, (a, b)) in parts.iter().enumerate() {
        let g = [
            *a * m.c[0][0] + *b * m.c[0][1],
            *a * m.c[1][0] + *b * m.c[1][1],
            *a * m.c[2][0] + *b * m.c[2][1],
        ];
        let f0 = col(&p, 0);
        let f1 = col(&p, 1);
        let c = match k {
            0 => f0.norm() - R::ONE,
            1 => f1.norm() - R::ONE,
            _ => {
                let d = f0.norm() * f1.norm();
                if d <= R::EPS {
                    continue;
                }
                f0.dot(f1) / d
            }
        };
        let wgg = w[0] * g[0].norm2() + w[1] * g[1].norm2() + w[2] * g[2].norm2();
        let gdx = g[0].dot(p[0] - q[0]) + g[1].dot(p[1] - q[1]) + g[2].dot(p[2] - q[2]);
        let dl = dlambda(c, m.alpha[k], m.beta, lam[k], wgg, gdx, ctx);
        lam[k] += dl;
        for i in 0..3 {
            p[i] += g[i] * (w[i] * dl);
        }
    }
    for i in 0..3 {
        if w[i] > R::ZERO {
            ctx.x.set(id[i], p[i]);
        }
    }
}

/// Quadratic bending on a hinge (or three-point rope bending).
pub fn hinge<R: Real>(h: &Hinge<R>, lam: &mut R, ctx: &Ctx<R>) {
    let id = [
        h.v[0] as usize,
        h.v[1] as usize,
        h.v[2] as usize,
        h.v[3] as usize,
    ];
    let w = [ctx.w[id[0]], ctx.w[id[1]], ctx.w[id[2]], ctx.w[id[3]]];
    let mut p = [
        ctx.x.get(id[0]),
        ctx.x.get(id[1]),
        ctx.x.get(id[2]),
        ctx.x.get(id[3]),
    ];
    let q = [ctx.xp[id[0]], ctx.xp[id[1]], ctx.xp[id[2]], ctx.xp[id[3]]];
    let lap = |p: &[V3<R>; 4]| p[0] * h.k[0] + p[1] * h.k[1] + p[2] * h.k[2] + p[3] * h.k[3];
    let cp = lap(&p);
    let d = if ctx.frozen { lap(&q) } else { cp };
    let dn = d.norm();
    let d = if dn > R::EPS * R::EPS {
        d * (R::ONE / dn)
    } else {
        let cn = cp.norm();
        if cn <= R::EPS * R::EPS {
            return;
        }
        cp * (R::ONE / cn)
    };
    let c = d.dot(cp);
    let mut wgg = R::ZERO;
    for i in 0..4 {
        wgg += w[i] * h.k[i] * h.k[i];
    }
    let gdx = d.dot(cp - lap(&q));
    let dl = dlambda(c, h.alpha, h.beta, *lam, wgg, gdx, ctx);
    *lam += dl;
    if dl == R::ZERO {
        return;
    }
    // apply as read-modify-write: a rope hinge repeats a vertex with weight 0
    for i in 0..4 {
        if w[i] > R::ZERO && h.k[i] != R::ZERO {
            let cur = ctx.x.get(id[i]);
            ctx.x.set(id[i], cur + d * (w[i] * h.k[i] * dl));
        }
    }
    let _ = &mut p;
}

/// Distance constraint.
pub fn dist<R: Real>(d: &Dist<R>, lam: &mut R, ctx: &Ctx<R>) {
    let (a, b) = (d.v[0] as usize, d.v[1] as usize);
    let (wa, wb) = (ctx.w[a], ctx.w[b]);
    if wa + wb <= R::ZERO {
        return;
    }
    let (pa, pb) = (ctx.x.get(a), ctx.x.get(b));
    let e = pa - pb;
    let l = e.norm();
    if l <= R::EPS {
        return;
    }
    let c = l - d.rest;
    if d.unilateral && c <= R::ZERO && *lam >= R::ZERO {
        return;
    }
    let ncur = e * (R::ONE / l);
    let n = if ctx.frozen {
        let ep = ctx.xp[a] - ctx.xp[b];
        let lp = ep.norm();
        if lp <= R::EPS {
            ncur
        } else {
            ep * (R::ONE / lp)
        }
    } else {
        ncur
    };
    let cosn = n.dot(ncur).max(R::f(0.1));
    let wgg = (wa + wb) * cosn;
    let gdx = n.dot((pa - ctx.xp[a]) - (pb - ctx.xp[b]));
    let mut dl = dlambda(c, d.alpha, d.beta, *lam, wgg, gdx, ctx);
    if d.unilateral {
        // tethers only pull: λ ≤ 0
        let nl = (*lam + dl).min(R::ZERO);
        dl = nl - *lam;
    }
    *lam += dl;
    if wa > R::ZERO {
        ctx.x.set(a, pa + n * (wa * dl));
    }
    if wb > R::ZERO {
        ctx.x.set(b, pb - n * (wb * dl));
    }
}

/// Stable neo-Hookean tetrahedron (Macklin & Müller, "A Constraint-based Formulation of
/// Stable Neo-Hookean Materials", MIG 2021): deviatoric C_D = ‖F‖_F, hydrostatic
/// C_H = det F − γ.
pub fn tet<R: Real>(t: &Tet<R>, lam: &mut [R; 2], ctx: &Ctx<R>) {
    let id = [
        t.v[0] as usize,
        t.v[1] as usize,
        t.v[2] as usize,
        t.v[3] as usize,
    ];
    let w = [ctx.w[id[0]], ctx.w[id[1]], ctx.w[id[2]], ctx.w[id[3]]];
    let mut p = [
        ctx.x.get(id[0]),
        ctx.x.get(id[1]),
        ctx.x.get(id[2]),
        ctx.x.get(id[3]),
    ];
    let q = [ctx.xp[id[0]], ctx.xp[id[1]], ctx.xp[id[2]], ctx.xp[id[3]]];
    let dm = &t.dm_inv;
    // F columns: F_j = Σ_k (p_{k+1} - p_0) Dm⁻¹[k][j]
    let fcols = |p: &[V3<R>; 4]| {
        let d = [p[1] - p[0], p[2] - p[0], p[3] - p[0]];
        let mut f = [V3::zero(); 3];
        for (j, fj) in f.iter_mut().enumerate() {
            *fj = d[0] * dm.r[0].get(j) + d[1] * dm.r[1].get(j) + d[2] * dm.r[2].get(j);
        }
        f
    };
    // ∂C/∂x_{k+1} = Σ_j (∂C/∂F_j) Dm⁻¹[k][j]
    let grads = |dc: [V3<R>; 3]| {
        let mut g = [V3::zero(); 4];
        for k in 0..3 {
            g[k + 1] = dc[0] * dm.r[k].x + dc[1] * dm.r[k].y + dc[2] * dm.r[k].z;
        }
        g[0] = -(g[1] + g[2] + g[3]);
        g
    };
    for part in 0..2 {
        let r = if ctx.frozen { q } else { p };
        let fr = fcols(&r);
        let fc = fcols(&p);
        let (c, dc, alpha) = if part == 0 {
            let nr = (fr[0].norm2() + fr[1].norm2() + fr[2].norm2()).sqrt();
            let nc = (fc[0].norm2() + fc[1].norm2() + fc[2].norm2()).sqrt();
            if nr <= R::EPS {
                continue;
            }
            let s = R::ONE / nr;
            (nc, [fr[0] * s, fr[1] * s, fr[2] * s], t.alpha_d)
        } else {
            let det = fc[0].dot(fc[1].cross(fc[2]));
            (
                det - t.gamma,
                [fr[1].cross(fr[2]), fr[2].cross(fr[0]), fr[0].cross(fr[1])],
                t.alpha_h,
            )
        };
        let g = grads(dc);
        let mut wgg = R::ZERO;
        let mut gdx = R::ZERO;
        for i in 0..4 {
            wgg += w[i] * g[i].norm2();
            gdx += g[i].dot(p[i] - q[i]);
        }
        let dl = dlambda(c, alpha, t.beta, lam[part], wgg, gdx, ctx);
        lam[part] += dl;
        for i in 0..4 {
            p[i] += g[i] * (w[i] * dl);
        }
    }
    for i in 0..4 {
        if w[i] > R::ZERO {
            ctx.x.set(id[i], p[i]);
        }
    }
}

/// Frame state for rod kernels.
pub struct RodCtx<'a, R: Real> {
    pub q: &'a [std::sync::Mutex<Quat<R>>],
    pub wq: &'a [R],
}

fn qget<R: Real>(q: &[std::sync::Mutex<Quat<R>>], i: usize) -> Quat<R> {
    q[i].lock().map(|g| *g).unwrap_or_default()
}
fn qset<R: Real>(q: &[std::sync::Mutex<Quat<R>>], i: usize, v: Quat<R>) {
    if let Ok(mut g) = q[i].lock() {
        *g = v;
    }
}

/// Rotate a frame by a small world-space rotation vector.
fn rotate_by<R: Real>(q: Quat<R>, dtheta: V3<R>) -> Quat<R> {
    let dq = Quat {
        w: R::ZERO,
        v: dtheta,
    }
    .mul(q);
    let s = R::f(0.5);
    Quat {
        w: q.w + dq.w * s,
        v: q.v + dq.v * s,
    }
    .normalized()
}

/// Cosserat stretch–shear: C = (p1 − p0)/l − d3(q), vector, with the exact 3×3 effective mass.
pub fn rod_ss<R: Real>(r: &RodSS<R>, lam: &mut V3<R>, ctx: &Ctx<R>, rc: &RodCtx<R>) {
    let (a, b) = (r.p[0] as usize, r.p[1] as usize);
    let (wa, wb) = (ctx.w[a], ctx.w[b]);
    let qi = r.q as usize;
    let wq = rc.wq[qi];
    let (pa, pb) = (ctx.x.get(a), ctx.x.get(b));
    let q = qget(rc.q, qi);
    let d3 = q.rotate(V3::new(R::ZERO, R::ZERO, R::ONE));
    let inv_l = R::ONE / r.rest;
    let c = (pb - pa) * inv_l - d3;
    let at = r.alpha * ctx.inv_h2;
    let aa = (wa + wb) * inv_l * inv_l + at;
    let bb = wq;
    if aa + bb <= R::ZERO {
        return;
    }
    let rhs = -(c + *lam * at);
    let along = d3 * (rhs.dot(d3) / aa);
    let perp = (rhs - d3 * rhs.dot(d3)) * (R::ONE / (aa + bb));
    let dl = along + perp;
    *lam += dl;
    if wa > R::ZERO {
        ctx.x.set(a, pa - dl * (wa * inv_l));
    }
    if wb > R::ZERO {
        ctx.x.set(b, pb + dl * (wb * inv_l));
    }
    if wq > R::ZERO {
        // Δθ = w_q J_θᵀ λ with J_θ = [d3]×  →  Δθ = w_q λ × d3
        qset(rc.q, qi, rotate_by(q, dl.cross(d3) * wq));
    }
}

/// Cosserat bend–twist: C = Im(q0* q1) − Ω_rest per axis of q0's frame.
pub fn rod_bt<R: Real>(r: &RodBT<R>, lam: &mut V3<R>, ctx: &Ctx<R>, rc: &RodCtx<R>) {
    let (i0, i1) = (r.q[0] as usize, r.q[1] as usize);
    let (w0, w1) = (rc.wq[i0], rc.wq[i1]);
    if w0 + w1 <= R::ZERO {
        return;
    }
    let q0 = qget(rc.q, i0);
    let q1 = qget(rc.q, i1);
    let darb = q0.conj().mul(q1);
    let om = if darb.w >= R::ZERO { darb.v } else { -darb.v };
    let c = om - r.rest;
    let base = (w0 + w1) * R::f(0.25);
    let comp = |k: usize, ck: R, lk: R| {
        let at = r.alpha.get(k) * ctx.inv_h2;
        -(ck + at * lk) / (base + at)
    };
    let dl = V3::new(
        comp(0, c.x, lam.x),
        comp(1, c.y, lam.y),
        comp(2, c.z, lam.z),
    );
    *lam = *lam + dl;
    // local λ to world: R0 λ
    let wl = q0.rotate(dl);
    if w0 > R::ZERO {
        qset(rc.q, i0, rotate_by(q0, wl * (-R::f(0.5) * w0)));
    }
    if w1 > R::ZERO {
        qset(rc.q, i1, rotate_by(q1, wl * (R::f(0.5) * w1)));
    }
}
