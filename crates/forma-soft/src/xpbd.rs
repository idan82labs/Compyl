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

use crate::model::{Chain, Dist, Hinge, Membrane, RodBT, RodSS, Tet};
use crate::real::{AtomicV3s, Quat, Real, V3};
use std::sync::atomic::{AtomicUsize, Ordering};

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
    /// Over-relaxation factor ω applied to every Δλ (1 = plain Gauss–Seidel). In the warm
    /// passes: the fraction of the previous impulse that is re-applied.
    pub sor: R,
}

/// Number of times a frozen direction was replaced by the current one (diagnostics).
pub static GUARD_TRIPS: AtomicUsize = AtomicUsize::new(0);

/// Frozen directions are used only while they agree with the current ones (cosine ≥ 0.95,
/// i.e. under ≈18° of rotation within the substep); beyond that a stale direction is no longer
/// a descent direction and the textbook (current) direction is used instead. The momentum
/// property holds exactly whenever the guard does not trigger.
#[inline]
fn agree<R: Real>(a: V3<R>, b: V3<R>) -> bool {
    let d = a.dot(b);
    d > R::ZERO && d * d >= R::f(0.9025) * a.norm2() * b.norm2()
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
    -(c + at * lam + gamma * gdotdx) / den * ctx.sor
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
    // Frozen mode: directions from the substep start and each constraint linearised along
    // them, C(p) ≈ C(q) + Σ ∇C(q)·(p − q). The projection is then linear (non-expansive,
    // stable at any rotation per substep) and conserves momentum exactly.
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
    let base = [l0r - R::ONE, l1r - R::ONE, cr];
    for (k, (a, b)) in parts.iter().enumerate() {
        let g = [
            *a * m.c[0][0] + *b * m.c[0][1],
            *a * m.c[1][0] + *b * m.c[1][1],
            *a * m.c[2][0] + *b * m.c[2][1],
        ];
        let gdx = g[0].dot(p[0] - q[0]) + g[1].dot(p[1] - q[1]) + g[2].dot(p[2] - q[2]);
        let c = if ctx.frozen {
            base[k] + gdx
        } else {
            let f0 = col(&p, 0);
            let f1 = col(&p, 1);
            match k {
                0 => f0.norm() - R::ONE,
                1 => f1.norm() - R::ONE,
                _ => {
                    let d = f0.norm() * f1.norm();
                    if d <= R::EPS {
                        continue;
                    }
                    f0.dot(f1) / d
                }
            }
        };
        let wgg = w[0] * g[0].norm2() + w[1] * g[1].norm2() + w[2] * g[2].norm2();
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
    let cq = lap(&q);
    // a curvature vector at rounding-noise level has no meaningful direction; the frozen
    // one is then kept (its correction is negligible either way)
    let floor = (q[1] - q[0]).norm2() * R::f(1e-12);
    let tiny = cq.norm2() <= floor || cp.norm2() <= floor;
    // frozen direction only while it agrees with the current one (a curvature vector can
    // swing quickly through zero on a taut rope; a stale direction there acts explicitly);
    // a curvature at rounding-noise level keeps the frozen one (negligible either way)
    let d = if ctx.frozen && cq.norm2() > R::ZERO && (tiny || agree(cq, cp)) {
        cq
    } else {
        if ctx.frozen && !tiny {
            GUARD_TRIPS.fetch_add(1, Ordering::Relaxed);
        }
        cp
    };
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
    for (wi, ki) in w.iter().zip(h.k.iter()) {
        wgg += *wi * *ki * *ki;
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
    if d.unilateral && l <= d.rest {
        return;
    }
    let ep = ctx.xp[a] - ctx.xp[b];
    let lp = ep.norm();
    // frozen: direction from the substep start, value linearised along it
    let (n, c) = if ctx.frozen && lp > R::EPS {
        let n = ep * (R::ONE / lp);
        (n, n.dot(e) - d.rest)
    } else {
        (e * (R::ONE / l), l - d.rest)
    };
    let wgg = wa + wb;
    let gdx = n.dot((pa - ctx.xp[a]) - (pb - ctx.xp[b]));
    let mut dl = dlambda(c, d.alpha, d.beta, *lam, wgg, gdx, ctx);
    if d.unilateral {
        // limits only pull: λ ≤ 0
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

/// Tetrahedron: St. Venant–Kirchhoff shear/normal response on the six Green-strain components
/// E = ½(FᵀF − I) (compliances 1/(2μV) for E_ii, 1/(4μV) for E_ij) plus a volume constraint
/// det F − 1 (compliance 1/(λV)), solved in sequence. Every constraint is zero at rest: a
/// formulation whose constraints are prestressed at rest (C ≠ 0 balanced by another, as in the
/// stable neo-Hookean pair) was measured to be linearly unstable at 1/600 s substeps, because
/// XPBD's linearisation drops their geometric stiffness.
pub fn tet<R: Real>(t: &Tet<R>, lam: &mut [R; 7], ctx: &Ctx<R>) {
    let id = [
        t.v[0] as usize,
        t.v[1] as usize,
        t.v[2] as usize,
        t.v[3] as usize,
    ];
    let w = [ctx.w[id[0]], ctx.w[id[1]], ctx.w[id[2]], ctx.w[id[3]]];
    if w[0] + w[1] + w[2] + w[3] <= R::ZERO {
        return;
    }
    let mut p = [
        ctx.x.get(id[0]),
        ctx.x.get(id[1]),
        ctx.x.get(id[2]),
        ctx.x.get(id[3]),
    ];
    let q = [ctx.xp[id[0]], ctx.xp[id[1]], ctx.xp[id[2]], ctx.xp[id[3]]];
    let dm = &t.dm_inv;
    let fcols = |p: &[V3<R>; 4]| {
        let d = [p[1] - p[0], p[2] - p[0], p[3] - p[0]];
        let mut f = [V3::zero(); 3];
        for (j, fj) in f.iter_mut().enumerate() {
            *fj = d[0] * dm.r[0].get(j) + d[1] * dm.r[1].get(j) + d[2] * dm.r[2].get(j);
        }
        f
    };
    let grads = |dc: [V3<R>; 3]| {
        let mut g = [V3::zero(); 4];
        for k in 0..3 {
            g[k + 1] = dc[0] * dm.r[k].x + dc[1] * dm.r[k].y + dc[2] * dm.r[k].z;
        }
        g[0] = -(g[1] + g[2] + g[3]);
        g
    };
    let fq = fcols(&q);
    let use_q = ctx.frozen && {
        let fc = fcols(&p);
        agree(fq[0], fc[0]) && agree(fq[1], fc[1]) && agree(fq[2], fc[2])
    };
    if ctx.frozen && !use_q {
        GUARD_TRIPS.fetch_add(1, Ordering::Relaxed);
    }
    const PAIRS: [(usize, usize); 6] = [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)];
    for k in 0..7 {
        let fc = fcols(&p);
        let fr = if use_q { fq } else { fc };
        let (c, dc, alpha) = if k < 6 {
            let (a, b) = PAIRS[k];
            // E_ab = ½ (f_a·f_b − δ_ab); ∂/∂f_a = ½ f_b, ∂/∂f_b = ½ f_a (sum when a = b)
            let c = R::f(0.5) * (fc[a].dot(fc[b]) - if a == b { R::ONE } else { R::ZERO });
            let mut dc = [V3::zero(); 3];
            dc[a] += fr[b] * R::f(0.5);
            dc[b] += fr[a] * R::f(0.5);
            (
                c,
                dc,
                if a == b {
                    t.alpha_d
                } else {
                    t.alpha_d * R::f(0.5)
                },
            )
        } else {
            let det = fc[0].dot(fc[1].cross(fc[2]));
            (
                det - R::ONE,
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
        let dl = dlambda(c, alpha, t.beta, lam[k], wgg, gdx, ctx);
        lam[k] += dl;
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
    .qmul(q);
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
    let darb = q0.conj().qmul(q1);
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
    *lam += dl;
    // local λ to world: R0 λ
    let wl = q0.rotate(dl);
    if w0 > R::ZERO {
        qset(rc.q, i0, rotate_by(q0, wl * (-R::f(0.5) * w0)));
    }
    if w1 > R::ZERO {
        qset(rc.q, i1, rotate_by(q1, wl * (R::f(0.5) * w1)));
    }
}

// ------------------------------------------------------------------------------------------
// Warm start: before the sweep of a substep, every constraint re-applies the impulse λ it
// carried at the end of the previous substep, along its frozen gradient (Δx_i = w_i ∇_iC λ).
// The sweep then starts from that λ. At a static equilibrium the re-applied impulses cancel the
// gravity step exactly, every residual C + α̃λ is zero and the state is a fixed point: without
// it, one sweep per substep from λ = 0 converges to a biased state (+188 % static stretch on a
// 41-row strip, measured). Directions are the frozen ones, so momentum stays exact.

/// Warm-start a membrane element.
pub fn membrane_warm<R: Real>(m: &Membrane<R>, lam: &[R; 3], ctx: &Ctx<R>) {
    if lam[0] == R::ZERO && lam[1] == R::ZERO && lam[2] == R::ZERO {
        return;
    }
    let id = [m.v[0] as usize, m.v[1] as usize, m.v[2] as usize];
    let w = [ctx.w[id[0]], ctx.w[id[1]], ctx.w[id[2]]];
    let q = [ctx.xp[id[0]], ctx.xp[id[1]], ctx.xp[id[2]]];
    let col = |p: &[V3<R>; 3], k: usize| p[0] * m.c[0][k] + p[1] * m.c[1][k] + p[2] * m.c[2][k];
    let f0r = col(&q, 0);
    let f1r = col(&q, 1);
    let (l0r, l1r) = (f0r.norm(), f1r.norm());
    if l0r <= R::EPS || l1r <= R::EPS {
        return;
    }
    let n0 = f0r * (R::ONE / l0r);
    let n1 = f1r * (R::ONE / l1r);
    let cr = n0.dot(n1);
    let gs0 = (n1 - n0 * cr) * (R::ONE / l0r);
    let gs1 = (n0 - n1 * cr) * (R::ONE / l1r);
    // a = Σ_k (part k's "F-space" gradient) λ_k
    let lam = [lam[0] * ctx.sor, lam[1] * ctx.sor, lam[2] * ctx.sor];
    let a = n0 * lam[0] + gs0 * lam[2];
    let b = n1 * lam[1] + gs1 * lam[2];
    for i in 0..3 {
        if w[i] > R::ZERO {
            let d = (a * m.c[i][0] + b * m.c[i][1]) * w[i];
            ctx.x.add(id[i], d);
        }
    }
}

/// Warm-start a hinge.
pub fn hinge_warm<R: Real>(h: &Hinge<R>, lam: &R, ctx: &Ctx<R>) {
    if *lam == R::ZERO {
        return;
    }
    let q = [
        ctx.xp[h.v[0] as usize],
        ctx.xp[h.v[1] as usize],
        ctx.xp[h.v[2] as usize],
        ctx.xp[h.v[3] as usize],
    ];
    let cq = q[0] * h.k[0] + q[1] * h.k[1] + q[2] * h.k[2] + q[3] * h.k[3];
    let n = cq.norm();
    if n <= R::ZERO {
        return;
    }
    let d = cq * (R::ONE / n);
    for i in 0..4 {
        let vi = h.v[i] as usize;
        if ctx.w[vi] > R::ZERO && h.k[i] != R::ZERO {
            ctx.x.add(vi, d * (ctx.w[vi] * h.k[i] * *lam * ctx.sor));
        }
    }
}

/// Warm-start a distance constraint.
pub fn dist_warm<R: Real>(d: &Dist<R>, lam: &R, ctx: &Ctx<R>) {
    if *lam == R::ZERO {
        return;
    }
    let (a, b) = (d.v[0] as usize, d.v[1] as usize);
    let ep = ctx.xp[a] - ctx.xp[b];
    let lp = ep.norm();
    if lp <= R::EPS {
        return;
    }
    let n = ep * (R::ONE / lp) * ctx.sor;
    if ctx.w[a] > R::ZERO {
        ctx.x.add(a, n * (ctx.w[a] * *lam));
    }
    if ctx.w[b] > R::ZERO {
        ctx.x.add(b, n * (-ctx.w[b] * *lam));
    }
}

/// Warm-start a tetrahedron.
pub fn tet_warm<R: Real>(t: &Tet<R>, lam: &[R; 7], ctx: &Ctx<R>) {
    if lam.iter().all(|l| *l == R::ZERO) {
        return;
    }
    let id = [
        t.v[0] as usize,
        t.v[1] as usize,
        t.v[2] as usize,
        t.v[3] as usize,
    ];
    let q = [ctx.xp[id[0]], ctx.xp[id[1]], ctx.xp[id[2]], ctx.xp[id[3]]];
    let dm = &t.dm_inv;
    let d = [q[1] - q[0], q[2] - q[0], q[3] - q[0]];
    let mut f = [V3::zero(); 3];
    for (j, fj) in f.iter_mut().enumerate() {
        *fj = d[0] * dm.r[0].get(j) + d[1] * dm.r[1].get(j) + d[2] * dm.r[2].get(j);
    }
    const PAIRS: [(usize, usize); 6] = [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)];
    let mut dc = [V3::zero(); 3];
    for (k, &(a, b)) in PAIRS.iter().enumerate() {
        dc[a] += f[b] * (R::f(0.5) * lam[k]);
        dc[b] += f[a] * (R::f(0.5) * lam[k]);
    }
    dc[0] += f[1].cross(f[2]) * lam[6];
    dc[1] += f[2].cross(f[0]) * lam[6];
    dc[2] += f[0].cross(f[1]) * lam[6];
    let mut g = [V3::zero(); 4];
    for k in 0..3 {
        g[k + 1] = dc[0] * dm.r[k].x + dc[1] * dm.r[k].y + dc[2] * dm.r[k].z;
    }
    g[0] = -(g[1] + g[2] + g[3]);
    for i in 0..4 {
        let w = ctx.w[id[i]];
        if w > R::ZERO {
            ctx.x.add(id[i], g[i] * (w * ctx.sor));
        }
    }
}

/// Scratch for [`chain`] (reused, no allocation per step once sized).
#[derive(Clone, Debug, Default)]
pub struct ChainScratch<R> {
    pub n: Vec<V3<R>>,
    pub diag: Vec<R>,
    pub off: Vec<R>,
    pub rhs: Vec<R>,
    pub cp: Vec<R>,
}

/// Direct solve of a rope's distance constraints (Deul, Bender, "Direct Position-Based Solver
/// for Stiff Rods", 2014, for the tree case): the constraints, linearised along the frozen
/// link directions n_j, form the tridiagonal system
/// ((1+γ) J W Jᵀ + α̃) Δλ = −(C + α̃ λ + γ J (x − x_prev)),
/// solved exactly by the Thomas algorithm. One call is the exact per-substep XPBD solution of
/// the linearised chain, so its static equilibrium carries no Gauss–Seidel bias. Momentum is
/// conserved exactly (directions frozen at the substep start).
#[expect(
    clippy::needless_range_loop,
    reason = "the tridiagonal sweep indexes several arrays by link number"
)]
pub fn chain<R: Real>(c: &Chain<R>, lam: &mut [R], sc: &mut ChainScratch<R>, ctx: &Ctx<R>) {
    let m = c.links();
    if m == 0 {
        return;
    }
    let f = c.first as usize;
    sc.n.resize(m, V3::zero());
    sc.diag.resize(m, R::ZERO);
    sc.off.resize(m, R::ZERO);
    sc.rhs.resize(m, R::ZERO);
    sc.cp.resize(m, R::ZERO);
    let gamma = c.beta * ctx.inv_h;
    for j in 0..m {
        let (a, b) = (f + j, f + j + 1);
        let ep = ctx.xp[b] - ctx.xp[a];
        let lp = ep.norm();
        let e = ctx.x.get(b) - ctx.x.get(a);
        // Frozen directions treat a taut link's transverse (geometric) stiffness explicitly;
        // they are used only while its transverse wave is resolved by the step,
        // √(T/μ)·h < ½ L (T from the link's stretch at the substep start, μ its lumped
        // density); otherwise the current direction (implicit, nonlinear) is used.
        let wsum = ctx.w[a] + ctx.w[b];
        let resolved = {
            let t = (lp - c.rest[j]).max(R::ZERO) / c.alpha[j].max(R::EPS * R::EPS);
            let mu = if wsum > R::ZERO {
                R::f(2.0) / (wsum * c.rest[j])
            } else {
                R::ONE
            };
            (t / mu).sqrt() * (R::ONE / ctx.inv_h) < R::f(0.5) * c.rest[j]
        };
        let frozen = ctx.frozen && lp > R::EPS && resolved;
        let n = if frozen {
            ep * (R::ONE / lp)
        } else {
            e.normalized()
        };
        sc.n[j] = n;
        let cval = if frozen {
            n.dot(e) - c.rest[j]
        } else {
            e.norm() - c.rest[j]
        };
        let at = c.alpha[j] * ctx.inv_h2;
        let gdx = n.dot((ctx.x.get(b) - ctx.xp[b]) - (ctx.x.get(a) - ctx.xp[a]));
        sc.diag[j] = (R::ONE + gamma) * (ctx.w[a] + ctx.w[b]) + at;
        sc.rhs[j] = -(cval + at * lam[j] + gamma * gdx);
    }
    for j in 0..m.saturating_sub(1) {
        // shared particle f + j + 1: ∇C_j = +n_j there, ∇C_{j+1} = −n_{j+1}
        sc.off[j] = -(R::ONE + gamma) * ctx.w[f + j + 1] * sc.n[j].dot(sc.n[j + 1]);
    }
    // Thomas algorithm (symmetric tridiagonal, diagonally dominant)
    let mut d0 = sc.diag[0];
    if d0 <= R::ZERO {
        return;
    }
    sc.cp[0] = if m > 1 { sc.off[0] / d0 } else { R::ZERO };
    sc.rhs[0] /= d0;
    for j in 1..m {
        d0 = sc.diag[j] - sc.off[j - 1] * sc.cp[j - 1];
        if d0.abs() <= R::EPS * R::EPS {
            return;
        }
        sc.cp[j] = if j + 1 < m { sc.off[j] / d0 } else { R::ZERO };
        sc.rhs[j] = (sc.rhs[j] - sc.off[j - 1] * sc.rhs[j - 1]) / d0;
    }
    for j in (0..m.saturating_sub(1)).rev() {
        let next = sc.rhs[j + 1];
        sc.rhs[j] -= sc.cp[j] * next;
    }
    // apply Δx = W Jᵀ Δλ
    for j in 0..m {
        let dl = sc.rhs[j];
        lam[j] += dl;
        let (a, b) = (f + j, f + j + 1);
        if ctx.w[a] > R::ZERO {
            ctx.x.add(a, sc.n[j] * (-ctx.w[a] * dl));
        }
        if ctx.w[b] > R::ZERO {
            ctx.x.add(b, sc.n[j] * (ctx.w[b] * dl));
        }
    }
}
