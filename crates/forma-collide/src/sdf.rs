//! Signed-distance shapes: collision of a convex shape with a [`SignedDistance`] field, and
//! two analytic fields (sphere, torus) for tests and gates.
//!
//! The contact is the minimum of the field `φ` over the convex shape `S`: for an exact
//! distance field that is the separation when positive and minus the deepest penetration of a
//! point of `S` when negative. It is found by the conditional-gradient (Frank–Wolfe) method,
//! which needs only `S`'s support function: from `x`, step towards `s = support_S(−∇φ(x))`
//! with a golden-section line search on `φ` along the segment; it is followed by
//! projected-gradient steps with exact projections onto `S` (the convex solver), which
//! converge where conditional gradient zig-zags (minima on faces of polytopes). The Frank–Wolfe gap
//! `∇φ(x)·(x − s)` bounds `φ(x) − min φ` from above when `φ` is convex on `S`; for non-convex
//! fields it certifies a stationary point only, so the method starts from the shape's centre
//! and its support points in the 6 axis and 8 diagonal directions and keeps the distinct
//! local minima (at most `out.len()`, deepest first). Stopping: gap below `SDF_TOL` times
//! the shape's size, a projected-gradient step below 1e-16 of it, or `SDF_ITERS` iterations
//! (reported by [`sdf_minimum`]).
//!
//! Not verified against the reference (the dynamics core's loader rejects `sdf` geoms and
//! MuJoCo's SDF collisions come from plugins); the gates are closed forms.

use crate::contact::PreContact;
use crate::math::{add, add_scl, dot, mul_mtm, mul_mtv, mul_mv, norm, scl, sub, M3, V3};
use crate::mesh::NO_HINT;
use crate::shape::{support_local, Shape, SignedDistance};

/// Relative Frank–Wolfe gap at which the search stops.
pub const SDF_TOL: f64 = 1e-12;
/// Iteration cap per start (all phases).
pub const SDF_ITERS: usize = 400;
/// Conditional-gradient iterations before the projected-gradient polish.
pub const SDF_FW_ITERS: usize = 40;

/// `φ(x) = |x| − r`.
#[derive(Clone, Copy, Debug)]
pub struct SdfSphere {
    pub radius: f64,
}

impl SignedDistance for SdfSphere {
    fn distance(&self, p: &V3) -> f64 {
        norm(p) - self.radius
    }
    fn gradient(&self, p: &V3) -> V3 {
        let n = norm(p);
        if n > 0.0 {
            scl(p, 1.0 / n)
        } else {
            [0.0, 0.0, 1.0]
        }
    }
    fn aabb(&self) -> (V3, V3) {
        ([0.0; 3], [self.radius; 3])
    }
}

/// Torus about `z`: `φ(x) = |(ρ − R, z)| − r`, `ρ = |(x, y)|`.
#[derive(Clone, Copy, Debug)]
pub struct SdfTorus {
    pub big: f64,
    pub small: f64,
}

impl SignedDistance for SdfTorus {
    fn distance(&self, p: &V3) -> f64 {
        let rho = (p[0] * p[0] + p[1] * p[1]).sqrt();
        ((rho - self.big).powi(2) + p[2] * p[2]).sqrt() - self.small
    }
    fn gradient(&self, p: &V3) -> V3 {
        let rho = (p[0] * p[0] + p[1] * p[1]).sqrt();
        let (ux, uy) = if rho > 0.0 {
            (p[0] / rho, p[1] / rho)
        } else {
            (1.0, 0.0)
        };
        let q = [rho - self.big, p[2]];
        let l = (q[0] * q[0] + q[1] * q[1]).sqrt();
        if l == 0.0 {
            return [0.0, 0.0, 1.0];
        }
        [q[0] / l * ux, q[0] / l * uy, q[1] / l]
    }
    fn aabb(&self) -> (V3, V3) {
        let e = self.big + self.small;
        ([0.0; 3], [e, e, self.small])
    }
}

/// A local minimum of `φ` over a placed convex shape (field frame).
#[derive(Clone, Copy, Debug)]
pub struct SdfMin {
    pub value: f64,
    pub point: V3,
    /// Frank–Wolfe gap at termination.
    pub gap: f64,
    pub iterations: usize,
}

fn golden(f: impl Fn(f64) -> f64) -> (f64, f64) {
    // minimise f on [0, 1] (unimodal assumed; endpoints included)
    let g = 0.5 * (5f64.sqrt() - 1.0);
    let (mut a, mut b) = (0.0, 1.0);
    let (mut c, mut d) = (b - g * (b - a), a + g * (b - a));
    let (mut fc, mut fd) = (f(c), f(d));
    for _ in 0..60 {
        if fc < fd {
            b = d;
            d = c;
            fd = fc;
            c = b - g * (b - a);
            fc = f(c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + g * (b - a);
            fd = f(d);
        }
        if b - a < 1e-15 {
            break;
        }
    }
    let mut best = if fc < fd { (c, fc) } else { (d, fd) };
    for t in [0.0, 1.0] {
        let v = f(t);
        if v < best.1 {
            best = (t, v);
        }
    }
    best
}

/// Euclidean projection of `y` onto the placed shape (field frame): `y` itself when inside.
fn project(s: &Shape, lpos: &V3, lmat: &M3, y: &V3) -> V3 {
    let pt = Shape::Poly(crate::shape::Poly::new(&[*y]));
    let r = crate::convex::query(
        &crate::convex::Placed {
            shape: s,
            pos: *lpos,
            mat: *lmat,
        },
        &crate::convex::Placed {
            shape: &pt,
            pos: [0.0; 3],
            mat: crate::math::IDENTITY,
        },
        &crate::convex::ConvexOptions::default(),
    );
    if r.dist <= 0.0 {
        *y
    } else {
        r.p1
    }
}

/// Minimise `φ` over the shape (pose in the field frame) from `x0` (a point of the shape):
/// conditional-gradient steps (at most [`SDF_FW_ITERS`]), then projected-gradient steps with
/// exact projections (the convex solver) and a halving step size, which converge where
/// Frank–Wolfe zig-zags (minima on faces of polytopes).
pub fn sdf_minimum(sdf: &dyn SignedDistance, s: &Shape, lpos: &V3, lmat: &M3, x0: &V3) -> SdfMin {
    let scale = s.rbound().max(1e-300);
    let sup = |d: &V3| {
        let (p, _) = support_local(s, &mul_mtv(lmat, d), NO_HINT);
        add(&mul_mv(lmat, &p), lpos)
    };
    let mut x = *x0;
    let mut fx = sdf.distance(&x);
    let mut gap;
    let mut it = 0;
    while it < SDF_FW_ITERS {
        it += 1;
        let g = sdf.gradient(&x);
        let sp = sup(&scl(&g, -1.0));
        let dir = sub(&sp, &x);
        gap = dot(&g, &scl(&dir, -1.0));
        if gap <= SDF_TOL * scale {
            return SdfMin {
                value: fx,
                point: x,
                gap,
                iterations: it,
            };
        }
        let (t, ft) = golden(|t| sdf.distance(&add_scl(&x, &dir, t)));
        if ft >= fx || t == 0.0 {
            break;
        }
        x = add_scl(&x, &dir, t);
        fx = ft;
    }
    // projected gradient
    let mut step = 0.25 * scale;
    while it < SDF_ITERS && step > 1e-16 * scale {
        it += 1;
        let g = sdf.gradient(&x);
        let y = project(s, lpos, lmat, &add_scl(&x, &g, -step));
        let fy = sdf.distance(&y);
        if fy < fx {
            x = y;
            fx = fy;
            step *= 1.5;
        } else {
            step *= 0.5;
        }
    }
    let g = sdf.gradient(&x);
    gap = dot(&g, &sub(&x, &sup(&scl(&g, -1.0))));
    SdfMin {
        value: fx,
        point: x,
        gap,
        iterations: it,
    }
}

/// Contacts of a convex shape (geom 1) with a signed-distance field (geom 2): the distinct
/// local minima of `φ` over the shape below `margin`, deepest first, at most `con.len()`.
/// Normal from the shape to the field (`−∇φ`); position half-way between the shape's point and
/// the field's surface along the normal.
#[expect(clippy::too_many_arguments, reason = "two placed shapes and a margin")]
pub fn collide(
    con: &mut [PreContact],
    margin: f64,
    s: &Shape,
    spos: &V3,
    smat: &M3,
    sdf: &dyn SignedDistance,
    fpos: &V3,
    fmat: &M3,
) -> usize {
    let lpos = mul_mtv(fmat, &sub(spos, fpos));
    let lmat = mul_mtm(fmat, smat);
    let sup = |d: &V3| {
        let (p, _) = support_local(s, &mul_mtv(&lmat, d), NO_HINT);
        add(&mul_mv(&lmat, &p), &lpos)
    };
    // quick reject: field bounds against the shape's bounding sphere
    let (fc, fh) = sdf.aabb();
    let mut gap2 = 0.0;
    for k in 0..3 {
        let g = ((lpos[k] - fc[k]).abs() - fh[k] - s.rbound()).max(0.0);
        gap2 += g * g;
    }
    if gap2.sqrt() > margin.max(0.0) {
        return 0;
    }
    let mut starts: [V3; 15] = [lpos; 15];
    let dirs: [V3; 14] = [
        [1.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, -1.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 0.0, -1.0],
        [1.0, 1.0, 1.0],
        [1.0, 1.0, -1.0],
        [1.0, -1.0, 1.0],
        [1.0, -1.0, -1.0],
        [-1.0, 1.0, 1.0],
        [-1.0, 1.0, -1.0],
        [-1.0, -1.0, 1.0],
        [-1.0, -1.0, -1.0],
    ];
    for (k, d) in dirs.iter().enumerate() {
        starts[k + 1] = sup(d);
    }
    let scale = s.rbound().max(1e-300);
    let mut mins: [SdfMin; 15] = [SdfMin {
        value: f64::INFINITY,
        point: [0.0; 3],
        gap: 0.0,
        iterations: 0,
    }; 15];
    let mut nm = 0;
    for x0 in &starts {
        let m = sdf_minimum(sdf, s, &lpos, &lmat, x0);
        if m.value >= margin {
            continue;
        }
        // distinct from those found (1e-6 of the shape's size)
        if mins[..nm]
            .iter()
            .any(|o| norm(&sub(&o.point, &m.point)) < 1e-6 * scale)
        {
            continue;
        }
        mins[nm] = m;
        nm += 1;
    }
    mins[..nm].sort_by(|a, b| {
        a.value
            .total_cmp(&b.value)
            .then(a.point[0].total_cmp(&b.point[0]))
    });
    let n = nm.min(con.len());
    for (c, m) in con.iter_mut().zip(&mins[..n]) {
        let g = sdf.gradient(&m.point);
        let nrm = scl(&g, -1.0);
        c.dist = m.value;
        // the field's surface is at distance `value` along the gradient direction
        let mid = add_scl(&m.point, &g, -0.5 * m.value);
        c.pos = add(&mul_mv(fmat, &mid), fpos);
        c.normal = mul_mv(fmat, &nrm);
        c.tangent = [0.0; 3];
    }
    n
}
