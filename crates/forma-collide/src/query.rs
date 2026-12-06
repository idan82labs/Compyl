//! Queries beyond the reference's collision pass: signed distance and closest points between
//! geoms or bodies ("how much clearance?"), ray casts, and time of impact by conservative
//! advancement (for fast, small bodies).

use crate::collider::Collider;
use crate::convex::{query, ConvexOptions, Placed};
use crate::math::{
    add, add_scl, col, dot, mul_mtv, mul_mv, norm, quat2mat, scl, sqrt, sub, M3, V3,
};
use crate::shape::{support_local, Shape};

/// Signed distance between two geoms and the closest points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Distance {
    /// Signed distance (negative: penetration depth).
    pub dist: f64,
    /// Closest point on each geom (on penetration: the deepest points).
    pub p1: V3,
    pub p2: V3,
    /// Unit normal from geom 1 towards geom 2.
    pub normal: V3,
    pub geom1: usize,
    pub geom2: usize,
    /// Certified bound on the error of `dist`.
    pub err: f64,
}

fn placed<'a>(shape: &'a Shape, pos: &V3, mat: &M3) -> Placed<'a> {
    Placed {
        shape,
        pos: *pos,
        mat: *mat,
    }
}

/// Signed distance between two placed shapes (any types; a plane is the half-space below it).
pub fn shape_distance(
    s1: &Shape,
    pos1: &V3,
    mat1: &M3,
    s2: &Shape,
    pos2: &V3,
    mat2: &M3,
    opt: &ConvexOptions,
) -> Option<Distance> {
    let plane_vs = |pp: &V3, pm: &M3, s: &Shape, p: &V3, m: &M3| -> Option<Distance> {
        if matches!(s, Shape::Plane | Shape::HeightField(_) | Shape::Sdf(_)) {
            return None;
        }
        let n = col(pm, 2);
        let (lv, _) = support_local(s, &mul_mtv(m, &scl(&n, -1.0)), crate::mesh::NO_HINT);
        let v = add(&mul_mv(m, &lv), p);
        let d = dot(&n, &sub(&v, pp));
        Some(Distance {
            dist: d,
            p1: add_scl(&v, &n, -d),
            p2: v,
            normal: n,
            geom1: 0,
            geom2: 0,
            err: 0.0,
        })
    };
    match (s1, s2) {
        (Shape::Plane, _) => plane_vs(pos1, mat1, s2, pos2, mat2),
        (_, Shape::Plane) => plane_vs(pos2, mat2, s1, pos1, mat1).map(|d| Distance {
            p1: d.p2,
            p2: d.p1,
            normal: scl(&d.normal, -1.0),
            ..d
        }),
        (Shape::HeightField(_) | Shape::Sdf(_), _) | (_, Shape::HeightField(_) | Shape::Sdf(_)) => {
            None
        }
        _ => {
            let r = query(&placed(s1, pos1, mat1), &placed(s2, pos2, mat2), opt);
            Some(Distance {
                dist: r.dist,
                p1: r.p1,
                p2: r.p2,
                normal: r.normal,
                geom1: 0,
                geom2: 0,
                err: r.err,
            })
        }
    }
}

impl Collider {
    /// Signed distance between two geoms at the current poses.
    pub fn geom_distance(&self, g1: usize, g2: usize) -> Option<Distance> {
        shape_distance(
            &self.geoms[g1].shape,
            &self.geom_xpos[g1],
            &self.geom_xmat[g1],
            &self.geoms[g2].shape,
            &self.geom_xpos[g2],
            &self.geom_xmat[g2],
            &self.opts.convex,
        )
        .map(|d| Distance {
            geom1: g1,
            geom2: g2,
            ..d
        })
    }

    /// Clearance between two bodies: the smallest signed distance over their collidable geom
    /// pairs (filters are not applied: this is a geometric question), or `None` if a body has
    /// no collidable geom.
    pub fn body_distance(&self, b1: usize, b2: usize) -> Option<Distance> {
        let mut best: Option<Distance> = None;
        for g1 in 0..self.geoms.len() {
            if self.geoms[g1].body != b1
                || (self.geoms[g1].contype == 0 && self.geoms[g1].conaffinity == 0)
            {
                continue;
            }
            for g2 in 0..self.geoms.len() {
                if self.geoms[g2].body != b2
                    || (self.geoms[g2].contype == 0 && self.geoms[g2].conaffinity == 0)
                {
                    continue;
                }
                if let Some(d) = self.geom_distance(g1, g2) {
                    if best.map(|b| d.dist < b.dist).unwrap_or(true) {
                        best = Some(d);
                    }
                }
            }
        }
        best
    }

    /// First hit of the ray `origin + t·dir`, `t ∈ [0, tmax]`, `dir` unit, against the geoms
    /// accepted by `filter`; returns `(t, geom, unit normal)`.
    pub fn ray(
        &self,
        origin: &V3,
        dir: &V3,
        tmax: f64,
        filter: impl Fn(usize) -> bool,
    ) -> Option<(f64, usize, V3)> {
        let mut best: Option<(f64, usize, V3)> = None;
        for g in 0..self.geoms.len() {
            if !filter(g) {
                continue;
            }
            let lim = best.map(|b| b.0).unwrap_or(tmax);
            if let Some((t, n)) = ray_shape(
                &self.geoms[g].shape,
                &self.geom_xpos[g],
                &self.geom_xmat[g],
                origin,
                dir,
                lim,
            ) {
                best = Some((t, g, n));
            }
        }
        best
    }
}

/// Ray against one placed shape: `(t, world normal)` of the first entry with `t ∈ [0, tmax]`;
/// an origin inside the solid hits at `t = 0`.
pub fn ray_shape(
    shape: &Shape,
    pos: &V3,
    mat: &M3,
    origin: &V3,
    dir: &V3,
    tmax: f64,
) -> Option<(f64, V3)> {
    let o = mul_mtv(mat, &sub(origin, pos));
    let d = mul_mtv(mat, dir);
    let hit = ray_local(shape, &o, &d)?;
    if hit.0 < 0.0 || hit.0 > tmax {
        return None;
    }
    Some((hit.0, mul_mv(mat, &hit.1)))
}

fn quad_first(a: f64, b: f64, c: f64) -> Option<f64> {
    // smallest root t >= 0 of a t² + 2 b t + c (c <= 0: inside, t = 0)
    if c <= 0.0 {
        return Some(0.0);
    }
    if a <= 0.0 {
        return None;
    }
    let disc = b * b - a * c;
    if disc < 0.0 || b >= 0.0 {
        return None;
    }
    // numerically stable smaller root
    let q = -b + sqrt(disc);
    Some(c / q)
}

fn ray_local(shape: &Shape, o: &V3, d: &V3) -> Option<(f64, V3)> {
    match shape {
        Shape::Plane => {
            if o[2] <= 0.0 {
                return Some((0.0, [0.0, 0.0, 1.0]));
            }
            if d[2] >= 0.0 {
                return None;
            }
            Some((-o[2] / d[2], [0.0, 0.0, 1.0]))
        }
        Shape::Sphere { radius } => {
            let t = quad_first(dot(d, d), dot(o, d), dot(o, o) - radius * radius)?;
            let p = add_scl(o, d, t);
            Some((t, scl(&p, 1.0 / norm(&p).max(1e-300))))
        }
        Shape::Ellipsoid { radii } => {
            let os = [o[0] / radii[0], o[1] / radii[1], o[2] / radii[2]];
            let ds = [d[0] / radii[0], d[1] / radii[1], d[2] / radii[2]];
            let t = quad_first(dot(&ds, &ds), dot(&os, &ds), dot(&os, &os) - 1.0)?;
            let p = add_scl(o, d, t);
            let mut n = [
                p[0] / (radii[0] * radii[0]),
                p[1] / (radii[1] * radii[1]),
                p[2] / (radii[2] * radii[2]),
            ];
            let l = norm(&n).max(1e-300);
            n = scl(&n, 1.0 / l);
            Some((t, n))
        }
        Shape::Capsule {
            radius,
            half_length,
        } => {
            let mut best: Option<(f64, V3)> = None;
            let mut take = |t: f64, n: V3| {
                if best.map(|b| t < b.0).unwrap_or(true) {
                    best = Some((t, n));
                }
            };
            // cylinder side
            let a = d[0] * d[0] + d[1] * d[1];
            let b = o[0] * d[0] + o[1] * d[1];
            let c = o[0] * o[0] + o[1] * o[1] - radius * radius;
            if let Some(t) = quad_first(a, b, c) {
                let p = add_scl(o, d, t);
                if p[2].abs() <= *half_length {
                    let l = sqrt(p[0] * p[0] + p[1] * p[1]).max(1e-300);
                    take(t, [p[0] / l, p[1] / l, 0.0]);
                }
            }
            for s in [-1.0, 1.0] {
                let oc = [o[0], o[1], o[2] - s * half_length];
                if let Some(t) = quad_first(dot(d, d), dot(&oc, d), dot(&oc, &oc) - radius * radius)
                {
                    let p = add_scl(&oc, d, t);
                    take(t, scl(&p, 1.0 / norm(&p).max(1e-300)));
                }
            }
            best
        }
        Shape::Cylinder {
            radius,
            half_length,
        } => {
            let inside = o[0] * o[0] + o[1] * o[1] <= radius * radius && o[2].abs() <= *half_length;
            if inside {
                return Some((0.0, [0.0, 0.0, 1.0]));
            }
            let mut best: Option<(f64, V3)> = None;
            let a = d[0] * d[0] + d[1] * d[1];
            let b = o[0] * d[0] + o[1] * d[1];
            let c = o[0] * o[0] + o[1] * o[1] - radius * radius;
            if c > 0.0 {
                if let Some(t) = quad_first(a, b, c) {
                    let p = add_scl(o, d, t);
                    if p[2].abs() <= *half_length {
                        let l = sqrt(p[0] * p[0] + p[1] * p[1]).max(1e-300);
                        best = Some((t, [p[0] / l, p[1] / l, 0.0]));
                    }
                }
            }
            for s in [-1.0f64, 1.0] {
                if d[2] * s >= 0.0 {
                    continue;
                }
                let t = (s * half_length - o[2]) / d[2];
                if t >= 0.0 {
                    let p = add_scl(o, d, t);
                    if p[0] * p[0] + p[1] * p[1] <= radius * radius
                        && best.map(|b| t < b.0).unwrap_or(true)
                    {
                        best = Some((t, [0.0, 0.0, s]));
                    }
                }
            }
            best
        }
        Shape::Box { half } => {
            let mut tin = 0.0f64;
            let mut tout = f64::INFINITY;
            let mut nin = [0.0; 3];
            for k in 0..3 {
                if d[k] == 0.0 {
                    if o[k].abs() > half[k] {
                        return None;
                    }
                    continue;
                }
                let t1 = (-half[k] - o[k]) / d[k];
                let t2 = (half[k] - o[k]) / d[k];
                let (ta, tb, s) = if t1 < t2 {
                    (t1, t2, -1.0)
                } else {
                    (t2, t1, 1.0)
                };
                if ta > tin {
                    tin = ta;
                    nin = [0.0; 3];
                    nin[k] = s;
                }
                tout = tout.min(tb);
                if tin > tout {
                    return None;
                }
            }
            Some((
                tin,
                if nin == [0.0; 3] {
                    [0.0, 0.0, 1.0]
                } else {
                    nin
                },
            ))
        }
        Shape::Convex(h) => {
            let mut tin = 0.0f64;
            let mut tout = f64::INFINITY;
            let mut nin = [0.0, 0.0, 1.0];
            for (n, off) in h.tri_normals.iter().zip(&h.tri_offsets) {
                let dn = dot(n, d);
                let on = dot(n, o) - off;
                if dn == 0.0 {
                    if on > 0.0 {
                        return None;
                    }
                    continue;
                }
                let t = -on / dn;
                if dn < 0.0 {
                    if t > tin {
                        tin = t;
                        nin = *n;
                    }
                } else {
                    tout = tout.min(t);
                }
                if tin > tout {
                    return None;
                }
            }
            Some((tin, nin))
        }
        Shape::Poly(p) => ray_poly(p, o, d),
        Shape::HeightField(_) | Shape::Sdf(_) => None,
    }
}

/// First hit of a ray on a small polytope: triangles by Möller–Trumbore; other vertex sets
/// by the hull's faces, enumerated by brute force (every plane through three vertices with
/// all vertices on one side), which is fine for ≤ 8 vertices.
fn ray_poly(p: &crate::shape::Poly, o: &V3, d: &V3) -> Option<(f64, V3)> {
    let v = p.pts();
    let mut best: Option<(f64, V3)> = None;
    let n = v.len();
    let mut tri = |a: &V3, b: &V3, c: &V3| {
        let e1 = sub(b, a);
        let e2 = sub(c, a);
        let h = crate::math::cross(d, &e2);
        let det = dot(&e1, &h);
        if det.abs() < 1e-300 {
            return;
        }
        let s = sub(o, a);
        let u = dot(&s, &h) / det;
        if !(0.0..=1.0).contains(&u) {
            return;
        }
        let q = crate::math::cross(&s, &e1);
        let w = dot(d, &q) / det;
        if w < 0.0 || u + w > 1.0 {
            return;
        }
        let t = dot(&e2, &q) / det;
        if t >= 0.0 && best.is_none_or(|b| t < b.0) {
            let mut nrm = crate::math::normalized(&crate::math::cross(&e1, &e2));
            if dot(&nrm, d) > 0.0 {
                nrm = scl(&nrm, -1.0);
            }
            best = Some((t, nrm));
        }
    };
    if n == 3 {
        tri(&v[0], &v[1], &v[2]);
        return best;
    }
    for i in 0..n {
        for j in i + 1..n {
            for k in j + 1..n {
                let nrm = crate::math::cross(&sub(&v[j], &v[i]), &sub(&v[k], &v[i]));
                if norm(&nrm) < 1e-300 {
                    continue;
                }
                let side = |x: &V3| dot(&nrm, &sub(x, &v[i]));
                let (mut pos, mut neg) = (false, false);
                for x in v {
                    let sd = side(x);
                    pos |= sd > 1e-12 * norm(&nrm);
                    neg |= sd < -1e-12 * norm(&nrm);
                }
                if !(pos && neg) {
                    tri(&v[i], &v[j], &v[k]);
                }
            }
        }
    }
    best
}

/// Rigid motion over a step: linear velocity of the geom origin and angular velocity (world).
#[derive(Clone, Copy, Debug, Default)]
pub struct Motion {
    pub lin: V3,
    pub ang: V3,
}

fn advance(pos: &V3, mat: &M3, m: &Motion, t: f64) -> (V3, M3) {
    let p = add_scl(pos, &m.lin, t);
    let w = norm(&m.ang);
    if w * t == 0.0 {
        return (p, *mat);
    }
    let q = crate::math::axis_angle_quat(&scl(&m.ang, 1.0 / w), w * t);
    let rot = quat2mat(&q);
    (p, crate::math::mul_mm(&rot, mat))
}

/// Time of impact in `[0, tmax]` of two shapes under constant motions (conservative
/// advancement, Mirtich 1996): the first `t` at which the signed distance drops to `target`
/// (≥ 0, e.g. a contact margin), within `tol`.
///
/// Never tunnels. Each advance is the distance over a bound on how fast any point of shape 2
/// can approach shape 1 along the current separating normal `n`:
/// `max(0, −(v₂ − v₁)·n) + |ω₁| r₁ + |ω₂| r₂` (the plane normal to `n` between the shapes
/// keeps them apart until points cross it, so the distance cannot fall faster). For pure
/// translation the distance is convex in time and the step is Newton's, so grazing motions
/// converge in a few steps. Returns `None` only when no impact happens in `[0, tmax]`
/// (receding with no rotation, or advanced past `tmax`); if the iteration cap is reached first,
/// the time reached so far is returned — a conservative time, before any impact, never a
/// false "no impact".
#[expect(
    clippy::too_many_arguments,
    reason = "two shapes, their poses and motions"
)]
pub fn time_of_impact(
    s1: &Shape,
    pos1: &V3,
    mat1: &M3,
    m1: &Motion,
    s2: &Shape,
    pos2: &V3,
    mat2: &M3,
    m2: &Motion,
    tmax: f64,
    target: f64,
    tol: f64,
) -> Option<f64> {
    let opt = ConvexOptions::default();
    let r1 = s1.rbound();
    let r2 = s2.rbound();
    let rel = sub(&m2.lin, &m1.lin);
    let rot = norm(&m1.ang) * r1 + norm(&m2.ang) * r2;
    let mut t = 0.0;
    for _ in 0..TOI_ITERS {
        let (p1, q1) = advance(pos1, mat1, m1, t);
        let (p2, q2) = advance(pos2, mat2, m2, t);
        let d = shape_distance(s1, &p1, &q1, s2, &p2, &q2, &opt)?;
        // the certified lower bound of the distance (never advance on an overestimate)
        let dl = d.dist - d.err;
        if dl <= target + tol {
            return Some(t);
        }
        let bound = (-dot(&rel, &d.normal)).max(0.0) + rot;
        if bound <= 0.0 {
            return None;
        }
        t += (dl - target) / bound;
        if t > tmax {
            return None;
        }
    }
    Some(t)
}

/// Iteration cap of [`time_of_impact`].
pub const TOI_ITERS: usize = 10_000;
