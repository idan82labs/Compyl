//! Wrench-equivalence gate of contact manifolds against a dense reference.
//!
//! For a penetrating pose the contact patch is sampled on a grid in the contact plane: a
//! sample belongs to the patch when the line through it along the normal meets both solids
//! with overlapping intervals (the overlap is the local depth). Normal forces at manifold
//! points span exactly the wrenches whose centre of pressure lies in the convex hull of the
//! points (in the contact plane), so the manifold is wrench-equivalent to the patch when the
//! two hulls agree. Metrics, relative to the patch diameter:
//!
//! * coverage (point loads): the farthest patch-hull vertex from the manifold hull — a load
//!   the patch can carry that the manifold cannot;
//! * coverage (random pressure): the farthest centre of pressure of 200 random positive
//!   pressure fields `depth · max(0, 1 + g·x)` from the manifold hull;
//! * soundness: the farthest manifold point from the patch hull — a moment the manifold
//!   allows that the patch cannot.

use forma_collide::math::{add, add_scl, cross, dot, norm, normalized, sub, M3, V3};
use forma_collide::query::ray_shape;
use forma_collide::Shape;

pub type P2 = [f64; 2];

pub fn hull2(mut p: Vec<P2>) -> Vec<P2> {
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let cr = |o: &P2, a: &P2, b: &P2| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut h: Vec<P2> = Vec::new();
    for pass in 0..2 {
        let start = h.len();
        let it: Vec<P2> = if pass == 0 {
            p.clone()
        } else {
            p.iter().rev().copied().collect()
        };
        for q in it {
            while h.len() >= start + 2 && cr(&h[h.len() - 2], &h[h.len() - 1], &q) <= 0.0 {
                h.pop();
            }
            h.push(q);
        }
        h.pop();
    }
    h
}

/// Distance of a point to a convex polygon (counter-clockwise); 0 inside.
pub fn dist_to_hull(q: &P2, poly: &[P2]) -> f64 {
    if poly.is_empty() {
        return f64::INFINITY;
    }
    if poly.len() == 1 {
        return ((q[0] - poly[0][0]).powi(2) + (q[1] - poly[0][1]).powi(2)).sqrt();
    }
    let n = poly.len();
    let mut inside = n >= 3;
    let mut best = f64::MAX;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let e = [b[0] - a[0], b[1] - a[1]];
        let w = [q[0] - a[0], q[1] - a[1]];
        if e[0] * w[1] - e[1] * w[0] < 0.0 {
            inside = false;
        }
        let ee = e[0] * e[0] + e[1] * e[1];
        let t = if ee > 0.0 {
            ((w[0] * e[0] + w[1] * e[1]) / ee).clamp(0.0, 1.0)
        } else {
            0.0
        };
        best = best.min(((w[0] - t * e[0]).powi(2) + (w[1] - t * e[1]).powi(2)).sqrt());
    }
    if inside {
        0.0
    } else {
        best
    }
}

/// Interval `[t0, t1]` of the line `o + t·n` inside a placed shape (a plane is the half-space
/// below it); `None` if the line misses.
fn interval(s: &Shape, pos: &V3, mat: &M3, o: &V3, n: &V3, reach: f64) -> Option<(f64, f64)> {
    let far = 4.0 * reach + 1.0;
    if let Shape::Plane = s {
        let z = [mat[2], mat[5], mat[8]];
        let dn = dot(&z, n);
        let h = dot(&z, &sub(o, pos));
        if dn.abs() < 1e-12 {
            return if h <= 0.0 { Some((-far, far)) } else { None };
        }
        let t = -h / dn;
        return Some(if dn > 0.0 { (-far, t) } else { (t, far) });
    }
    // rays start on the shape's bounding sphere (the quadratics lose digits with distance)
    let r = s.rbound() * (1.0 + 1e-9) + 1e-300;
    let tc = dot(n, &sub(pos, o));
    let a = add_scl(o, n, tc - r);
    let b = add_scl(o, n, tc + r);
    let (t_in, _) = ray_shape(s, pos, mat, &a, n, 2.0 * r)?;
    let (t_out, _) = ray_shape(s, pos, mat, &b, &forma_collide::math::scl(n, -1.0), 2.0 * r)?;
    Some((tc - r + t_in, tc + r - t_out))
}

fn support_dist(s: &Shape, pos: &V3, mat: &M3, d: &V3) -> f64 {
    if let Shape::Plane = s {
        return f64::INFINITY;
    }
    let ld = forma_collide::math::mul_mtv(mat, d);
    let (lp, _) = forma_collide::shape::support_local(s, &ld, forma_collide::mesh::NO_HINT);
    dot(&add(&forma_collide::math::mul_mv(mat, &lp), pos), d)
}

pub struct Patch {
    pub hull: Vec<P2>,
    pub diam: f64,
    pub samples: Vec<(P2, f64)>,
    pub all: Vec<P2>,
    pub basis: (V3, V3, V3),
    pub n: V3,
    pub reach: f64,
}

/// Dense contact patch of two placed shapes in the plane through `o` normal to `n`.
#[expect(
    clippy::too_many_arguments,
    reason = "two placed shapes, a plane and a resolution"
)]
pub fn patch(
    s1: &Shape,
    p1: &V3,
    m1: &M3,
    s2: &Shape,
    p2: &V3,
    m2: &M3,
    o: &V3,
    n: &V3,
    res: usize,
) -> Patch {
    let n = normalized(n);
    let mut t1 = cross(&n, &[1.0, 0.0, 0.0]);
    if norm(&t1) < 0.5 {
        t1 = cross(&n, &[0.0, 1.0, 0.0]);
    }
    let t1 = normalized(&t1);
    let t2 = cross(&n, &t1);
    let reach = s1.rbound().max(s2.rbound()) + norm(&sub(p1, p2)) + norm(&sub(o, p1));
    let range = |t: &V3| -> (f64, f64) {
        let mt = forma_collide::math::scl(t, -1.0);
        let hi = support_dist(s1, p1, m1, t).min(support_dist(s2, p2, m2, t)) - dot(o, t);
        let lo = -(support_dist(s1, p1, m1, &mt).min(support_dist(s2, p2, m2, &mt)) - dot(o, &mt));
        (lo, hi)
    };
    let (mut u0, mut u1) = range(&t1);
    let (mut v0, mut v1) = range(&t2);
    // four levels: each grid is refined to the bounding box (plus one cell) of every sample
    // found so far and of the contact point, so small patches of large shapes are resolved;
    // the hull is that of all samples, pressures use the finest level
    let mut samples = Vec::new();
    let mut all: Vec<P2> = Vec::new();
    let mut bb = [0.0f64, 0.0, 0.0, 0.0];
    for _level in 0..4 {
        samples.clear();
        let (du, dv) = ((u1 - u0) / res as f64, (v1 - v0) / res as f64);
        for i in 0..res {
            for j in 0..res {
                let u = u0 + du * (i as f64 + 0.5);
                let v = v0 + dv * (j as f64 + 0.5);
                let q = add(&add_scl(o, &t1, u), &forma_collide::math::scl(&t2, v));
                if let (Some(a), Some(b)) = (
                    interval(s1, p1, m1, &q, &n, reach),
                    interval(s2, p2, m2, &q, &n, reach),
                ) {
                    let ov = a.1.min(b.1) - a.0.max(b.0);
                    if ov > 0.0 {
                        samples.push(([u, v], ov));
                        all.push([u, v]);
                        bb = [bb[0].min(u), bb[1].max(u), bb[2].min(v), bb[3].max(v)];
                    }
                }
            }
        }
        (u0, u1, v0, v1) = (bb[0] - du, bb[1] + du, bb[2] - dv, bb[3] + dv);
    }
    let hull = hull2(all.clone());
    let mut diam: f64 = 0.0;
    for a in &hull {
        for b in &hull {
            diam = diam.max(((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt());
        }
    }
    Patch {
        hull,
        diam,
        samples,
        all,
        basis: (t1, t2, *o),
        n,
        reach,
    }
}

/// Add to the patch every manifold point whose line along the normal meets both solids with
/// overlapping intervals (directly, or after a move of 1e-6 patch diameters towards the patch
/// centroid, for points on the boundary): such points belong to the patch, which the grid
/// samples may under-resolve for slivers.
#[expect(
    clippy::too_many_arguments,
    reason = "two placed shapes and the points"
)]
pub fn augment(
    patch: &mut Patch,
    s1: &Shape,
    p1: &V3,
    m1: &M3,
    s2: &Shape,
    p2: &V3,
    m2: &M3,
    pts: &[V3],
) {
    let (t1, t2, o) = patch.basis;
    let c = patch
        .all
        .iter()
        .fold([0.0, 0.0], |a, q| [a[0] + q[0], a[1] + q[1]]);
    let c = [
        c[0] / patch.all.len().max(1) as f64,
        c[1] / patch.all.len().max(1) as f64,
    ];
    let inside = |q: &P2| {
        let x = add(
            &add_scl(&o, &t1, q[0]),
            &forma_collide::math::scl(&t2, q[1]),
        );
        match (
            interval(s1, p1, m1, &x, &patch.n, patch.reach),
            interval(s2, p2, m2, &x, &patch.n, patch.reach),
        ) {
            (Some(a), Some(b)) => a.1.min(b.1) - a.0.max(b.0) > 0.0,
            _ => false,
        }
    };
    let mut added = false;
    for p in pts {
        let w = sub(p, &o);
        let q = [dot(&w, &t1), dot(&w, &t2)];
        let d = ((c[0] - q[0]).powi(2) + (c[1] - q[1]).powi(2))
            .sqrt()
            .max(1e-300);
        let e = 1e-6 * patch.diam.max(1e-300) / d;
        let q2 = [q[0] + e * (c[0] - q[0]), q[1] + e * (c[1] - q[1])];
        if inside(&q) || inside(&q2) {
            patch.all.push(q);
            added = true;
        }
    }
    if added {
        patch.hull = hull2(patch.all.clone());
        let mut diam: f64 = 0.0;
        for a in &patch.hull {
            for b in &patch.hull {
                diam = diam.max(((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt());
            }
        }
        patch.diam = diam;
    }
}

pub struct Metrics {
    pub coverage_point: f64,
    pub coverage_random: f64,
    pub soundness: f64,
}

pub fn compare(patch: &Patch, points: &[V3], seed: &mut u64) -> Metrics {
    let (t1, t2, o) = patch.basis;
    let proj: Vec<P2> = points
        .iter()
        .map(|p| [dot(&sub(p, &o), &t1), dot(&sub(p, &o), &t2)])
        .collect();
    let mh = hull2(proj.clone());
    let d = patch.diam.max(1e-300);
    let coverage_point = patch
        .hull
        .iter()
        .map(|q| dist_to_hull(q, &mh))
        .fold(0.0, f64::max)
        / d;
    let soundness = proj
        .iter()
        .map(|q| dist_to_hull(q, &patch.hull))
        .fold(0.0, f64::max)
        / d;
    let mut rnd = || {
        *seed ^= *seed << 13;
        *seed ^= *seed >> 7;
        *seed ^= *seed << 17;
        (*seed >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    };
    let mut coverage_random: f64 = 0.0;
    for _ in 0..200 {
        let g = [rnd() * 8.0 / d, rnd() * 8.0 / d];
        let (mut w, mut c) = (0.0, [0.0, 0.0]);
        for (x, depth) in &patch.samples {
            let p = depth * (1.0 + g[0] * x[0] + g[1] * x[1]).max(0.0);
            w += p;
            c[0] += p * x[0];
            c[1] += p * x[1];
        }
        if w > 0.0 {
            let cop = [c[0] / w, c[1] / w];
            coverage_random = coverage_random.max(dist_to_hull(&cop, &mh) / d);
        }
    }
    Metrics {
        coverage_point,
        coverage_random,
        soundness,
    }
}
