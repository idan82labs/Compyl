//! Closed-form gate, independent of any engine: signed distances and normals of plane, sphere,
//! capsule and box pairs at random poses against formulas written here from first principles
//! (not the colliders' code paths).
//!
//! * analytic colliders (plane–sphere/capsule/box, sphere–sphere/capsule/box,
//!   capsule–capsule): deepest contact distance and its normal;
//! * box–box and capsule–box through the colliders the collision pass uses (default
//!   options): signed distance by feature enumeration (separated: every vertex against the
//!   other box and every edge pair; penetrating box–box: the 15 separating axes). Separated
//!   box–box poses are graded through the distance query: within the margin the collider
//!   reports MuJoCo's separating-axis gap, a lower bound of the distance, by design.

use forma_collide::math::{
    add, add_scl, col, cross, dot, mul_mtv, mul_mv, norm, quat2mat, scl, sub, M3, V3,
};
use forma_collide::Shape;

use crate::{run_pair, Gates};

pub struct Rng(u64);
impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn u(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn r(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.u()
    }
    pub fn rot(&mut self) -> M3 {
        let mut q = [0.0; 4];
        loop {
            for x in &mut q {
                *x = self.r(-1.0, 1.0);
            }
            let n = (q.iter().map(|x| x * x).sum::<f64>()).sqrt();
            if n > 0.1 && n < 1.0 {
                for x in &mut q {
                    *x /= n;
                }
                return quat2mat(&q);
            }
        }
    }
}

/// Closest point on segment `[a, b]` to `p`.
fn seg_point(a: &V3, b: &V3, p: &V3) -> V3 {
    let d = sub(b, a);
    let t = (dot(&sub(p, a), &d) / dot(&d, &d)).clamp(0.0, 1.0);
    add_scl(a, &d, t)
}

/// Closest points of two segments by enumeration: the interior stationary point when it is
/// inside both parameter ranges, and every endpoint against the other segment.
fn seg_seg(a: &V3, b: &V3, c: &V3, d: &V3) -> (V3, V3) {
    let mut best = (f64::MAX, *a, *c);
    let mut consider = |p: V3, q: V3| {
        let dd = norm(&sub(&p, &q));
        if dd < best.0 {
            best = (dd, p, q);
        }
    };
    let u = sub(b, a);
    let v = sub(d, c);
    let w = sub(a, c);
    let (aa, bb, cc, dd, ee) = (
        dot(&u, &u),
        dot(&u, &v),
        dot(&v, &v),
        dot(&u, &w),
        dot(&v, &w),
    );
    let den = aa * cc - bb * bb;
    if den > 1e-14 * aa * cc {
        let s = (bb * ee - cc * dd) / den;
        let t = (aa * ee - bb * dd) / den;
        if (0.0..=1.0).contains(&s) && (0.0..=1.0).contains(&t) {
            consider(add_scl(a, &u, s), add_scl(c, &v, t));
        }
    }
    consider(*a, seg_point(c, d, a));
    consider(*b, seg_point(c, d, b));
    consider(seg_point(a, b, c), *c);
    consider(seg_point(a, b, d), *d);
    (best.1, best.2)
}

/// Signed distance and outward normal (world) of a point to a box.
fn point_box(p: &V3, bp: &V3, bm: &M3, h: &V3) -> (f64, V3) {
    let q = mul_mtv(bm, &sub(p, bp));
    let mut out = [0.0; 3];
    let mut inside = true;
    for k in 0..3 {
        if q[k] > h[k] {
            out[k] = q[k] - h[k];
            inside = false;
        } else if q[k] < -h[k] {
            out[k] = q[k] + h[k];
            inside = false;
        }
    }
    if !inside {
        let d = norm(&out);
        return (d, mul_mv(bm, &scl(&out, 1.0 / d)));
    }
    // inside: the nearest face
    let mut best = (f64::MAX, [0.0; 3]);
    for k in 0..3 {
        for s in [-1.0, 1.0] {
            let d = h[k] - s * q[k];
            if d < best.0 {
                let mut n = [0.0; 3];
                n[k] = s;
                best = (d, n);
            }
        }
    }
    (-best.0, mul_mv(bm, &best.1))
}

fn box_corners(p: &V3, m: &M3, h: &V3) -> [V3; 8] {
    let mut c = [[0.0; 3]; 8];
    for i in 0..8 {
        let l = [
            if i & 1 != 0 { h[0] } else { -h[0] },
            if i & 2 != 0 { h[1] } else { -h[1] },
            if i & 4 != 0 { h[2] } else { -h[2] },
        ];
        c[i] = add(&mul_mv(m, &l), p);
    }
    c
}

fn box_edges(c: &[V3; 8]) -> Vec<(V3, V3)> {
    let mut e = Vec::new();
    for i in 0..8 {
        for k in 0..3 {
            if i & (1 << k) == 0 {
                e.push((c[i], c[i | (1 << k)]));
            }
        }
    }
    e
}

/// Box–box signed distance: separated by vertex/edge enumeration, penetrating by the 15 axes.
fn box_box(p1: &V3, m1: &M3, h1: &V3, p2: &V3, m2: &M3, h2: &V3) -> (f64, V3) {
    // separating-axis depth
    let mut axes: Vec<V3> = Vec::new();
    for k in 0..3 {
        axes.push(col(m1, k));
        axes.push(col(m2, k));
    }
    for i in 0..3 {
        for j in 0..3 {
            let c = cross(&col(m1, i), &col(m2, j));
            let n = norm(&c);
            if n > 1e-9 {
                axes.push(scl(&c, 1.0 / n));
            }
        }
    }
    let rad = |m: &M3, h: &V3, a: &V3| (0..3).map(|k| h[k] * dot(&col(m, k), a).abs()).sum::<f64>();
    let mut sep = (f64::MIN, [0.0; 3]);
    let d12 = sub(p2, p1);
    for a in &axes {
        let s = dot(&d12, a);
        let a = if s < 0.0 { scl(a, -1.0) } else { *a };
        let v = s.abs() - rad(m1, h1, &a) - rad(m2, h2, &a);
        if v > sep.0 {
            sep = (v, a);
        }
    }
    if sep.0 < 0.0 {
        return sep;
    }
    let c1 = box_corners(p1, m1, h1);
    let c2 = box_corners(p2, m2, h2);
    let mut best = (f64::MAX, [0.0; 3]);
    for v in &c1 {
        let (d, n) = point_box(v, p2, m2, h2);
        if d < best.0 {
            best = (d, scl(&n, -1.0));
        }
    }
    for v in &c2 {
        let (d, n) = point_box(v, p1, m1, h1);
        if d < best.0 {
            best = (d, n);
        }
    }
    for (a, b) in box_edges(&c1) {
        for (c, d) in box_edges(&c2) {
            let (x, y) = seg_seg(&a, &b, &c, &d);
            let dd = norm(&sub(&y, &x));
            if dd < best.0 && dd > 0.0 {
                best = (dd, scl(&sub(&y, &x), 1.0 / dd));
            }
        }
    }
    best
}

/// Capsule–box signed distance when the segment is outside the box (else `None`).
fn capsule_box(cp: &V3, cm: &M3, r: f64, hl: f64, bp: &V3, bm: &M3, h: &V3) -> Option<(f64, V3)> {
    let ax = col(cm, 2);
    let a = add_scl(cp, &ax, -hl);
    let b = add_scl(cp, &ax, hl);
    let mut best = (f64::MAX, [0.0; 3]);
    for p in [a, b] {
        let (d, n) = point_box(&p, bp, bm, h);
        if d <= 0.0 {
            return None;
        }
        if d < best.0 {
            best = (d, scl(&n, -1.0));
        }
    }
    let c = box_corners(bp, bm, h);
    for (e0, e1) in box_edges(&c) {
        let (x, y) = seg_seg(&a, &b, &e0, &e1);
        let dd = norm(&sub(&y, &x));
        if dd < best.0 {
            best = (dd, scl(&sub(&y, &x), 1.0 / dd));
        }
    }
    // the segment must not cross the box (a crossing segment has distance 0 to a face)
    let q0 = mul_mtv(bm, &sub(&a, bp));
    let q1 = mul_mtv(bm, &sub(&b, bp));
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for k in 0..3 {
        let d = q1[k] - q0[k];
        if d.abs() < 1e-300 {
            if q0[k].abs() > h[k] {
                t1 = -1.0;
            }
            continue;
        }
        let (u, v) = ((-h[k] - q0[k]) / d, (h[k] - q0[k]) / d);
        t0 = t0.max(u.min(v));
        t1 = t1.min(u.max(v));
    }
    if t0 <= t1 {
        return None;
    }
    Some((best.0 - r, best.1))
}

pub fn run(n: usize, seed: u64) -> usize {
    let mut g = Gates { fails: 0 };
    let mut rng = Rng::new(seed);
    let types = [
        "plane-sphere",
        "plane-capsule",
        "plane-box",
        "sphere-sphere",
        "sphere-capsule",
        "sphere-box",
        "capsule-capsule",
        "box-box",
        "capsule-box",
    ];
    for name in types {
        let (mut ed, mut en, mut cnt, mut skipped) = (0.0f64, 0.0f64, 0usize, 0usize);
        let (mut worst_d, mut nmiss) = (0.0f64, 0usize);
        for _ in 0..n {
            let (p1, m1, p2, m2) = (
                [rng.r(-1.0, 1.0), rng.r(-1.0, 1.0), rng.r(-1.0, 1.0)],
                rng.rot(),
                [rng.r(-1.0, 1.0), rng.r(-1.0, 1.0), rng.r(-1.0, 1.0)],
                rng.rot(),
            );
            let (r1, l1) = (rng.r(0.05, 0.8), rng.r(0.05, 0.8));
            let (r2, l2) = (rng.r(0.05, 0.8), rng.r(0.05, 0.8));
            let h1 = [rng.r(0.05, 0.8), rng.r(0.05, 0.8), rng.r(0.05, 0.8)];
            let h2 = [rng.r(0.05, 0.8), rng.r(0.05, 0.8), rng.r(0.05, 0.8)];
            let margin = 100.0;
            // (ours distance, ours normal, exact distance, exact normal)
            let res: Option<(f64, V3, f64, V3)> = (|| match name {
                "plane-sphere" | "plane-capsule" | "plane-box" => {
                    let s2 = match name {
                        "plane-sphere" => Shape::Sphere { radius: r2 },
                        "plane-capsule" => Shape::Capsule {
                            radius: r2,
                            half_length: l2,
                        },
                        _ => Shape::Box { half: h2 },
                    };
                    let o = run_pair(&Shape::Plane, &p1, &m1, &s2, &p2, &m2, margin);
                    let nz = col(&m1, 2);
                    let exact = match name {
                        "plane-sphere" => dot(&sub(&p2, &p1), &nz) - r2,
                        "plane-capsule" => {
                            let ax = col(&m2, 2);
                            let a = dot(&sub(&add_scl(&p2, &ax, l2), &p1), &nz);
                            let b = dot(&sub(&add_scl(&p2, &ax, -l2), &p1), &nz);
                            a.min(b) - r2
                        }
                        _ => box_corners(&p2, &m2, &h2)
                            .iter()
                            .map(|c| dot(&sub(c, &p1), &nz))
                            .fold(f64::MAX, f64::min),
                    };
                    let k = deepest(&o.con)?;
                    Some((o.con[k].dist, o.con[k].normal, exact, nz))
                }
                "sphere-sphere" => {
                    let o = run_pair(
                        &Shape::Sphere { radius: r1 },
                        &p1,
                        &m1,
                        &Shape::Sphere { radius: r2 },
                        &p2,
                        &m2,
                        margin,
                    );
                    let d = sub(&p2, &p1);
                    let k = deepest(&o.con)?;
                    Some((
                        o.con[k].dist,
                        o.con[k].normal,
                        norm(&d) - r1 - r2,
                        scl(&d, 1.0 / norm(&d)),
                    ))
                }
                "sphere-capsule" => {
                    let o = run_pair(
                        &Shape::Sphere { radius: r1 },
                        &p1,
                        &m1,
                        &Shape::Capsule {
                            radius: r2,
                            half_length: l2,
                        },
                        &p2,
                        &m2,
                        margin,
                    );
                    let ax = col(&m2, 2);
                    let q = seg_point(&add_scl(&p2, &ax, -l2), &add_scl(&p2, &ax, l2), &p1);
                    let d = sub(&q, &p1);
                    let k = deepest(&o.con)?;
                    Some((
                        o.con[k].dist,
                        o.con[k].normal,
                        norm(&d) - r1 - r2,
                        scl(&d, 1.0 / norm(&d)),
                    ))
                }
                "sphere-box" => {
                    let o = run_pair(
                        &Shape::Sphere { radius: r1 },
                        &p1,
                        &m1,
                        &Shape::Box { half: h2 },
                        &p2,
                        &m2,
                        margin,
                    );
                    let (d, n) = point_box(&p1, &p2, &m2, &h2);
                    let k = deepest(&o.con)?;
                    Some((o.con[k].dist, o.con[k].normal, d - r1, scl(&n, -1.0)))
                }
                "capsule-capsule" => {
                    let o = run_pair(
                        &Shape::Capsule {
                            radius: r1,
                            half_length: l1,
                        },
                        &p1,
                        &m1,
                        &Shape::Capsule {
                            radius: r2,
                            half_length: l2,
                        },
                        &p2,
                        &m2,
                        margin,
                    );
                    let (a1, a2) = (col(&m1, 2), col(&m2, 2));
                    let (x, y) = seg_seg(
                        &add_scl(&p1, &a1, -l1),
                        &add_scl(&p1, &a1, l1),
                        &add_scl(&p2, &a2, -l2),
                        &add_scl(&p2, &a2, l2),
                    );
                    let d = sub(&y, &x);
                    let k = deepest(&o.con)?;
                    Some((
                        o.con[k].dist,
                        o.con[k].normal,
                        norm(&d) - r1 - r2,
                        scl(&d, 1.0 / norm(&d)),
                    ))
                }
                "box-box" => {
                    let (d, nn) = box_box(&p1, &m1, &h1, &p2, &m2, &h2);
                    if d < 0.0 {
                        // penetrating: the collider the pass uses (exact axis selection)
                        let o = run_pair(
                            &Shape::Box { half: h1 },
                            &p1,
                            &m1,
                            &Shape::Box { half: h2 },
                            &p2,
                            &m2,
                            margin,
                        );
                        let k = deepest(&o.con)?;
                        Some((o.con[k].dist, o.con[k].normal, d, nn))
                    } else {
                        // separated: the collider reports MuJoCo's separating-axis gap (a lower
                        // bound, by design); the distance is the public distance query's
                        let r = forma_collide::convex::query(
                            &forma_collide::convex::Placed {
                                shape: &Shape::Box { half: h1 },
                                pos: p1,
                                mat: m1,
                            },
                            &forma_collide::convex::Placed {
                                shape: &Shape::Box { half: h2 },
                                pos: p2,
                                mat: m2,
                            },
                            &forma_collide::convex::ConvexOptions::default(),
                        );
                        Some((r.dist, r.normal, d, nn))
                    }
                }
                _ => {
                    let (d, nn) = capsule_box(&p1, &m1, r1, l1, &p2, &m2, &h2)?;
                    let o = run_pair(
                        &Shape::Capsule {
                            radius: r1,
                            half_length: l1,
                        },
                        &p1,
                        &m1,
                        &Shape::Box { half: h2 },
                        &p2,
                        &m2,
                        margin,
                    );
                    let k = deepest(&o.con)?;
                    Some((o.con[k].dist, o.con[k].normal, d, nn))
                }
            })();
            let Some((od, on, xd, xn)) = res else {
                skipped += 1;
                continue;
            };
            cnt += 1;
            ed = ed.max((od - xd).abs());
            // the normal is unique only away from ties; skip it where the exact normal is not
            // defined (centres coincide) — never happens in practice at these sizes
            if xn.iter().all(|x| x.is_finite()) {
                let e = (0..3).fold(0.0f64, |m, k| m.max((on[k] - xn[k]).abs()));
                if e > 1e-12 && std::env::var("COLLIDE_DUMP").is_ok() {
                    println!(
                        "{{\"pair\": \"{name}\", \"p1\": {p1:?}, \"m1\": {m1:?}, \"r1\": [{r1:?}], \"l1\": [{l1:?}], \"h1\": {h1:?}, \"p2\": {p2:?}, \"m2\": {m2:?}, \"h2\": {h2:?}, \"ours\": {on:?}, \"closed_f64\": {xn:?}}}"
                    );
                }
                if e > en {
                    // the normal's conditioning is set by the distance between the cores
                    // (segment/box), not the inflated surfaces
                    worst_d = if name == "capsule-box" { xd + r1 } else { xd };
                }
                en = en.max(e);
                if e > 1e-12 {
                    nmiss += 1;
                }
            }
        }
        g.check(
            &format!("closed {name} distance ({cnt} poses)"),
            ed,
            1e-12,
            &format!("m; {skipped} skipped"),
        );
        g.check(
            &format!("closed {name} normal"),
            en,
            1e-12,
            &format!("{nmiss} misses; worst at core distance {worst_d:.2e} m"),
        );
    }
    g.fails
}

fn deepest(c: &[forma_collide::PreContact]) -> Option<usize> {
    let mut best = None;
    let mut bd = f64::MAX;
    for (k, x) in c.iter().enumerate() {
        if x.dist < bd {
            bd = x.dist;
            best = Some(k);
        }
    }
    best
}
