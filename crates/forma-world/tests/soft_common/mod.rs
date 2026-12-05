//! Support for the soft-body tests: an independent triangle–triangle intersection checker
//! (Möller's interval test, with a 2-D test for coplanar pairs) and small helpers.
#![allow(dead_code, reason = "each test binary uses a subset")]

use forma_world::math::V3;
use forma_world::sim::soft::{SoftOptions, SoftSim};
use forma_world::types::World;
use forma_world::world::soft::{Fidelity, SoftScene};

/// Options for a deterministic test run at `fidelity`.
pub fn opts(world: &World, fidelity: Fidelity, duration: f64) -> SoftOptions {
    let mut o = SoftOptions::for_world(world);
    o.fidelity = fidelity;
    o.sim.duration = duration;
    o.sim.seed = 7;
    o
}

pub fn sim(world: &World, scene: &SoftScene, fidelity: Fidelity) -> SoftSim {
    SoftSim::new(world, scene, &opts(world, fidelity, 1.0)).expect("soft sim builds")
}

/// Number of intersecting triangle pairs that share no vertex (brute force over pairs whose
/// bounding boxes overlap), and the first pair.
pub fn intersecting_pairs(x: &[V3], tris: &[[u32; 3]]) -> (usize, Option<(usize, usize)>) {
    let boxes: Vec<(V3, V3)> = tris
        .iter()
        .map(|t| {
            let p = t.map(|i| x[i as usize]);
            (p[0].min(p[1]).min(p[2]), p[0].max(p[1]).max(p[2]))
        })
        .collect();
    // Sweep along x.
    let mut order: Vec<usize> = (0..tris.len()).collect();
    order.sort_by(|&a, &b| boxes[a].0.x.total_cmp(&boxes[b].0.x));
    let mut count = 0;
    let mut first = None;
    for (oi, &a) in order.iter().enumerate() {
        for &b in &order[oi + 1..] {
            if boxes[b].0.x > boxes[a].1.x {
                break;
            }
            let (ba, bb) = (boxes[a], boxes[b]);
            if ba.0.y > bb.1.y || bb.0.y > ba.1.y || ba.0.z > bb.1.z || bb.0.z > ba.1.z {
                continue;
            }
            let (ta, tb) = (tris[a], tris[b]);
            if ta.iter().any(|v| tb.contains(v)) {
                continue;
            }
            if tri_tri(ta.map(|i| x[i as usize]), tb.map(|i| x[i as usize])) {
                count += 1;
                let p = (a.min(b), a.max(b));
                if first.is_none_or(|f| p < f) {
                    first = Some(p);
                }
            }
        }
    }
    (count, first)
}

/// Möller (1997) triangle–triangle overlap test. Touching counts as overlapping. Signed
/// distances below `1e-9` of the triangles' scale are snapped to zero, as in Möller's
/// `EPSILON` test (exactly coplanar input otherwise reads as random crossings).
pub fn tri_tri(v: [V3; 3], u: [V3; 3]) -> bool {
    let scale = [v[1] - v[0], v[2] - v[0], u[1] - u[0], u[2] - u[0]]
        .iter()
        .map(|e| e.length())
        .fold(0.0f64, f64::max);
    let snap = |d: [f64; 3], n: V3| {
        let eps = 1e-9 * n.length() * scale;
        d.map(|x| if x.abs() < eps { 0.0 } else { x })
    };
    let n1 = (v[1] - v[0]).cross(v[2] - v[0]);
    let d1 = -n1.dot(v[0]);
    let du = snap(u.map(|p| n1.dot(p) + d1), n1);
    if same_side(du) {
        return false;
    }
    let n2 = (u[1] - u[0]).cross(u[2] - u[0]);
    let d2 = -n2.dot(u[0]);
    let dv = snap(v.map(|p| n2.dot(p) + d2), n2);
    if same_side(dv) {
        return false;
    }
    let dir = n1.cross(n2);
    let a = dir.abs();
    let axis = if a.x >= a.y && a.x >= a.z {
        0
    } else if a.y >= a.z {
        1
    } else {
        2
    };
    let pv = v.map(|p| p[axis]);
    let pu = u.map(|p| p[axis]);
    match (interval(pv, dv), interval(pu, du)) {
        (Some(i1), Some(i2)) => i1.0.max(i2.0) <= i1.1.min(i2.1),
        _ => coplanar(n1, v, u),
    }
}

fn same_side(d: [f64; 3]) -> bool {
    (d[0] > 0.0 && d[1] > 0.0 && d[2] > 0.0) || (d[0] < 0.0 && d[1] < 0.0 && d[2] < 0.0)
}

/// Interval of a triangle on the intersection line (`None` when coplanar).
fn interval(p: [f64; 3], d: [f64; 3]) -> Option<(f64, f64)> {
    let iso = if d[0] * d[1] > 0.0 {
        2
    } else if d[0] * d[2] > 0.0 {
        1
    } else if d[1] * d[2] > 0.0 || d[0] != 0.0 {
        0
    } else if d[1] != 0.0 {
        1
    } else if d[2] != 0.0 {
        2
    } else {
        return None;
    };
    let (a, b) = ((iso + 1) % 3, (iso + 2) % 3);
    let t = |o: usize| p[iso] + (p[o] - p[iso]) * d[iso] / (d[iso] - d[o]);
    let (t1, t2) = (t(a), t(b));
    Some((t1.min(t2), t1.max(t2)))
}

fn coplanar(n: V3, v: [V3; 3], u: [V3; 3]) -> bool {
    let a = n.abs();
    let (i, j) = if a.x >= a.y && a.x >= a.z {
        (1, 2)
    } else if a.y >= a.z {
        (0, 2)
    } else {
        (0, 1)
    };
    let p = v.map(|q| [q[i], q[j]]);
    let q = u.map(|q| [q[i], q[j]]);
    for k in 0..3 {
        for l in 0..3 {
            if seg2(p[k], p[(k + 1) % 3], q[l], q[(l + 1) % 3]) {
                return true;
            }
        }
    }
    inside2(p[0], q) || inside2(q[0], p)
}

fn orient(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> f64 {
    (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
}

fn seg2(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let (o1, o2) = (orient(a, b, c), orient(a, b, d));
    let (o3, o4) = (orient(c, d, a), orient(c, d, b));
    o1 * o2 <= 0.0 && o3 * o4 <= 0.0 && !(o1 == 0.0 && o2 == 0.0 && o3 == 0.0 && o4 == 0.0)
}

fn inside2(p: [f64; 2], t: [[f64; 2]; 3]) -> bool {
    let s = [
        orient(t[0], t[1], p),
        orient(t[1], t[2], p),
        orient(t[2], t[0], p),
    ];
    (s[0] >= 0.0 && s[1] >= 0.0 && s[2] >= 0.0) || (s[0] <= 0.0 && s[1] <= 0.0 && s[2] <= 0.0)
}

/// Zero-crossing period estimate: mean spacing of upward zero crossings of `y - mean(y)`
/// (linear interpolation), over samples `(t, y)`.
pub fn period(samples: &[(f64, f64)]) -> Option<f64> {
    let mean = samples.iter().map(|s| s.1).sum::<f64>() / samples.len() as f64;
    let mut ups = Vec::new();
    for w in samples.windows(2) {
        let (a, b) = (w[0].1 - mean, w[1].1 - mean);
        if a < 0.0 && b >= 0.0 {
            ups.push(w[0].0 + (w[1].0 - w[0].0) * (-a) / (b - a));
        }
    }
    if ups.len() < 2 {
        return None;
    }
    Some((ups[ups.len() - 1] - ups[0]) / (ups.len() - 1) as f64)
}

/// Particle positions plus triangle centroids (the sheet between particles).
pub fn surface_samples(x: &[V3], tris: &[[u32; 3]]) -> Vec<V3> {
    let mut out = x.to_vec();
    out.extend(
        tris.iter()
            .map(|t| (x[t[0] as usize] + x[t[1] as usize] + x[t[2] as usize]) / 3.0),
    );
    out
}

/// Area of the union of the triangles' shadows on the XY plane, rasterized at `cell` metres.
pub fn shadow_area(x: &[V3], tris: &[[u32; 3]], cell: f64) -> f64 {
    let (lo, hi) = x
        .iter()
        .fold((V3::splat(f64::MAX), V3::splat(f64::MIN)), |(l, h), p| {
            (l.min(*p), h.max(*p))
        });
    let nx = ((hi.x - lo.x) / cell).ceil() as usize + 1;
    let ny = ((hi.y - lo.y) / cell).ceil() as usize + 1;
    let mut covered = vec![false; nx * ny];
    for t in tris {
        let p = t.map(|i| x[i as usize]);
        let (minx, maxx) = (
            p[0].x.min(p[1].x).min(p[2].x),
            p[0].x.max(p[1].x).max(p[2].x),
        );
        let (miny, maxy) = (
            p[0].y.min(p[1].y).min(p[2].y),
            p[0].y.max(p[1].y).max(p[2].y),
        );
        let i0 = ((minx - lo.x) / cell).floor() as usize;
        let i1 = (((maxx - lo.x) / cell).ceil() as usize).min(nx - 1);
        let j0 = ((miny - lo.y) / cell).floor() as usize;
        let j1 = (((maxy - lo.y) / cell).ceil() as usize).min(ny - 1);
        let d =
            |a: V3, b: V3, qx: f64, qy: f64| (b.x - a.x) * (qy - a.y) - (b.y - a.y) * (qx - a.x);
        for i in i0..=i1 {
            for j in j0..=j1 {
                let (qx, qy) = (
                    lo.x + (i as f64 + 0.5) * cell,
                    lo.y + (j as f64 + 0.5) * cell,
                );
                let s = [
                    d(p[0], p[1], qx, qy),
                    d(p[1], p[2], qx, qy),
                    d(p[2], p[0], qx, qy),
                ];
                if (s[0] >= 0.0 && s[1] >= 0.0 && s[2] >= 0.0)
                    || (s[0] <= 0.0 && s[1] <= 0.0 && s[2] <= 0.0)
                {
                    covered[i * ny + j] = true;
                }
            }
        }
    }
    covered.iter().filter(|c| **c).count() as f64 * cell * cell
}

/// A static body with a convex-hull collider.
pub fn fixed_convex(
    name: &str,
    points: Vec<V3>,
    pose: forma_world::math::Pose,
    mu: f64,
) -> forma_world::types::Body {
    use forma_world::types::{BodyKind, ColliderShape};
    forma_world::types::Body {
        kind: BodyKind::Static,
        collider: ColliderShape::Convex { points },
        ..super::sim_common::fixed_box(name, V3::splat(0.1), pose, mu, 0.0)
    }
}

/// A static sphere.
pub fn fixed_sphere(
    name: &str,
    r: f64,
    pose: forma_world::math::Pose,
    mu: f64,
) -> forma_world::types::Body {
    use forma_world::types::{BodyKind, ColliderShape};
    forma_world::types::Body {
        kind: BodyKind::Static,
        collider: ColliderShape::Sphere { r },
        ..super::sim_common::fixed_box(name, V3::splat(r), pose, mu, 0.0)
    }
}
