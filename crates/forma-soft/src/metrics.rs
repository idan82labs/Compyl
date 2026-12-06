//! Referees: penetration counts computed independently of the solver's collision code (own
//! grid, own exact-sign segment–triangle predicate), plus helpers for gates.

use crate::collide::Obstacle;
use crate::coupling::RigidSide;
use crate::real::{Real, V3};
use std::collections::HashMap;

/// Signed volume of the tetrahedron (a, b, c, d), ×6.
fn orient(a: V3<f64>, b: V3<f64>, c: V3<f64>, d: V3<f64>) -> f64 {
    (b - a).dot((c - a).cross(d - a))
}

/// Does segment pq cross triangle abc? Proper crossings only (all orientation signs strict),
/// evaluated in f64 with an absolute guard `eps` on the volumes.
pub fn segment_crosses_triangle(
    p: V3<f64>,
    q: V3<f64>,
    a: V3<f64>,
    b: V3<f64>,
    c: V3<f64>,
    eps: f64,
) -> bool {
    let sp = orient(a, b, c, p);
    let sq = orient(a, b, c, q);
    if !((sp > eps && sq < -eps) || (sp < -eps && sq > eps)) {
        return false;
    }
    let s1 = orient(p, q, a, b);
    let s2 = orient(p, q, b, c);
    let s3 = orient(p, q, c, a);
    (s1 > eps && s2 > eps && s3 > eps) || (s1 < -eps && s2 < -eps && s3 < -eps)
}

/// Number of (edge, triangle) pairs that cross, among pairs sharing no vertex: the
/// intersection count of the surface with itself and with the other surfaces in `tris`.
pub fn self_intersections(pos: &[V3<f64>], tris: &[[u32; 3]], edges: &[[u32; 2]]) -> usize {
    if tris.is_empty() || edges.is_empty() {
        return 0;
    }
    // cell = 2 × mean edge length
    let mean: f64 = edges
        .iter()
        .map(|e| (pos[e[0] as usize] - pos[e[1] as usize]).norm())
        .sum::<f64>()
        / edges.len() as f64;
    let cell = (2.0 * mean).max(1e-6);
    let key = |p: V3<f64>| {
        (
            (p.x / cell).floor() as i64,
            (p.y / cell).floor() as i64,
            (p.z / cell).floor() as i64,
        )
    };
    let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
    for (ti, t) in tris.iter().enumerate() {
        let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
        let lo = key(a.cmin(b).cmin(c));
        let hi = key(a.cmax(b).cmax(c));
        for i in lo.0..=hi.0 {
            for j in lo.1..=hi.1 {
                for k in lo.2..=hi.2 {
                    grid.entry((i, j, k)).or_default().push(ti as u32);
                }
            }
        }
    }
    let mut hits = std::collections::BTreeSet::new();
    for (ei, e) in edges.iter().enumerate() {
        let (p, q) = (pos[e[0] as usize], pos[e[1] as usize]);
        let lo = key(p.cmin(q));
        let hi = key(p.cmax(q));
        for i in lo.0..=hi.0 {
            for j in lo.1..=hi.1 {
                for k in lo.2..=hi.2 {
                    let Some(list) = grid.get(&(i, j, k)) else {
                        continue;
                    };
                    for &ti in list {
                        let t = tris[ti as usize];
                        if t.contains(&e[0]) || t.contains(&e[1]) {
                            continue;
                        }
                        let (a, b, c) =
                            (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
                        if segment_crosses_triangle(p, q, a, b, c, 0.0) {
                            hits.insert((ei, ti));
                        }
                    }
                }
            }
        }
    }
    hits.len()
}

/// Particles inside an obstacle (signed distance < −`tol` to the obstacle's actual surface).
pub fn obstacle_penetrations<R: Real>(pos: &[V3<R>], obstacles: &[Obstacle<R>], tol: f64) -> usize {
    let mut n = 0;
    for p in pos {
        for o in obstacles {
            let (h, _) = o.query(*p);
            if h.phi.to_f64() < -tol {
                n += 1;
            }
        }
    }
    n
}

/// Particles inside a rigid body.
pub fn rigid_penetrations<R: Real>(pos: &[V3<R>], rs: &dyn RigidSide<R>, tol: f64) -> usize {
    let mut n = 0;
    for b in 0..rs.num_bodies() {
        let pose = rs.pose(b);
        for p in pos {
            let h = rs.geom(b).sdf(pose.to_local(*p));
            if h.phi.to_f64() < -tol {
                n += 1;
            }
        }
    }
    n
}

/// Least-squares slope of log(err) against log(h): the observed convergence order.
pub fn convergence_order(h: &[f64], err: &[f64]) -> f64 {
    let n = h.len() as f64;
    let lx: Vec<f64> = h.iter().map(|v| v.ln()).collect();
    let ly: Vec<f64> = err.iter().map(|v| v.abs().max(1e-300).ln()).collect();
    let mx = lx.iter().sum::<f64>() / n;
    let my = ly.iter().sum::<f64>() / n;
    let mut sxy = 0.0;
    let mut sxx = 0.0;
    for i in 0..h.len() {
        sxy += (lx[i] - mx) * (ly[i] - my);
        sxx += (lx[i] - mx) * (lx[i] - mx);
    }
    sxy / sxx
}

/// FNV-1a hash of the f64 bits of a position array (determinism checks).
pub fn hash_positions<R: Real>(pos: &[V3<R>]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for p in pos {
        for c in [p.x, p.y, p.z] {
            for b in c.to_f64().to_bits().to_le_bytes() {
                h ^= b as u64;
                h = h.wrapping_mul(0x0100_0000_01b3);
            }
        }
    }
    h
}

/// Union area of the triangles projected on the XY plane, rasterised on a fine grid.
pub fn projected_area(pos: &[V3<f64>], tris: &[[u32; 3]], half: f64, res: usize) -> f64 {
    let cell = 2.0 * half / res as f64;
    let mut hit = vec![false; res * res];
    for t in tris {
        let p = [pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]];
        let lo = p[0].cmin(p[1]).cmin(p[2]);
        let hi = p[0].cmax(p[1]).cmax(p[2]);
        let i0 = (((lo.x + half) / cell).floor().max(0.0)) as usize;
        let i1 = (((hi.x + half) / cell).ceil() as usize).min(res);
        let j0 = (((lo.y + half) / cell).floor().max(0.0)) as usize;
        let j1 = (((hi.y + half) / cell).ceil() as usize).min(res);
        let edge = |a: V3<f64>, b: V3<f64>, x: f64, y: f64| {
            (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x)
        };
        for j in j0..j1 {
            for i in i0..i1 {
                let (x, y) = (
                    -half + (i as f64 + 0.5) * cell,
                    -half + (j as f64 + 0.5) * cell,
                );
                let e0 = edge(p[0], p[1], x, y);
                let e1 = edge(p[1], p[2], x, y);
                let e2 = edge(p[2], p[0], x, y);
                if (e0 >= 0.0 && e1 >= 0.0 && e2 >= 0.0) || (e0 <= 0.0 && e1 <= 0.0 && e2 <= 0.0) {
                    hit[j * res + i] = true;
                }
            }
        }
    }
    hit.iter().filter(|&&h| h).count() as f64 * cell * cell
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crossing_predicate() {
        let a = V3::new(0.0, 0.0, 0.0);
        let b = V3::new(1.0, 0.0, 0.0);
        let c = V3::new(0.0, 1.0, 0.0);
        let p = V3::new(0.2, 0.2, -1.0);
        let q = V3::new(0.2, 0.2, 1.0);
        assert!(segment_crosses_triangle(p, q, a, b, c, 0.0));
        let q2 = V3::new(0.2, 0.2, -0.5);
        assert!(!segment_crosses_triangle(p, q2, a, b, c, 0.0));
        let p3 = V3::new(0.8, 0.8, -1.0);
        let q3 = V3::new(0.8, 0.8, 1.0);
        assert!(!segment_crosses_triangle(p3, q3, a, b, c, 0.0));
    }

    #[test]
    fn two_sheets_crossing_are_counted() {
        // a horizontal and a vertical quad crossing each other
        let pos = vec![
            V3::new(-1.0, -1.0, 0.0),
            V3::new(1.0, -1.0, 0.0),
            V3::new(1.0, 1.0, 0.0),
            V3::new(-1.0, 1.0, 0.0),
            V3::new(0.0, -0.5, -1.0),
            V3::new(0.0, 0.5, -1.0),
            V3::new(0.0, 0.5, 1.0),
            V3::new(0.0, -0.5, 1.0),
        ];
        let tris = vec![[0, 1, 2], [0, 2, 3], [4, 5, 6], [4, 6, 7]];
        let edges = vec![
            [0, 1],
            [1, 2],
            [2, 3],
            [3, 0],
            [0, 2],
            [4, 5],
            [5, 6],
            [6, 7],
            [7, 4],
            [4, 6],
        ];
        assert!(self_intersections(&pos, &tris, &edges) > 0);
        // separated
        let mut pos2 = pos;
        for p in pos2.iter_mut().skip(4) {
            p.z += 3.0;
        }
        assert_eq!(self_intersections(&pos2, &tris, &edges), 0);
    }
}
