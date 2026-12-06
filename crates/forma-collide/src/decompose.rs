//! Convex decomposition of a closed triangle mesh with a certified error bound.
//!
//! The mesh's bounding box is split recursively at the middle of the longest side of each
//! piece's bounds; a piece is the surface clipped to its box (triangles are clipped exactly,
//! so pieces share their cut points) plus the box corners inside the solid, and its convex
//! hull is the hull of those points. For a closed mesh `M`, the part of the solid inside a box
//! is bounded by the clipped surface and by parts of the box faces, whose edges lie on the
//! surface or on box edges ending at inside corners, so it lies in the hull: **the union of
//! the hulls contains the solid** (contacts are never missed; tested).
//!
//! Error: `ε = max over x in the union of dist⁺(x, M)` (how far the hulls bulge out of the
//! solid; 0 inside it). Per hull it is bounded by branch and bound on an octree
//! ([`hull_excess_bound`]: `dist⁺` is 1-Lipschitz; inside/outside from angle-weighted
//! pseudo-normals, which requires a closed, consistently oriented manifold mesh),
//! certified and within `tol / 8` of the true maximum. A piece is split while its bound
//! exceeds the tolerance (or until a depth or piece limit, reported).

use crate::math::V3;
use crate::mesh::ConvexHull;
use crate::trimesh::TriMesh;
use crate::CollideError;
use std::sync::Arc;

/// Result of [`decompose`].
#[derive(Clone, Debug)]
pub struct Decomposition {
    pub hulls: Vec<Arc<ConvexHull>>,
    /// Certified bound on how far the union of the hulls extends outside the solid (m).
    pub bound: f64,
    /// Per-hull bounds.
    pub bounds: Vec<f64>,
    /// Whether every piece met the tolerance (false: a depth or piece limit stopped it).
    pub converged: bool,
}

fn clip_polygon(poly: &[V3], axis: usize, val: f64, keep_below: bool) -> Vec<V3> {
    let inside = |p: &V3| {
        if keep_below {
            p[axis] <= val
        } else {
            p[axis] >= val
        }
    };
    let mut out = Vec::with_capacity(poly.len() + 2);
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let (ia, ib) = (inside(&a), inside(&b));
        if ia {
            out.push(a);
        }
        if ia != ib {
            let t = (val - a[axis]) / (b[axis] - a[axis]);
            let mut p = [0.0; 3];
            for k in 0..3 {
                p[k] = a[k] + t * (b[k] - a[k]);
            }
            p[axis] = val;
            out.push(p);
        }
    }
    out
}

/// Polygons of the surface inside the box `[lo, hi]`.
fn clip_to_box(polys: &[Vec<V3>], lo: &V3, hi: &V3) -> Vec<Vec<V3>> {
    let mut out = Vec::new();
    for p in polys {
        let mut q = p.clone();
        for k in 0..3 {
            if q.is_empty() {
                break;
            }
            q = clip_polygon(&q, k, lo[k], false);
            if q.is_empty() {
                break;
            }
            q = clip_polygon(&q, k, hi[k], true);
        }
        if q.len() >= 3 {
            out.push(q);
        }
    }
    out
}

/// Certified upper bound of how far `hull` extends outside the solid of `mesh`, to within
/// `eps` of the true value: branch and bound over an octree of the hull's bounds.
/// `dist⁺(·, M)` (distance outside the solid) is 1-Lipschitz, so over a cube of half-diagonal
/// `ρ` it is at most its value at the centre plus `ρ`; cubes that cannot beat the best value
/// found by more than `eps` are dropped, others split. Cubes are kept when they meet the
/// hull's face planes moved out by `ρ` (a superset of the cubes meeting the hull).
pub fn hull_excess_bound(hull: &ConvexHull, mesh: &TriMesh, eps: f64) -> f64 {
    use std::cmp::Ordering;
    #[derive(PartialEq)]
    struct Cell(f64, V3, f64); // upper bound, centre, half side
    impl Eq for Cell {}
    impl PartialOrd for Cell {
        fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
            Some(self.cmp(o))
        }
    }
    impl Ord for Cell {
        fn cmp(&self, o: &Self) -> Ordering {
            self.0.total_cmp(&o.0)
        }
    }
    let (c, e) = hull.aabb;
    let half = e[0].max(e[1]).max(e[2]).max(1e-12);
    let meets = |x: &V3, rho: f64| {
        hull.tri_normals
            .iter()
            .zip(&hull.tri_offsets)
            .all(|(nn, d)| crate::math::dot(nn, x) - d <= rho)
    };
    // upper bound of dist⁺ at a point without the winding number (the unsigned distance)
    let mut best: f64 = 0.0;
    let mut heap = std::collections::BinaryHeap::new();
    let s3 = 3f64.sqrt();
    let root_rho = half * s3;
    if meets(&c, root_rho) {
        heap.push(Cell(mesh.closest_point(&c).dist + root_rho, c, half));
    }
    let mut evals = 0usize;
    while let Some(Cell(ub, x, h)) = heap.pop() {
        if ub <= best + eps || evals > 2_000_000 {
            // every remaining cell is bounded by this one
            return ub.max(best);
        }
        let hh = 0.5 * h;
        let rho = hh * s3;
        for k in 0..8 {
            let q = [
                x[0] + if k & 1 == 0 { -hh } else { hh },
                x[1] + if k & 2 == 0 { -hh } else { hh },
                x[2] + if k & 4 == 0 { -hh } else { hh },
            ];
            if !meets(&q, rho) {
                continue;
            }
            evals += 1;
            let (d, inside) = mesh.distance_inside(&q);
            let mut v = d;
            if d > best {
                if inside {
                    v = 0.0;
                } else if meets(&q, 0.0) {
                    // an outside point of the hull itself: a value attained
                    best = d;
                }
            }
            if v + rho > best + eps {
                heap.push(Cell(v + rho, q, hh));
            }
        }
    }
    best
}

/// Decompose a closed, outward-oriented mesh into convex hulls whose union contains its
/// solid and extends at most `tol` outside it (certified), with at most `max_pieces` hulls
/// and `max_depth` splits along any path.
pub fn decompose(
    mesh: &TriMesh,
    tol: f64,
    max_pieces: usize,
    max_depth: usize,
) -> Result<Decomposition, CollideError> {
    let polys: Vec<Vec<V3>> = (0..mesh.tris.len())
        .map(|i| mesh.triangle(i).to_vec())
        .collect();
    let (mlo, mhi) = mesh.aabb();
    let pad = 1e-9 * ((mhi[0] - mlo[0]) + (mhi[1] - mlo[1]) + (mhi[2] - mlo[2]));
    let lo = [mlo[0] - pad, mlo[1] - pad, mlo[2] - pad];
    let hi = [mhi[0] + pad, mhi[1] + pad, mhi[2] + pad];
    let mut done: Vec<(Arc<ConvexHull>, f64)> = Vec::new();
    let mut converged = true;
    // breadth-first, so a piece budget is spent evenly over the mesh
    let mut queue: std::collections::VecDeque<(Vec<Vec<V3>>, V3, V3, usize)> =
        std::collections::VecDeque::new();
    queue.push_back((polys, lo, hi, 0));
    while let Some((ps, blo, bhi, depth)) = queue.pop_front() {
        // the solid inside the box is bounded by the clipped surface and by box faces, whose
        // parts inside the solid end on the surface or at box corners inside the solid: those
        // corners join the piece (a box with no surface but inside the solid is its own piece)
        let mut pts: Vec<V3> = ps.iter().flatten().copied().collect();
        for k in 0..8 {
            let q = [
                if k & 1 == 0 { blo[0] } else { bhi[0] },
                if k & 2 == 0 { blo[1] } else { bhi[1] },
                if k & 4 == 0 { blo[2] } else { bhi[2] },
            ];
            if mesh.distance_inside(&q).1 {
                pts.push(q);
            }
        }
        if pts.is_empty() {
            continue;
        }
        let hull = ConvexHull::new(&pts);
        let (bound, hull) = match hull {
            Ok(hl) => (hull_excess_bound(&hl, mesh, 0.125 * tol), Some(hl)),
            Err(_) => (f64::INFINITY, None),
        };
        let room = done.len() + queue.len() + 2 <= max_pieces;
        if bound > tol && depth < max_depth && room {
            // split the piece's own bounds at the middle of the longest side
            let mut plo = [f64::INFINITY; 3];
            let mut phi = [f64::NEG_INFINITY; 3];
            for p in &pts {
                for k in 0..3 {
                    plo[k] = plo[k].min(p[k]);
                    phi[k] = phi[k].max(p[k]);
                }
            }
            let ax = (0..3)
                .max_by(|&a, &b| (phi[a] - plo[a]).total_cmp(&(phi[b] - plo[b])))
                .unwrap_or(0);
            let mid = 0.5 * (plo[ax] + phi[ax]);
            let (alo, mut ahi, mut b2lo, b2hi) = (blo, bhi, blo, bhi);
            ahi[ax] = mid;
            b2lo[ax] = mid;
            queue.push_back((clip_to_box(&ps, &alo, &ahi), alo, ahi, depth + 1));
            queue.push_back((clip_to_box(&ps, &b2lo, &b2hi), b2lo, b2hi, depth + 1));
            continue;
        }
        match hull {
            Some(hl) => {
                if bound > tol {
                    converged = false;
                }
                done.push((Arc::new(hl), bound));
            }
            None => {
                return Err(CollideError::Mesh(
                    "decomposition: a piece is degenerate (flat) at the depth limit".into(),
                ))
            }
        }
    }
    let bound = done.iter().map(|d| d.1).fold(0.0, f64::max);
    Ok(Decomposition {
        bounds: done.iter().map(|d| d.1).collect(),
        hulls: done.into_iter().map(|d| d.0).collect(),
        bound,
        converged,
    })
}
