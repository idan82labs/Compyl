//! Convex decomposition of a closed triangle mesh with a certified error bound.
//!
//! The solid is cut recursively into convex cells, first along the planes of the faces at its
//! **reflex (concave) edges** — an exact split: an L-shaped prism is two boxes after one cut —
//! and, where no reflex edge crosses a cell, at the middle of the longest side of the piece's
//! bounds. A piece is the surface clipped to its cell (polygons are clipped exactly, so pieces
//! share their cut points) plus the cell's vertices inside the solid, and its convex hull is
//! the hull of those points. For a closed mesh `M`, the part of the solid inside a convex cell
//! is bounded by the clipped surface and by parts of the cell's faces, whose edges lie on the
//! surface or on cell edges ending at cell vertices inside the solid, so it lies in the hull:
//! **the union of the hulls contains the solid** (contacts are never missed; tested). A piece
//! whose points are coplanar holds no volume of the solid and is dropped.
//!
//! Error: `ε = max over x in the union of dist⁺(x, M)` (how far the hulls bulge out of the
//! solid; 0 inside it). Per hull it is bounded by branch and bound on an octree
//! ([`hull_excess_bound`]: `dist⁺` is 1-Lipschitz; inside/outside from angle-weighted
//! pseudo-normals, which requires a closed, consistently oriented manifold mesh),
//! certified and within `tol / 8` of the true maximum. A piece is split while its bound
//! exceeds the tolerance (or until a depth or piece limit, reported).

use crate::math::{cross, dot, norm, scl, sub, V3};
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

/// A queued piece: surface polygons, cell vertices, depth, and the bound of its parent when
/// that was cut along a reflex plane.
type Work = (Vec<Vec<V3>>, Vec<V3>, usize, f64);

/// A plane `n·x = d` (unit `n`).
type Plane = (V3, f64);

/// The part of a polygon with `n·x ≤ d` (`below`) or `≥ d`.
fn clip_plane(poly: &[V3], pl: &Plane, below: bool) -> Vec<V3> {
    let side = |p: &V3| {
        let s = dot(&pl.0, p) - pl.1;
        if below {
            s
        } else {
            -s
        }
    };
    let mut out = Vec::with_capacity(poly.len() + 2);
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let (sa, sb) = (side(&a), side(&b));
        if sa <= 0.0 {
            out.push(a);
        }
        if (sa <= 0.0) != (sb <= 0.0) {
            let t = sa / (sa - sb);
            out.push([
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1]),
                a[2] + t * (b[2] - a[2]),
            ]);
        }
    }
    out
}

/// The surface polygons on one side of a cutting plane. A polygon lying in the plane belongs
/// only to the side the solid is on (opposite its outward normal): in the other piece it would
/// pull the hull across the face.
fn clip_polys(polys: &[Vec<V3>], pl: &Plane, below: bool, eps: f64) -> Vec<Vec<V3>> {
    polys
        .iter()
        .filter(|p| {
            let on = p.iter().all(|v| (dot(&pl.0, v) - pl.1).abs() <= eps);
            if !on || p.len() < 3 {
                return true;
            }
            let n = cross(&sub(&p[1], &p[0]), &sub(&p[2], &p[0]));
            // outward along +n: the solid is below
            (dot(&n, &pl.0) > 0.0) == below
        })
        .map(|p| clip_plane(p, pl, below))
        // a part of zero area (a triangle touching the plane along an edge or at a vertex)
        // lies in the plane; where the solid continues on this side, its points belong to
        // the neighbouring polygons anyway
        .filter(|q| q.len() >= 3 && area(q) > eps * eps)
        .collect()
}

/// Area of a planar polygon.
fn area(q: &[V3]) -> f64 {
    let mut a = [0.0; 3];
    for i in 1..q.len().saturating_sub(1) {
        let c = cross(&sub(&q[i], &q[0]), &sub(&q[i + 1], &q[0]));
        a = [a[0] + c[0], a[1] + c[1], a[2] + c[2]];
    }
    0.5 * norm(&a)
}

/// The vertices of the two parts of a convex cell (given by its vertices) cut by a plane:
/// the vertices on each side and the crossings of the cell's edges.
fn split_cell(verts: &[V3], pl: &Plane) -> Option<(Vec<V3>, Vec<V3>)> {
    let h = ConvexHull::new(verts).ok()?;
    let s: Vec<f64> = h.verts.iter().map(|v| dot(&pl.0, v) - pl.1).collect();
    let (mut a, mut b) = (Vec::new(), Vec::new());
    for (v, &x) in h.verts.iter().zip(&s) {
        if x <= 0.0 {
            a.push(*v);
        }
        if x >= 0.0 {
            b.push(*v);
        }
    }
    for i in 0..h.verts.len() {
        for &j in &h.neighbors[i] {
            let j = j as usize;
            if j > i && ((s[i] < 0.0 && s[j] > 0.0) || (s[i] > 0.0 && s[j] < 0.0)) {
                let t = s[i] / (s[i] - s[j]);
                let (p, q) = (h.verts[i], h.verts[j]);
                let x = [
                    p[0] + t * (q[0] - p[0]),
                    p[1] + t * (q[1] - p[1]),
                    p[2] + t * (q[2] - p[2]),
                ];
                a.push(x);
                b.push(x);
            }
        }
    }
    Some((a, b))
}

/// Cosine of the smallest fold angle of a reflex edge used as a cut (20°).
const SHARP_COS: f64 = 0.939_692_620_785_908_4;

/// Sharp reflex (concave) edges of a closed mesh: the segment and the planes of its two faces.
fn reflex_edges(mesh: &TriMesh) -> Vec<(V3, V3, [Plane; 2])> {
    let mut by_edge: std::collections::HashMap<(u32, u32), Vec<usize>> =
        std::collections::HashMap::new();
    for (t, tr) in mesh.tris.iter().enumerate() {
        for k in 0..3 {
            let (i, j) = (tr[k], tr[(k + 1) % 3]);
            by_edge.entry((i.min(j), i.max(j))).or_default().push(t);
        }
    }
    let (lo, hi) = mesh.aabb();
    let size = norm(&sub(&hi, &lo));
    let plane = |t: usize| -> Option<Plane> {
        let [a, b, c] = mesh.triangle(t);
        let n = cross(&sub(&b, &a), &sub(&c, &a));
        let l = norm(&n);
        (l > 0.0).then(|| {
            let n = scl(&n, 1.0 / l);
            (n, dot(&n, &a))
        })
    };
    let mut keys: Vec<_> = by_edge
        .into_iter()
        .filter(|(_, ts)| ts.len() == 2)
        .collect();
    keys.sort_unstable_by_key(|(k, _)| *k);
    let mut out = Vec::new();
    for ((i, j), ts) in keys {
        let (Some(p1), Some(p2)) = (plane(ts[0]), plane(ts[1])) else {
            continue;
        };
        // concave: the second face's far vertex lies above the first face's plane
        let far = mesh.tris[ts[1]]
            .iter()
            .find(|&&v| v != i && v != j)
            .map(|&v| mesh.verts[v as usize]);
        let Some(far) = far else { continue };
        // sharp folds only (normals more than 20 degrees apart): the shallow folds of a
        // tessellated curved surface are better cut at the middle
        if dot(&p1.0, &far) - p1.1 > 1e-9 * size && dot(&p1.0, &p2.0) < SHARP_COS {
            out.push((mesh.verts[i as usize], mesh.verts[j as usize], [p1, p2]));
        }
    }
    out
}

/// The best reflex-edge plane cutting a cell: the reflex edge with the longest part inside
/// the cell, and of its two face planes the one that cuts the cell most evenly.
fn reflex_split(
    cell: &[V3],
    pts: &[V3],
    reflex: &[(V3, V3, [Plane; 2])],
    size: f64,
) -> Option<Plane> {
    let h = ConvexHull::new(cell).ok()?;
    let mut best: Option<(f64, Plane)> = None;
    for (a, b, planes) in reflex {
        // the segment's part inside the cell (its triangle planes)
        let (mut t0, mut t1) = (0.0f64, 1.0f64);
        let d = sub(b, a);
        for (n, off) in h.tri_normals.iter().zip(&h.tri_offsets) {
            let (sa, sd) = (dot(n, a) - off, dot(n, &d));
            if sd.abs() < 1e-300 {
                if sa > 0.0 {
                    t1 = -1.0;
                    break;
                }
                continue;
            }
            let t = -sa / sd;
            if sd > 0.0 {
                t1 = t1.min(t);
            } else {
                t0 = t0.max(t);
            }
        }
        let len = (t1 - t0) * norm(&d);
        if len <= 1e-6 * size {
            continue;
        }
        for pl in planes {
            // the piece's own points on both sides, at least a tenth of its extent each
            let (mn, mx) = pts
                .iter()
                .map(|v| dot(&pl.0, v) - pl.1)
                .fold((0.0f64, 0.0f64), |(a, b), x| (a.min(x), b.max(x)));
            let even = mn.abs().min(mx);
            if even <= 1e-9 * size || even < 0.1 * (mx - mn) {
                continue;
            }
            let score = len + 1e-3 * even;
            if best.as_ref().is_none_or(|(sc, _)| score > *sc) {
                best = Some((score, *pl));
            }
        }
    }
    best.map(|(_, p)| p)
}

/// Certified bound for a hull lying inside the solid: if no surface triangle enters the hull
/// shrunk by `δ` (its face planes moved in by `δ`) and the hull's centroid `c` is inside the
/// solid, the shrunk hull is in the solid; it contains the hull scaled about `c` by
/// `1 − δ / r` (`r`: the smallest distance from `c` to a face plane), so every hull point is
/// within `δ · max_v |v − c| / r` of it. `None` if the test does not apply.
fn inside_bound(hull: &ConvexHull, mesh: &TriMesh) -> Option<f64> {
    let (lo, hi) = mesh.aabb();
    let delta = 1e-9 * norm(&sub(&hi, &lo));
    let c = hull.centroid;
    let r = hull
        .tri_normals
        .iter()
        .zip(&hull.tri_offsets)
        .map(|(n, d)| d - dot(n, &c))
        .fold(f64::INFINITY, f64::min);
    if r.is_nan() || r <= 2.0 * delta || !mesh.distance_inside(&c).1 {
        return None;
    }
    let (hc, he) = hull.aabb;
    for t in 0..mesh.tris.len() {
        let tri = mesh.triangle(t);
        // bounds first
        if (0..3).any(|k| {
            tri.iter().all(|v| v[k] < hc[k] - he[k]) || tri.iter().all(|v| v[k] > hc[k] + he[k])
        }) {
            continue;
        }
        let mut q = tri.to_vec();
        for (n, d) in hull.tri_normals.iter().zip(&hull.tri_offsets) {
            q = clip_plane(&q, &(*n, d - delta), true);
            if q.len() < 3 {
                break;
            }
        }
        if q.len() >= 3 && area(&q) > 0.0 {
            return None;
        }
    }
    let far = hull
        .verts
        .iter()
        .map(|v| norm(&sub(v, &c)))
        .fold(0.0, f64::max);
    Some(delta * far / r)
}

/// Certified upper bound of how far `hull` extends outside the solid of `mesh`, to within
/// `eps` of the true value: branch and bound over an octree of the hull's bounds.
/// `dist⁺(·, M)` (distance outside the solid) is 1-Lipschitz, so over a cube of half-diagonal
/// `ρ` it is at most its value at the centre plus `ρ`; cubes that cannot beat the best value
/// found by more than `eps` are dropped, others split. Cubes are kept when they meet the
/// hull's face planes moved out by `ρ` (a superset of the cubes meeting the hull).
pub fn hull_excess_bound(hull: &ConvexHull, mesh: &TriMesh, eps: f64) -> f64 {
    if let Some(b) = inside_bound(hull, mesh) {
        if b <= eps {
            return b;
        }
    }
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
            if inside && d >= rho {
                // no surface within the cube's radius: the whole cube is inside the solid
                continue;
            }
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
    let size = norm(&sub(&mhi, &mlo));
    let pad = 1e-9 * ((mhi[0] - mlo[0]) + (mhi[1] - mlo[1]) + (mhi[2] - mlo[2]));
    let lo = [mlo[0] - pad, mlo[1] - pad, mlo[2] - pad];
    let hi = [mhi[0] + pad, mhi[1] + pad, mhi[2] + pad];
    let cell0: Vec<V3> = (0..8)
        .map(|k| {
            [
                if k & 1 == 0 { lo[0] } else { hi[0] },
                if k & 2 == 0 { lo[1] } else { hi[1] },
                if k & 4 == 0 { lo[2] } else { hi[2] },
            ]
        })
        .collect();
    let reflex = reflex_edges(mesh);
    let mut done: Vec<(Arc<ConvexHull>, f64)> = Vec::new();
    let mut converged = true;
    // breadth-first, so a piece budget is spent evenly over the mesh
    // (surface, cell, depth, bound of the parent if it was cut along a reflex plane)
    let mut queue: std::collections::VecDeque<Work> = std::collections::VecDeque::new();
    queue.push_back((polys, cell0, 0, f64::INFINITY));
    while let Some((ps, cell, depth, reflex_parent)) = queue.pop_front() {
        // the solid inside the cell is bounded by the clipped surface and by cell faces, whose
        // parts inside the solid end on the surface or at cell vertices inside the solid:
        // those vertices join the piece (a cell with no surface but inside the solid is its
        // own piece)
        let mut pts: Vec<V3> = ps.iter().flatten().copied().collect();
        for q in &cell {
            if mesh.distance_inside(q).1 {
                pts.push(*q);
            }
        }
        if pts.is_empty() {
            continue;
        }
        // coplanar points: the piece holds no volume of the solid
        let Ok(hl) = ConvexHull::new(&pts) else {
            continue;
        };
        let bound = hull_excess_bound(&hl, mesh, 0.125 * tol);
        let room = done.len() + queue.len() + 2 <= max_pieces;
        if bound > tol && depth < max_depth && room {
            // a reflex edge's face plane if one crosses the cell (exact), else the middle of
            // the longest side of the piece's bounds
            // a reflex cut that did not lower the bound is not repeated on this branch
            let rs = if bound < 0.99 * reflex_parent {
                reflex_split(&cell, &pts, &reflex, size)
            } else {
                None
            };
            let by_reflex = rs.is_some();
            let pl = rs.unwrap_or_else(|| {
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
                let mut n = [0.0; 3];
                n[ax] = 1.0;
                (n, 0.5 * (plo[ax] + phi[ax]))
            });
            if let Some((ca, cb)) = split_cell(&cell, &pl) {
                let eps = 1e-12 * size;
                let tag = if by_reflex { bound } else { f64::INFINITY };
                queue.push_back((clip_polys(&ps, &pl, true, eps), ca, depth + 1, tag));
                queue.push_back((clip_polys(&ps, &pl, false, eps), cb, depth + 1, tag));
                continue;
            }
        }
        if bound > tol {
            converged = false;
        }
        done.push((Arc::new(hl), bound));
    }
    let bound = done.iter().map(|d| d.1).fold(0.0, f64::max);
    Ok(Decomposition {
        bounds: done.iter().map(|d| d.1).collect(),
        hulls: done.into_iter().map(|d| d.0).collect(),
        bound,
        converged,
    })
}
