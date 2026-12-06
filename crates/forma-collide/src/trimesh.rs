//! Non-convex triangle meshes for static geometry: an AABB tree (BVH) over the triangles,
//! exact point–mesh distance, convex-shape–mesh distance and contacts, and mesh–mesh distance.
//!
//! MuJoCo collides every mesh through its convex hull; this module goes beyond the reference
//! for geometry whose concavities matter (terrain, fixtures, containers). Distances are exact
//! to the convex solver's certificate: a candidate triangle is a [`Shape::Poly`] and the
//! branch and bound over the tree prunes a node only when the distance between its box and
//! the query's box exceeds the best distance found, which never discards the minimiser.

use crate::contact::PreContact;
use crate::convex::{query, ConvexOptions, Placed};
use crate::math::{add, cross, dot, mul_mtm, mul_mtv, mul_mv, norm, sub, M3, V3};
use crate::shape::{Poly, Shape};
use crate::CollideError;

#[derive(Clone, Debug)]
struct Node {
    lo: V3,
    hi: V3,
    /// Leaf: first triangle (in `order`) and count; inner: `count == 0`, children at
    /// `first` and `first + 1`.
    first: u32,
    count: u32,
}

/// A triangle mesh with its bounding-volume hierarchy (in the mesh frame).
#[derive(Clone, Debug)]
pub struct TriMesh {
    pub verts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    order: Vec<u32>,
    nodes: Vec<Node>,
    /// Angle-weighted pseudo-normals (Bærentzen & Aanæs 2005): per face, per vertex and per
    /// triangle edge (ab, ac, bc), for the inside test of closed manifold meshes.
    face_n: Vec<V3>,
    vert_n: Vec<V3>,
    edge_n: Vec<[V3; 3]>,
}

/// Triangles per leaf.
const LEAF: usize = 4;

fn tri_box(v: &[V3], t: &[u32; 3]) -> (V3, V3) {
    let mut lo = v[t[0] as usize];
    let mut hi = lo;
    for &i in &t[1..] {
        for k in 0..3 {
            lo[k] = lo[k].min(v[i as usize][k]);
            hi[k] = hi[k].max(v[i as usize][k]);
        }
    }
    (lo, hi)
}

/// Distance between two axis-aligned boxes (0 when they overlap).
fn box_gap(alo: &V3, ahi: &V3, blo: &V3, bhi: &V3) -> f64 {
    let mut s = 0.0;
    for k in 0..3 {
        let g = (alo[k] - bhi[k]).max(blo[k] - ahi[k]).max(0.0);
        s += g * g;
    }
    s.sqrt()
}

/// Closest point of triangle `abc` to `p` (Ericson, *Real-Time Collision Detection*, 5.1.5).
pub fn closest_on_triangle(p: &V3, a: &V3, b: &V3, c: &V3) -> V3 {
    closest_on_triangle_feature(p, a, b, c).0
}

/// [`closest_on_triangle`] with the feature reached: 0 face, 1–3 vertex a/b/c, 4 edge ab,
/// 5 edge ac, 6 edge bc.
pub fn closest_on_triangle_feature(p: &V3, a: &V3, b: &V3, c: &V3) -> (V3, u8) {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(&ab, &ap);
    let d2 = dot(&ac, &ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (*a, 1);
    }
    let bp = sub(p, b);
    let d3 = dot(&ab, &bp);
    let d4 = dot(&ac, &bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (*b, 2);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (crate::math::add_scl(a, &ab, v), 4);
    }
    let cp = sub(p, c);
    let d5 = dot(&ab, &cp);
    let d6 = dot(&ac, &cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (*c, 3);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (crate::math::add_scl(a, &ac, w), 5);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (crate::math::add_scl(b, &sub(c, b), w), 6);
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    (
        add(&crate::math::add_scl(a, &ab, v), &crate::math::scl(&ac, w)),
        0,
    )
}

/// Result of a mesh query: distance, witness points (world), triangle(s).
#[derive(Clone, Copy, Debug)]
pub struct MeshDistance {
    /// Distance (point and mesh–mesh queries: unsigned; shape–mesh: signed per triangle, the
    /// minimum over triangles, negative when the shape penetrates a triangle).
    pub dist: f64,
    pub p1: V3,
    pub p2: V3,
    /// Triangle on this mesh (and on the other mesh for mesh–mesh).
    pub tri: usize,
    pub tri2: usize,
    /// Convex-solver certificate of `dist` (0 for point queries: closed form).
    pub err: f64,
    /// Triangles tested (the work the tree saved is `tris − tested`).
    pub tested: usize,
}

impl TriMesh {
    /// Build from vertices and triangles (indices checked; degenerate triangles kept: they
    /// are segments or points to the convex solver).
    pub fn new(verts: Vec<V3>, tris: Vec<[u32; 3]>) -> Result<TriMesh, CollideError> {
        if tris.is_empty() {
            return Err(CollideError::Mesh("triangle mesh without triangles".into()));
        }
        for t in &tris {
            if t.iter().any(|&i| i as usize >= verts.len()) {
                return Err(CollideError::Mesh("triangle index out of range".into()));
            }
        }
        if verts.iter().flatten().any(|x| !x.is_finite()) {
            return Err(CollideError::Mesh("non-finite vertex".into()));
        }
        let mut m = TriMesh {
            order: (0..tris.len() as u32).collect(),
            verts,
            tris,
            nodes: Vec::new(),
            face_n: Vec::new(),
            vert_n: Vec::new(),
            edge_n: Vec::new(),
        };
        m.build();
        m.pseudo_normals();
        Ok(m)
    }

    fn build(&mut self) {
        let boxes: Vec<(V3, V3)> = self.tris.iter().map(|t| tri_box(&self.verts, t)).collect();
        let cent: Vec<V3> = boxes
            .iter()
            .map(|(l, h)| {
                [
                    0.5 * (l[0] + h[0]),
                    0.5 * (l[1] + h[1]),
                    0.5 * (l[2] + h[2]),
                ]
            })
            .collect();
        self.nodes.push(Node {
            lo: [0.0; 3],
            hi: [0.0; 3],
            first: 0,
            count: 0,
        });
        // iterative median split on the longest centroid axis
        let mut stack = vec![(0usize, 0usize, self.tris.len())];
        while let Some((ni, a, b)) = stack.pop() {
            let mut lo = [f64::INFINITY; 3];
            let mut hi = [f64::NEG_INFINITY; 3];
            let mut clo = [f64::INFINITY; 3];
            let mut chi = [f64::NEG_INFINITY; 3];
            for &t in &self.order[a..b] {
                let (l, h) = &boxes[t as usize];
                let c = &cent[t as usize];
                for k in 0..3 {
                    lo[k] = lo[k].min(l[k]);
                    hi[k] = hi[k].max(h[k]);
                    clo[k] = clo[k].min(c[k]);
                    chi[k] = chi[k].max(c[k]);
                }
            }
            self.nodes[ni].lo = lo;
            self.nodes[ni].hi = hi;
            if b - a <= LEAF {
                self.nodes[ni].first = a as u32;
                self.nodes[ni].count = (b - a) as u32;
                continue;
            }
            let ax = (0..3)
                .max_by(|&i, &j| (chi[i] - clo[i]).total_cmp(&(chi[j] - clo[j])))
                .unwrap_or(0);
            let mid = (a + b) / 2;
            self.order[a..b].select_nth_unstable_by(mid - a, |&x, &y| {
                cent[x as usize][ax]
                    .total_cmp(&cent[y as usize][ax])
                    .then(x.cmp(&y))
            });
            let left = self.nodes.len();
            for _ in 0..2 {
                self.nodes.push(Node {
                    lo: [0.0; 3],
                    hi: [0.0; 3],
                    first: 0,
                    count: 0,
                });
            }
            self.nodes[ni].first = left as u32;
            self.nodes[ni].count = 0;
            stack.push((left + 1, mid, b));
            stack.push((left, a, mid));
        }
    }

    fn pseudo_normals(&mut self) {
        let nv = self.verts.len();
        self.face_n = (0..self.tris.len())
            .map(|i| {
                let [a, b, c] = self.triangle(i);
                crate::math::normalized(&cross(&sub(&b, &a), &sub(&c, &a)))
            })
            .collect();
        self.vert_n = vec![[0.0; 3]; nv];
        let mut edges: Vec<((u32, u32), usize)> = Vec::with_capacity(3 * self.tris.len());
        for (f, t) in self.tris.iter().enumerate() {
            for k in 0..3 {
                let (i, j, l) = (
                    t[k] as usize,
                    t[(k + 1) % 3] as usize,
                    t[(k + 2) % 3] as usize,
                );
                let e1 = crate::math::normalized(&sub(&self.verts[j], &self.verts[i]));
                let e2 = crate::math::normalized(&sub(&self.verts[l], &self.verts[i]));
                let ang = dot(&e1, &e2).clamp(-1.0, 1.0).acos();
                self.vert_n[i] = crate::math::add_scl(&self.vert_n[i], &self.face_n[f], ang);
                let (x, y) = (t[k].min(t[(k + 1) % 3]), t[k].max(t[(k + 1) % 3]));
                edges.push(((x, y), f));
            }
        }
        edges.sort_unstable();
        let edge_sum = |x: u32, y: u32| -> V3 {
            let key = (x.min(y), x.max(y));
            let i = edges.partition_point(|e| e.0 < key);
            let mut n = [0.0; 3];
            for e in &edges[i..] {
                if e.0 != key {
                    break;
                }
                n = add(&n, &self.face_n[e.1]);
            }
            n
        };
        self.edge_n = self
            .tris
            .iter()
            .map(|t| {
                [
                    edge_sum(t[0], t[1]),
                    edge_sum(t[0], t[2]),
                    edge_sum(t[1], t[2]),
                ]
            })
            .collect();
    }

    /// Unsigned distance and whether the point is inside the solid, from the pseudo-normal of
    /// the closest feature (exact for closed, consistently oriented manifold meshes;
    /// O(log triangles), unlike [`TriMesh::winding_number`]).
    pub fn distance_inside(&self, p: &V3) -> (f64, bool) {
        let mut best = (f64::INFINITY, *p, 0usize, 0u8);
        self.search(
            |lo, hi| box_gap(lo, hi, p, p),
            |t, _| {
                let [a, b, c] = self.triangle(t);
                let (q, f) = closest_on_triangle_feature(p, &a, &b, &c);
                let d = norm(&sub(p, &q));
                if d < best.0 || (d == best.0 && t < best.2) {
                    best = (d, q, t, f);
                }
                best.0
            },
        );
        let (d, q, t, f) = best;
        let tr = self.tris[t];
        let n = match f {
            0 => self.face_n[t],
            1..=3 => self.vert_n[tr[(f - 1) as usize] as usize],
            _ => self.edge_n[t][(f - 4) as usize],
        };
        (d, d > 0.0 && dot(&sub(p, &q), &n) < 0.0)
    }

    pub fn triangle(&self, i: usize) -> [V3; 3] {
        let t = self.tris[i];
        [
            self.verts[t[0] as usize],
            self.verts[t[1] as usize],
            self.verts[t[2] as usize],
        ]
    }

    /// Bounds of the whole mesh (mesh frame): `(lo, hi)` corners.
    pub fn aabb(&self) -> (V3, V3) {
        (self.nodes[0].lo, self.nodes[0].hi)
    }

    /// Branch and bound over the tree: `lower(node)` bounds the query distance from below on
    /// a node's box, `leaf(tri, best)` evaluates a triangle.
    fn search(
        &self,
        mut lower: impl FnMut(&V3, &V3) -> f64,
        mut leaf: impl FnMut(usize, f64) -> f64,
    ) -> usize {
        let mut best = f64::INFINITY;
        let mut tested = 0;
        let mut stack: Vec<(f64, u32)> = Vec::with_capacity(64);
        stack.push((lower(&self.nodes[0].lo, &self.nodes[0].hi), 0));
        while let Some((lb, ni)) = stack.pop() {
            if lb > best {
                continue;
            }
            let n = &self.nodes[ni as usize];
            if n.count > 0 {
                for &t in &self.order[n.first as usize..(n.first + n.count) as usize] {
                    tested += 1;
                    best = best.min(leaf(t as usize, best));
                }
            } else {
                let (c0, c1) = (n.first, n.first + 1);
                let l0 = lower(&self.nodes[c0 as usize].lo, &self.nodes[c0 as usize].hi);
                let l1 = lower(&self.nodes[c1 as usize].lo, &self.nodes[c1 as usize].hi);
                // nearer child last: popped first
                if l0 <= l1 {
                    stack.push((l1, c1));
                    stack.push((l0, c0));
                } else {
                    stack.push((l0, c0));
                    stack.push((l1, c1));
                }
            }
        }
        tested
    }

    /// Exact unsigned distance from a point (mesh frame) to the surface, and the closest point.
    pub fn closest_point(&self, p: &V3) -> MeshDistance {
        let mut best = (f64::INFINITY, *p, 0usize);
        let tested = self.search(
            |lo, hi| box_gap(lo, hi, p, p),
            |t, _| {
                let [a, b, c] = self.triangle(t);
                let q = closest_on_triangle(p, &a, &b, &c);
                let d = norm(&sub(p, &q));
                if d < best.0 || (d == best.0 && t < best.2) {
                    best = (d, q, t);
                }
                best.0
            },
        );
        MeshDistance {
            dist: best.0,
            p1: *p,
            p2: best.1,
            tri: best.2,
            tri2: 0,
            err: 0.0,
            tested,
        }
    }

    /// Generalised winding number of a point (mesh frame): 1 inside a closed, outward-oriented
    /// mesh, 0 outside (van Oosterom–Strackee solid angles; O(triangles)).
    pub fn winding_number(&self, p: &V3) -> f64 {
        let mut w = 0.0;
        for i in 0..self.tris.len() {
            let [a, b, c] = self.triangle(i);
            let (a, b, c) = (sub(&a, p), sub(&b, p), sub(&c, p));
            let (la, lb, lc) = (norm(&a), norm(&b), norm(&c));
            let num = dot(&a, &cross(&b, &c));
            let den = la * lb * lc + dot(&a, &b) * lc + dot(&b, &c) * la + dot(&c, &a) * lb;
            w += 2.0 * num.atan2(den);
        }
        w / (4.0 * std::f64::consts::PI)
    }

    /// Signed distance of a point (mesh frame): negative inside a closed mesh.
    pub fn signed_distance(&self, p: &V3) -> f64 {
        let d = self.closest_point(p).dist;
        if self.winding_number(p) > 0.5 {
            -d
        } else {
            d
        }
    }

    /// Distance from a convex shape (`spos`, `smat` world) to this mesh (`mpos`, `mmat`
    /// world): the minimum over triangles of the convex solver's signed distance. Witness
    /// points and normal in world coordinates; `normal` points from the shape to the mesh.
    pub fn shape_distance(
        &self,
        mpos: &V3,
        mmat: &M3,
        s: &Shape,
        spos: &V3,
        smat: &M3,
        opt: &ConvexOptions,
    ) -> Option<(MeshDistance, V3)> {
        // the shape in the mesh frame
        let lpos = mul_mtv(mmat, &sub(spos, mpos));
        let lmat = mul_mtm(mmat, smat);
        let (c, h) = s.local_aabb()?;
        let wc = add(&mul_mv(&lmat, &c), &lpos);
        let mut wh = [0.0; 3];
        for r in 0..3 {
            wh[r] = lmat[3 * r].abs() * h[0]
                + lmat[3 * r + 1].abs() * h[1]
                + lmat[3 * r + 2].abs() * h[2];
        }
        let slo = sub(&wc, &wh);
        let shi = add(&wc, &wh);
        let id = crate::math::IDENTITY;
        let mut best: Option<(f64, crate::convex::ConvexResult, usize)> = None;
        let tested = self.search(
            |lo, hi| box_gap(lo, hi, &slo, &shi),
            |t, _| {
                let tri = Shape::Poly(Poly::new(&self.triangle(t)));
                let r = query(
                    &Placed {
                        shape: s,
                        pos: lpos,
                        mat: lmat,
                    },
                    &Placed {
                        shape: &tri,
                        pos: [0.0; 3],
                        mat: id,
                    },
                    opt,
                );
                if best
                    .as_ref()
                    .is_none_or(|b| r.dist < b.0 || (r.dist == b.0 && t < b.2))
                {
                    best = Some((r.dist, r, t));
                }
                best.as_ref().map_or(f64::INFINITY, |b| b.0.max(0.0))
            },
        );
        let (_, r, t) = best?;
        let w = |x: &V3| add(&mul_mv(mmat, x), mpos);
        Some((
            MeshDistance {
                dist: r.dist,
                p1: w(&r.p1),
                p2: w(&r.p2),
                tri: t,
                tri2: 0,
                err: r.err,
                tested,
            },
            mul_mv(mmat, &r.normal),
        ))
    }

    /// Contacts of a convex shape with this mesh: one per triangle closer than `margin`
    /// (normal from the shape to the mesh, MuJoCo's geom-1-to-geom-2 convention with the
    /// shape as geom 1), the `out.len()` deepest kept, ties by triangle index. Returns the
    /// count written.
    #[expect(
        clippy::too_many_arguments,
        reason = "two placed objects, margin and options"
    )]
    pub fn shape_contacts(
        &self,
        mpos: &V3,
        mmat: &M3,
        s: &Shape,
        spos: &V3,
        smat: &M3,
        margin: f64,
        opt: &ConvexOptions,
        out: &mut [PreContact],
    ) -> usize {
        let lpos = mul_mtv(mmat, &sub(spos, mpos));
        let lmat = mul_mtm(mmat, smat);
        let Some((c, h)) = s.local_aabb() else {
            return 0;
        };
        let wc = add(&mul_mv(&lmat, &c), &lpos);
        let mut wh = [0.0; 3];
        for r in 0..3 {
            wh[r] = lmat[3 * r].abs() * h[0]
                + lmat[3 * r + 1].abs() * h[1]
                + lmat[3 * r + 2].abs() * h[2]
                + margin.max(0.0);
        }
        let slo = sub(&wc, &wh);
        let shi = add(&wc, &wh);
        let id = crate::math::IDENTITY;
        let cap = out.len();
        let mut n = 0usize;
        // keep the `cap` deepest: (dist, tri) in `keys`, contacts in `out`
        let mut keys = [(f64::INFINITY, usize::MAX); 64];
        let cap = cap.min(keys.len());
        self.search(
            |lo, hi| {
                if box_gap(lo, hi, &slo, &shi) > 0.0 {
                    f64::INFINITY
                } else {
                    f64::NEG_INFINITY
                }
            },
            |t, _| {
                let tri = Shape::Poly(Poly::new(&self.triangle(t)));
                let r = query(
                    &Placed {
                        shape: s,
                        pos: lpos,
                        mat: lmat,
                    },
                    &Placed {
                        shape: &tri,
                        pos: [0.0; 3],
                        mat: id,
                    },
                    opt,
                );
                if r.dist < margin {
                    let pc = PreContact {
                        dist: r.dist,
                        pos: add(
                            &mul_mv(mmat, &crate::math::scl(&add(&r.p1, &r.p2), 0.5)),
                            mpos,
                        ),
                        normal: mul_mv(mmat, &r.normal),
                        tangent: [0.0; 3],
                    };
                    let key = (r.dist, t);
                    let slot = if n < cap {
                        n += 1;
                        Some(n - 1)
                    } else {
                        // replace the shallowest kept one if this one is deeper
                        let (wi, w) = keys[..cap]
                            .iter()
                            .enumerate()
                            .max_by(|a, b| a.1 .0.total_cmp(&b.1 .0).then(a.1 .1.cmp(&b.1 .1)))
                            .map(|(i, k)| (i, *k))
                            .unwrap_or((0, (f64::NEG_INFINITY, 0)));
                        (key.0 < w.0 || (key.0 == w.0 && key.1 < w.1)).then_some(wi)
                    };
                    if let Some(i) = slot {
                        keys[i] = key;
                        out[i] = pc;
                    }
                }
                f64::NEG_INFINITY
            },
        );
        // deterministic order: by triangle index
        let mut idx = [0usize; 64];
        for (i, v) in idx.iter_mut().enumerate().take(n) {
            *v = i;
        }
        idx[..n].sort_by_key(|&i| keys[i].1);
        let mut tmp = [PreContact::default(); 64];
        for (k, &i) in idx[..n].iter().enumerate() {
            tmp[k] = out[i];
        }
        out[..n].copy_from_slice(&tmp[..n]);
        n
    }

    /// Exact distance between two meshes (each with its world pose): minimum over triangle
    /// pairs, by simultaneous descent of both trees (0 when they intersect).
    pub fn mesh_distance(
        &self,
        apos: &V3,
        amat: &M3,
        other: &TriMesh,
        bpos: &V3,
        bmat: &M3,
        opt: &ConvexOptions,
    ) -> MeshDistance {
        // other's triangles in this mesh's frame
        let rel_p = mul_mtv(amat, &sub(bpos, apos));
        let rel_m = mul_mtm(amat, bmat);
        let to_a = |x: &V3| add(&mul_mv(&rel_m, x), &rel_p);
        // other's node boxes in this frame (rotated boxes, conservative)
        let obox = |n: &Node| {
            let c = [
                0.5 * (n.lo[0] + n.hi[0]),
                0.5 * (n.lo[1] + n.hi[1]),
                0.5 * (n.lo[2] + n.hi[2]),
            ];
            let h = [
                0.5 * (n.hi[0] - n.lo[0]),
                0.5 * (n.hi[1] - n.lo[1]),
                0.5 * (n.hi[2] - n.lo[2]),
            ];
            let wc = to_a(&c);
            let mut wh = [0.0; 3];
            for r in 0..3 {
                wh[r] = rel_m[3 * r].abs() * h[0]
                    + rel_m[3 * r + 1].abs() * h[1]
                    + rel_m[3 * r + 2].abs() * h[2];
            }
            (sub(&wc, &wh), add(&wc, &wh))
        };
        let id = crate::math::IDENTITY;
        let mut best = MeshDistance {
            dist: f64::INFINITY,
            p1: [0.0; 3],
            p2: [0.0; 3],
            tri: 0,
            tri2: 0,
            err: 0.0,
            tested: 0,
        };
        let mut stack: Vec<(f64, u32, u32)> = Vec::with_capacity(128);
        let lb0 = {
            let (l, h) = obox(&other.nodes[0]);
            box_gap(&self.nodes[0].lo, &self.nodes[0].hi, &l, &h)
        };
        stack.push((lb0, 0, 0));
        while let Some((lb, ia, ib)) = stack.pop() {
            if lb > best.dist {
                continue;
            }
            let (na, nb) = (&self.nodes[ia as usize], &other.nodes[ib as usize]);
            if na.count > 0 && nb.count > 0 {
                for &ta in &self.order[na.first as usize..(na.first + na.count) as usize] {
                    let pa = Shape::Poly(Poly::new(&self.triangle(ta as usize)));
                    for &tb in &other.order[nb.first as usize..(nb.first + nb.count) as usize] {
                        let t = other.triangle(tb as usize);
                        let pb = Shape::Poly(Poly::new(&[to_a(&t[0]), to_a(&t[1]), to_a(&t[2])]));
                        best.tested += 1;
                        let r = query(
                            &Placed {
                                shape: &pa,
                                pos: [0.0; 3],
                                mat: id,
                            },
                            &Placed {
                                shape: &pb,
                                pos: [0.0; 3],
                                mat: id,
                            },
                            opt,
                        );
                        let d = r.dist.max(0.0);
                        let (ta, tb) = (ta as usize, tb as usize);
                        if d < best.dist || (d == best.dist && (ta, tb) < (best.tri, best.tri2)) {
                            best.dist = d;
                            best.p1 = add(&mul_mv(amat, &r.p1), apos);
                            best.p2 = add(&mul_mv(amat, &r.p2), apos);
                            best.tri = ta;
                            best.tri2 = tb;
                            best.err = r.err;
                        }
                    }
                }
                continue;
            }
            // descend the larger (or the inner) node
            let split_a = nb.count > 0
                || (na.count == 0 && {
                    let va: f64 = (0..3).map(|k| na.hi[k] - na.lo[k]).product();
                    let vb: f64 = (0..3).map(|k| nb.hi[k] - nb.lo[k]).product();
                    va >= vb
                });
            let kids: [(u32, u32); 2] = if split_a {
                [(na.first, ib), (na.first + 1, ib)]
            } else {
                [(ia, nb.first), (ia, nb.first + 1)]
            };
            let mut lbs = [(0.0, 0u32, 0u32); 2];
            for (k, &(a, b)) in kids.iter().enumerate() {
                let (l, h) = obox(&other.nodes[b as usize]);
                let n = &self.nodes[a as usize];
                lbs[k] = (box_gap(&n.lo, &n.hi, &l, &h), a, b);
            }
            if lbs[0].0 <= lbs[1].0 {
                stack.push(lbs[1]);
                stack.push(lbs[0]);
            } else {
                stack.push(lbs[0]);
                stack.push(lbs[1]);
            }
        }
        best
    }
}
