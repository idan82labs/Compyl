//! Deterministic quadric-error simplification (Garland–Heckbert) by half-edge collapse.
//!
//! * Vertices are welded by exact position first; a welded vertex whose source vertices carry
//!   different shading normals (a crease or a flat-shaded corner) is **locked** (never removed),
//!   so creases and hard edges survive.
//! * **Boundary preservation**: every boundary edge and every edge between two material slots
//!   adds a heavily weighted plane perpendicular to its face through the edge; a boundary vertex
//!   may only slide along a boundary edge.
//! * **Attribute preservation**: collapsing `u → v` adds `area(u) · (1 − n_u·n_v) · |u − v|²` to
//!   the cost (the quadric's units), so smooth-shaded regions keep their normal field.
//! * **Topology**: the link condition is enforced (manifold, watertight input stays watertight),
//!   and collapses that flip or fold a face (normal turning by more than ~78°) or create a
//!   degenerate face are refused.
//! * Determinism: a binary heap ordered by `(cost bits, u, v)`; no hash-map iteration order.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};
use std::sync::Arc;

use crate::accel::bvh::{Aabb, Bvh};
use crate::math::{v3, V3};
use crate::scene::instances::MeshData;

/// Symmetric 4×4 quadric (10 coefficients), `f64`.
#[derive(Clone, Copy, Debug, Default)]
struct Q([f64; 10]);

impl Q {
    fn plane(n: [f64; 3], d: f64, w: f64) -> Q {
        let [a, b, c] = n;
        Q([
            w * a * a,
            w * a * b,
            w * a * c,
            w * a * d,
            w * b * b,
            w * b * c,
            w * b * d,
            w * c * c,
            w * c * d,
            w * d * d,
        ])
    }
    fn add(&mut self, o: &Q) {
        for i in 0..10 {
            self.0[i] += o.0[i];
        }
    }
    fn eval(&self, p: V3) -> f64 {
        let (x, y, z) = (f64::from(p.x), f64::from(p.y), f64::from(p.z));
        let q = &self.0;
        q[0] * x * x
            + 2.0 * q[1] * x * y
            + 2.0 * q[2] * x * z
            + 2.0 * q[3] * x
            + q[4] * y * y
            + 2.0 * q[5] * y * z
            + 2.0 * q[6] * y
            + q[7] * z * z
            + 2.0 * q[8] * z
            + q[9]
    }
}

/// Result of one simplification.
#[derive(Clone, Debug)]
pub struct Simplified {
    pub mesh: MeshData,
    /// Boundary + non-manifold edges after welding: input, output.
    pub open_edges: (usize, usize),
}

fn d3(p: V3) -> [f64; 3] {
    [f64::from(p.x), f64::from(p.y), f64::from(p.z)]
}

struct Welded {
    pos: Vec<V3>,
    nrm: Vec<V3>,
    locked: Vec<bool>,
    faces: Vec<[u32; 3]>,
    slot: Vec<u32>,
    smooth: bool,
}

fn weld(m: &MeshData) -> Welded {
    let mut map: HashMap<[u32; 3], u32> = HashMap::new();
    let mut remap = Vec::with_capacity(m.positions.len());
    let mut pos = Vec::new();
    let mut nsum: Vec<V3> = Vec::new();
    let mut first_n: Vec<V3> = Vec::new();
    let mut locked = Vec::new();
    let smooth = m
        .normals
        .as_ref()
        .is_some_and(|n| n.len() == m.positions.len());
    for (i, p) in m.positions.iter().enumerate() {
        let key = [p[0].to_bits(), p[1].to_bits(), p[2].to_bits()];
        let n = if smooth {
            m.normals
                .as_ref()
                .map_or(V3::ZERO, |n| V3::from_arr(n[i]).norm())
        } else {
            V3::ZERO
        };
        let id = *map.entry(key).or_insert_with(|| {
            pos.push(V3::from_arr(*p));
            nsum.push(V3::ZERO);
            first_n.push(n);
            locked.push(false);
            pos.len() as u32 - 1
        });
        if smooth {
            let k = id as usize;
            if (first_n[k] - n).len() > 1e-4 {
                locked[k] = true;
            }
            nsum[k] += n;
        }
        remap.push(id);
    }
    let nt = m.tris.len();
    let per_tri = m.tri_material.len() == nt;
    let mut faces = Vec::with_capacity(nt);
    let mut slot = Vec::with_capacity(nt);
    for (k, t) in m.tris.iter().enumerate() {
        let f = [
            remap[t[0] as usize],
            remap[t[1] as usize],
            remap[t[2] as usize],
        ];
        if f[0] == f[1] || f[1] == f[2] || f[0] == f[2] {
            continue;
        }
        faces.push(f);
        slot.push(if per_tri {
            m.tri_material[k]
        } else {
            m.tri_material.first().copied().unwrap_or(0)
        });
    }
    let nrm = nsum.iter().map(|n| n.norm()).collect();
    Welded {
        pos,
        nrm,
        locked,
        faces,
        slot,
        smooth,
    }
}

/// Edge → faces using it (sorted endpoint key).
fn edge_faces(faces: &[[u32; 3]], alive: &[bool]) -> HashMap<(u32, u32), Vec<u32>> {
    let mut e: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
    for (fi, f) in faces.iter().enumerate() {
        if !alive[fi] {
            continue;
        }
        for k in 0..3 {
            let (a, b) = (f[k], f[(k + 1) % 3]);
            e.entry((a.min(b), a.max(b))).or_default().push(fi as u32);
        }
    }
    e
}

/// Open (boundary or non-manifold) edges of a face list.
pub fn open_edges(faces: &[[u32; 3]]) -> usize {
    let alive = vec![true; faces.len()];
    edge_faces(faces, &alive)
        .values()
        .filter(|v| v.len() != 2)
        .count()
}

fn face_normal(p: &[V3], f: &[u32; 3]) -> V3 {
    (p[f[1] as usize] - p[f[0] as usize]).cross(p[f[2] as usize] - p[f[0] as usize])
}

/// Sorted unique neighbours of vertex `x` over live faces.
fn neigh(vf: &[Vec<u32>], alive: &[bool], faces: &[[u32; 3]], x: usize, out: &mut Vec<u32>) {
    out.clear();
    for &f in &vf[x] {
        if alive[f as usize] {
            for &y in &faces[f as usize] {
                if y as usize != x {
                    out.push(y);
                }
            }
        }
    }
    out.sort_unstable();
    out.dedup();
}

/// Simplify `m` towards `target` triangles. Returns `None` when nothing could be collapsed.
pub fn simplify(m: &MeshData, target: usize) -> Option<Simplified> {
    let w = weld(m);
    let nv = w.pos.len();
    let mut faces = w.faces.clone();
    let mut alive = vec![true; faces.len()];
    let open_in = edge_faces(&faces, &alive)
        .values()
        .filter(|v| v.len() != 2)
        .count();
    // Vertex → faces.
    let mut vf: Vec<Vec<u32>> = vec![Vec::new(); nv];
    for (fi, f) in faces.iter().enumerate() {
        for &v in f {
            vf[v as usize].push(fi as u32);
        }
    }
    // Quadrics and areas.
    let mut q = vec![Q::default(); nv];
    let mut area = vec![0f64; nv];
    let mut ext = Aabb::EMPTY;
    for p in &w.pos {
        ext.grow(*p);
    }
    let diag = f64::from((ext.max - ext.min).len()).max(1e-12);
    for f in &faces {
        let n = face_normal(&w.pos, f);
        let a2 = f64::from(n.len());
        if a2 <= 0.0 {
            continue;
        }
        let nn = d3(n.norm());
        let p0 = d3(w.pos[f[0] as usize]);
        let d = -(nn[0] * p0[0] + nn[1] * p0[1] + nn[2] * p0[2]);
        let fq = Q::plane(nn, d, 0.5 * a2);
        for &v in f {
            q[v as usize].add(&fq);
            area[v as usize] += a2 / 6.0;
        }
    }
    // Boundary and material-seam constraint planes.
    let ef = edge_faces(&faces, &alive);
    let mut boundary = vec![false; nv];
    let mut keys: Vec<(u32, u32)> = ef.keys().copied().collect();
    keys.sort_unstable();
    for &(a, b) in &keys {
        let fs = &ef[&(a, b)];
        let seam = fs.len() == 2 && w.slot[fs[0] as usize] != w.slot[fs[1] as usize];
        if fs.len() == 2 && !seam {
            continue;
        }
        if fs.len() != 2 {
            boundary[a as usize] = true;
            boundary[b as usize] = true;
        }
        for &fi in fs {
            let fnm = face_normal(&w.pos, &faces[fi as usize]).norm();
            let e = w.pos[b as usize] - w.pos[a as usize];
            let n = e.cross(fnm).norm();
            if !n.is_finite() {
                continue;
            }
            let nn = d3(n);
            let p0 = d3(w.pos[a as usize]);
            let d = -(nn[0] * p0[0] + nn[1] * p0[1] + nn[2] * p0[2]);
            let wgt = 1e3 * f64::from(e.dot(e));
            let cq = Q::plane(nn, d, wgt);
            q[a as usize].add(&cq);
            q[b as usize].add(&cq);
        }
    }
    let mut stamp = vec![0u32; nv];
    let mut dead = vec![false; nv];
    let cost = |u: usize, v: usize, q: &[Q], area: &[f64]| -> f64 {
        let mut s = q[u];
        s.add(&q[v]);
        let mut c = s.eval(w.pos[v]).max(0.0);
        if w.smooth {
            // Same units as the quadric (area × length²): normal change times the squared
            // length of the collapsed edge.
            let e = w.pos[u] - w.pos[v];
            c += area[u] * f64::from(1.0 - w.nrm[u].dot(w.nrm[v])).max(0.0) * f64::from(e.dot(e));
        }
        c
    };
    type Entry = Reverse<(u64, u32, u32, u32, u32)>;
    let mut heap: BinaryHeap<Entry> = BinaryHeap::new();
    let push =
        |heap: &mut BinaryHeap<Entry>, u: u32, v: u32, stamp: &[u32], q: &[Q], area: &[f64]| {
            let c = cost(u as usize, v as usize, q, area);
            let bits = c.to_bits(); // non-negative f64: bit order = numeric order
            heap.push(Reverse((bits, u, v, stamp[u as usize], stamp[v as usize])));
        };
    for &(a, b) in &keys {
        for (u, v) in [(a, b), (b, a)] {
            if !w.locked[u as usize] {
                push(&mut heap, u, v, &stamp, &q, &area);
            }
        }
    }
    let mut n_alive = faces.len();
    let mut collapsed = 0usize;
    let mut nbr_u: Vec<u32> = Vec::new();
    let mut nbr_v: Vec<u32> = Vec::new();
    while n_alive > target {
        let Some(Reverse((_, u, v, su, sv))) = heap.pop() else {
            break;
        };
        let (ui, vi) = (u as usize, v as usize);
        if dead[ui] || dead[vi] || stamp[ui] != su || stamp[vi] != sv {
            // Stale: v (or u) changed since this entry was pushed; edges at the changed vertex
            // were re-pushed with the new stamps.
            continue;
        }
        // Faces around u; shared faces (contain v).
        let fu: Vec<u32> = vf[ui]
            .iter()
            .copied()
            .filter(|&f| alive[f as usize])
            .collect();
        let shared: Vec<u32> = fu
            .iter()
            .copied()
            .filter(|&f| faces[f as usize].contains(&v))
            .collect();
        if shared.is_empty() {
            continue;
        }
        // Boundary vertices only slide along a boundary edge.
        if boundary[ui] && !(boundary[vi] && shared.len() == 1) {
            continue;
        }
        // Link condition: common neighbours = vertices opposite the shared edge.
        neigh(&vf, &alive, &faces, ui, &mut nbr_u);
        neigh(&vf, &alive, &faces, vi, &mut nbr_v);
        let common = nbr_u
            .iter()
            .filter(|x| nbr_v.binary_search(x).is_ok())
            .count();
        if common != shared.len() {
            continue;
        }
        // Flip / fold / degeneracy check on faces that keep existing.
        let mut ok = true;
        for &f in &fu {
            if shared.contains(&f) {
                continue;
            }
            let old = faces[f as usize];
            let mut new = old;
            for x in &mut new {
                if *x == u {
                    *x = v;
                }
            }
            let n0 = face_normal(&w.pos, &old);
            let n1 = face_normal(&w.pos, &new);
            let (l0, l1) = (n0.len(), n1.len());
            if l1 <= 1e-12 * l0.max(1e-30) || n0.dot(n1) < 0.2 * l0 * l1 {
                ok = false;
                break;
            }
        }
        if !ok {
            continue;
        }
        // Collapse.
        for &f in &shared {
            alive[f as usize] = false;
            n_alive -= 1;
        }
        for &f in &fu {
            if alive[f as usize] {
                for x in &mut faces[f as usize] {
                    if *x == u {
                        *x = v;
                    }
                }
                vf[vi].push(f);
            }
        }
        vf[ui].clear();
        dead[ui] = true;
        let qu = q[ui];
        q[vi].add(&qu);
        area[vi] += area[ui];
        boundary[vi] |= boundary[ui] && shared.len() == 1;
        stamp[vi] += 1;
        collapsed += 1;
        vf[vi].retain(|&f| alive[f as usize]);
        vf[vi].sort_unstable();
        vf[vi].dedup();
        // Half-edge collapse moves no vertex, so only edges at v change cost.
        neigh(&vf, &alive, &faces, vi, &mut nbr_v);
        for &x in &nbr_v {
            if !w.locked[vi] {
                push(&mut heap, v, x, &stamp, &q, &area);
            }
            if !w.locked[x as usize] {
                push(&mut heap, x, v, &stamp, &q, &area);
            }
        }
    }
    if collapsed == 0 {
        return None;
    }
    // Compact.
    let mut new_id = vec![u32::MAX; nv];
    let mut pos = Vec::new();
    let mut nrm = Vec::new();
    let mut tris = Vec::with_capacity(n_alive);
    let mut slots = Vec::with_capacity(n_alive);
    for (fi, f) in faces.iter().enumerate() {
        if !alive[fi] {
            continue;
        }
        let mut t = [0u32; 3];
        for k in 0..3 {
            let x = f[k] as usize;
            if new_id[x] == u32::MAX {
                new_id[x] = pos.len() as u32;
                pos.push(w.pos[x].arr());
                nrm.push(w.nrm[x].arr());
            }
            t[k] = new_id[x];
        }
        tris.push(t);
        slots.push(w.slot[fi]);
    }
    let open_out = open_edges(&tris);
    let one_slot = slots.iter().all(|&s| Some(&s) == slots.first());
    let out = MeshData {
        name: format!("{}~{}", m.name, tris.len()),
        positions: Arc::new(pos),
        tris: Arc::new(tris),
        // Locked (crease) vertices of smooth meshes keep their averaged normal; a mesh without
        // normals stays flat shaded.
        normals: w.smooth.then(|| Arc::new(nrm)),
        tri_material: Arc::new(if one_slot {
            vec![slots.first().copied().unwrap_or(0)]
        } else {
            slots
        }),
    };
    let _ = diag;
    Some(Simplified {
        mesh: out,
        open_edges: (open_in, open_out),
    })
}

/// Closest point on triangle `abc` to `p` (Ericson, Real-Time Collision Detection 5.1.5).
fn closest_on_tri(p: V3, a: V3, b: V3, c: V3) -> V3 {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * (d1 / (d1 - d3));
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let den = 1.0 / (va + vb + vc);
    a + ab * (vb * den) + ac * (vc * den)
}

fn box_dist2(p: V3, mn: V3, mx: V3) -> f32 {
    let d = v3(
        (mn.x - p.x).max(0.0).max(p.x - mx.x),
        (mn.y - p.y).max(0.0).max(p.y - mx.y),
        (mn.z - p.z).max(0.0).max(p.z - mx.z),
    );
    d.dot(d)
}

/// Distances and normal deviations from samples of `a` (vertices for distance, triangle
/// centroids for both) to the closest points of `b`'s surface.
pub struct Deviation {
    /// One-sided Hausdorff distance, a conservative upper bound (local units).
    pub distance: f32,
    /// Area-weighted mean angle (radians) between `a`'s shading normal at a triangle centroid
    /// and `b`'s shading normal (interpolated when smooth, else the face normal) at the
    /// closest point.
    pub normal_mean: f32,
    /// Largest angle (radians) between `a`'s shading normal at a triangle centroid and `b`'s
    /// at the closest point: glossy highlights move with the worst facet, not the average.
    pub normal_max: f32,
}

fn shading_normal(m: &MeshData, t: usize, p: V3) -> V3 {
    let tri = m.tris[t];
    let q = |i: u32| V3::from_arr(m.positions[i as usize]);
    let (a, b, c) = (q(tri[0]), q(tri[1]), q(tri[2]));
    let fnm = (b - a).cross(c - a);
    match &m.normals {
        Some(n) if n.len() == m.positions.len() => {
            // Barycentrics of p (on the triangle) by sub-areas.
            let ar = fnm.len().max(1e-30);
            let wa = (b - p).cross(c - p).len() / ar;
            let wb = (c - p).cross(a - p).len() / ar;
            let wc = 1.0 - wa - wb;
            let nn = V3::from_arr(n[tri[0] as usize]) * wa
                + V3::from_arr(n[tri[1] as usize]) * wb
                + V3::from_arr(n[tri[2] as usize]) * wc.max(0.0);
            let nn = nn.norm();
            if nn.is_finite() {
                nn
            } else {
                fnm.norm()
            }
        }
        _ => fnm.norm(),
    }
}

/// Distance and normal deviation from `a` to `b` (see [`Deviation`]).
pub fn deviation(a: &MeshData, b: &MeshData) -> Deviation {
    let bp: Vec<V3> = b.positions.iter().map(|p| V3::from_arr(*p)).collect();
    if b.tris.is_empty() {
        return Deviation {
            distance: f32::INFINITY,
            normal_mean: std::f32::consts::PI,
            normal_max: std::f32::consts::PI,
        };
    }
    let (bounds, cents): (Vec<Aabb>, Vec<V3>) = b
        .tris
        .iter()
        .map(|t| {
            let mut bb = Aabb::EMPTY;
            for &i in t {
                bb.grow(bp[i as usize]);
            }
            (bb, (bb.min + bb.max) * 0.5)
        })
        .unzip();
    let bvh = Bvh::build(&bounds, &cents);
    let nearest = |p: V3| -> (f32, usize, V3) {
        let mut best = (f32::MAX, 0usize, p);
        let mut stack = vec![0u32];
        while let Some(ni) = stack.pop() {
            let n = &bvh.nodes[ni as usize];
            if box_dist2(p, n.bmin, n.bmax) >= best.0 {
                continue;
            }
            if n.count > 0 {
                for k in n.left_first..n.left_first + n.count {
                    let ti = bvh.prim_idx[k as usize] as usize;
                    let t = b.tris[ti];
                    let c =
                        closest_on_tri(p, bp[t[0] as usize], bp[t[1] as usize], bp[t[2] as usize]);
                    let d = (c - p).dot(c - p);
                    if d < best.0 {
                        best = (d, ti, c);
                    }
                }
            } else {
                let (l, r) = (n.left_first, n.left_first + 1);
                let dl = box_dist2(p, bvh.nodes[l as usize].bmin, bvh.nodes[l as usize].bmax);
                let dr = box_dist2(p, bvh.nodes[r as usize].bmin, bvh.nodes[r as usize].bmax);
                if dl < dr {
                    stack.push(r);
                    stack.push(l);
                } else {
                    stack.push(l);
                    stack.push(r);
                }
            }
        }
        (best.0.sqrt(), best.1, best.2)
    };
    let ap: Vec<V3> = a.positions.iter().map(|p| V3::from_arr(*p)).collect();
    let to_tri = |x: V3, j: u32| {
        let t = b.tris[j as usize];
        let c = closest_on_tri(x, bp[t[0] as usize], bp[t[1] as usize], bp[t[2] as usize]);
        (c - x).len()
    };
    let bound = hausdorff_bound(
        &ap,
        &a.tris,
        &|x: V3| {
            let (d, j, _) = nearest(x);
            (d, j as u32)
        },
        &to_tri,
    );
    let per_tri = |ti: usize| -> (f32, f64, f64, f64) {
        let t = a.tris[ti];
        let (p0, p1, p2) = (ap[t[0] as usize], ap[t[1] as usize], ap[t[2] as usize]);
        let c = (p0 + p1 + p2) * (1.0 / 3.0);
        let area = f64::from(0.5 * (p1 - p0).cross(p2 - p0).len());
        let (d, bt, q) = nearest(c);
        let na = shading_normal(a, ti, c);
        let nb = shading_normal(b, bt, q);
        // Orientation-free: two-sided shading.
        let ang = f64::from(na.dot(nb).abs().clamp(0.0, 1.0)).acos();
        (d, area * ang, area, ang)
    };
    let (dmax, wsum, asum, amax) = {
        #[cfg(feature = "cpu")]
        {
            use rayon::prelude::*;
            (0..a.tris.len()).into_par_iter().map(per_tri).reduce(
                || (0.0, 0.0, 0.0, 0.0),
                |x, y| (x.0.max(y.0), x.1 + y.1, x.2 + y.2, x.3.max(y.3)),
            )
        }
        #[cfg(not(feature = "cpu"))]
        {
            (0..a.tris.len())
                .map(per_tri)
                .fold((0.0, 0.0, 0.0, 0.0), |x, y| {
                    (x.0.max(y.0), x.1 + y.1, x.2 + y.2, x.3.max(y.3))
                })
        }
    };
    Deviation {
        distance: bound.max(dmax),
        normal_mean: if asum > 0.0 {
            (wsum / asum) as f32
        } else {
            0.0
        },
        normal_max: amax as f32,
    }
}

/// One-sided Hausdorff distance from the surface of `a` to the surface of `b`: a conservative
/// upper bound (see [`hausdorff_bound`]).
pub fn hausdorff(a: &MeshData, b: &MeshData) -> f32 {
    deviation(a, b).distance
}

/// Upper bound on `max_{x ∈ A} d(x, B)` over the triangles `tris` of `A` (positions `p`),
/// given `nearest(x) = (d(x, B), closest triangle of B)` and `to_tri(x, j) = d(x, B_j)`. On a
/// triangle `T` two bounds hold, and the smaller is kept:
/// * Lipschitz: `d(·, B)` is 1-Lipschitz, so `max_T d ≤ d(s) + max_{x∈T} |x − s|` for any
///   sample `s` (corners and centroid);
/// * convexity: `d(·, B_j)` for one triangle `B_j` is convex, so its maximum over `T` is at a
///   corner, and `max_T d(·, B) ≤ max_corners d(·, B_j)` for any `j` (the closest triangles of
///   the samples are tried) — tight where `T` lies over one triangle of `B`.
///
/// Pieces whose bound exceeds the best sampled distance (a lower bound on the answer) by more
/// than 2 % are split into four, up to 8 levels; the result is never below the true distance
/// (up to the rounding of the closest-point queries, covered by a relative 1e-5). A sampled
/// maximum (vertices and centroids only) under-estimated it by 19–36 % on 4 of 24 levels.
pub fn hausdorff_bound(
    p: &[V3],
    tris: &[[u32; 3]],
    nearest: &(dyn Fn(V3) -> (f32, u32) + Sync),
    to_tri: &(dyn Fn(V3, u32) -> f32 + Sync),
) -> f32 {
    const TOL: f32 = 1.02;
    const MAX_DEPTH: u32 = 8;
    #[derive(Clone, Copy)]
    struct Piece {
        v: [V3; 3],
        d: [f32; 3],
        j: [u32; 3],
        up: f32,
        lo: f32,
    }
    let far = |s: V3, v: &[V3; 3]| (v[0] - s).len().max((v[1] - s).len()).max((v[2] - s).len());
    let make = |v: [V3; 3], d: [f32; 3], j: [u32; 3]| -> Piece {
        let m = (v[0] + v[1] + v[2]) * (1.0 / 3.0);
        let (dm, jm) = nearest(m);
        let mut up = dm + far(m, &v);
        for k in 0..3 {
            up = up.min(d[k] + far(v[k], &v));
        }
        for cand in [j[0], j[1], j[2], jm] {
            let c = to_tri(v[0], cand)
                .max(to_tri(v[1], cand))
                .max(to_tri(v[2], cand));
            up = up.min(c);
        }
        let lo = d[0].max(d[1]).max(d[2]).max(dm);
        Piece {
            v,
            d,
            j,
            up: up.max(lo),
            lo,
        }
    };
    let nv: Vec<(f32, u32)> = {
        #[cfg(feature = "cpu")]
        {
            use rayon::prelude::*;
            p.par_iter().map(|&x| nearest(x)).collect()
        }
        #[cfg(not(feature = "cpu"))]
        {
            p.iter().map(|&x| nearest(x)).collect()
        }
    };
    let first = |t: &[u32; 3]| -> Piece {
        let ix = [t[0] as usize, t[1] as usize, t[2] as usize];
        make(ix.map(|i| p[i]), ix.map(|i| nv[i].0), ix.map(|i| nv[i].1))
    };
    let mut open: Vec<Piece> = {
        #[cfg(feature = "cpu")]
        {
            use rayon::prelude::*;
            tris.par_iter().map(first).collect()
        }
        #[cfg(not(feature = "cpu"))]
        {
            tris.iter().map(first).collect()
        }
    };
    let mut lower = open.iter().fold(0.0f32, |l, pc| l.max(pc.lo));
    let mut bound = lower;
    for depth in 0..=MAX_DEPTH {
        let (keep, settle): (Vec<Piece>, Vec<Piece>) =
            open.into_iter().partition(|pc| pc.up > lower * TOL);
        bound = settle.iter().fold(bound, |b, pc| b.max(pc.up));
        if keep.is_empty() || depth == MAX_DEPTH {
            bound = keep.iter().fold(bound, |b, pc| b.max(pc.up));
            break;
        }
        let split = |pc: &Piece| -> [Piece; 4] {
            let [a, b, c] = pc.v;
            let mids = [(a + b) * 0.5, (b + c) * 0.5, (c + a) * 0.5];
            let nm = mids.map(nearest);
            let [(dab, jab), (dbc, jbc), (dca, jca)] = nm;
            let [ab, bc, ca] = mids;
            let [da, db, dc] = pc.d;
            let [ja, jb, jc] = pc.j;
            [
                make([a, ab, ca], [da, dab, dca], [ja, jab, jca]),
                make([ab, b, bc], [dab, db, dbc], [jab, jb, jbc]),
                make([ca, bc, c], [dca, dbc, dc], [jca, jbc, jc]),
                make([ab, bc, ca], [dab, dbc, dca], [jab, jbc, jca]),
            ]
        };
        let next: Vec<Piece> = {
            #[cfg(feature = "cpu")]
            {
                use rayon::prelude::*;
                keep.par_iter().flat_map_iter(split).collect()
            }
            #[cfg(not(feature = "cpu"))]
            {
                keep.iter().flat_map(split).collect()
            }
        };
        lower = next.iter().fold(lower, |l, pc| l.max(pc.lo));
        open = next;
    }
    bound.max(lower) * (1.0 + 1e-5)
}
