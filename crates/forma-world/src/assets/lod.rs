//! Level-of-detail chain by vertex clustering (Rossignac & Borrel 1993): vertices are
//! snapped to a uniform grid, each occupied cell keeps the mean of its vertices, and
//! triangles that collapse are dropped. The cell size is bisected to reach a target share
//! of the full triangle count. Crude but deterministic and topology-agnostic (scans and
//! multi-shell models alike); the measured two-sided Hausdorff distance is reported with
//! every level, so the crudeness is visible, not hidden.

use std::collections::{BTreeSet, HashMap};

use rapier3d_f64::parry::query::PointQuery;
use rapier3d_f64::parry::shape::TriMesh;

use crate::math::V3;

/// A simplified mesh.
#[derive(Clone, Debug)]
pub struct Lod {
    pub verts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    pub max_err: f64,
    pub mean_err: f64,
}

fn cluster(verts: &[V3], tris: &[[u32; 3]], lo: V3, cell: f64) -> (Vec<V3>, Vec<[u32; 3]>) {
    let mut ids: HashMap<(i64, i64, i64), u32> = HashMap::new();
    let mut sums: Vec<(V3, u32)> = Vec::new();
    let mut map = Vec::with_capacity(verts.len());
    for v in verts {
        let q = (*v - lo) / cell;
        let key = (q.x.floor() as i64, q.y.floor() as i64, q.z.floor() as i64);
        let id = *ids.entry(key).or_insert_with(|| {
            sums.push((V3::ZERO, 0));
            (sums.len() - 1) as u32
        });
        sums[id as usize].0 += *v;
        sums[id as usize].1 += 1;
        map.push(id);
    }
    let nv: Vec<V3> = sums.iter().map(|(s, n)| *s / f64::from(*n)).collect();
    let mut seen = BTreeSet::new();
    let mut nt = Vec::new();
    for t in tris {
        let m = [map[t[0] as usize], map[t[1] as usize], map[t[2] as usize]];
        if m[0] == m[1] || m[1] == m[2] || m[0] == m[2] {
            continue;
        }
        let mut k = m;
        k.sort_unstable();
        if seen.insert(k) {
            nt.push(m);
        }
    }
    (nv, nt)
}

/// One-sided distances from `pts` to the surface of `mesh`: (max, mean).
pub fn one_sided(pts: &[V3], mesh: &TriMesh) -> (f64, f64) {
    if pts.is_empty() {
        return (0.0, 0.0);
    }
    let step = (pts.len() / 4000).max(1);
    let (mut mx, mut sum, mut n) = (0.0f64, 0.0, 0usize);
    for p in pts.iter().step_by(step) {
        let d = (mesh.project_local_point(*p, false).point - *p).length();
        mx = mx.max(d);
        sum += d;
        n += 1;
    }
    (mx, sum / n as f64)
}

/// Builds a LOD with about `share` of the triangles of `full` (a parry mesh of the same
/// vertices and triangles, used for the error measurement).
pub fn simplify(verts: &[V3], tris: &[[u32; 3]], full: &TriMesh, share: f64) -> Option<Lod> {
    let (lo, hi) = crate::world::aabb(verts)?;
    let diag = (hi - lo).length();
    if diag <= 0.0 || tris.len() < 64 {
        return None;
    }
    let target = ((tris.len() as f64) * share).max(16.0);
    let (mut a, mut b) = (diag * 1e-4, diag * 0.5);
    let mut best = cluster(verts, tris, lo, b);
    for _ in 0..14 {
        let c = (a * b).sqrt();
        let (v, t) = cluster(verts, tris, lo, c);
        if (t.len() as f64) > target {
            a = c;
        } else {
            b = c;
            best = (v, t);
        }
    }
    let (v, t) = best;
    if t.is_empty() {
        return None;
    }
    let lod_mesh = TriMesh::new(v.clone(), t.clone()).ok()?;
    let (m1, a1) = one_sided(&v, full);
    let (m2, a2) = one_sided(verts, &lod_mesh);
    Some(Lod {
        verts: v,
        tris: t,
        max_err: m1.max(m2),
        mean_err: 0.5 * (a1 + a2),
    })
}

/// Writes an OBJ (positions and faces only).
pub fn obj_text(verts: &[V3], tris: &[[u32; 3]]) -> String {
    let mut s = String::with_capacity(verts.len() * 40 + tris.len() * 24);
    for v in verts {
        s.push_str(&format!("v {:.6} {:.6} {:.6}\n", v.x, v.y, v.z));
    }
    for t in tris {
        s.push_str(&format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1));
    }
    s
}
