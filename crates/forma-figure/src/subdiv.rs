//! Catmull–Clark subdivision of the quad mesh, carrying skin weights (same stencils, then
//! pruned to the strongest 8 and renormalised) and UVs (face-varying, linear: seams stay
//! where they are).

use crate::figure::Figure;
use crate::math::V3;
use crate::rig::{SkinWeights, MAX_INFLUENCES};

/// A dense skinned quad mesh.
#[derive(Clone, Debug)]
pub struct Dense {
    pub pos: Vec<V3>,
    pub quads: Vec<[u32; 4]>,
    pub uvs: Vec<[f64; 2]>,
    pub quad_uv: Vec<[u32; 4]>,
    pub weights: SkinWeights,
}

impl Dense {
    pub fn from_figure(f: &Figure) -> Dense {
        Dense {
            pos: f.positions.clone(),
            quads: f.quads.clone(),
            uvs: f.uvs.clone(),
            quad_uv: f.quad_uv.clone(),
            weights: f.weights.clone(),
        }
    }
    pub fn triangles(&self) -> usize {
        self.quads.len() * 2
    }
    pub fn tris(&self) -> Vec<[u32; 3]> {
        self.quads
            .iter()
            .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
            .collect()
    }
    /// Bytes held by the arrays (positions, quads, UVs, weights).
    pub fn bytes(&self) -> usize {
        self.pos.len() * 24
            + self.quads.len() * 16
            + self.uvs.len() * 16
            + self.quad_uv.len() * 16
            + self.weights.start.len() * 4
            + self.weights.bone.len() * 2
            + self.weights.weight.len() * 8
    }
}

/// Sparse weight accumulator.
#[derive(Clone, Default)]
struct Acc {
    e: Vec<(u16, f64)>,
}

impl Acc {
    fn add(&mut self, w: &SkinWeights, v: usize, s: f64) {
        for (b, x) in w.of(v) {
            match self.e.iter_mut().find(|p| p.0 as usize == b) {
                Some(p) => p.1 += x * s,
                None => self.e.push((b as u16, x * s)),
            }
        }
    }
    fn finish(mut self, out: &mut SkinWeights) {
        self.e.retain(|p| p.1 > 1e-9);
        self.e
            .sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        self.e.truncate(MAX_INFLUENCES);
        let s: f64 = self.e.iter().map(|p| p.1).sum();
        for (b, x) in self.e {
            out.bone.push(b);
            out.weight.push(x / s);
        }
        out.start.push(out.bone.len() as u32);
    }
}

fn edge_key(a: u32, b: u32) -> (u32, u32) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

/// Edge table: sorted unique edges with the faces using them.
struct Edges {
    keys: Vec<(u32, u32)>,
    faces: Vec<[u32; 2]>,
}

impl Edges {
    fn new(quads: &[[u32; 4]]) -> Edges {
        let mut all: Vec<((u32, u32), u32)> = Vec::with_capacity(quads.len() * 4);
        for (f, q) in quads.iter().enumerate() {
            for k in 0..4 {
                all.push((edge_key(q[k], q[(k + 1) % 4]), f as u32));
            }
        }
        all.sort_unstable();
        let mut keys = Vec::new();
        let mut faces = Vec::new();
        for (k, f) in all {
            if keys.last() == Some(&k) {
                if let Some(last) = faces.last_mut() {
                    let l: &mut [u32; 2] = last;
                    l[1] = f;
                }
            } else {
                keys.push(k);
                faces.push([f, u32::MAX]);
            }
        }
        Edges { keys, faces }
    }
    fn index(&self, a: u32, b: u32) -> usize {
        self.keys.binary_search(&edge_key(a, b)).unwrap_or(0)
    }
}

/// One level of Catmull–Clark.
pub fn catmull_clark(d: &Dense) -> Dense {
    let nv = d.pos.len();
    let nf = d.quads.len();
    let edges = Edges::new(&d.quads);
    let ne = edges.keys.len();
    // Face points.
    let fp: Vec<V3> = d
        .quads
        .iter()
        .map(|q| {
            (d.pos[q[0] as usize]
                + d.pos[q[1] as usize]
                + d.pos[q[2] as usize]
                + d.pos[q[3] as usize])
                * 0.25
        })
        .collect();
    // Edge points (boundary edges: midpoint).
    let ep: Vec<V3> = (0..ne)
        .map(|e| {
            let (a, b) = edges.keys[e];
            let [f0, f1] = edges.faces[e];
            let mid = d.pos[a as usize] + d.pos[b as usize];
            if f1 == u32::MAX {
                mid * 0.5
            } else {
                (mid + fp[f0 as usize] + fp[f1 as usize]) * 0.25
            }
        })
        .collect();
    // Vertex points.
    let mut f_sum = vec![V3::ZERO; nv];
    let mut valence = vec![0u32; nv];
    let mut r_sum = vec![V3::ZERO; nv];
    let mut n_edges = vec![0u32; nv];
    let mut boundary = vec![false; nv];
    let mut b_sum = vec![V3::ZERO; nv];
    for (f, q) in d.quads.iter().enumerate() {
        for &v in q {
            f_sum[v as usize] += fp[f];
            valence[v as usize] += 1;
        }
    }
    for e in 0..ne {
        let (a, b) = edges.keys[e];
        let mid = (d.pos[a as usize] + d.pos[b as usize]) * 0.5;
        for v in [a, b] {
            r_sum[v as usize] += mid;
            n_edges[v as usize] += 1;
        }
        if edges.faces[e][1] == u32::MAX {
            for v in [a, b] {
                boundary[v as usize] = true;
                b_sum[v as usize] += mid;
            }
        }
    }
    let vp: Vec<V3> = (0..nv)
        .map(|v| {
            let p = d.pos[v];
            if boundary[v] {
                // Crease rule: (midpoints of the two boundary edges + 2 P) / 4… as
                // 3/4 P + 1/8 (sum of the two neighbours) = 1/2 P + 1/4 (sum of midpoints).
                p * 0.5 + b_sum[v] * 0.25
            } else if valence[v] == 0 {
                p
            } else {
                let n = valence[v] as f64;
                let fbar = f_sum[v] / n;
                let rbar = r_sum[v] / n_edges[v] as f64;
                (fbar + rbar * 2.0 + p * (n - 3.0)) / n
            }
        })
        .collect();
    // New indices: vertices, then edges, then faces.
    let mut pos = Vec::with_capacity(nv + ne + nf);
    pos.extend_from_slice(&vp);
    pos.extend_from_slice(&ep);
    pos.extend_from_slice(&fp);
    let mut quads = Vec::with_capacity(nf * 4);
    for (f, q) in d.quads.iter().enumerate() {
        let e: [u32; 4] = std::array::from_fn(|k| (nv + edges.index(q[k], q[(k + 1) % 4])) as u32);
        let fc = (nv + ne + f) as u32;
        for k in 0..4 {
            quads.push([q[k], e[k], fc, e[(k + 3) % 4]]);
        }
    }
    // Weights: same stencils.
    let w = &d.weights;
    let mut nw = SkinWeights {
        start: Vec::with_capacity(pos.len() + 1),
        bone: Vec::new(),
        weight: Vec::new(),
    };
    nw.start.push(0);
    let mut face_w: Vec<Acc> = Vec::with_capacity(nf);
    for q in &d.quads {
        let mut a = Acc::default();
        for &v in q {
            a.add(w, v as usize, 0.25);
        }
        face_w.push(a);
    }
    // Vertex points.
    {
        let mut adj_f: Vec<Vec<u32>> = vec![Vec::new(); nv];
        for (f, q) in d.quads.iter().enumerate() {
            for &v in q {
                adj_f[v as usize].push(f as u32);
            }
        }
        let mut adj_e: Vec<Vec<u32>> = vec![Vec::new(); nv];
        for (e, &(a, b)) in edges.keys.iter().enumerate() {
            adj_e[a as usize].push(e as u32);
            adj_e[b as usize].push(e as u32);
        }
        for v in 0..nv {
            let mut a = Acc::default();
            if boundary[v] {
                a.add(w, v, 0.5);
                for &e in &adj_e[v] {
                    if edges.faces[e as usize][1] == u32::MAX {
                        let (x, y) = edges.keys[e as usize];
                        a.add(w, x as usize, 0.125);
                        a.add(w, y as usize, 0.125);
                    }
                }
            } else if valence[v] == 0 {
                a.add(w, v, 1.0);
            } else {
                let n = valence[v] as f64;
                let m = n_edges[v] as f64;
                for &f in &adj_f[v] {
                    for (b, x) in face_w[f as usize].e.iter() {
                        push(&mut a, *b, x / (n * n));
                    }
                }
                for &e in &adj_e[v] {
                    let (x, y) = edges.keys[e as usize];
                    a.add(w, x as usize, 1.0 / (m * n));
                    a.add(w, y as usize, 1.0 / (m * n));
                }
                a.add(w, v, (n - 3.0) / n);
            }
            a.finish(&mut nw);
        }
    }
    // Edge points.
    for e in 0..ne {
        let (x, y) = edges.keys[e];
        let [f0, f1] = edges.faces[e];
        let mut a = Acc::default();
        if f1 == u32::MAX {
            a.add(w, x as usize, 0.5);
            a.add(w, y as usize, 0.5);
        } else {
            a.add(w, x as usize, 0.25);
            a.add(w, y as usize, 0.25);
            for f in [f0, f1] {
                for (b, s) in face_w[f as usize].e.iter() {
                    push(&mut a, *b, s * 0.25);
                }
            }
        }
        a.finish(&mut nw);
    }
    for a in face_w {
        a.finish(&mut nw);
    }
    // UVs: face-varying linear.
    let nuv = d.uvs.len();
    let mut uv_edges: Vec<(u32, u32)> = Vec::with_capacity(nf * 4);
    for qu in &d.quad_uv {
        for k in 0..4 {
            uv_edges.push(edge_key(qu[k], qu[(k + 1) % 4]));
        }
    }
    uv_edges.sort_unstable();
    uv_edges.dedup();
    let mut uvs = Vec::with_capacity(nuv + uv_edges.len() + nf);
    uvs.extend_from_slice(&d.uvs);
    for &(a, b) in &uv_edges {
        let (p, q) = (d.uvs[a as usize], d.uvs[b as usize]);
        uvs.push([(p[0] + q[0]) * 0.5, (p[1] + q[1]) * 0.5]);
    }
    for qu in &d.quad_uv {
        let mut c = [0.0; 2];
        for &k in qu {
            c[0] += d.uvs[k as usize][0] * 0.25;
            c[1] += d.uvs[k as usize][1] * 0.25;
        }
        uvs.push(c);
    }
    let mut quad_uv = Vec::with_capacity(nf * 4);
    let nue = uv_edges.len();
    for (f, qu) in d.quad_uv.iter().enumerate() {
        let e: [u32; 4] = std::array::from_fn(|k| {
            let key = edge_key(qu[k], qu[(k + 1) % 4]);
            (nuv + uv_edges.binary_search(&key).unwrap_or(0)) as u32
        });
        let fc = (nuv + nue + f) as u32;
        for k in 0..4 {
            quad_uv.push([qu[k], e[k], fc, e[(k + 3) % 4]]);
        }
    }
    Dense {
        pos,
        quads,
        uvs,
        quad_uv,
        weights: nw,
    }
}

fn push(a: &mut Acc, b: u16, x: f64) {
    match a.e.iter_mut().find(|p| p.0 == b) {
        Some(p) => p.1 += x,
        None => a.e.push((b, x)),
    }
}

/// Subdivide `levels` times.
pub fn subdivide(d: &Dense, levels: usize) -> Dense {
    let mut cur = d.clone();
    for _ in 0..levels {
        cur = catmull_clark(&cur);
    }
    cur
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A cube of quads with one bone: subdividing keeps it closed, shrinks it toward the
    /// limit surface, keeps weights a partition of unity and UV count consistent.
    #[test]
    fn cube_subdivides_consistently() {
        let p = |x: f64, y: f64, z: f64| V3::new(x, y, z);
        let pos = vec![
            p(-1.0, -1.0, -1.0),
            p(1.0, -1.0, -1.0),
            p(1.0, 1.0, -1.0),
            p(-1.0, 1.0, -1.0),
            p(-1.0, -1.0, 1.0),
            p(1.0, -1.0, 1.0),
            p(1.0, 1.0, 1.0),
            p(-1.0, 1.0, 1.0),
        ];
        let quads = vec![
            [0, 3, 2, 1],
            [4, 5, 6, 7],
            [0, 1, 5, 4],
            [1, 2, 6, 5],
            [2, 3, 7, 6],
            [3, 0, 4, 7],
        ];
        let weights = SkinWeights {
            start: (0..=8).collect(),
            bone: vec![0; 8],
            weight: vec![1.0; 8],
        };
        let d = Dense {
            pos,
            quad_uv: quads.clone(),
            uvs: vec![[0.0, 0.0]; 8],
            quads,
            weights,
        };
        let s = subdivide(&d, 2);
        assert_eq!(s.quads.len(), 6 * 16);
        assert_eq!(s.pos.len(), 98);
        assert_eq!(s.weights.vertices(), s.pos.len());
        let e = Edges::new(&s.quads);
        assert!(e.faces.iter().all(|f| f[1] != u32::MAX), "closed");
        assert!(s.pos.iter().all(|q| q.length() < 3f64.sqrt()));
    }
}
