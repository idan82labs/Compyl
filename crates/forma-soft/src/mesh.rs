//! Rest-state geometry builders: cloth grids and discs, rope polylines, tetrahedral blocks,
//! and the topology the constraints need (edges, bending stencils).
//!
//! Builders work in f64; the model converts to the solver scalar.

use std::collections::BTreeMap;

/// A triangulated cloth panel. `uv` are rest material coordinates in metres (u = warp,
/// v = weft); `pos` is the initial placement in the world.
#[derive(Clone, Debug, Default)]
pub struct ClothMesh {
    pub pos: Vec<[f64; 3]>,
    pub uv: Vec<[f64; 2]>,
    pub tris: Vec<[u32; 3]>,
    /// Per-triangle rest (pattern) coordinates, when a triangle's rest shape cannot come from
    /// per-vertex `uv` (a closed tube whose seam is welded). Global solve only: the XPBD
    /// hinges need per-vertex `uv` and are not built for such meshes.
    pub tri_uv: Option<Vec<[[f64; 2]; 3]>>,
}

/// Placement of a flat panel: world position of uv (0,0) and the world directions of u and v.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub origin: [f64; 3],
    pub u: [f64; 3],
    pub v: [f64; 3],
}

impl Frame {
    /// Horizontal panel (normal +Z) with its uv origin at `origin`.
    pub fn horizontal(origin: [f64; 3]) -> Frame {
        Frame {
            origin,
            u: [1.0, 0.0, 0.0],
            v: [0.0, 1.0, 0.0],
        }
    }
    /// Vertical panel in the XZ plane hanging down from `origin`: u = +X, v = −Z.
    pub fn vertical(origin: [f64; 3]) -> Frame {
        Frame {
            origin,
            u: [1.0, 0.0, 0.0],
            v: [0.0, 0.0, -1.0],
        }
    }
    pub fn place(&self, u: f64, v: f64) -> [f64; 3] {
        [
            self.origin[0] + u * self.u[0] + v * self.v[0],
            self.origin[1] + u * self.u[1] + v * self.v[1],
            self.origin[2] + u * self.u[2] + v * self.v[2],
        ]
    }
}

impl ClothMesh {
    /// Rectangular grid of `nu × nv` vertices spanning `size_u × size_v` metres. Cell diagonals
    /// alternate in a checkerboard so the mesh has no preferred shear direction.
    pub fn grid(size_u: f64, size_v: f64, nu: usize, nv: usize, frame: Frame) -> ClothMesh {
        assert!(nu >= 2 && nv >= 2, "grid needs at least 2×2 vertices");
        let mut m = ClothMesh::default();
        for j in 0..nv {
            for i in 0..nu {
                let u = size_u * i as f64 / (nu - 1) as f64;
                let v = size_v * j as f64 / (nv - 1) as f64;
                m.uv.push([u, v]);
                m.pos.push(frame.place(u, v));
            }
        }
        let id = |i: usize, j: usize| (j * nu + i) as u32;
        for j in 0..nv - 1 {
            for i in 0..nu - 1 {
                let (a, b, c, d) = (id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1));
                if (i + j) % 2 == 0 {
                    m.tris.push([a, b, c]);
                    m.tris.push([a, c, d]);
                } else {
                    m.tris.push([a, b, d]);
                    m.tris.push([b, c, d]);
                }
            }
        }
        m
    }

    /// Circular disc of radius `r` from concentric rings (Cusick specimen). `rings` rings; ring
    /// k has 6k vertices, so triangles are near-equilateral and the mesh has no grid direction.
    pub fn disc(r: f64, rings: usize, frame: Frame) -> ClothMesh {
        let mut m = ClothMesh::default();
        m.uv.push([0.0, 0.0]);
        let mut ring_start = vec![0usize];
        for k in 1..=rings {
            ring_start.push(m.uv.len());
            let n = 6 * k;
            let rr = r * k as f64 / rings as f64;
            for s in 0..n {
                let a = std::f64::consts::TAU * s as f64 / n as f64;
                m.uv.push([rr * a.cos(), rr * a.sin()]);
            }
        }
        for uv in &m.uv {
            m.pos.push(frame.place(uv[0], uv[1]));
        }
        // ring 1 fan
        for s in 0..6 {
            m.tris.push([0, (1 + s) as u32, (1 + (s + 1) % 6) as u32]);
        }
        for k in 1..rings {
            let (a0, na) = (ring_start[k], 6 * k);
            let (b0, nb) = (ring_start[k + 1], 6 * (k + 1));
            // walk both rings by angle, emitting triangles (standard ring stitching)
            let (mut ia, mut ib) = (0usize, 0usize);
            while ia < na || ib < nb {
                let ta = (ia as f64 + 0.5) / na as f64;
                let tb = (ib as f64 + 0.5) / nb as f64;
                let pa = (a0 + ia % na) as u32;
                let pb = (b0 + ib % nb) as u32;
                if ib < nb && (ia >= na || tb <= ta) {
                    let pb1 = (b0 + (ib + 1) % nb) as u32;
                    m.tris.push([pa, pb, pb1]);
                    ib += 1;
                } else {
                    let pa1 = (a0 + (ia + 1) % na) as u32;
                    m.tris.push([pa, pb, pa1]);
                    ia += 1;
                }
            }
        }
        // orient all triangles counter-clockwise in uv
        for t in &mut m.tris {
            let (a, b, c) = (
                m.uv[t[0] as usize],
                m.uv[t[1] as usize],
                m.uv[t[2] as usize],
            );
            let cr = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            if cr < 0.0 {
                t.swap(1, 2);
            }
        }
        m
    }

    pub fn translate(mut self, d: [f64; 3]) -> ClothMesh {
        for p in &mut self.pos {
            for k in 0..3 {
                p[k] += d[k];
            }
        }
        self
    }

    /// Total rest area.
    pub fn area(&self) -> f64 {
        self.tris.iter().map(|t| uv_area(&self.uv, t)).sum()
    }

    /// Indices of vertices whose rest coordinates satisfy `f`.
    pub fn select(&self, f: impl Fn([f64; 2]) -> bool) -> Vec<u32> {
        (0..self.uv.len() as u32)
            .filter(|&i| f(self.uv[i as usize]))
            .collect()
    }
}

pub(crate) fn uv_area(uv: &[[f64; 2]], t: &[u32; 3]) -> f64 {
    let (a, b, c) = (uv[t[0] as usize], uv[t[1] as usize], uv[t[2] as usize]);
    0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs()
}

/// Interior edge with its two opposite vertices: the stencil of one bending element.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HingeStencil {
    /// x0, x1: the shared edge; x2, x3: the opposite vertices.
    pub v: [u32; 4],
}

/// Unique undirected edges (sorted pairs) and interior hinges, in a deterministic order.
pub fn edges_and_hinges(tris: &[[u32; 3]]) -> (Vec<[u32; 2]>, Vec<HingeStencil>) {
    let mut map: BTreeMap<(u32, u32), Vec<u32>> = BTreeMap::new();
    for t in tris {
        for k in 0..3 {
            let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
            let key = (a.min(b), a.max(b));
            map.entry(key).or_default().push(c);
        }
    }
    let mut edges = Vec::with_capacity(map.len());
    let mut hinges = Vec::new();
    for ((a, b), opp) in map {
        edges.push([a, b]);
        if opp.len() == 2 {
            hinges.push(HingeStencil {
                v: [a, b, opp[0], opp[1]],
            });
        }
    }
    (edges, hinges)
}

/// Rope rest polyline: `n + 1` points from `a` to `b`, evenly spaced.
pub fn rope_line(a: [f64; 3], b: [f64; 3], n: usize) -> Vec<[f64; 3]> {
    (0..=n)
        .map(|i| {
            let t = i as f64 / n as f64;
            [
                a[0] + (b[0] - a[0]) * t,
                a[1] + (b[1] - a[1]) * t,
                a[2] + (b[2] - a[2]) * t,
            ]
        })
        .collect()
}

/// A tetrahedral block.
#[derive(Clone, Debug, Default)]
pub struct TetMesh {
    pub pos: Vec<[f64; 3]>,
    pub tets: Vec<[u32; 4]>,
    /// Boundary triangles (outward), for rendering and collision.
    pub surface: Vec<[u32; 3]>,
}

impl TetMesh {
    /// Axis-aligned box of `n = [nx, ny, nz]` cells, each split into 6 tetrahedra sharing the
    /// main diagonal (a conforming Kuhn subdivision).
    pub fn block(min: [f64; 3], size: [f64; 3], n: [usize; 3]) -> TetMesh {
        let mut m = TetMesh::default();
        let (nx, ny, nz) = (n[0], n[1], n[2]);
        let id = |i: usize, j: usize, k: usize| (k * (ny + 1) * (nx + 1) + j * (nx + 1) + i) as u32;
        for k in 0..=nz {
            for j in 0..=ny {
                for i in 0..=nx {
                    m.pos.push([
                        min[0] + size[0] * i as f64 / nx as f64,
                        min[1] + size[1] * j as f64 / ny as f64,
                        min[2] + size[2] * k as f64 / nz as f64,
                    ]);
                }
            }
        }
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let c = |a: usize, b: usize, d: usize| id(i + a, j + b, k + d);
                    let v0 = c(0, 0, 0);
                    let v7 = c(1, 1, 1);
                    // Kuhn: 6 paths from v0 to v7 through the cube's edges
                    let paths = [
                        [c(1, 0, 0), c(1, 1, 0)],
                        [c(1, 0, 0), c(1, 0, 1)],
                        [c(0, 1, 0), c(1, 1, 0)],
                        [c(0, 1, 0), c(0, 1, 1)],
                        [c(0, 0, 1), c(1, 0, 1)],
                        [c(0, 0, 1), c(0, 1, 1)],
                    ];
                    for p in paths {
                        let mut t = [v0, p[0], p[1], v7];
                        if signed_vol(&m.pos, &t) < 0.0 {
                            t.swap(2, 3);
                        }
                        m.tets.push(t);
                    }
                }
            }
        }
        m.surface = boundary_faces(&m.pos, &m.tets);
        m
    }
}

pub(crate) fn signed_vol(p: &[[f64; 3]], t: &[u32; 4]) -> f64 {
    let a = p[t[0] as usize];
    let d = |q: [f64; 3]| [q[0] - a[0], q[1] - a[1], q[2] - a[2]];
    let (b, c, e) = (
        d(p[t[1] as usize]),
        d(p[t[2] as usize]),
        d(p[t[3] as usize]),
    );
    (b[0] * (c[1] * e[2] - c[2] * e[1]) - b[1] * (c[0] * e[2] - c[2] * e[0])
        + b[2] * (c[0] * e[1] - c[1] * e[0]))
        / 6.0
}

/// Faces that belong to exactly one tetrahedron, oriented outward.
fn boundary_faces(p: &[[f64; 3]], tets: &[[u32; 4]]) -> Vec<[u32; 3]> {
    let mut map: BTreeMap<[u32; 3], ([u32; 3], u32)> = BTreeMap::new();
    for t in tets {
        for f in 0..4 {
            let opp = t[f];
            let mut face = [t[(f + 1) % 4], t[(f + 2) % 4], t[(f + 3) % 4]];
            // orient so that the opposite vertex is behind the face
            let tt = [face[0], face[1], face[2], opp];
            if signed_vol(p, &tt) > 0.0 {
                face.swap(1, 2);
            }
            let mut key = face;
            key.sort_unstable();
            let e = map.entry(key).or_insert((face, 0));
            e.1 += 1;
        }
    }
    map.into_values()
        .filter(|(_, n)| *n == 1)
        .map(|(f, _)| f)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_counts() {
        let m = ClothMesh::grid(1.0, 1.0, 4, 3, Frame::horizontal([0.0; 3]));
        assert_eq!(m.pos.len(), 12);
        assert_eq!(m.tris.len(), 2 * 3 * 2);
        assert!((m.area() - 1.0).abs() < 1e-12);
        let (e, h) = edges_and_hinges(&m.tris);
        // V - E + F = 1 for a disc
        assert_eq!(12 - e.len() as i64 + m.tris.len() as i64, 1);
        assert!(!h.is_empty());
    }

    #[test]
    fn disc_is_a_disc() {
        let m = ClothMesh::disc(0.15, 10, Frame::horizontal([0.0; 3]));
        let (e, _) = edges_and_hinges(&m.tris);
        let chi = m.pos.len() as i64 - e.len() as i64 + m.tris.len() as i64;
        assert_eq!(chi, 1);
        let exact = std::f64::consts::PI * 0.15 * 0.15;
        assert!((m.area() - exact).abs() / exact < 0.02);
    }

    #[test]
    fn block_volume() {
        let m = TetMesh::block([0.0; 3], [1.0, 2.0, 0.5], [2, 3, 2]);
        let v: f64 = m.tets.iter().map(|t| signed_vol(&m.pos, t)).sum();
        assert!((v - 1.0).abs() < 1e-12);
        assert!(m.tets.iter().all(|t| signed_vol(&m.pos, t) > 0.0));
        // closed surface: Euler characteristic 2
        let (e, _) = edges_and_hinges(&m.surface);
        let chi = m.pos.len() as i64 - e.len() as i64 + m.surface.len() as i64;
        // interior vertices are not on the surface; count surface vertices only
        let mut used: Vec<u32> = m.surface.iter().flatten().copied().collect();
        used.sort_unstable();
        used.dedup();
        let chi_s = used.len() as i64 - e.len() as i64 + m.surface.len() as i64;
        assert_eq!(chi_s, 2, "chi with interior vertices = {chi}");
    }
}
