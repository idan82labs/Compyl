//! Voxel solid proxy for meshes that are open, self-overlapping or made of many shells
//! (most scans and many authored models), and the liquid-fill test for containers.
//!
//! **Grid.** Cubic voxels of edge `h` over the bounding box plus one padding layer;
//! `h = max(L/128, (V_box/2e6)^(1/3))` with `L` the largest extent, so at most ≈ 2 M voxels.
//!
//! **Surface.** A voxel is a surface voxel when a triangle overlaps its cube (exact
//! separating-axis test, Akenine-Möller 2001).
//!
//! **Solid.** Air is flood-filled (6-connected) from the padding through non-surface voxels
//! after a morphological closing of radius 2 voxels, so holes and seams up to about four
//! voxels wide (scan holes, open seams between modelled panels) are sealed; everything not
//! reached is solid. A larger hole lets air in, and that part counts only by its surface
//! voxels. Concavities narrower than the closing are filled too: the voxels made solid only
//! by the closing are added to the error bound.
//!
//! **Volume, centre of mass, inertia.** Interior voxels count fully, surface voxels half
//! (the surface passes through them). The volume error bound stated with every answer is
//! `±h³·(½·surface voxels + voxels filled only by the closing)`. COM and inertia use the same weights (uniform density) and
//! include each voxel's own inertia `m·h²/6`.
//!
//! **Liquid fill.** Water poured from above stays where it cannot drain: for each air voxel
//! the spill level is the lowest possible "highest point" over all air paths to the sides or
//! bottom of the grid (priority flood). An air voxel is filled when its spill level is above
//! its own layer. Capacity is therefore under-estimated by at most one layer
//! (`opening area × h`).

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::math::{M3, V3};

#[derive(Clone, Debug)]
pub struct Grid {
    pub lo: V3,
    pub h: f64,
    pub n: [usize; 3],
    /// 0 air, 1 surface, 2 interior (after [`Grid::fill`]).
    pub cell: Vec<u8>,
    /// Voxels made interior only by the closing in [`Grid::fill`].
    pub closed_only: usize,
}

/// Padding layers around the bounding box (≥ closing radius + 1).
pub const PAD: usize = 3;
/// Closing radius, voxels: gaps up to about `2·CLOSE` voxels wide are sealed.
pub const CLOSE: usize = 2;

pub const AIR: u8 = 0;
pub const SURFACE: u8 = 1;
pub const INTERIOR: u8 = 2;

/// Volume and moments of the voxel solid.
#[derive(Clone, Copy, Debug)]
pub struct SolidProps {
    pub volume: f64,
    /// `±` bound on `volume`, m³.
    pub volume_err: f64,
    pub com: V3,
    /// Inertia about `com` per unit density.
    pub inertia_unit: M3,
    pub surface_voxels: usize,
    pub interior_voxels: usize,
}

/// One liquid-holding region.
#[derive(Clone, Debug)]
pub struct Basin {
    /// Liquid volume, m³ (≤ true capacity by at most `area × h`).
    pub capacity: f64,
    /// Spill height (rim), metres in mesh coordinates.
    pub rim: f64,
    /// Lowest liquid height, metres.
    pub floor: f64,
    /// Footprint of the liquid surface: (min x, min y, max x, max y).
    pub opening: [f64; 4],
    pub opening_area: f64,
    /// Liquid centroid.
    pub centroid: V3,
}

fn sub(a: V3, b: V3) -> [f64; 3] {
    [a.x - b.x, a.y - b.y, a.z - b.z]
}

/// Exact triangle / axis-aligned box overlap (Akenine-Möller). Box centred at the origin
/// with half extent `e`; triangle already translated.
fn tri_box(v: [[f64; 3]; 3], e: f64) -> bool {
    let f = [
        [v[1][0] - v[0][0], v[1][1] - v[0][1], v[1][2] - v[0][2]],
        [v[2][0] - v[1][0], v[2][1] - v[1][1], v[2][2] - v[1][2]],
        [v[0][0] - v[2][0], v[0][1] - v[2][1], v[0][2] - v[2][2]],
    ];
    // 9 edge cross axes.
    for fi in &f {
        for a in 0..3 {
            // axis = unit_a × fi
            let mut ax = [0.0; 3];
            let (b, c) = ((a + 1) % 3, (a + 2) % 3);
            ax[b] = -fi[c];
            ax[c] = fi[b];
            let p: Vec<f64> = v
                .iter()
                .map(|q| q[0] * ax[0] + q[1] * ax[1] + q[2] * ax[2])
                .collect();
            let r = e * (ax[0].abs() + ax[1].abs() + ax[2].abs());
            let (mn, mx) = p
                .iter()
                .fold((f64::MAX, f64::MIN), |(a, b), &x| (a.min(x), b.max(x)));
            if mn > r || mx < -r {
                return false;
            }
        }
    }
    let (a, b, c) = (v[0], v[1], v[2]);
    for ((x, y), z) in a.iter().zip(&b).zip(&c) {
        if x.min(*y).min(*z) > e || x.max(*y).max(*z) < -e {
            return false;
        }
    }
    let n = [
        f[0][1] * f[1][2] - f[0][2] * f[1][1],
        f[0][2] * f[1][0] - f[0][0] * f[1][2],
        f[0][0] * f[1][1] - f[0][1] * f[1][0],
    ];
    let d = n[0] * v[0][0] + n[1] * v[0][1] + n[2] * v[0][2];
    let r = e * (n[0].abs() + n[1].abs() + n[2].abs());
    d.abs() <= r
}

impl Grid {
    /// Voxelises the surface of `tris` (vertex positions + index triples).
    pub fn surface(verts: &[V3], tris: &[[u32; 3]]) -> Option<Self> {
        let (lo, hi) = crate::world::aabb(verts)?;
        let ext = hi - lo;
        let l = ext.x.max(ext.y).max(ext.z);
        if l <= 0.0 {
            return None;
        }
        let vol = ext.x.max(l * 1e-3) * ext.y.max(l * 1e-3) * ext.z.max(l * 1e-3);
        let h = (l / 128.0).max((vol / 2.0e6).cbrt());
        Some(Self::surface_with(verts, tris, lo, hi, h))
    }

    /// Voxelises with a given voxel edge `h` over `lo..hi`.
    pub fn surface_with(verts: &[V3], tris: &[[u32; 3]], lo: V3, hi: V3, h: f64) -> Self {
        let ext = hi - lo;
        let pad = PAD as f64;
        let n = [
            (ext.x / h).ceil() as usize + 1 + 2 * PAD,
            (ext.y / h).ceil() as usize + 1 + 2 * PAD,
            (ext.z / h).ceil() as usize + 1 + 2 * PAD,
        ];
        let lo = lo - V3::splat(h * pad);
        let mut g = Grid {
            lo,
            h,
            n,
            cell: vec![AIR; n[0] * n[1] * n[2]],
            closed_only: 0,
        };
        let e = 0.5 * h * (1.0 + 1e-9);
        for t in tris {
            let p = [
                verts[t[0] as usize],
                verts[t[1] as usize],
                verts[t[2] as usize],
            ];
            let tlo = p[0].min(p[1]).min(p[2]);
            let thi = p[0].max(p[1]).max(p[2]);
            let i0 = g.index_of(tlo);
            let i1 = g.index_of(thi);
            for x in i0[0]..=i1[0] {
                for y in i0[1]..=i1[1] {
                    for z in i0[2]..=i1[2] {
                        let k = g.idx(x, y, z);
                        if g.cell[k] == SURFACE {
                            continue;
                        }
                        let c = g.center(x, y, z);
                        if tri_box([sub(p[0], c), sub(p[1], c), sub(p[2], c)], e) {
                            g.cell[k] = SURFACE;
                        }
                    }
                }
            }
        }
        g
    }

    pub fn idx(&self, x: usize, y: usize, z: usize) -> usize {
        (z * self.n[1] + y) * self.n[0] + x
    }

    pub fn coords(&self, k: usize) -> [usize; 3] {
        let x = k % self.n[0];
        let y = (k / self.n[0]) % self.n[1];
        let z = k / (self.n[0] * self.n[1]);
        [x, y, z]
    }

    pub fn center(&self, x: usize, y: usize, z: usize) -> V3 {
        self.lo + V3::new(x as f64 + 0.5, y as f64 + 0.5, z as f64 + 0.5) * self.h
    }

    fn index_of(&self, p: V3) -> [usize; 3] {
        let q = (p - self.lo) / self.h;
        [
            (q.x.floor().max(0.0) as usize).min(self.n[0] - 1),
            (q.y.floor().max(0.0) as usize).min(self.n[1] - 1),
            (q.z.floor().max(0.0) as usize).min(self.n[2] - 1),
        ]
    }

    fn neighbours(&self, k: usize) -> impl Iterator<Item = usize> + '_ {
        let [x, y, z] = self.coords(k);
        let n = self.n;
        let mut v = [usize::MAX; 6];
        if x > 0 {
            v[0] = k - 1;
        }
        if x + 1 < n[0] {
            v[1] = k + 1;
        }
        if y > 0 {
            v[2] = k - n[0];
        }
        if y + 1 < n[1] {
            v[3] = k + n[0];
        }
        if z > 0 {
            v[4] = k - n[0] * n[1];
        }
        if z + 1 < n[2] {
            v[5] = k + n[0] * n[1];
        }
        v.into_iter().filter(|&i| i != usize::MAX)
    }

    fn flood(&self, start: usize, pass: impl Fn(usize) -> bool) -> Vec<bool> {
        let mut seen = vec![false; self.cell.len()];
        let mut stack = vec![start];
        seen[start] = true;
        while let Some(k) = stack.pop() {
            for nb in self.neighbours(k).collect::<Vec<_>>() {
                if !seen[nb] && pass(nb) {
                    seen[nb] = true;
                    stack.push(nb);
                }
            }
        }
        seen
    }

    /// Marks air not reachable from the padding as interior, after a morphological closing
    /// of radius [`CLOSE`] (the surface is dilated, air is flooded from outside, and the
    /// outside air is grown back by the same radius through non-surface voxels). Returns the
    /// number of voxels made interior only by the closing (counted in the error bound).
    pub fn fill(&mut self) -> usize {
        let plain = self.flood(0, |k| self.cell[k] == AIR);
        // Dilate the surface by CLOSE (6-neighbour steps).
        let mut dil: Vec<bool> = self.cell.iter().map(|&c| c == SURFACE).collect();
        for _ in 0..CLOSE {
            let prev = dil.clone();
            for (k, &on) in prev.iter().enumerate() {
                if on {
                    for nb in self.neighbours(k).collect::<Vec<_>>() {
                        dil[nb] = true;
                    }
                }
            }
        }
        let mut outside = self.flood(0, |k| !dil[k]);
        for _ in 0..CLOSE {
            let prev = outside.clone();
            for (k, &on) in prev.iter().enumerate() {
                if on {
                    for nb in self.neighbours(k).collect::<Vec<_>>() {
                        if self.cell[nb] == AIR {
                            outside[nb] = true;
                        }
                    }
                }
            }
        }
        let mut closed_only = 0;
        for (k, c) in self.cell.iter_mut().enumerate() {
            if *c == AIR && !outside[k] {
                *c = INTERIOR;
                if plain[k] {
                    closed_only += 1;
                }
            }
        }
        self.closed_only = closed_only;
        closed_only
    }

    /// Volume and moments of the solid (call after [`Grid::fill`]).
    pub fn props(&self) -> SolidProps {
        let h3 = self.h.powi(3);
        let (mut w, mut s1) = (0.0, V3::ZERO);
        let (mut ns, mut ni) = (0, 0);
        for (k, &c) in self.cell.iter().enumerate() {
            let wk = match c {
                SURFACE => {
                    ns += 1;
                    0.5
                }
                INTERIOR => {
                    ni += 1;
                    1.0
                }
                _ => continue,
            };
            let [x, y, z] = self.coords(k);
            w += wk;
            s1 += self.center(x, y, z) * wk;
        }
        let com = if w > 0.0 { s1 / w } else { V3::ZERO };
        let (mut ixx, mut iyy, mut izz, mut ixy, mut ixz, mut iyz) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let self_i = self.h * self.h / 6.0;
        for (k, &c) in self.cell.iter().enumerate() {
            let wk = match c {
                SURFACE => 0.5,
                INTERIOR => 1.0,
                _ => continue,
            };
            let [x, y, z] = self.coords(k);
            let r = self.center(x, y, z) - com;
            ixx += wk * (r.y * r.y + r.z * r.z + self_i);
            iyy += wk * (r.x * r.x + r.z * r.z + self_i);
            izz += wk * (r.x * r.x + r.y * r.y + self_i);
            ixy -= wk * r.x * r.y;
            ixz -= wk * r.x * r.z;
            iyz -= wk * r.y * r.z;
        }
        let inertia_unit = M3::from_cols(
            V3::new(ixx, ixy, ixz) * h3,
            V3::new(ixy, iyy, iyz) * h3,
            V3::new(ixz, iyz, izz) * h3,
        );
        SolidProps {
            volume: w * h3,
            volume_err: (0.5 * ns as f64 + self.closed_only as f64) * h3,
            com,
            inertia_unit,
            surface_voxels: ns,
            interior_voxels: ni,
        }
    }

    /// Liquid-holding regions (call after [`Grid::fill`]). Regions shallower than
    /// `min_depth` or smaller than `min_volume` are dropped.
    pub fn basins(&self, min_depth: f64, min_volume: f64) -> Vec<Basin> {
        let n = self.n;
        let mut level = vec![u32::MAX; self.cell.len()];
        let mut heap = BinaryHeap::new();
        for z in 0..n[2] {
            for y in 0..n[1] {
                for x in 0..n[0] {
                    let side = x == 0 || y == 0 || x + 1 == n[0] || y + 1 == n[1] || z == 0;
                    let k = self.idx(x, y, z);
                    if side && self.cell[k] == AIR {
                        level[k] = z as u32;
                        heap.push(Reverse((z as u32, k)));
                    }
                }
            }
        }
        while let Some(Reverse((lv, k))) = heap.pop() {
            if lv > level[k] {
                continue;
            }
            for nb in self.neighbours(k).collect::<Vec<_>>() {
                if self.cell[nb] != AIR {
                    continue;
                }
                let z = self.coords(nb)[2] as u32;
                let l = lv.max(z);
                if l < level[nb] {
                    level[nb] = l;
                    heap.push(Reverse((l, nb)));
                }
            }
        }
        let wet: Vec<bool> = (0..self.cell.len())
            .map(|k| {
                self.cell[k] == AIR && level[k] != u32::MAX && level[k] > self.coords(k)[2] as u32
            })
            .collect();
        // Connected components of wet voxels.
        let mut seen = vec![false; wet.len()];
        let mut out = Vec::new();
        let h3 = self.h.powi(3);
        for start in 0..wet.len() {
            if !wet[start] || seen[start] {
                continue;
            }
            let mut comp = vec![start];
            seen[start] = true;
            let mut i = 0;
            while i < comp.len() {
                let k = comp[i];
                i += 1;
                for nb in self.neighbours(k).collect::<Vec<_>>() {
                    if wet[nb] && !seen[nb] {
                        seen[nb] = true;
                        comp.push(nb);
                    }
                }
            }
            let zs: Vec<usize> = comp.iter().map(|&k| self.coords(k)[2]).collect();
            let ztop = *zs.iter().max().unwrap_or(&0);
            let zbot = *zs.iter().min().unwrap_or(&0);
            let rim_layer = comp.iter().map(|&k| level[k]).max().unwrap_or(0) as f64;
            let vol = comp.len() as f64 * h3;
            let depth = (ztop - zbot + 1) as f64 * self.h;
            if depth < min_depth || vol < min_volume {
                continue;
            }
            let mut open = [f64::MAX, f64::MAX, f64::MIN, f64::MIN];
            let mut top_cells = 0usize;
            let mut cen = V3::ZERO;
            for &k in &comp {
                let [x, y, z] = self.coords(k);
                let c = self.center(x, y, z);
                cen += c;
                if z == ztop {
                    top_cells += 1;
                    open[0] = open[0].min(c.x - 0.5 * self.h);
                    open[1] = open[1].min(c.y - 0.5 * self.h);
                    open[2] = open[2].max(c.x + 0.5 * self.h);
                    open[3] = open[3].max(c.y + 0.5 * self.h);
                }
            }
            out.push(Basin {
                capacity: vol,
                rim: self.lo.z + rim_layer * self.h,
                floor: self.lo.z + zbot as f64 * self.h,
                opening: open,
                opening_area: top_cells as f64 * self.h * self.h,
                centroid: cen / comp.len() as f64,
            });
        }
        out.sort_by(|a, b| b.capacity.total_cmp(&a.capacity));
        out
    }

    /// Closed boundary mesh of the solid (quads between solid and air, split into
    /// triangles), outward wound. Used as watertight input for convex decomposition.
    pub fn boundary_mesh(&self) -> (Vec<V3>, Vec<[u32; 3]>) {
        let solid = |c: u8| c == SURFACE || c == INTERIOR;
        let mut verts = Vec::new();
        let mut tris = Vec::new();
        let n = self.n;
        let h = self.h;
        for z in 0..n[2] {
            for y in 0..n[1] {
                for x in 0..n[0] {
                    if !solid(self.cell[self.idx(x, y, z)]) {
                        continue;
                    }
                    let c = self.center(x, y, z);
                    let dirs: [(i64, i64, i64); 6] = [
                        (1, 0, 0),
                        (-1, 0, 0),
                        (0, 1, 0),
                        (0, -1, 0),
                        (0, 0, 1),
                        (0, 0, -1),
                    ];
                    for (dx, dy, dz) in dirs {
                        let (nx, ny, nz) = (x as i64 + dx, y as i64 + dy, z as i64 + dz);
                        let out_of = nx < 0
                            || ny < 0
                            || nz < 0
                            || nx >= n[0] as i64
                            || ny >= n[1] as i64
                            || nz >= n[2] as i64;
                        if !out_of
                            && solid(self.cell[self.idx(nx as usize, ny as usize, nz as usize)])
                        {
                            continue;
                        }
                        let nrm = V3::new(dx as f64, dy as f64, dz as f64);
                        // Two tangents forming a right-handed frame with the normal.
                        let t1 = if dx != 0 { V3::Y } else { V3::X };
                        let t2 = nrm.cross(t1);
                        let fc = c + nrm * (0.5 * h);
                        let b = verts.len() as u32;
                        let (a1, a2) = (t1 * (0.5 * h), t2 * (0.5 * h));
                        verts.push(fc - a1 - a2);
                        verts.push(fc + a1 - a2);
                        verts.push(fc + a1 + a2);
                        verts.push(fc - a1 + a2);
                        // (t1, t2, n) right-handed → counter-clockwise seen from outside.
                        tris.push([b, b + 1, b + 2]);
                        tris.push([b, b + 2, b + 3]);
                    }
                }
            }
        }
        (verts, tris)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::world::box_mesh_between;

    #[test]
    fn closed_box_volume_within_bound() {
        let m = box_mesh_between(V3::ZERO, V3::new(0.4, 0.3, 0.2));
        let mut g = Grid::surface(&m.verts, &m.tris).expect("grid");
        g.fill();
        let p = g.props();
        assert!((p.volume - 0.024).abs() <= p.volume_err + 1e-12, "{p:?}");
        assert!((p.com - V3::new(0.2, 0.15, 0.1)).length() < g.h);
    }

    #[test]
    fn open_box_holds_water() {
        // A 10 cm cube cup: bottom and four walls, 5 mm thick, open top.
        let t = 0.005;
        let parts = [
            box_mesh_between(V3::ZERO, V3::new(0.1, 0.1, t)),
            box_mesh_between(V3::ZERO, V3::new(t, 0.1, 0.1)),
            box_mesh_between(V3::new(0.1 - t, 0.0, 0.0), V3::new(0.1, 0.1, 0.1)),
            box_mesh_between(V3::ZERO, V3::new(0.1, t, 0.1)),
            box_mesh_between(V3::new(0.0, 0.1 - t, 0.0), V3::new(0.1, 0.1, 0.1)),
        ];
        let m = crate::world::merge_meshes(&parts);
        let mut g = Grid::surface(&m.verts, &m.tris).expect("grid");
        g.fill();
        let b = g.basins(0.01, 1e-6);
        assert_eq!(b.len(), 1);
        let inner = (0.1 - 2.0 * t) * (0.1 - 2.0 * t) * (0.1 - t);
        let cap = b[0].capacity;
        // Under-estimate by at most a layer of opening plus a surface-voxel ring.
        assert!(
            cap <= inner * 1.01 && cap >= inner * 0.80,
            "cap {cap} inner {inner}"
        );
    }
}
