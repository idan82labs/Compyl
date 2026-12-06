//! Clothes and proxies from the asset family's fitting data.
//!
//! - **Tights**: the base mesh's own `helper-tights` group (2,650 quads, morphed with the
//!   body by every target, weighted by the same skeleton), fitted by pushing any vertex that
//!   lies under the skin out to `GARMENT_GAP` above it along the skin normal.
//! - **Proxies** (`.mhclo`): each proxy vertex is a barycentric combination of three body
//!   vertices plus an offset scaled per axis by the body's local size — used here for the
//!   high-poly eyes.
//! - **Culling**: body quads fully covered by the garment are hidden (no z-fighting, less to
//!   render); **poke-through** measures how far hidden skin comes out through the garment at
//!   the standard poses.

use crate::assets::{self, Mhclo};
use crate::figure::{Figure, Prep};
use crate::math::V3;
use crate::rig::{self, SkinWeights};
use crate::skin;
use crate::{FigError, Result};

/// Skin base colour, display sRGB (a mid light skin tone; the asset family's skin textures
/// were not reachable, see R21 §2).
pub const SKIN_SRGB: [f64; 3] = [0.78, 0.57, 0.47];
/// Garment base colour, display sRGB.
pub const GARMENT_SRGB: [f64; 3] = [0.16, 0.20, 0.28];
/// Minimum garment clearance above the skin after fitting, metres.
pub const GARMENT_GAP: f64 = 0.003;

/// A skinned mesh attached to the figure's skeleton.
#[derive(Clone, Debug)]
pub struct Garment {
    pub name: String,
    pub pos: Vec<V3>,
    pub quads: Vec<[u32; 4]>,
    pub weights: SkinWeights,
}

impl Garment {
    pub fn tris(&self) -> Vec<[u32; 3]> {
        self.quads
            .iter()
            .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
            .collect()
    }
}

/// Uniform grid over points for nearest-point queries.
pub struct Grid {
    cell: f64,
    lo: V3,
    dims: [usize; 3],
    start: Vec<u32>,
    items: Vec<u32>,
}

impl Grid {
    pub fn new(pts: &[V3], cell: f64) -> Grid {
        let mut lo = V3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut hi = -lo;
        for p in pts {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        let dims = [
            ((hi.x - lo.x) / cell) as usize + 1,
            ((hi.y - lo.y) / cell) as usize + 1,
            ((hi.z - lo.z) / cell) as usize + 1,
        ];
        let n = dims[0] * dims[1] * dims[2];
        let key = |p: &V3| -> usize {
            let i = (((p.x - lo.x) / cell) as usize).min(dims[0] - 1);
            let j = (((p.y - lo.y) / cell) as usize).min(dims[1] - 1);
            let k = (((p.z - lo.z) / cell) as usize).min(dims[2] - 1);
            (i * dims[1] + j) * dims[2] + k
        };
        let mut count = vec![0u32; n + 1];
        for p in pts {
            count[key(p) + 1] += 1;
        }
        for c in 1..=n {
            count[c] += count[c - 1];
        }
        let mut fill = count.clone();
        let mut items = vec![0u32; pts.len()];
        for (i, p) in pts.iter().enumerate() {
            let k = key(p);
            items[fill[k] as usize] = i as u32;
            fill[k] += 1;
        }
        Grid {
            cell,
            lo,
            dims,
            start: count,
            items,
        }
    }

    /// Every point index within `rings` cells of `q`.
    fn around(&self, q: V3, rings: i64, out: &mut Vec<u32>) {
        out.clear();
        let c = |x: f64, lo: f64, d: usize| {
            (((x - lo) / self.cell).floor() as i64).clamp(0, d as i64 - 1)
        };
        let (ci, cj, ck) = (
            c(q.x, self.lo.x, self.dims[0]),
            c(q.y, self.lo.y, self.dims[1]),
            c(q.z, self.lo.z, self.dims[2]),
        );
        for i in (ci - rings).max(0)..=(ci + rings).min(self.dims[0] as i64 - 1) {
            for j in (cj - rings).max(0)..=(cj + rings).min(self.dims[1] as i64 - 1) {
                for k in (ck - rings).max(0)..=(ck + rings).min(self.dims[2] as i64 - 1) {
                    let cell =
                        ((i as usize) * self.dims[1] + j as usize) * self.dims[2] + k as usize;
                    out.extend_from_slice(
                        &self.items[self.start[cell] as usize..self.start[cell + 1] as usize],
                    );
                }
            }
        }
    }

    /// Nearest point index within `rings` cells.
    pub fn nearest(&self, pts: &[V3], q: V3, rings: i64) -> Option<u32> {
        let c = |x: f64, lo: f64, d: usize| {
            (((x - lo) / self.cell).floor() as i64).clamp(0, d as i64 - 1)
        };
        let (ci, cj, ck) = (
            c(q.x, self.lo.x, self.dims[0]),
            c(q.y, self.lo.y, self.dims[1]),
            c(q.z, self.lo.z, self.dims[2]),
        );
        let mut best: Option<(f64, u32)> = None;
        for i in (ci - rings).max(0)..=(ci + rings).min(self.dims[0] as i64 - 1) {
            for j in (cj - rings).max(0)..=(cj + rings).min(self.dims[1] as i64 - 1) {
                for k in (ck - rings).max(0)..=(ck + rings).min(self.dims[2] as i64 - 1) {
                    let cell =
                        ((i as usize) * self.dims[1] + j as usize) * self.dims[2] + k as usize;
                    for &it in &self.items[self.start[cell] as usize..self.start[cell + 1] as usize]
                    {
                        let d = (pts[it as usize] - q).length_sq();
                        if best.is_none_or(|b| d < b.0) {
                            best = Some((d, it));
                        }
                    }
                }
            }
        }
        best.map(|b| b.1)
    }
}

/// The fitted tights garment of a figure.
pub fn tights(prep: &Prep, f: &Figure) -> Result<Garment> {
    let faces = prep.assets.base.group_faces("helper-tights");
    if faces.is_empty() {
        return Err(FigError::Assets(
            "base mesh has no helper-tights group".into(),
        ));
    }
    let mut map = vec![u32::MAX; prep.assets.base.positions.len()];
    let mut ids: Vec<u32> = Vec::new();
    let mut quads = Vec::new();
    for &fi in &faces {
        let face = &prep.assets.base.faces[fi];
        let mut q = [0u32; 4];
        for (k, qk) in q.iter_mut().enumerate().take(face.n as usize) {
            let v = face.v[k] as usize;
            if map[v] == u32::MAX {
                map[v] = ids.len() as u32;
                ids.push(v as u32);
            }
            *qk = map[v];
        }
        quads.push(q);
    }
    let mut pos: Vec<V3> = ids.iter().map(|&i| f.base_positions[i as usize]).collect();
    // Fit: push garment points under the skin out to the gap.
    let body_n = skin::normals(&f.positions, &f.tris());
    let grid = Grid::new(&f.positions, 0.03);
    for p in &mut pos {
        if let Some(b) = grid.nearest(&f.positions, *p, 2) {
            let n = body_n[b as usize];
            let h = (*p - f.positions[b as usize]).dot(n);
            if h < GARMENT_GAP {
                *p += n * (GARMENT_GAP - h);
            }
        }
    }
    // Weights transferred from the nearest skin vertex, so cloth and skin deform alike.
    let mut weights = SkinWeights {
        start: vec![0],
        bone: Vec::new(),
        weight: Vec::new(),
    };
    for p in &pos {
        let b = grid.nearest(&f.positions, *p, 3).unwrap_or(0) as usize;
        for (bone, w) in f.weights.of(b) {
            weights.bone.push(bone as u16);
            weights.weight.push(w);
        }
        weights.start.push(weights.bone.len() as u32);
    }
    let _ = &prep.assets;
    Ok(Garment {
        name: "tights".into(),
        pos,
        quads,
        weights,
    })
}

/// Fit a `.mhclo` proxy to the figure: positions of the proxy vertices.
pub fn fit_proxy(f: &Figure, clo: &Mhclo) -> Vec<V3> {
    // Back to asset axes and units for the offsets and scales.
    let to_asset = |p: V3| V3::new(p.x, p.z, -p.y) * assets::ASSET_UNITS_PER_M;
    let base: Vec<V3> = f.base_positions.iter().map(|p| to_asset(*p)).collect();
    let scale: [f64; 3] = std::array::from_fn(|k| {
        let (a, b, r) = clo.scale[k];
        let d = base[a as usize] - base[b as usize];
        if r.abs() > 1e-12 {
            d[k].abs() / r
        } else {
            1.0
        }
    });
    clo.refs
        .iter()
        .map(|(v, w, o)| {
            let p = base[v[0] as usize] * w[0]
                + base[v[1] as usize] * w[1]
                + base[v[2] as usize] * w[2]
                + V3::new(o[0] * scale[0], o[1] * scale[1], o[2] * scale[2]);
            assets::conv(p.x, p.y, p.z)
        })
        .collect()
}

/// Skin weights of a proxy, blended from its reference body vertices.
pub fn proxy_weights(prep: &Prep, f: &Figure, clo: &Mhclo) -> SkinWeights {
    let refs: Vec<u32> = clo.refs.iter().flat_map(|(v, _, _)| *v).collect();
    let w0 = rig::skin_weights(&prep.assets, &f.skeleton, &refs);
    let mut out = SkinWeights {
        start: vec![0],
        bone: Vec::new(),
        weight: Vec::new(),
    };
    for (i, (_, w, _)) in clo.refs.iter().enumerate() {
        let mut acc: Vec<(u16, f64)> = Vec::new();
        for (k, wk) in w.iter().enumerate() {
            for (b, x) in w0.of(3 * i + k) {
                match acc.iter_mut().find(|p| p.0 as usize == b) {
                    Some(p) => p.1 += x * wk,
                    None => acc.push((b as u16, x * wk)),
                }
            }
        }
        acc.retain(|p| p.1 > 1e-9);
        acc.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        acc.truncate(rig::MAX_INFLUENCES);
        let s: f64 = acc.iter().map(|p| p.1).sum();
        for (b, x) in acc {
            out.bone.push(b);
            out.weight.push(x / s);
        }
        out.start.push(out.bone.len() as u32);
    }
    out
}

/// Load the high-poly eye proxy and fit it.
pub fn eyes(prep: &Prep, f: &Figure) -> Result<Garment> {
    let dir = prep.assets.root.join("eyes/high-poly");
    let read = |n: &str| {
        std::fs::read_to_string(dir.join(n)).map_err(|e| FigError::Assets(format!("{n}: {e}")))
    };
    let clo = assets::parse_mhclo(&read("high-poly.mhclo")?)?;
    let obj = assets::parse_obj(&read("high-poly.obj")?)?;
    if obj.positions.len() != clo.refs.len() {
        return Err(FigError::Assets(
            "eye proxy: vertex count differs from its fitting data".into(),
        ));
    }
    let pos = fit_proxy(f, &clo);
    let quads = obj
        .faces
        .iter()
        .map(|fc| {
            if fc.n == 4 {
                fc.v
            } else {
                [fc.v[0], fc.v[1], fc.v[2], fc.v[2]]
            }
        })
        .collect();
    Ok(Garment {
        name: "eyes".into(),
        pos,
        quads,
        weights: proxy_weights(prep, f, &clo),
    })
}

/// Body quads hidden under the garment: every corner's outward normal ray meets the garment
/// within `reach` metres.
pub fn covered(f: &Figure, g: &Garment, reach: f64) -> Vec<bool> {
    let n = skin::normals(&f.positions, &f.tris());
    let gt = g.tris();
    let grid = Grid::new(&g.pos, 0.03);
    let hit = |v: usize| -> bool {
        let p = f.positions[v];
        // Only garment triangles near the vertex can be hit within `reach`.
        let Some(near) = grid.nearest(&g.pos, p, 1) else {
            return false;
        };
        if (g.pos[near as usize] - p).length() > reach + 0.03 {
            return false;
        }
        gt.iter().any(|t| {
            let a = g.pos[t[0] as usize];
            if (a - p).length() > 0.08 {
                return false;
            }
            rig::ray_tri(p, n[v], a, g.pos[t[1] as usize], g.pos[t[2] as usize])
                .is_some_and(|d| d <= reach)
        })
    };
    let vert: Vec<bool> = (0..f.positions.len()).map(hit).collect();
    f.quads
        .iter()
        .map(|q| q.iter().all(|&v| vert[v as usize]))
        .collect()
}

/// Poke-through of hidden skin at a pose: a hidden body vertex is covered when the ray along
/// its (posed) outward normal meets the garment within 5 cm; it pokes through when instead
/// the inward ray meets the garment within 5 cm (depth = that distance). Returns (count,
/// deepest, metres). Body and garment are skinned with the same method (dual quaternion).
pub fn poke_through(f: &Figure, g: &Garment, hidden: &[bool], pose: &skin::Pose) -> (usize, f64) {
    let mats = skin::matrices(&f.skeleton, pose);
    let body = skin::dqs(&f.positions, &f.weights, &mats);
    let gar = skin::dqs(&g.pos, &g.weights, &mats);
    let bn = skin::normals(&body, &f.tris());
    let gt = g.tris();
    let cent: Vec<V3> = gt
        .iter()
        .map(|t| (gar[t[0] as usize] + gar[t[1] as usize] + gar[t[2] as usize]) / 3.0)
        .collect();
    let grid = Grid::new(&cent, 0.03);
    let mut hid_v = vec![false; body.len()];
    for (q, &h) in f.quads.iter().zip(hidden) {
        if h {
            for &v in q {
                hid_v[v as usize] = true;
            }
        }
    }
    let reach = 0.05;
    let mut near = Vec::new();
    let cast = |p: V3, d: V3, near: &[u32]| -> Option<f64> {
        near.iter()
            .filter_map(|&t| {
                let t = gt[t as usize];
                rig::ray_tri(
                    p,
                    d,
                    gar[t[0] as usize],
                    gar[t[1] as usize],
                    gar[t[2] as usize],
                )
            })
            .filter(|&x| x <= reach)
            .min_by(f64::total_cmp)
    };
    let mut count = 0usize;
    let mut worst = 0.0f64;
    for (v, p) in body.iter().enumerate() {
        if !hid_v[v] {
            continue;
        }
        grid.around(*p, 2, &mut near);
        if cast(*p, bn[v], &near).is_some() {
            continue;
        }
        if let Some(d) = cast(*p, -bn[v], &near) {
            count += 1;
            worst = worst.max(d);
        }
    }
    (count, worst)
}
