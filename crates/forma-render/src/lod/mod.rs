//! Level of detail for two-level scenes.
//!
//! * **Chains** ([`build_chain`]): per mesh, levels of ½, ¼, … the triangles by deterministic
//!   quadric-error simplification ([`simplify`]), each with its measured two-sided Hausdorff
//!   error `ε` (local units), its mean shading-normal deviation, and watertightness (open edges
//!   before/after).
//! * **Selection** ([`LodState::select`]): per instance, the coarsest level whose error
//!   projected from the camera is at most `pixel_error` pixels:
//!   `ε · s_max / (dist · pixel_angle) ≤ pixel_error`, where `s_max` is the largest scale of
//!   the instance transform and `dist` the distance from the camera to the nearest point of the
//!   instance's world bounds (0 inside → full detail); and, unless the instance projects to at
//!   most `small_px` pixels, whose largest shading-normal deviation is at most `normal_error`
//!   radians (facets that turn change reflections even when the surface moves < 1 px). One level per instance per frame is used
//!   by every ray, so primary and secondary rays see the same surface (no cross-level
//!   self-intersection), and nothing is coarsened for lying outside the view frustum.
//! * **Hysteresis**: an instance moves to a coarser level only when that level's projected
//!   error is below `(1 − hysteresis) · pixel_error`, and back to a finer one only when the
//!   current level's error exceeds `pixel_error`, so slow camera or part motion does not
//!   toggle levels frame to frame; the small-instance exemption from the normal criterion has
//!   the same band.
//! * **Exact geometry**: [`disable`] (or `pixel_error = 0`) selects level 0 everywhere.
//! * Emissive instances are never coarsened (their light table is built from level 0).
//!
//! Tessellation on demand for exact (parametric) surfaces is specified in [`tess`].

pub mod simplify;
pub mod tess;

use crate::accel::bvh::Aabb;
use crate::accel::tlas::TwoLevel;
use crate::accel::xform::Affine;
use crate::math::{v3, V3};
use crate::scene::instances::MeshData;
use crate::scene::pack::CamPack;
use crate::scene::Prepared;
use crate::RenderError;

pub use simplify::{deviation, hausdorff, simplify, Deviation, Simplified};

/// LOD settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LodOptions {
    /// Largest projected geometric error, pixels (0 = exact geometry).
    pub pixel_error: f32,
    /// Fraction below `pixel_error` a coarser level must reach before it is taken.
    pub hysteresis: f32,
    /// Stop a chain at this many triangles.
    pub min_triangles: usize,
    /// Meshes smaller than this get no chain.
    pub min_mesh_triangles: usize,
    /// At most this many levels below full detail.
    pub max_levels: usize,
    /// Largest mean shading-normal deviation (radians) of a level used on an instance that
    /// covers more than [`LodOptions::small_px`] pixels: geometry within the pixel budget can
    /// still reflect differently when its facets turn.
    pub normal_error: f32,
    /// Instances whose projected diameter is at most this many pixels ignore `normal_error`.
    pub small_px: f32,
}

impl Default for LodOptions {
    fn default() -> Self {
        LodOptions {
            pixel_error: 1.0,
            hysteresis: 0.25,
            min_triangles: 32,
            min_mesh_triangles: 256,
            max_levels: 8,
            // 1° (was 2°): measured on the machine against 1,024-spp references — mean ≤ 2°
            // saved 13.8 % of instanced triangles at 3.55 dB, ≤ 1° saves 7.7 % at 0.07 dB; bounding
            // the largest deviation instead (`Deviation::normal_max`) at 2° saves nothing.
            normal_error: 0.0175,
            small_px: 4.0,
        }
    }
}

/// One level of a chain.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Level {
    /// BLAS index.
    pub blas: u32,
    /// Measured two-sided Hausdorff distance to level 0 (local units).
    pub error: f32,
    /// Measured mean shading-normal deviation from level 0 (radians, the larger direction).
    pub normal_error: f32,
    pub triangles: usize,
    /// Open (boundary or non-manifold) edges of level 0 and of this level, after welding.
    pub open_edges: (usize, usize),
}

/// Per-scene LOD state.
#[derive(Clone, Debug, Default)]
pub struct LodState {
    pub opts: Option<LodOptions>,
    /// Chain per mesh (level 0 first).
    pub chains: Vec<Vec<Level>>,
    /// Level chosen last frame, per instance id.
    pub prev: Vec<u8>,
    /// Instances never coarsened (emissive).
    pub pinned: Vec<bool>,
    /// Instances per level after the last selection.
    pub histogram: Vec<usize>,
    pub chain_ms: f64,
}

/// Levels below full detail: mesh, measured deviation, open edges (input, output).
pub type Chain = Vec<(MeshData, Deviation, (usize, usize))>;

/// Build the chain of `m` (level 0 excluded): repeated halving until `min_triangles`, a
/// level that cannot be simplified further, or `max_levels`. Each level's error is measured
/// against `m` itself.
pub fn build_chain(m: &MeshData, opts: &LodOptions) -> Chain {
    let mut out = Vec::new();
    if m.tris.len() < opts.min_mesh_triangles {
        return out;
    }
    let mut cur = m.clone();
    for _ in 0..opts.max_levels {
        let target = cur.tris.len() / 2;
        if target < opts.min_triangles {
            break;
        }
        let Some(s) = simplify(&cur, target) else {
            break;
        };
        if s.mesh.tris.len() as f64 > 0.9 * cur.tris.len() as f64 {
            break; // constraints block further simplification
        }
        let (a, b) = (deviation(m, &s.mesh), deviation(&s.mesh, m));
        let dev = Deviation {
            distance: a.distance.max(b.distance),
            normal_mean: a.normal_mean.max(b.normal_mean),
            normal_max: a.normal_max.max(b.normal_max),
        };
        out.push((s.mesh.clone(), dev, s.open_edges));
        cur = s.mesh;
    }
    out
}

fn ms(t: std::time::Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

/// Build chains for every mesh of a two-level [`Prepared`] (in parallel), add their BLASes,
/// and select levels for the current camera.
pub fn enable(prep: &mut Prepared, opts: &LodOptions) -> Result<(), RenderError> {
    let Some(st) = prep.inst.as_deref_mut() else {
        return Err(RenderError::InvalidScene(
            "LOD needs a two-level scene".into(),
        ));
    };
    let t0 = std::time::Instant::now();
    let meshes = &st.meshes[..st.n_meshes];
    #[cfg(feature = "cpu")]
    let chains: Vec<Chain> = {
        use rayon::prelude::*;
        meshes.par_iter().map(|m| build_chain(m, opts)).collect()
    };
    #[cfg(not(feature = "cpu"))]
    let chains: Vec<Chain> = meshes.iter().map(|m| build_chain(m, opts)).collect();
    let mut lod = LodState {
        opts: Some(*opts),
        ..Default::default()
    };
    for (mi, chain) in chains.into_iter().enumerate() {
        let mut levels = vec![Level {
            blas: mi as u32,
            error: 0.0,
            normal_error: 0.0,
            triangles: st.two.blas[mi].tris.len(),
            open_edges: (0, 0),
        }];
        let blases: Vec<Result<crate::accel::tlas::Blas, RenderError>> = chain
            .iter()
            .map(|(m, _, _)| crate::scene::instances::build_blas(m))
            .collect();
        for ((m, err, open), b) in chain.into_iter().zip(blases) {
            let b = b?;
            st.two.blas.push(b);
            levels.push(Level {
                blas: st.two.blas.len() as u32 - 1,
                error: err.distance,
                normal_error: err.normal_mean,
                triangles: m.tris.len(),
                open_edges: open,
            });
        }
        lod.chains.push(levels);
    }
    lod.prev = vec![0; st.mesh_of.len()];
    lod.pinned = vec![false; st.mesh_of.len()];
    for e in &st.emissive {
        lod.pinned[e.id as usize] = true;
    }
    lod.chain_ms = ms(t0);
    lod.select(
        &mut st.blas_of,
        &st.mesh_of,
        &st.two,
        &prep.cam,
        prep.width,
        prep.height,
    );
    st.lod = Some(lod);
    st.blas_generation += 1;
    let (b, h) = (st.blas_of.clone(), st.hidden.clone());
    st.two.build_tlas(&b, &h);
    st.stats.blas_bytes = st.two.blas_bytes();
    prep.generation += 1;
    Ok(())
}

/// Exact geometry: every instance at level 0 (chains are kept).
pub fn disable(prep: &mut Prepared) {
    if let Some(st) = prep.inst.as_deref_mut() {
        if let Some(l) = st.lod.as_mut() {
            l.opts = None;
            l.prev.iter_mut().for_each(|p| *p = 0);
        }
        st.blas_of.clone_from(&st.mesh_of);
        let (b, h) = (st.blas_of.clone(), st.hidden.clone());
        st.two.build_tlas(&b, &h);
        prep.generation += 1;
    }
}

/// Distance from `o` to the box (0 inside).
fn dist_to_box(o: V3, b: &Aabb) -> f32 {
    let d = v3(
        (b.min.x - o.x).max(0.0).max(o.x - b.max.x),
        (b.min.y - o.y).max(0.0).max(o.y - b.max.y),
        (b.min.z - o.z).max(0.0).max(o.z - b.max.z),
    );
    d.len()
}

impl LodState {
    /// Choose a level per instance for camera `cam` (see the module docs).
    pub fn select(
        &mut self,
        blas_of: &mut [u32],
        mesh_of: &[u32],
        two: &TwoLevel,
        cam: &CamPack,
        _w: u32,
        _h: u32,
    ) {
        let Some(o) = self.opts else {
            blas_of.copy_from_slice(mesh_of);
            return;
        };
        // Radians per pixel at the image centre (orthographic: plane units per pixel).
        let px = cam.ppx.min(cam.ppy).max(1e-12);
        let ortho = cam.ortho != 0;
        let mut hist = vec![0usize; 1 + self.chains.iter().map(Vec::len).max().unwrap_or(1)];
        for id in 0..mesh_of.len() {
            let chain = &self.chains[mesh_of[id] as usize];
            if chain.len() == 1 || self.pinned[id] || o.pixel_error <= 0.0 {
                blas_of[id] = chain[0].blas;
                self.prev[id] = 0;
                hist[0] += 1;
                continue;
            }
            let f: &Affine = &two.fwd[id];
            let wb = f.bounds(&two.blas[chain[0].blas as usize].bounds);
            let (smax, _) = f.scale_range();
            let dist = if ortho { 1.0 } else { dist_to_box(cam.o, &wb) };
            let proj = |e: f32| {
                if dist <= 0.0 {
                    f32::INFINITY
                } else {
                    e * smax / (dist * px)
                }
            };
            let cur = (self.prev[id] as usize).min(chain.len() - 1);
            let diam = (wb.max - wb.min).len() / smax.max(1e-30);
            // Hysteresis on the small-instance exemption too: entering it needs
            // (1 − h)·small_px, staying in it (current level only allowed because the instance
            // is small) needs small_px.
            let was_small = chain[cur].normal_error > o.normal_error;
            let small_lim = if was_small {
                o.small_px
            } else {
                (1.0 - o.hysteresis) * o.small_px
            };
            let small = proj(diam) <= small_lim;
            // Coarsest level within the budget (with hysteresis for going coarser).
            let mut lv = 0;
            for (k, l) in chain.iter().enumerate() {
                let limit = if k > cur {
                    (1.0 - o.hysteresis) * o.pixel_error
                } else {
                    o.pixel_error
                };
                let nlim = if k > cur {
                    (1.0 - o.hysteresis) * o.normal_error
                } else {
                    o.normal_error
                };
                if proj(l.error) <= limit && (small || l.normal_error <= nlim) {
                    lv = k;
                } else {
                    break;
                }
            }
            blas_of[id] = chain[lv].blas;
            self.prev[id] = lv as u8;
            hist[lv] += 1;
        }
        self.histogram = hist;
    }
}

/// Colour per pixel by the LOD level of the instance hit by the pixel-centre ray (level 0
/// green → 1 yellow → 2 orange → 3 red → 4+ magenta; background black), shaded by the
/// render's albedo so the scene stays readable.
pub fn level_image(prep: &Prepared, out: &crate::RenderOutput) -> Vec<[f32; 3]> {
    let pal = [
        [0.1, 0.8, 0.2],
        [0.95, 0.9, 0.1],
        [1.0, 0.55, 0.05],
        [0.9, 0.1, 0.1],
        [0.8, 0.1, 0.8],
    ];
    let geo = prep.geo();
    let (w, h) = (prep.width, prep.height);
    let st = prep.inst.as_deref();
    let mut img = vec![[0f32; 3]; (w * h) as usize];
    for y in 0..h {
        for x in 0..w {
            let r =
                crate::scene::camera::camera_ray(&prep.cam, w, h, x as f32 + 0.5, y as f32 + 0.5);
            let hit = geo.trace(r.o, r.d, r.tmax, false);
            let i = (y * w + x) as usize;
            if hit.tri == crate::scene::pack::NONE {
                continue;
            }
            let lv = st.and_then(|s| {
                let rec = &s.two.insts[hit.inst as usize];
                let mesh = s.mesh_of[rec.id as usize] as usize;
                s.lod
                    .as_ref()
                    .and_then(|l| l.chains.get(mesh))
                    .and_then(|c| c.iter().position(|l| l.blas == rec.blas))
            });
            let c = pal[lv.unwrap_or(0).min(pal.len() - 1)];
            let a = out.albedo[i];
            let s = 0.35 + 0.65 * (0.2126 * a[0] + 0.7152 * a[1] + 0.0722 * a[2]).clamp(0.0, 1.0);
            img[i] = [c[0] * s, c[1] * s, c[2] * s];
        }
    }
    img
}
