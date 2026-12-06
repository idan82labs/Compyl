//! `FrameScene` → flat buffers: triangle soup, BVH, materials, lights and camera.

pub mod camera;
pub mod instances;
pub mod pack;

use std::time::Instant;

use forma_world::film::FrameScene;

use crate::accel::bvh::{Aabb, Bvh, Node};
use crate::math::{oct_encode, V3};
use crate::shading::lights::pack_lights;
use crate::RenderError;
use pack::{CamPack, LightRec, LightTri, MatRec, TriRec, NONE, SMOOTH_BIT};

/// World-space triangle soup gathered from every `FrameMesh`, in input order.
#[derive(Clone, Debug, Default)]
pub(crate) struct Soup {
    pub verts: Vec<V3>,
    /// Per-vertex shading normals; zero for vertices of flat-shaded meshes.
    pub normals: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    pub tri_mat: Vec<u32>,
    pub tri_obj: Vec<u32>,
    pub tri_smooth: Vec<bool>,
    /// `(topology_key, vertex count, triangle count)` per mesh.
    pub topo: Vec<(u64, usize, usize)>,
}

impl Soup {
    pub fn tri_bounds(&self) -> (Vec<Aabb>, Vec<V3>) {
        let mut b = Vec::with_capacity(self.tris.len());
        let mut c = Vec::with_capacity(self.tris.len());
        for t in &self.tris {
            let mut a = Aabb::EMPTY;
            for &i in t {
                a.grow(self.verts[i as usize]);
            }
            c.push((a.min + a.max) * 0.5);
            b.push(a);
        }
        (b, c)
    }
}

static NEXT_ID: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);

/// A scene packed for rendering: buffers shared by the CPU and GPU integrators, plus the BVH.
/// Create with [`crate::Renderer::prepare`]; advance frames with [`crate::Renderer::update`].
pub struct Prepared {
    pub(crate) soup: Soup,
    pub(crate) bvh: Bvh,
    pub(crate) nodes: Vec<Node>,
    pub(crate) tris: Vec<TriRec>,
    pub(crate) mats: Vec<MatRec>,
    pub(crate) lights: Vec<LightRec>,
    pub(crate) ltris: Vec<LightTri>,
    pub(crate) env: V3,
    pub(crate) cam: CamPack,
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) frame: i32,
    /// Approximations made while packing (also copied into diagnostics).
    pub(crate) notes: Vec<String>,
    pub(crate) build_sah: f32,
    pub(crate) last_accel: AccelStats,
    /// Process-unique id; with `generation` it keys the GPU backend's uploaded copy.
    #[cfg_attr(
        not(feature = "gpu"),
        expect(dead_code, reason = "read by the GPU backend only")
    )]
    pub(crate) id: u64,
    /// Bumped whenever the packed buffers change (GPU re-upload trigger).
    pub(crate) generation: u64,
    /// Two-level scenes (instances): BLASes, TLAS and instance tables. `None` = flat.
    pub(crate) inst: Option<Box<instances::InstState>>,
    /// World position (`f64`) the packed coordinates are relative to
    /// ([`instances::render_origin`]); zero near the world origin.
    pub(crate) origin: [f64; 3],
}

/// How the acceleration structure was last produced.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AccelStats {
    /// `"build"`, `"refit"` or `"rebuild"` (refit quality fell too far, or topology changed).
    pub mode: &'static str,
    pub build_ms: f64,
    pub refit_ms: f64,
    pub pack_ms: f64,
    pub sah: f32,
}

impl Prepared {
    /// World position the packed coordinates (and `geo()` rays) are relative to.
    pub fn origin(&self) -> [f64; 3] {
        self.origin
    }

    /// Triangles in the packed scene (instanced triangles for two-level scenes).
    pub fn triangle_count(&self) -> usize {
        self.inst
            .as_ref()
            .map_or(self.tris.len(), |s| s.two.instanced_triangles() as usize)
    }
    /// Two-level state (`None` for flat scenes).
    pub fn instancing(&self) -> Option<&instances::InstState> {
        self.inst.as_deref()
    }
    /// Image size from the scene camera.
    pub fn resolution(&self) -> [u32; 2] {
        [self.width, self.height]
    }
    /// Approximations made while packing this scene.
    pub fn notes(&self) -> &[String] {
        &self.notes
    }
    /// Statistics of the last BVH build or refit.
    pub fn accel_stats(&self) -> AccelStats {
        self.last_accel
    }
    /// The BVH nodes (GPU layout) — exposed for tests and tools.
    pub fn bvh_nodes(&self) -> &[Node] {
        &self.nodes
    }
    /// Leaf order of the BVH: original triangle index per packed slot.
    pub fn bvh_prim_order(&self) -> &[u32] {
        &self.bvh.prim_idx
    }
    /// Packed geometry (BVH nodes + BVH-ordered triangles) for direct ray queries by tests
    /// and tools.
    pub fn geo(&self) -> crate::accel::trace::Geo<'_> {
        crate::accel::trace::Geo {
            nodes: &self.nodes,
            tris: &self.tris,
            two: self.inst.as_ref().map(|s| &s.two),
        }
    }
}

/// Refits whose SAH cost exceeds the build cost by this factor trigger a rebuild.
const REFIT_SAH_LIMIT: f32 = 1.6;

fn gather(scene: &FrameScene, notes: &mut Vec<String>) -> Result<(Soup, Vec<MatRec>), RenderError> {
    let mut mats: Vec<MatRec> = scene
        .materials
        .iter()
        .map(|m| {
            let base = V3::from_arr(m.base_color).clamp01();
            MatRec {
                base,
                metallic: m.metallic.clamp(0.0, 1.0),
                emission: V3::from_arr(m.emission).max(V3::ZERO),
                roughness: m.roughness.clamp(0.0, 1.0),
            }
        })
        .collect();
    let mut grey: Option<u32> = None;
    let mut soup = Soup::default();
    for mesh in &scene.meshes {
        let base = soup.verts.len() as u32;
        let nv = mesh.positions.len();
        for p in mesh.positions.iter() {
            let v = V3::from_arr(*p);
            if !v.is_finite() {
                return Err(RenderError::InvalidScene(format!(
                    "mesh '{}' has a non-finite vertex",
                    mesh.name
                )));
            }
            soup.verts.push(v);
        }
        let smooth = match &mesh.normals {
            Some(n) if n.len() == nv => {
                soup.normals.extend(n.iter().map(|a| V3::from_arr(*a)));
                true
            }
            Some(n) => {
                notes.push(format!(
                    "mesh '{}': {} normals for {} vertices; shaded flat",
                    mesh.name,
                    n.len(),
                    nv
                ));
                soup.normals.extend(std::iter::repeat_n(V3::ZERO, nv));
                false
            }
            None => {
                soup.normals.extend(std::iter::repeat_n(V3::ZERO, nv));
                false
            }
        };
        let nt = mesh.tris.len();
        let per_tri = mesh.tri_material.len() == nt;
        if !per_tri && mesh.tri_material.len() != 1 {
            notes.push(format!(
                "mesh '{}': {} material indices for {} triangles; using the first",
                mesh.name,
                mesh.tri_material.len(),
                nt
            ));
        }
        for (k, t) in mesh.tris.iter().enumerate() {
            if t.iter().any(|&i| i as usize >= nv) {
                return Err(RenderError::InvalidScene(format!(
                    "mesh '{}' triangle {k} indexes past its {nv} vertices",
                    mesh.name
                )));
            }
            soup.tris.push([t[0] + base, t[1] + base, t[2] + base]);
            let mut m = if per_tri {
                mesh.tri_material[k]
            } else {
                mesh.tri_material.first().copied().unwrap_or(u32::MAX)
            };
            if m as usize >= scene.materials.len() {
                m = *grey.get_or_insert_with(|| {
                    notes.push(format!(
                        "mesh '{}': material index out of range; default grey used",
                        mesh.name
                    ));
                    mats.push(MatRec {
                        base: V3::splat(0.8),
                        metallic: 0.0,
                        emission: V3::ZERO,
                        roughness: 0.5,
                    });
                    mats.len() as u32 - 1
                });
            }
            soup.tri_mat.push(m);
            soup.tri_obj.push(mesh.object_id);
            soup.tri_smooth.push(smooth);
        }
        soup.topo.push((mesh.topology_key, nv, nt));
    }
    if mats.is_empty() {
        mats.push(MatRec::default());
    }
    Ok((soup, mats))
}

/// Pack triangles in BVH order and build the emissive-triangle table in *original* order
/// (so light selection does not depend on the tree; refit and rebuild give identical images).
fn pack_tris(soup: &Soup, bvh: &Bvh, mats: &[MatRec]) -> (Vec<TriRec>, Vec<LightTri>) {
    let n = soup.tris.len();
    let mut slot_of = vec![0u32; n];
    for (k, &p) in bvh.prim_idx.iter().enumerate() {
        slot_of[p as usize] = k as u32;
    }
    let mut ltris = Vec::new();
    let mut light_of = vec![NONE; n];
    let mut total = 0.0f32;
    for p in 0..n {
        let m = &mats[soup.tri_mat[p] as usize];
        let le = m.emission.lum();
        if le <= 0.0 {
            continue;
        }
        let t = soup.tris[p];
        let (p0, p1, p2) = (
            soup.verts[t[0] as usize],
            soup.verts[t[1] as usize],
            soup.verts[t[2] as usize],
        );
        let area = 0.5 * (p1 - p0).cross(p2 - p0).len();
        let w = area * le;
        if w > 0.0 {
            total += w;
            light_of[p] = ltris.len() as u32;
            ltris.push(LightTri {
                tri: slot_of[p],
                cdf: total,
                pdf_sel: w,
                area,
            });
        }
    }
    for l in &mut ltris {
        l.cdf /= total;
        l.pdf_sel /= total;
    }
    let tris = bvh
        .prim_idx
        .iter()
        .map(|&p| {
            let p = p as usize;
            let t = soup.tris[p];
            let (p0, p1, p2) = (
                soup.verts[t[0] as usize],
                soup.verts[t[1] as usize],
                soup.verts[t[2] as usize],
            );
            let smooth = soup.tri_smooth[p];
            let nrm = if smooth {
                [
                    oct_encode(soup.normals[t[0] as usize].norm()),
                    oct_encode(soup.normals[t[1] as usize].norm()),
                    oct_encode(soup.normals[t[2] as usize].norm()),
                ]
            } else {
                [0; 3]
            };
            TriRec {
                v0: p0,
                mat: soup.tri_mat[p],
                e1: p1 - p0,
                obj: soup.tri_obj[p],
                e2: p2 - p0,
                light: light_of[p],
                n: nrm,
                flags: (p as u32 & !SMOOTH_BIT) | if smooth { SMOOTH_BIT } else { 0 },
            }
        })
        .collect();
    (tris, ltris)
}

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

/// Pack a frame from scratch: two-level when meshes repeat (instances), flat otherwise.
pub(crate) fn prepare(scene: &FrameScene) -> Result<Prepared, RenderError> {
    instances::prepare_frame_at_camera(scene, instances::AccelMode::Auto)
}

/// Pack a frame from scratch into one flat BVH (the reference path).
pub(crate) fn prepare_flat(scene: &FrameScene) -> Result<Prepared, RenderError> {
    let mut notes = scene.notes.clone();
    let (soup, mats) = gather(scene, &mut notes)?;
    if soup.tris.len() >= SMOOTH_BIT as usize {
        return Err(RenderError::InvalidScene("more than 2^31 triangles".into()));
    }
    let t0 = Instant::now();
    let (b, c) = soup.tri_bounds();
    let bvh = Bvh::build(&b, &c);
    let build_ms = ms(t0);
    let t1 = Instant::now();
    let (tris, ltris) = pack_tris(&soup, &bvh, &mats);
    let lights = pack_lights(&scene.lights, &mut notes);
    let pack_ms = ms(t1);
    let sah = bvh.sah_cost();
    let cam = camera::pack_camera(&scene.camera);
    Ok(Prepared {
        nodes: bvh.nodes.clone(),
        bvh,
        soup,
        tris,
        mats,
        lights,
        ltris,
        env: V3::from_arr(scene.world.radiance).max(V3::ZERO),
        cam,
        width: scene.camera.resolution[0].max(1),
        height: scene.camera.resolution[1].max(1),
        frame: scene.frame,
        notes,
        build_sah: sah,
        last_accel: AccelStats {
            mode: "build",
            build_ms,
            refit_ms: 0.0,
            pack_ms,
            sah,
        },
        id: NEXT_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed),
        generation: 1,
        inst: None,
        origin: [0.0; 3],
    })
}

/// Advance `prep` to a new frame: refit when every mesh keeps its topology key, vertex and
/// triangle count; rebuild otherwise (or when the refit tree degrades past a SAH limit).
pub(crate) fn update(prep: &mut Prepared, scene: &FrameScene) -> Result<(), RenderError> {
    if prep.inst.is_some() {
        return instances::update_frame(prep, scene);
    }
    let original = scene;
    let moved = instances::rebase_frame(scene, prep.origin);
    let scene: &FrameScene = &moved;
    let same_topology = prep.soup.topo.len() == scene.meshes.len()
        && prep
            .soup
            .topo
            .iter()
            .zip(&scene.meshes)
            .all(|(&(k, nv, nt), m)| {
                k == m.topology_key && nv == m.positions.len() && nt == m.tris.len()
            });
    if !same_topology {
        *prep = prepare(original)?;
        prep.last_accel.mode = "rebuild";
        return Ok(());
    }
    let mut notes = scene.notes.clone();
    let (soup, mats) = gather(scene, &mut notes)?;
    let t0 = Instant::now();
    let (b, c) = soup.tri_bounds();
    prep.bvh.refit(&b);
    let mut refit_ms = ms(t0);
    let mut build_ms = 0.0;
    let mut mode = "refit";
    let mut sah = prep.bvh.sah_cost();
    if sah > REFIT_SAH_LIMIT * prep.build_sah {
        let t = Instant::now();
        prep.bvh = Bvh::build(&b, &c);
        build_ms = ms(t);
        sah = prep.bvh.sah_cost();
        prep.build_sah = sah;
        mode = "rebuild";
        refit_ms = 0.0;
    }
    let t1 = Instant::now();
    let (tris, ltris) = pack_tris(&soup, &prep.bvh, &mats);
    let lights = pack_lights(&scene.lights, &mut notes);
    prep.nodes.clone_from(&prep.bvh.nodes);
    prep.tris = tris;
    prep.ltris = ltris;
    prep.lights = lights;
    prep.mats = mats;
    prep.soup = soup;
    prep.env = V3::from_arr(scene.world.radiance).max(V3::ZERO);
    prep.cam = camera::pack_camera(&scene.camera);
    prep.width = scene.camera.resolution[0].max(1);
    prep.height = scene.camera.resolution[1].max(1);
    prep.frame = scene.frame;
    prep.notes = notes;
    prep.last_accel = AccelStats {
        mode,
        build_ms,
        refit_ms,
        pack_ms: ms(t1),
        sah,
    };
    prep.generation += 1;
    Ok(())
}
