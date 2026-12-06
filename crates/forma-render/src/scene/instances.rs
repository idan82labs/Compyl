//! Instanced scenes: unique meshes (deduplicated by content hash) plus instances (mesh, transform,
//! material binding, visibility), and the two-level preparation that renders them.
//!
//! Two ways in:
//! * [`InstancedScene`] built directly (the dense path: a warehouse of 10⁵ bolts never exists as
//!   world-space copies), prepared with [`prepare`] and animated with [`set_transforms`];
//! * a plain [`FrameScene`] through [`InstancedScene::from_frame`], which recovers instances from
//!   world-space copies: meshes with identical topology and materials whose vertices are an
//!   affine image of an earlier mesh (fitted on four anchor vertices, verified on all of them)
//!   become instances of it. [`prepare_frame`] / [`update_frame`] use it, so repeated identical
//!   parts from the engine arrive as instances and rigid motion moves transforms only.
//!
//! The flat path stays the reference: [`InstancedScene::flatten`] produces the equivalent flat
//! [`FrameScene`] (world positions computed with the same `f32` transform used by the hit
//! reconstruction) for oracle tests.

use std::sync::Arc;
use std::time::Instant;

use forma_world::film::{FilmCamera, FrameMesh, FrameScene, Light, SurfaceMaterial, WorldLight};

use super::pack::{LightTri, MatRec, TriRec, NONE, SMOOTH_BIT};
use super::{camera, AccelStats, Prepared, Soup, NEXT_ID};
use crate::accel::bvh::{Aabb, Bvh};
use crate::accel::tlas::{Blas, InstCold, TwoLevel};
use crate::accel::xform::Affine;
use crate::math::{oct_encode, v3, V3};
use crate::shading::lights::pack_lights;
use crate::RenderError;

/// One unique mesh in local space.
#[derive(Clone, Debug)]
pub struct MeshData {
    pub name: String,
    pub positions: Arc<Vec<[f32; 3]>>,
    pub tris: Arc<Vec<[u32; 3]>>,
    /// Per-vertex shading normals (local space); `None` = flat shading.
    pub normals: Option<Arc<Vec<[f32; 3]>>>,
    /// Material slot per triangle, or a single entry for all. A slot is a scene material index
    /// unless the instance has a binding table.
    pub tri_material: Arc<Vec<u32>>,
}

impl MeshData {
    /// Content hash of geometry, normals and slots (deterministic, endianness-independent).
    pub fn content_key(&self) -> u64 {
        let mut h = Hasher::new();
        h.words(self.positions.iter().flatten().map(|f| f.to_bits()));
        h.sep();
        h.words(self.tris.iter().flatten().copied());
        h.sep();
        if let Some(n) = &self.normals {
            h.words(n.iter().flatten().map(|f| f.to_bits()));
        }
        h.sep();
        h.words(self.tri_material.iter().copied());
        h.finish()
    }

    /// Local bounds.
    pub fn bounds(&self) -> Aabb {
        let mut b = Aabb::EMPTY;
        for p in self.positions.iter() {
            b.grow(V3::from_arr(*p));
        }
        b
    }
}

/// One placement of a mesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Instance {
    pub mesh: u32,
    /// `world_from_local`; any invertible affine map (non-uniform scale and shear allowed).
    pub transform: Affine,
    /// Written to the ID pass (`0` = no hit).
    pub object_id: u32,
    /// Offset into [`InstancedScene::bindings`] (slot `k` → `bindings[binding + k]`), or
    /// [`NONE`] when the mesh's slots are scene material indices.
    pub binding: u32,
    pub visible: bool,
}

/// A frame with shared meshes and instances.
#[derive(Clone, Debug)]
pub struct InstancedScene {
    pub frame: i32,
    pub meshes: Vec<MeshData>,
    pub instances: Vec<Instance>,
    pub bindings: Vec<u32>,
    pub materials: Vec<SurfaceMaterial>,
    pub lights: Vec<Light>,
    pub world: WorldLight,
    pub camera: FilmCamera,
    pub notes: Vec<String>,
}

/// What [`InstancedScene::from_frame`] found.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DedupStats {
    pub input_meshes: usize,
    pub unique_meshes: usize,
    pub instances: usize,
    pub input_triangles: u64,
    pub unique_triangles: u64,
}

/// Small deterministic 64-bit hash over `u32` words (multiply–rotate; not cryptographic).
struct Hasher(u64);

impl Hasher {
    fn new() -> Hasher {
        Hasher(0x9e37_79b9_7f4a_7c15)
    }
    #[inline(always)]
    fn word(&mut self, w: u32) {
        self.0 = (self.0 ^ u64::from(w))
            .wrapping_mul(0xff51_afd7_ed55_8ccd)
            .rotate_left(31);
    }
    fn words(&mut self, it: impl Iterator<Item = u32>) {
        for w in it {
            self.word(w);
        }
    }
    fn sep(&mut self) {
        self.word(0xdead_beef);
    }
    fn finish(&self) -> u64 {
        let mut x = self.0;
        x ^= x >> 33;
        x = x.wrapping_mul(0xc4ce_b9fe_1a85_ec53);
        x ^ (x >> 33)
    }
}

/// Topology + material key of a frame mesh (positions excluded).
fn shape_key(m: &FrameMesh) -> u64 {
    let mut h = Hasher::new();
    h.word(m.positions.len() as u32);
    h.words(m.tris.iter().flatten().copied());
    h.sep();
    h.words(m.tri_material.iter().copied());
    h.sep();
    h.word(u32::from(m.normals.is_some()));
    h.finish()
}

/// Four vertices spanning a well-conditioned tetrahedron (farthest-point heuristic), or
/// `None` when the mesh is (nearly) flat or degenerate.
fn anchors(p: &[[f32; 3]]) -> Option<[usize; 4]> {
    if p.len() < 4 {
        return None;
    }
    let f = |i: usize| {
        let a = p[i];
        [f64::from(a[0]), f64::from(a[1]), f64::from(a[2])]
    };
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let cross = |a: [f64; 3], b: [f64; 3]| {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };
    let argmax = |g: &dyn Fn(usize) -> f64| {
        let mut best = (f64::MIN, 0usize);
        for i in 0..p.len() {
            let v = g(i);
            if v > best.0 {
                best = (v, i);
            }
        }
        best
    };
    let c0 = f(0);
    let (_, a) = argmax(&|i| {
        let d = sub(f(i), c0);
        dot(d, d)
    });
    let pa = f(a);
    let (dab, b) = argmax(&|i| {
        let d = sub(f(i), pa);
        dot(d, d)
    });
    let pb = f(b);
    let ab = sub(pb, pa);
    let (cr, c) = argmax(&|i| {
        let x = cross(ab, sub(f(i), pa));
        dot(x, x)
    });
    let n = cross(ab, sub(f(c), pa));
    let (vol, d) = argmax(&|i| dot(n, sub(f(i), pa)).abs());
    let ext = dab.sqrt();
    // Relative conditioning: area and volume against the extent.
    if ext <= 0.0 || cr.sqrt() < 1e-4 * ext * ext || vol < 1e-4 * ext * ext * ext {
        return None;
    }
    Some([a, b, c, d])
}

/// Affine map taking canonical anchors to target anchors (f64 solve), or `None`.
fn fit(canon: &[[f32; 3]], target: &[[f32; 3]], a: &[usize; 4]) -> Option<Affine> {
    let g = |p: &[[f32; 3]], i: usize| {
        let x = p[i];
        [f64::from(x[0]), f64::from(x[1]), f64::from(x[2])]
    };
    let c0 = g(canon, a[0]);
    let p0 = g(target, a[0]);
    // C columns = c_k - c_0, P columns = p_k - p_0; L = P · C⁻¹.
    let mut cm = [[0f64; 3]; 3];
    let mut pm = [[0f64; 3]; 3];
    for k in 0..3 {
        let c = g(canon, a[k + 1]);
        let p = g(target, a[k + 1]);
        for r in 0..3 {
            cm[r][k] = c[r] - c0[r];
            pm[r][k] = p[r] - p0[r];
        }
    }
    let det = cm[0][0] * (cm[1][1] * cm[2][2] - cm[1][2] * cm[2][1])
        - cm[0][1] * (cm[1][0] * cm[2][2] - cm[1][2] * cm[2][0])
        + cm[0][2] * (cm[1][0] * cm[2][1] - cm[1][1] * cm[2][0]);
    if det.abs() < 1e-300 {
        return None;
    }
    let id = 1.0 / det;
    let ci = [
        [
            (cm[1][1] * cm[2][2] - cm[1][2] * cm[2][1]) * id,
            (cm[0][2] * cm[2][1] - cm[0][1] * cm[2][2]) * id,
            (cm[0][1] * cm[1][2] - cm[0][2] * cm[1][1]) * id,
        ],
        [
            (cm[1][2] * cm[2][0] - cm[1][0] * cm[2][2]) * id,
            (cm[0][0] * cm[2][2] - cm[0][2] * cm[2][0]) * id,
            (cm[0][2] * cm[1][0] - cm[0][0] * cm[1][2]) * id,
        ],
        [
            (cm[1][0] * cm[2][1] - cm[1][1] * cm[2][0]) * id,
            (cm[0][1] * cm[2][0] - cm[0][0] * cm[2][1]) * id,
            (cm[0][0] * cm[1][1] - cm[0][1] * cm[1][0]) * id,
        ],
    ];
    let mut m = [[0f32; 4]; 3];
    for r in 0..3 {
        let mut l = [0f64; 3];
        for (c, lc) in l.iter_mut().enumerate() {
            *lc = (0..3).map(|k| pm[r][k] * ci[k][c]).sum();
        }
        let t = p0[r] - (l[0] * c0[0] + l[1] * c0[1] + l[2] * c0[2]);
        m[r] = [l[0] as f32, l[1] as f32, l[2] as f32, t as f32];
    }
    let aff = Affine { m };
    aff.is_finite().then_some(aff)
}

/// Every target vertex within `tol` of `M · canon` (and normals, when present, within 1e-3
/// of the transformed canonical normals).
fn verify(
    m: &Affine,
    canon: &[[f32; 3]],
    target: &[[f32; 3]],
    cn: Option<&Vec<[f32; 3]>>,
    tn: Option<&Vec<[f32; 3]>>,
) -> bool {
    let mut b = Aabb::EMPTY;
    let mut mag = 0f32;
    for p in target {
        let v = V3::from_arr(*p);
        b.grow(v);
        mag = mag.max(v.x.abs()).max(v.y.abs()).max(v.z.abs());
    }
    let ext = (b.max - b.min).max_c();
    let tol = 2e-6 * ext.max(mag) + 1e-12;
    let ok = canon.iter().zip(target).all(|(c, p)| {
        let e = m.point(V3::from_arr(*c)) - V3::from_arr(*p);
        e.x.abs() <= tol && e.y.abs() <= tol && e.z.abs() <= tol
    });
    if !ok {
        return false;
    }
    match (cn, tn) {
        (None, None) => true,
        (Some(cn), Some(tn)) => {
            let Some(inv) = m.inverse() else {
                return false;
            };
            cn.iter().zip(tn.iter()).all(|(c, t)| {
                let w = inv.transpose_vector(V3::from_arr(*c)).norm();
                let t = V3::from_arr(*t).norm();
                !(w.is_finite() && t.is_finite()) || (w - t).len() <= 1e-3
            })
        }
        _ => false,
    }
}

/// Least-squares affine map over all vertices (centred, `f64`): averages the `f32` rounding
/// of the world-space copies instead of inheriting it from four anchors.
fn refine(canon: &[[f32; 3]], target: &[[f32; 3]]) -> Option<Affine> {
    let n = canon.len().min(target.len());
    if n < 4 {
        return None;
    }
    let g = |p: &[f32; 3]| [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])];
    let mut cb = [0f64; 3];
    let mut tb = [0f64; 3];
    for k in 0..n {
        let (c, t) = (g(&canon[k]), g(&target[k]));
        for r in 0..3 {
            cb[r] += c[r];
            tb[r] += t[r];
        }
    }
    for r in 0..3 {
        cb[r] /= n as f64;
        tb[r] /= n as f64;
    }
    let mut mm = [[0f64; 3]; 3];
    let mut bm = [[0f64; 3]; 3];
    for k in 0..n {
        let (c, t) = (g(&canon[k]), g(&target[k]));
        let x = [c[0] - cb[0], c[1] - cb[1], c[2] - cb[2]];
        let y = [t[0] - tb[0], t[1] - tb[1], t[2] - tb[2]];
        for i in 0..3 {
            for j in 0..3 {
                mm[i][j] += x[i] * x[j];
                bm[i][j] += y[i] * x[j];
            }
        }
    }
    let det = mm[0][0] * (mm[1][1] * mm[2][2] - mm[1][2] * mm[2][1])
        - mm[0][1] * (mm[1][0] * mm[2][2] - mm[1][2] * mm[2][0])
        + mm[0][2] * (mm[1][0] * mm[2][1] - mm[1][1] * mm[2][0]);
    let tr = mm[0][0] + mm[1][1] + mm[2][2];
    if det.abs().partial_cmp(&(1e-18 * tr * tr * tr)) != Some(std::cmp::Ordering::Greater) {
        return None;
    }
    let id = 1.0 / det;
    let mi = [
        [
            (mm[1][1] * mm[2][2] - mm[1][2] * mm[2][1]) * id,
            (mm[0][2] * mm[2][1] - mm[0][1] * mm[2][2]) * id,
            (mm[0][1] * mm[1][2] - mm[0][2] * mm[1][1]) * id,
        ],
        [
            (mm[1][2] * mm[2][0] - mm[1][0] * mm[2][2]) * id,
            (mm[0][0] * mm[2][2] - mm[0][2] * mm[2][0]) * id,
            (mm[0][2] * mm[1][0] - mm[0][0] * mm[1][2]) * id,
        ],
        [
            (mm[1][0] * mm[2][1] - mm[1][1] * mm[2][0]) * id,
            (mm[0][1] * mm[2][0] - mm[0][0] * mm[2][1]) * id,
            (mm[0][0] * mm[1][1] - mm[0][1] * mm[1][0]) * id,
        ],
    ];
    let mut m = [[0f32; 4]; 3];
    for r in 0..3 {
        let mut l = [0f64; 3];
        for (c, lc) in l.iter_mut().enumerate() {
            *lc = (0..3).map(|k| bm[r][k] * mi[k][c]).sum();
        }
        let t = tb[r] - (l[0] * cb[0] + l[1] * cb[1] + l[2] * cb[2]);
        m[r] = [l[0] as f32, l[1] as f32, l[2] as f32, t as f32];
    }
    let a = Affine { m };
    a.is_finite().then_some(a)
}

/// Anchor fit, verification on every vertex (and normal), then a least-squares refinement
/// (kept only if it verifies too). `None` = not an affine image.
fn fit_verify(
    canon: &[[f32; 3]],
    anchors: Option<[usize; 4]>,
    target: &[[f32; 3]],
    cn: Option<&Vec<[f32; 3]>>,
    tn: Option<&Vec<[f32; 3]>>,
) -> Option<Affine> {
    let a = fit(canon, target, &anchors?)?;
    if !verify(&a, canon, target, cn, tn) {
        return None;
    }
    Some(
        refine(canon, target)
            .filter(|r| verify(r, canon, target, cn, tn))
            .unwrap_or(a),
    )
}

/// Per-canonical-mesh data kept for frame updates (same `Arc` types as the frame contract).
#[derive(Clone, Debug)]
#[expect(
    clippy::rc_buffer,
    reason = "shares the frame contract's Arc<Vec<_>> buffers"
)]
pub(crate) struct Canon {
    pub positions: Arc<Vec<[f32; 3]>>,
    pub normals: Option<Arc<Vec<[f32; 3]>>>,
    pub anchors: Option<[usize; 4]>,
    pub shape: u64,
}

impl InstancedScene {
    /// Recover instances from a flat frame (see the module docs). Instance `i` is mesh `i` of
    /// the frame, so object ids, order and tie-breaks match the flat scene.
    pub fn from_frame(scene: &FrameScene) -> (InstancedScene, DedupStats) {
        let (s, _, st) = Self::from_frame_canon(scene, true);
        (s, st)
    }

    /// `share = false`: every frame mesh becomes its own mesh with an identity transform.
    pub(crate) fn from_frame_canon(
        scene: &FrameScene,
        share: bool,
    ) -> (InstancedScene, Vec<Canon>, DedupStats) {
        let mut meshes: Vec<MeshData> = Vec::new();
        let mut canon: Vec<Canon> = Vec::new();
        let mut by_shape: std::collections::HashMap<u64, Vec<u32>> = Default::default();
        let mut instances = Vec::with_capacity(scene.meshes.len());
        let mut st = DedupStats {
            input_meshes: scene.meshes.len(),
            ..Default::default()
        };
        for m in &scene.meshes {
            st.input_triangles += m.tris.len() as u64;
            let shape = shape_key(m);
            let nv = m.positions.len();
            let normals = m.normals.as_ref().filter(|n| n.len() == nv);
            let mut placed = None;
            if let Some(cands) = by_shape.get(&shape).filter(|_| share) {
                for &ci in cands {
                    let c = &canon[ci as usize];
                    let same_arc =
                        Arc::ptr_eq(&c.positions, &m.positions) || *c.positions == *m.positions;
                    let tf = if same_arc {
                        match (&c.normals, normals) {
                            (None, None) => Some(Affine::IDENTITY),
                            (Some(a), Some(b)) if **a == **b => Some(Affine::IDENTITY),
                            _ => None,
                        }
                    } else {
                        fit_verify(
                            &c.positions,
                            c.anchors,
                            &m.positions,
                            c.normals.as_deref(),
                            normals.map(|n| &**n),
                        )
                    };
                    if let Some(tf) = tf {
                        placed = Some((ci, tf));
                        break;
                    }
                }
            }
            let (mi, tf) = placed.unwrap_or_else(|| {
                let id = meshes.len() as u32;
                meshes.push(MeshData {
                    name: m.name.clone(),
                    positions: Arc::clone(&m.positions),
                    tris: Arc::clone(&m.tris),
                    normals: normals.cloned(),
                    tri_material: Arc::clone(&m.tri_material),
                });
                canon.push(Canon {
                    positions: Arc::clone(&m.positions),
                    normals: normals.cloned(),
                    anchors: anchors(&m.positions),
                    shape,
                });
                by_shape.entry(shape).or_default().push(id);
                st.unique_triangles += m.tris.len() as u64;
                (id, Affine::IDENTITY)
            });
            instances.push(Instance {
                mesh: mi,
                transform: tf,
                object_id: m.object_id,
                binding: NONE,
                visible: true,
            });
        }
        // Shared meshes are re-expressed about their centroid: the local coordinates are then
        // small, so `f32` transforms keep ~1e-7 relative precision at the part's own size
        // instead of at its world position; every member is re-fitted by least squares.
        let mut users = vec![0u32; meshes.len()];
        for i in &instances {
            users[i.mesh as usize] += 1;
        }
        for (mi, &u) in users.iter().enumerate() {
            if u < 2 {
                continue;
            }
            let p = &meshes[mi].positions;
            let mut c = [0f64; 3];
            for v in p.iter() {
                for r in 0..3 {
                    c[r] += f64::from(v[r]);
                }
            }
            let c = c.map(|x| (x / p.len() as f64) as f32);
            let local: Arc<Vec<[f32; 3]>> = Arc::new(
                p.iter()
                    .map(|v| {
                        [
                            (f64::from(v[0]) - f64::from(c[0])) as f32,
                            (f64::from(v[1]) - f64::from(c[1])) as f32,
                            (f64::from(v[2]) - f64::from(c[2])) as f32,
                        ]
                    })
                    .collect(),
            );
            for (k, inst) in instances.iter_mut().enumerate() {
                if inst.mesh as usize != mi {
                    continue;
                }
                let target = &scene.meshes[k].positions;
                let shift = Affine::translate(V3::from_arr(c));
                inst.transform = refine(&local, target)
                    .filter(|r| verify(r, &local, target, None, None))
                    .unwrap_or_else(|| inst.transform.compose(&shift));
            }
            meshes[mi].positions = Arc::clone(&local);
            canon[mi].positions = Arc::clone(&local);
            canon[mi].anchors = anchors(&local);
        }
        st.unique_meshes = meshes.len();
        st.instances = instances.len();
        let mut notes = scene.notes.clone();
        for m in &scene.meshes {
            if let Some(n) = &m.normals {
                if n.len() != m.positions.len() {
                    notes.push(format!(
                        "mesh '{}': {} normals for {} vertices; shaded flat",
                        m.name,
                        n.len(),
                        m.positions.len()
                    ));
                }
            }
        }
        (
            InstancedScene {
                frame: scene.frame,
                meshes,
                instances,
                bindings: Vec::new(),
                materials: scene.materials.clone(),
                lights: scene.lights.clone(),
                world: scene.world,
                camera: scene.camera.clone(),
                notes,
            },
            canon,
            st,
        )
    }

    /// Merge meshes with identical content (same [`MeshData::content_key`] and equal data);
    /// instances are re-pointed. Returns the number of meshes removed.
    pub fn dedup_meshes(&mut self) -> usize {
        let mut first: std::collections::HashMap<u64, Vec<u32>> = Default::default();
        let mut remap = Vec::with_capacity(self.meshes.len());
        let mut kept: Vec<MeshData> = Vec::new();
        for m in &self.meshes {
            let k = m.content_key();
            let hit = first.get(&k).and_then(|c| {
                c.iter().copied().find(|&j| {
                    let o = &kept[j as usize];
                    *o.positions == *m.positions
                        && *o.tris == *m.tris
                        && o.normals.as_deref() == m.normals.as_deref()
                        && *o.tri_material == *m.tri_material
                })
            });
            match hit {
                Some(j) => remap.push(j),
                None => {
                    let j = kept.len() as u32;
                    first.entry(k).or_default().push(j);
                    kept.push(m.clone());
                    remap.push(j);
                }
            }
        }
        let removed = self.meshes.len() - kept.len();
        self.meshes = kept;
        for i in &mut self.instances {
            i.mesh = remap[i.mesh as usize];
        }
        removed
    }

    /// Triangles rendered (visible instances × their mesh triangles).
    pub fn instanced_triangles(&self) -> u64 {
        self.instances
            .iter()
            .filter(|i| i.visible)
            .map(|i| self.meshes[i.mesh as usize].tris.len() as u64)
            .sum()
    }

    /// Material of local slot `slot` for `inst` (scene index, unresolved range).
    fn material_of(&self, inst: &Instance, slot: u32) -> u32 {
        if inst.binding == NONE {
            slot
        } else {
            self.bindings
                .get((inst.binding + slot) as usize)
                .copied()
                .unwrap_or(u32::MAX)
        }
    }

    /// The equivalent flat scene (the oracle): one world-space mesh per visible instance,
    /// positions `transform · p` in `f32`, normals by the inverse transpose.
    pub fn flatten(&self) -> FrameScene {
        let mut meshes = Vec::with_capacity(self.instances.len());
        for inst in self.instances.iter().filter(|i| i.visible) {
            let m = &self.meshes[inst.mesh as usize];
            let ident = inst.transform.is_identity();
            let positions = if ident {
                Arc::clone(&m.positions)
            } else {
                Arc::new(
                    m.positions
                        .iter()
                        .map(|p| inst.transform.point(V3::from_arr(*p)).arr())
                        .collect(),
                )
            };
            let normals = m.normals.as_ref().map(|n| {
                if ident {
                    Arc::clone(n)
                } else {
                    let inv = inst.transform.inverse().unwrap_or(Affine::IDENTITY);
                    Arc::new(
                        n.iter()
                            .map(|v| inv.transpose_vector(V3::from_arr(*v)).norm().arr())
                            .collect(),
                    )
                }
            });
            let tri_material = if inst.binding == NONE {
                Arc::clone(&m.tri_material)
            } else {
                Arc::new(
                    m.tri_material
                        .iter()
                        .map(|&s| self.material_of(inst, s))
                        .collect(),
                )
            };
            meshes.push(FrameMesh {
                name: m.name.clone(),
                object_id: inst.object_id,
                positions,
                tris: Arc::clone(&m.tris),
                normals,
                tri_material,
                topology_key: 0,
                deforming: false,
            });
        }
        FrameScene {
            frame: self.frame,
            meshes,
            materials: self.materials.clone(),
            lights: self.lights.clone(),
            world: self.world,
            camera: self.camera.clone(),
            notes: self.notes.clone(),
        }
    }
}

/// Mesh count from which [`AccelMode::Auto`] goes two-level even without repeats (rigid motion
/// of many parts then moves transforms instead of refitting one big tree).
pub const AUTO_MIN_MESHES: usize = 256;

/// How [`prepare_frame`] treats a flat frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AccelMode {
    /// One BVH over all world-space triangles (the reference).
    Flat,
    /// Always two-level; meshes that are affine images of an earlier mesh share its BLAS.
    TwoLevel,
    /// Two-level with one BLAS per input mesh and identity transforms (no sharing): the same
    /// geometry as the flat path, bit for bit.
    TwoLevelUnique,
    /// Two-level when instancing at least halves the stored triangles or the frame has
    /// [`AUTO_MIN_MESHES`] or more meshes (many moving parts); flat otherwise.
    Auto,
}

/// State kept on a two-level [`Prepared`].
#[derive(Clone, Debug)]
pub struct InstState {
    pub two: TwoLevel,
    /// BLAS per instance id (a mesh or one of its LOD levels).
    pub blas_of: Vec<u32>,
    pub hidden: Vec<bool>,
    /// Mesh of each instance id (full detail).
    pub mesh_of: Vec<u32>,
    /// For prepared flat frames: data to recover transforms on later frames.
    pub(crate) canon: Vec<Canon>,
    /// Number of meshes (BLAS `0..n_meshes` are the meshes at full detail).
    pub n_meshes: usize,
    /// Bumped when any BLAS changes (GPU re-upload of the bottom level).
    pub blas_generation: u64,
    /// Instance materials needed for the emissive table: scene material per (instance, slot).
    pub(crate) emissive: Vec<EmissiveInst>,
    pub stats: TwoLevelStats,
    /// LOD selection state (see `crate::lod`).
    pub lod: Option<crate::lod::LodState>,
    /// The meshes at full detail (shared data; light records and LOD chains read them).
    pub meshes: Vec<MeshData>,
}

/// Emissive instance: id and its resolved materials per local triangle.
#[derive(Clone, Debug)]
pub(crate) struct EmissiveInst {
    pub id: u32,
    pub tri_mat: Vec<u32>,
}

/// Timings and sizes of the last two-level build or update.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TwoLevelStats {
    pub blas_build_ms: f64,
    pub blas_refit_ms: f64,
    pub tlas_build_ms: f64,
    pub lights_ms: f64,
    pub unique_triangles: u64,
    pub instanced_triangles: u64,
    pub instances: usize,
    pub blas_bytes: usize,
    pub instance_bytes: usize,
    /// SAH of the BLASes relative to a fresh build (1 = fresh; refits raise it).
    pub worst_refit_ratio: f32,
    pub blas_rebuilds: usize,
    pub blas_refits: usize,
}

fn mat_recs(materials: &[SurfaceMaterial]) -> Vec<MatRec> {
    let mut mats: Vec<MatRec> = materials
        .iter()
        .map(|m| MatRec {
            base: V3::from_arr(m.base_color).clamp01(),
            metallic: m.metallic.clamp(0.0, 1.0),
            emission: V3::from_arr(m.emission).max(V3::ZERO),
            roughness: m.roughness.clamp(0.0, 1.0),
        })
        .collect();
    if mats.is_empty() {
        mats.push(MatRec::default());
    }
    mats
}

/// Local-space triangle records and bounds of a mesh, for a BLAS. `mat` holds the raw slot.
pub(crate) type BlasInput = (Vec<TriRec>, Vec<Aabb>, Vec<V3>, Vec<V3>);

/// Local-space triangle records (smooth ones carry vertex indices in `n`), bounds, centroids
/// and the local vertex normals of a mesh, for a BLAS. `mat` holds the raw slot.
pub(crate) fn blas_input(m: &MeshData) -> Result<BlasInput, RenderError> {
    let nv = m.positions.len();
    let nt = m.tris.len();
    let pos: Vec<V3> = m.positions.iter().map(|p| V3::from_arr(*p)).collect();
    if pos.iter().any(|p| !p.is_finite()) {
        return Err(RenderError::InvalidScene(format!(
            "mesh '{}' has a non-finite vertex",
            m.name
        )));
    }
    let smooth = m.normals.as_ref().is_some_and(|n| n.len() == nv);
    let normals: Vec<V3> = if smooth {
        m.normals
            .as_ref()
            .map(|n| n.iter().map(|v| V3::from_arr(*v)).collect())
            .unwrap_or_default()
    } else {
        Vec::new()
    };
    let per_tri = m.tri_material.len() == nt;
    let mut recs = Vec::with_capacity(nt);
    let mut bounds = Vec::with_capacity(nt);
    let mut cents = Vec::with_capacity(nt);
    for (k, t) in m.tris.iter().enumerate() {
        if t.iter().any(|&i| i as usize >= nv) {
            return Err(RenderError::InvalidScene(format!(
                "mesh '{}' triangle {k} indexes past its {nv} vertices",
                m.name
            )));
        }
        let (p0, p1, p2) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
        let mut b = Aabb::EMPTY;
        b.grow(p0);
        b.grow(p1);
        b.grow(p2);
        cents.push((b.min + b.max) * 0.5);
        bounds.push(b);
        let slot = if per_tri {
            m.tri_material[k]
        } else {
            m.tri_material.first().copied().unwrap_or(u32::MAX)
        };
        recs.push(TriRec {
            v0: p0,
            mat: slot,
            e1: p1 - p0,
            obj: 0,
            e2: p2 - p0,
            light: NONE,
            n: if smooth { *t } else { [0; 3] },
            flags: (k as u32 & !SMOOTH_BIT) | if smooth { SMOOTH_BIT } else { 0 },
        });
    }
    Ok((recs, bounds, cents, normals))
}

/// Build a BLAS for a mesh (parallel build for large meshes).
pub(crate) fn build_blas(m: &MeshData) -> Result<Blas, RenderError> {
    let (recs, bounds, cents, normals) = blas_input(m)?;
    Ok(blas_from(recs, normals, &bounds, &cents))
}

pub(crate) fn blas_from(
    recs: Vec<TriRec>,
    normals: Vec<V3>,
    bounds: &[Aabb],
    cents: &[V3],
) -> Blas {
    let bvh = if recs.len() > crate::accel::build::PAR_MIN {
        Bvh::build_par(bounds, cents)
    } else {
        Bvh::build(bounds, cents)
    };
    let tris = bvh.prim_idx.iter().map(|&p| recs[p as usize]).collect();
    if recs.is_empty() {
        return Blas::default();
    }
    Blas::from_bvh(bvh, tris, normals)
}

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

/// Map from (resolved) material index to a valid table index, adding a default grey once.
struct MatResolver {
    n: usize,
    grey: Option<u32>,
}

impl MatResolver {
    fn get(&mut self, m: u32, mats: &mut Vec<MatRec>, notes: &mut Vec<String>, name: &str) -> u32 {
        if (m as usize) < self.n {
            return m;
        }
        *self.grey.get_or_insert_with(|| {
            notes.push(format!(
                "mesh '{name}': material index out of range; default grey used"
            ));
            mats.push(MatRec {
                base: V3::splat(0.8),
                metallic: 0.0,
                emission: V3::ZERO,
                roughness: 0.5,
            });
            mats.len() as u32 - 1
        })
    }
}

/// Build the emissive-triangle table (same order and weights as the flat path: instances in id
/// order, local triangles in order) and the world-space light records.
fn build_lights(st: &mut InstState, scene_mats: &[MatRec]) -> Vec<LightTri> {
    let meshes = &st.meshes;
    let two = &mut st.two;
    two.light_recs.clear();
    two.light_map.clear();
    for c in &mut two.cold {
        c.light_map = NONE;
    }
    let mut ltris = Vec::new();
    let mut total = 0f32;
    for e in &st.emissive {
        let id = e.id as usize;
        if st.hidden[id] {
            continue;
        }
        let m = &meshes[st.mesh_of[id] as usize];
        let f = two.fwd[id];
        let base = two.light_map.len() as u32;
        two.cold[id].light_map = base;
        two.light_map
            .extend(std::iter::repeat_n(NONE, m.tris.len()));
        let smooth = m
            .normals
            .as_ref()
            .is_some_and(|n| n.len() == m.positions.len());
        let inv = f.inverse().unwrap_or(Affine::IDENTITY);
        for (k, t) in m.tris.iter().enumerate() {
            let mi = e.tri_mat[k];
            let le = scene_mats[mi as usize].emission.lum();
            if le <= 0.0 {
                continue;
            }
            let p = |i: u32| f.point(V3::from_arr(m.positions[i as usize]));
            let (p0, p1, p2) = (p(t[0]), p(t[1]), p(t[2]));
            let area = 0.5 * (p1 - p0).cross(p2 - p0).len();
            let w = area * le;
            if w <= 0.0 {
                continue;
            }
            total += w;
            let li = ltris.len() as u32;
            two.light_map[(base + k as u32) as usize] = li;
            let nrm = |i: u32| {
                m.normals.as_ref().map_or(0, |n| {
                    oct_encode(inv.transpose_vector(V3::from_arr(n[i as usize])).norm())
                })
            };
            two.light_recs.push(TriRec {
                v0: p0,
                mat: mi,
                e1: p1 - p0,
                obj: two.cold[id].obj,
                e2: p2 - p0,
                light: li,
                n: if smooth {
                    [nrm(t[0]), nrm(t[1]), nrm(t[2])]
                } else {
                    [0; 3]
                },
                flags: if smooth { SMOOTH_BIT } else { 0 },
            });
            ltris.push(LightTri {
                tri: li,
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
    ltris
}

/// Prepare an instanced scene: one BLAS per mesh (built in parallel), the TLAS, materials,
/// lights and camera.
/// Cameras farther than this from the world origin (metres) render in camera-relative
/// coordinates (see [`render_origin`]); nearer scenes keep world coordinates bit for bit.
pub const REBASE_MIN: f64 = 1000.0;

/// The `f64` origin a frame is rendered around: the camera position rounded to whole metres
/// once the camera is [`REBASE_MIN`] or more from the world origin, else zero. Everything
/// packed in `f32` (instance translations, vertex positions, camera, light positions) is
/// expressed relative to it, computed in `f64` and rounded once, so precision near the camera
/// is what it would be at the origin (an `f32` world coordinate at 10 km is 1 mm). Rendered
/// images, depth and object ids do not depend on the origin.
pub fn render_origin(cam: &FilmCamera) -> [f64; 3] {
    let t = cam.world_from_camera.translation;
    if (t.x * t.x + t.y * t.y + t.z * t.z).sqrt() < REBASE_MIN {
        [0.0; 3]
    } else {
        [t.x.round(), t.y.round(), t.z.round()]
    }
}

fn shift32(p: [f32; 3], c: [f64; 3]) -> [f32; 3] {
    [
        (f64::from(p[0]) - c[0]) as f32,
        (f64::from(p[1]) - c[1]) as f32,
        (f64::from(p[2]) - c[2]) as f32,
    ]
}

/// The camera moved into a frame rendered around `c`.
pub fn shift_camera(cam: &FilmCamera, c: [f64; 3]) -> FilmCamera {
    let mut cam = cam.clone();
    cam.world_from_camera.translation.x -= c[0];
    cam.world_from_camera.translation.y -= c[1];
    cam.world_from_camera.translation.z -= c[2];
    cam
}

fn shift_lights(lights: &[Light], c: [f64; 3]) -> Vec<Light> {
    lights
        .iter()
        .map(|l| {
            let mut l = l.clone();
            match &mut l {
                Light::Sun { .. } => {}
                Light::Point { position, .. } => *position = shift32(*position, c),
                Light::Spot { pose, .. } | Light::Area { pose, .. } => {
                    pose.translation.x -= c[0];
                    pose.translation.y -= c[1];
                    pose.translation.z -= c[2];
                }
            }
            l
        })
        .collect()
}

/// An instance transform (world from local) moved into a frame rendered around `c`.
pub fn shift_transform(t: &Affine, c: [f64; 3]) -> Affine {
    let mut t = *t;
    for (i, ci) in c.iter().enumerate() {
        t.m[i][3] = (f64::from(t.m[i][3]) - ci) as f32;
    }
    t
}

/// A frame (world-space meshes) moved into a frame rendered around `c` (borrowed when `c` is
/// the world origin).
pub fn rebase_frame(scene: &FrameScene, c: [f64; 3]) -> std::borrow::Cow<'_, FrameScene> {
    if c == [0.0; 3] {
        return std::borrow::Cow::Borrowed(scene);
    }
    let mut s = scene.clone();
    for m in &mut s.meshes {
        m.positions = Arc::new(m.positions.iter().map(|&p| shift32(p, c)).collect());
    }
    s.lights = shift_lights(&scene.lights, c);
    s.camera = shift_camera(&scene.camera, c);
    std::borrow::Cow::Owned(s)
}

/// An instanced scene moved into a frame rendered around `c` (meshes are local and shared).
pub fn rebase_instanced(
    scene: &InstancedScene,
    c: [f64; 3],
) -> std::borrow::Cow<'_, InstancedScene> {
    if c == [0.0; 3] {
        return std::borrow::Cow::Borrowed(scene);
    }
    let mut s = scene.clone();
    for i in &mut s.instances {
        i.transform = shift_transform(&i.transform, c);
    }
    s.lights = shift_lights(&scene.lights, c);
    s.camera = shift_camera(&scene.camera, c);
    std::borrow::Cow::Owned(s)
}

/// Prepare an instanced scene (two-level) in world coordinates: `geo()` takes world-space rays.
pub fn prepare(scene: &InstancedScene) -> Result<Prepared, RenderError> {
    prepare_with(scene, Vec::new())
}

/// [`prepare`] rendered around [`render_origin`] of the camera (what large worlds need);
/// `geo()` then takes rays relative to `Prepared::origin()`. Rendering, `set_transforms` and
/// `set_camera` take world coordinates as usual.
pub fn prepare_at_camera(scene: &InstancedScene) -> Result<Prepared, RenderError> {
    let c = render_origin(&scene.camera);
    let mut p = prepare_with(&rebase_instanced(scene, c), Vec::new())?;
    p.origin = c;
    Ok(p)
}

fn prepare_with(scene: &InstancedScene, canon: Vec<Canon>) -> Result<Prepared, RenderError> {
    let mut notes = scene.notes.clone();
    let mut mats = mat_recs(&scene.materials);
    let n_scene_mats = scene.materials.len();
    for i in &scene.instances {
        if i.mesh as usize >= scene.meshes.len() {
            return Err(RenderError::InvalidScene(format!(
                "instance refers to mesh {} of {}",
                i.mesh,
                scene.meshes.len()
            )));
        }
        if !i.transform.is_finite() || i.transform.inverse().is_none() {
            return Err(RenderError::InvalidScene(
                "instance transform is singular or not finite".into(),
            ));
        }
    }
    let t0 = Instant::now();
    #[cfg(feature = "cpu")]
    let blas: Vec<Result<Blas, RenderError>> = {
        use rayon::prelude::*;
        scene.meshes.par_iter().map(build_blas).collect()
    };
    #[cfg(not(feature = "cpu"))]
    let blas: Vec<Result<Blas, RenderError>> = scene.meshes.iter().map(build_blas).collect();
    let blas = blas.into_iter().collect::<Result<Vec<_>, _>>()?;
    let blas_build_ms = ms(t0);

    // Material bindings: copy the scene's tables, resolving out-of-range entries to grey.
    let mut res = MatResolver {
        n: n_scene_mats,
        grey: None,
    };
    let n = scene.instances.len();
    let mut two = TwoLevel {
        blas,
        fwd: Vec::with_capacity(n),
        cold: Vec::with_capacity(n),
        ..Default::default()
    };
    // Per-instance binding: a resolved table per distinct (binding, mesh); NONE when the
    // mesh's slots are all valid scene materials.
    let mut table_of: std::collections::HashMap<(u32, u32), u32> = Default::default();
    let mut emissive = Vec::new();
    let max_slot = |m: &MeshData| m.tri_material.iter().copied().max().unwrap_or(0);
    for (id, inst) in scene.instances.iter().enumerate() {
        let m = &scene.meshes[inst.mesh as usize];
        let all_valid =
            inst.binding == NONE && m.tri_material.iter().all(|&s| (s as usize) < n_scene_mats);
        let binding = if all_valid {
            NONE
        } else {
            *table_of
                .entry((inst.binding, inst.mesh))
                .or_insert_with(|| {
                    let off = two.bindings.len() as u32;
                    for s in 0..=max_slot(m) {
                        let raw = scene.material_of(inst, s);
                        let r = res.get(raw, &mut mats, &mut notes, &m.name);
                        two.bindings.push(r);
                    }
                    off
                })
        };
        let resolve = |s: u32| {
            if binding == NONE {
                s
            } else {
                two.bindings[(binding + s) as usize]
            }
        };
        let nt = m.tris.len();
        let per_tri = m.tri_material.len() == nt;
        let slot = |k: usize| {
            if per_tri {
                m.tri_material[k]
            } else {
                m.tri_material.first().copied().unwrap_or(0)
            }
        };
        let any_emissive = (0..if per_tri { nt } else { nt.min(1) })
            .any(|k| mats[resolve(slot(k)) as usize].emission.lum() > 0.0);
        if any_emissive && inst.visible {
            emissive.push(EmissiveInst {
                id: id as u32,
                tri_mat: (0..nt).map(|k| resolve(slot(k))).collect(),
            });
        }
        two.fwd.push(inst.transform);
        two.cold.push(InstCold {
            obj: inst.object_id,
            binding,
            light_map: NONE,
            _pad: 0,
        });
    }
    let blas_of: Vec<u32> = scene.instances.iter().map(|i| i.mesh).collect();
    let hidden: Vec<bool> = scene.instances.iter().map(|i| !i.visible).collect();
    let t1 = Instant::now();
    two.build_tlas(&blas_of, &hidden);
    let tlas_build_ms = ms(t1);
    let mut st = InstState {
        two,
        mesh_of: blas_of.clone(),
        blas_of,
        hidden,
        canon,
        n_meshes: scene.meshes.len(),
        blas_generation: 1,
        emissive,
        stats: TwoLevelStats::default(),
        lod: None,
        meshes: scene.meshes.clone(),
    };
    let t2 = Instant::now();
    let ltris = build_lights(&mut st, &mats);
    let lights_ms = ms(t2);
    st.stats = TwoLevelStats {
        blas_build_ms,
        tlas_build_ms,
        lights_ms,
        unique_triangles: st.two.unique_triangles(),
        instanced_triangles: st.two.instanced_triangles(),
        instances: st.two.visible,
        blas_bytes: st.two.blas_bytes(),
        instance_bytes: st.two.instance_bytes(),
        worst_refit_ratio: 1.0,
        ..Default::default()
    };
    let lights = pack_lights(&scene.lights, &mut notes);
    let sah = st.two.blas.iter().map(|b| b.build_sah).fold(0.0, f32::max);
    Ok(Prepared {
        soup: Soup::default(),
        bvh: Bvh {
            nodes: Vec::new(),
            prim_idx: Vec::new(),
        },
        nodes: Vec::new(),
        tris: Vec::new(),
        mats,
        lights,
        ltris,
        env: V3::from_arr(scene.world.radiance).max(V3::ZERO),
        cam: camera::pack_camera(&scene.camera),
        width: scene.camera.resolution[0].max(1),
        height: scene.camera.resolution[1].max(1),
        frame: scene.frame,
        notes,
        build_sah: sah,
        last_accel: AccelStats {
            mode: "build",
            build_ms: blas_build_ms + tlas_build_ms,
            refit_ms: 0.0,
            pack_ms: lights_ms,
            sah,
        },
        id: NEXT_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed),
        generation: 1,
        inst: Some(Box::new(st)),
        origin: [0.0; 3],
    })
}

/// Move instances (rigid or affine motion): new transforms by instance id, then a TLAS rebuild;
/// no BLAS is touched. Emissive instances that moved get their light records recomputed.
pub fn set_transforms(
    prep: &mut Prepared,
    transforms: &[Affine],
) -> Result<AccelStats, RenderError> {
    let shifted: Vec<Affine>;
    let transforms = if prep.origin == [0.0; 3] {
        transforms
    } else {
        shifted = transforms
            .iter()
            .map(|t| shift_transform(t, prep.origin))
            .collect();
        &shifted
    };
    let Some(st) = prep.inst.as_deref_mut() else {
        return Err(RenderError::InvalidScene(
            "set_transforms needs a two-level scene".into(),
        ));
    };
    if transforms.len() != st.two.fwd.len() {
        return Err(RenderError::InvalidScene(format!(
            "{} transforms for {} instances",
            transforms.len(),
            st.two.fwd.len()
        )));
    }
    if transforms
        .iter()
        .any(|t| !t.is_finite() || t.inverse().is_none())
    {
        return Err(RenderError::InvalidScene(
            "instance transform is singular or not finite".into(),
        ));
    }
    let emissive_moved = st
        .emissive
        .iter()
        .any(|e| st.two.fwd[e.id as usize] != transforms[e.id as usize]);
    st.two.fwd.copy_from_slice(transforms);
    let t0 = Instant::now();
    if let Some(lod) = st.lod.as_mut() {
        lod.select(
            &mut st.blas_of,
            &st.mesh_of,
            &st.two,
            &prep.cam,
            prep.width,
            prep.height,
        );
    }
    st.two.build_tlas(&st.blas_of, &st.hidden);
    let tlas_ms = ms(t0);
    let mut lights_ms = 0.0;
    if emissive_moved {
        let t = Instant::now();
        prep.ltris = build_lights(st, &prep.mats);
        lights_ms = ms(t);
    }
    st.stats.tlas_build_ms = tlas_ms;
    st.stats.lights_ms = lights_ms;
    st.stats.instanced_triangles = st.two.instanced_triangles();
    st.stats.instance_bytes = st.two.instance_bytes();
    prep.last_accel = AccelStats {
        mode: "tlas",
        build_ms: tlas_ms,
        refit_ms: 0.0,
        pack_ms: lights_ms,
        sah: prep.build_sah,
    };
    prep.generation += 1;
    Ok(prep.last_accel)
}

/// Move the camera (LOD levels are re-selected at the next [`set_transforms`]).
pub fn set_camera(prep: &mut Prepared, cam: &FilmCamera) {
    prep.cam = camera::pack_camera(&shift_camera(cam, prep.origin));
    prep.width = cam.resolution[0].max(1);
    prep.height = cam.resolution[1].max(1);
    prep.generation += 1;
}

/// Refits whose SAH exceeds the last full build by this factor rebuild that BLAS (the same
/// limit as the flat path).
pub const REFIT_SAH_LIMIT: f32 = 1.6;

/// Replace the vertex positions (and normals) of mesh `mesh` — a deforming mesh — keeping its
/// topology: the BLAS is refitted, or rebuilt when the refit SAH exceeds [`REFIT_SAH_LIMIT`]
/// times the last build's. Returns `(refit_ms, rebuilt)`.
pub fn deform_mesh(
    prep: &mut Prepared,
    mesh: &MeshData,
    mesh_id: u32,
) -> Result<(f64, bool), RenderError> {
    let Some(st) = prep.inst.as_deref_mut() else {
        return Err(RenderError::InvalidScene(
            "deform_mesh needs a two-level scene".into(),
        ));
    };
    let b = st
        .two
        .blas
        .get_mut(mesh_id as usize)
        .ok_or_else(|| RenderError::InvalidScene(format!("no mesh {mesh_id}")))?;
    if b.tris.len() != mesh.tris.len() {
        return Err(RenderError::InvalidScene(
            "deform_mesh changed the triangle count".into(),
        ));
    }
    let t0 = Instant::now();
    let (recs, bounds, cents, normals) = blas_input(mesh)?;
    let mut bvh = Bvh {
        nodes: std::mem::take(&mut b.nodes),
        prim_idx: std::mem::take(&mut b.prim_idx),
    };
    bvh.refit(&bounds);
    let sah = bvh.sah_cost();
    let rebuilt = sah > REFIT_SAH_LIMIT * b.build_sah;
    if rebuilt {
        *b = blas_from(recs, normals, &bounds, &cents);
        st.stats.blas_rebuilds += 1;
    } else {
        b.tris = bvh.prim_idx.iter().map(|&p| recs[p as usize]).collect();
        b.bounds = Aabb {
            min: bvh.nodes[0].bmin,
            max: bvh.nodes[0].bmax,
        };
        (b.nodes4, b.packs) = crate::accel::tlas::wide_nodes(&bvh.nodes, &b.tris);
        b.nodes = bvh.nodes;
        b.prim_idx = bvh.prim_idx;
        b.enc = normals.iter().map(|n| oct_encode(n.norm())).collect();
        b.normals = normals;
        st.stats.blas_refits += 1;
        st.stats.worst_refit_ratio = st.stats.worst_refit_ratio.max(sah / b.build_sah.max(1e-12));
    }
    let dt = ms(t0);
    st.stats.blas_refit_ms = dt;
    st.blas_generation += 1;
    if let Some(m) = st.meshes.get_mut(mesh_id as usize) {
        m.positions = Arc::clone(&mesh.positions);
        m.normals = mesh.normals.clone();
    }
    if st
        .emissive
        .iter()
        .any(|e| st.mesh_of[e.id as usize] == mesh_id)
    {
        prep.ltris = build_lights(st, &prep.mats);
    }
    let blas_of = st.blas_of.clone();
    let hidden = st.hidden.clone();
    st.two.build_tlas(&blas_of, &hidden);
    prep.generation += 1;
    Ok((dt, rebuilt))
}

/// Prepare a flat frame under `mode` (see [`AccelMode`]).
pub fn prepare_frame(scene: &FrameScene, mode: AccelMode) -> Result<Prepared, RenderError> {
    prepare_frame_at(scene, mode)
}

/// [`prepare_at_camera`] with `f64` instance translations (world positions of each instance's
/// local origin, one per instance, replacing the `f32` translation column of its transform).
/// An `f32` translation is 1 mm at 10 km; these are moved to the camera-relative frame in `f64`
/// and rounded once, so placement near the camera keeps full precision anywhere in a large
/// world. The camera's pose is `f64` already.
pub fn prepare_at_camera_f64(
    scene: &InstancedScene,
    translations: &[[f64; 3]],
) -> Result<Prepared, RenderError> {
    if translations.len() != scene.instances.len() {
        return Err(RenderError::InvalidScene(format!(
            "{} translations for {} instances",
            translations.len(),
            scene.instances.len()
        )));
    }
    let c = render_origin(&scene.camera);
    let mut s = rebase_instanced(scene, c).into_owned();
    for (i, t) in s.instances.iter_mut().zip(translations) {
        for k in 0..3 {
            i.transform.m[k][3] = (t[k] - c[k]) as f32;
        }
    }
    let mut p = prepare_with(&s, Vec::new())?;
    p.origin = c;
    Ok(p)
}

/// [`set_transforms`] with `f64` translations (see [`prepare_at_camera_f64`]).
pub fn set_transforms_f64(
    prep: &mut Prepared,
    transforms: &[Affine],
    translations: &[[f64; 3]],
) -> Result<AccelStats, RenderError> {
    if translations.len() != transforms.len() {
        return Err(RenderError::InvalidScene(
            "one translation per transform".into(),
        ));
    }
    let c = prep.origin;
    let local: Vec<Affine> = transforms
        .iter()
        .zip(translations)
        .map(|(t, x)| {
            let mut t = *t;
            for k in 0..3 {
                // Written relative to the origin here, so `set_transforms` must not shift them
                // again: it runs with a zero origin for this call.
                t.m[k][3] = (x[k] - c[k]) as f32;
            }
            t
        })
        .collect();
    prep.origin = [0.0; 3];
    let r = set_transforms(prep, &local);
    prep.origin = c;
    r
}

/// [`prepare_frame`] rendered around [`render_origin`] of the camera (the renderer's
/// `prepare` uses this); `geo()` then takes rays relative to `Prepared::origin()`.
pub fn prepare_frame_at_camera(
    scene: &FrameScene,
    mode: AccelMode,
) -> Result<Prepared, RenderError> {
    let c = render_origin(&scene.camera);
    let mut p = prepare_frame_at(&rebase_frame(scene, c), mode)?;
    p.origin = c;
    Ok(p)
}

/// Prepare a frame in the coordinates it is given.
fn prepare_frame_at(scene: &FrameScene, mode: AccelMode) -> Result<Prepared, RenderError> {
    if mode == AccelMode::Flat {
        return super::prepare_flat(scene);
    }
    let (is, canon, st) =
        InstancedScene::from_frame_canon(scene, mode != AccelMode::TwoLevelUnique);
    if mode == AccelMode::Auto
        && st.unique_triangles * 2 > st.input_triangles
        && st.input_meshes < AUTO_MIN_MESHES
    {
        return super::prepare_flat(scene);
    }
    let mut p = prepare_with(&is, canon)?;
    if let Some(s) = p.inst.as_deref_mut() {
        s.stats.instances = st.instances;
    }
    Ok(p)
}

/// Advance a two-level [`Prepared`] made by [`prepare_frame`] to a new frame of the same shot:
/// transforms are re-fitted per mesh (rigid or affine motion → TLAS rebuild only); a mesh whose
/// vertices are no longer an affine image of its canonical mesh is treated as deforming (its
/// BLAS refits) when it is the only user of that BLAS, otherwise the frame is prepared afresh.
pub fn update_frame(prep: &mut Prepared, scene: &FrameScene) -> Result<(), RenderError> {
    let origin = prep.origin;
    let moved = rebase_frame(scene, origin);
    let scene: &FrameScene = &moved;
    let Some(st) = prep.inst.as_deref() else {
        return Err(RenderError::InvalidScene(
            "update_frame needs a two-level scene".into(),
        ));
    };
    let rebuild = |prep: &mut Prepared| -> Result<(), RenderError> {
        *prep = prepare_frame_at(scene, AccelMode::TwoLevel)?;
        prep.origin = origin;
        prep.last_accel.mode = "rebuild";
        Ok(())
    };
    if st.canon.is_empty() || scene.meshes.len() != st.mesh_of.len() {
        return rebuild(prep);
    }
    let t0 = Instant::now();
    let mut users = vec![0u32; st.n_meshes];
    for &m in &st.mesh_of {
        users[m as usize] += 1;
    }
    let mut tf = Vec::with_capacity(scene.meshes.len());
    let mut deformed: Vec<(u32, usize)> = Vec::new();
    for (i, m) in scene.meshes.iter().enumerate() {
        let mi = st.mesh_of[i];
        let c = &st.canon[mi as usize];
        if shape_key(m) != c.shape {
            return rebuild(prep);
        }
        let normals = m.normals.as_ref().filter(|n| n.len() == m.positions.len());
        let same = Arc::ptr_eq(&c.positions, &m.positions);
        let fitted = if same {
            Some(Affine::IDENTITY)
        } else {
            fit_verify(
                &c.positions,
                c.anchors,
                &m.positions,
                c.normals.as_deref(),
                normals.map(|n| &**n),
            )
        };
        match fitted {
            Some(t) => tf.push(t),
            None if users[mi as usize] == 1 => {
                deformed.push((mi, i));
                tf.push(Affine::IDENTITY);
            }
            None => return rebuild(prep),
        }
    }
    let fit_ms = ms(t0);
    let mut refit_ms = 0.0;
    let mut rebuilt_any = false;
    for &(mi, i) in &deformed {
        let m = &scene.meshes[i];
        let md = MeshData {
            name: m.name.clone(),
            positions: Arc::clone(&m.positions),
            tris: Arc::clone(&m.tris),
            normals: m.normals.clone().filter(|n| n.len() == m.positions.len()),
            tri_material: Arc::clone(&m.tri_material),
        };
        let (dt, rb) = deform_mesh(prep, &md, mi)?;
        refit_ms += dt;
        rebuilt_any |= rb;
        if let Some(s) = prep.inst.as_deref_mut() {
            s.canon[mi as usize].positions = Arc::clone(&m.positions);
            s.canon[mi as usize].normals = md.normals.clone();
            s.canon[mi as usize].anchors = anchors(&m.positions);
        }
    }
    let mut notes = scene.notes.clone();
    prep.lights = pack_lights(&scene.lights, &mut notes);
    prep.env = V3::from_arr(scene.world.radiance).max(V3::ZERO);
    prep.cam = camera::pack_camera(&scene.camera);
    prep.width = scene.camera.resolution[0].max(1);
    prep.height = scene.camera.resolution[1].max(1);
    prep.frame = scene.frame;
    prep.notes = notes;
    let mut stats = set_transforms(prep, &tf)?;
    stats.refit_ms = refit_ms + fit_ms;
    stats.mode = if rebuilt_any {
        "rebuild"
    } else if deformed.is_empty() {
        "tlas"
    } else {
        "refit"
    };
    prep.last_accel = stats;
    Ok(())
}

/// Equality of two vectors of 3-arrays within an absolute tolerance (for tests and tools).
pub fn max_abs_diff(a: &[[f32; 3]], b: &[[f32; 3]]) -> f32 {
    a.iter()
        .zip(b)
        .map(|(x, y)| {
            (x[0] - y[0])
                .abs()
                .max((x[1] - y[1]).abs())
                .max((x[2] - y[2]).abs())
        })
        .fold(0.0, f32::max)
}

/// `v3` re-export for scene builders in tests.
pub fn p3(x: f32, y: f32, z: f32) -> [f32; 3] {
    v3(x, y, z).arr()
}
