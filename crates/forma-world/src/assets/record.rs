//! The sidecar record: every measured fact of one asset, with its provenance, keyed by a
//! content hash. Serialised as JSON (`<library>/<id>.json`); the normalised mesh is stored
//! beside it (`<id>.mesh`, see [`write_mesh`]).

use std::path::Path;

use serde::{Deserialize, Serialize};

use super::priors::ScaleVerdict;
use super::source::MatRef;
use crate::math::V3;
use crate::{Result, WorldError};

pub const RECORD_SCHEMA: &str = "forma.asset/1";
/// Bumped whenever a measurement changes; part of the content hash.
pub const INGEST_VERSION: u32 = 13;

/// How a value was obtained (`exact`, `estimated:<reason>`, `simulated:seed=…`, `source`).
pub type How = String;

/// A scalar fact with its provenance and error bound.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Fact {
    pub value: f64,
    /// ± bound in the same unit (0 when exact up to rounding).
    pub err: f64,
    pub how: How,
    /// One line: how it was measured.
    pub method: String,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct FrameRec {
    /// Up axis of the source file (`y` glTF, `z` scans).
    pub up_from: String,
    /// asset = R_up · source + offset (metres): base centred on the origin, lowest point at 0.
    pub offset: [f64; 3],
    /// Front direction and where it came from.
    pub front: String,
    /// Front direction measured from the shape alone ([`super::front`]).
    #[serde(default)]
    pub front_measured: Option<super::front::FrontRec>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MeshRec {
    pub verts: usize,
    pub tris: usize,
    pub watertight: bool,
    pub boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub overlapping_shells: usize,
    /// `OPEN_MESH`, `NON_MANIFOLD`, `SELF_OVERLAP`, … when not exact.
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub cause: Option<String>,
    /// Edge-connected components after welding.
    pub components: usize,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DimsRec {
    /// Axis-aligned extents in the asset frame (x, y, z), metres, exact.
    pub aabb: [f64; 3],
    /// Upright oriented box: (long, short, height), metres, exact (min-area footprint).
    pub obb: [f64; 3],
    /// Yaw of the long side from +X, degrees.
    pub obb_yaw_deg: f64,
    /// Published dimensions, metres, when the source gives them.
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub source_dims: Option<[f64; 3]>,
    /// Largest difference between sorted measured and sorted published extents, mm.
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub source_dims_diff_mm: Option<f64>,
    /// Connected parts (after welding), largest first, ≤ 8: AABB lo (x, y, z), hi (x, y, z).
    #[serde(default)]
    pub parts: Vec<[f64; 6]>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RestPose {
    /// `default` (as authored) or `p1`, `p2`, ….
    pub name: String,
    /// Unit direction in the asset frame that points down when resting.
    pub down: [f64; 3],
    /// Rotation asset→rest (x, y, z, w), yaw 0.
    pub quat: [f64; 4],
    /// COM height above the support in this pose, metres.
    pub com_height: f64,
    /// Margin of the COM inside the hull facet, metres (quasi-static).
    pub margin: f64,
    /// Tilt after settling from this pose, degrees.
    pub settle_tilt_deg: f64,
    /// Share of seeded drops that came to rest here.
    pub drop_share: f64,
    pub how: How,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RestRec {
    pub poses: Vec<RestPose>,
    pub default_stable: bool,
    /// Tilt allowed after settling for a pose to count as stable, degrees.
    pub tol_deg: f64,
    pub drops: usize,
    pub seed: u64,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SurfaceRec {
    /// `top`, `seat`, `shelf_1`…, `inside`, `surf_1`….
    pub name: String,
    /// Height above the asset base, metres (median of the patch).
    pub height: f64,
    pub area: f64,
    /// Minimum-area rectangle (long, short), metres.
    pub size: [f64; 2],
    /// Centre of that rectangle (x, y) and yaw of its long side, degrees.
    pub center: [f64; 2],
    pub yaw_deg: f64,
    /// Convex outline (x, y), ≤ 16 points, counter-clockwise.
    pub outline: Vec<[f64; 2]>,
    /// Free height above the patch inside the asset (10th percentile), metres; `null` = open.
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub headroom: Option<f64>,
    /// RMS height deviation over the patch, metres.
    pub flat_rms: f64,
    pub load: String,
    pub how: How,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ContainerRec {
    pub name: String,
    /// Litres of liquid held when filled to the rim (under-estimate, see err).
    pub capacity_l: f64,
    pub err_l: f64,
    pub rim_height: f64,
    pub floor_height: f64,
    /// Opening (x size, y size), metres, and its area, m².
    pub opening: [f64; 2],
    pub opening_area: f64,
    pub center: [f64; 2],
    pub how: How,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct GraspRec {
    /// `whole` (fits a hand across `width`) or `handle` (a through-loop in the solid).
    pub kind: String,
    pub width: f64,
    /// Axis across which the hand closes (asset frame).
    pub axis: [f64; 3],
    /// Grasp centre (asset frame).
    pub at: [f64; 3],
    pub how: How,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CollisionRec {
    /// `hull` or `decomposition`.
    pub kind: String,
    /// Convex parts (points in the asset frame, metres, 0.1 mm rounding).
    pub parts: Vec<Vec<[f64; 3]>>,
    /// Max distance of proxy vertices from the mesh surface, metres.
    pub out_err: f64,
    /// Max distance of (sampled) mesh vertices outside the proxy, metres.
    pub in_err: f64,
    /// Proxy volume ÷ solid volume.
    pub volume_ratio: f64,
    pub method: String,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct LodRec {
    pub level: u32,
    pub tris: usize,
    /// Two-sided Hausdorff distance to the full mesh (vertex-sampled), metres.
    pub max_err: f64,
    pub mean_err: f64,
    /// File name in the library (`<id>.lod1.obj`); LOD0 is the source.
    pub file: String,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct FindingRec {
    pub code: String,
    pub value: f64,
    pub limit: f64,
    pub message: String,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct AssetRecord {
    pub schema: String,
    pub id: String,
    pub name: String,
    pub category: String,
    pub source: String,
    pub source_id: String,
    pub licence: String,
    pub tags: Vec<String>,
    /// Main file, relative to the asset's cache folder.
    pub main: String,
    pub content_hash: String,
    pub ingest_version: u32,
    pub frame: FrameRec,
    pub mesh: MeshRec,
    pub dims: DimsRec,
    pub scale: ScaleVerdict,
    pub volume: Fact,
    pub mass: Fact,
    pub com: [f64; 3],
    /// Principal moments about the COM, kg·m², ascending.
    pub inertia: [f64; 3],
    /// Full inertia tensor about the COM, asset axes, kg·m², column-major.
    pub inertia_full: [f64; 9],
    pub rest: RestRec,
    pub surfaces: Vec<SurfaceRec>,
    pub containers: Vec<ContainerRec>,
    pub grasp: Vec<GraspRec>,
    pub collision: CollisionRec,
    pub lods: Vec<LodRec>,
    pub materials: Vec<MatRef>,
    pub findings: Vec<FindingRec>,
    /// Published product mass, kg, when the source has one (not used for `mass`).
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub listing_mass_kg: Option<f64>,
}

impl AssetRecord {
    pub fn height(&self) -> f64 {
        self.dims.aabb[2]
    }
    pub fn surface(&self, name: &str) -> Option<&SurfaceRec> {
        self.surfaces.iter().find(|s| s.name == name)
    }
}

pub fn v3(a: [f64; 3]) -> V3 {
    V3::new(a[0], a[1], a[2])
}

pub fn arr(v: V3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

/// Rounds to `dp` decimals (stable bytes in the sidecar).
pub fn r(x: f64, dp: i32) -> f64 {
    let k = 10f64.powi(dp);
    let y = (x * k).round() / k;
    if y == 0.0 {
        0.0
    } else {
        y
    }
}

pub fn r3(a: [f64; 3], dp: i32) -> [f64; 3] {
    [r(a[0], dp), r(a[1], dp), r(a[2], dp)]
}

pub fn read(path: &Path) -> Result<AssetRecord> {
    let rec: AssetRecord = serde_json::from_slice(&std::fs::read(path)?)?;
    if rec.schema != RECORD_SCHEMA {
        return Err(WorldError::Invalid(format!(
            "{}: schema {:?}",
            path.display(),
            rec.schema
        )));
    }
    Ok(rec)
}

pub fn write(path: &Path, rec: &AssetRecord) -> Result<()> {
    let mut s = serde_json::to_string_pretty(rec)?;
    s.push('\n');
    // Write then rename: readers of a library being re-ingested see the old or the new
    // sidecar, never half of one.
    let tmp = path.with_extension("json.part");
    std::fs::write(&tmp, s)?;
    std::fs::rename(&tmp, path)?;
    Ok(())
}

/// Normalised mesh file: magic `FAM1`, u32 vertex count, u32 triangle count, f64 xyz
/// vertices, u32 indices, all little-endian.
pub fn write_mesh(path: &Path, verts: &[V3], tris: &[[u32; 3]]) -> Result<()> {
    let mut b = Vec::with_capacity(12 + verts.len() * 24 + tris.len() * 12);
    b.extend_from_slice(b"FAM1");
    b.extend_from_slice(&(verts.len() as u32).to_le_bytes());
    b.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for v in verts {
        for c in [v.x, v.y, v.z] {
            b.extend_from_slice(&c.to_le_bytes());
        }
    }
    for t in tris {
        for i in t {
            b.extend_from_slice(&i.to_le_bytes());
        }
    }
    std::fs::write(path, b)?;
    Ok(())
}

pub fn read_mesh(path: &Path) -> Result<(Vec<V3>, Vec<[u32; 3]>)> {
    let b = std::fs::read(path)?;
    let bad = || WorldError::Invalid(format!("{}: bad mesh file", path.display()));
    if b.len() < 12 || &b[..4] != b"FAM1" {
        return Err(bad());
    }
    let u = |at: usize| -> Result<u32> {
        let s = b.get(at..at + 4).ok_or_else(bad)?;
        Ok(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
    };
    let (nv, nt) = (u(4)? as usize, u(8)? as usize);
    if b.len() != 12 + nv * 24 + nt * 12 {
        return Err(bad());
    }
    let f = |at: usize| {
        let mut a = [0u8; 8];
        a.copy_from_slice(&b[at..at + 8]);
        f64::from_le_bytes(a)
    };
    let verts = (0..nv)
        .map(|i| {
            let o = 12 + i * 24;
            V3::new(f(o), f(o + 8), f(o + 16))
        })
        .collect();
    let base = 12 + nv * 24;
    let mut tris = Vec::with_capacity(nt);
    for i in 0..nt {
        let o = base + i * 12;
        tris.push([u(o)?, u(o + 4)?, u(o + 8)?]);
    }
    Ok((verts, tris))
}
