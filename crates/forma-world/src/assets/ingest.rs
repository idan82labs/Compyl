//! Ingest driver: pinned list (`bench/world/assets/assets.lock.json`) + local cache →
//! sidecar records in a library folder. Idempotent: an asset whose content hash (source
//! file hashes + ingest version + manifest fields) matches its sidecar is not re-measured.
//!
//! Library layout (outside the repository): `<lib>/<id>.json` (record), `<id>.mesh`
//! (normalised mesh), `<id>.lod1.obj`, `<id>.lod2.obj`.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::Instant;

use serde::{Deserialize, Serialize};

use super::facts;
use super::lod;
use super::record::{
    self, r, r3, AssetRecord, FindingRec, LodRec, RestRec, INGEST_VERSION, RECORD_SCHEMA,
};
use super::rest;
use super::source::{self, UpAxis};
use crate::bridge::sha256::sha256_hex;
use crate::{Result, WorldError};

/// One pinned file.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct LockFile {
    pub rel: String,
    pub sha256: String,
    pub size: u64,
    pub url: String,
}

/// One pinned entry (models, HDRIs and materials share the shape).
#[derive(Clone, Debug, Deserialize, Serialize)]
pub struct LockEntry {
    pub id: String,
    pub kind: String,
    pub source: String,
    pub source_id: String,
    pub name: String,
    pub category: String,
    #[serde(default)]
    pub tags: Vec<String>,
    #[serde(default)]
    pub licence: String,
    pub main: String,
    pub files: Vec<LockFile>,
    #[serde(default)]
    pub source_dims_m: Option<[f64; 3]>,
    #[serde(default)]
    pub listing_mass_kg: Option<f64>,
    /// Seller's dimensions (length, width, height), metres.
    #[serde(default)]
    pub listing_dims_m: Option<ListingDims>,
}

#[derive(Deserialize)]
struct Lock {
    schema: String,
    entries: Vec<LockEntry>,
}

/// Reads the pinned list.
/// Seller's stated dimensions; any may be missing.
#[derive(Clone, Debug, Default, Deserialize, Serialize)]
pub struct ListingDims {
    pub length: Option<f64>,
    pub width: Option<f64>,
    pub height: Option<f64>,
}

pub fn read_lock(path: &Path) -> Result<Vec<LockEntry>> {
    let l: Lock = serde_json::from_slice(&std::fs::read(path)?)?;
    if l.schema != "forma.assets.lock/1" {
        return Err(WorldError::Invalid(format!("lock schema {}", l.schema)));
    }
    Ok(l.entries)
}

/// Folder of an entry in the cache.
pub fn entry_dir(cache: &Path, e: &LockEntry) -> PathBuf {
    let sub = match e.kind.as_str() {
        "hdri" => "hdris",
        "material" => "materials",
        _ => "models",
    };
    cache.join(sub).join(&e.id)
}

/// Up axis by source convention.
pub fn up_axis(e: &LockEntry) -> UpAxis {
    if e.main.ends_with(".obj") {
        UpAxis::Z
    } else {
        UpAxis::Y
    }
}

/// Content hash of an entry's inputs.
pub fn content_hash(e: &LockEntry) -> String {
    let mut s = format!(
        "{}|v{}|{}|{}|{}|{:?}|",
        RECORD_SCHEMA,
        INGEST_VERSION,
        e.id,
        e.category,
        e.main,
        up_axis(e)
    );
    let mut files: Vec<&LockFile> = e.files.iter().collect();
    files.sort_by(|a, b| a.rel.cmp(&b.rel));
    for f in files {
        s.push_str(&f.rel);
        s.push('=');
        s.push_str(&f.sha256);
        s.push('|');
    }
    sha256_hex(s.as_bytes())
}

/// Result line for one asset.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct IngestRow {
    pub id: String,
    pub category: String,
    pub ok: bool,
    pub cached: bool,
    #[serde(skip_serializing_if = "Option::is_none", default)]
    pub error: Option<String>,
    pub verdict: String,
    pub watertight: bool,
    pub volume_how: String,
    pub tris: usize,
    pub default_stable: bool,
    pub poses: usize,
    pub surfaces: usize,
    pub containers: usize,
    pub ms: f64,
}

/// A measured asset: record, normalised mesh and LOD meshes.
pub struct Measured {
    pub rec: AssetRecord,
    pub verts: Vec<crate::math::V3>,
    pub tris: Vec<[u32; 3]>,
    pub lods: Vec<lod::Lod>,
}

/// Measures one asset from its files.
pub fn measure(cache: &Path, e: &LockEntry) -> Result<Measured> {
    let dir = entry_dir(cache, e);
    let src = source::load(&dir.join(&e.main))?;
    let up = up_axis(e);
    let (verts, tris, mut frame) = facts::normalise(&src, up)
        .ok_or_else(|| WorldError::Invalid(format!("{}: empty geometry", e.id)))?;
    let (g, mrec) = facts::geometry(verts, tris)
        .ok_or_else(|| WorldError::Invalid(format!("{}: degenerate geometry", e.id)))?;
    frame.front_measured = Some(super::front::front(&g.grid));
    let dims = facts::dims(&g, e.source_dims_m);
    let containers = facts::containers(&g);
    let surfaces = facts::surfaces(&g, &e.category, &containers);
    let listing = e
        .listing_dims_m
        .as_ref()
        .map(|l| [l.length, l.width, l.height]);
    let scale = facts::scale(&e.category, &e.name, &e.tags, &dims, listing, &surfaces);
    let collision = facts::collision(&g);
    let mut words: Vec<String> = e.tags.iter().map(|t| t.to_lowercase()).collect();
    words.push(e.name.to_lowercase());
    let (volume, mass, inertia, rho) =
        facts::mass_facts(&g, &e.category, &words, &collision, !containers.is_empty());
    let it = g.inertia_unit * rho;
    let grasp = facts::grasp(&g, &dims, &e.category, mass.value);
    // Materials: texture paths relative to the asset folder.
    let main_dir = Path::new(&e.main)
        .parent()
        .map(|p| p.to_string_lossy().replace('\\', "/"))
        .unwrap_or_default();
    let materials = src
        .materials
        .iter()
        .map(|m| {
            let mut m = m.clone();
            for p in [
                &mut m.color_map,
                &mut m.normal_map,
                &mut m.metal_rough_map,
                &mut m.occlusion_map,
                &mut m.emissive_map,
            ]
            .into_iter()
            .flatten()
            {
                if !p.starts_with("embedded:") && !main_dir.is_empty() {
                    *p = format!("{main_dir}/{p}");
                }
            }
            m
        })
        .collect();
    let mut findings = Vec::new();
    if let (Some(sd), Some(diff)) = (e.source_dims_m, dims.source_dims_diff_mm) {
        let smax = sd.iter().fold(0.0f64, |a, &b| a.max(b));
        let mmax = dims.aabb.iter().fold(0.0f64, |a, &b| a.max(b));
        if diff > 0.05 * smax * 1000.0 && smax > 0.0 {
            findings.push(FindingRec {
                code: "SOURCE_DIMS_DISAGREE".into(),
                value: diff,
                limit: 0.05 * smax * 1000.0,
                message: format!(
                    "mesh is {mmax:.3} m, publisher states {smax:.3} m (x{:.3})",
                    smax / mmax.max(1e-9)
                ),
            });
        }
    }
    if scale.verdict == "wrong_scale" || scale.verdict == "out_of_prior" {
        findings.push(FindingRec {
            code: "SCALE_SUSPECT".into(),
            value: scale.measured_m,
            limit: scale.hi,
            message: format!(
                "{} {:.3} m outside {}..{} m for {}{}",
                match scale.dim {
                    Some(super::priors::Dim::Height) => "height",
                    _ => "size",
                },
                scale.measured_m,
                scale.lo,
                scale.hi,
                e.category,
                scale
                    .likely_factor
                    .as_ref()
                    .map(|f| format!(" (x{} fits: {})", f.0, f.1))
                    .unwrap_or_default()
            ),
        });
    }
    if !g.exact {
        findings.push(FindingRec {
            code: "VOLUME_PROXY".into(),
            value: volume.err,
            limit: 0.0,
            message: format!(
                "{}: volume from voxel solid, +-{:.2} L",
                mrec.cause.clone().unwrap_or_default(),
                volume.err * 1000.0
            ),
        });
    }
    let mut rec = AssetRecord {
        schema: RECORD_SCHEMA.into(),
        id: e.id.clone(),
        name: e.name.clone(),
        category: e.category.clone(),
        source: e.source.clone(),
        source_id: e.source_id.clone(),
        licence: e.licence.clone(),
        tags: e.tags.clone(),
        main: e.main.clone(),
        content_hash: content_hash(e),
        ingest_version: INGEST_VERSION,
        frame,
        mesh: mrec,
        dims,
        scale,
        volume,
        mass,
        com: r3(record::arr(g.com), 5),
        inertia,
        inertia_full: {
            let c = it.to_cols_array();
            [
                r(c[0], 7),
                r(c[1], 7),
                r(c[2], 7),
                r(c[3], 7),
                r(c[4], 7),
                r(c[5], 7),
                r(c[6], 7),
                r(c[7], 7),
                r(c[8], 7),
            ]
        },
        rest: RestRec::default(),
        surfaces,
        containers,
        grasp,
        collision,
        lods: Vec::new(),
        materials,
        findings,
        listing_mass_kg: e.listing_mass_kg,
    };
    let hull = crate::world::mass::hull_integrals(&g.verts)
        .map(|h| h.1)
        .unwrap_or_else(|| g.verts.clone());
    rec.rest = rest::rest_poses(&rec, &hull);
    if !rec.rest.default_stable {
        let tilt = rec.rest.poses.first().map_or(0.0, |p| p.settle_tilt_deg);
        rec.findings.push(FindingRec {
            code: "DEFAULT_POSE_UNSTABLE".into(),
            value: tilt,
            limit: rest::TOL_DEG,
            message: if tilt <= 10.0 {
                format!("as-authored pose rocks {tilt:.1} deg onto a resting pose (uneven base)")
            } else {
                format!(
                    "as-authored pose tips {tilt:.0} deg when released (hangs, leans or needs support)"
                )
            },
        });
    }
    // LOD chain (files written by the caller).
    let mut lods = Vec::new();
    for (level, share) in [(1u32, 0.25), (2, 0.06)] {
        if let Some(l) = lod::simplify(&g.verts, &g.tris, &g.mesh, share) {
            rec.lods.push(LodRec {
                level,
                tris: l.tris.len(),
                max_err: r(l.max_err, 5),
                mean_err: r(l.mean_err, 6),
                file: format!("{}.lod{level}.obj", e.id),
            });
            lods.push(l);
        }
    }
    Ok(Measured {
        rec,
        verts: g.verts,
        tris: g.tris,
        lods,
    })
}

/// Ingests one entry into `lib`, skipping it when its sidecar is current.
pub fn ingest_one(cache: &Path, lib: &Path, e: &LockEntry, force: bool) -> IngestRow {
    let t0 = Instant::now();
    let side = lib.join(format!("{}.json", e.id));
    let mut row = IngestRow {
        id: e.id.clone(),
        category: e.category.clone(),
        ..Default::default()
    };
    let fill = |row: &mut IngestRow, rec: &AssetRecord| {
        row.ok = true;
        row.verdict = rec.scale.verdict.clone();
        row.watertight = rec.mesh.watertight && rec.mesh.overlapping_shells == 0;
        row.volume_how = rec.volume.how.clone();
        row.tris = rec.mesh.tris;
        row.default_stable = rec.rest.default_stable;
        row.poses = rec.rest.poses.len();
        row.surfaces = rec.surfaces.len();
        row.containers = rec.containers.len();
    };
    if !force {
        if let Ok(old) = record::read(&side) {
            if old.content_hash == content_hash(e) && lib.join(format!("{}.mesh", e.id)).exists() {
                fill(&mut row, &old);
                row.cached = true;
                row.ms = t0.elapsed().as_secs_f64() * 1000.0;
                return row;
            }
        }
    }
    let res = std::panic::catch_unwind(|| measure(cache, e));
    match res {
        Ok(Ok(m)) => {
            let rec = &m.rec;
            let w = (|| -> Result<()> {
                record::write_mesh(&lib.join(format!("{}.mesh", e.id)), &m.verts, &m.tris)?;
                for (l, mesh) in rec.lods.iter().zip(&m.lods) {
                    std::fs::write(lib.join(&l.file), lod::obj_text(&mesh.verts, &mesh.tris))?;
                }
                record::write(&side, rec)
            })();
            match w {
                Ok(()) => fill(&mut row, rec),
                Err(x) => row.error = Some(format!("write: {x}")),
            }
        }
        Ok(Err(x)) => row.error = Some(x.to_string()),
        Err(_) => row.error = Some("PANIC during measurement".into()),
    }
    row.ms = t0.elapsed().as_secs_f64() * 1000.0;
    row
}

/// Ingests every model entry of the lock with `threads` workers. Rows come back in lock
/// order whatever the thread count.
pub fn ingest_all(
    cache: &Path,
    lib: &Path,
    entries: &[LockEntry],
    threads: usize,
    force: bool,
) -> Result<Vec<IngestRow>> {
    std::fs::create_dir_all(lib)?;
    let models: Vec<&LockEntry> = entries.iter().filter(|e| e.kind == "model").collect();
    let next = AtomicUsize::new(0);
    let rows = Mutex::new(vec![IngestRow::default(); models.len()]);
    std::thread::scope(|s| {
        for _ in 0..threads.max(1) {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::SeqCst);
                if i >= models.len() {
                    break;
                }
                let row = ingest_one(cache, lib, models[i], force);
                if let Ok(mut r) = rows.lock() {
                    r[i] = row;
                }
            });
        }
    });
    rows.into_inner()
        .map_err(|_| WorldError::Invalid("ingest worker panicked".into()))
}
