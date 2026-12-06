//! Assembly package (`forma.asmbake/1`) for the fixed command `assembly.push`.
//!
//! A package is a directory with `asm.json` and one buffer `asm.bin` (little-endian,
//! 8-byte aligned arrays, size and sha256 recorded):
//!
//! * `meshes[]` — unique meshes: `positions` `<f4 [n,3]` (m, part frame) and `triangles`
//!   `<i4 [m,3]`. Every object of a part points at the same mesh (shared mesh data).
//! * `materials[]` — `name`, `finish` (named finish or null), `color` (linear RGB),
//!   `metallic`, `roughness`.
//! * `objects[]` — `name`, `mesh`, `material`, `track` (index into the track arrays, or
//!   null for static objects, whose mesh is already in world coordinates).
//! * `tracks` — `frames` `<i4 [F]`, `location` `<f4 [K,F,3]` (m), `rotation` `<f4 [K,F,4]`
//!   (w, x, y, z, sign-continuous), `scale` `<f4 [K,F,3]` (local; springs scale along z).
//!
//! Single precision is what Blender stores in meshes and F-curves anyway (positions to
//! 0.03 µm at 0.5 m). The checker manifest `assembly.json` is written beside the package.

use std::path::{Path, PathBuf};

use serde_json::{json, Value};

use super::schema::BufRef;
use super::sha256::sha256_hex;
use super::worker::{CallError, Reply, ReplyError, Worker};
use crate::assembly::export::Baked;
use crate::{Result, WorldError};

pub const SCHEMA: &str = "forma.asmbake/1";

struct Buf {
    name: String,
    bytes: Vec<u8>,
}

impl Buf {
    fn align(&mut self) -> u64 {
        while !self.bytes.len().is_multiple_of(8) {
            self.bytes.push(0);
        }
        self.bytes.len() as u64
    }
    fn f32s(&mut self, v: impl Iterator<Item = f64>, shape: Vec<u64>) -> BufRef {
        let offset = self.align();
        for x in v {
            self.bytes.extend_from_slice(&(x as f32).to_le_bytes());
        }
        BufRef {
            buf: self.name.clone(),
            offset,
            dtype: "<f4".into(),
            shape,
        }
    }
    fn i32s(&mut self, v: impl Iterator<Item = i32>, shape: Vec<u64>) -> BufRef {
        let offset = self.align();
        for x in v {
            self.bytes.extend_from_slice(&x.to_le_bytes());
        }
        BufRef {
            buf: self.name.clone(),
            offset,
            dtype: "<i4".into(),
            shape,
        }
    }
}

fn r(b: &BufRef) -> Value {
    json!({"buf": b.buf, "offset": b.offset, "dtype": b.dtype, "shape": b.shape})
}

/// What was written.
#[derive(Clone, Debug)]
pub struct PackageInfo {
    pub dir: PathBuf,
    pub manifest_sha256: String,
    pub bytes: u64,
}

/// Writes `dir/asm.json` + `dir/asm.bin`, and `dir/assembly.json` (the checker manifest)
/// when `manifest` is given.
pub fn write_package(dir: &Path, baked: &Baked, manifest: Option<&Value>) -> Result<PackageInfo> {
    std::fs::create_dir_all(dir)?;
    let mut w = Buf {
        name: "asm.bin".into(),
        bytes: Vec::new(),
    };
    let mut meshes = Vec::new();
    for m in &baked.meshes {
        let v = &m.mesh.verts;
        if v.iter().any(|p| !p.is_finite()) {
            return Err(WorldError::Invalid(format!(
                "mesh {} has a non-finite vertex",
                m.name
            )));
        }
        if m.mesh.tris.iter().flatten().any(|&i| i as usize >= v.len()) {
            return Err(WorldError::Invalid(format!(
                "mesh {} has an index out of range",
                m.name
            )));
        }
        let pos = w.f32s(
            v.iter().flat_map(|p| [p.x, p.y, p.z]),
            vec![v.len() as u64, 3],
        );
        let tri = w.i32s(
            m.mesh.tris.iter().flatten().map(|&i| i as i32),
            vec![m.mesh.tris.len() as u64, 3],
        );
        meshes.push(json!({"name": m.name, "positions": r(&pos), "triangles": r(&tri)}));
    }
    let materials: Vec<Value> = baked
        .materials
        .iter()
        .map(|m| {
            json!({"name": m.name, "finish": m.finish, "color": m.look.color,
                   "metallic": m.look.metallic, "roughness": m.look.roughness})
        })
        .collect();
    let objects: Vec<Value> = baked
        .objects
        .iter()
        .map(|o| json!({"name": o.name, "mesh": o.mesh, "material": o.material, "track": o.track}))
        .collect();
    let (k, f) = (baked.tracks.len() as u64, baked.frames.len() as u64);
    for t in &baked.tracks {
        if t.loc.len() as u64 != f || t.rot.len() as u64 != f || t.scale.len() as u64 != f {
            return Err(WorldError::Invalid("track frame count mismatch".into()));
        }
    }
    let frames = w.i32s(baked.frames.iter().copied(), vec![f]);
    let loc = w.f32s(
        baked
            .tracks
            .iter()
            .flat_map(|t| t.loc.iter().flatten().copied()),
        vec![k, f, 3],
    );
    let rot = w.f32s(
        baked
            .tracks
            .iter()
            .flat_map(|t| t.rot.iter().flatten().copied()),
        vec![k, f, 4],
    );
    let scale = w.f32s(
        baked
            .tracks
            .iter()
            .flat_map(|t| t.scale.iter().flatten().copied()),
        vec![k, f, 3],
    );
    w.align();
    std::fs::write(dir.join(&w.name), &w.bytes)?;
    let doc = json!({
        "schema": SCHEMA,
        "name": baked.name,
        "fps": baked.fps,
        "meshes": meshes,
        "materials": materials,
        "objects": objects,
        "tracks": {"frames": r(&frames), "location": r(&loc), "rotation": r(&rot), "scale": r(&scale)},
        "buffers": [{"name": w.name, "bytes": w.bytes.len(), "sha256": sha256_hex(&w.bytes)}],
    });
    let text = serde_json::to_string_pretty(&doc)
        .map_err(|e| WorldError::Invalid(format!("asm.json: {e}")))?;
    std::fs::write(dir.join("asm.json"), &text)?;
    if let Some(m) = manifest {
        let t = serde_json::to_string_pretty(m)
            .map_err(|e| WorldError::Invalid(format!("assembly.json: {e}")))?;
        std::fs::write(dir.join("assembly.json"), t)?;
    }
    Ok(PackageInfo {
        dir: dir.to_path_buf(),
        manifest_sha256: sha256_hex(text.as_bytes()),
        bytes: (w.bytes.len() + text.len()) as u64,
    })
}

/// `assembly.push` of a package directory (relative to the job dir). `extra`: `collection`,
/// `empty_scene` (start from an empty scene; refused when a file is open), `set_frames`,
/// `blend` and `glb` (output paths inside the job dir).
pub fn push(
    worker: &mut Worker,
    package: &str,
    extra: Value,
) -> std::result::Result<Reply, CallError> {
    let mut args = json!({"package": package});
    if let (Some(a), Value::Object(e)) = (args.as_object_mut(), extra) {
        for (k, v) in e {
            a.insert(k, v);
        }
    }
    let r = worker.call_raw(
        "assembly.push",
        args,
        Some(std::time::Duration::from_secs(3600)),
    )?;
    if r.ok {
        return Ok(r);
    }
    let e = r.error.unwrap_or(ReplyError {
        code: "UNKNOWN".into(),
        message: "error reply without details".into(),
        retryable: false,
        details: None,
    });
    Err(CallError::Command {
        cmd: "assembly.push".into(),
        code: e.code,
        message: e.message,
        retryable: e.retryable,
        details: e.details,
    })
}
