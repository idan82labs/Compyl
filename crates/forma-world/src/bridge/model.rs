//! Payload for the fixed `model.build` / `model.render` bridge commands: one binary mesh
//! per part (metres) and the finish's numeric parameters from `forma_core::finishes`.
//! Blender builds the node graphs (`blender/forma_bridge/finishes.py`); nothing the agent
//! wrote is sent as code.

use std::io::Write;
use std::path::Path;

use forma_core::finishes::{find, Grain, Process};
use forma_core::model::FinishSpec;
use forma_core::PolyMesh;
use serde_json::{json, Value};

/// Writes `mesh` (scaled to metres by `mpu`) as `u32 nv, u32 nt, f32 xyz…, u32 tri…`.
pub fn write_mesh_bin(mesh: &PolyMesh, mpu: f64, path: &Path) -> std::io::Result<()> {
    let mut tris: Vec<[u32; 3]> = Vec::new();
    let mut verts: Vec<[f32; 3]> = mesh
        .verts
        .iter()
        .map(|v| [(v.x * mpu) as f32, (v.y * mpu) as f32, (v.z * mpu) as f32])
        .collect();
    for f in &mesh.faces {
        let n = f.verts.len();
        if n < 3 {
            continue;
        }
        if n == 3 {
            tris.push([f.verts[0] as u32, f.verts[1] as u32, f.verts[2] as u32]);
            continue;
        }
        // Centre fan (as the analysis does): valid for the kernel's star-shaped faces.
        let c = f
            .verts
            .iter()
            .fold(forma_core::math::Vec3::ZERO, |s, &v| s + mesh.verts[v])
            * (1.0 / n as f64);
        let ci = verts.len() as u32;
        verts.push([(c.x * mpu) as f32, (c.y * mpu) as f32, (c.z * mpu) as f32]);
        for i in 0..n {
            tris.push([ci, f.verts[i] as u32, f.verts[(i + 1) % n] as u32]);
        }
    }
    if let Some(d) = path.parent() {
        std::fs::create_dir_all(d)?;
    }
    let mut out = std::io::BufWriter::new(std::fs::File::create(path)?);
    out.write_all(&(verts.len() as u32).to_le_bytes())?;
    out.write_all(&(tris.len() as u32).to_le_bytes())?;
    for v in &verts {
        for c in v {
            out.write_all(&c.to_le_bytes())?;
        }
    }
    for t in &tris {
        for i in t {
            out.write_all(&i.to_le_bytes())?;
        }
    }
    out.flush()
}

/// The finish fields `model.build` accepts (schema in `finishes.check_finish`).
pub fn finish_json(spec: &FinishSpec) -> Option<Value> {
    let f = find(&spec.name)?;
    let grain = match f.grain {
        Grain::None => "none",
        Grain::Linear => "linear",
        Grain::Circular => "circular",
        Grain::Wood => "wood",
    };
    let process = match f.process {
        Process::Painted => "painted",
        p => p.name(),
    };
    let mut v = json!({
        "name": f.name,
        "base_color": f.base_color,
        "metallic": f.metallic,
        "roughness": f.roughness,
        "roughness_span": [f.roughness_span.0, f.roughness_span.1],
        "ior": f.ior,
        "transmission": f.transmission,
        "coat": f.coat,
        "grain": grain,
        "process": process,
        "edge_radius_m": f.edge_radius_mm * 0.001,
    });
    if f.knobs.iter().any(|k| k.0 == "pits") {
        v["pits"] = json!(f.knobs.iter().find(|k| k.0 == "pits").map(|k| k.1));
    }
    Some(v)
}

/// Knob values with the finish's defaults filled in.
pub fn knobs_json(spec: &FinishSpec) -> Value {
    let mut m = serde_json::Map::new();
    if let Some(f) = find(&spec.name) {
        for k in f
            .knobs
            .iter()
            .chain(forma_core::finishes::COMMON_KNOBS.iter())
        {
            m.insert(k.0.to_string(), json!(k.1));
        }
    }
    for (k, v) in &spec.knobs {
        m.insert(k.clone(), json!(v));
    }
    Value::Object(m)
}
