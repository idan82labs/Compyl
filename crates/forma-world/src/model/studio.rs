//! Finals of kernel-built models in Cycles through the fixed `model.build` / `model.render`
//! bridge commands, in the same product studio as `bench/world/modeling/studio_shot.py`.

use std::path::{Path, PathBuf};
use std::time::Duration;

use serde_json::{json, Value};

use super::Model;
use crate::bridge::model::{finish_json, knobs_json, write_mesh_bin};

pub struct FinalOut {
    pub png: PathBuf,
    pub blend: PathBuf,
    pub seconds: f64,
    pub build_seconds: f64,
}

/// Builds the studio scene for `m` in a fresh worker started in `dir` and renders `view`.
pub fn render_final(
    dir: &Path,
    m: &Model,
    view: &str,
    spp: u32,
    res: [u32; 2],
    tag: &str,
) -> Result<FinalOut, String> {
    let t0 = std::time::Instant::now();
    let mut parts = Vec::new();
    for p in &m.parts {
        let rel = format!("model/{}.bin", p.name);
        write_mesh_bin(&p.mesh, m.mpu, &dir.join(&rel))
            .map_err(|e| format!("writing {rel}: {e}"))?;
        let spec = m.info.parts.get(&p.name).and_then(|pi| pi.finish.clone());
        let mut item = json!({"name": p.name, "mesh": rel, "smooth_deg": 35.0});
        match spec.as_ref().and_then(|s| finish_json(s).map(|f| (s, f))) {
            Some((s, f)) => {
                item["finish"] = f;
                item["knobs"] = knobs_json(s);
                item["seed"] = json!(s.seed);
                if let Some(c) = s.color {
                    item["color"] = json!(c);
                }
            }
            None => item["color"] = json!(p.color),
        }
        parts.push(item);
    }
    let mut w = crate::bridge::Worker::from_env(dir).map_err(|e| e.to_string())?;
    let blend = format!("renders/model_{tag}.blend");
    let r = w
        .call_raw(
            "model.build",
            json!({"parts": parts, "save": blend}),
            Some(Duration::from_secs(600)),
        )
        .map_err(|e| e.to_string())?;
    if !r.ok {
        return Err(err_text(
            &r.error.map(|e| format!("{}: {}", e.code, e.message)),
        ));
    }
    let build_seconds = t0.elapsed().as_secs_f64();
    let out = format!("renders/model_{tag}_{view}.png");
    let r = w
        .call_raw(
            "model.render",
            json!({"view": view, "out": out, "spp": spp, "res": res}),
            Some(Duration::from_secs(3600)),
        )
        .map_err(|e| e.to_string())?;
    if !r.ok {
        return Err(err_text(
            &r.error.map(|e| format!("{}: {}", e.code, e.message)),
        ));
    }
    let _ = w.shutdown();
    let secs: Value = r.data["seconds"].clone();
    Ok(FinalOut {
        png: dir.join(out),
        blend: dir.join(blend),
        seconds: secs.as_f64().unwrap_or(0.0),
        build_seconds,
    })
}

fn err_text(e: &Option<String>) -> String {
    e.clone().unwrap_or_else(|| "bridge command failed".into())
}
