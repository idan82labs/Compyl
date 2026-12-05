//! `forma-studio doctor`: what this machine can render with, and how fast.
//!
//! Reports the wgpu adapters (real hardware or software emulation), whether hardware ray
//! queries are available, which backend `Auto` picks and why (a software adapter is never
//! picked: the CPU backend beats a GPU emulated on the same cores), whether Blender and
//! ffmpeg are found, whether OIDN is compiled in, and a 2-second path-tracing benchmark
//! (Mrays/s) on the backend `Auto` picked. `--json` prints one JSON object instead.

use std::time::Duration;

use forma_render::diag::loadavg_1m;
use forma_render::{scenes, Backend, Denoise, RenderSettings, Renderer, Tier};
use serde_json::{json, Value};

/// Benchmark length in seconds.
pub const BENCH_S: f64 = 2.0;

fn adapters() -> Vec<Value> {
    #[cfg(feature = "gpu")]
    {
        let cfg = forma_render::RendererConfig::from_env();
        forma_render::gpu::adapter_report(&cfg)
            .iter()
            .map(|a| {
                json!({"name": a.name, "device_type": a.device_type, "api": a.api,
                       "driver": a.driver, "software": a.software,
                       "compute": a.compute_shaders, "ray_query": a.ray_query,
                       "usable": a.usable.is_ok(),
                       "unusable_reason": a.usable.as_ref().err()})
            })
            .collect()
    }
    #[cfg(not(feature = "gpu"))]
    {
        Vec::new()
    }
}

fn blender() -> Value {
    let get = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty());
    let (var, path) = match (get("FORMA_BLENDER"), get("FORMA_BLENDER_PY")) {
        (Some(b), _) => ("FORMA_BLENDER", b),
        (None, Some(p)) => ("FORMA_BLENDER_PY", p),
        (None, None) => {
            return json!({"found": false,
                          "reason": "set FORMA_BLENDER (a Blender binary) or FORMA_BLENDER_PY (a Python with bpy)"})
        }
    };
    let p = std::path::PathBuf::from(&path);
    json!({"found": p.is_file(), "via": var, "path": p.to_string_lossy()})
}

/// The doctor report as JSON.
pub fn report(bench_s: f64) -> Value {
    let ads = adapters();
    let rq = ads.iter().any(|a| a["ray_query"] == json!(true));
    let hw: Vec<&Value> = ads
        .iter()
        .filter(|a| a["software"] == json!(false))
        .collect();
    let auto = Renderer::new(Backend::Auto);
    let (auto_backend, auto_adapter, why) = match &auto {
        Ok(r) => {
            let i = r.info();
            let why = match (&i.fallback_reason, i.backend) {
                (_, "gpu-ray-query") => "hardware ray query available".to_string(),
                (None, "gpu") => "GPU compute adapter available".to_string(),
                (Some(f), "gpu") => format!("GPU compute; {f}"),
                (_, _) if !ads.is_empty() && hw.is_empty() => format!(
                    "every adapter found is software ({}); the CPU backend is faster than a GPU emulated on the same cores",
                    ads.iter()
                        .filter_map(|a| a["name"].as_str())
                        .collect::<Vec<_>>()
                        .join(", ")
                ),
                (Some(f), _) => f.clone(),
                (None, _) => "no GPU backend compiled in".to_string(),
            };
            (i.backend.to_string(), i.adapter.clone(), why)
        }
        Err(e) => ("none".to_string(), None, e.to_string()),
    };
    let ff = crate::job::ffmpeg();
    let mut bench = json!(null);
    if bench_s > 0.0 {
        if let Ok(r) = &auto {
            let scene = scenes::character(320, 180, 0.0);
            let mut s = RenderSettings::tier(Tier::Preview);
            s.spp = 1 << 16;
            s.denoise = Denoise::None;
            s.time_budget = Some(Duration::from_secs_f64(bench_s));
            let load = loadavg_1m();
            if let Ok(p) = r.prepare(&scene) {
                if let Ok(o) = r.render(&p, &s) {
                    bench = json!({"scene": "character 320x180 (239k triangles)",
                                   "backend": o.diagnostics.backend,
                                   "seconds": o.diagnostics.render_s, "spp": o.spp,
                                   "mrays_per_s": o.diagnostics.mrays_per_s,
                                   "loadavg_1m": load});
                }
            }
        }
    }
    json!({
        "tool": concat!("forma-studio ", env!("CARGO_PKG_VERSION")),
        "adapters": ads,
        "hardware_adapters": hw.len(),
        "ray_query_available": rq,
        "auto": {"backend": auto_backend, "adapter": auto_adapter, "why": why},
        "blender": blender(),
        "ffmpeg": {"found": ff.is_some(), "path": ff.map(|p| p.to_string_lossy().to_string())},
        "oidn": cfg!(feature = "oidn"),
        "final_spp": crate::engine::final_spp(),
        "cpu_threads": std::thread::available_parallelism().map(|n| n.get()).unwrap_or(1),
        "benchmark": bench,
    })
}

/// The report as text, one fact per line.
pub fn text(r: &Value) -> String {
    let mut t = format!("DOCTOR {}\n", r["tool"].as_str().unwrap_or("forma-studio"));
    let ads = r["adapters"].as_array().cloned().unwrap_or_default();
    if ads.is_empty() {
        t.push_str(" gpu adapters: none found\n");
    }
    for a in &ads {
        t.push_str(&format!(
            " adapter {} ({} {}): {}, compute {}, ray query {}{}\n",
            a["name"].as_str().unwrap_or("?"),
            a["device_type"].as_str().unwrap_or("?"),
            a["api"].as_str().unwrap_or("?"),
            if a["software"] == json!(true) {
                "SOFTWARE (emulated on the CPU)"
            } else {
                "hardware"
            },
            if a["compute"] == json!(true) {
                "yes"
            } else {
                "no"
            },
            if a["ray_query"] == json!(true) {
                "yes"
            } else {
                "no"
            },
            a["unusable_reason"]
                .as_str()
                .map_or(String::new(), |x| format!(", unusable: {x}"))
        ));
    }
    t.push_str(&format!(
        " ray query: {}\n",
        if r["ray_query_available"] == json!(true) {
            "available"
        } else {
            "not available"
        }
    ));
    t.push_str(&format!(
        " auto backend: {}{} because {}\n",
        crate::engine::backend_label(r["auto"]["backend"].as_str().unwrap_or("cpu")),
        r["auto"]["adapter"]
            .as_str()
            .map_or(String::new(), |a| format!(" on {a}")),
        r["auto"]["why"].as_str().unwrap_or("?")
    ));
    let b = &r["blender"];
    t.push_str(&if b["found"] == json!(true) {
        format!(
            " blender: found ({}={})\n",
            b["via"].as_str().unwrap_or("?"),
            b["path"].as_str().unwrap_or("?")
        )
    } else {
        format!(
            " blender: NOT found ({}); renderer=blender and the bridge are unavailable\n",
            b["reason"].as_str().or(b["path"].as_str()).unwrap_or("?")
        )
    });
    t.push_str(&match r["ffmpeg"]["path"].as_str() {
        Some(p) => format!(" ffmpeg: {p}\n"),
        None => " ffmpeg: NOT found; finals stay PNG sequences\n".into(),
    });
    t.push_str(&format!(
        " oidn: {}; engine finals use {} spp\n",
        if r["oidn"] == json!(true) {
            "compiled in"
        } else {
            "not compiled in (no denoiser for finals)"
        },
        r["final_spp"]
    ));
    let bench = &r["benchmark"];
    if bench.is_null() {
        t.push_str(" benchmark: not run\n");
    } else {
        t.push_str(&format!(
            " benchmark: {:.2} Mrays/s on {} ({}, {} spp in {:.2} s, {} threads, load {})\n",
            bench["mrays_per_s"].as_f64().unwrap_or(0.0),
            crate::engine::backend_label(bench["backend"].as_str().unwrap_or("cpu")),
            bench["scene"].as_str().unwrap_or("?"),
            bench["spp"],
            bench["seconds"].as_f64().unwrap_or(0.0),
            r["cpu_threads"],
            bench["loadavg_1m"]
                .as_f64()
                .map_or("?".into(), |l| format!("{l:.1}"))
        ));
    }
    t
}
