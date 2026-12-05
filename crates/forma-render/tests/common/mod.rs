//! Shared test helpers: gating of slow / external tests, the Cycles reference cache, settings.
#![allow(dead_code, reason = "each test crate uses a subset of these helpers")]

use forma_render::{Denoise, RenderOutput, RenderSettings, Renderer, Tier};
use forma_world::film::FrameScene;
use std::path::{Path, PathBuf};
use std::process::Command;

/// Slow tests run in release builds, or in debug with `FORMA_RENDER_HEAVY=1`.
pub fn heavy(name: &str) -> bool {
    let on = !cfg!(debug_assertions) || std::env::var("FORMA_RENDER_HEAVY").is_ok_and(|v| v == "1");
    if !on {
        println!("SKIP {name}: slow in debug builds (run with --release or FORMA_RENDER_HEAVY=1)");
    }
    on
}

/// Nightly-scale tests (thousands of spp at 640×360) need `FORMA_RENDER_NIGHTLY=1`.
pub fn nightly(name: &str) -> bool {
    let on = std::env::var("FORMA_RENDER_NIGHTLY").is_ok_and(|v| v == "1");
    if !on {
        println!(
            "SKIP {name}: nightly-scale test (set FORMA_RENDER_NIGHTLY=1, run with --release)"
        );
    }
    on && heavy(name)
}

/// Python interpreter with `bpy`, from `FORMA_BLENDER_PY`.
pub fn blender_py(name: &str) -> Option<String> {
    match std::env::var("FORMA_BLENDER_PY") {
        Ok(p) if !p.is_empty() => Some(p),
        _ => {
            println!("SKIP {name}: FORMA_BLENDER_PY (a Python with bpy) is not set");
            None
        }
    }
}

pub fn cache_dir() -> PathBuf {
    let d = std::env::var("FORMA_RENDER_CACHE")
        .map(PathBuf::from)
        .unwrap_or_else(|_| PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("forma-render-cache"));
    std::fs::create_dir_all(&d).expect("cache dir");
    d
}

pub fn tool(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tools")
        .join(name)
}

/// A Cycles render of `scene`, cached under [`cache_dir`] by a hash of the exported scene,
/// the arguments and the reference script. Returns linear RGB rows (top row first).
pub fn cycles_ref(py: &str, scene: &FrameScene, args: &[&str]) -> Vec<[f32; 3]> {
    let script = std::fs::read(tool("cycles_ref.py")).expect("cycles_ref.py");
    let (json, bin) = forma_render::export::to_bytes(scene);
    let joined = args.join(" ");
    let h = forma_render::export::fnv1a(&[json.as_bytes(), &bin, joined.as_bytes(), &script]);
    let dir = cache_dir();
    let pfm = dir.join(format!("cycles_{h:016x}.pfm"));
    if !pfm.exists() {
        let ex = dir.join(format!("export_{h:016x}"));
        forma_render::export::write(scene, &ex).expect("export");
        let t = std::time::Instant::now();
        let out = Command::new(py)
            .arg(tool("cycles_ref.py"))
            .arg("render")
            .arg(&ex)
            .arg(&pfm)
            .args(args)
            .output()
            .expect("run cycles_ref.py");
        assert!(
            out.status.success(),
            "cycles_ref.py failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        let line = String::from_utf8_lossy(&out.stdout)
            .lines()
            .rfind(|l| l.starts_with('{'))
            .unwrap_or("")
            .to_string();
        println!(
            "cycles reference {h:016x} rendered in {:.1}s: {line}",
            t.elapsed().as_secs_f64()
        );
        let _ = std::fs::remove_dir_all(&ex);
    } else {
        println!("cycles reference {h:016x}: cached");
    }
    let (_, _, px) = forma_render::output::pfm::read_pfm(&pfm).expect("read reference");
    px
}

pub fn settings(spp: u32, bounces: u32, seed: u32) -> RenderSettings {
    let mut s = RenderSettings::tier(Tier::Final);
    s.spp = spp;
    s.max_bounces = bounces;
    s.seed = seed;
    s.denoise = Denoise::None;
    s
}

pub fn render(r: &Renderer, scene: &FrameScene, s: &RenderSettings) -> RenderOutput {
    let prep = r.prepare(scene).expect("prepare");
    r.render(&prep, s).expect("render")
}

pub fn loadavg() -> String {
    std::fs::read_to_string("/proc/loadavg")
        .map(|s| s.split_whitespace().next().unwrap_or("?").to_string())
        .unwrap_or_else(|_| "?".into())
}
