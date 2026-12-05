//! Shared helpers for the `act`, `tx`, `shot` and MCP tests against a real Blender.
//!
//! Gated on `FORMA_BLENDER_PY` (a Python with `bpy`); without it each test prints a skip
//! line and passes. Fixtures come from `blender/tests/fixtures_surface.py`.

#![allow(dead_code, reason = "each test binary uses a subset")]

use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use forma_world::bridge::sha256::sha256_hex;
use serde_json::Value;

pub fn python() -> Option<PathBuf> {
    std::env::var_os("FORMA_BLENDER_PY")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

pub fn skip(name: &str) -> bool {
    if python().is_none() {
        eprintln!("SKIP {name}: FORMA_BLENDER_PY is not set (a Python with bpy is required)");
        return true;
    }
    false
}

pub fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("..")
}

/// Fixture directory, built once per test binary.
pub fn fixtures() -> &'static Path {
    static DIR: OnceLock<PathBuf> = OnceLock::new();
    DIR.get_or_init(|| {
        let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
            .join(format!("act_fixtures_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("fixture dir");
        let script = repo()
            .join("blender")
            .join("tests")
            .join("fixtures_surface.py");
        let mut cmd = match std::env::var_os("FORMA_BLENDER").filter(|v| !v.is_empty()) {
            Some(b) => {
                let mut c = std::process::Command::new(b);
                c.args([
                    "-b",
                    "--factory-startup",
                    "-Y",
                    "-q",
                    "--python-exit-code",
                    "1",
                ])
                .arg("--python")
                .arg(&script)
                .arg("--");
                c
            }
            None => {
                let mut c = std::process::Command::new(python().expect("FORMA_BLENDER_PY"));
                c.arg("-I").arg(&script);
                c
            }
        };
        let out = cmd.arg(&dir).output().expect("run fixtures_surface.py");
        assert!(
            out.status.success(),
            "fixtures_surface.py failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        dir
    })
}

/// A fresh directory holding a copy of `<fixture>.blend`; returns (dir, blend path).
pub fn job(name: &str, fixture: &str) -> (PathBuf, PathBuf) {
    let d = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("act_jobs")
        .join(name);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("job dir");
    let blend = d.join(format!("{fixture}.blend"));
    std::fs::copy(fixtures().join(format!("{fixture}.blend")), &blend).expect("copy");
    (d, blend)
}

pub fn sha(p: &Path) -> String {
    sha256_hex(&std::fs::read(p).expect("read"))
}

/// sha256 of a pull directory's manifest without its `source` block (file hash, dirty
/// flag, pull id) plus every buffer it lists: equal hashes = the same scene state.
pub fn pull_hash(dir: &Path) -> String {
    let mut m: Value =
        serde_json::from_slice(&std::fs::read(dir.join("scene.json")).expect("scene.json"))
            .expect("json");
    if let Some(o) = m.as_object_mut() {
        o.remove("source");
    }
    let mut text = serde_json::to_string(&m).expect("json");
    if let Some(bufs) = m["buffers"].as_array() {
        for b in bufs {
            let name = b["name"].as_str().expect("buffer name");
            text.push_str(&sha(&dir.join("buffers").join(name)));
        }
    }
    sha256_hex(text.as_bytes())
}
