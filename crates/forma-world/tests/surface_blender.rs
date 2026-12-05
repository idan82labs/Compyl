//! The agent surface against a real Blender.
//!
//! Gated on `FORMA_BLENDER_PY` (a Python interpreter with the `bpy` module). Without it
//! every test prints a skip line and passes. When `FORMA_BLENDER` (a Blender binary) is
//! also set, the fixtures are built and the worker runs in that binary instead.
//! Latencies are printed (`cargo test -- --nocapture`).

use std::path::{Path, PathBuf};
use std::sync::OnceLock;
use std::time::Instant;

use forma_world::bridge::sha256::sha256_hex;
use forma_world::bridge::worker::Worker;
use forma_world::surface::session::pose_of;
use forma_world::surface::{self, approx_tokens, Reply, Session};

fn python() -> Option<PathBuf> {
    std::env::var_os("FORMA_BLENDER_PY")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

fn skip(name: &str) -> bool {
    if python().is_none() {
        eprintln!("SKIP {name}: FORMA_BLENDER_PY is not set (a Python with bpy is required)");
        return true;
    }
    false
}

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("..")
}

/// Fixture directory, built once per test binary.
fn fixtures() -> &'static Path {
    static DIR: OnceLock<PathBuf> = OnceLock::new();
    DIR.get_or_init(|| {
        let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("surface_fixtures");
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
fn job(name: &str, fixture: &str) -> (PathBuf, PathBuf) {
    let d = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("surface_jobs")
        .join(name);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("job dir");
    let blend = d.join(format!("{fixture}.blend"));
    std::fs::copy(fixtures().join(format!("{fixture}.blend")), &blend).expect("copy");
    (d, blend)
}

fn sha(p: &Path) -> String {
    sha256_hex(&std::fs::read(p).expect("read"))
}

fn timed(s: &mut Session, tool: &str, text: &str) -> (Reply, f64) {
    let t0 = Instant::now();
    let r = surface::call(s, tool, text);
    (r, t0.elapsed().as_secs_f64())
}

#[test]
fn open_stable_place_check_on_blend() {
    if skip("open_stable_place_check_on_blend") {
        return;
    }
    let (d, blend) = job("flow", "surface_table");
    let original = sha(&blend);
    let mut s = Session::load(&d.join("session")).expect("session");

    let (r, cold_open) = timed(&mut s, "world", &format!("open {}", blend.display()));
    println!("$ world open\n{}", r.text);
    assert!(r.ok, "{}", r.text);
    let head = r.text.lines().next().expect("header");
    assert!(
        head.starts_with("WORLD r1 surface_table.blend blender="),
        "{head}"
    );
    assert!(head.contains("bodies=5 (static 2, dynamic 3)"), "{head}");
    assert!(head.contains("chars=1"), "{head}");
    assert!(r.text.contains("\n Armature rig=mixamo"), "{}", r.text);

    let (r, warm_stable) = timed(&mut s, "ask", "stable()");
    println!("$ ask stable()\n{}", r.text);
    let fail = r
        .text
        .lines()
        .find(|l| l.starts_with(" FAIL TOPPLES book:"))
        .unwrap_or_else(|| panic!("{}", r.text));
    assert!(
        fail.contains("3.0 cm outside its support on table"),
        "{fail}"
    );
    assert!(fail.contains("(move ≥3.0 cm toward -X)"), "{fail}");
    assert!(fail.ends_with("-> world place book on(table)"), "{fail}");

    let (r, place) = timed(&mut s, "world", "place book on(table)");
    println!("$ world place book on(table)\n{}", r.text);
    assert!(r.ok, "{}", r.text);
    assert!(
        r.text.contains(" written to the working copy ("),
        "{}",
        r.text
    );
    assert!(!r.text.contains("PLACE_NOT_WRITTEN"), "{}", r.text);

    let (r, _) = timed(&mut s, "world", "check");
    println!("$ world check\n{}", r.text);
    assert!(
        !r.text.contains(" FAIL") && !r.text.contains(" WARN"),
        "{}",
        r.text
    );
    assert!(r.text.contains("check clean"), "{}", r.text);

    // Refusal with the solver's reason; nothing changes.
    let (r, _) = timed(&mut s, "world", "place lamp in(mug)");
    println!("$ world place lamp in(mug)\n{}", r.text);
    assert!(!r.ok);
    assert!(
        r.text.contains("ERR PLACE_REFUSED lamp in(mug): "),
        "{}",
        r.text
    );
    assert_eq!(s.state.revision, 2);

    let (r, settle) = timed(&mut s, "ask", "settle(seeds=64)");
    println!("$ ask settle(seeds=64)\n{}", r.text);
    assert!(r.text.contains("[simulated]"), "{}", r.text);

    let placed = pose_of(&s.state.placements[0].object_pose);
    s.close();

    // An independent re-pull of the working copy shows the new pose.
    let check = d.join("recheck");
    std::fs::create_dir_all(&check).expect("recheck dir");
    std::fs::copy(
        d.join("session").join("work.blend"),
        check.join("work.blend"),
    )
    .expect("copy");
    let mut w = Worker::from_env(&check).expect("worker");
    w.open("work.blend").expect("open");
    let scene = w
        .pull_and_load("pull", serde_json::json!({}))
        .expect("pull");
    let _ = w.shutdown();
    let got = scene.object("book").expect("book").pose;
    let dp = (got.translation - placed.translation).length();
    let dr = got.rotation.angle_between(placed.rotation);
    println!(
        "re-pull: book Δ {:.4} mm, {:.4}°",
        dp * 1000.0,
        dr.to_degrees()
    );
    assert!(dp < 1e-3, "re-pulled book is {:.3} mm off", dp * 1000.0);
    assert!(dr < 1e-3, "re-pulled book is {:.4}° off", dr.to_degrees());

    // The original file is untouched.
    assert_eq!(sha(&blend), original);

    println!(
        "LATENCY cold world open {cold_open:.3} s | warm ask stable() {warm_stable:.3} s | \
         world place (push+save+re-pull) {place:.3} s | ask settle(seeds=64) {settle:.3} s"
    );
}

#[test]
fn deterministic_sessions_on_blend() {
    if skip("deterministic_sessions_on_blend") {
        return;
    }
    let mut runs = Vec::new();
    for k in 0..2 {
        let (d, blend) = job(&format!("det{k}"), "surface_table");
        let mut s = Session::load(&d.join("session")).expect("session");
        let mut out = String::new();
        for (tool, text) in [
            ("world", format!("open {}", blend.display())),
            ("ask", "stable(); stable(sim, seeds=8)".to_string()),
            ("world", "place book on(table) near(lamp, 0.2)".to_string()),
            ("world", "check".to_string()),
        ] {
            let r = surface::call(&mut s, tool, &text);
            out.push_str(&r.text);
            out.push_str(&r.json.to_string());
        }
        s.close();
        runs.push(out);
    }
    assert_eq!(runs[0], runs[1]);
}

#[test]
fn open_cost_on_fourteen_body_room() {
    if skip("open_cost_on_fourteen_body_room") {
        return;
    }
    let (d, blend) = job("room", "surface_room");
    let mut s = Session::load(&d.join("session")).expect("session");
    let r = surface::call(&mut s, "world", &format!("open {}", blend.display()));
    s.close();
    let tokens = approx_tokens(&r.text);
    println!("world open, 14-body room: {tokens} tokens\n{}", r.text);
    assert!(r.text.contains("bodies=14 "), "{}", r.text);
    assert!(tokens <= 350, "world open costs {tokens} tokens");
}
