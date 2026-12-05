//! forma-studio against a real Blender (gated on `FORMA_BLENDER_PY` / `FORMA_BLENDER`):
//! engine proof, preview and final on a bridge-loaded scene with a skinned character
//! (silhouette IoU against Blender's render >= 0.98, mean luminance within 5 % of Cycles when
//! every material is exact), `auto` falling back to Cycles on an estimated material and
//! saying why, mp4 frame count and size (ffprobe), byte-identical CLI and MCP replies to
//! `forma-world` for non-render calls; and `doctor` (no Blender needed).
//!
//! Blender references come from `blender/tests/studio_ref.py`, run as a script (never
//! through the bridge worker). Each test prints its numbers.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::OnceLock;

use forma_render::{Denoise, Tier};
use forma_studio::{engine, scene};
use forma_world::surface::{self, Session};
use serde_json::{json, Value};

const STUDIO: &str = env!("CARGO_BIN_EXE_forma-studio");
const FRAME: i32 = 1;
/// Engine final samples in these tests (the default is for real finals).
const TEST_FINAL_SPP: &str = "16";

fn blender_cmd() -> Option<Command> {
    let get = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty());
    if let Some(b) = get("FORMA_BLENDER") {
        let mut c = Command::new(b);
        c.args([
            "-b",
            "--factory-startup",
            "-Y",
            "-q",
            "--python-exit-code",
            "1",
            "--python",
        ]);
        return Some(c);
    }
    get("FORMA_BLENDER_PY").map(|p| {
        let mut c = Command::new(p);
        c.arg("-I");
        c
    })
}

fn skip(name: &str) -> bool {
    if blender_cmd().is_none() {
        eprintln!("SKIP {name}: set FORMA_BLENDER_PY (a Python with bpy) or FORMA_BLENDER");
        return true;
    }
    false
}

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("..")
}

/// Runs a Blender test script (`blender/tests/<script>`) with `args`.
fn run_script(script: &str, args: &[&Path]) {
    let mut c = blender_cmd().expect("blender");
    c.arg(repo().join("blender").join("tests").join(script));
    if std::env::var_os("FORMA_BLENDER").is_some_and(|v| !v.is_empty()) {
        c.arg("--");
    }
    let o = c.args(args).output().expect("run blender script");
    assert!(
        o.status.success(),
        "{script} failed: {}\n{}",
        String::from_utf8_lossy(&o.stdout),
        String::from_utf8_lossy(&o.stderr)
    );
}

fn reference(dir: &Path, name: &str, req: &Value) {
    let p = dir.join(format!("{name}.json"));
    std::fs::write(&p, req.to_string()).expect("write request");
    run_script("studio_ref.py", &[&p]);
}

/// Shared set-up: fixtures once, test env (background finals through this crate's binary,
/// few samples for engine finals).
fn fixtures() -> &'static Path {
    static DIR: OnceLock<PathBuf> = OnceLock::new();
    DIR.get_or_init(|| {
        std::env::set_var("FORMA_WORLD_BIN", STUDIO);
        std::env::set_var("FORMA_STUDIO_FINAL_SPP", TEST_FINAL_SPP);
        let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
            .join(format!("studio_fixtures_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("fixture dir");
        run_script("fixtures_surface.py", &[&dir]);
        reference(
            &dir,
            "estimated_req",
            &json!({"job": "estimated", "blend": dir.join("surface_room.blend"),
                    "out": dir.join("room_estimated.blend"), "material": "wood"}),
        );
        dir
    })
}

/// A fresh job directory with a copy of `<fixture>.blend` and an open session.
fn open(name: &str, fixture: &str) -> (PathBuf, Session) {
    let src = fixtures().join(format!("{fixture}.blend"));
    let d = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("studio_jobs")
        .join(name);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("job dir");
    let blend = d.join(format!("{fixture}.blend"));
    std::fs::copy(&src, &blend).expect("copy");
    forma_studio::register();
    let mut s = Session::load(&d.join("session")).expect("session");
    let r = surface::call(&mut s, "world", &format!("open {}", blend.display()));
    assert!(r.ok, "{}", r.text);
    (d, s)
}

fn call(s: &mut Session, tool: &str, text: &str) -> surface::Reply {
    let r = surface::call(s, tool, text);
    println!("> {tool} {text}\n{}", r.text);
    r
}

fn read_exr(p: &Path) -> (usize, usize, Vec<[f32; 3]>) {
    use exr::prelude::*;
    let img = read_first_rgba_layer_from_file(
        p,
        |res, _| {
            (
                res.width(),
                res.height(),
                vec![[0f32; 3]; res.width() * res.height()],
            )
        },
        |px: &mut (usize, usize, Vec<[f32; 3]>), pos, (r, g, b, _a): (f32, f32, f32, f32)| {
            let w = px.0;
            px.2[pos.y() * w + pos.x()] = [r, g, b];
        },
    )
    .unwrap_or_else(|e| panic!("read {}: {e}", p.display()));
    img.layer_data.channel_data.pixels
}

fn mean_luminance(px: &[[f32; 3]]) -> f64 {
    px.iter()
        .map(|c| 0.2126 * f64::from(c[0]) + 0.7152 * f64::from(c[1]) + 0.0722 * f64::from(c[2]))
        .sum::<f64>()
        / px.len().max(1) as f64
}

fn kill_background(dir: &Path) {
    if let Ok(pid) = std::fs::read_to_string(dir.join("renders/final.lock")) {
        let _ = Command::new("kill").arg(pid.trim()).status();
    }
}

#[test]
fn engine_proof_preview_final_match_blender() {
    if skip("engine_proof_preview_final_match_blender") {
        return;
    }
    let (d, mut s) = open("match", "surface_room");
    let fl = call(&mut s, "shot", "frame(Armature, full) light(three_point)");
    assert!(fl.ok, "{}", fl.text);

    // Proof and preview on the engine through the tool.
    let pr = call(&mut s, "shot", "render(proof) renderer=engine");
    assert!(pr.ok, "{}", pr.text);
    assert!(
        pr.text.contains(" proof renders/proof/proof_sheet.png ("),
        "{}",
        pr.text
    );
    assert!(pr.text.contains(", engine "), "{}", pr.text);
    assert!(
        pr.text.contains(" coverage ") && pr.text.contains(" key "),
        "{}",
        pr.text
    );
    assert!(
        pr.text
            .contains(" ids renders/proof/proof_ids.png: subject Armature"),
        "{}",
        pr.text
    );
    for i in pr.json["images"].as_array().expect("images") {
        assert!(Path::new(i.as_str().expect("path")).exists(), "{i}");
    }
    assert!(s.dir.join("renders/proof/proof_sheet.png").is_file());
    let pv = call(&mut s, "shot", "render(preview, frame=1) renderer=engine");
    assert!(pv.ok, "{}", pv.text);
    assert!(
        pv.text
            .contains(" preview renders/preview/preview_sheet.png (1 frame, engine "),
        "{}",
        pv.text
    );
    // A resident session keeps the pulled scene and its BVH: a repeated proof refits.
    for k in 0..2 {
        let r = call(
            &mut s,
            "shot",
            "render(proof, exposure=keep) renderer=engine",
        );
        assert!(r.ok, "{}", r.text);
        let mode = r.json["answers"][0]["proof"]["bvh"][0]["mode"].clone();
        if k == 1 {
            assert_eq!(mode, "refit", "{}", r.json);
        }
    }
    let lb = call(&mut s, "shot", &format!("render(labels, frame={FRAME})"));
    assert!(lb.ok, "{}", lb.text);
    assert!(
        lb.text.contains(" labels renders/labels (1 frame, engine "),
        "{}",
        lb.text
    );
    for f in ["ids.png", "depth_mm.png", "normal.png"] {
        assert!(
            s.dir
                .join(format!("renders/labels/labels_{FRAME:04}_{f}"))
                .is_file(),
            "{f}"
        );
    }
    let lbb = call(&mut s, "shot", "render(labels) renderer=blender");
    assert!(lbb.text.contains("ERR NOT_AVAILABLE "), "{}", lbb.text);

    // Final on the engine, scene-linear EXR, every material exact.
    let fi = call(
        &mut s,
        "shot",
        &format!("render(final, frames={FRAME}, container=exr_seq) renderer=engine"),
    );
    assert!(fi.ok, "{}", fi.text);
    let job: Value = serde_json::from_slice(
        &std::fs::read(s.dir.join("renders/final/forma_job.json")).expect("job"),
    )
    .expect("job json");
    assert_eq!(job["state"], "done", "{job}");
    assert_eq!(job["renderer"], "engine");
    let approx = job["approximations"].as_array().expect("approximations");
    assert!(
        approx.is_empty(),
        "the fixture must be exact for the luminance gate: {approx:?}"
    );
    let (w, h, ours) = read_exr(&s.dir.join(format!("renders/final/frame_{FRAME:04}.exr")));
    assert_eq!([w, h], [1920, 1080]);

    // Blender references on the same working copy (camera and lights as the session has them).
    s.save_work().expect("save work");
    let work = s.dir.join("work.blend");
    let cyc = d.join("cycles.exr");
    reference(
        &d,
        "cycles_req",
        &json!({"job": "cycles", "blend": work, "frame": FRAME, "out": cyc,
                "samples": 128, "percentage": 25}),
    );
    let (_, _, theirs) = read_exr(&cyc);
    let (lo, lt) = (mean_luminance(&ours), mean_luminance(&theirs));
    let ratio = lo / lt;
    println!("MEAN LUMINANCE engine {lo:.5} cycles {lt:.5} ratio {ratio:.4}");
    assert!(
        (ratio - 1.0).abs() <= 0.05,
        "mean luminance ratio {ratio:.4}"
    );

    let sil = d.join("silhouette.f32");
    reference(
        &d,
        "silhouette_req",
        &json!({"job": "silhouette", "blend": work, "frame": FRAME, "out": sil,
                "subject": "Armature", "samples": 16}),
    );
    let meta: Value =
        serde_json::from_slice(&std::fs::read(d.join("silhouette.f32.json")).expect("meta"))
            .expect("meta json");
    let alpha: Vec<f32> = std::fs::read(&sil)
        .expect("alpha")
        .chunks_exact(4)
        .map(|b| f32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        .collect();
    assert_eq!(
        [meta["width"].as_u64(), meta["height"].as_u64()],
        [Some(w as u64), Some(h as u64)]
    );

    // The engine's object-ID pass of the same frame, through the same shot path.
    let view = scene::View::fetch(s.worker().expect("worker")).expect("view");
    let shot = scene::session_shot(&mut s, view, FRAME, FRAME).expect("shot");
    let names = shot.subject_objects(Some("Armature"));
    let mut set = engine::settings(Tier::Proof);
    set.spp = 1;
    set.denoise = Denoise::None;
    let r = engine::render_frames(&shot, &[FRAME], None, &set).expect("render");
    let (fs, o) = &r.frames[0];
    let ids = engine::ids_of(fs, &names);
    assert!(!ids.is_empty(), "subject meshes {names:?}");
    let (mut inter, mut uni, mut n_ours, mut n_theirs) = (0usize, 0usize, 0usize, 0usize);
    for (id, a) in o.object_id.iter().zip(&alpha) {
        let e = ids.contains(id);
        let b = *a >= 0.5;
        inter += usize::from(e && b);
        uni += usize::from(e || b);
        n_ours += usize::from(e);
        n_theirs += usize::from(b);
    }
    let iou = inter as f64 / uni.max(1) as f64;
    // The label pass (one primary ray per pixel, no path tracing) gives the same silhouette.
    let lab = engine::label_frames(&shot, &[FRAME], None).expect("labels");
    let l = &lab[0].1;
    let (mut li, mut lu) = (0usize, 0usize);
    for (id, a) in l.ids.iter().zip(&alpha) {
        let e = ids.contains(id);
        let b = *a >= 0.5;
        li += usize::from(e && b);
        lu += usize::from(e || b);
    }
    let liou = li as f64 / lu.max(1) as f64;
    println!(
        "LABELS IoU {liou:.4} at {w}x{h}, trace {:.1} ms (update {:.1} ms)",
        1000.0 * l.seconds,
        1000.0 * lab[0].2
    );
    assert!(liou >= 0.98, "label-pass silhouette IoU {liou:.4}");
    println!("SILHOUETTE IoU {iou:.4} (engine {n_ours} px, Blender {n_theirs} px, {w}x{h})");
    assert!(
        n_theirs > 10_000,
        "subject too small for the gate: {n_theirs} px"
    );
    assert!(iou >= 0.98, "silhouette IoU {iou:.4}");
}

#[test]
fn auto_falls_back_to_cycles_on_estimated_material() {
    if skip("auto_falls_back_to_cycles_on_estimated_material") {
        return;
    }
    let (_d, mut s) = open("auto", "room_estimated");
    // Proofs stay on the engine and say what is approximated.
    let pr = call(&mut s, "shot", "render(proof)");
    assert!(pr.ok, "{}", pr.text);
    assert!(pr.text.contains(", engine "), "{}", pr.text);
    assert!(
        pr.text.contains(" WARN APPROXIMATED engine: "),
        "{}",
        pr.text
    );
    assert!(pr.text.contains("material wood estimated ("), "{}", pr.text);
    // A final under auto goes to Cycles and says why, with numbers.
    let fi = call(&mut s, "shot", &format!("render(final, frames={FRAME})"));
    kill_background(&s.dir);
    assert!(fi.ok, "{}", fi.text);
    assert!(
        fi.text
            .contains(" auto: Cycles through Blender; the engine would approximate "),
        "{}",
        fi.text
    );
    assert!(fi.text.contains("material wood estimated ("), "{}", fi.text);
    assert!(fi.text.contains("% of frame"), "{}", fi.text);
    assert_eq!(
        fi.json["answers"][0]["renderer"].as_str(),
        Some("blender"),
        "{}",
        fi.json
    );
}

#[test]
fn engine_final_mp4_has_every_frame() {
    if skip("engine_final_mp4_has_every_frame") {
        return;
    }
    let Ok(probe) = Command::new("ffprobe").arg("-version").output() else {
        eprintln!("SKIP engine_final_mp4_has_every_frame: ffprobe not found");
        return;
    };
    assert!(probe.status.success());
    let (_d, mut s) = open("mp4", "surface_room");
    let fi = call(
        &mut s,
        "shot",
        "render(final, frames=1-4, container=mp4) renderer=engine",
    );
    assert!(fi.ok, "{}", fi.text);
    assert!(
        fi.text.contains(" 4/4 frames, done (engine "),
        "{}",
        fi.text
    );
    assert!(
        fi.text.contains(", mp4 renders/final/video.mp4"),
        "{}",
        fi.text
    );
    let st = call(&mut s, "shot", "status");
    assert!(
        st.text.contains(" 4/4 frames, done (engine "),
        "{}",
        st.text
    );
    let job: Value = serde_json::from_slice(
        &std::fs::read(s.dir.join("renders/final/forma_job.json")).expect("job"),
    )
    .expect("job json");
    // Frames after the first refit the BVH instead of rebuilding it.
    for f in 2..=4 {
        assert_eq!(job["bvh"][f.to_string()]["mode"], "refit", "{job}");
    }
    let mp4 = s.dir.join("renders/final/video.mp4");
    let o = Command::new("ffprobe")
        .args([
            "-v",
            "error",
            "-count_frames",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=nb_read_frames,width,height",
            "-of",
            "json",
        ])
        .arg(&mp4)
        .output()
        .expect("ffprobe");
    let v: Value = serde_json::from_slice(&o.stdout).expect("ffprobe json");
    let st = &v["streams"][0];
    println!("FFPROBE {st}");
    assert_eq!(st["nb_read_frames"].as_str(), Some("4"), "{v}");
    assert_eq!(
        (st["width"].as_u64(), st["height"].as_u64()),
        (Some(1920), Some(1080)),
        "{v}"
    );
}

/// `forma-world`'s binary, next to this crate's (built, or brought up to date, first).
fn world_bin() -> PathBuf {
    let p =
        Path::new(STUDIO).with_file_name(format!("forma-world{}", std::env::consts::EXE_SUFFIX));
    let cargo = std::env::var_os("CARGO").unwrap_or_else(|| "cargo".into());
    let release = Path::new(STUDIO)
        .parent()
        .is_some_and(|d| d.ends_with("release"));
    let mut c = Command::new(cargo);
    c.args(["build", "-p", "forma-world", "--bin", "forma-world"]);
    if release {
        c.arg("--release");
    }
    assert!(c.status().expect("cargo build").success());
    assert!(p.is_file(), "{}", p.display());
    p
}

fn run_cli(bin: &Path, cwd: &Path, args: &[&str]) -> String {
    let o = Command::new(bin)
        .args(args)
        .current_dir(cwd)
        .output()
        .expect("run");
    format!(
        "{}{}exit {:?}\n",
        String::from_utf8_lossy(&o.stdout),
        String::from_utf8_lossy(&o.stderr),
        o.status.code()
    )
}

fn run_mcp(bin: &Path, cwd: &Path, lines: &[Value]) -> String {
    let mut c = Command::new(bin)
        .arg("mcp")
        .current_dir(cwd)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("spawn mcp");
    {
        let mut tx = c.stdin.take().expect("stdin");
        for l in lines {
            writeln!(tx, "{l}").expect("write");
        }
    }
    let o = c.wait_with_output().expect("mcp output");
    String::from_utf8_lossy(&o.stdout).to_string()
}

#[test]
fn studio_and_world_reply_byte_identically() {
    if skip("studio_and_world_reply_byte_identically") {
        return;
    }
    let world = world_bin();
    let script: [&[&str]; 11] = [
        &["world", "open surface_room.blend"],
        &["world", "show"],
        &["ask", "mass(mug) stable(book) affordances(kind=seat)"],
        &["world", "place mug on(table) near(lamp, 0.2)"],
        &["act", "Armature: walk(to=chair) dry"],
        &["tx", "list"],
        &["tx", "revert last"],
        &["world", "check"],
        &["ask", "bogus(x)"],
        &["shot", "render(proof) renderer=engines"],
        &["spec"],
    ];
    let root = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("studio_jobs")
        .join("same");
    let _ = std::fs::remove_dir_all(&root);
    let mut outs = Vec::new();
    for (tag, bin) in [("world", world.as_path()), ("studio", Path::new(STUDIO))] {
        let cwd = root.join(tag);
        std::fs::create_dir_all(&cwd).expect("dir");
        std::fs::copy(
            fixtures().join("surface_room.blend"),
            cwd.join("surface_room.blend"),
        )
        .expect("copy");
        let mut out = String::new();
        for args in script {
            out.push_str(&run_cli(bin, &cwd, args));
        }
        let mcp = root.join(format!("{tag}_mcp"));
        std::fs::create_dir_all(&mcp).expect("dir");
        std::fs::copy(
            fixtures().join("surface_table.blend"),
            mcp.join("surface_table.blend"),
        )
        .expect("copy");
        let call = |id: u64, tool: &str, text: &str| {
            json!({"jsonrpc": "2.0", "id": id, "method": "tools/call",
                   "params": {"name": tool, "arguments": {"text": text}}})
        };
        out.push_str(&run_mcp(
            bin,
            &mcp,
            &[
                json!({"jsonrpc": "2.0", "id": 1, "method": "initialize",
                       "params": {"protocolVersion": "2025-06-18", "capabilities": {},
                                  "clientInfo": {"name": "t", "version": "0"}}}),
                json!({"jsonrpc": "2.0", "method": "notifications/initialized"}),
                json!({"jsonrpc": "2.0", "id": 2, "method": "tools/list", "params": {}}),
                call(3, "world", "open surface_table.blend"),
                call(4, "ask", "where(mug) stable()"),
                call(5, "world", "place mug on(table) near(lamp, 0.2)"),
                call(6, "tx", "revert last"),
            ],
        ));
        outs.push(out);
    }
    println!("{}", outs[1]);
    assert!(
        outs[0].contains("WORLD r1 surface_room.blend"),
        "{}",
        outs[0]
    );
    assert!(outs[0].contains("\"tools\""), "{}", outs[0]);
    assert_eq!(
        outs[0], outs[1],
        "forma-world and forma-studio replies differ"
    );
}

#[test]
fn doctor_reports_adapters_backend_and_speed() {
    let o = Command::new(STUDIO)
        .args(["doctor", "--json"])
        .output()
        .expect("doctor");
    assert!(o.status.success());
    let r: Value = serde_json::from_slice(&o.stdout).expect("doctor --json parses");
    println!("{r:#}");
    for k in [
        "adapters",
        "ray_query_available",
        "auto",
        "blender",
        "ffmpeg",
        "oidn",
        "benchmark",
    ] {
        assert!(r.get(k).is_some(), "{k}: {r}");
    }
    let mrays = r["benchmark"]["mrays_per_s"]
        .as_f64()
        .expect("benchmark ran");
    assert!(mrays > 0.0);
    assert!(r["auto"]["why"].as_str().is_some_and(|w| !w.is_empty()));
    let text = String::from_utf8(
        Command::new(STUDIO)
            .args(["doctor", "--no-bench"])
            .output()
            .expect("doctor")
            .stdout,
    )
    .expect("utf8");
    println!("{text}");
    assert!(text.starts_with("DOCTOR forma-studio "), "{text}");
    for k in [
        " ray query: ",
        " auto backend: ",
        " blender: ",
        " ffmpeg: ",
        " oidn: ",
    ] {
        assert!(text.contains(k), "{k}: {text}");
    }
    // Software adapters (llvmpipe, lavapipe, SwiftShader, WARP) are named as software, and
    // with only those, Auto picks the CPU backend and says so.
    let ads = r["adapters"].as_array().expect("adapters");
    for a in ads {
        let name = a["name"].as_str().unwrap_or("").to_lowercase();
        let known_soft = ["llvmpipe", "lavapipe", "swiftshader", "warp", "softpipe"]
            .iter()
            .any(|k| name.contains(k))
            || a["device_type"] == "Cpu";
        if known_soft {
            assert_eq!(a["software"], true, "{a}");
            assert!(text.contains("SOFTWARE (emulated on the CPU)"), "{text}");
        }
    }
    if !ads.is_empty() && ads.iter().all(|a| a["software"] == true) {
        assert_eq!(r["auto"]["backend"], "cpu", "{r}");
        assert!(
            text.contains(" auto backend: CPU because every adapter found is software"),
            "{text}"
        );
    }
}
