//! Render-speed benchmark driver for `bench/world/render/run_speed.sh` (T8 speed, T11
//! renderer). Every number in `docs/world/evidence/studio/` comes from this program and
//! `blender/tests/studio_ref.py`; each JSON row carries the 1-minute load average.
//!
//! ```text
//! studio_bench engine  --blend B --frame F --pct P --spp 1,4,16 --denoise none|oidn --reps N --out DIR [--tag T]
//! studio_bench compare --ref REF.exr --out FILE.json EXR...
//! studio_bench side    --ours A.exr --ref B.exr --out FILE.png
//! studio_bench clip    --blend B --frames A-B --pct P --spp N --reps N --out DIR [--act "TEXT"]
//! studio_bench proof   --blend B --renderer engine|blender --reps N --out DIR
//! studio_bench phases  --blend B --frame F --reps N --out DIR
//! ```
//!
//! `phases`: where an engine proof frame spends its time (process start, worker start +
//! .blend load, pull, BVH build, render) cold and warm, and the label passes (ID, depth,
//! normal from one primary ray per pixel) at 1280x720, first call and resident.
//!
//! Times: `engine` and `clip` time the engine from a pulled scene (BVH build or refit,
//! render, denoise; the pull is excluded, as `studio_ref.py` excludes loading the .blend).
//! `proof`: *cold* is a fresh `forma-studio shot render(proof)` process (worker start, .blend
//! load, pull, render, display); *warm* is a repeated proof in one session.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Instant;

use forma_render::diag::loadavg_1m;
use forma_render::metrics::compare;
use forma_render::output::tonemap::srgb_oetf;
use forma_render::{Denoise, Tier};
use forma_studio::{engine, scene};
use forma_world::surface::{self, Session};
use serde_json::{json, Value};

type Img = (usize, usize, Vec<[f32; 3]>);

fn arg<'a>(a: &'a [String], k: &str) -> Option<&'a str> {
    a.iter()
        .position(|x| x == k)
        .and_then(|i| a.get(i + 1))
        .map(String::as_str)
}

fn need<'a>(a: &'a [String], k: &str) -> &'a str {
    arg(a, k).unwrap_or_else(|| panic!("{k} is required"))
}

fn num<T: std::str::FromStr>(a: &[String], k: &str, d: T) -> T {
    arg(a, k).and_then(|v| v.parse().ok()).unwrap_or(d)
}

fn read_exr(p: &Path) -> Img {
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
        |px: &mut Img, pos, (r, g, b, _a): (f32, f32, f32, f32)| {
            let w = px.0;
            px.2[pos.y() * w + pos.x()] = [r, g, b];
        },
    )
    .unwrap_or_else(|e| panic!("read {}: {e}", p.display()));
    img.layer_data.channel_data.pixels
}

fn median(v: &[f64]) -> f64 {
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    if s.is_empty() {
        f64::NAN
    } else if s.len() % 2 == 1 {
        s[s.len() / 2]
    } else {
        0.5 * (s[s.len() / 2 - 1] + s[s.len() / 2])
    }
}

/// A fresh session on a copy of `blend` in `dir`.
fn open(blend: &Path, dir: &Path) -> Session {
    let _ = std::fs::remove_dir_all(dir);
    std::fs::create_dir_all(dir).expect("dir");
    let copy = dir.join(blend.file_name().expect("file name"));
    std::fs::copy(blend, &copy).expect("copy");
    forma_studio::register();
    let mut s = Session::load(&dir.join("session")).expect("session");
    let r = surface::call(&mut s, "world", &format!("open {}", copy.display()));
    assert!(r.ok, "{}", r.text);
    s
}

fn size_at(view: &scene::View, pct: u32) -> [u32; 2] {
    let r = view.resolution();
    [r[0] * pct / 100, r[1] * pct / 100]
}

fn engine_curve(a: &[String]) {
    let blend = PathBuf::from(need(a, "--blend"));
    let out = PathBuf::from(need(a, "--out"));
    let frame: i32 = num(a, "--frame", 1);
    let pct: u32 = num(a, "--pct", 50);
    let reps: usize = num(a, "--reps", 3);
    let dn = arg(a, "--denoise").unwrap_or("none");
    let spps: Vec<u32> = need(a, "--spp")
        .split(',')
        .filter_map(|x| x.parse().ok())
        .collect();
    let mut s = open(&blend, &out.join("job"));
    let view = scene::View::fetch(s.worker().expect("worker")).expect("view");
    let size = size_at(&view, pct);
    let shot = scene::session_shot(&mut s, view, frame, frame).expect("shot");
    let mut rows = Vec::new();
    for &spp in &spps {
        let mut set = engine::settings(Tier::Final);
        set.spp = spp;
        set.denoise = match dn {
            "oidn" => Denoise::Oidn,
            "atrous" => Denoise::Atrous,
            _ => Denoise::None,
        };
        let (mut times, mut loads, mut builds) = (Vec::new(), Vec::new(), Vec::new());
        let mut last = None;
        for _ in 0..reps {
            loads.push(loadavg_1m());
            let t0 = Instant::now();
            let r = engine::render_frames(&shot, &[frame], Some(size), &set).expect("render");
            times.push(t0.elapsed().as_secs_f64());
            builds.push(r.bvh[0]["build_ms"].as_f64().unwrap_or(0.0));
            last = Some(r);
        }
        let r = last.expect("one render");
        let o = &r.frames[0].1;
        let exr = out.join(format!(
            "engine_{spp}_{}.exr",
            if dn == "none" { "raw" } else { "dn" }
        ));
        forma_render::output::exr::write_exr(&exr, o.width, o.height, &o.color).expect("exr");
        let row = json!({"spp": spp, "denoise": dn, "seconds": times, "load": loads,
                         "median_s": median(&times), "bvh_build_ms": builds,
                         "backend": r.backend, "denoiser": r.denoiser,
                         "approximations": r.fidelity.changes_picture,
                         "triangles": o.diagnostics.triangles,
                         "mrays_per_s": o.diagnostics.mrays_per_s, "exr": exr});
        eprintln!("engine {spp} {dn} {:?}", times);
        rows.push(row);
    }
    let res = json!({"rows": rows, "resolution": size, "frame": frame,
                     "blend": blend, "threads": std::thread::available_parallelism()
                         .map(|n| n.get()).unwrap_or(1)});
    std::fs::write(
        out.join(format!(
            "engine_curve_{}.json",
            arg(a, "--tag").unwrap_or(dn)
        )),
        serde_json::to_string_pretty(&res).expect("json"),
    )
    .expect("write");
}

fn compare_many(a: &[String]) {
    let reference = read_exr(Path::new(need(a, "--ref")));
    let out = need(a, "--out");
    let mut rows = Vec::new();
    let mut skip = false;
    for (i, x) in a.iter().enumerate() {
        if skip {
            skip = false;
            continue;
        }
        if x.starts_with("--") {
            skip = true;
            continue;
        }
        let _ = i;
        let t = read_exr(Path::new(x));
        assert_eq!((t.0, t.1), (reference.0, reference.1), "{x}: size differs");
        let ag = compare(&t.2, &reference.2, t.0, t.1);
        rows.push(json!({"exr": x, "psnr_db": ag.psnr_db, "ssim": ag.ssim,
                         "lum_ratio": ag.lum_ratio}));
    }
    std::fs::write(out, serde_json::to_string_pretty(&rows).expect("json")).expect("write");
}

fn to_u8(c: f64) -> u8 {
    (srgb_oetf(c.clamp(0.0, 1.0) as f32) * 255.0 + 0.5) as u8
}

/// ours | reference | 8x |difference| in display space (exposure matched to the reference).
fn side(a: &[String]) {
    let ours = read_exr(Path::new(need(a, "--ours")));
    let theirs = read_exr(Path::new(need(a, "--ref")));
    let (w, h) = (theirs.0, theirs.1);
    assert_eq!((ours.0, ours.1), (w, h));
    let lum = |p: &[[f32; 3]]| {
        p.iter()
            .map(|c| 0.2126 * f64::from(c[0]) + 0.7152 * f64::from(c[1]) + 0.0722 * f64::from(c[2]))
            .sum::<f64>()
            / p.len().max(1) as f64
    };
    // Display key: the reference's mean luminance to 0.18 (both images get the same gain).
    let gain = 0.18 / lum(&theirs.2).max(1e-9);
    let s = lum(&theirs.2) / lum(&ours.2).max(1e-9);
    let gap = 8;
    let tw = 3 * w + 2 * gap;
    let mut px = vec![255u8; tw * h * 3];
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            let o = ours.2[i].map(|c| f64::from(c) * s * gain);
            let t = theirs.2[i].map(|c| f64::from(c) * gain);
            let d = [0, 1, 2].map(|k| {
                let a8 = f64::from(to_u8(o[k]));
                let b8 = f64::from(to_u8(t[k]));
                ((a8 - b8).abs() * 8.0).min(255.0) as u8
            });
            for (col, rgb) in [
                (0, o.map(to_u8)),
                (w + gap, t.map(to_u8)),
                (2 * (w + gap), d),
            ] {
                let j = (y * tw + col + x) * 3;
                px[j..j + 3].copy_from_slice(&rgb);
            }
        }
    }
    let f = std::fs::File::create(need(a, "--out")).expect("create");
    let mut e = png::Encoder::new(std::io::BufWriter::new(f), tw as u32, h as u32);
    e.set_color(png::ColorType::Rgb);
    e.set_depth(png::BitDepth::Eight);
    e.write_header()
        .expect("header")
        .write_image_data(&px)
        .expect("png");
}

fn clip(a: &[String]) {
    let blend = PathBuf::from(need(a, "--blend"));
    let out = PathBuf::from(need(a, "--out"));
    let pct: u32 = num(a, "--pct", 50);
    let reps: usize = num(a, "--reps", 3);
    let spp: u32 = num(a, "--spp", 16);
    let (fa, fb) = need(a, "--frames")
        .split_once('-')
        .map(|(x, y)| (x.parse::<i32>().expect("a"), y.parse::<i32>().expect("b")))
        .expect("--frames A-B");
    let mut s = open(&blend, &out.join("clip_job"));
    let mut act_line = Value::Null;
    if let Some(t) = arg(a, "--act") {
        let r = surface::call(&mut s, "act", t);
        eprintln!("{}", r.text);
        act_line = json!(r.text.lines().next().unwrap_or(""));
    }
    let view = scene::View::fetch(s.worker().expect("worker")).expect("view");
    let size = size_at(&view, pct);
    let mut shot = scene::session_shot(&mut s, view, fa, fb).expect("shot");
    let key = shot.key.clone();
    let frames: Vec<i32> = (fa..=fb).collect();
    let mut set = engine::settings(Tier::Preview);
    set.spp = spp;
    set.denoise = Denoise::None;
    let mut res = json!({"frames": [fa, fb], "resolution": size, "spp": spp, "act": act_line});
    for mode in ["refit", "rebuild"] {
        // Rebuild: no resident prepared scene, so every frame packs and builds its BVH anew.
        shot.key = if mode == "refit" { key.clone() } else { None };
        let (mut per_frame, mut loads, mut accel_ms) = (Vec::new(), Vec::new(), Vec::new());
        for _ in 0..reps {
            loads.push(loadavg_1m());
            let t0 = Instant::now();
            let mut acc = 0.0;
            if mode == "refit" {
                let r = engine::render_frames(&shot, &frames, Some(size), &set).expect("render");
                acc += r
                    .bvh
                    .iter()
                    .skip(1)
                    .map(|b| b["refit_ms"].as_f64().unwrap_or(0.0))
                    .sum::<f64>();
            } else {
                for &f in &frames[..] {
                    let r = engine::render_frames(&shot, &[f], Some(size), &set).expect("render");
                    if f != fa {
                        acc += r.bvh[0]["build_ms"].as_f64().unwrap_or(0.0);
                    }
                }
            }
            per_frame.push(t0.elapsed().as_secs_f64() / frames.len() as f64);
            accel_ms.push(acc / (frames.len() - 1).max(1) as f64);
        }
        eprintln!("clip {mode} {per_frame:?} accel {accel_ms:?}");
        res[mode] = json!({"per_frame_s": per_frame, "median_per_frame_s": median(&per_frame),
                           "accel_ms_per_frame": accel_ms,
                           "median_accel_ms": median(&accel_ms), "load": loads});
    }
    std::fs::write(
        out.join("clip.json"),
        serde_json::to_string_pretty(&res).expect("json"),
    )
    .expect("write");
}

fn proof(a: &[String]) {
    let blend = PathBuf::from(need(a, "--blend"));
    let out = PathBuf::from(need(a, "--out"));
    let rd = need(a, "--renderer");
    let reps: usize = num(a, "--reps", 3);
    let text = format!("render(proof, exposure=keep) renderer={rd}");
    // Cold: a new process on a new session each time.
    let exe = std::env::var_os("FORMA_STUDIO_BIN")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            std::env::current_exe()
                .expect("exe")
                .parent()
                .and_then(Path::parent)
                .expect("target dir")
                .join("forma-studio")
        });
    let (mut cold, mut cold_load, mut lines) = (Vec::new(), Vec::new(), Vec::new());
    for k in 0..reps {
        let d = out.join(format!("proof_{rd}_cold_{k}"));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).expect("dir");
        let copy = d.join(blend.file_name().expect("name"));
        std::fs::copy(&blend, &copy).expect("copy");
        let o = Command::new(&exe)
            .arg("world")
            .arg(format!("open {}", copy.display()))
            .current_dir(&d)
            .output()
            .expect("open");
        assert!(o.status.success(), "{}", String::from_utf8_lossy(&o.stdout));
        cold_load.push(loadavg_1m());
        let t0 = Instant::now();
        let o = Command::new(&exe)
            .arg("shot")
            .arg(&text)
            .current_dir(&d)
            .output()
            .expect("proof");
        cold.push(t0.elapsed().as_secs_f64());
        let t = String::from_utf8_lossy(&o.stdout).to_string();
        assert!(o.status.success(), "{t}");
        lines.push(
            t.lines()
                .find(|l| l.starts_with(" proof "))
                .unwrap_or("")
                .to_string(),
        );
    }
    // Warm: one session, a first proof, then `reps` timed ones.
    let mut s = open(&blend, &out.join(format!("proof_{rd}_warm")));
    let first = surface::call(&mut s, "shot", &text);
    assert!(first.ok, "{}", first.text);
    let (mut warm, mut warm_load) = (Vec::new(), Vec::new());
    for _ in 0..reps {
        warm_load.push(loadavg_1m());
        let t0 = Instant::now();
        let r = surface::call(&mut s, "shot", &text);
        warm.push(t0.elapsed().as_secs_f64());
        assert!(r.ok, "{}", r.text);
        lines.push(
            r.text
                .lines()
                .find(|l| l.starts_with(" proof "))
                .unwrap_or("")
                .to_string(),
        );
    }
    eprintln!("proof {rd} cold {cold:?} warm {warm:?}");
    let res = json!({"renderer": rd, "cold_s": cold, "cold_load": cold_load,
                     "median_cold_s": median(&cold), "warm_s": warm, "warm_load": warm_load,
                     "median_warm_s": median(&warm), "lines": lines});
    std::fs::write(
        out.join(format!("proof_{rd}.json")),
        serde_json::to_string_pretty(&res).expect("json"),
    )
    .expect("write");
}

fn phases(a: &[String]) {
    let blend = PathBuf::from(need(a, "--blend"));
    let out = PathBuf::from(need(a, "--out"));
    let frame: i32 = num(a, "--frame", 1);
    let reps: usize = num(a, "--reps", 3);
    let exe = std::env::var_os("FORMA_STUDIO_BIN")
        .map(PathBuf::from)
        .expect("FORMA_STUDIO_BIN");
    let mut start = Vec::new();
    for _ in 0..reps {
        let t0 = Instant::now();
        let o = Command::new(&exe)
            .arg("--version")
            .output()
            .expect("version");
        assert!(o.status.success());
        start.push(t0.elapsed().as_secs_f64());
    }
    let load0 = loadavg_1m();
    let t0 = Instant::now();
    let mut s = open(&blend, &out.join("phases_job"));
    let t_open = t0.elapsed().as_secs_f64();
    let t0 = Instant::now();
    let view = scene::View::fetch(s.worker().expect("worker")).expect("view");
    let t_view = t0.elapsed().as_secs_f64();
    let size = scene::proof_size(view.resolution(), 320);
    let t0 = Instant::now();
    let shot = scene::session_shot(&mut s, view, frame, frame).expect("shot");
    let t_pull = t0.elapsed().as_secs_f64();
    let set = engine::settings(Tier::Proof);
    let t0 = Instant::now();
    let r = engine::render_frames(&shot, &[frame], Some(size), &set).expect("render");
    let t_first = t0.elapsed().as_secs_f64();
    let build_ms = r.bvh[0]["build_ms"].as_f64().unwrap_or(0.0);
    let render_s = r.frames[0].1.diagnostics.wall_s;
    let mut warm = Vec::new();
    for _ in 0..reps {
        let t0 = Instant::now();
        let r = engine::render_frames(&shot, &[frame], Some(size), &set).expect("render");
        warm.push(t0.elapsed().as_secs_f64());
        assert_eq!(r.bvh[0]["mode"], "refit");
    }
    // Label passes at 720p.
    let t0 = Instant::now();
    let l = engine::label_frames(&shot, &[frame], Some([1280, 720])).expect("labels");
    let lab_first = t0.elapsed().as_secs_f64();
    let lab_first_trace = l[0].1.seconds;
    let (mut lab_warm, mut lab_trace, mut lab_load) = (Vec::new(), Vec::new(), Vec::new());
    for _ in 0..reps.max(5) {
        lab_load.push(loadavg_1m());
        let t0 = Instant::now();
        let l = engine::label_frames(&shot, &[frame], Some([1280, 720])).expect("labels");
        lab_warm.push(t0.elapsed().as_secs_f64());
        lab_trace.push(l[0].1.seconds);
    }
    let res = json!({
        "process_start_s": start, "median_process_start_s": median(&start),
        "open_worker_blend_ingest_s": t_open, "view_s": t_view, "pull_s": t_pull,
        "first_render_s": t_first, "bvh_build_ms": build_ms, "render_only_s": render_s,
        "proof_frame": size, "denoiser": engine::denoiser_of(&set), "triangles": r.frames[0].1.diagnostics.triangles,
        "warm_render_s": warm, "median_warm_render_s": median(&warm), "load_cold": load0,
        "labels_720p": {"first_s": lab_first, "first_trace_s": lab_first_trace,
                        "warm_s": lab_warm, "median_warm_s": median(&lab_warm),
                        "trace_s": lab_trace, "median_trace_s": median(&lab_trace),
                        "load": lab_load}});
    eprintln!("{res:#}");
    std::fs::write(
        out.join("phases_engine.json"),
        serde_json::to_string_pretty(&res).expect("json"),
    )
    .expect("write");
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    match a.first().map(String::as_str) {
        Some("engine") => engine_curve(&a[1..]),
        Some("compare") => compare_many(&a[1..]),
        Some("side") => side(&a[1..]),
        Some("clip") => clip(&a[1..]),
        Some("proof") => proof(&a[1..]),
        Some("phases") => phases(&a[1..]),
        _ => {
            eprintln!("usage: studio_bench engine|compare|side|clip|proof ... (see the source)");
            std::process::exit(2);
        }
    }
}
