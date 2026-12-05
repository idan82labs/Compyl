//! Engine finals: a frame range rendered on `forma-render` with the BVH refitted between
//! frames, saved as a PNG sequence (and mp4 through ffmpeg) or scene-linear EXRs
//! (`container=exr_seq`), with a job file in the shape
//! the Blender path writes (`renders/final/forma_job.json`: `state`, `frames_done`,
//! `frames_total`, `per_frame_s`, `errors`, `outputs`, …) plus `renderer`, `backend`,
//! `spp`, `denoiser`, `bvh` and `approximations`.
//!
//! `shot render(final)` starts it in the background (`forma-studio __engine-final <session>`)
//! on a snapshot of the working copy, as Blender finals are; `shot status` reads the job
//! file. Without a `forma-studio` executable (library use, tests) it renders in-process.
//! The display transform is the `final_cycles` preset's (AgX, no look) applied by
//! Blender's own colour management, so an engine final and a Cycles final are graded alike.

use std::path::{Path, PathBuf};
use std::time::Instant;

use forma_render::Prepared;
use forma_world::bridge::worker::Worker;
use forma_world::math::Pose;
use forma_world::surface::session::{pose_of, PoseRec, Session, WORK_BLEND};
use forma_world::surface::shot::{
    running_job, FinalRequest, RenderError, FINAL_LOCK, FINAL_LOG, FINAL_OUT, FINAL_SRC,
};
use serde_json::{json, Value};

use crate::engine::{denoiser_of, render_err, renderer, settings};
use crate::scene::{
    err, frames_from_spec, io_err, pull_range, trajectory_of, world_err, Shot, View,
};
use forma_render::Tier;

/// The job's inputs, written next to the snapshot for the background process.
pub const SPEC_FILE: &str = "renders/final_engine.json";
/// View transform and look of a final (the `final_cycles` preset's).
pub const FINAL_VIEW: (&str, &str) = ("AgX", "None");

fn job_path(dir: &Path) -> PathBuf {
    dir.join(FINAL_OUT).join("forma_job.json")
}

fn write_job(dir: &Path, job: &Value) -> Result<(), RenderError> {
    let p = job_path(dir);
    let tmp = p.with_extension("json.tmp");
    let text =
        serde_json::to_string_pretty(job).map_err(|e| RenderError::Failed(io_err("json", e)))?;
    std::fs::write(&tmp, text).map_err(|e| RenderError::Failed(io_err("job file", e)))?;
    std::fs::rename(&tmp, &p).map_err(|e| RenderError::Failed(io_err("job file", e)))?;
    Ok(())
}

/// The executable for background engine finals: `FORMA_STUDIO_BIN`, else this process when
/// it is `forma-studio`.
fn studio_exe() -> Option<PathBuf> {
    std::env::var_os("FORMA_STUDIO_BIN")
        .map(PathBuf::from)
        .or_else(|| {
            std::env::current_exe()
                .ok()
                .filter(|p| p.file_stem().is_some_and(|x| x == "forma-studio"))
        })
}

/// `ffmpeg`: `FORMA_FFMPEG`, else the first on `PATH`.
pub fn ffmpeg() -> Option<PathBuf> {
    if let Some(p) = std::env::var_os("FORMA_FFMPEG").map(PathBuf::from) {
        return p.is_file().then_some(p);
    }
    std::env::var_os("PATH").and_then(|paths| {
        std::env::split_paths(&paths)
            .map(|d| d.join("ffmpeg"))
            .find(|p| p.is_file())
    })
}

/// Starts an engine final (background when possible). Returns the first status.
pub fn start(s: &mut Session, req: &FinalRequest) -> Result<Value, RenderError> {
    if let Some(pid) = running_job(&s.dir) {
        return Ok(json!({"state": "running", "pid": pid, "background": true}));
    }
    if !["png_seq", "exr_seq", "mp4"].contains(&req.container.as_str()) {
        return Err(RenderError::Failed(err(
            "BAD_ARG",
            format!(
                "container={}; containers: png_seq exr_seq mp4",
                req.container
            ),
        )));
    }
    s.save_work().map_err(world_err)?;
    let dir = s.dir.clone();
    std::fs::create_dir_all(dir.join(FINAL_OUT))
        .map_err(|e| RenderError::Failed(io_err("mkdir", e)))?;
    let placements: Vec<(String, PoseRec)> = s
        .state
        .placements
        .iter()
        .filter(|p| p.written != "blend")
        .map(|p| (p.body.clone(), p.object_pose))
        .collect();
    let spec = json!({"frames": req.frames, "container": req.container,
                      "placements": placements, "spp": settings(Tier::Final).spp});
    std::fs::write(dir.join(SPEC_FILE), spec.to_string())
        .map_err(|e| RenderError::Failed(io_err("job spec", e)))?;
    let (backend, spp, den) = {
        let g = renderer()?;
        let b = g.as_ref().map_or("cpu", |r| r.info().backend);
        let set = settings(Tier::Final);
        (
            crate::engine::backend_label(b).to_string(),
            set.spp,
            denoiser_of(&set).to_string(),
        )
    };
    let Some(exe) = studio_exe() else {
        // In-process (library use): the session's own worker has the working copy open.
        let w = s.worker().map_err(world_err)?;
        return run(&dir, w, &spec);
    };
    std::fs::copy(dir.join(WORK_BLEND), dir.join(FINAL_SRC))
        .map_err(|e| RenderError::Failed(io_err("snapshot for the final", e)))?;
    let log = std::fs::File::create(dir.join(FINAL_LOG))
        .map_err(|e| RenderError::Failed(io_err("log", e)))?;
    let log2 = log
        .try_clone()
        .map_err(|e| RenderError::Failed(io_err("log", e)))?;
    let child = std::process::Command::new(exe)
        .arg("__engine-final")
        .arg(&dir)
        .stdin(std::process::Stdio::null())
        .stdout(log)
        .stderr(log2)
        .spawn()
        .map_err(|e| RenderError::Failed(io_err("start the final render", e)))?;
    let _ = std::fs::write(dir.join(FINAL_LOCK), child.id().to_string());
    Ok(
        json!({"state": "started", "background": true, "pid": child.id(), "log": FINAL_LOG,
              "renderer": "engine", "backend": backend, "spp": spp, "denoiser": den}),
    )
}

/// Background half: `forma-studio __engine-final <session>`.
pub fn run_background(dir: &Path) -> Result<Value, RenderError> {
    let _ = std::fs::write(dir.join(FINAL_LOCK), std::process::id().to_string());
    let r = (|| {
        let spec: Value = serde_json::from_slice(
            &std::fs::read(dir.join(SPEC_FILE))
                .map_err(|e| RenderError::Failed(io_err("job spec", e)))?,
        )
        .map_err(|e| RenderError::Failed(io_err("job spec", e)))?;
        let mut w = Worker::from_env(dir).map_err(world_err)?;
        w.open(FINAL_SRC).map_err(|e| world_err(e.into()))?;
        let out = run(dir, &mut w, &spec);
        let _ = w.shutdown();
        out
    })();
    let _ = std::fs::remove_file(dir.join(FINAL_LOCK));
    r
}

fn bvh_json(acc: &forma_render::AccelStats, o: &forma_render::RenderOutput) -> Value {
    json!({"mode": acc.mode, "build_ms": acc.build_ms, "refit_ms": acc.refit_ms,
           "render_s": o.diagnostics.render_s, "denoise_s": o.diagnostics.denoise_s,
           "mrays_per_s": o.diagnostics.mrays_per_s})
}

fn mean(v: &serde_json::Map<String, Value>) -> Option<f64> {
    let xs: Vec<f64> = v.values().filter_map(Value::as_f64).collect();
    (!xs.is_empty()).then(|| xs.iter().sum::<f64>() / xs.len() as f64)
}

/// Renders the job to the end with `w` (a worker with the scene open).
pub fn run(dir: &Path, w: &mut Worker, spec: &Value) -> Result<Value, RenderError> {
    let view = View::fetch(w)?;
    let (a, b) = view.frame_range();
    let frames = frames_from_spec(spec["frames"].as_str().unwrap_or("all"), a, b, 1_000_000)?;
    let container = spec["container"].as_str().unwrap_or("png_seq").to_string();
    let out = dir.join(FINAL_OUT);
    std::fs::create_dir_all(&out).map_err(|e| RenderError::Failed(io_err("mkdir", e)))?;
    let mut set = settings(Tier::Final);
    if let Some(spp) = spec["spp"].as_u64() {
        set.spp = spp as u32;
    }
    // Resume only a job of the same renderer, frames and container.
    let old: Option<Value> = std::fs::read(job_path(dir))
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok());
    let resume = old.as_ref().is_some_and(|j| {
        j["renderer"].as_str() == Some("engine")
            && j["frames"] == json!(frames)
            && j["container"].as_str() == Some(container.as_str())
            && j["spp"].as_u64() == Some(u64::from(set.spp))
    });
    let mut job = if resume {
        old.unwrap_or_else(|| json!({}))
    } else {
        for f in &frames {
            for ext in ["png", "exr"] {
                let _ = std::fs::remove_file(out.join(format!("frame_{f:04}.{ext}")));
            }
        }
        json!({"per_frame_s": {}, "errors": [], "skipped": 0, "bvh": {}, "outputs": {}})
    };
    let (fa, fb) = (frames[0], *frames.last().unwrap_or(&frames[0]));
    let placements: Vec<(String, Pose)> = spec["placements"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|p| {
            let name = p[0].as_str()?.to_string();
            let v: Vec<f64> = p[1].as_array()?.iter().filter_map(Value::as_f64).collect();
            let r: PoseRec = v.try_into().ok()?;
            Some((name, pose_of(&r)))
        })
        .collect();
    let rel = format!("renders/engine/final_pull_{fa}_{fb}");
    let _ = std::fs::remove_dir_all(dir.join(&rel));
    let scene = pull_range(w, dir, &rel, fa, fb)?;
    let shot = Shot {
        scene: std::sync::Arc::new(scene),
        view,
        poses: trajectory_of(&placements, fa, fb),
        first: fa,
        key: None,
    };
    let builder = shot.builder()?;
    let g = renderer()?;
    let r = g
        .as_ref()
        .ok_or_else(|| RenderError::NotAvailable("no renderer".into()))?;
    let backend = crate::engine::backend_label(r.info().backend);
    job["job_id"] = json!(format!("engine-{fa}-{fb}"));
    job["out"] = json!(out.to_string_lossy());
    job["frames"] = json!(frames);
    job["container"] = json!(container);
    job["preset"] = json!("engine_final");
    job["renderer"] = json!("engine");
    job["engine"] = json!("forma-render");
    job["backend"] = json!(backend);
    job["device_used"] = json!({"engine": "forma-render", "device": backend});
    job["spp"] = json!(set.spp);
    job["bounces"] = json!(set.max_bounces);
    job["denoiser"] = json!(denoiser_of(&set));
    job["view_transform"] = json!(FINAL_VIEW.0);
    job["frames_total"] = json!(frames.len());
    job["state"] = json!("running");
    let mut done: Vec<i32> = job["per_frame_s"]
        .as_object()
        .map(|m| m.keys().filter_map(|k| k.parse().ok()).collect())
        .unwrap_or_default();
    job["frames_done"] = json!(done.len());
    write_job(dir, &job)?;
    let mut prep: Option<Prepared> = None;
    let lin_dir = out.join("linear");
    let ext = if container == "exr_seq" { "exr" } else { "png" };
    for (k, &f) in frames.iter().enumerate() {
        let png = out.join(format!("frame_{f:04}.{ext}"));
        if done.contains(&f) && png.is_file() {
            continue;
        }
        let t0 = Instant::now();
        let res = (|| -> Result<Value, RenderError> {
            let fs = shot.frame(&builder, f, None)?;
            match prep.as_mut() {
                None => prep = Some(r.prepare(&fs).map_err(render_err)?),
                Some(p) => r.update(p, &fs).map_err(render_err)?,
            }
            let p = prep
                .as_ref()
                .ok_or_else(|| RenderError::NotAvailable("prepare failed".into()))?;
            if k == 0 || job["approximations"].is_null() {
                let fid = crate::fidelity::assess(&fs, &shot.view, p.notes());
                job["approximations"] = json!(fid.changes_picture);
                job["notes"] = json!(fid.notes);
            }
            let acc = p.accel_stats();
            let o = r.render(p, &set).map_err(render_err)?;
            job["resolution"] = json!([o.width, o.height]);
            if ext == "exr" {
                // Scene-linear, as Blender's exr_seq: no view transform.
                forma_render::output::exr::write_exr(&png, o.width, o.height, &o.color)
                    .map_err(render_err)?;
                return Ok(bvh_json(&acc, &o));
            }
            let exr = lin_dir.join(format!("frame_{f:04}.exr"));
            std::fs::create_dir_all(&lin_dir)
                .map_err(|e| RenderError::Failed(io_err("mkdir", e)))?;
            forma_render::output::exr::write_exr(&exr, o.width, o.height, &o.color)
                .map_err(render_err)?;
            let relp = |q: &Path| {
                q.strip_prefix(dir)
                    .unwrap_or(q)
                    .to_string_lossy()
                    .to_string()
            };
            w.call(
                "studio.display",
                json!({"items": [[relp(&exr), relp(&png)]],
                       "view": {"view_transform": FINAL_VIEW.0, "look": FINAL_VIEW.1}}),
            )
            .map_err(|e| world_err(e.into()))?;
            let _ = std::fs::remove_file(&exr);
            Ok(bvh_json(&acc, &o))
        })();
        match res {
            Ok(bvh) => {
                job["per_frame_s"][f.to_string()] =
                    json!((t0.elapsed().as_secs_f64() * 1000.0).round() / 1000.0);
                job["bvh"][f.to_string()] = bvh;
                done.push(f);
            }
            Err(e) => {
                let m = match e {
                    RenderError::NotAvailable(m) => m,
                    RenderError::Failed(e) => e.lines.join(" "),
                };
                if let Some(a) = job["errors"].as_array_mut() {
                    a.push(json!({"frame": f, "error": m.chars().take(160).collect::<String>()}));
                }
            }
        }
        job["frames_done"] = json!(done.len());
        if let Some(m) = job["per_frame_s"].as_object() {
            job["per_frame_mean_s"] = json!(mean(m));
        }
        write_job(dir, &job)?;
    }
    let _ = std::fs::remove_dir(&lin_dir);
    let errors = job["errors"].as_array().map_or(0, Vec::len);
    job["state"] = json!(if errors == 0 {
        "done"
    } else {
        "done_with_errors"
    });
    if container == "mp4" && done.len() == frames.len() {
        job["outputs"] = encode_mp4(&out, &frames, shot.view.fps());
    }
    write_job(dir, &job)?;
    Ok(job)
}

/// ffmpeg over the PNG sequence (same command as the Blender path).
pub fn encode_mp4(out: &Path, frames: &[i32], fps: f64) -> Value {
    let Some(ff) = ffmpeg() else {
        return json!({"mp4": null, "reason": "ffmpeg not found; PNG sequence kept"});
    };
    let mp4 = out.join("video.mp4");
    let contiguous = frames.windows(2).all(|w| w[1] == w[0] + 1);
    let mut cmd = std::process::Command::new(ff);
    cmd.args(["-y", "-loglevel", "error"]);
    if contiguous {
        cmd.arg("-framerate")
            .arg(format!("{fps}"))
            .arg("-start_number")
            .arg(frames[0].to_string())
            .arg("-i")
            .arg(out.join("frame_%04d.png"));
    } else {
        let lst = out.join("frames.txt");
        let text: String = frames
            .iter()
            .map(|f| format!("file 'frame_{f:04}.png'\nduration {:.6}\n", 1.0 / fps))
            .collect();
        if std::fs::write(&lst, text).is_err() {
            return json!({"mp4": null, "reason": "cannot write frames.txt"});
        }
        cmd.args(["-f", "concat", "-safe", "0", "-i"]).arg(&lst);
    }
    cmd.args([
        "-c:v",
        "libx264",
        "-pix_fmt",
        "yuv420p",
        "-crf",
        "18",
        "-vf",
        "pad=ceil(iw/2)*2:ceil(ih/2)*2",
    ])
    .arg(&mp4);
    match cmd.output() {
        Ok(o) if o.status.success() && mp4.is_file() => json!({
            "mp4": mp4.to_string_lossy(),
            "bytes": std::fs::metadata(&mp4).map(|m| m.len()).unwrap_or(0)
        }),
        Ok(o) => {
            let e = String::from_utf8_lossy(&o.stderr);
            let tail: String = e
                .chars()
                .rev()
                .take(160)
                .collect::<Vec<_>>()
                .into_iter()
                .rev()
                .collect();
            json!({"mp4": null, "reason": tail})
        }
        Err(e) => json!({"mp4": null, "reason": format!("ffmpeg failed: {e}")}),
    }
}
