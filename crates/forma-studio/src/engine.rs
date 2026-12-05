//! The engine renderer behind `shot`: [`EngineRenderer`] implements
//! `forma_world::surface::shot::Renderer` with `forma-render`.
//!
//! - `proof` / `preview`: frames from the session's current state (baked motion, simulated
//!   props, session-only placements) through `FrameBuilder`, one `forma-render` scene
//!   refitted from frame to frame, the same metrics and contact sheet as Blender's
//!   `render.proof` (subject coverage, occlusion, clipping, exposure key, black frames,
//!   applied exposure as a revertible push), plus an object-ID sheet and subject depth.
//! - `fidelity`: what the engine would approximate ([`crate::fidelity`]).
//! - `render_final`: a background job ([`crate::job`]).

use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, MutexGuard};
use std::time::Instant;

use forma_render::{Backend, Denoise, Prepared, RenderOutput, RenderSettings, Renderer, Tier};
use forma_world::film::{FrameMesh, FrameScene};
use forma_world::film_build::raster::rasterize_with;
use forma_world::math::V3;
use forma_world::surface::shot::{
    Fidelity, FinalRequest, LabelResult, ProofMetrics, ProofRequest, ProofResult, RenderError,
    Renderer as ShotRenderer, RunInfo,
};
use forma_world::surface::Session;
use serde_json::{json, Value};

use crate::display::{contact_sheet, id_image, to_display, write_png, Rgb8};
use crate::scene::{
    auto_frames, err, frames_from_spec, io_err, proof_size, session_shot, world_err, View,
};

/// Key, EV clamp and black-frame limits of the bridge's `exposure.py`.
const KEY: f64 = 0.18;
const EV_CLAMP: f64 = 4.0;
const EPS: f64 = 1e-4;
const BLACK_MEAN: f64 = 0.03;
const BLACK_P99: f64 = 0.08;
const BLACK_LINEAR: f64 = 1e-4;

/// The process-wide `forma-render` renderer (GPU device or CPU), created on first use.
/// `FORMA_STUDIO_BACKEND=auto|cpu|gpu|gpu-ray-query` overrides the choice (default `auto`).
pub fn renderer() -> Result<MutexGuard<'static, Option<Renderer>>, RenderError> {
    static R: Mutex<Option<Renderer>> = Mutex::new(None);
    let mut g = R
        .lock()
        .map_err(|_| RenderError::NotAvailable("renderer lock poisoned".into()))?;
    if g.is_none() {
        let b = std::env::var("FORMA_STUDIO_BACKEND")
            .ok()
            .and_then(|v| Backend::parse(v.trim()))
            .unwrap_or(Backend::Auto);
        let r = Renderer::new(b).map_err(|e| RenderError::NotAvailable(e.to_string()))?;
        *g = Some(r);
    }
    Ok(g)
}

/// `CPU`, `GPU` or `GPU ray query` for a `forma-render` backend name.
pub fn backend_label(b: &str) -> &'static str {
    match b {
        "gpu" => "GPU",
        "gpu-ray-query" => "GPU ray query",
        _ => "CPU",
    }
}

/// Settings of a tier as `shot` uses them (seeded: the same call gives the same image).
pub fn settings(tier: Tier) -> RenderSettings {
    let mut s = RenderSettings::tier(tier);
    s.seed = 1;
    if tier == Tier::Final {
        s.spp = final_spp();
    }
    s
}

/// Samples of an engine final: 256 with OIDN (the same budget as Blender's `final_cycles`
/// preset), 1024 without a denoiser. `FORMA_STUDIO_FINAL_SPP` overrides.
pub fn final_spp() -> u32 {
    std::env::var("FORMA_STUDIO_FINAL_SPP")
        .ok()
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(if cfg!(feature = "oidn") { 256 } else { 1024 })
}

pub fn denoiser_of(s: &RenderSettings) -> &'static str {
    match s.denoise {
        Denoise::None => "none",
        Denoise::Atrous => "atrous",
        Denoise::Oidn => "oidn",
        Denoise::Auto if cfg!(feature = "oidn") => "oidn",
        Denoise::Auto if s.tier == Tier::Final => "none",
        Denoise::Auto => "atrous",
    }
}

fn lum(c: &[f32; 3]) -> f64 {
    0.2126 * f64::from(c[0]) + 0.7152 * f64::from(c[1]) + 0.0722 * f64::from(c[2])
}

fn log_average(ys: impl Iterator<Item = f64>) -> Option<f64> {
    let (mut s, mut n) = (0.0, 0usize);
    for y in ys {
        s += (EPS + y.max(0.0)).ln();
        n += 1;
    }
    (n > 0).then(|| (s / n as f64).exp())
}

fn ev_for(l: Option<f64>) -> Option<f64> {
    let l = l.filter(|x| *x > 0.0)?;
    Some((KEY / l).log2().clamp(-EV_CLAMP, EV_CLAMP))
}

/// Area of the convex hull of 2-D points (monotone chain).
pub fn hull_area(mut p: Vec<[f64; 2]>) -> f64 {
    if p.len() < 3 {
        return 0.0;
    }
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup();
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut h: Vec<[f64; 2]> = Vec::with_capacity(2 * p.len());
    for &q in &p {
        while h.len() >= 2 && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    let lo = h.len() + 1;
    for &q in p.iter().rev().skip(1) {
        while h.len() >= lo && cross(h[h.len() - 2], h[h.len() - 1], q) <= 0.0 {
            h.pop();
        }
        h.push(q);
    }
    h.pop();
    let mut a = 0.0;
    for i in 0..h.len() {
        let (u, v) = (h[i], h[(i + 1) % h.len()]);
        a += u[0] * v[1] - v[0] * u[1];
    }
    0.5 * a.abs()
}

/// Per-frame proof numbers (the bridge's `linear_metrics` + `display_metrics` + coverage).
#[derive(Clone, Debug, Default)]
pub struct FrameMetrics {
    pub frame: i32,
    pub seconds: f64,
    pub linear_mean: f64,
    pub l_subject: Option<f64>,
    pub l_frame: Option<f64>,
    pub mask_frac: f64,
    pub coverage: Option<f64>,
    pub in_frame: Option<f64>,
    pub occlusion: Option<f64>,
    /// Visible subject pixels in the ID pass, share of the frame.
    pub subject_px: f64,
    pub depth: Option<(f64, f64)>,
    pub display_mean: f64,
    pub display_p99: f64,
    pub clipped_pct: f64,
    pub clipped_subject_pct: Option<f64>,
    pub black: bool,
}

/// Subject-only silhouette mask (occluders not removed), as Blender's proof mask.
pub fn silhouette(fs: &FrameScene, subject_ids: &[u32]) -> Vec<bool> {
    let meshes: Vec<FrameMesh> = fs
        .meshes
        .iter()
        .filter(|m| subject_ids.contains(&m.object_id))
        .cloned()
        .collect();
    let img = rasterize_with(&fs.camera, &meshes);
    img.ids.iter().map(|&i| i != 0).collect()
}

/// Coverage (convex-hull area of the projected subject, frame = 1) and the share of
/// subject vertices inside the frame.
fn coverage(fs: &FrameScene, subject_ids: &[u32]) -> (Option<f64>, Option<f64>) {
    let [w, h] = fs.camera.resolution;
    let (wf, hf) = (f64::from(w.max(1)), f64::from(h.max(1)));
    let mut pts = Vec::new();
    let (mut n, mut inside) = (0usize, 0usize);
    for m in fs
        .meshes
        .iter()
        .filter(|m| subject_ids.contains(&m.object_id))
    {
        let stride = (m.positions.len() / 20_000).max(1);
        for p in m.positions.iter().step_by(stride) {
            let v = V3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
            n += 1;
            if let Some((px, _)) = fs.camera.project(v) {
                let (u, t) = (px[0] / wf, px[1] / hf);
                if (0.0..=1.0).contains(&u) && (0.0..=1.0).contains(&t) {
                    inside += 1;
                }
                pts.push([u.clamp(0.0, 1.0), t.clamp(0.0, 1.0)]);
            }
        }
    }
    if n == 0 {
        return (None, None);
    }
    (Some(hull_area(pts)), Some(inside as f64 / n as f64))
}

/// Linear metrics of one rendered frame (display metrics are added later).
pub fn linear_metrics(
    fs: &FrameScene,
    out: &RenderOutput,
    subject_ids: &[u32],
    mask: &[bool],
) -> FrameMetrics {
    let ys: Vec<f64> = out.color.iter().map(lum).collect();
    let n = ys.len().max(1) as f64;
    let m_px = mask.iter().filter(|&&b| b).count();
    let l_subject = if m_px >= 4 {
        log_average(ys.iter().zip(mask).filter(|(_, &b)| b).map(|(y, _)| *y))
    } else {
        None
    };
    let visible = out
        .object_id
        .iter()
        .filter(|i| subject_ids.contains(i))
        .count();
    let mut dmin = f64::MAX;
    let mut dmax = 0.0f64;
    for (d, i) in out.depth.iter().zip(&out.object_id) {
        if subject_ids.contains(i) && *d > 0.0 {
            dmin = dmin.min(f64::from(*d));
            dmax = dmax.max(f64::from(*d));
        }
    }
    let (cov, in_frame) = coverage(fs, subject_ids);
    FrameMetrics {
        frame: fs.frame,
        linear_mean: ys.iter().sum::<f64>() / n,
        l_subject,
        l_frame: log_average(ys.iter().copied()),
        mask_frac: m_px as f64 / n,
        coverage: cov,
        in_frame,
        occlusion: (m_px > 0).then(|| (1.0 - visible as f64 / m_px as f64).clamp(0.0, 1.0)),
        subject_px: visible as f64 / n,
        depth: (dmax > 0.0).then_some((dmin, dmax)),
        ..FrameMetrics::default()
    }
}

fn percentile(mut v: Vec<f64>, q: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    v.sort_by(f64::total_cmp);
    // numpy's default linear interpolation
    let pos = q / 100.0 * (v.len() - 1) as f64;
    let (i, t) = (pos.floor() as usize, pos - pos.floor());
    let j = (i + 1).min(v.len() - 1);
    v[i] + t * (v[j] - v[i])
}

/// Display metrics and the black-frame verdict (the bridge's `display_metrics`/`is_black`).
pub fn display_metrics(m: &mut FrameMetrics, disp: &Rgb8, mask: &[bool], exposure_ev: f64) {
    let ys: Vec<f64> = disp
        .px
        .iter()
        .map(|p| {
            0.2126 * f64::from(p[0]) / 255.0
                + 0.7152 * f64::from(p[1]) / 255.0
                + 0.0722 * f64::from(p[2]) / 255.0
        })
        .collect();
    let clip: Vec<bool> = disp
        .px
        .iter()
        .map(|p| p.iter().any(|&c| f64::from(c) / 255.0 >= 0.99))
        .collect();
    let n = ys.len().max(1) as f64;
    m.display_mean = ys.iter().sum::<f64>() / n;
    m.display_p99 = percentile(ys, 99.0);
    m.clipped_pct = 100.0 * clip.iter().filter(|&&c| c).count() as f64 / n;
    let ms = mask.iter().filter(|&&b| b).count();
    m.clipped_subject_pct = (ms > 0).then(|| {
        100.0 * clip.iter().zip(mask).filter(|(c, b)| **c && **b).count() as f64 / ms as f64
    });
    m.black = if m.linear_mean < BLACK_LINEAR {
        true
    } else if m.display_mean < BLACK_MEAN || m.display_p99 < BLACK_P99 {
        let l = m.l_frame.unwrap_or(0.0) * 2f64.powf(exposure_ev);
        l <= 0.0 || (KEY / l).log2() > EV_CLAMP
    } else {
        false
    };
}

/// One engine render of a frame list over a shot, refitting the BVH between frames.
pub struct Rendered {
    pub frames: Vec<(FrameScene, RenderOutput)>,
    pub fidelity: Fidelity,
    pub backend: String,
    pub spp: u32,
    pub denoiser: String,
    pub render_s: f64,
    pub bvh: Vec<Value>,
}

/// Exposure changes smaller than this are not applied by a proof.
pub const EV_KEEP: f64 = 0.1;

/// The prepared scene (packed geometry + BVH) of the last render, by pull directory.
static RESIDENT_PREP: Mutex<Option<(PathBuf, Prepared)>> = Mutex::new(None);

fn take_prep(shot: &crate::scene::Shot) -> Option<Prepared> {
    let k = shot.key.as_ref()?;
    RESIDENT_PREP
        .lock()
        .ok()?
        .take()
        .filter(|(pk, _)| pk == k)
        .map(|(_, p)| p)
}

fn keep_prep(shot: &crate::scene::Shot, prep: Option<Prepared>) {
    if let (Some(k), Some(p)) = (shot.key.as_ref(), prep) {
        if let Ok(mut g) = RESIDENT_PREP.lock() {
            *g = Some((k.clone(), p));
        }
    }
}

/// Label passes (object ID, depth, normal; one primary ray per pixel, no path tracing) of
/// `frames` at `size`. Returns each frame with its labels and the scene update time (s).
pub fn label_frames(
    shot: &crate::scene::Shot,
    frames: &[i32],
    size: Option<[u32; 2]>,
) -> Result<Vec<(FrameScene, crate::labels::Labels, f64)>, RenderError> {
    let b = shot.builder()?;
    let g = renderer()?;
    let r = g
        .as_ref()
        .ok_or_else(|| RenderError::NotAvailable("no renderer".into()))?;
    let mut prep = take_prep(shot);
    let mut out = Vec::with_capacity(frames.len());
    for &f in frames {
        let t0 = Instant::now();
        let fs = shot.frame(&b, f, size)?;
        match prep.as_mut() {
            None => prep = Some(r.prepare(&fs).map_err(render_err)?),
            Some(p) => r.update(p, &fs).map_err(render_err)?,
        }
        let p = prep
            .as_ref()
            .ok_or_else(|| RenderError::NotAvailable("prepare failed".into()))?;
        let upd = t0.elapsed().as_secs_f64();
        let l = crate::labels::trace(p, &fs.camera);
        out.push((fs, l, upd));
    }
    keep_prep(shot, prep);
    Ok(out)
}

/// Renders `frames` of `shot` at `size` with `set`.
pub fn render_frames(
    shot: &crate::scene::Shot,
    frames: &[i32],
    size: Option<[u32; 2]>,
    set: &RenderSettings,
) -> Result<Rendered, RenderError> {
    let b = shot.builder()?;
    let g = renderer()?;
    let r = g
        .as_ref()
        .ok_or_else(|| RenderError::NotAvailable("no renderer".into()))?;
    // A resident process reuses the prepared scene and BVH of its last render of the same
    // pull: the first frame is then an update (refit when the topology is unchanged).
    let mut prep = take_prep(shot);
    let mut out = Rendered {
        frames: Vec::with_capacity(frames.len()),
        fidelity: Fidelity::default(),
        backend: String::new(),
        spp: set.spp,
        denoiser: String::new(),
        render_s: 0.0,
        bvh: Vec::new(),
    };
    for (k, &f) in frames.iter().enumerate() {
        let fs = shot.frame(&b, f, size)?;
        match prep.as_mut() {
            None => prep = Some(r.prepare(&fs).map_err(render_err)?),
            Some(p) => r.update(p, &fs).map_err(render_err)?,
        }
        let p = prep
            .as_ref()
            .ok_or_else(|| RenderError::NotAvailable("prepare failed".into()))?;
        if k == 0 {
            out.fidelity = crate::fidelity::assess(&fs, &shot.view, p.notes());
        }
        let a = p.accel_stats();
        out.bvh
            .push(json!({"frame": f, "mode": a.mode, "build_ms": a.build_ms,
                            "refit_ms": a.refit_ms}));
        let o = r.render(p, set).map_err(render_err)?;
        out.render_s += o.diagnostics.wall_s;
        out.backend = backend_label(o.diagnostics.backend).to_string();
        out.spp = o.spp;
        out.denoiser = o.diagnostics.denoiser.to_string();
        out.frames.push((fs, o));
    }
    keep_prep(shot, prep);
    Ok(out)
}

pub fn render_err(e: forma_render::RenderError) -> RenderError {
    match e {
        forma_render::RenderError::Unavailable(m) => RenderError::NotAvailable(m),
        other => RenderError::Failed(err("RENDER_FAILED", other.to_string())),
    }
}

/// The engine renderer for `shot`.
#[derive(Default)]
pub struct EngineRenderer;

fn rel(dir: &Path, p: &Path) -> String {
    p.strip_prefix(dir)
        .unwrap_or(p)
        .to_string_lossy()
        .to_string()
}

impl EngineRenderer {
    fn proof_impl(&self, s: &mut Session, req: &ProofRequest) -> Result<ProofResult, RenderError> {
        let t_all = Instant::now();
        let view = View::fetch(s.worker().map_err(world_err)?)?;
        let (a, b) = view.frame_range();
        let frames = if req.preview {
            let spec = if req.frames == "auto" {
                a.to_string()
            } else {
                req.frames.clone()
            };
            let mut f = frames_from_spec(&spec, a, b, 1)?;
            f.truncate(1);
            f
        } else if req.frames == "auto" {
            auto_frames(a, b, 6)
        } else {
            frames_from_spec(&req.frames, a, b, 24)?
        };
        let (fa, fb) = (*frames.first().unwrap_or(&a), *frames.last().unwrap_or(&a));
        let camera = view.raw["camera"].as_str().map(str::to_string);
        if camera.is_none() {
            return Err(err(
                "NO_CAMERA",
                "no active camera: run shot fix or shot frame(...)",
            )
            .into());
        }
        let shot = session_shot(s, view, fa, fb)?;
        let builder = shot.builder()?;
        let ids = builder.object_ids();
        drop(builder);
        let subj_name = req.subject.clone().or_else(|| shot.auto_subject());
        let subj_objs = shot.subject_objects(subj_name.as_deref());
        let subject_ids: Vec<u32> = subj_objs
            .iter()
            .filter_map(|n| ids.get(n))
            .copied()
            .collect();
        let size = proof_size(shot.view.resolution(), if req.preview { 640 } else { 320 });
        let set = settings(if req.preview {
            Tier::Preview
        } else {
            Tier::Proof
        });
        let r = render_frames(&shot, &frames, Some(size), &set)?;

        // Linear metrics, exposure suggestion (as `render.proof`).
        let mut per: Vec<(FrameMetrics, Vec<bool>)> = Vec::new();
        for (fs, o) in &r.frames {
            let mask = silhouette(fs, &subject_ids);
            let mut m = linear_metrics(fs, o, &subject_ids, &mask);
            m.seconds = o.diagnostics.wall_s;
            per.push((m, mask));
        }
        let ls: Vec<f64> = per
            .iter()
            .filter_map(|(m, _)| m.l_subject)
            .filter(|x| *x > 0.0)
            .collect();
        let l_all = (!ls.is_empty())
            .then(|| (ls.iter().map(|x| x.ln()).sum::<f64>() / ls.len() as f64).exp());
        let ev_suggest = ev_for(l_all);
        let mut exposure_now = shot.view.exposure();
        let mut applied: Option<Value> = None;
        if req.apply_exposure {
            // Within 0.1 EV of the current exposure the frame is kept as it is (no push, so
            // the working copy and the resident scene stay valid).
            if let Some(ev) = ev_suggest.filter(|ev| (ev - exposure_now).abs() >= EV_KEEP) {
                let w = s.worker().map_err(world_err)?;
                let d = w
                    .call("studio.exposure", json!({"ev": ev, "L_subject": l_all}))
                    .map_err(|e| world_err(e.into()))?
                    .data;
                exposure_now = d["new"].as_f64().unwrap_or(exposure_now);
                applied = Some(d);
            }
        }

        // Display images with the scene's view (Blender converts non-Standard views).
        let out_dir = s.dir.join(&req.out);
        std::fs::create_dir_all(&out_dir).map_err(|e| RenderError::Failed(io_err("mkdir", e)))?;
        let tag = if req.preview { "preview" } else { "proof" };
        let pngs: Vec<PathBuf> = frames
            .iter()
            .map(|f| out_dir.join(format!("{tag}_{f:04}.png")))
            .collect();
        let exrs: Vec<PathBuf> = frames
            .iter()
            .map(|f| out_dir.join(format!("{tag}_{f:04}_lin.exr")))
            .collect();
        let items: Vec<crate::display::DisplayItem<'_>> = r
            .frames
            .iter()
            .zip(pngs.iter().zip(&exrs))
            .map(|((_, o), (p, e))| {
                (
                    o.color.as_slice(),
                    o.width,
                    o.height,
                    p.as_path(),
                    e.as_path(),
                )
            })
            .collect();
        let dir = s.dir.clone();
        let disp = {
            let w = s.worker().map_err(world_err)?;
            to_display(Some(w), &dir, &shot.view, exposure_now, &items)?
        };
        let (mut tiles, mut labels, mut id_tiles, mut id_labels) =
            (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let (mut black, mut clip_max, mut clip_subj_max) = (Vec::new(), 0.0f64, 0.0f64);
        for (((m, mask), d), (_, o)) in per.iter_mut().zip(&disp).zip(&r.frames) {
            display_metrics(m, d, mask, exposure_now);
            if m.black {
                black.push(i64::from(m.frame));
            }
            clip_max = clip_max.max(m.clipped_pct);
            clip_subj_max = clip_subj_max.max(m.clipped_subject_pct.unwrap_or(0.0));
            let le = m.l_subject.unwrap_or(0.0) * 2f64.powf(exposure_now);
            labels.push(format!(
                "F{} K{le:.2} C{:.1}%{}",
                m.frame,
                m.clipped_pct,
                if m.black { " BLACK" } else { "" }
            ));
            tiles.push(d.clone());
            id_tiles.push(id_image(&o.object_id, o.width, o.height, &subject_ids));
            id_labels.push(format!("F{} S{:.1}%", m.frame, 100.0 * m.subject_px));
        }
        let sheet_path = out_dir.join(format!("{tag}_sheet.png"));
        let sheet = if req.preview {
            disp.first().cloned()
        } else {
            contact_sheet(&tiles, &labels)
        };
        if let Some(sh) = &sheet {
            write_png(&sheet_path, sh)?;
        }
        let ids_path = out_dir.join(format!("{tag}_ids.png"));
        if let Some(sh) = contact_sheet(&id_tiles, &id_labels) {
            write_png(&ids_path, &sh)?;
        }

        // Proof record for preflight (EXPOSURE / BLACK_FRAME / CLIPPED_HIGHLIGHTS).
        if !req.preview {
            let rec = json!({"camera": camera, "subject": subj_name, "frames": frames,
                             "L_subject": l_all, "black_frames": black,
                             "clipped_pct_max": clip_max, "renderer": "engine",
                             "exposure_at_render": applied.as_ref()
                                 .and_then(|a| a["old"].as_f64()).unwrap_or(exposure_now)});
            let w = s.worker().map_err(world_err)?;
            w.call("studio.proof_record", json!({"record": rec}))
                .map_err(|e| world_err(e.into()))?;
        }

        let covs: Vec<f64> = per.iter().filter_map(|(m, _)| m.coverage).collect();
        let occs: Vec<f64> = per.iter().filter_map(|(m, _)| m.occlusion).collect();
        let key = l_all.map(|l| l * 2f64.powf(exposure_now));
        let total = t_all.elapsed().as_secs_f64();
        let mut extra = Vec::new();
        let spx: Vec<f64> = per.iter().map(|(m, _)| m.subject_px).collect();
        let depths: Vec<(f64, f64)> = per.iter().filter_map(|(m, _)| m.depth).collect();
        if subj_name.is_some() {
            let lo = format!("{:.1}", 100.0 * spx.iter().copied().fold(1.0, f64::min));
            let hi = format!("{:.1}", 100.0 * spx.iter().copied().fold(0.0, f64::max));
            extra.push(format!(
                "ids {}: subject {} visible in {}% of frame{}",
                rel(&dir, &ids_path),
                subj_name.as_deref().unwrap_or("?"),
                if lo == hi { lo } else { format!("{lo}-{hi}") },
                if depths.is_empty() {
                    String::new()
                } else {
                    format!(
                        ", depth {:.2}-{:.2} m",
                        depths.iter().map(|d| d.0).fold(f64::MAX, f64::min),
                        depths.iter().map(|d| d.1).fold(0.0, f64::max)
                    )
                }
            ));
        }
        let raw = json!({
            "images": pngs.iter().map(|p| p.to_string_lossy().to_string()).collect::<Vec<_>>(),
            "contact_sheet": sheet.as_ref().map(|_| sheet_path.to_string_lossy().to_string()),
            "id_sheet": ids_path.to_string_lossy(),
            "resolution": size,
            "engine": "forma-render",
            "device_used": {"engine": "forma-render", "device": r.backend},
            "seconds_total": (total * 1000.0).round() / 1000.0,
            "render_seconds": (r.render_s * 1000.0).round() / 1000.0,
            "spp": r.spp, "denoiser": r.denoiser,
            "view_transform": shot.view.view_transform(),
            "bvh": r.bvh,
            "metrics": {
                "subject_key": key, "subject_L_linear": l_all, "exposure": exposure_now,
                "exposure_ev_suggest": ev_suggest,
                "exposure_ok": key.map(|k| (KEY / 2.0..=KEY * 2.0).contains(&k)),
                "clipped_pct": clip_max, "clipped_subject_pct": clip_subj_max,
                "black_frames": black,
                "subject_coverage": covs.iter().copied().reduce(f64::min),
                "subject_occluded": occs.iter().copied().reduce(f64::max),
            },
            "exposure_applied": applied,
            "approximations": r.fidelity.changes_picture,
            "notes": r.fidelity.notes,
            "per_frame": per.iter().map(|(m, _)| json!({
                "frame": m.frame, "seconds": m.seconds, "L_subject": m.l_subject,
                "clipped_pct": m.clipped_pct, "black": m.black, "coverage": m.coverage,
                "occlusion": m.occlusion, "display_mean": m.display_mean,
                "mask_frac": m.mask_frac, "subject_px": m.subject_px,
                "in_frame": m.in_frame})).collect::<Vec<_>>(),
        });
        Ok(ProofResult {
            run: RunInfo {
                renderer: "engine".into(),
                engine: "forma-render".into(),
                backend: r.backend.clone(),
                spp: Some(r.spp),
                denoiser: Some(r.denoiser.clone()),
                seconds: Some(total),
                approximations: r.fidelity.changes_picture.clone(),
            },
            extra,
            contact_sheet: sheet.map(|_| sheet_path),
            images: pngs.clone(),
            metrics: ProofMetrics {
                coverage: covs.iter().copied().reduce(f64::min),
                occluded: occs.iter().copied().reduce(f64::max),
                clipped_pct: Some(clip_max),
                subject_key: key,
                ev_suggest,
                black_frames: black,
            },
            exposure: applied
                .as_ref()
                .and_then(|a| a["old"].as_f64().zip(a["new"].as_f64())),
            push_id: applied
                .as_ref()
                .and_then(|a| a["push_id"].as_str().map(str::to_string)),
            raw,
        })
    }

    fn labels_impl(&self, s: &mut Session, req: &ProofRequest) -> Result<LabelResult, RenderError> {
        let t_all = Instant::now();
        let view = View::fetch(s.worker().map_err(world_err)?)?;
        let (a, b) = view.frame_range();
        let f = frames_from_spec(&req.frames, a, b, 1)?
            .first()
            .copied()
            .unwrap_or(a);
        if view.raw["camera"].as_str().is_none() {
            return Err(err(
                "NO_CAMERA",
                "no active camera: run shot fix or shot frame(...)",
            )
            .into());
        }
        let shot = session_shot(s, view, f, f)?;
        let subj_name = req.subject.clone().or_else(|| shot.auto_subject());
        let subj_objs = shot.subject_objects(subj_name.as_deref());
        let mut out = label_frames(&shot, &[f], None)?;
        let (fs, l, upd) = out
            .pop()
            .ok_or_else(|| RenderError::NotAvailable("no frame".into()))?;
        let subject_ids = ids_of(&fs, &subj_objs);
        let dir = s.dir.join(&req.out);
        std::fs::create_dir_all(&dir).map_err(|e| RenderError::Failed(io_err("mkdir", e)))?;
        let ids_p = dir.join(format!("labels_{f:04}_ids.png"));
        let dep_p = dir.join(format!("labels_{f:04}_depth_mm.png"));
        let nor_p = dir.join(format!("labels_{f:04}_normal.png"));
        write_png(&ids_p, &id_image(&l.ids, l.width, l.height, &subject_ids))?;
        crate::labels::write_depth_mm(&dep_p, &l)
            .map_err(|e| RenderError::Failed(io_err("depth png", e)))?;
        write_png(&nor_p, &crate::labels::normal_image(&l))?;
        let n = l.ids.len().max(1) as f64;
        let subj = l.ids.iter().filter(|i| subject_ids.contains(i)).count() as f64 / n;
        let hit: Vec<f32> = l.depth.iter().copied().filter(|d| d.is_finite()).collect();
        let (d0, d1) = hit
            .iter()
            .fold((f32::MAX, 0f32), |(lo, hi), &d| (lo.min(d), hi.max(d)));
        let backend = "CPU".to_string();
        let mut lines = vec![format!(
            "F{f} {}x{}: ids labels_{f:04}_ids.png, depth labels_{f:04}_depth_mm.png, normal labels_{f:04}_normal.png; trace {} ms, scene update {} ms",
            l.width,
            l.height,
            (l.seconds * 1000.0).round(),
            (upd * 1000.0).round()
        )];
        if let Some(sn) = &subj_name {
            lines.push(format!(
                "subject {sn} visible in {:.1}% of frame{}",
                100.0 * subj,
                if hit.is_empty() {
                    String::new()
                } else {
                    format!(", depth {d0:.2}-{d1:.2} m")
                }
            ));
        }
        let rel = |p: &Path| {
            p.strip_prefix(&s.dir)
                .unwrap_or(p)
                .to_string_lossy()
                .to_string()
        };
        let raw = json!({"frame": f, "size": [l.width, l.height], "trace_s": l.seconds,
                         "update_s": upd, "subject": subj_name, "subject_px": subj,
                         "ids": rel(&ids_p), "depth_mm": rel(&dep_p), "normal": rel(&nor_p)});
        Ok(LabelResult {
            run: RunInfo {
                renderer: "engine".into(),
                engine: "forma-render".into(),
                backend,
                spp: None,
                denoiser: None,
                seconds: Some(t_all.elapsed().as_secs_f64()),
                approximations: Vec::new(),
            },
            lines,
            images: vec![ids_p, dep_p, nor_p],
            raw,
        })
    }

    fn fidelity_impl(&self, s: &mut Session) -> Result<Fidelity, RenderError> {
        let view = View::fetch(s.worker().map_err(world_err)?)?;
        let (a, _) = view.frame_range();
        let shot = session_shot(s, view, a, a)?;
        let b = shot.builder()?;
        let fs = shot.frame(&b, a, None)?;
        let g = renderer()?;
        let r = g
            .as_ref()
            .ok_or_else(|| RenderError::NotAvailable("no renderer".into()))?;
        let prep = r.prepare(&fs).map_err(render_err)?;
        let mut fid = crate::fidelity::assess(&fs, &shot.view, prep.notes());
        if !FINAL_PARITY_WITH_CYCLES {
            fid.changes_picture.push(FINAL_BIAS_NOTE.into());
        }
        Ok(fid)
    }
}

/// Whether converged engine finals have been shown to match Cycles within noise. Measured
/// 2026-12-05 (`docs/world/evidence/studio/RESULTS.md`): they do not. Against a Cycles
/// 1024 spp reference FLIP stops at 0.016-0.017 on the character scenes and 0.046 on the
/// interior, which is also 4.3 % brighter; the cause is not identified. Until it is, `auto`
/// sends finals to Cycles and `renderer=engine` finals carry the warning. Proofs, previews
/// and label passes are unaffected.
const FINAL_PARITY_WITH_CYCLES: bool = false;
const FINAL_BIAS_NOTE: &str =
    "engine finals differ from Cycles (measured FLIP 0.016-0.046, interior +4 % brighter; cause open)";

impl ShotRenderer for EngineRenderer {
    fn name(&self) -> &'static str {
        "engine"
    }

    fn proof(&self, s: &mut Session, req: &ProofRequest) -> Result<ProofResult, RenderError> {
        self.proof_impl(s, req)
    }

    fn fidelity(&self, s: &mut Session) -> Result<Fidelity, RenderError> {
        self.fidelity_impl(s)
    }

    fn labels(&self, s: &mut Session, req: &ProofRequest) -> Result<LabelResult, RenderError> {
        self.labels_impl(s, req)
    }

    fn render_final(&self, s: &mut Session, req: &FinalRequest) -> Result<Value, RenderError> {
        crate::job::start(s, req)
    }
}

/// Subject object IDs of a frame (for tests and tools).
pub fn ids_of(fs: &FrameScene, names: &[String]) -> Vec<u32> {
    let set: BTreeSet<&str> = names.iter().map(String::as_str).collect();
    fs.meshes
        .iter()
        .filter(|m| set.contains(m.name.as_str()))
        .map(|m| m.object_id)
        .collect()
}
