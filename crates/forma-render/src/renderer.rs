//! Backend selection, settings, the render loop and the output type.

use std::time::{Duration, Instant};

use forma_world::film::FrameScene;

use crate::accel::trace::Geo;
use crate::denoise;
use crate::diag::{peak_rss_mb, Diagnostics};
use crate::integrator::cpu::{render_pass, PixAcc};
use crate::integrator::path::SceneView;
use crate::scene::pack::{Params, MAX_LIGHTS_PER_VERTEX};
use crate::scene::{self, Prepared};
use crate::{RenderError, Result};

/// Which implementation renders.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Backend {
    /// Hardware ray query → GPU compute → CPU, whichever works first; reports why it fell back.
    /// Software (CPU-emulated) GPU adapters such as llvmpipe are skipped: the native CPU
    /// backend is faster than a GPU emulated on the same cores.
    Auto,
    /// Rust/rayon path tracer.
    Cpu,
    /// WGSL compute with software BVH traversal on any adapter (software adapters allowed).
    Gpu,
    /// WGSL compute with hardware ray queries (`hw-rt` feature and adapter support required).
    GpuRayQuery,
}

impl Backend {
    pub fn name(self) -> &'static str {
        match self {
            Backend::Auto => "auto",
            Backend::Cpu => "cpu",
            Backend::Gpu => "gpu",
            Backend::GpuRayQuery => "gpu-ray-query",
        }
    }
    pub fn parse(s: &str) -> Option<Backend> {
        match s {
            "auto" => Some(Backend::Auto),
            "cpu" => Some(Backend::Cpu),
            "gpu" => Some(Backend::Gpu),
            "gpu-ray-query" | "rq" | "hw-rt" => Some(Backend::GpuRayQuery),
            _ => None,
        }
    }
}

/// Construction options. [`RendererConfig::from_env`] reads them from the environment.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RendererConfig {
    /// GPU APIs to try: comma-separated `vulkan`, `metal`, `dx12`, `gl`, or `all` / `none`.
    /// From `FORMA_RENDER_GPU_BACKENDS`, else `WGPU_BACKEND`, else `all`.
    pub gpu_backends: String,
    /// Let [`Backend::Auto`] use a software (CPU-emulated) adapter. Default `false`.
    pub auto_allows_software_adapter: bool,
    /// Cap on the GPU storage-binding size used for the scene, in bytes (default: the adapter's
    /// limit). From `FORMA_RENDER_GPU_MAX_BINDING_MB`. A scene that does not fit falls back to
    /// the CPU with a reason.
    pub max_storage_binding_bytes: Option<u64>,
}

impl Default for RendererConfig {
    fn default() -> Self {
        RendererConfig {
            gpu_backends: "all".into(),
            auto_allows_software_adapter: false,
            max_storage_binding_bytes: None,
        }
    }
}

impl RendererConfig {
    pub fn from_env() -> Self {
        let gpu_backends = std::env::var("FORMA_RENDER_GPU_BACKENDS")
            .or_else(|_| std::env::var("WGPU_BACKEND"))
            .unwrap_or_else(|_| "all".into());
        RendererConfig {
            gpu_backends,
            auto_allows_software_adapter: std::env::var("FORMA_RENDER_ALLOW_SOFTWARE_GPU")
                .is_ok_and(|v| v == "1"),
            max_storage_binding_bytes: std::env::var("FORMA_RENDER_GPU_MAX_BINDING_MB")
                .ok()
                .and_then(|v| v.trim().parse::<u64>().ok())
                .map(|mb| mb << 20),
        }
    }
}

/// What the renderer ended up using, and why.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BackendInfo {
    /// `"cpu"`, `"gpu"` or `"gpu-ray-query"`.
    pub backend: &'static str,
    pub requested: &'static str,
    pub adapter: Option<String>,
    /// wgpu device type (`DiscreteGpu`, `IntegratedGpu`, `Cpu` = software, …).
    pub adapter_type: Option<String>,
    pub driver: Option<String>,
    /// Graphics API (`Vulkan`, `Metal`, `Dx12`, `Gl`).
    pub api: Option<String>,
    pub ray_query_available: bool,
    /// Why a faster backend was not used (`None` when the first choice worked).
    pub fallback_reason: Option<String>,
    pub cpu_threads: usize,
}

/// Quality presets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Tier {
    /// Agent verification / blocking checks: 4 spp, 3 bounces, denoised.
    Proof,
    /// Interactive look-dev: 32 spp, 8 bounces, denoised.
    Preview,
    /// Final frames: 1024 spp, 16 bounces, OIDN if available, otherwise no denoising.
    Final,
}

/// Denoiser choice.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Denoise {
    None,
    /// Edge-aware à-trous (always available; preview quality — it over-blurs).
    Atrous,
    /// Intel Open Image Denoise (feature `oidn`; errors if not compiled in).
    Oidn,
    /// OIDN when compiled in and working; otherwise à-trous for Proof/Preview and none for Final.
    Auto,
}

/// Render settings. Start from [`RenderSettings::tier`] and override fields.
#[derive(Clone, Debug, PartialEq)]
pub struct RenderSettings {
    pub tier: Tier,
    /// Samples per pixel (upper bound when `time_budget` is set).
    pub spp: u32,
    /// Maximum indirect bounces, as Cycles "Max Bounces" (0 = direct light only).
    pub max_bounces: u32,
    pub seed: u32,
    /// Stop after this much render time (at least one sample is always taken).
    pub time_budget: Option<Duration>,
    pub denoise: Denoise,
    /// Display exposure in stops, applied by the PNG writers only (linear passes are not scaled).
    pub exposure: f32,
    /// Follow the scene's film/2 render hints (Cycles bounce limits per type, clamping, filter
    /// glossy, pixel filter) when it carries them. Default `true`; `max_bounces` stays an
    /// upper bound on the total.
    pub scene_hints: bool,
    /// Ray-cone level-of-detail bias for textures (film/2): `0` = a footprint of one pixel,
    /// `−1` = half; `f32::NEG_INFINITY` = always level 0 (Cycles without a texture cache).
    /// Final: level 0 (converges to Cycles' image; mips measured FLIP 0.0305 → 0.0246 worse
    /// on the CC0 corpus); Proof / Preview: ray cones at −1 (less aliasing at few samples).
    pub texture_lod_bias: f32,
}

impl RenderSettings {
    pub fn tier(tier: Tier) -> Self {
        let (spp, max_bounces) = match tier {
            Tier::Proof => (4, 3),
            Tier::Preview => (32, 8),
            Tier::Final => (1024, 16),
        };
        RenderSettings {
            tier,
            spp,
            max_bounces,
            seed: 1,
            time_budget: None,
            denoise: Denoise::Auto,
            exposure: 0.0,
            scene_hints: true,
            texture_lod_bias: if tier == Tier::Final {
                f32::NEG_INFINITY
            } else {
                -1.0
            },
        }
    }
}

impl Default for RenderSettings {
    fn default() -> Self {
        RenderSettings::tier(Tier::Preview)
    }
}

/// A rendered frame. All buffers are row-major, top row first, `width * height` long.
#[derive(Clone, Debug)]
pub struct RenderOutput {
    pub width: u32,
    pub height: u32,
    /// Scene-linear Rec.709 radiance (denoised when a denoiser ran).
    pub color: Vec<[f32; 3]>,
    /// The noisy estimate before denoising (`None` when no denoiser ran).
    pub color_noisy: Option<Vec<[f32; 3]>>,
    /// First-hit albedo, averaged over samples.
    pub albedo: Vec<[f32; 3]>,
    /// First-hit shading normal (world space, facing the camera), averaged and renormalised.
    pub normal: Vec<[f32; 3]>,
    /// Camera-space depth in metres through the pixel centre; 0 = no hit.
    pub depth: Vec<f32>,
    /// `FrameMesh::object_id` through the pixel centre; 0 = no hit.
    pub object_id: Vec<u32>,
    /// Per-pixel second moment of luminance (variance guide for à-trous).
    pub lum2: Vec<f32>,
    /// Samples actually taken.
    pub spp: u32,
    pub exposure: f32,
    pub diagnostics: Diagnostics,
}

enum Active {
    Cpu,
    #[cfg(feature = "gpu")]
    Gpu(Box<crate::gpu::GpuContext>),
}

/// The renderer. Cheap to keep for many frames; holds the GPU device when one is used.
pub struct Renderer {
    active: Active,
    info: BackendInfo,
}

fn cpu_threads() -> usize {
    #[cfg(feature = "cpu")]
    {
        rayon::current_num_threads()
    }
    #[cfg(not(feature = "cpu"))]
    {
        1
    }
}

impl Renderer {
    /// Create a renderer, reading GPU options from the environment ([`RendererConfig::from_env`]).
    pub fn new(backend: Backend) -> Result<Renderer> {
        Renderer::with_config(backend, &RendererConfig::from_env())
    }

    /// Create a renderer. `Auto` and `Cpu` always succeed; `Gpu` / `GpuRayQuery` return
    /// [`RenderError::Unavailable`] when no suitable adapter exists. Never panics.
    pub fn with_config(backend: Backend, cfg: &RendererConfig) -> Result<Renderer> {
        let cpu = |reason: Option<String>| Renderer {
            active: Active::Cpu,
            info: BackendInfo {
                backend: "cpu",
                requested: backend.name(),
                fallback_reason: reason,
                cpu_threads: cpu_threads(),
                ..Default::default()
            },
        };
        match backend {
            Backend::Cpu => Ok(cpu(None)),
            #[cfg(not(feature = "gpu"))]
            Backend::Gpu | Backend::GpuRayQuery => Err(RenderError::Unavailable(
                "built without the `gpu` feature".into(),
            )),
            #[cfg(not(feature = "gpu"))]
            Backend::Auto => {
                let _ = cfg;
                Ok(cpu(Some("built without the `gpu` feature".into())))
            }
            #[cfg(feature = "gpu")]
            Backend::Gpu | Backend::GpuRayQuery => {
                let want_rq = backend == Backend::GpuRayQuery;
                match crate::gpu::GpuContext::create(cfg, want_rq, true) {
                    Ok(ctx) => Ok(Renderer::from_gpu(ctx, backend, None)),
                    Err(e) => Err(RenderError::Unavailable(e)),
                }
            }
            #[cfg(feature = "gpu")]
            Backend::Auto => {
                let allow_sw = cfg.auto_allows_software_adapter;
                let mut reasons = Vec::new();
                match crate::gpu::GpuContext::create(cfg, true, allow_sw) {
                    Ok(ctx) => return Ok(Renderer::from_gpu(ctx, backend, None)),
                    Err(e) => reasons.push(format!("ray query: {e}")),
                }
                match crate::gpu::GpuContext::create(cfg, false, allow_sw) {
                    Ok(ctx) => {
                        return Ok(Renderer::from_gpu(ctx, backend, Some(reasons.join("; "))))
                    }
                    Err(e) => reasons.push(format!("gpu compute: {e}")),
                }
                Ok(cpu(Some(reasons.join("; "))))
            }
        }
    }

    #[cfg(feature = "gpu")]
    fn from_gpu(ctx: crate::gpu::GpuContext, req: Backend, reason: Option<String>) -> Renderer {
        let info = BackendInfo {
            backend: if ctx.uses_ray_query() {
                "gpu-ray-query"
            } else {
                "gpu"
            },
            requested: req.name(),
            adapter: Some(ctx.adapter_name()),
            adapter_type: Some(ctx.adapter_type()),
            driver: Some(ctx.driver()),
            api: Some(ctx.api()),
            ray_query_available: ctx.ray_query_available(),
            fallback_reason: reason,
            cpu_threads: cpu_threads(),
        };
        Renderer {
            active: Active::Gpu(Box::new(ctx)),
            info,
        }
    }

    /// What is in use and why.
    pub fn info(&self) -> &BackendInfo {
        &self.info
    }

    /// Pack a frame and build its BVH.
    pub fn prepare(&self, scene: &FrameScene) -> Result<Prepared> {
        scene::prepare(scene)
    }

    /// Move `prep` to a new frame of the same shot: BVH **refit** when every mesh keeps its
    /// `topology_key` (and vertex/triangle counts), full rebuild otherwise.
    pub fn update(&self, prep: &mut Prepared, scene: &FrameScene) -> Result<()> {
        scene::update(prep, scene)
    }

    /// Render one frame.
    pub fn render(&self, prep: &Prepared, s: &RenderSettings) -> Result<RenderOutput> {
        let wall = Instant::now();
        let n_lights = prep.lights.len() as u32;
        let lpv = if n_lights <= MAX_LIGHTS_PER_VERTEX {
            n_lights
        } else {
            1
        };
        let hints = if s.scene_hints {
            prep.hints.as_ref()
        } else {
            None
        };
        let mut params = Params {
            w: prep.width,
            h: prep.height,
            sample_index: 0,
            seed: s.seed,
            max_depth: s.max_bounces.saturating_add(1),
            n_ltris: prep.ltris.len() as u32,
            n_lights,
            lights_per_vertex: lpv,
            mat_off: 0,
            light_off: 2 * prep.mats.len() as u32,
            ltri_off: 2 * prep.mats.len() as u32 + 4 * n_lights,
            first_sample: 0,
            cam: prep.cam,
            env: prep.env,
            p_env: if prep.env.max_c() > 0.0 { 1.0 } else { 0.0 },
            p_sel: if lpv == n_lights || n_lights == 0 {
                1.0
            } else {
                1.0 / n_lights as f32
            },
            p_tri: if prep.ltris.is_empty() { 0.0 } else { 1.0 },
            n_tris: prep.tris.len() as u32,
            _pad1: 0,
            ..Default::default()
        };
        let total = crate::scene::hints::apply(&mut params, hints, s.max_bounces);
        params.max_depth = total.saturating_add(1);
        if let (Some(_), Some(f)) = (hints, prep.filter.as_ref()) {
            params.filter_off = 4 * (params.ltri_off + prep.ltris.len() as u32);
            params.filter_n = f.len() as u32;
        }
        crate::scene::textures::apply_params(
            &mut params,
            prep.tex.as_deref(),
            &prep.tex_tri,
            s.texture_lod_bias,
        );
        let spp = s.spp.max(1);
        let deadline = s.time_budget.map(|b| Instant::now() + b);
        let mut diag = Diagnostics::start(&self.info, prep, s);
        let t_render = Instant::now();
        let (acc, done, rays) = match &self.active {
            Active::Cpu => cpu_render(prep, &params, spp, deadline),
            #[cfg(feature = "gpu")]
            Active::Gpu(ctx) => match ctx.render(prep, &params, spp, deadline) {
                Ok(r) => r,
                Err(e) => {
                    if self.info.requested == "auto" || e.starts_with("FALLBACK:") {
                        diag.backend = "cpu";
                        diag.ray_query_used = false;
                        diag.fallback_reason =
                            Some(e.trim_start_matches("FALLBACK:").trim().to_string());
                        cpu_render(prep, &params, spp, deadline)
                    } else {
                        return Err(RenderError::Gpu(e));
                    }
                }
            },
        };
        let render_s = t_render.elapsed().as_secs_f64();
        let mut out = finish(prep, &acc, done, s.exposure);
        let t_dn = Instant::now();
        let (den_name, den_note) = denoise::apply(&mut out, s.denoise, s.tier);
        diag.denoiser = den_name;
        if let Some(n) = den_note {
            diag.notes.push(n);
        }
        diag.denoise_s = t_dn.elapsed().as_secs_f64();
        diag.spp = done;
        diag.rays = rays;
        diag.render_s = render_s;
        diag.mrays_per_s = rays as f64 / render_s.max(1e-9) / 1e6;
        diag.wall_s = wall.elapsed().as_secs_f64();
        diag.peak_rss_mb = peak_rss_mb();
        out.diagnostics = diag;
        Ok(out)
    }
}

/// CPU render loop: passes of increasing size until `spp` or the deadline.
fn cpu_render(
    prep: &Prepared,
    params: &Params,
    spp: u32,
    deadline: Option<Instant>,
) -> (Vec<PixAcc>, u32, u64) {
    let view = SceneView {
        geo: Geo {
            nodes: &prep.nodes,
            tris: &prep.tris,
        },
        mats: &prep.mats,
        lights: &prep.lights,
        ltris: &prep.ltris,
        filter: if params.filter_n > 0 {
            prep.filter.as_deref().unwrap_or(&[])
        } else {
            &[]
        },
        tex: prep.tex.as_ref().map_or(&[], |t| t.data.as_slice()),
        tex_tri: &prep.tex_tri,
        p: params,
    };
    let mut acc = vec![PixAcc::default(); (prep.width * prep.height) as usize];
    let mut done = 0u32;
    let mut rays = 0u64;
    let Some(deadline) = deadline else {
        rays += render_pass(&view, &prep.cam, &mut acc, 0, spp);
        return (acc, spp, rays);
    };
    let mut step = 1u32;
    while done < spp {
        let t = Instant::now();
        let s1 = (done + step).min(spp);
        rays += render_pass(&view, &prep.cam, &mut acc, done, s1);
        let dt = t.elapsed().as_secs_f64() / f64::from(s1 - done);
        done = s1;
        let now = Instant::now();
        if now >= deadline {
            break;
        }
        // Next pass: aim for ~1/4 of the remaining budget, never past it.
        let left = (deadline - now).as_secs_f64();
        let fit = (left / dt.max(1e-9)).floor() as u32;
        if fit == 0 {
            break;
        }
        step = ((0.25 * left / dt.max(1e-9)) as u32).clamp(1, fit);
    }
    (acc, done, rays)
}

/// Normalise the accumulators into an output.
pub(crate) fn finish(prep: &Prepared, acc: &[PixAcc], spp: u32, exposure: f32) -> RenderOutput {
    let inv = 1.0 / spp.max(1) as f32;
    let n = acc.len();
    let mut out = RenderOutput {
        width: prep.width,
        height: prep.height,
        color: Vec::with_capacity(n),
        color_noisy: None,
        albedo: Vec::with_capacity(n),
        normal: Vec::with_capacity(n),
        depth: Vec::with_capacity(n),
        object_id: Vec::with_capacity(n),
        lum2: Vec::with_capacity(n),
        spp,
        exposure,
        diagnostics: Diagnostics::default(),
    };
    for a in acc {
        out.color.push((a.color * inv).arr());
        out.lum2.push(a.lum2 * inv);
        out.albedo.push((a.albedo * inv).arr());
        let nn = a.normal * inv;
        let l = nn.len();
        out.normal
            .push(if l > 0.0 { (nn / l).arr() } else { nn.arr() });
        out.depth.push(a.depth);
        out.object_id.push(a.id);
    }
    out
}
