//! GPU backends through `wgpu` (feature `gpu`).
//!
//! * **Compute** — `pt_common.wgsl` + `bvh_sw.wgsl`: the BVH is traversed in software inside a
//!   compute shader, so any adapter with compute shaders (Vulkan, Metal, DX12, GL ES 3.1)
//!   renders the same image as the CPU backend. No ray-tracing hardware is needed.
//! * **Ray query** (feature `hw-rt`) — the same integrator with traversal done by
//!   `rayQuery` against a driver-built BLAS/TLAS. Only an accelerator.
//!
//! Nothing here panics on a missing or failing GPU: adapter selection, device creation, shader
//! compilation and every submission run inside error scopes, and failures come back as
//! `Err(String)`. A message starting with `FALLBACK:` means "this scene cannot run on this
//! adapter" (e.g. a buffer beyond the storage-binding limit); the renderer then renders on the
//! CPU and records the reason in the diagnostics.

use crate::RendererConfig;
use std::sync::{Arc, Mutex};

mod buffers;
#[cfg(feature = "hw-rt")]
mod hwrt;
mod pipeline;

use buffers::GpuScene;

/// One adapter as `forma-render info` reports it.
#[derive(Clone, Debug)]
pub struct AdapterReport {
    pub name: String,
    pub device_type: String,
    pub api: String,
    pub driver: String,
    pub compute_shaders: bool,
    pub ray_query: bool,
    pub max_storage_binding_mb: u64,
    pub max_buffer_mb: u64,
    pub max_storage_buffers_per_stage: u32,
    pub software: bool,
    /// Whether the compute backend could use it (and why not).
    pub usable: Result<(), String>,
}

impl AdapterReport {
    pub fn to_json(&self) -> String {
        let mut j = crate::diag::Json::default();
        j.s("name", Some(&self.name));
        j.s("device_type", Some(&self.device_type));
        j.s("api", Some(&self.api));
        j.s("driver", Some(&self.driver));
        j.raw("software", self.software.to_string());
        j.raw("compute_shaders", self.compute_shaders.to_string());
        j.raw("ray_query", self.ray_query.to_string());
        j.raw(
            "max_storage_binding_mb",
            self.max_storage_binding_mb.to_string(),
        );
        j.raw("max_buffer_mb", self.max_buffer_mb.to_string());
        j.raw(
            "max_storage_buffers_per_stage",
            self.max_storage_buffers_per_stage.to_string(),
        );
        j.raw("usable", self.usable.is_ok().to_string());
        j.s(
            "unusable_reason",
            self.usable.as_ref().err().map(|s| s.as_str()),
        );
        j.finish()
    }
}

fn backends(cfg: &RendererConfig) -> wgpu::Backends {
    let s = cfg.gpu_backends.trim().to_ascii_lowercase();
    match s.as_str() {
        "" | "all" | "primary" => wgpu::Backends::PRIMARY | wgpu::Backends::GL,
        "none" => wgpu::Backends::empty(),
        _ => wgpu::Backends::from_comma_list(&s) & (wgpu::Backends::PRIMARY | wgpu::Backends::GL),
    }
}

fn instance(b: wgpu::Backends) -> wgpu::Instance {
    let mut d = wgpu::InstanceDescriptor::new_without_display_handle();
    d.backends = b;
    wgpu::Instance::new(d)
}

fn enumerate(cfg: &RendererConfig) -> Result<Vec<wgpu::Adapter>, String> {
    let b = backends(cfg);
    if b.is_empty() {
        return Err(format!(
            "no GPU API enabled (FORMA_RENDER_GPU_BACKENDS / WGPU_BACKEND = {:?})",
            cfg.gpu_backends
        ));
    }
    let inst = instance(b);
    Ok(pollster::block_on(inst.enumerate_adapters(b)))
}

fn is_software(info: &wgpu::AdapterInfo) -> bool {
    info.device_type == wgpu::DeviceType::Cpu
}

/// Why the compute backend cannot use `ad` (`Ok` = it can).
fn check_adapter(ad: &wgpu::Adapter, ray_query: bool) -> Result<(), String> {
    let dl = ad.get_downlevel_capabilities();
    let l = ad.limits();
    if !dl.flags.contains(wgpu::DownlevelFlags::COMPUTE_SHADERS) {
        return Err("no compute shaders".into());
    }
    if l.max_storage_buffers_per_shader_stage < 4 {
        return Err(format!(
            "only {} storage buffers per stage (need 4)",
            l.max_storage_buffers_per_shader_stage
        ));
    }
    if l.max_compute_invocations_per_workgroup < 64 || l.max_compute_workgroup_size_x < 8 {
        return Err("compute workgroups smaller than 8×8".into());
    }
    if ray_query
        && !ad
            .features()
            .contains(wgpu::Features::EXPERIMENTAL_RAY_QUERY)
    {
        return Err("no hardware ray query".into());
    }
    Ok(())
}

fn report(ad: &wgpu::Adapter) -> AdapterReport {
    let i = ad.get_info();
    let l = ad.limits();
    AdapterReport {
        name: i.name.clone(),
        device_type: format!("{:?}", i.device_type),
        api: format!("{:?}", i.backend),
        driver: format!("{} {}", i.driver, i.driver_info).trim().to_string(),
        compute_shaders: ad
            .get_downlevel_capabilities()
            .flags
            .contains(wgpu::DownlevelFlags::COMPUTE_SHADERS),
        ray_query: ad
            .features()
            .contains(wgpu::Features::EXPERIMENTAL_RAY_QUERY),
        max_storage_binding_mb: l.max_storage_buffer_binding_size >> 20,
        max_buffer_mb: l.max_buffer_size >> 20,
        max_storage_buffers_per_stage: l.max_storage_buffers_per_shader_stage,
        software: is_software(&i),
        usable: check_adapter(ad, false),
    }
}

/// Every adapter wgpu can see with the configured APIs (the `info` / doctor command).
pub fn adapter_report(cfg: &RendererConfig) -> Vec<AdapterReport> {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| enumerate(cfg))) {
        Ok(Ok(ads)) => ads.iter().map(report).collect(),
        _ => Vec::new(),
    }
}

/// Lower is better: real GPUs before virtual/software ones, native APIs before GL.
fn rank(i: &wgpu::AdapterInfo) -> (u8, u8) {
    let t = match i.device_type {
        wgpu::DeviceType::DiscreteGpu => 0,
        wgpu::DeviceType::IntegratedGpu => 1,
        wgpu::DeviceType::VirtualGpu => 2,
        wgpu::DeviceType::Other => 3,
        wgpu::DeviceType::Cpu => 4,
    };
    let a = if i.backend == wgpu::Backend::Gl { 1 } else { 0 };
    (t, a)
}

/// A wgpu device plus the compiled path-tracing pipeline.
pub struct GpuContext {
    device: wgpu::Device,
    queue: wgpu::Queue,
    info: wgpu::AdapterInfo,
    ray_query: bool,
    ray_query_available: bool,
    pipeline: wgpu::ComputePipeline,
    module: wgpu::ShaderModule,
    max_binding: u64,
    errors: Arc<Mutex<Vec<String>>>,
    cache: Mutex<Option<GpuScene>>,
    /// Two-level scenes (instances): kernel and buffers, see `pipeline.rs`.
    tl: Mutex<Option<pipeline::TlState>>,
}

pub(crate) fn panic_text(p: &(dyn std::any::Any + Send)) -> String {
    p.downcast_ref::<&str>()
        .map(|s| s.to_string())
        .or_else(|| p.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "unknown panic".into())
}

pub(crate) fn mb(b: u64) -> f64 {
    b as f64 / (1u64 << 20) as f64
}

impl GpuContext {
    /// Pick an adapter and build the pipeline. `ray_query` selects the hardware-traversal
    /// kernel (needs feature `hw-rt` and an adapter exposing ray queries); `allow_software`
    /// admits CPU-emulated adapters such as llvmpipe / lavapipe / WARP.
    pub fn create(
        cfg: &RendererConfig,
        ray_query: bool,
        allow_software: bool,
    ) -> Result<GpuContext, String> {
        match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            GpuContext::create_inner(cfg, ray_query, allow_software)
        })) {
            Ok(r) => r,
            Err(p) => Err(format!("wgpu panicked: {}", panic_text(p.as_ref()))),
        }
    }

    fn create_inner(
        cfg: &RendererConfig,
        ray_query: bool,
        allow_software: bool,
    ) -> Result<GpuContext, String> {
        if ray_query && !cfg!(feature = "hw-rt") {
            return Err("built without the `hw-rt` feature".into());
        }
        let ads = enumerate(cfg)?;
        if ads.is_empty() {
            return Err(format!(
                "no GPU adapter found (APIs tried: {:?})",
                backends(cfg)
            ));
        }
        let mut rejected = Vec::new();
        let mut cands = Vec::new();
        for ad in ads {
            let i = ad.get_info();
            let why = if is_software(&i) && !allow_software {
                Err("software adapter (set FORMA_RENDER_ALLOW_SOFTWARE_GPU=1 to use it)".into())
            } else {
                check_adapter(&ad, ray_query)
            };
            match why {
                Ok(()) => cands.push(ad),
                Err(e) => rejected.push(format!("{} [{:?}]: {e}", i.name, i.backend)),
            }
        }
        cands.sort_by_key(|a| rank(&a.get_info()));
        let Some(ad) = cands.into_iter().next() else {
            return Err(format!("no usable adapter: {}", rejected.join("; ")));
        };
        let info = ad.get_info();
        let al = ad.limits();
        let ray_query_available = ad
            .features()
            .contains(wgpu::Features::EXPERIMENTAL_RAY_QUERY);
        #[cfg_attr(
            not(feature = "hw-rt"),
            expect(unused_mut, reason = "only mutated for ray queries")
        )]
        let mut feats = wgpu::Features::empty();
        let mut limits = wgpu::Limits::downlevel_defaults().using_resolution(al.clone());
        limits.max_storage_buffer_binding_size = al.max_storage_buffer_binding_size;
        limits.max_buffer_size = al.max_buffer_size;
        limits.max_storage_buffers_per_shader_stage = al.max_storage_buffers_per_shader_stage;
        limits.max_compute_workgroup_storage_size = al.max_compute_workgroup_storage_size;
        #[cfg_attr(
            not(feature = "hw-rt"),
            expect(unused_mut, reason = "only mutated for ray queries")
        )]
        let mut experimental = wgpu::ExperimentalFeatures::disabled();
        #[cfg(feature = "hw-rt")]
        if ray_query {
            feats |= wgpu::Features::EXPERIMENTAL_RAY_QUERY;
            limits = limits.using_minimum_supported_acceleration_structure_values();
            limits.max_acceleration_structures_per_shader_stage =
                al.max_acceleration_structures_per_shader_stage.max(1);
            limits.max_buffers_and_acceleration_structures_per_shader_stage =
                al.max_buffers_and_acceleration_structures_per_shader_stage;
            // SAFETY: wgpu requires the caller to acknowledge that its experimental features
            // (here ray queries) may still contain implementation bugs that cause undefined
            // behaviour through otherwise safe calls. We accept that only with the opt-in
            // `hw-rt` feature, only on adapters advertising EXPERIMENTAL_RAY_QUERY, and only
            // when the ray-query backend is requested (or tried first by `Auto`); all uses go
            // through validated wgpu calls inside error scopes.
            experimental = unsafe { wgpu::ExperimentalFeatures::enabled() };
        }
        let (device, queue) = pollster::block_on(ad.request_device(&wgpu::DeviceDescriptor {
            label: Some("forma-render"),
            required_features: feats,
            required_limits: limits,
            experimental_features: experimental,
            ..Default::default()
        }))
        .map_err(|e| format!("device request failed on {}: {e}", info.name))?;
        let errors = Arc::new(Mutex::new(Vec::<String>::new()));
        {
            let e = Arc::clone(&errors);
            device.on_uncaptured_error(Arc::new(move |err: wgpu::Error| {
                if let Ok(mut v) = e.lock() {
                    v.push(err.to_string());
                }
            }));
            let e = Arc::clone(&errors);
            device.set_device_lost_callback(move |reason, msg| {
                if let Ok(mut v) = e.lock() {
                    v.push(format!("device lost ({reason:?}): {msg}"));
                }
            });
        }
        let dl = device.limits();
        let max_binding = dl.max_storage_buffer_binding_size.min(dl.max_buffer_size);
        let scope = Scope::push(&device);
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("forma-render kernel"),
            source: wgpu::ShaderSource::Wgsl(crate::kernels::source(ray_query).into()),
        });
        let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("forma-render path tracer"),
            layout: None,
            module: &module,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        scope.pop().map_err(|e| format!("shader/pipeline: {e}"))?;
        Ok(GpuContext {
            device,
            queue,
            info,
            ray_query,
            ray_query_available,
            pipeline,
            module,
            max_binding: cfg
                .max_storage_binding_bytes
                .map_or(max_binding, |c| c.min(max_binding)),
            errors,
            cache: Mutex::new(None),
            tl: Mutex::new(None),
        })
    }

    pub fn uses_ray_query(&self) -> bool {
        self.ray_query
    }
    pub fn ray_query_available(&self) -> bool {
        self.ray_query_available
    }
    pub fn adapter_name(&self) -> String {
        self.info.name.clone()
    }
    pub fn adapter_type(&self) -> String {
        format!("{:?}", self.info.device_type)
    }
    pub fn driver(&self) -> String {
        format!("{} {}", self.info.driver, self.info.driver_info)
            .trim()
            .to_string()
    }
    pub fn api(&self) -> String {
        format!("{:?}", self.info.backend)
    }
    /// Effective per-binding storage limit in bytes (adapter limit, capped by the config).
    pub fn max_storage_binding(&self) -> u64 {
        self.max_binding
    }

    fn take_errors(&self) -> Result<(), String> {
        let mut v = self
            .errors
            .lock()
            .map_err(|_| "error log poisoned".to_string())?;
        if v.is_empty() {
            Ok(())
        } else {
            let e = v.join("; ");
            v.clear();
            Err(e)
        }
    }

    fn wait(&self) -> Result<(), String> {
        self.device
            .poll(wgpu::PollType::wait_indefinitely())
            .map(|_| ())
            .map_err(|e| format!("device poll: {e}"))
    }
}

/// Validation + out-of-memory + internal error scopes, popped together (innermost first).
struct Scope {
    guards: Vec<wgpu::ErrorScopeGuard>,
}

impl Scope {
    fn push(device: &wgpu::Device) -> Scope {
        let guards = vec![
            device.push_error_scope(wgpu::ErrorFilter::Validation),
            device.push_error_scope(wgpu::ErrorFilter::OutOfMemory),
            device.push_error_scope(wgpu::ErrorFilter::Internal),
        ];
        Scope { guards }
    }

    fn pop(mut self) -> Result<(), String> {
        let mut errs = Vec::new();
        while let Some(g) = self.guards.pop() {
            if let Some(e) = pollster::block_on(g.pop()) {
                errs.push(e.to_string());
            }
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs.join("; "))
        }
    }
}
