//! One JSON line of diagnostics per render.

use crate::renderer::{BackendInfo, RenderSettings};
use crate::scene::Prepared;

/// Everything measured about one render. [`Diagnostics::to_json`] gives the one-line record.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Diagnostics {
    pub backend: &'static str,
    pub requested_backend: &'static str,
    pub adapter: Option<String>,
    pub adapter_type: Option<String>,
    pub driver: Option<String>,
    pub api: Option<String>,
    pub fallback_reason: Option<String>,
    pub ray_query_available: bool,
    pub ray_query_used: bool,
    pub cpu_threads: usize,
    pub frame: i32,
    pub width: u32,
    pub height: u32,
    pub triangles: usize,
    pub lights: usize,
    pub emissive_triangles: usize,
    /// `"build"`, `"refit"` or `"rebuild"`.
    pub bvh_mode: &'static str,
    pub bvh_build_ms: f64,
    pub bvh_refit_ms: f64,
    pub tier: &'static str,
    pub spp: u32,
    pub spp_requested: u32,
    pub max_bounces: u32,
    pub seed: u32,
    pub time_budget_s: Option<f64>,
    pub rays: u64,
    pub mrays_per_s: f64,
    pub render_s: f64,
    pub denoiser: &'static str,
    pub denoise_s: f64,
    pub wall_s: f64,
    /// Peak resident set size of the process (Linux `VmHWM`), MB.
    pub peak_rss_mb: Option<f64>,
    pub loadavg_1m: Option<f64>,
    pub notes: Vec<String>,
}

impl Diagnostics {
    pub(crate) fn start(info: &BackendInfo, prep: &Prepared, s: &RenderSettings) -> Self {
        let a = prep.accel_stats();
        Diagnostics {
            backend: info.backend,
            requested_backend: info.requested,
            adapter: info.adapter.clone(),
            adapter_type: info.adapter_type.clone(),
            driver: info.driver.clone(),
            api: info.api.clone(),
            fallback_reason: info.fallback_reason.clone(),
            ray_query_available: info.ray_query_available,
            ray_query_used: info.backend == "gpu-ray-query",
            cpu_threads: info.cpu_threads,
            frame: prep.frame,
            width: prep.width,
            height: prep.height,
            triangles: prep.triangle_count(),
            lights: prep.lights.len(),
            emissive_triangles: prep.ltris.len(),
            bvh_mode: a.mode,
            bvh_build_ms: a.build_ms,
            bvh_refit_ms: a.refit_ms,
            tier: match s.tier {
                crate::Tier::Proof => "proof",
                crate::Tier::Preview => "preview",
                crate::Tier::Final => "final",
            },
            spp: 0,
            spp_requested: s.spp,
            max_bounces: s.max_bounces,
            seed: s.seed,
            time_budget_s: s.time_budget.map(|d| d.as_secs_f64()),
            loadavg_1m: loadavg_1m(),
            notes: prep.notes.clone(),
            ..Default::default()
        }
    }

    /// The single-line JSON record.
    pub fn to_json(&self) -> String {
        let mut j = Json::default();
        j.s("backend", Some(self.backend));
        j.s("requested_backend", Some(self.requested_backend));
        j.s("adapter", self.adapter.as_deref());
        j.s("adapter_type", self.adapter_type.as_deref());
        j.s("driver", self.driver.as_deref());
        j.s("api", self.api.as_deref());
        j.s("fallback_reason", self.fallback_reason.as_deref());
        j.raw("ray_query_available", self.ray_query_available.to_string());
        j.raw("ray_query_used", self.ray_query_used.to_string());
        j.raw("cpu_threads", self.cpu_threads.to_string());
        j.raw("frame", self.frame.to_string());
        j.raw("width", self.width.to_string());
        j.raw("height", self.height.to_string());
        j.raw("triangles", self.triangles.to_string());
        j.raw("lights", self.lights.to_string());
        j.raw("emissive_triangles", self.emissive_triangles.to_string());
        j.s("bvh_mode", Some(self.bvh_mode));
        j.num("bvh_build_ms", self.bvh_build_ms, 3);
        j.num("bvh_refit_ms", self.bvh_refit_ms, 3);
        j.s("tier", Some(self.tier));
        j.raw("spp", self.spp.to_string());
        j.raw("spp_requested", self.spp_requested.to_string());
        j.raw("max_bounces", self.max_bounces.to_string());
        j.raw("seed", self.seed.to_string());
        j.opt_num("time_budget_s", self.time_budget_s, 3);
        j.raw("rays", self.rays.to_string());
        j.num("mrays_per_s", self.mrays_per_s, 2);
        j.num("render_s", self.render_s, 4);
        j.s("denoiser", Some(self.denoiser));
        j.num("denoise_s", self.denoise_s, 4);
        j.num("wall_s", self.wall_s, 4);
        j.opt_num("peak_rss_mb", self.peak_rss_mb, 1);
        j.opt_num("loadavg_1m", self.loadavg_1m, 2);
        let notes: Vec<String> = self.notes.iter().map(|n| quote(n)).collect();
        j.raw("notes", format!("[{}]", notes.join(",")));
        j.finish()
    }
}

/// JSON string literal with escaping.
pub fn quote(s: &str) -> String {
    let mut o = String::with_capacity(s.len() + 2);
    o.push('"');
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            '\r' => o.push_str("\\r"),
            '\t' => o.push_str("\\t"),
            c if (c as u32) < 0x20 => o.push_str(&format!("\\u{:04x}", c as u32)),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

/// Tiny ordered JSON-object builder.
#[derive(Default)]
pub struct Json(Vec<String>);

impl Json {
    pub fn raw(&mut self, k: &str, v: String) {
        self.0.push(format!("{}:{}", quote(k), v));
    }
    pub fn s(&mut self, k: &str, v: Option<&str>) {
        self.raw(k, v.map_or_else(|| "null".to_string(), quote));
    }
    pub fn num(&mut self, k: &str, v: f64, digits: usize) {
        self.raw(
            k,
            if v.is_finite() {
                format!("{v:.digits$}")
            } else {
                "null".into()
            },
        );
    }
    pub fn opt_num(&mut self, k: &str, v: Option<f64>, digits: usize) {
        match v {
            Some(v) => self.num(k, v, digits),
            None => self.raw(k, "null".into()),
        }
    }
    pub fn finish(self) -> String {
        format!("{{{}}}", self.0.join(","))
    }
}

/// Peak resident set size (`VmHWM`) in MB; `None` off Linux.
pub fn peak_rss_mb() -> Option<f64> {
    let s = std::fs::read_to_string("/proc/self/status").ok()?;
    s.lines().find_map(|l| {
        let r = l.strip_prefix("VmHWM:")?;
        let kb: f64 = r.trim().trim_end_matches("kB").trim().parse().ok()?;
        Some(kb / 1024.0)
    })
}

/// 1-minute load average (`/proc/loadavg`); `None` off Linux.
pub fn loadavg_1m() -> Option<f64> {
    std::fs::read_to_string("/proc/loadavg")
        .ok()?
        .split_whitespace()
        .next()?
        .parse()
        .ok()
}
