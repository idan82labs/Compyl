//! `forma-render` command line.
//!
//! ```text
//! forma-render info                         adapters, backends, capabilities (JSON) — the "doctor"
//! forma-render demo <scene> [options]       render a built-in scene
//! forma-render bench [options]              BVH build/refit and render throughput (JSON lines)
//! forma-render export <scene> <dir> [--size WxH]   write the scene for tools/cycles_ref.py
//! forma-render compare <test.pfm> <ref.pfm>  mean-luminance ratio, PSNR, SSIM (JSON)
//!
//! options: --backend auto|cpu|gpu|gpu-ray-query  --size WxH  --tier proof|preview|final
//!          --spp N  --bounces N  --seed N  --time SECONDS  --denoise none|atrous|oidn|auto
//!          --exposure EV  --out STEM  --passes  --scene NAME (bench)  --frames N (bench)
//! ```

use std::process::ExitCode;
use std::time::{Duration, Instant};

use forma_render::diag::{loadavg_1m, quote, Json};
use forma_render::{scenes, Backend, Denoise, RenderSettings, Renderer, Tier};

fn opt<'a>(args: &'a [String], name: &str) -> Option<&'a str> {
    args.iter()
        .position(|a| a == name)
        .and_then(|i| args.get(i + 1))
        .map(String::as_str)
}

fn parse_size(args: &[String], default: (u32, u32)) -> Result<(u32, u32), String> {
    match opt(args, "--size") {
        None => Ok(default),
        Some(s) => {
            let (w, h) = s.split_once('x').ok_or("--size wants WxH")?;
            Ok((
                w.parse().map_err(|_| "bad width")?,
                h.parse().map_err(|_| "bad height")?,
            ))
        }
    }
}

fn num<T: std::str::FromStr>(args: &[String], name: &str) -> Result<Option<T>, String> {
    match opt(args, name) {
        None => Ok(None),
        Some(s) => s
            .parse()
            .map(Some)
            .map_err(|_| format!("bad value for {name}: {s}")),
    }
}

fn settings(args: &[String]) -> Result<RenderSettings, String> {
    let tier = match opt(args, "--tier").unwrap_or("preview") {
        "proof" => Tier::Proof,
        "preview" => Tier::Preview,
        "final" => Tier::Final,
        t => return Err(format!("unknown tier {t}")),
    };
    let mut s = RenderSettings::tier(tier);
    if let Some(v) = num(args, "--spp")? {
        s.spp = v;
    }
    if let Some(v) = num(args, "--bounces")? {
        s.max_bounces = v;
    }
    if let Some(v) = num(args, "--seed")? {
        s.seed = v;
    }
    if let Some(v) = num::<f64>(args, "--time")? {
        s.time_budget = Some(Duration::from_secs_f64(v));
    }
    if let Some(v) = num(args, "--exposure")? {
        s.exposure = v;
    }
    if let Some(d) = opt(args, "--denoise") {
        s.denoise = match d {
            "none" => Denoise::None,
            "atrous" => Denoise::Atrous,
            "oidn" => Denoise::Oidn,
            "auto" => Denoise::Auto,
            _ => return Err(format!("unknown denoiser {d}")),
        };
    }
    Ok(s)
}

fn backend(args: &[String]) -> Result<Backend, String> {
    let b = opt(args, "--backend").unwrap_or("auto");
    Backend::parse(b).ok_or_else(|| format!("unknown backend {b}"))
}

fn info() -> Result<(), String> {
    let mut j = Json::default();
    j.s(
        "crate",
        Some(concat!("forma-render ", env!("CARGO_PKG_VERSION"))),
    );
    let feats: Vec<String> = [
        ("cpu", cfg!(feature = "cpu")),
        ("gpu", cfg!(feature = "gpu")),
        ("hw-rt", cfg!(feature = "hw-rt")),
        ("oidn", cfg!(feature = "oidn")),
        ("exr", cfg!(feature = "exr")),
    ]
    .iter()
    .filter(|f| f.1)
    .map(|f| quote(f.0))
    .collect();
    j.raw("features", format!("[{}]", feats.join(",")));
    j.raw(
        "cpu_threads",
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .to_string(),
    );
    #[cfg(feature = "gpu")]
    {
        let cfg = forma_render::RendererConfig::from_env();
        let ads: Vec<String> = forma_render::gpu::adapter_report(&cfg)
            .iter()
            .map(|a| a.to_json())
            .collect();
        j.raw("adapters", format!("[{}]", ads.join(",")));
        j.s("gpu_backends_env", Some(&cfg.gpu_backends));
    }
    #[cfg(not(feature = "gpu"))]
    j.raw("adapters", "null".into());
    for b in [Backend::Auto, Backend::Gpu, Backend::GpuRayQuery] {
        let mut k = Json::default();
        match Renderer::new(b) {
            Ok(r) => {
                let i = r.info();
                k.s("backend", Some(i.backend));
                k.s("adapter", i.adapter.as_deref());
                k.s("fallback_reason", i.fallback_reason.as_deref());
                k.raw("ray_query_available", i.ray_query_available.to_string());
            }
            Err(e) => k.s("error", Some(&e.to_string())),
        }
        j.raw(&format!("new_{}", b.name().replace('-', "_")), k.finish());
    }
    println!("{}", j.finish());
    Ok(())
}

fn demo(args: &[String]) -> Result<(), String> {
    let name = args.get(2).ok_or("demo needs a scene name")?;
    let (w, h) = parse_size(args, (640, 360))?;
    let scene = scenes::by_name(name, w, h)
        .ok_or_else(|| format!("unknown scene {name}; one of {:?}", scenes::NAMES))?;
    let r = Renderer::new(backend(args)?).map_err(|e| e.to_string())?;
    let s = settings(args)?;
    let prep = r.prepare(&scene).map_err(|e| e.to_string())?;
    let out = r.render(&prep, &s).map_err(|e| e.to_string())?;
    let stem = opt(args, "--out").unwrap_or(name);
    if args.iter().any(|a| a == "--passes") {
        out.save_all(stem).map_err(|e| e.to_string())?;
        if let Some(n) = &out.color_noisy {
            forma_render::output::pfm::write_pfm(
                std::path::Path::new(&format!("{stem}_noisy.pfm")),
                out.width,
                out.height,
                n,
            )
            .map_err(|e| e.to_string())?;
        }
    } else {
        out.save_png(format!("{stem}.png"))
            .map_err(|e| e.to_string())?;
        out.save_pfm(format!("{stem}.pfm"))
            .map_err(|e| e.to_string())?;
    }
    println!("{}", out.diagnostics.to_json());
    Ok(())
}

fn bench(args: &[String]) -> Result<(), String> {
    let name = opt(args, "--scene").unwrap_or("character");
    let (w, h) = parse_size(args, (640, 360))?;
    let frames: u32 = num(args, "--frames")?.unwrap_or(12);
    let r = Renderer::new(backend(args)?).map_err(|e| e.to_string())?;
    let mut s = settings(args)?;
    if opt(args, "--spp").is_none() {
        s.spp = 16;
    }
    if opt(args, "--denoise").is_none() {
        s.denoise = Denoise::None;
    }
    let scene = scenes::by_name(name, w, h).ok_or("unknown scene")?;
    let t = Instant::now();
    let mut prep = r.prepare(&scene).map_err(|e| e.to_string())?;
    let prep_ms = t.elapsed().as_secs_f64() * 1e3;
    let out = r.render(&prep, &s).map_err(|e| e.to_string())?;
    let mut j = Json::default();
    j.s("bench", Some("render"));
    j.s("scene", Some(name));
    j.num("prepare_ms", prep_ms, 2);
    j.raw("diag", out.diagnostics.to_json());
    println!("{}", j.finish());
    if name == "character" {
        // Arm swing 0..-69°: refit per frame vs a fresh build.
        let (mut refit, mut rebuild) = (0.0, 0.0);
        for f in 0..frames {
            let a = -1.2 * f as f32 / (frames.max(2) - 1) as f32;
            let sc = scenes::character(w, h, a);
            r.update(&mut prep, &sc).map_err(|e| e.to_string())?;
            refit += prep.accel_stats().refit_ms + prep.accel_stats().build_ms;
            let t = Instant::now();
            let fresh = r.prepare(&sc).map_err(|e| e.to_string())?;
            rebuild += fresh.accel_stats().build_ms;
            let _ = t;
        }
        let out2 = r.render(&prep, &s).map_err(|e| e.to_string())?;
        let mut j = Json::default();
        j.s("bench", Some("refit"));
        j.raw("frames", frames.to_string());
        j.num("refit_ms_per_frame", refit / f64::from(frames), 3);
        j.num("rebuild_ms_per_frame", rebuild / f64::from(frames), 3);
        j.num("mrays_per_s_after_refit", out2.diagnostics.mrays_per_s, 2);
        j.opt_num("loadavg_1m", loadavg_1m(), 2);
        println!("{}", j.finish());
    }
    Ok(())
}

fn export(args: &[String]) -> Result<(), String> {
    let name = args.get(2).ok_or("export needs a scene")?;
    let dir = args.get(3).ok_or("export needs a directory")?;
    let (w, h) = parse_size(args, (640, 360))?;
    let scene = scenes::by_name(name, w, h).ok_or("unknown scene")?;
    let hash = forma_render::export::write(&scene, std::path::Path::new(dir))
        .map_err(|e| e.to_string())?;
    println!("{{\"export\":{},\"hash\":\"{hash:016x}\"}}", quote(dir));
    Ok(())
}

fn compare(args: &[String]) -> Result<(), String> {
    let read = |i: usize| {
        let p = args.get(i).ok_or("compare needs two PFM files")?;
        forma_render::output::pfm::read_pfm(std::path::Path::new(p))
            .map_err(|e| format!("{p}: {e}"))
    };
    let (w, h, a) = read(2)?;
    let (w2, h2, b) = read(3)?;
    if (w, h) != (w2, h2) {
        return Err(format!("size mismatch: {w}x{h} vs {w2}x{h2}"));
    }
    let m = forma_render::metrics::compare(&a, &b, w as usize, h as usize);
    let mut j = Json::default();
    j.num("lum_ratio", m.lum_ratio, 5);
    j.num("psnr_db", m.psnr_db, 2);
    j.num("ssim", m.ssim, 4);
    j.num(
        "psnr_linear_db",
        forma_render::metrics::psnr_linear(&a, &b),
        2,
    );
    println!("{}", j.finish());
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().collect();
    let r = match args.get(1).map(String::as_str) {
        Some("info") | Some("doctor") => info(),
        Some("demo") => demo(&args),
        Some("bench") => bench(&args),
        Some("export") => export(&args),
        Some("compare") => compare(&args),
        _ => Err(format!(
            "usage: forma-render info | demo <scene> [opts] | bench [opts] | export <scene> <dir> | compare <a.pfm> <b.pfm>\nscenes: {:?}",
            scenes::NAMES
        )),
    };
    match r {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("forma-render: {e}");
            ExitCode::FAILURE
        }
    }
}
