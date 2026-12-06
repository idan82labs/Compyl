//! GPU backend tests (feature `gpu`): T-G1 (CPU↔GPU equivalence), T-U4 (RNG bit-exactness),
//! GPU camera rays, T-G3 (ray query vs software, needs an RT adapter), T-G5 (fallback),
//! T-G6 (binding limits). Software adapters (llvmpipe, lavapipe, WARP) are allowed here; a
//! machine without any adapter prints SKIP.
#![cfg(feature = "gpu")]

mod common;

use common::{heavy, loadavg, settings};
use forma_render::gpu::GpuContext;
use forma_render::rng::{pcg_hash, Rng};
use forma_render::scene::camera::{camera_ray, pack_camera};
use forma_render::scene::pack::Params;
use forma_render::{scenes, Backend, RenderError, RenderOutput, Renderer, RendererConfig};
use forma_world::film::{FrameMesh, FrameScene, Projection};
use std::sync::Arc;

/// Skip only when no adapter (or no adapter with the feature) exists. A kernel that fails to
/// compile, validate or build its pipeline on an adapter that exists is a failure.
fn skip(name: &str, e: &dyn std::fmt::Display) {
    let msg = e.to_string();
    assert!(
        !(msg.contains("shader") || msg.contains("Validation") || msg.contains("pipeline")),
        "{name}: the kernel failed on an available adapter: {msg}"
    );
    println!("SKIP {name}: no usable GPU adapter ({msg})");
}

fn cfg() -> RendererConfig {
    RendererConfig {
        auto_allows_software_adapter: true,
        ..RendererConfig::from_env()
    }
}

fn gpu(name: &str) -> Option<Renderer> {
    match Renderer::with_config(Backend::Gpu, &cfg()) {
        Ok(r) => {
            println!(
                "{name}: GPU adapter {:?} ({:?}, {:?})",
                r.info().adapter,
                r.info().adapter_type,
                r.info().api
            );
            Some(r)
        }
        Err(e) => {
            skip(name, &e);
            None
        }
    }
}

/// Count of pixels whose largest channel differs by more than `rel` (relative).
fn beyond(a: &RenderOutput, b: &RenderOutput, rel: f32) -> usize {
    a.color
        .iter()
        .zip(&b.color)
        .filter(|(x, y)| {
            (0..3).any(|c| (x[c] - y[c]).abs() > rel * x[c].abs().max(y[c].abs()).max(1e-6))
        })
        .count()
}

#[test]
fn t_g1_cpu_gpu_equivalence_cornell() {
    let Some(g) = gpu("T-G1") else { return };
    let full = heavy("T-G1 full size (running reduced 160×90 × 32 spp instead)");
    let (w, h, spp) = if full { (320, 180, 256) } else { (160, 90, 32) };
    let scene = scenes::cornell(w, h);
    let s = settings(spp, 16, 1);
    let c = Renderer::new(Backend::Cpu).expect("cpu");
    let l0 = loadavg();
    let a = common::render(&c, &scene, &s);
    let b = common::render(&g, &scene, &s);
    assert_eq!(
        b.diagnostics.backend, "gpu",
        "GPU render fell back: {:?}",
        b.diagnostics.fallback_reason
    );
    let psnr = forma_render::metrics::psnr_linear(&a.color, &b.color);
    let n3 = beyond(&a, &b, 1e-3);
    let n4 = beyond(&a, &b, 1e-4);
    let frac = n3 as f64 / a.color.len() as f64;
    println!(
        "T-G1 cornell {w}x{h} {spp} spp: PSNR {psnr:.1} dB, {n3}/{} px > 1e-3 rel ({:.3}%), {n4} px > 1e-4 rel; cpu {:.2}s gpu {:.2}s (loadavg {l0})",
        a.color.len(),
        100.0 * frac,
        a.diagnostics.render_s,
        b.diagnostics.render_s
    );
    assert!(psnr >= 80.0 && frac <= 0.001);
    // Centre-ray AOVs: a pixel centre grazing an edge may pick the neighbour object under
    // different float rounding; allow the same 0.1 % budget.
    let id_diff = a
        .object_id
        .iter()
        .zip(&b.object_id)
        .filter(|(x, y)| x != y)
        .count();
    let depth_err = a
        .depth
        .iter()
        .zip(&b.depth)
        .zip(a.object_id.iter().zip(&b.object_id))
        .filter(|(_, (i, j))| i == j)
        .map(|((x, y), _)| (x - y).abs() / x.abs().max(1e-6))
        .fold(0f32, f32::max);
    println!("T-G1 AOVs: {id_diff} object-id pixels differ, max depth rel err {depth_err:.2e}");
    assert!(id_diff as f64 <= 0.001 * a.color.len() as f64 && depth_err <= 1e-4);
}

#[test]
fn t_g1_all_light_kinds_match_cpu() {
    let Some(g) = gpu("T-G1 lights") else { return };
    let c = Renderer::new(Backend::Cpu).expect("cpu");
    let s = settings(8, 8, 3);
    for name in [
        "sun",
        "point",
        "spot",
        "area",
        "ellipse",
        "world",
        "character",
    ] {
        let scene = scenes::by_name(name, 96, 54).expect("scene");
        let a = common::render(&c, &scene, &s);
        let b = common::render(&g, &scene, &s);
        let psnr = forma_render::metrics::psnr_linear(&a.color, &b.color);
        let frac = beyond(&a, &b, 1e-3) as f64 / a.color.len() as f64;
        println!(
            "T-G1 {name}: PSNR {psnr:.1} dB, {:.3}% px > 1e-3 rel",
            100.0 * frac
        );
        assert!(psnr >= 80.0 && frac <= 0.001, "{name}");
    }
}

fn ctx(name: &str) -> Option<GpuContext> {
    match GpuContext::create(&cfg(), false, true) {
        Ok(c) => Some(c),
        Err(e) => {
            skip(name, &e);
            None
        }
    }
}

fn base_params(scene: &FrameScene) -> Params {
    let [w, h] = scene.camera.resolution;
    Params {
        w,
        h,
        seed: 1234,
        sample_index: 77,
        cam: pack_camera(&scene.camera),
        ..Default::default()
    }
}

#[test]
fn t_u4_rng_bit_exact() {
    let Some(g) = ctx("T-U4") else { return };
    let scene = scenes::studio("world", 1024, 1024);
    let prep = Renderer::new(Backend::Cpu)
        .expect("cpu")
        .prepare(&scene)
        .expect("prepare");
    let p = base_params(&scene);
    let out = g.debug_dispatch(&prep, "debug_rng", &p).expect("dispatch");
    let mut bad = 0;
    for pix in 0..(1024 * 1024) as u32 {
        let v = out[4 * pix as usize];
        let mut r = Rng::new(pix, p.sample_index, p.seed);
        let (a, b, c) = (r.next_u32(), r.next_u32(), r.f());
        if v[0].to_bits() != pcg_hash(pix)
            || v[1].to_bits() != a
            || v[2].to_bits() != b
            || v[3].to_bits() != c.to_bits()
        {
            bad += 1;
        }
    }
    println!(
        "T-U4: {} inputs × (pcg_hash, 2 × next_u32, f), {bad} mismatches",
        1024 * 1024
    );
    assert_eq!(bad, 0);
}

#[test]
fn gpu_camera_rays_equal_cpu() {
    let Some(g) = ctx("GPU camera") else { return };
    let mut scene = scenes::character(160, 90, 0.0);
    let prep = Renderer::new(Backend::Cpu)
        .expect("cpu")
        .prepare(&scene)
        .expect("prepare");
    for label in ["perspective+shift", "orthographic+shift"] {
        scene.camera.shift = [0.08, -0.04];
        if label.starts_with("ortho") {
            scene.camera.projection = Projection::Orthographic(4.5);
        }
        let p = base_params(&scene);
        let out = g
            .debug_dispatch(&prep, "debug_camera", &p)
            .expect("dispatch");
        let mut worst = 0f32;
        for y in 0..90u32 {
            for x in 0..160u32 {
                let i = 4 * (y * 160 + x) as usize;
                let r = camera_ray(&p.cam, 160, 90, x as f32 + 0.5, y as f32 + 0.5);
                let (o, d) = (out[i], out[i + 1]);
                let s = 1.0 + r.o.len();
                worst = worst
                    .max((o[0] - r.o.x).abs() / s)
                    .max((o[1] - r.o.y).abs() / s)
                    .max((o[2] - r.o.z).abs() / s)
                    .max((d[0] - r.d.x).abs())
                    .max((d[1] - r.d.y).abs())
                    .max((d[2] - r.d.z).abs())
                    .max((d[3] - r.depth_k).abs());
            }
        }
        println!("GPU camera {label}: max |GPU − CPU| = {worst:.2e} (CPU rays match FilmCamera::ray/project, see core.rs)");
        assert!(worst <= 1e-5);
    }
}

#[test]
fn t_g3_ray_query_matches_software() {
    let rq = match Renderer::with_config(Backend::GpuRayQuery, &cfg()) {
        Ok(r) => r,
        Err(e) => {
            skip("T-G3", &e);
            return;
        }
    };
    let Some(sw) = gpu("T-G3") else { return };
    let scene = scenes::cornell(320, 180);
    let s = settings(64, 0, 1);
    let a = common::render(&sw, &scene, &s);
    let b = common::render(&rq, &scene, &s);
    let psnr = forma_render::metrics::psnr_linear(&a.color, &b.color);
    println!("T-G3 depth 1: PSNR {psnr:.1} dB");
    assert!(psnr >= 60.0);
}

#[test]
fn t_g5_fallback_without_gpu_api() {
    let none = RendererConfig {
        gpu_backends: "none".into(),
        ..cfg()
    };
    let auto = Renderer::with_config(Backend::Auto, &none).expect("auto never fails");
    println!(
        "T-G5 auto with no GPU API: backend {} reason {:?}",
        auto.info().backend,
        auto.info().fallback_reason
    );
    assert_eq!(auto.info().backend, "cpu");
    assert!(auto
        .info()
        .fallback_reason
        .as_deref()
        .is_some_and(|r| r.contains("no GPU API")));
    assert!(matches!(
        Renderer::with_config(Backend::Gpu, &none),
        Err(RenderError::Unavailable(_))
    ));
    assert!(matches!(
        Renderer::with_config(Backend::GpuRayQuery, &none),
        Err(RenderError::Unavailable(_))
    ));
    let out = common::render(&auto, &scenes::cornell(32, 18), &settings(2, 2, 1));
    assert_eq!(out.diagnostics.backend, "cpu");
    assert!(out.diagnostics.to_json().contains("no GPU API"));
    // Default policy: Auto skips software adapters and says so.
    let def = Renderer::with_config(Backend::Auto, &RendererConfig::from_env()).expect("auto");
    println!(
        "T-G5 auto (default policy): backend {} reason {:?}",
        def.info().backend,
        def.info().fallback_reason
    );
}

/// A flat grid of `n × n` quads (`2 n²` triangles) under the Cornell camera.
fn big_scene(n: u32) -> FrameScene {
    let mut s = scenes::cornell(64, 36);
    s.meshes.retain(|m| m.name.contains("light"));
    let mut pos = Vec::with_capacity(((n + 1) * (n + 1)) as usize);
    for j in 0..=n {
        for i in 0..=n {
            let (x, y) = (i as f32 / n as f32, j as f32 / n as f32);
            pos.push([
                -1.0 + 2.0 * x,
                -1.0 + 2.0 * y,
                0.01 * ((37.0 * x).sin() * (23.0 * y).cos()),
            ]);
        }
    }
    let mut tris = Vec::with_capacity((2 * n * n) as usize);
    for j in 0..n {
        for i in 0..n {
            let a = j * (n + 1) + i;
            tris.push([a, a + 1, a + n + 2]);
            tris.push([a, a + n + 2, a + n + 1]);
        }
    }
    let nt = tris.len();
    s.meshes.push(FrameMesh {
        name: "grid".into(),
        object_id: 99,
        positions: Arc::new(pos),
        tris: Arc::new(tris),
        normals: None,
        tri_material: Arc::new(vec![0; nt]),
        topology_key: 0xb16,
        deforming: false,
    });
    s
}

#[test]
fn t_g6_binding_limits_split_or_fall_back() {
    if !heavy("T-G6") {
        return;
    }
    let scene = big_scene(1000);
    let s = settings(1, 2, 1);
    for cap_mb in [None, Some(64u64)] {
        let c = RendererConfig {
            max_storage_binding_bytes: cap_mb.map(|m| m << 20),
            ..cfg()
        };
        let r = match Renderer::with_config(Backend::Gpu, &c) {
            Ok(r) => r,
            Err(e) => {
                skip("T-G6", &e);
                return;
            }
        };
        let prep = r.prepare(&scene).expect("prepare");
        let out = r.render(&prep, &s).expect("render must not fail");
        println!(
            "T-G6 {} tris, binding cap {:?} MB: backend {}, fallback {:?}, peak RSS {:?} MB",
            prep.triangle_count(),
            cap_mb,
            out.diagnostics.backend,
            out.diagnostics.fallback_reason,
            out.diagnostics.peak_rss_mb
        );
        if cap_mb.is_some() {
            assert_eq!(out.diagnostics.backend, "cpu");
            assert!(out
                .diagnostics
                .fallback_reason
                .as_deref()
                .is_some_and(|r| r.contains("storage-binding limit")));
        }
        assert!(out.color.iter().all(|c| c.iter().all(|v| v.is_finite())));
    }
}

/// After `update` (refit) the GPU re-uploads in place; the image must equal a GPU render of
/// a freshly prepared frame bit for bit, and the CPU render to the T-G1 pixel budget.
#[test]
fn gpu_follows_refit_across_frames() {
    let Some(g) = gpu("GPU refit") else { return };
    let c = Renderer::new(Backend::Cpu).expect("cpu");
    let s = settings(4, 8, 2);
    let mut prep = g.prepare(&scenes::character(96, 54, 0.0)).expect("prepare");
    let _ = g.render(&prep, &s).expect("frame 0 uploads the scene");
    for arm in [0.2f32, 0.4, 0.6] {
        let scene = scenes::character(96, 54, arm);
        g.update(&mut prep, &scene).expect("update");
        assert_eq!(prep.accel_stats().mode, "refit");
        let a = g.render(&prep, &s).expect("gpu after refit");
        let fresh = g
            .render(&g.prepare(&scene).expect("prepare"), &s)
            .expect("gpu fresh");
        let b = c.render(&prep, &s).expect("cpu");
        let frac = beyond(&a, &b, 1e-3) as f64 / a.color.len() as f64;
        println!(
            "GPU refit frame arm={arm}: equals fresh upload: {}; {:.3}% px > 1e-3 rel vs CPU",
            a.color == fresh.color,
            100.0 * frac
        );
        assert_eq!(a.diagnostics.backend, "gpu");
        assert!(a.color == fresh.color && frac <= 0.001);
    }
}
