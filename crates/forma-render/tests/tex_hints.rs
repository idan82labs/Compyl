//! film/2 render hints (materials track, D0): the Cycles integrator settings a pulled frame
//! carries. Neutral hints are bit-identical to no hints; each hint moves the image the way
//! Cycles' does; CPU and GPU agree with hints on (GPU part needs feature `gpu`).

mod common;

use common::settings;
use forma_render::{scenes, Backend, RenderOutput, Renderer};
use forma_world::film::{FrameScene, PixelFilter, RenderHints};

fn neutral() -> RenderHints {
    RenderHints {
        max_bounces: 1000,
        diffuse_bounces: 1000,
        glossy_bounces: 1000,
        transmission_bounces: 1000,
        transparent_bounces: 1000,
        clamp_direct: 0.0,
        clamp_indirect: 0.0,
        filter_glossy: 0.0,
        pixel_filter: PixelFilter::Box,
        filter_width: 1.0,
        caustics_reflective: true,
        caustics_refractive: true,
    }
}

fn with(mut scene: FrameScene, h: RenderHints) -> FrameScene {
    scene.render_hints = Some(h);
    scene
}

fn mean(o: &RenderOutput) -> f64 {
    o.color
        .iter()
        .map(|c| (c[0] + c[1] + c[2]) as f64 / 3.0)
        .sum::<f64>()
        / o.color.len() as f64
}

fn cpu() -> Renderer {
    Renderer::new(Backend::Cpu).expect("cpu")
}

#[test]
fn neutral_hints_are_bit_identical_to_none() {
    let r = cpu();
    let s = settings(8, 8, 3);
    let a = common::render(&r, &scenes::cornell(48, 32), &s);
    let b = common::render(&r, &with(scenes::cornell(48, 32), neutral()), &s);
    assert!(a.color == b.color, "neutral hints changed the image");
}

#[test]
fn per_type_bounce_limits_of_zero_mean_direct_light_only() {
    // Cycles: diffuse_bounces = glossy_bounces = 0 keeps direct light on the first surface;
    // the next surface adds only its emission (MIS-weighted against NEE). In expectation that
    // is the engine's `max_bounces = 0` image (full-weight NEE at the only vertex).
    let r = cpu();
    let mut h = neutral();
    h.diffuse_bounces = 0;
    h.glossy_bounces = 0;
    let per_type = common::render(&r, &with(scenes::cornell(48, 32), h), &settings(256, 8, 3));
    let direct = common::render(&r, &scenes::cornell(48, 32), &settings(256, 0, 3));
    let full = common::render(&r, &scenes::cornell(48, 32), &settings(256, 8, 3));
    let (a, b, c) = (mean(&per_type), mean(&direct), mean(&full));
    println!("cornell mean: per-type 0 {a:.5}, max_bounces 0 {b:.5}, all {c:.5}");
    assert!((a / b - 1.0).abs() < 0.01, "{a} {b}");
    assert!(a < 0.9 * c);
}

#[test]
fn clamp_bounds_every_sample() {
    // 1 spp so a pixel is one path: with clamp_direct = clamp_indirect = c each contribution
    // has |r|+|g|+|b| ≤ 3c, and a path of 3 vertices adds at most 3 per vertex (emission hit,
    // light NEE, light hit by the BSDF ray).
    let r = cpu();
    let s = settings(1, 2, 5);
    let mut h = neutral();
    h.clamp_direct = 0.01;
    h.clamp_indirect = 0.01;
    h.max_bounces = 2;
    let o = common::render(&r, &with(scenes::cornell(48, 32), h), &s);
    let worst = o
        .color
        .iter()
        .map(|c| c[0].abs() + c[1].abs() + c[2].abs())
        .fold(0f32, f32::max);
    println!("clamp 0.01, 2 bounces: worst pixel sum {worst:.5}");
    assert!(worst <= 3.0 * 0.03 * 3.0 + 1e-5, "{worst}");
}

#[test]
fn blackman_harris_filter_blurs_but_keeps_energy() {
    let r = cpu();
    let s = settings(64, 8, 3);
    let a = common::render(&r, &scenes::cornell(48, 32), &s);
    let mut h = neutral();
    h.pixel_filter = PixelFilter::BlackmanHarris;
    h.filter_width = 1.5;
    let b = common::render(&r, &with(scenes::cornell(48, 32), h), &s);
    let (ma, mb) = (mean(&a), mean(&b));
    println!("cornell mean: box {ma:.4}, BH 1.5 {mb:.4}");
    // Same image energy within noise (the filter only redistributes it across pixels).
    assert!((mb / ma - 1.0).abs() < 0.03, "{ma} {mb}");
    assert!(a.color != b.color);
}

#[cfg(feature = "gpu")]
#[test]
fn cpu_gpu_agree_with_cycles_default_hints() {
    use common::loadavg;
    use forma_render::RendererConfig;
    let cfg = RendererConfig {
        auto_allows_software_adapter: true,
        ..RendererConfig::from_env()
    };
    let g = match Renderer::with_config(Backend::Gpu, &cfg) {
        Ok(g) => g,
        Err(e) => {
            println!("SKIP: no GPU adapter ({e})");
            return;
        }
    };
    let scene = with(scenes::cornell(80, 45), RenderHints::cycles_defaults());
    let s = settings(16, 16, 1);
    let l0 = loadavg();
    let a = common::render(&cpu(), &scene, &s);
    let b = common::render(&g, &scene, &s);
    assert_eq!(
        b.diagnostics.backend, "gpu",
        "{:?}",
        b.diagnostics.fallback_reason
    );
    let psnr = forma_render::metrics::psnr_linear(&a.color, &b.color);
    let n3 = a
        .color
        .iter()
        .zip(&b.color)
        .filter(|(x, y)| {
            (0..3).any(|c| (x[c] - y[c]).abs() > 1e-3 * x[c].abs().max(y[c].abs()).max(1e-6))
        })
        .count();
    let frac = n3 as f64 / a.color.len() as f64;
    println!(
        "hints CPU vs GPU: PSNR {psnr:.1} dB, {n3} px > 1e-3 rel ({:.3}%) (loadavg {l0})",
        100.0 * frac
    );
    // Same bar as T-G1.
    assert!(psnr >= 80.0 && frac <= 0.001);
}
