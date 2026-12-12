//! Materials track, D2/D3: the WGSL texture path against the CPU integrator on one scene
//! that uses every textured feature at once: an sRGB base-colour texture seen at grazing
//! angles (mips + ray-cone LOD), a tangent-space normal map, an alpha cut-out (stochastic
//! transparency in camera rays and shadow rays) and an importance-sampled, rotated HDRI
//! world, and Principled v2 lobes (tinted metal, specular IOR level and tint). Needs feature `gpu`; SKIPs without an adapter (the software adapter is allowed).

mod common;
mod tex_common;

use common::{loadavg, settings};
use forma_render::{Backend, Renderer, RendererConfig};
use tex_common::{scene, ALL, ALPHA, BASE, ENV, NORMAL, V2};

fn agree(feats: u32, what: &str) {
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
    let c = Renderer::new(Backend::Cpu).expect("cpu");
    let sc = scene(64, 48, feats);
    let mut s = settings(16, 6, 1);
    // Ray-cone mips (the Proof / Preview default; Final reads level 0).
    s.texture_lod_bias = -1.0;
    let l0 = loadavg();
    let t0 = std::time::Instant::now();
    let a = common::render(&c, &sc, &s);
    let tc = t0.elapsed();
    let t1 = std::time::Instant::now();
    let b = common::render(&g, &sc, &s);
    let tg = t1.elapsed();
    assert_eq!(
        b.diagnostics.backend, "gpu",
        "{:?}",
        b.diagnostics.fallback_reason
    );
    let mean = |c: &[[f32; 3]]| {
        c.iter()
            .map(|p| f64::from(p[0] + p[1] + p[2]) / 3.0)
            .sum::<f64>()
            / c.len() as f64
    };
    assert!(mean(&a.color) > 0.05, "scene is lit: {}", mean(&a.color));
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
    // Where they differ (diagnostic): the worst pixels with both values.
    let mut worst: Vec<(f32, usize)> = a
        .color
        .iter()
        .zip(&b.color)
        .enumerate()
        .map(|(i, (x, y))| ((0..3).map(|c| (x[c] - y[c]).abs()).fold(0.0, f32::max), i))
        .collect();
    worst.sort_by(|p, q| q.0.total_cmp(&p.0));
    for &(e, i) in worst.iter().take(5).filter(|w| w.0 > 0.0) {
        let (x, y) = (i % 64, i / 64);
        println!(
            "  ({x}, {y}): |Δ| {e:.3e} cpu {:?} gpu {:?}",
            a.color[i], b.color[i]
        );
    }
    println!(
        "{what} CPU vs GPU: mean {:.4} / {:.4}, PSNR {psnr:.1} dB, {n3} px > 1e-3 rel \
         ({:.3}%); cpu {tc:?} gpu(software) {tg:?} (loadavg {l0})",
        mean(&a.color),
        mean(&b.color),
        100.0 * frac
    );
    // Same bar as T-G1.
    assert!(psnr >= 80.0 && frac <= 0.001);
}

#[test]
fn cpu_gpu_agree_hdri_world() {
    agree(ENV, "HDRI");
}

#[test]
fn cpu_gpu_agree_base_colour_mips() {
    agree(BASE, "base colour");
}

#[test]
fn cpu_gpu_agree_normal_map() {
    agree(NORMAL, "normal map");
}

#[test]
fn cpu_gpu_agree_alpha_cutout() {
    agree(ALPHA, "alpha");
}

#[test]
fn cpu_gpu_agree_principled_v2() {
    agree(V2, "principled v2");
}

#[test]
fn cpu_gpu_agree_on_textured_alpha_normal_mapped_hdri_scene() {
    agree(ALL, "all features");
}
