//! Materials track, D7 (and X3): what textures, Principled v2 and the HDRI cost against the
//! constant-material path on the same scene (CPU, indicative timings with the load average:
//! the machine is shared), and the texture memory of a four-map material (base colour,
//! roughness, metallic, normal) — raw source bytes and the renderer's buffer (RGBA8 words,
//! full mip chain). Map size: `FORMA_TEX_COST_SIZE` (power of two, default 1024; the 4K
//! figure in docs/world/materials.md was measured with 4096 in release).

mod common;
mod tex_common;

use std::sync::Arc;
use std::time::{Duration, Instant};

use common::{loadavg, settings};
use forma_render::diag::peak_rss_mb;
use forma_render::scene::textures::pack_static;
use forma_render::{Backend, Renderer};
use forma_world::film::{
    Channel, ColorSpace, FrameScene, ImageData, Input, MaterialInputs, NormalMap, TexRef,
};
use tex_common::{image, scene, ALL, ALPHA, BASE, NORMAL};

fn mean(c: &[[f32; 3]]) -> f64 {
    c.iter()
        .map(|p| f64::from(p[0] + p[1] + p[2]) / 3.0)
        .sum::<f64>()
        / c.len() as f64
}

/// The same scene with every material constant (film/1: no inputs) and a constant world.
fn constant(mut sc: FrameScene) -> FrameScene {
    for m in &mut sc.materials {
        m.inputs = None;
    }
    sc.environment = None;
    sc.world.radiance = [0.6, 0.65, 0.8];
    sc
}

#[test]
fn textures_v2_and_hdri_overhead_against_the_constant_path() {
    let c = Renderer::new(Backend::Cpu).expect("cpu");
    let (w, h) = (128, 96);
    let s = settings(32, 6, 1);
    let variants: [(&str, FrameScene); 4] = [
        ("constant (film/1)", constant(scene(w, h, 0))),
        ("constant inputs, Principled v2", scene(w, h, 0)),
        (
            "textured (base, normal, alpha), v2",
            scene(w, h, BASE | NORMAL | ALPHA),
        ),
        ("textured + v2 lobes + HDRI", scene(w, h, ALL)),
    ];
    // Interleaved repetitions, best of 3 (prepare + render, i.e. including texture packing).
    let mut best = [Duration::MAX; 4];
    let mut means = [0.0; 4];
    let l0 = loadavg();
    for _ in 0..3 {
        for (i, (_, sc)) in variants.iter().enumerate() {
            let t = Instant::now();
            let out = common::render(&c, sc, &s);
            best[i] = best[i].min(t.elapsed());
            means[i] = mean(&out.color);
            assert!(out.color.iter().flatten().all(|v| v.is_finite()));
        }
    }
    let l1 = loadavg();
    for (i, (name, _)) in variants.iter().enumerate() {
        println!(
            "{name:38} {:>8.1} ms  ×{:.2}  mean {:.4}",
            best[i].as_secs_f64() * 1e3,
            best[i].as_secs_f64() / best[0].as_secs_f64(),
            means[i]
        );
    }
    println!("{w}x{h}, 32 spp, 6 bounces, CPU, best of 3 (loadavg {l0} → {l1}; indicative only)");
    assert!(means.iter().all(|m| *m > 0.01), "{means:?}");
}

#[test]
fn four_map_material_texture_memory() {
    let n: u32 = std::env::var("FORMA_TEX_COST_SIZE")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1024);
    assert!(n.is_power_of_two());
    let texels = (n * n) as usize;
    let rss0 = peak_rss_mb();
    // Only the floor is textured (the card's own leaf texture is dropped).
    let mut sc = constant(scene(16, 16, 0));
    let first = sc.images.len() as u32;
    let maps = [
        ("base", 3u8, ColorSpace::Srgb),
        ("rough", 1, ColorSpace::NonColor),
        ("metal", 1, ColorSpace::NonColor),
        ("normal", 3, ColorSpace::NonColor),
    ];
    let mut raw = 0u64;
    for (k, (id, ch, cs)) in maps.iter().enumerate() {
        let data: Vec<u8> = (0..texels * *ch as usize)
            .map(|i| ((i * (k + 3)) % 251) as u8)
            .collect();
        raw += data.len() as u64;
        sc.images
            .push(image(id, n, n, *ch, *cs, ImageData::U8(data)));
    }
    let floor = sc
        .materials
        .iter_mut()
        .find(|m| m.name == "floor")
        .expect("floor");
    let mut fi = MaterialInputs::from_constants(floor);
    let t = |i: u32, ch: Channel| {
        let mut r = TexRef::plain(first + i);
        r.channel = ch;
        r
    };
    fi.base_color = Input::Tex {
        tex: t(0, Channel::Rgb),
        fallback: [0.5; 3],
    };
    fi.specular_roughness = Input::Tex {
        tex: t(1, Channel::R),
        fallback: 0.5,
    };
    fi.base_metalness = Input::Tex {
        tex: t(2, Channel::R),
        fallback: 0.0,
    };
    fi.normal = Some(NormalMap {
        tex: t(3, Channel::Rgb),
        strength: 1.0,
    });
    floor.inputs = Some(Arc::new(fi));
    let t0 = Instant::now();
    let l0 = loadavg();
    let mut notes = Vec::new();
    let packed = pack_static(&sc, sc.materials.len(), &mut notes).expect("textured");
    let dt = t0.elapsed();
    // RGBA8 word per texel, full chain down to 1×1: (4n² − 1) / 3 texels per map.
    let chain = (4 * texels as u64 - 1) / 3;
    assert_eq!(packed.texel_bytes, 4 * 4 * chain, "{notes:?}");
    let mb = |b: u64| b as f64 / (1u64 << 20) as f64;
    println!(
        "four-map {n}² material: raw source {:.1} MiB (8-bit channels as stored), renderer \
         texels {:.1} MiB (RGBA8 + mips), buffer {:.1} MiB; mip build + pack {dt:?} \
         (loadavg {l0}); peak RSS {:?} → {:?} MB; block compression: not implemented",
        mb(raw),
        mb(packed.texel_bytes),
        mb(4 * packed.data.len() as u64),
        rss0,
        peak_rss_mb()
    );
}
