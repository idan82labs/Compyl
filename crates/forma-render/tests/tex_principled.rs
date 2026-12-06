//! Materials track, D5: Principled v2 parity — furnace tests (energy conservation ≤ 1 %)
//! for the multiple-scattering GGX metal and the layered dielectric, F82 tint and
//! specular IOR level against closed forms. CPU integrator; the WGSL port is compared in
//! `tex_gpu.rs`.

mod common;

use std::sync::Arc;

use common::settings;
use forma_render::math::V3;
use forma_render::shading::principled::{f0_from_ior, f82, f82_b, record_words};
use forma_render::{scenes, Backend, Renderer};
use forma_world::film::{FrameScene, Input, MaterialInputs};

/// The white furnace (`scenes::furnace`, world radiance 1) with the ball's material
/// replaced; `v2`: as a film/2 material (Principled v2), else the v1 constant material.
fn furnace(base: f32, metallic: f32, roughness: f32, v2: bool) -> FrameScene {
    let mut s = scenes::furnace(24, 24);
    let m = &mut s.materials[0];
    m.base_color = [base; 3];
    m.metallic = metallic;
    m.roughness = roughness;
    if v2 {
        let mut inp = MaterialInputs::from_constants(m);
        inp.base_color = Input::Const([base; 3]);
        m.inputs = Some(Arc::new(inp));
    }
    s
}

/// Mean radiance over the central 12×12 pixels (all on the ball).
fn ball_mean(scene: &FrameScene) -> f64 {
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    let o = common::render(&r, scene, &settings(256, 64, 7));
    let mut acc = 0.0;
    for y in 6..18 {
        for x in 6..18 {
            let p = o.color[y * 24 + x];
            acc += f64::from(p[0] + p[1] + p[2]) / 3.0;
        }
    }
    acc / 144.0
}

#[test]
fn furnace_white_metal_conserves_energy_with_multiscatter() {
    let mut worst = 0f64;
    for r in [0.1f32, 0.3, 0.5, 0.7, 1.0] {
        let v1 = ball_mean(&furnace(1.0, 1.0, r, false));
        let v2 = ball_mean(&furnace(1.0, 1.0, r, true));
        println!("white metal r {r}: v1 (single scattering) {v1:.4}, v2 {v2:.4}");
        worst = worst.max((v2 - 1.0).abs());
    }
    println!("white metal furnace: worst |1 − L| = {worst:.4}");
    assert!(worst <= 0.01, "{worst}");
}

#[test]
fn furnace_white_dielectric_conserves_energy() {
    let mut worst = 0f64;
    for r in [0.0f32, 0.2, 0.5, 0.8, 1.0] {
        let v1 = ball_mean(&furnace(1.0, 0.0, r, false));
        let v2 = ball_mean(&furnace(1.0, 0.0, r, true));
        println!("white dielectric r {r}: v1 {v1:.4}, v2 {v2:.4}");
        worst = worst.max((v2 - 1.0).abs());
    }
    println!("white dielectric furnace: worst |1 − L| = {worst:.4}");
    assert!(worst <= 0.01, "{worst}");
}

#[test]
fn furnace_never_gains_energy_for_coloured_and_mixed_materials() {
    // Coloured bases reflect less than white; nothing exceeds the white furnace.
    for (b, m, r) in [(0.5f32, 0.0f32, 0.5f32), (0.8, 1.0, 0.4), (0.9, 0.5, 0.9)] {
        let v2 = ball_mean(&furnace(b, m, r, true));
        println!("base {b} metallic {m} r {r}: {v2:.4}");
        assert!((0.3..=1.0 + 0.01).contains(&v2), "{v2}");
    }
}

#[test]
fn f82_tint_and_ior_level_closed_forms() {
    // F82 tint 1 is plain Schlick; at cos = 1/7 the tinted curve is Schlick × tint.
    let f0 = V3::splat(0.6);
    let b1 = f82_b(f0, V3::ONE);
    assert!(b1.max_c().abs() < 1e-7);
    let tint = V3::from_arr([0.5, 0.8, 1.0]);
    let b = f82_b(f0, tint);
    let c = 1.0f32 / 7.0;
    let s = 1.0 - c;
    let schlick = 0.6 * (1.0 - s.powi(5)) + s.powi(5);
    let f = f82(c, f0, b);
    for (k, t) in [0.5f32, 0.8, 1.0].iter().enumerate() {
        let want = schlick * t;
        let got = f.arr()[k];
        assert!((got - want).abs() < 1e-5, "channel {k}: {got} vs {want}");
    }
    // Specular IOR Level 0.5 keeps IOR 1.5 (f0 0.04); level 1 doubles f0; 0 removes it.
    let w = |lvl: f32| record_words(1.5, 2.0 * lvl, [1.0; 3]);
    let eta = |w: [u32; 10]| f32::from_bits(w[1]);
    assert!((eta(w(0.5)) - 1.5).abs() < 1e-6);
    assert!((f0_from_ior(eta(w(1.0))) - 0.08).abs() < 1e-6);
    assert!((eta(w(0.0)) - 1.0).abs() < 1e-6);
}

/// Normal-mapped shading (`bsdf::eval_mapped` / `sample_mapped`): with the mapped normal equal
/// to the smooth one it is the plain BSDF; with a tilted mapped normal, sampling is consistent
/// with evaluation (the MC albedo equals the integral of `eval_mapped`) and never gains energy.
#[test]
fn normal_mapped_bsdf_is_consistent_and_reduces_to_the_plain_one() {
    use forma_render::math::v3;
    use forma_render::rng::Rng;
    use forma_render::scene::pack::MatRec;
    use forma_render::shading::bsdf::{self, Lobes};
    let m = MatRec {
        base: V3::splat(0.8),
        metallic: 0.0,
        emission: V3::ZERO,
        roughness: 0.4,
    };
    let wo = v3(0.5f32.sin(), 0.0, 0.5f32.cos());
    let l = Lobes::new(&m, wo.z);
    let z = v3(0.0, 0.0, 1.0);
    let mut rng = Rng::new(3, 4, 5);
    for _ in 0..1000 {
        let wi = v3(rng.f() - 0.5, rng.f() - 0.5, rng.f()).norm();
        let (a, pa) = bsdf::eval(&l, wo, wi);
        let (b, pb) = bsdf::eval_mapped(&l, wo, wi, z, z, 0).expect("not rejected");
        assert!((a - b).max_c().abs() <= 1e-6 * a.max_c().max(1.0) && (pa - pb).abs() <= 1e-5);
    }
    // Smooth normal tilted 35° from the valid-reflection normal; mapped normal 50° the other way.
    let ns = v3(0.6f32.sin(), 0.0, 0.6f32.cos());
    let nr = v3(-(0.9f32.sin()), 0.0, 0.9f32.cos());
    let n = 400_000;
    let mut mc = 0f64;
    for _ in 0..n {
        if let Some((_, w, _)) = bsdf::sample_mapped(&l, wo, (rng.f(), rng.f(), rng.f()), ns, nr) {
            mc += f64::from(w.lum());
        }
    }
    mc /= f64::from(n);
    // Midpoint integral of eval over the sphere (light-sample evaluation, sampled = 0, differs
    // from sampling only where a sampled specular direction is kept: compare to within that).
    let (nt, np) = (400, 400);
    let mut quad = 0f64;
    for i in 0..nt {
        let ct = -1.0 + 2.0 * (i as f32 + 0.5) / nt as f32;
        let st = (1.0 - ct * ct).max(0.0).sqrt();
        for j in 0..np {
            let ph = 2.0 * std::f32::consts::PI * (j as f32 + 0.5) / np as f32;
            let wi = v3(st * ph.cos(), st * ph.sin(), ct);
            if let Some((f, _)) = bsdf::eval_mapped(&l, wo, wi, ns, nr, 0) {
                quad += f64::from(f.lum());
            }
        }
    }
    quad *= 4.0 * std::f64::consts::PI / f64::from(nt * np);
    println!("tilted normal map: sampled albedo {mc:.4}, integral of eval {quad:.4}");
    assert!(mc <= 1.0 && quad <= 1.0);
    assert!((mc - quad).abs() <= 0.01, "{mc} vs {quad}");
}
