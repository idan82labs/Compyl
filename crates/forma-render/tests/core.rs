//! R8 §8 unit and integrator tests that need neither a GPU nor Blender:
//! T-U1 (BVH invariants), T-U2 (traversal vs brute force), T-U3 (BSDF + white furnace),
//! T-I4 (thread-count determinism), T-I5 (refit render == rebuild render), camera semantics
//! against `FilmCamera::{ray, project}`, and the public API contract.

mod common;

use common::{heavy, render, settings};
use forma_render::accel::bvh::Node;
use forma_render::accel::trace::{tri_hit, Geo, Hit};
use forma_render::math::{v3, V3};
use forma_render::rng::Rng;
use forma_render::scene::camera::{camera_ray, pack_camera};
use forma_render::scene::pack::{MatRec, NONE, SMOOTH_BIT};
use forma_render::shading::bsdf::{self, Lobes};
use forma_render::{scenes, Backend, Denoise, RenderError, RenderSettings, Renderer, Tier};
use forma_world::film::Projection;
use std::f32::consts::PI;

fn cpu() -> Renderer {
    Renderer::new(Backend::Cpu).expect("cpu renderer")
}

// ------------------------------------------------------------------------------------ T-U1

fn node_box(n: &Node) -> (V3, V3) {
    (n.bmin, n.bmax)
}

fn contains(outer: (V3, V3), inner: (V3, V3), eps: f32) -> bool {
    let (a, b) = outer;
    let (c, d) = inner;
    c.x >= a.x - eps
        && c.y >= a.y - eps
        && c.z >= a.z - eps
        && d.x <= b.x + eps
        && d.y <= b.y + eps
        && d.z <= b.z + eps
}

/// Every packed slot is in exactly one leaf; children are inside parents; leaves contain
/// their triangles. Returns the number of leaves.
fn check_bvh(geo: &Geo, order: &[u32]) -> usize {
    let n = geo.tris.len();
    let mut seen = vec![0u8; n];
    let mut leaves = 0;
    let mut stack = vec![0usize];
    while let Some(ni) = stack.pop() {
        let nd = geo.nodes[ni];
        if nd.count > 0 {
            leaves += 1;
            for i in nd.left_first..nd.left_first + nd.count {
                seen[i as usize] += 1;
                let t = geo.tris[i as usize];
                for p in [t.v0, t.v0 + t.e1, t.v0 + t.e2] {
                    let eps = 1e-5 * (1.0 + p.x.abs().max(p.y.abs()).max(p.z.abs()));
                    assert!(
                        contains(node_box(&nd), (p, p), eps),
                        "leaf {ni} misses a vertex"
                    );
                }
            }
        } else {
            for c in [nd.left_first as usize, nd.left_first as usize + 1] {
                assert!(c > ni, "child {c} allocated before parent {ni}");
                assert!(
                    contains(node_box(&nd), node_box(&geo.nodes[c]), 0.0),
                    "child outside"
                );
                stack.push(c);
            }
        }
    }
    assert!(
        seen.iter().all(|&s| s == 1),
        "a triangle is in zero or several leaves"
    );
    let mut o = order.to_vec();
    o.sort_unstable();
    assert!(
        o.iter().enumerate().all(|(i, &p)| p as usize == i),
        "leaf order not a permutation"
    );
    for (slot, t) in geo.tris.iter().enumerate() {
        assert_eq!(t.flags & !SMOOTH_BIT, order[slot], "prim id of slot {slot}");
    }
    leaves
}

#[test]
fn t_u1_bvh_invariants_and_refit_bounds() {
    let r = cpu();
    for (name, scene) in [
        ("cornell", scenes::cornell(64, 36)),
        ("character", scenes::character(64, 36, 0.0)),
    ] {
        let prep = r.prepare(&scene).expect("prepare");
        let leaves = check_bvh(&prep.geo(), prep.bvh_prim_order());
        println!(
            "T-U1 {name}: {} tris, {} nodes, {leaves} leaves",
            prep.triangle_count(),
            prep.bvh_nodes().len()
        );
    }
    // Refit with unchanged geometry reproduces the built bounds exactly.
    let scene = scenes::character(64, 36, 0.0);
    let mut prep = r.prepare(&scene).expect("prepare");
    let built: Vec<Node> = prep.bvh_nodes().to_vec();
    r.update(&mut prep, &scene).expect("update");
    assert_eq!(prep.accel_stats().mode, "refit");
    assert_eq!(
        prep.bvh_nodes(),
        built.as_slice(),
        "refit of unchanged geometry changed bounds"
    );
    // Refit after posing: invariants hold and every node box is tight (the union of its
    // children / triangles), i.e. what a rebuild of the same tree topology would produce.
    let posed = scenes::character(64, 36, 0.6);
    r.update(&mut prep, &posed).expect("update");
    assert_eq!(prep.accel_stats().mode, "refit");
    let geo = prep.geo();
    check_bvh(&geo, prep.bvh_prim_order());
    let mut tight = 0usize;
    for (ni, nd) in geo.nodes.iter().enumerate() {
        let (mut lo, mut hi) = (V3::splat(f32::MAX), V3::splat(-f32::MAX));
        if nd.count > 0 {
            for i in nd.left_first..nd.left_first + nd.count {
                let t = geo.tris[i as usize];
                for p in [t.v0, t.v0 + t.e1, t.v0 + t.e2] {
                    lo = lo.min(p);
                    hi = hi.max(p);
                }
            }
        } else {
            for c in [nd.left_first as usize, nd.left_first as usize + 1] {
                lo = lo.min(geo.nodes[c].bmin);
                hi = hi.max(geo.nodes[c].bmax);
            }
        }
        let eps = 1e-5 * (1.0 + hi.max_c().abs().max(lo.x.abs()));
        let err = (lo - nd.bmin)
            .max_c()
            .abs()
            .max((nd.bmin - lo).max_c())
            .max((hi - nd.bmax).max_c().abs())
            .max((nd.bmax - hi).max_c());
        assert!(err <= eps, "node {ni} not tight after refit: {err}");
        tight += 1;
    }
    println!("T-U1 refit: {tight} nodes tight after posing");
}

// ------------------------------------------------------------------------------------ T-U2

fn brute(geo: &Geo, o: V3, d: V3, tmax: f32) -> Hit {
    let mut best = Hit {
        t: tmax,
        tri: NONE,
        u: 0.0,
        v: 0.0,
        inst: NONE,
    };
    let mut best_prim = NONE;
    for (i, tr) in geo.tris.iter().enumerate() {
        let (t, u, v) = tri_hit(tr, o, d);
        let prim = tr.flags & !SMOOTH_BIT;
        if t < best.t || (t == best.t && t < tmax && prim < best_prim) {
            best = Hit {
                t,
                tri: i as u32,
                u,
                v,
                inst: NONE,
            };
            best_prim = prim;
        }
    }
    best
}

/// Random rays: half camera rays, half from random points inside the scene box in random
/// directions. Returns (rays, mismatches, max relative t error).
fn traversal_vs_brute(scene: &forma_world::film::FrameScene, n: u32) -> (u32, u32, f32) {
    let r = cpu();
    let prep = r.prepare(scene).expect("prepare");
    let geo = prep.geo();
    let root = geo.nodes[0];
    let cam = pack_camera(&scene.camera);
    let [w, h] = scene.camera.resolution;
    let mut rng = Rng::new(7, 0, 11);
    let (mut bad, mut max_rel) = (0u32, 0f32);
    for k in 0..n {
        let (o, d) = if k % 2 == 0 {
            let c = camera_ray(&cam, w, h, rng.f() * w as f32, rng.f() * h as f32);
            (c.o, c.d)
        } else {
            let lerp = |a: f32, b: f32, t: f32| a + (b - a) * t;
            let o = v3(
                lerp(root.bmin.x, root.bmax.x, rng.f()),
                lerp(root.bmin.y, root.bmax.y, rng.f()),
                lerp(root.bmin.z, root.bmax.z, rng.f()),
            );
            let z = 1.0 - 2.0 * rng.f();
            let rr = (1.0 - z * z).max(0.0).sqrt();
            let phi = 2.0 * PI * rng.f();
            (o, v3(rr * phi.cos(), rr * phi.sin(), z))
        };
        let a = geo.trace(o, d, f32::MAX, false);
        let b = brute(&geo, o, d, f32::MAX);
        let ok = if a.tri == NONE || b.tri == NONE {
            a.tri == b.tri
        } else {
            let rel = (a.t - b.t).abs() / b.t.max(1e-6);
            max_rel = max_rel.max(rel);
            rel <= 1e-4
        };
        if !ok {
            bad += 1;
        }
        // Any-hit agrees with closest-hit on whether something is hit.
        assert_eq!(geo.trace(o, d, f32::MAX, true).tri == NONE, a.tri == NONE);
    }
    (n, bad, max_rel)
}

#[test]
fn t_u2_traversal_matches_brute_force_cornell() {
    let n = if cfg!(debug_assertions) {
        2_000
    } else {
        10_000
    };
    let (n, bad, rel) = traversal_vs_brute(&scenes::cornell(320, 180), n);
    println!("T-U2 cornell: {n} rays, {bad} mismatches, max rel t err {rel:.2e}");
    assert_eq!(bad, 0);
}

#[test]
fn t_u2_traversal_matches_brute_force_character() {
    if !heavy("T-U2 character") {
        return;
    }
    let (n, bad, rel) = traversal_vs_brute(&scenes::character(320, 180, 0.3), 4_000);
    println!("T-U2 character (240k tris, brute force instead of obvhs): {n} rays, {bad} mismatches, max rel t err {rel:.2e}");
    assert_eq!(bad, 0);
}

// ------------------------------------------------------------------------------------ T-U3

fn lobes(base: f32, metallic: f32, roughness: f32, cos_o: f32) -> Lobes {
    let m = MatRec {
        base: V3::splat(base),
        metallic,
        emission: V3::ZERO,
        roughness,
    };
    Lobes::new(&m, cos_o)
}

/// Midpoint-rule integral over the full sphere of `f(wi)` with `nt × np` cells (uniform in
/// cos θ and φ, so every cell has solid angle 4π / (nt·np)).
fn sphere_integral(nt: u32, np: u32, f: impl Fn(V3) -> f64) -> f64 {
    let mut s = 0f64;
    for i in 0..nt {
        let z = -1.0 + 2.0 * (i as f32 + 0.5) / nt as f32;
        let r = (1.0 - z * z).max(0.0).sqrt();
        for j in 0..np {
            let phi = 2.0 * PI * (j as f32 + 0.5) / np as f32;
            s += f(v3(r * phi.cos(), r * phi.sin(), z));
        }
    }
    s * 4.0 * std::f64::consts::PI / f64::from(nt * np)
}

#[test]
fn t_u3_vndf_pdf_integrates_to_one() {
    let (nt, np) = if cfg!(debug_assertions) {
        (600, 1200)
    } else {
        (2048, 4096)
    };
    let mut worst = 0f64;
    for rough in [0.3f32, 0.5, 0.75, 1.0] {
        let alpha = (rough * rough).max(1e-3);
        let a2 = alpha * alpha;
        for theta_o in [0.0f32, 40.0, 75.0] {
            let t = theta_o.to_radians();
            let wo = v3(t.sin(), 0.0, t.cos());
            // VNDF reflection pdf over *all* outgoing directions (including below the
            // horizon, where the renderer discards the sample): D(h) / (4 (1 + Λ(wo)) wo.z).
            let lo = bsdf::ggx_lambda(a2, wo.z);
            let integral = sphere_integral(nt, np, |wi| {
                let h = (wo + wi).norm();
                if h.z <= 0.0 || wo.dot(h) <= 0.0 || !h.is_finite() {
                    return 0.0;
                }
                f64::from(bsdf::ggx_d(a2, h.z) / (4.0 * (1.0 + lo) * wo.z))
            });
            worst = worst.max((integral - 1.0).abs());
            println!("T-U3 vndf pdf: roughness {rough} θo {theta_o}° ∫pdf = {integral:.4}");
            assert!((integral - 1.0).abs() <= 0.01, "∫pdf = {integral}");
        }
    }
    println!("T-U3 vndf pdf: worst |∫pdf − 1| = {worst:.4}");
}

#[test]
fn t_u3_energy_and_sampling_consistency() {
    let (nt, np) = if cfg!(debug_assertions) {
        (400, 800)
    } else {
        (1500, 3000)
    };
    let n_mc = if cfg!(debug_assertions) {
        100_000
    } else {
        1_000_000
    };
    let mut max_albedo = 0f64;
    let mut worst_mc = 0f64;
    for metallic in [0.0f32, 1.0] {
        for rough in [0.0f32, 0.1, 0.3, 0.5, 0.7, 1.0] {
            for theta_o in [0.0f32, 45.0, 80.0] {
                let t = theta_o.to_radians();
                let wo = v3(t.sin(), 0.0, t.cos());
                let l = lobes(1.0, metallic, rough, wo.z);
                // Directional albedo by sampling: E[f cos / pdf].
                let mut rng = Rng::new(1, 2, 3);
                let mut acc = 0f64;
                for _ in 0..n_mc {
                    if let Some((_, w, _)) = bsdf::sample(&l, wo, rng.f(), rng.f(), rng.f()) {
                        acc += f64::from(w.lum());
                    }
                }
                let mc = acc / f64::from(n_mc);
                max_albedo = max_albedo.max(mc);
                assert!(
                    mc <= 1.0 + 3e-3,
                    "energy gain: metallic {metallic} rough {rough} θo {theta_o}: {mc}"
                );
                // Sampling is consistent with eval: ∫ f cos dω (quadrature) == E[f cos/pdf].
                // Only where the quadrature resolves the lobe (roughness ≥ 0.3).
                if rough >= 0.3 {
                    let quad = sphere_integral(nt, np, |wi| {
                        let (fc, _) = bsdf::eval(&l, wo, wi);
                        f64::from(fc.lum())
                    });
                    let rel = (mc - quad).abs() / quad.max(1e-9);
                    worst_mc = worst_mc.max(rel);
                    assert!(rel <= 0.01, "sample/eval mismatch: m {metallic} r {rough} θo {theta_o}: mc {mc} quad {quad}");
                }
            }
        }
    }
    println!("T-U3 energy: max directional albedo {max_albedo:.4} (≤ 1); sample-vs-eval worst rel {worst_mc:.4}");
}

#[test]
fn t_u3_white_furnace() {
    if !heavy("T-U3 furnace") {
        return;
    }
    let r = cpu();
    let mut s = settings(1024, 64, 1);
    s.denoise = Denoise::None;
    let out = render(&r, &scenes::furnace(64, 36), &s);
    let mean = forma_render::metrics::mean_lum(&out.color);
    // The ball covers the image centre; every pixel (ball or background) must be 1.
    let c = out.color[(18 * 64 + 32) as usize];
    println!(
        "T-U3 furnace: mean {mean:.4}, centre pixel {:.4} (1024 spp, 64 bounces)",
        c[1]
    );
    assert!((mean - 1.0).abs() <= 0.01, "furnace mean {mean}");
}

// ------------------------------------------------------------------------------------ T-I4

#[test]
fn t_i4_determinism_across_thread_counts() {
    let scene = scenes::character(96, 54, 0.2);
    let s = settings(4, 8, 9);
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .expect("pool");
        pool.install(|| render(&cpu(), &scene, &s))
    };
    let a = run(1);
    let b = run(4);
    assert!(a.color == b.color && a.albedo == b.albedo && a.normal == b.normal);
    assert!(a.depth == b.depth && a.object_id == b.object_id);
    println!(
        "T-I4: 1 vs 4 threads bit-identical over {} pixels",
        a.color.len()
    );
}

// ------------------------------------------------------------------------------------ T-I5

#[test]
fn t_i5_refit_render_equals_rebuild_render() {
    let r = cpu();
    let s = settings(8, 8, 5);
    let mut prep = r
        .prepare(&scenes::character(128, 72, 0.0))
        .expect("prepare");
    let mut modes = Vec::new();
    for arm in [0.1f32, 0.2, 0.3, 0.45, 0.6] {
        r.update(&mut prep, &scenes::character(128, 72, arm))
            .expect("update");
        modes.push(prep.accel_stats().mode);
    }
    assert!(
        modes.iter().all(|m| *m == "refit"),
        "expected refits, got {modes:?}"
    );
    let refit = r.render(&prep, &s).expect("render");
    let rebuilt = render(&r, &scenes::character(128, 72, 0.6), &s);
    let same = refit.color == rebuilt.color
        && refit.albedo == rebuilt.albedo
        && refit.normal == rebuilt.normal
        && refit.depth == rebuilt.depth
        && refit.object_id == rebuilt.object_id;
    let diff = refit
        .color
        .iter()
        .zip(&rebuilt.color)
        .filter(|(a, b)| a != b)
        .count();
    println!(
        "T-I5: 5 refits {modes:?}; {diff} of {} pixels differ from the rebuilt-BVH render",
        refit.color.len()
    );
    assert!(same, "refit render differs from rebuild render");
    // A topology change rebuilds.
    let mut cornell = r.prepare(&scenes::cornell(32, 18)).expect("prepare");
    r.update(&mut cornell, &scenes::character(32, 18, 0.0))
        .expect("update");
    assert_eq!(cornell.accel_stats().mode, "rebuild");
}

// ------------------------------------------------------------------------------------ camera

fn check_camera(cam: &forma_world::film::FilmCamera, label: &str) {
    let pack = pack_camera(cam);
    let [w, h] = cam.resolution;
    let mut worst_line = 0f64;
    let mut worst_depth = 0f64;
    let mut worst_dir = 0f64;
    let fwd = cam.world_from_camera.rotation * forma_world::math::V3::new(0.0, 0.0, -1.0);
    let eye = cam.world_from_camera.translation;
    for i in 0..3 {
        for j in 0..3 {
            for depth in [1.0, 3.0, 7.0] {
                // A point inside the frustum.
                let (px, py) = (
                    w as f64 * (0.15 + 0.35 * i as f64),
                    h as f64 * (0.15 + 0.35 * j as f64),
                );
                let (o, d) = cam.ray(px, py);
                let t = depth / d.dot(fwd).max(1e-9);
                let p = o + d * t;
                let ([qx, qy], dep) = cam.project(p).expect("in front");
                assert!((qx - px).abs() < 1e-6 * w as f64 && (qy - py).abs() < 1e-6 * h as f64);
                let ray = camera_ray(&pack, w, h, qx as f32, qy as f32);
                let pf = V3::from_f64(p);
                let tt = (pf - ray.o).dot(ray.d);
                let closest = ray.o + ray.d * tt;
                let scale = f64::from((pf - V3::from_f64(eye)).len()).max(1.0);
                worst_line = worst_line.max(f64::from((closest - pf).len()) / scale);
                let our_depth = f64::from(pack.near + tt * ray.depth_k);
                worst_depth = worst_depth.max((our_depth - dep).abs() / dep.max(1e-9));
                let (_, dref) = cam.ray(qx, qy);
                let dref = V3::from_f64(dref).norm();
                worst_dir = worst_dir.max(f64::from((ray.d - dref).len()));
            }
        }
    }
    println!("camera {label}: max off-ray {worst_line:.2e} (rel), depth rel err {worst_depth:.2e}, dir err {worst_dir:.2e}");
    assert!(worst_line <= 1e-5 && worst_depth <= 1e-5 && worst_dir <= 1e-5);
}

#[test]
fn camera_rays_follow_film_camera() {
    let mut cam = scenes::character(320, 180, 0.0).camera;
    check_camera(&cam, "perspective");
    cam.shift = [0.1, -0.05];
    check_camera(&cam, "perspective+shift");
    cam.projection = Projection::Orthographic(4.5);
    check_camera(&cam, "orthographic+shift");
    cam.resolution = [180, 320];
    check_camera(&cam, "orthographic portrait");
}

// ------------------------------------------------------------------------------------ API

#[test]
fn api_backends_never_panic() {
    let auto = Renderer::new(Backend::Auto).expect("auto always succeeds");
    println!(
        "auto -> {} ({:?})",
        auto.info().backend,
        auto.info().fallback_reason
    );
    assert_eq!(cpu().info().backend, "cpu");
    #[cfg(not(feature = "gpu"))]
    {
        assert!(matches!(
            Renderer::new(Backend::Gpu),
            Err(RenderError::Unavailable(_))
        ));
        assert!(auto.info().fallback_reason.is_some());
    }
    let _ = RenderError::InvalidScene(String::new());
}

#[test]
fn api_tiers_outputs_and_diagnostics() {
    let p = RenderSettings::tier(Tier::Proof);
    let v = RenderSettings::tier(Tier::Preview);
    let f = RenderSettings::tier(Tier::Final);
    assert_eq!(
        (
            p.spp,
            p.max_bounces,
            v.spp,
            v.max_bounces,
            f.spp,
            f.max_bounces
        ),
        (4, 3, 32, 8, 1024, 16)
    );
    let r = cpu();
    let mut s = RenderSettings::tier(Tier::Proof);
    s.denoise = Denoise::Atrous;
    let out = render(&r, &scenes::studio("spot", 64, 36), &s);
    assert_eq!(out.color.len(), 64 * 36);
    assert!(out.color_noisy.is_some());
    assert!(out.object_id.iter().any(|&i| i != 0));
    assert!(out.depth.iter().any(|&d| d > 0.0));
    let j = out.diagnostics.to_json();
    for k in [
        "\"backend\"",
        "\"adapter\"",
        "\"fallback_reason\"",
        "\"ray_query_available\"",
        "\"bvh_build_ms\"",
        "\"bvh_refit_ms\"",
        "\"mrays_per_s\"",
        "\"spp\"",
        "\"wall_s\"",
        "\"peak_rss_mb\"",
        "\"denoiser\"",
    ] {
        assert!(j.contains(k), "diagnostics lack {k}: {j}");
    }
    assert!(!j.contains('\n'));
    let dir = std::path::PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("api_outputs");
    std::fs::create_dir_all(&dir).expect("dir");
    out.save_all(dir.join("spot")).expect("save_all");
    for f in [
        "spot.png",
        "spot.pfm",
        "spot_albedo.png",
        "spot_normal.png",
        "spot_depth.png",
        "spot_id.png",
    ] {
        assert!(dir.join(f).exists(), "{f} missing");
    }
    let (w, h, px) = forma_render::output::pfm::read_pfm(&dir.join("spot.pfm")).expect("read");
    assert_eq!((w, h), (64, 36));
    assert!(px == out.color, "PFM round trip is not exact");
}

#[test]
fn api_time_budget_and_degenerate_scenes() {
    let r = cpu();
    let mut s = settings(1_000_000, 4, 1);
    s.time_budget = Some(std::time::Duration::from_millis(300));
    let t = std::time::Instant::now();
    let out = render(&r, &scenes::cornell(64, 36), &s);
    let el = t.elapsed().as_secs_f64();
    println!("time budget 0.3 s: {} spp in {el:.2}s", out.spp);
    assert!(out.spp >= 1 && out.spp < 1_000_000 && el < 3.0);
    // Empty scene: world only.
    let mut empty = scenes::studio("world", 16, 9);
    empty.meshes.clear();
    let out = render(&r, &empty, &settings(2, 4, 1));
    assert!(out.color.iter().all(|c| (c[0] - 0.6).abs() < 1e-6));
    assert!(out.object_id.iter().all(|&i| i == 0));
    // Invalid index is reported, not a panic.
    let mut bad = scenes::cornell(16, 9);
    let m = &mut bad.meshes[0];
    let mut tris = (*m.tris).clone();
    tris.push([0, 1, 1_000_000]);
    m.tris = std::sync::Arc::new(tris);
    let mut tm = (*m.tri_material).clone();
    tm.push(0);
    m.tri_material = std::sync::Arc::new(tm);
    assert!(matches!(r.prepare(&bad), Err(RenderError::InvalidScene(_))));
}
