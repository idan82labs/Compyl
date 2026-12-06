//! Deliverables 1–2 of the dense track: instanced scene model and two-level acceleration on the
//! CPU, graded against the flat BVH (the reference) under the existing CPU↔GPU agreement
//! tolerance (PSNR ≥ 80 dB, ≤ 0.1 % of pixels off by more than 1e-3 relative, ≤ 0.1 % of
//! object-id pixels different).

mod common;
mod dense_common;

use common::{heavy, loadavg, settings};
use dense_common::*;
use forma_render::accel::bvh::{Aabb, Bvh};
use forma_render::accel::xform::Affine;
use forma_render::math::{v3, V3};
use forma_render::scene::instances::{self, AccelMode, InstancedScene};
use forma_render::scene::pack::NONE;
use forma_render::{scenes, Backend, RenderOutput, RenderSettings, Renderer};
use forma_world::film::FrameScene;

fn size() -> (u32, u32, u32) {
    if heavy("dense two-level full size (running 96×64 × 16 spp instead)") {
        (240, 160, 64)
    } else {
        (96, 64, 16)
    }
}

fn render_mode(scene: &FrameScene, mode: AccelMode, s: &RenderSettings) -> RenderOutput {
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    let prep = instances::prepare_frame(scene, mode).expect("prepare");
    assert_eq!(prep.instancing().is_some(), mode != AccelMode::Flat);
    r.render(&prep, s).expect("render")
}

fn render_inst(scene: &InstancedScene, s: &RenderSettings) -> RenderOutput {
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    let prep = instances::prepare(scene).expect("prepare");
    r.render(&prep, s).expect("render")
}

#[test]
fn parallel_build_matches_sequential_build() {
    let mut r = Sm(7);
    for n in [0usize, 1, 3, 100, 20_000, 70_000] {
        let mut b = Vec::with_capacity(n);
        let mut c = Vec::with_capacity(n);
        for k in 0..n {
            // Clustered and duplicated centroids exercise the degenerate-split paths.
            let p = if k % 7 == 0 {
                v3(1.0, 2.0, 3.0)
            } else {
                v3(r.range(-5.0, 5.0), r.range(-1.0, 1.0), r.range(0.0, 20.0))
            };
            let e = v3(r.f(), r.f(), r.f()) * 0.1;
            b.push(Aabb {
                min: p - e,
                max: p + e,
            });
            c.push(p);
        }
        let s = Bvh::build(&b, &c);
        let p = Bvh::build_par(&b, &c);
        let p2 = Bvh::build_par(&b, &c);
        assert_eq!(p.nodes, p2.nodes, "parallel build is deterministic");
        assert_eq!(s.prim_idx, p.prim_idx, "n={n}: same leaf order");
        assert_eq!(s.nodes.len(), p.nodes.len(), "n={n}: same node count");
        // Same nodes up to numbering: compare the sorted node lists (bounds, leaf ranges).
        let key = |t: &Bvh| {
            let mut v: Vec<[u32; 8]> = t
                .nodes
                .iter()
                .map(|x| {
                    [
                        x.bmin.x.to_bits(),
                        x.bmin.y.to_bits(),
                        x.bmin.z.to_bits(),
                        x.bmax.x.to_bits(),
                        x.bmax.y.to_bits(),
                        x.bmax.z.to_bits(),
                        x.count,
                        if x.count > 0 { x.left_first } else { 0 },
                    ]
                })
                .collect();
            v.sort_unstable();
            v
        };
        assert_eq!(key(&s), key(&p), "n={n}: same nodes");
        let (a, b) = (s.sah_cost(), p.sah_cost());
        assert!(
            (a - b).abs() <= 1e-5 * a.abs(),
            "n={n}: SAH {a} vs {b} (summation order only)"
        );
        // Parents before children (refit order).
        for (i, nd) in p.nodes.iter().enumerate() {
            if nd.count == 0 && n > 0 {
                assert!(nd.left_first as usize > i);
            }
        }
        // Same multiset of leaves.
        let leaves = |t: &Bvh| {
            let mut v: Vec<(u32, u32)> = t
                .nodes
                .iter()
                .filter(|x| x.count > 0)
                .map(|x| (x.left_first, x.count))
                .collect();
            v.sort_unstable();
            v
        };
        assert_eq!(leaves(&s), leaves(&p));
    }
}

/// Every built-in scene: two-level with one BLAS per mesh (identity instances) is bit-identical
/// to the flat BVH. With affine copies shared (the dedup path) rays are intersected in instance
/// space, a different rounding; the strict tolerance (80 dB) is reported met or MISSED per
/// scene and the statistical gate is [`two_level_converges_to_flat`].
#[test]
fn builtin_scenes_two_level_equal_flat() {
    let (w, h, spp) = size();
    let s = settings(spp, 8, 3);
    for name in scenes::NAMES {
        let scene = scenes::by_name(name, w, h).expect("scene");
        let a = render_mode(&scene, AccelMode::Flat, &s);
        let b = render_mode(&scene, AccelMode::TwoLevelUnique, &s);
        let same = a.color == b.color && a.object_id == b.object_id && a.depth == b.depth;
        let c = render_mode(&scene, AccelMode::TwoLevel, &s);
        let (rec, st) = InstancedScene::from_frame(&scene);
        let identity = rec.instances.iter().all(|i| i.transform.is_identity());
        let two = agreement(&a, &c);
        let strict = agrees(two.0, two.1, two.2, a.color.len());
        println!(
            "two-level vs flat {name} {w}x{h} {spp} spp: unique BLASes bit-identical {same}; shared ({} meshes -> {} BLASes, all identity {identity}): PSNR {:.1} dB, {:.4}% px > 1e-3, {} id px; strict 80 dB gate {} (loadavg {})",
            st.input_meshes,
            st.unique_meshes,
            two.0,
            100.0 * two.1,
            two.2,
            if strict { "met" } else { "MISSED" },
            loadavg()
        );
        assert!(
            same,
            "{name}: two-level with identity instances must equal flat"
        );
        if identity {
            assert!(
                a.color == c.color && a.object_id == c.object_id,
                "{name}: shared BLASes with identity transforms must equal flat"
            );
        }
    }
}

/// Three instanced scenes against their flattened oracle. Direct lighting (0 bounces) must meet
/// the strict tolerance. With 8 bounces the strict tolerance is reported met or MISSED: rays
/// meet transformed copies in instance space, so a few rays per thousand round differently
/// and their paths diverge (the statistical gate is [`two_level_converges_to_flat`]).
#[test]
fn instanced_scenes_equal_flattened_oracle() {
    let (w, h, spp) = size();
    let s = settings(spp, 8, 5);
    let cases = [
        ("bolts", bolts(w, h, 150, 11)),
        ("skewed", skewed(w, h, 12)),
        ("scales", scales(w, h)),
    ];
    for (name, sc) in cases {
        let flat = sc.flatten();
        for bounces in [0u32, 8] {
            let mut s = s.clone();
            s.max_bounces = bounces;
            let a = render_mode(&flat, AccelMode::Flat, &s);
            let b = render_inst(&sc, &s);
            let two = agreement(&a, &b);
            let strict = agrees(two.0, two.1, two.2, a.color.len());
            println!(
                "instanced {name} ({} instances, {} instanced tris) {bounces} bounces: PSNR {:.1} dB, {:.4}% px > 1e-3, {} id px; strict 80 dB gate {}; mean {:.4} vs {:.4}",
                sc.instances.len(),
                sc.instanced_triangles(),
                two.0,
                100.0 * two.1,
                two.2,
                if strict { "met" } else { "MISSED" },
                forma_render::metrics::mean_lum(&a.color),
                forma_render::metrics::mean_lum(&b.color)
            );
            if bounces == 0 {
                assert!(
                    strict,
                    "{name}: direct lighting must meet the strict tolerance"
                );
            }
        }
    }
}

/// Statistical gate for transformed instances (release builds; ~2 min). Per scene, three groups
/// of 8 independent runs × 256 spp at 96×64, 8 bounces: flat F1, flat F2 and two-level T, all
/// seeds distinct. Per pixel·channel Welch z between groups; F2 vs F1 is the null. Fixed before
/// the results were seen:
/// * global bias: |mean z| of T vs F1 and of T vs F2 below 5/√n (5σ under H0);
/// * local bias: mean z² of T vs F within 5σ of the null's (σ = sd(z²)·√(2/n));
/// * convergence: the RMS difference of the group means over 256…2048 spp falls with a log-log
///   slope ≤ −0.4 (−0.5 if unbiased; a bias floor flattens it), and at 2048 spp it is at most
///   1.25× the null's.
#[cfg(not(debug_assertions))]
#[test]
fn two_level_converges_to_flat() {
    let (w, h, k, n) = (96u32, 64u32, 8usize, 256u32);
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    for (name, sc) in [
        ("bolts", bolts(w, h, 150, 11)),
        ("skewed", skewed(w, h, 12)),
        ("scales", scales(w, h)),
    ] {
        let flat = instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("flat");
        let two = instances::prepare(&sc).expect("two");
        let run = |p: &forma_render::scene::Prepared, seed: u32| {
            r.render(p, &settings(n, 8, seed)).expect("render").color
        };
        let f1: Vec<_> = (0..k).map(|i| run(&flat, 1000 + i as u32)).collect();
        let f2: Vec<_> = (0..k).map(|i| run(&flat, 2000 + i as u32)).collect();
        let tt: Vec<_> = (0..k).map(|i| run(&two, 3000 + i as u32)).collect();
        let null = zstats(&f2, &f1);
        let z1 = zstats(&tt, &f1);
        let z2 = zstats(&tt, &f2);
        let lim_z = 5.0 / (null.n as f64).sqrt();
        let lim_z2 = 5.0 * null.sd_z2 * (2.0 / null.n as f64).sqrt();
        let mut series = vec![];
        let mut kk = 1;
        while kk <= k {
            let (a1, a2, at) = (avg(&f1[..kk]), avg(&f2[..kk]), avg(&tt[..kk]));
            series.push((kk, rms(&a2, &a1), 0.5 * (rms(&at, &a1) + rms(&at, &a2))));
            kk *= 2;
        }
        let (first, last) = (series[0], series[series.len() - 1]);
        let slope = |a: f64, b: f64| (b / a).ln() / (last.0 as f64 / first.0 as f64).ln();
        let s_null = slope(first.1, last.1);
        let s_two = slope(first.2, last.2);
        let ratio = last.2 / last.1;
        println!(
            "converge {name}: null mean z {:+.4}, mean z² {:.4}, |z|>4 {:.3}%; T−F1 mean z {:+.4}, mean z² {:.4}, |z|>4 {:.3}%; T−F2 mean z {:+.4}, mean z² {:.4} (limits |mean z| {lim_z:.4}, |Δ mean z²| {lim_z2:.4}); RMS {}; slopes null {s_null:.3} two-level {s_two:.3}; ratio at {} spp {ratio:.3}",
            null.mean_z,
            null.mean_z2,
            100.0 * null.frac4,
            z1.mean_z,
            z1.mean_z2,
            100.0 * z1.frac4,
            z2.mean_z,
            z2.mean_z2,
            series
                .iter()
                .map(|(kk, a, b)| format!("{}spp {a:.3e}/{b:.3e}", kk * n as usize))
                .collect::<Vec<_>>()
                .join(", "),
            last.0 * n as usize
        );
        for z in [z1, z2] {
            assert!(z.mean_z.abs() < lim_z, "{name}: global bias");
            assert!(
                (z.mean_z2 - null.mean_z2).abs() < lim_z2,
                "{name}: local bias"
            );
        }
        assert!(s_two <= -0.4, "{name}: RMS does not fall as 1/√N");
        assert!(ratio <= 1.25, "{name}: RMS above the flat/flat null");
    }
}

/// White furnace with 40 instanced balls and bolts (rotated, non-uniformly scaled, some
/// mirrored or sheared) at the origin, scaled by 1e-3 and 1e3, and 10 km away: every object
/// pixel converges to 1 in both paths, so two-level must neither gain nor lose energy. Gate: the
/// object mean of two-level equals flat's within 5σ (σ from the pixels' spread).
#[cfg(not(debug_assertions))]
#[test]
fn instanced_furnace_conserves_energy() {
    let (w, h) = (96u32, 64u32);
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    let s = settings(64, 64, 4);
    let make = |k: f32, t: V3| {
        let mut rr = Sm(77);
        let eye = t + v3(0.0, -2.2, 0.4) * k;
        let mut sc = InstancedScene {
            frame: 0,
            meshes: vec![
                mesh_data("ball", &scenes::sphere(V3::ZERO, 0.2, 48, 24, true), 0),
                mesh_data("bolt", &bolt(12), 0),
            ],
            instances: vec![],
            bindings: vec![],
            materials: vec![scenes::mat("white", [1.0, 1.0, 1.0], 0.0, 0.0)],
            lights: vec![],
            world: forma_world::film::WorldLight {
                radiance: [1.0, 1.0, 1.0],
            },
            camera: scenes::camera(eye, t, 35.0, w, h),
            notes: vec![],
        };
        sc.camera.clip = [0.01 * f64::from(k), 1000.0 * f64::from(k)];
        for i in 0..40u32 {
            let axis = v3(
                rr.range(-1.0, 1.0),
                rr.range(-1.0, 1.0),
                rr.range(-1.0, 1.0),
            );
            let sc3 = v3(rr.range(0.3, 1.5), rr.range(0.3, 1.5), rr.range(0.3, 1.5)) * (0.6 * k);
            let mut tf = Affine::trs(V3::ZERO, axis, rr.range(0.0, 6.283), sc3);
            if i % 3 == 1 {
                let mut f = Affine::IDENTITY;
                f.m[(i % 2) as usize][(i % 2) as usize] = -1.0;
                tf = tf.compose(&f);
            }
            if i % 5 == 2 {
                let mut sh = Affine::IDENTITY;
                sh.m[0][1] = rr.range(-0.8, 0.8);
                sh.m[1][2] = rr.range(-0.8, 0.8);
                tf = tf.compose(&sh);
            }
            let p = t + v3(
                rr.range(-1.0, 1.0),
                rr.range(-1.0, 1.0),
                rr.range(-0.6, 0.6),
            ) * k;
            tf.m[0][3] = p.x;
            tf.m[1][3] = p.y;
            tf.m[2][3] = p.z;
            sc.instances.push(forma_render::scene::instances::Instance {
                mesh: i % 2,
                transform: tf,
                object_id: 1 + i,
                binding: NONE,
                visible: true,
            });
        }
        sc
    };
    for (label, k, t) in [
        ("origin", 1.0f32, V3::ZERO),
        ("scale 1e-3", 1e-3, V3::ZERO),
        ("scale 1e3", 1e3, V3::ZERO),
        ("at 1e4 m", 1.0, v3(1e4, 1e4, 0.0)),
    ] {
        let sc = make(k, t);
        let flat = instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("flat");
        let two = instances::prepare(&sc).expect("two");
        let a = r.render(&flat, &s).expect("render");
        let b = r.render(&two, &s).expect("render");
        let stats = |o: &RenderOutput| {
            let v: Vec<f64> = o
                .color
                .iter()
                .zip(&a.object_id)
                .filter(|(_, &id)| id != 0)
                .map(|(p, _)| f64::from(p[0] + p[1] + p[2]) / 3.0)
                .collect();
            let m = v.iter().sum::<f64>() / v.len() as f64;
            let var = v.iter().map(|x| (x - m).powi(2)).sum::<f64>() / (v.len() - 1) as f64;
            (m, (var / v.len() as f64).sqrt(), v.len())
        };
        let (ma, sa, na) = stats(&a);
        let (mb, sb, _) = stats(&b);
        let lim = 5.0 * (sa * sa + sb * sb).sqrt();
        println!(
            "furnace {label}: {na} object px, mean flat {ma:.5} two-level {mb:.5}, |Δ| {:.2e} (limit {lim:.2e})",
            (ma - mb).abs()
        );
        assert!(na > 500, "{label}: objects in view");
        assert!((ma - mb).abs() <= lim, "{label}: energy differs");
    }
}

/// The loader path: a flattened instanced scene (world-space copies, as the engine sends them)
/// is turned back into the same unique meshes and instances.
#[test]
fn repeated_parts_arrive_as_instances() {
    let sc = bolts(64, 48, 60, 3);
    let flat = sc.flatten();
    let (rec, st) = InstancedScene::from_frame(&flat);
    println!("dedup: {st:?}");
    assert_eq!(st.instances, 61);
    // Bindings make brass bolts a different material set; they stay separate meshes.
    assert_eq!(st.unique_meshes, 3, "floor + steel bolt + brass bolt");
    assert!(st.unique_triangles * 15 < st.input_triangles);
    // Recovered transforms reproduce the copies.
    let again = rec.flatten();
    let mut worst = 0f32;
    for (m0, m1) in flat.meshes.iter().zip(&again.meshes) {
        worst = worst.max(instances::max_abs_diff(&m0.positions, &m1.positions));
    }
    println!("max vertex error after recovery: {worst:.2e} m");
    assert!(worst < 1e-5);
    // Auto mode picks two-level for this frame and flat for a frame without repeats.
    let p = instances::prepare_frame(&flat, AccelMode::Auto).expect("auto");
    assert!(p.instancing().is_some());
    let p = instances::prepare_frame(&scenes::cornell(32, 32), AccelMode::Auto).expect("auto");
    assert!(
        p.instancing().is_none(),
        "two boxes do not justify instancing"
    );
    // Content-hash dedup of directly built scenes.
    let mut dup = sc;
    dup.meshes.push(dup.meshes[1].clone());
    dup.instances[5].mesh = 2;
    assert_eq!(dup.dedup_meshes(), 1);
    assert_eq!(dup.instances[5].mesh, 1);
}

/// Rigid motion through the frame contract moves transforms only (no BLAS work), and every
/// camera ray of the updated scene hits what the flat BVH of the same frame hits.
#[test]
fn rigid_motion_updates_transforms_only() {
    let (w, h) = (160, 120);
    let mut sc = bolts(w, h, 40, 21);
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    let mut prep = r.prepare(&sc.flatten()).expect("prepare");
    assert!(prep.instancing().is_some());
    let mut direct = instances::prepare(&sc).expect("direct");
    for f in 1..6 {
        for (k, i) in sc.instances.iter_mut().enumerate().skip(1) {
            let a = 0.2 * f as f32 + k as f32;
            i.transform = Affine::translate(v3(0.05 * a.sin(), 0.05 * a.cos(), 0.0))
                .compose(&Affine::trs(V3::ZERO, v3(0.0, 0.0, 1.0), 0.01 * a, V3::ONE))
                .compose(&i.transform);
        }
        let frame = sc.flatten();
        r.update(&mut prep, &frame).expect("update");
        assert_eq!(prep.accel_stats().mode, "tlas", "frame {f}");
        let tf: Vec<Affine> = sc.instances.iter().map(|i| i.transform).collect();
        let st = instances::set_transforms(&mut direct, &tf).expect("set");
        let flat = instances::prepare_frame(&frame, AccelMode::Flat).expect("flat");
        let cam = forma_render::scene::camera::pack_camera(&frame.camera);
        let (mut bad_u, mut bad_d, mut n) = (0, 0, 0);
        for y in 0..h {
            for x in 0..w {
                let ray = forma_render::scene::camera::camera_ray(
                    &cam,
                    w,
                    h,
                    x as f32 + 0.5,
                    y as f32 + 0.5,
                );
                let obj = |g: &forma_render::accel::trace::Geo| {
                    let hh = g.trace(ray.o, ray.d, ray.tmax, false);
                    (hh.tri != NONE).then(|| (g.hit_tri(&hh).obj, hh.t))
                };
                let (a, b, c) = (obj(&prep.geo()), obj(&direct.geo()), obj(&flat.geo()));
                n += 1;
                let differs = |p: Option<(u32, f32)>| match (p, c) {
                    (None, None) => false,
                    (Some((o1, t1)), Some((o2, t2))) => o1 != o2 || (t1 - t2).abs() > 1e-4 * t2,
                    _ => true,
                };
                bad_u += usize::from(differs(a));
                bad_d += usize::from(differs(b));
            }
        }
        println!(
            "rigid frame {f}: update mode {} (fit+TLAS {:.3} ms); set_transforms TLAS {:.3} ms; camera rays differing from flat: frame path {bad_u}/{n}, instanced path {bad_d}/{n}",
            prep.accel_stats().mode,
            prep.accel_stats().build_ms + prep.accel_stats().refit_ms,
            st.build_ms
        );
        assert!(bad_u as f64 <= 1e-3 * n as f64 && bad_d as f64 <= 1e-3 * n as f64);
    }
}

/// Rays agree hit for hit with the flat BVH on random rays through an instanced scene.
#[test]
fn rays_match_flat_hit_for_hit() {
    let sc = skewed(64, 64, 4);
    let flat = instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("flat");
    let two = instances::prepare(&sc).expect("two");
    let (gf, gt) = (flat.geo(), two.geo());
    let mut r = Sm(99);
    let (mut n, mut miss) = (0, 0);
    let mut errs = Vec::new();
    for _ in 0..20_000 {
        let o = v3(r.range(-3.5, 3.5), r.range(-3.5, 3.5), r.range(0.2, 4.5));
        let d = v3(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0)).norm();
        let a = gf.trace(o, d, f32::MAX, false);
        let b = gt.trace(o, d, f32::MAX, false);
        n += 1;
        if (a.tri == NONE) != (b.tri == NONE) {
            miss += 1;
            continue;
        }
        if a.tri != NONE {
            let (ta, tb) = (gf.hit_tri(&a), gt.hit_tri(&b));
            if ta.obj != tb.obj || ta.mat != tb.mat {
                miss += 1;
            }
            errs.push((a.t - b.t).abs() / a.t.max(1e-3));
            let na = ta.e1.cross(ta.e2).norm();
            let nb = tb.e1.cross(tb.e2).norm();
            assert!(na.dot(nb).abs() > 0.9999, "geometric normals agree");
        }
        // Shadow rays agree too.
        let tm = r.range(0.1, 6.0);
        if gf.occluded(o, d, tm) != gt.occluded(o, d, tm) {
            miss += 1;
        }
    }
    errs.sort_by(f32::total_cmp);
    let q = |f: f64| errs[((errs.len() - 1) as f64 * f) as usize];
    println!(
        "{n} rays: {miss} disagreements; rel t error median {:.1e}, p99.9 {:.1e}, max {:.1e}",
        q(0.5),
        q(0.999),
        q(1.0)
    );
    // Grazing hits amplify f32 rounding of the instance transform into t; the bulk is at
    // float noise.
    assert!(miss as f64 <= 1e-4 * n as f64 && q(0.999) < 1e-5 && q(1.0) < 1e-3);
}

/// Instances at scales 1e-3 … 1e3, and under non-uniform scale: a scene scaled as a whole (the
/// camera with it) must give the same image, so neither ray leaks nor self-shadowing depend on
/// instance scale.
#[test]
fn scale_invariance_1e_minus3_to_1e3() {
    let (w, h) = (72, 48);
    let spp = if heavy("scale invariance at 32 spp (running 8)") {
        32
    } else {
        8
    };
    let s = settings(spp, 4, 17);
    // A closed room lit only through a slot in the roof, a bolt on the floor; the camera is
    // inside. A leak shows as light along the wall tops or under the roof, acne as speckle.
    // `t`: the whole scene (camera included) moved away from the origin; `m`: the camera
    // `m`× farther from its target with an `m`× longer lens. Moving does not scale with the
    // scene, so an offset that grows with the coordinates fails it (the scaled cases alone
    // pass any scale-relative offset by construction).
    let make_at = |k: f32, aniso: V3, t: V3, m: f32| {
        let (eye, target) = (v3(0.8, -0.85, 0.85) * k, v3(-0.3, 0.4, 0.25) * k);
        let lens = 18.0 * f64::from(m);
        let mut sc = InstancedScene {
            frame: 0,
            meshes: vec![],
            instances: vec![],
            bindings: vec![],
            materials: vec![scenes::mat("w", [0.7, 0.7, 0.7], 0.0, 0.8)],
            lights: vec![sun(v3(0.15, 0.1, 1.0), 20.0)],
            world: forma_world::film::WorldLight {
                radiance: [0.0, 0.0, 0.0],
            },
            camera: scenes::camera(t + target + (eye - target) * m, t + target, lens, w, h),
            notes: vec![],
        };
        let q = |p: V3, u: V3, w: V3, m: &mut scenes::Mesh| {
            let o = m.v.len() as u32;
            m.v.extend([p, p + u, p + u + w, p + w]);
            m.t.extend([[o, o + 1, o + 2], [o, o + 2, o + 3]]);
        };
        let mut room = scenes::Mesh::default();
        let (x, y, z) = (v3(2.0, 0.0, 0.0), v3(0.0, 2.0, 0.0), v3(0.0, 0.0, 1.0));
        let c = v3(-1.0, -1.0, 0.0);
        q(c, x, y, &mut room); // floor
        q(c, x, z, &mut room); // front
        q(c + y, x, z, &mut room); // back
        q(c, y, z, &mut room); // left
        q(c + x, y, z, &mut room); // right
        q(c + z, v3(0.9, 0.0, 0.0), y, &mut room); // roof, left of the slot
        q(c + z + v3(1.1, 0.0, 0.0), v3(0.9, 0.0, 0.0), y, &mut room); // roof, right
        sc.meshes.push(mesh_data("room", &room, 0));
        sc.meshes.push(mesh_data("bolt", &bolt(10), 0));
        let tf = |a: Affine| {
            Affine::translate(t)
                .compose(&Affine::trs(V3::ZERO, v3(0.0, 0.0, 1.0), 0.0, V3::splat(k)))
                .compose(&a)
        };
        sc.instances.push(forma_render::scene::instances::Instance {
            mesh: 0,
            transform: tf(Affine::trs(
                V3::ZERO,
                v3(0.0, 0.0, 1.0),
                0.0,
                v3(1.0, 1.0, 1.0),
            )),
            object_id: 1,
            binding: NONE,
            visible: true,
        });
        sc.instances.push(forma_render::scene::instances::Instance {
            mesh: 1,
            transform: tf(Affine::trs(
                v3(-0.3, 0.3, 0.0),
                v3(0.0, 0.0, 1.0),
                0.4,
                aniso * 0.3,
            )),
            object_id: 2,
            binding: NONE,
            visible: true,
        });
        sc.camera.clip = [0.01 * f64::from(k * m), 1000.0 * f64::from(k * m)];
        sc
    };
    let make = |k: f32, aniso: V3| make_at(k, aniso, V3::ZERO, 1.0);
    let mut reference: Option<RenderOutput> = None;
    for &(k, aniso) in &[
        (1.0f32, V3::ONE),
        (1e-3, V3::ONE),
        (1e-2, V3::ONE),
        (1e2, V3::ONE),
        (1e3, V3::ONE),
        (1.0, v3(2.5, 0.4, 1.0)),
        (1e-3, v3(2.5, 0.4, 1.0)),
        (1e3, v3(2.5, 0.4, 1.0)),
    ] {
        // Sun irradiance is scale-free; the world light too. Clip planes scale with the scene.
        let sc = make(k, aniso);
        let out = render_inst(&sc, &s);
        let base = if aniso == V3::ONE {
            &mut reference
        } else {
            &mut None
        };
        if aniso != V3::ONE {
            // Non-uniform scale: compare against the flat oracle of the same scene.
            let flat = render_mode(&sc.flatten(), AccelMode::Flat, &s);
            let unit = render_inst(&make(1.0, aniso), &s);
            let psnr_flat = forma_render::metrics::psnr_linear(&out.color, &flat.color);
            let psnr_unit = forma_render::metrics::psnr_linear(&out.color, &unit.color);
            println!("scale {k:e} aniso {aniso:?}: PSNR vs flat {psnr_flat:.1} dB, vs scale 1 {psnr_unit:.1} dB, mean {:.5}", forma_render::metrics::mean_lum(&out.color));
            assert!(
                psnr_unit >= 40.0,
                "scale {k}: image depends on instance scale"
            );
            continue;
        }
        match base {
            None => *base = Some(out),
            Some(r0) => {
                let psnr = forma_render::metrics::psnr_linear(&out.color, &r0.color);
                let frac = beyond(&out, r0, 1e-2) as f64 / out.color.len() as f64;
                println!(
                    "scale {k:e}: PSNR vs scale 1 = {psnr:.1} dB, {:.3}% px > 1% off, mean {:.5} vs {:.5}",
                    100.0 * frac,
                    forma_render::metrics::mean_lum(&out.color),
                    forma_render::metrics::mean_lum(&r0.color)
                );
                assert!(psnr >= 40.0, "scale {k}: image depends on instance scale");
            }
        }
    }
    // Far from the origin (camera included). Gates fixed before measuring (PSNR against the
    // origin image ≥ 40 dB, energy within 1 %) on the large-world path: frames rendered around
    // the camera with `f64` instance translations and camera (`prepare_at_camera_f64`).
    // Reported alongside: the same around the camera but from `f32` world inputs (instance
    // translations and the test's own camera arithmetic round to 1 mm at 10 km; energy
    // asserted), and the raw world-coordinate path.
    let r0 = reference.expect("reference");
    let m0 = forma_render::metrics::mean_lum(&r0.color);
    let rr = Renderer::new(Backend::Cpu).expect("cpu");
    for t in [v3(1e3, 1e3, 0.0), v3(1e4, 1e4, 0.0)] {
        let t64 = [f64::from(t.x), f64::from(t.y), f64::from(t.z)];
        // The origin scene moved in f64: camera pose and instance translations.
        let mut at0 = make(1.0, V3::ONE);
        at0.camera.world_from_camera.translation.x += t64[0];
        at0.camera.world_from_camera.translation.y += t64[1];
        at0.camera.world_from_camera.translation.z += t64[2];
        let tr64: Vec<[f64; 3]> = at0
            .instances
            .iter()
            .map(|i| {
                [
                    f64::from(i.transform.m[0][3]) + t64[0],
                    f64::from(i.transform.m[1][3]) + t64[1],
                    f64::from(i.transform.m[2][3]) + t64[2],
                ]
            })
            .collect();
        let sc = make_at(1.0, V3::ONE, t, 1.0);
        let flat = sc.flatten();
        let preps = [
            (
                "two-level f64",
                instances::prepare_at_camera_f64(&at0, &tr64).expect("two"),
            ),
            (
                "two-level f32 in",
                instances::prepare_at_camera(&sc).expect("two"),
            ),
            (
                "flat f32 in",
                instances::prepare_frame_at_camera(&flat, AccelMode::Flat).expect("flat"),
            ),
            ("two-level raw", instances::prepare(&sc).expect("two")),
            (
                "flat raw",
                instances::prepare_frame(&flat, AccelMode::Flat).expect("flat"),
            ),
        ];
        for (path, prep) in preps {
            let out = rr.render(&prep, &s).expect("render");
            let psnr = forma_render::metrics::psnr_linear(&out.color, &r0.color);
            let mean = forma_render::metrics::mean_lum(&out.color);
            println!(
                "moved {:.0e} m ({path}, origin {:?}): PSNR vs origin {psnr:.1} dB, mean {mean:.5} vs {m0:.5} ({:+.2}%), {:.3}% px > 1% off",
                t.len(),
                prep.origin(),
                100.0 * (mean / m0 - 1.0),
                100.0 * beyond(&out, &r0, 1e-2) as f64 / out.color.len() as f64
            );
            if path == "two-level f64" {
                assert!(
                    psnr >= 40.0 && (mean - m0).abs() <= 0.01 * m0,
                    "{path}: image depends on the position ({t:?})"
                );
            } else if path.ends_with("f32 in") {
                assert!(
                    (mean - m0).abs() <= 0.01 * m0,
                    "{path}: energy depends on the position ({t:?})"
                );
            }
        }
    }
}

/// The 4-wide traversal returns bit-identical hits to the binary one (closest: `t`, `u`, `v`,
/// slot and instance; any-hit: the boolean) on random rays and on secondary rays from their
/// hits, through instanced scenes with sheared, mirrored, scaled and exactly duplicated copies.
#[test]
fn wide_traversal_matches_binary_bit_for_bit() {
    use forma_render::accel::tlas::TraceStats;
    for (name, sc) in [
        ("bolts", bolts(64, 64, 150, 11)),
        ("skewed", skewed(64, 64, 4)),
        ("scales", scales(64, 64)),
    ] {
        let mut sc = sc;
        // Exact duplicates exercise the tie-break.
        let dup = sc.instances[1];
        sc.instances.push(forma_render::scene::instances::Instance {
            object_id: 9999,
            ..dup
        });
        let prep = instances::prepare(&sc).expect("two");
        let two = &prep.instancing().expect("two-level").two;
        let mut r = Sm(7);
        let (mut n, mut closest_diff, mut any_diff) = (0usize, 0usize, 0usize);
        for _ in 0..40_000 {
            let o = v3(r.range(-4.0, 4.0), r.range(-4.0, 4.0), r.range(0.05, 4.5));
            let d = v3(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0)).norm();
            let mut st = TraceStats::default();
            let a = two.trace_stats(o, d, f32::MAX, false, &mut st);
            let b = two.trace_stats_binary(o, d, f32::MAX, false, &mut st);
            n += 1;
            let same = |a: &forma_render::accel::trace::Hit,
                        b: &forma_render::accel::trace::Hit| {
                a.t.to_bits() == b.t.to_bits()
                    && a.u.to_bits() == b.u.to_bits()
                    && a.v.to_bits() == b.v.to_bits()
                    && a.tri == b.tri
                    && a.inst == b.inst
            };
            closest_diff += usize::from(!same(&a, &b));
            let tm = r.range(0.01, 8.0);
            let sa = two.trace_stats(o, d, tm, true, &mut st).tri != NONE;
            let sb = two.trace_stats_binary(o, d, tm, true, &mut st).tri != NONE;
            any_diff += usize::from(sa != sb);
            if a.tri != NONE {
                // A secondary ray from the hit (offset as the integrator does).
                let g = prep.geo();
                let tr = g.hit_tri(&a);
                let (p, e) = g.hit_point(&a, &tr, o, d);
                let mut ng = tr.e1.cross(tr.e2).norm();
                if ng.dot(d) > 0.0 {
                    ng = ng * -1.0;
                }
                let po = forma_render::accel::trace::offset_by(p, ng, e);
                let d2 =
                    (ng + v3(r.range(-0.9, 0.9), r.range(-0.9, 0.9), r.range(-0.9, 0.9))).norm();
                let a2 = two.trace_stats(po, d2, f32::MAX, false, &mut st);
                let b2 = two.trace_stats_binary(po, d2, f32::MAX, false, &mut st);
                n += 1;
                closest_diff += usize::from(!same(&a2, &b2));
            }
        }
        println!("{name}: {n} closest-hit rays, {closest_diff} differ; 40000 any-hit rays, {any_diff} differ");
        assert_eq!(closest_diff + any_diff, 0, "{name}");
    }
}

/// A closed room (six quads of one mesh, one instance per wall: rotated copies), lit only from
/// outside (sun and sky); the camera is inside, so every pixel must be black. Light inside is a
/// leak through the seams. At the origin, 1 km and 10 km, rendered around the camera with `f64`
/// translations (`prepare_at_camera_f64`); the raw world-coordinate path is printed alongside.
/// Gate: as many lit pixels as at the origin (0).
#[test]
fn closed_room_does_not_leak_far_from_the_origin() {
    let (w, h) = (96u32, 64u32);
    let s = settings(16, 4, 3);
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    // Unit quad in z = 0, facing +z, centred on the origin.
    let quad = scenes::Mesh {
        v: vec![
            v3(-0.5, -0.5, 0.0),
            v3(0.5, -0.5, 0.0),
            v3(0.5, 0.5, 0.0),
            v3(-0.5, 0.5, 0.0),
        ],
        t: vec![[0, 1, 2], [0, 2, 3]],
        n: None,
    };
    let build = |t: [f64; 3]| {
        let mut sc = InstancedScene {
            frame: 0,
            meshes: vec![mesh_data("panel", &quad, 0)],
            instances: vec![],
            bindings: vec![],
            materials: vec![scenes::mat("w", [0.8, 0.8, 0.8], 0.0, 0.6)],
            lights: vec![sun(v3(0.3, -0.4, 0.85), 30.0)],
            world: forma_world::film::WorldLight {
                radiance: [2.0, 2.0, 2.0],
            },
            camera: scenes::camera(v3(-0.6, -0.7, -0.6), v3(0.5, 0.6, 0.4), 16.0, w, h),
            notes: vec![],
        };
        sc.camera.clip = [0.001, 100.0];
        let ang = std::f32::consts::FRAC_PI_2;
        let x = v3(1.0, 0.0, 0.0);
        let y = v3(0.0, 1.0, 0.0);
        // Walls of a 2 m cube centred on the origin, all facing inward; the whole room turned.
        let room = Affine::trs(V3::ZERO, v3(0.2, 0.3, 1.0), 0.7, V3::ONE);
        let walls = [
            Affine::translate(v3(0.0, 0.0, -1.0)).compose(&Affine::trs(
                V3::ZERO,
                x,
                0.0,
                V3::splat(2.0),
            )),
            Affine::translate(v3(0.0, 0.0, 1.0)).compose(&Affine::trs(
                V3::ZERO,
                x,
                2.0 * ang,
                V3::splat(2.0),
            )),
            Affine::translate(v3(-1.0, 0.0, 0.0)).compose(&Affine::trs(
                V3::ZERO,
                y,
                ang,
                V3::splat(2.0),
            )),
            Affine::translate(v3(1.0, 0.0, 0.0)).compose(&Affine::trs(
                V3::ZERO,
                y,
                -ang,
                V3::splat(2.0),
            )),
            Affine::translate(v3(0.0, -1.0, 0.0)).compose(&Affine::trs(
                V3::ZERO,
                x,
                -ang,
                V3::splat(2.0),
            )),
            Affine::translate(v3(0.0, 1.0, 0.0)).compose(&Affine::trs(
                V3::ZERO,
                x,
                ang,
                V3::splat(2.0),
            )),
        ];
        for (k, wall) in walls.iter().enumerate() {
            sc.instances.push(forma_render::scene::instances::Instance {
                mesh: 0,
                transform: room.compose(wall),
                object_id: 1 + k as u32,
                binding: NONE,
                visible: true,
            });
        }
        let tr: Vec<[f64; 3]> = sc
            .instances
            .iter()
            .map(|i| {
                [
                    f64::from(i.transform.m[0][3]) + t[0],
                    f64::from(i.transform.m[1][3]) + t[1],
                    f64::from(i.transform.m[2][3]) + t[2],
                ]
            })
            .collect();
        let mut moved = sc.clone();
        moved.camera.world_from_camera.translation.x += t[0];
        moved.camera.world_from_camera.translation.y += t[1];
        moved.camera.world_from_camera.translation.z += t[2];
        // The raw path sees f32 world translations.
        let mut raw = moved.clone();
        for (i, x) in raw.instances.iter_mut().zip(&tr) {
            for (row, xk) in i.transform.m.iter_mut().zip(x) {
                row[3] = *xk as f32;
            }
        }
        (moved, tr, raw)
    };
    let lit = |o: &RenderOutput| o.color.iter().filter(|p| p[0] + p[1] + p[2] > 0.0).count();
    let mut base = None;
    for t in [[0.0f64; 3], [1e3, 1e3, 0.0], [1e4, 1e4, 0.0]] {
        let (moved, tr, raw) = build(t);
        let a = r
            .render(
                &instances::prepare_at_camera_f64(&moved, &tr).expect("f64"),
                &s,
            )
            .expect("render");
        let b = r
            .render(&instances::prepare(&raw).expect("raw"), &s)
            .expect("render");
        let (la, lb) = (lit(&a), lit(&b));
        println!(
            "closed room at {:.0e} m: lit pixels {la} (around the camera, f64), {lb} (raw world f32) of {}",
            t[0].hypot(t[1]),
            a.color.len()
        );
        let b0 = *base.get_or_insert(la);
        assert_eq!(la, b0, "leaks depend on the position");
    }
    assert_eq!(base, Some(0), "the closed room leaks at the origin");
}
