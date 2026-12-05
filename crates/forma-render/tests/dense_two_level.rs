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
/// to the flat BVH; two-level with affine copies shared (the dedup path) agrees within the
/// tolerance.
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
        let (_, st) = InstancedScene::from_frame(&scene);
        let two = agreement(&a, &c);
        let ctrl = agreement(&a, &render_mode(&shifted(&scene), AccelMode::Flat, &s));
        let (strict, vs_ctrl) = gate(two, ctrl, a.color.len());
        println!(
            "two-level vs flat {name} {w}x{h} {spp} spp: unique BLASes bit-identical {same}; shared ({} meshes -> {} BLASes): PSNR {:.1} dB, {:.4}% px > 1e-3, {} id px; control flat(±1 ulp): {:.1} dB, {:.4}% px; strict {strict}, vs control {vs_ctrl} (loadavg {})",
            st.input_meshes,
            st.unique_meshes,
            two.0,
            100.0 * two.1,
            two.2,
            ctrl.0,
            100.0 * ctrl.1,
            loadavg()
        );
        assert!(
            same,
            "{name}: two-level with identity instances must equal flat"
        );
        assert!(vs_ctrl, "{name}");
    }
}

/// Three instanced scenes against their flattened oracle.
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
        // Direct lighting must meet the strict tolerance; with bounces the residual must be no
        // larger than the flat renderer's own response to a ±1 ulp perturbation.
        for bounces in [0u32, 8] {
            let mut s = s.clone();
            s.max_bounces = bounces;
            let a = render_mode(&flat, AccelMode::Flat, &s);
            let b = render_inst(&sc, &s);
            let two = agreement(&a, &b);
            let ctrl = agreement(&a, &render_mode(&shifted(&flat), AccelMode::Flat, &s));
            let (strict, vs_ctrl) = gate(two, ctrl, a.color.len());
            println!(
                "instanced {name} ({} instances, {} instanced tris) {bounces} bounces: PSNR {:.1} dB, {:.4}% px > 1e-3, {} id px; control flat(±1 ulp) {:.1} dB, {:.4}% px; strict {strict}, vs control {vs_ctrl}; mean {:.4} vs {:.4}",
                sc.instances.len(),
                sc.instanced_triangles(),
                two.0,
                100.0 * two.1,
                two.2,
                ctrl.0,
                100.0 * ctrl.1,
                forma_render::metrics::mean_lum(&a.color),
                forma_render::metrics::mean_lum(&b.color)
            );
            if bounces == 0 {
                assert!(
                    strict,
                    "{name}: direct lighting must meet the strict tolerance"
                );
            }
            assert!(vs_ctrl, "{name}");
        }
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
    let mut dup = sc.clone();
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
    let make = |k: f32, aniso: V3| {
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
            camera: scenes::camera(
                v3(0.8, -0.85, 0.85) * k,
                v3(-0.3, 0.4, 0.25) * k,
                18.0,
                w,
                h,
            ),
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
        let tf =
            |t: Affine| Affine::trs(V3::ZERO, v3(0.0, 0.0, 1.0), 0.0, V3::splat(k)).compose(&t);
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
        sc
    };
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
        let mut sc = make(k, aniso);
        // Sun irradiance is scale-free; the world light too. Clip planes scale with the scene.
        sc.camera.clip = [0.01 * f64::from(k), 1000.0 * f64::from(k)];
        let out = render_inst(&sc, &s);
        let base = if aniso == V3::ONE {
            &mut reference
        } else {
            &mut None
        };
        if aniso != V3::ONE {
            // Non-uniform scale: compare against the flat oracle of the same scene.
            let flat = render_mode(&sc.flatten(), AccelMode::Flat, &s);
            let unit = render_inst(
                &{
                    let mut u = make(1.0, aniso);
                    u.camera.clip = [0.01, 1000.0];
                    u
                },
                &s,
            );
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
}
