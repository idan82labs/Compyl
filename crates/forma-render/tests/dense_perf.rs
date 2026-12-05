//! Dense-track performance gates (deliverables 2–4), measured on this machine. Timing tests
//! run only with `FORMA_DENSE_PERF=1` in a release build (they need an idle machine; each
//! line records the 1-minute load average):
//!
//! * single-mesh scenes lose ≤ 10 % rays/s with two-level against the flat BVH;
//! * TLAS rebuild for 10k instances ≤ 5 ms, for 100k ≤ 50 ms;
//! * BVH build throughput (sequential and parallel) and bytes per triangle / per instance;
//! * deforming-mesh refit cost and the refit-quality guard.

mod common;
mod dense_common;

use common::{loadavg, settings};
use forma_render::accel::bvh::{Aabb, Bvh};
use forma_render::accel::xform::Affine;
use forma_render::math::{v3, V3};
use forma_render::scene::instances::{self, AccelMode, Instance, InstancedScene, MeshData};
use forma_render::scene::pack::NONE;
use forma_render::{scenes, Backend, Renderer};
use std::sync::Arc;
use std::time::Instant;

fn enabled(name: &str) -> bool {
    let on = std::env::var("FORMA_DENSE_PERF").is_ok_and(|v| v == "1") && !cfg!(debug_assertions);
    if !on {
        println!("SKIP {name}: set FORMA_DENSE_PERF=1 and build with --release (timing gate)");
    }
    on
}

fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

fn threads() -> usize {
    rayon::current_num_threads()
}

/// A single smooth mesh of `n²·2` triangles (a bumpy sphere) for build and trace timing.
fn big_mesh(n: u32) -> scenes::Mesh {
    let mut m = scenes::sphere(v3(0.0, 0.0, 1.0), 1.0, 2 * n, n, true);
    for (p, q) in m.v.iter_mut().zip(m.n.clone().unwrap_or_default()) {
        let b = 1.0 + 0.03 * (17.0 * p.x).sin() * (13.0 * p.y).cos() * (11.0 * p.z).sin();
        *p = v3(0.0, 0.0, 1.0) + (*p - v3(0.0, 0.0, 1.0)) * b;
        let _ = q;
    }
    m
}

#[test]
fn single_mesh_two_level_rays_per_second() {
    if !enabled("single-mesh rays/s") {
        return;
    }
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    let s = settings(16, 4, 1);
    let mut scenes_ = vec![
        ("cornell (16k tris, 12 meshes)", scenes::cornell(320, 180)),
        ("character (33 meshes)", scenes::character(320, 180, 0.0)),
    ];
    let mut b = scenes::Builder::new(scenes::camera(
        v3(0.0, -4.0, 2.0),
        v3(0.0, 0.0, 1.0),
        35.0,
        320,
        180,
    ));
    let m = b.mat(scenes::mat("clay", [0.6, 0.55, 0.5], 0.0, 0.6));
    let g = b.mat(scenes::mat("floor", [0.5, 0.5, 0.5], 0.0, 0.8));
    b.add("bumpy", &big_mesh(700), m, 1);
    b.add(
        "floor",
        &scenes::quad(v3(-5.0, -5.0, 0.0), v3(10.0, 0.0, 0.0), v3(0.0, 10.0, 0.0)),
        g,
        2,
    );
    b.scene.world.radiance = [0.4, 0.45, 0.5];
    b.scene
        .lights
        .push(dense_common::sun(v3(0.3, -0.4, 1.0), 3.0));
    scenes_.push(("980k-triangle mesh + floor", b.scene.clone()));
    let mut only = b.scene;
    only.meshes.truncate(1);
    scenes_.push(("one 980k-triangle mesh alone", only));
    for (name, sc) in scenes_ {
        let flat = instances::prepare_frame(&sc, AccelMode::Flat).expect("flat");
        let two = instances::prepare_frame(&sc, AccelMode::TwoLevelUnique).expect("two");
        let (mut a, mut c) = (Vec::new(), Vec::new());
        for _ in 0..5 {
            a.push(r.render(&flat, &s).expect("flat").diagnostics.mrays_per_s);
            c.push(r.render(&two, &s).expect("two").diagnostics.mrays_per_s);
        }
        let (fa, fc) = (median(a), median(c));
        let loss = 1.0 - fc / fa;
        println!(
            "rays/s {name}: flat {fa:.2} Mrays/s, two-level {fc:.2} Mrays/s, loss {:.1}% (median of 5 interleaved, {} threads, loadavg {})",
            100.0 * loss,
            threads(),
            loadavg()
        );
        assert!(loss <= 0.10, "{name}: two-level loses {:.1}%", 100.0 * loss);
    }
}

fn grid_scene(n: usize) -> (InstancedScene, Vec<Affine>) {
    let mut sc = dense_common::bolts(64, 36, 0, 1);
    sc.instances.truncate(1);
    let side = (n as f32).sqrt().ceil() as usize;
    let mut tf = vec![Affine::IDENTITY];
    for k in 0..n {
        let t = Affine::trs(
            v3((k % side) as f32 * 0.5, (k / side) as f32 * 0.5, 0.0),
            v3(0.0, 0.0, 1.0),
            k as f32,
            V3::splat(0.2),
        );
        tf.push(t);
        sc.instances.push(Instance {
            mesh: 1,
            transform: t,
            object_id: k as u32 + 2,
            binding: NONE,
            visible: true,
        });
    }
    (sc, tf)
}

#[test]
fn tlas_rebuild_10k_and_100k() {
    if !enabled("TLAS rebuild") {
        return;
    }
    for (n, limit) in [(10_000usize, 5.0f64), (100_000, 50.0)] {
        let (sc, mut tf) = grid_scene(n);
        let mut prep = instances::prepare(&sc).expect("prepare");
        let mut t = Vec::new();
        for f in 0..20 {
            for (k, x) in tf.iter_mut().enumerate().skip(1) {
                x.m[2][3] = 0.01 * ((f + k) % 7) as f32;
            }
            let t0 = Instant::now();
            instances::set_transforms(&mut prep, &tf).expect("set");
            t.push(t0.elapsed().as_secs_f64() * 1e3);
        }
        let st = prep.instancing().expect("two").stats;
        let ms = median(t);
        println!(
            "TLAS rebuild {n} instances: {ms:.2} ms median of 20 (limit {limit} ms); {:.1} B/instance (TLAS nodes + records + transforms); {} threads, loadavg {}",
            st.instance_bytes as f64 / n as f64,
            threads(),
            loadavg()
        );
        assert!(ms <= limit, "{n} instances: {ms:.2} ms");
    }
}

#[test]
fn bvh_build_throughput_and_bytes_per_triangle() {
    if !enabled("BVH build throughput") {
        return;
    }
    for n in [700u32, 1600] {
        let m = big_mesh(n);
        let md = dense_common::mesh_data("big", &m, 0);
        let tris = md.tris.len();
        let (b, c): (Vec<Aabb>, Vec<V3>) = md
            .tris
            .iter()
            .map(|t| {
                let mut bb = Aabb::EMPTY;
                for &i in t {
                    bb.grow(V3::from_arr(md.positions[i as usize]));
                }
                (bb, (bb.min + bb.max) * 0.5)
            })
            .unzip();
        let t0 = Instant::now();
        let s = Bvh::build(&b, &c);
        let seq = t0.elapsed().as_secs_f64();
        let t0 = Instant::now();
        let p = Bvh::build_par(&b, &c);
        let par = t0.elapsed().as_secs_f64();
        assert_eq!(s.prim_idx, p.prim_idx);
        // Full BLAS (records, normals, leaf order) through the instanced path.
        let sc = InstancedScene {
            meshes: vec![md.clone()],
            instances: vec![Instance {
                mesh: 0,
                transform: Affine::IDENTITY,
                object_id: 1,
                binding: NONE,
                visible: true,
            }],
            ..dense_common::bolts(32, 32, 0, 1)
        };
        let t0 = Instant::now();
        let prep = instances::prepare(&sc).expect("prepare");
        let full = t0.elapsed().as_secs_f64();
        let st = prep.instancing().expect("two").stats;
        println!(
            "build {tris} tris: binned SAH sequential {:.2} M tris/s, parallel {:.2} M tris/s ({} threads), full BLAS (records + normals) {:.2} M tris/s; {} nodes ({:.2}/tri); BLAS {:.1} B/tri (nodes {:.1} + records 64 + leaf order 4 + normals {:.1}); loadavg {}",
            tris as f64 / seq / 1e6,
            tris as f64 / par / 1e6,
            threads(),
            tris as f64 / full / 1e6,
            p.nodes.len(),
            p.nodes.len() as f64 / tris as f64,
            st.blas_bytes as f64 / tris as f64,
            32.0 * p.nodes.len() as f64 / tris as f64,
            16.0 * md.positions.len() as f64 / tris as f64,
            loadavg()
        );
    }
}

/// A deforming 80k-triangle cloth: per-frame refit cost against a rebuild, and the guard that
/// rebuilds when the refit tree's SAH exceeds 1.6× the last build's.
#[test]
fn deforming_mesh_refit_cost_and_guard() {
    if !enabled("deforming refit") {
        return;
    }
    let n = 200usize;
    let cloth = |f: f32, crumple: f32| -> MeshData {
        let mut pos = Vec::with_capacity(n * n);
        for j in 0..n {
            for i in 0..n {
                let (x, y) = (
                    i as f32 / n as f32 * 4.0 - 2.0,
                    j as f32 / n as f32 * 4.0 - 2.0,
                );
                let z = 1.0 + 0.2 * (3.0 * x + f).sin() * (2.0 * y - 0.5 * f).cos();
                // `crumple` folds the sheet onto itself (large motion → refit degrades).
                let (xc, yc) = (x * (1.0 - crumple) + crumple * (x * 3.0).sin() * 0.3, y);
                pos.push([xc, yc, z]);
            }
        }
        let mut tris = Vec::new();
        for j in 0..n - 1 {
            for i in 0..n - 1 {
                let a = (j * n + i) as u32;
                tris.push([a, a + 1, a + n as u32 + 1]);
                tris.push([a, a + n as u32 + 1, a + n as u32]);
            }
        }
        MeshData {
            name: "cloth".into(),
            positions: Arc::new(pos),
            tris: Arc::new(tris),
            normals: None,
            tri_material: Arc::new(vec![0]),
        }
    };
    let mut sc = dense_common::bolts(64, 36, 0, 1);
    sc.meshes.push(cloth(0.0, 0.0));
    sc.instances.push(Instance {
        mesh: 2,
        transform: Affine::IDENTITY,
        object_id: 9,
        binding: NONE,
        visible: true,
    });
    let mut prep = instances::prepare(&sc).expect("prepare");
    let tris = sc.meshes[2].tris.len();
    let mut refits = Vec::new();
    for f in 1..20 {
        let (ms, rebuilt) =
            instances::deform_mesh(&mut prep, &cloth(0.2 * f as f32, 0.0), 2).expect("deform");
        assert!(!rebuilt, "gentle wave keeps the refit");
        refits.push(ms);
    }
    let st = prep.instancing().expect("two").stats;
    let t0 = Instant::now();
    let _ = instances::prepare(&sc).expect("rebuild");
    let rebuild_ms = t0.elapsed().as_secs_f64() * 1e3;
    // Large deformation: the guard must fire.
    let mut fired = false;
    for k in 1..=10 {
        let (_, rebuilt) =
            instances::deform_mesh(&mut prep, &cloth(4.0, 0.1 * k as f32), 2).expect("crumple");
        fired |= rebuilt;
    }
    println!(
        "deforming cloth {tris} tris: refit {:.2} ms median (incl. record repack), full prepare {rebuild_ms:.1} ms; worst refit SAH ratio {:.2} under the gentle wave; guard (SAH > {:.1}× build) fired on crumpling: {fired}; loadavg {}",
        median(refits),
        st.worst_refit_ratio,
        instances::REFIT_SAH_LIMIT,
        loadavg()
    );
    assert!(fired, "the quality guard must rebuild a degraded refit");
}
