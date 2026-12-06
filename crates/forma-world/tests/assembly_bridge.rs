//! `assembly.push` against a real Blender: the engine archetype baked and pushed (shared
//! meshes, one object per moving body, statics merged per material, keyed transforms), saved
//! as .blend and .glb with its checker manifest; and the push cost at 100 / 1,000 / 5,000
//! instances and 1 M / 5 M triangles (synthetic, every instance moving).
//!
//! Gated on `FORMA_BLENDER_PY` (a Python with `bpy`); without it each test prints a skip line.
//! `FORMA_ASM_OUT` puts the job directory somewhere kept (default: the target tmp dir).
//! Timings and sizes are printed (`-- --nocapture`).

use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

use forma_world::assembly::answer::{self, BuildOpts};
use forma_world::assembly::export::{self, Baked, BakedMaterial, BakedMesh, BakedObject, Track};
use forma_world::assembly::Look;
use forma_world::bridge::assembly::{push, write_package};
use forma_world::bridge::worker::Worker;
use forma_world::math::V3;
use forma_world::types::TriMeshData;
use serde_json::json;

const SRC: &str = include_str!("../../../bench/world/modeling/assemblies/engine_i4.asm");

fn skip(name: &str) -> bool {
    if std::env::var_os("FORMA_BLENDER_PY").is_none_or(|v| v.is_empty()) {
        eprintln!("SKIP {name}: FORMA_BLENDER_PY is not set (a Python with bpy is required)");
        return true;
    }
    false
}

fn job_dir(name: &str) -> PathBuf {
    let base = std::env::var_os("FORMA_ASM_OUT")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("asm_bridge"));
    let d = base.join(name);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("job dir");
    d
}

#[test]
fn engine_push_blend_and_glb() {
    if skip("engine_push_blend_and_glb") {
        return;
    }
    let t0 = Instant::now();
    let b = answer::build(
        SRC,
        &BuildOpts {
            sweep: false,
            ..BuildOpts::default()
        },
    )
    .unwrap_or_else(|e| panic!("{:?}", e.iter().map(|x| &x.message).collect::<Vec<_>>()));
    let t_build = t0.elapsed().as_secs_f64();
    let t1 = Instant::now();
    let baked = export::bake(&b);
    let man = export::manifest(&b, &baked);
    let t_bake = t1.elapsed().as_secs_f64();
    let dir = job_dir("engine");
    let t1 = Instant::now();
    let info = write_package(&dir.join("pkg"), &baked, Some(&man)).expect("package");
    std::fs::copy(dir.join("pkg/assembly.json"), dir.join("assembly.json")).expect("copy");
    let t_write = t1.elapsed().as_secs_f64();
    let moving = baked.objects.iter().filter(|o| o.track.is_some()).count();
    println!(
        "engine: {} bodies → {} objects ({} moving, {} static merged), {} unique meshes, {} triangles ({} unique), {} joints in manifest",
        b.asm.instances.len() + b.tracks.chains.iter().map(|c| c.links.len()).sum::<usize>(),
        baked.objects.len(),
        moving,
        baked.objects.len() - moving,
        baked.meshes.len(),
        baked.triangles(),
        baked.triangles_unique(),
        man["joints"].as_array().map_or(0, |j| j.len())
    );
    println!(
        "engine: build {t_build:.1} s, bake+manifest {t_bake:.2} s, package {:.2} s ({} bytes)",
        t_write, info.bytes
    );
    let mut w = Worker::from_env(&dir).expect("worker");
    let t1 = Instant::now();
    let r = push(
        &mut w,
        "pkg",
        json!({"empty_scene": true, "blend": "engine.blend", "glb": "engine.glb"}),
    )
    .expect("assembly.push");
    let t_push = t1.elapsed().as_secs_f64();
    println!("engine push: {t_push:.1} s wall; reply {}", r.data);
    assert_eq!(r.data["objects"].as_u64(), Some(baked.objects.len() as u64));
    assert_eq!(r.data["moving"].as_u64(), Some(moving as u64));
    assert_eq!(r.data["triangles"].as_u64(), Some(baked.triangles() as u64));
    assert!(dir.join("engine.blend").is_file() && dir.join("engine.glb").is_file());
    // the same package again is a no-op
    let r2 = push(&mut w, "pkg", json!({"empty_scene": false}));
    if let Ok(r2) = r2 {
        println!("re-push: idempotent={}", r2.data["idempotent"]);
    }
}

fn torus(nu: usize, nv: usize, rr: f64, r: f64) -> TriMeshData {
    let mut verts = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        let u = std::f64::consts::TAU * i as f64 / nu as f64;
        for j in 0..nv {
            let v = std::f64::consts::TAU * j as f64 / nv as f64;
            verts.push(V3::new(
                (rr + r * v.cos()) * u.cos(),
                (rr + r * v.cos()) * u.sin(),
                r * v.sin(),
            ));
        }
    }
    let mut tris = Vec::with_capacity(2 * nu * nv);
    let id = |i: usize, j: usize| ((i % nu) * nv + (j % nv)) as u32;
    for i in 0..nu {
        for j in 0..nv {
            tris.push([id(i, j), id(i + 1, j), id(i + 1, j + 1)]);
            tris.push([id(i, j), id(i + 1, j + 1), id(i, j + 1)]);
        }
    }
    TriMeshData {
        verts,
        tris,
        watertight: true,
    }
}

/// `n` instances of 8 unique meshes, `total` triangles in all, every instance turning.
fn synthetic(n: usize, total: usize) -> Baked {
    let per = (total / n).max(8);
    let nv = 16usize;
    let nu = (per / (2 * nv)).max(3);
    let meshes: Vec<BakedMesh> = (0..8)
        .map(|k| BakedMesh {
            name: format!("m{k}"),
            mesh: Arc::new(torus(nu, nv, 0.02 + 0.002 * k as f64, 0.005)),
        })
        .collect();
    let frames: Vec<i32> = (1..=97).collect();
    let side = (n as f64).sqrt().ceil() as usize;
    let mut objects = Vec::new();
    let mut tracks = Vec::new();
    for i in 0..n {
        let (x, y) = ((i % side) as f64 * 0.06, (i / side) as f64 * 0.06);
        let mut t = Track::default();
        for f in 0..frames.len() {
            let a = 0.05 * f as f64 + i as f64 * 0.01;
            t.loc.push([x, y, 0.0]);
            t.rot.push([(a / 2.0).cos(), 0.0, 0.0, (a / 2.0).sin()]);
            t.scale.push([1.0, 1.0, 1.0]);
        }
        objects.push(BakedObject {
            name: format!("inst_{i}"),
            mesh: i % 8,
            material: i % 2,
            track: Some(i),
            bodies: vec![format!("inst_{i}")],
        });
        tracks.push(t);
    }
    Baked {
        name: format!("scale_{n}"),
        fps: 24.0,
        frames,
        meshes,
        materials: vec![
            BakedMaterial {
                name: "steel".into(),
                look: Look::default(),
                finish: None,
            },
            BakedMaterial {
                name: "brass".into(),
                look: Look {
                    color: [0.8, 0.55, 0.2],
                    metallic: 1.0,
                    roughness: 0.3,
                },
                finish: None,
            },
        ],
        objects,
        tracks,
        object_of: Default::default(),
    }
}

#[test]
fn push_cost_by_size() {
    if skip("push_cost_by_size") {
        return;
    }
    let dir = job_dir("scale");
    let mut w = Worker::from_env(&dir).expect("worker");
    println!("instances  triangles  unique_tris  package_MB  push_s(load/mesh/keys)  blend_MB blend_s  glb_MB glb_s");
    for &n in &[100usize, 1000, 5000] {
        for &total in &[1_000_000usize, 5_000_000] {
            let baked = synthetic(n, total);
            let sub = format!("s{n}_{}m", total / 1_000_000);
            let info = write_package(&dir.join(&sub), &baked, None).expect("package");
            let t = Instant::now();
            let r = push(
                &mut w,
                &sub,
                json!({"empty_scene": true, "blend": format!("{sub}.blend"), "glb": format!("{sub}.glb")}),
            )
            .expect("push");
            let wall = t.elapsed().as_secs_f64();
            let d = &r.data;
            println!(
                "{n:>9} {:>10} {:>12} {:>11.1} {:>7.1} ({}/{}/{}) {:>8.1} {:>7} {:>7.1} {:>6}  wall {wall:.1} s",
                baked.triangles(),
                baked.triangles_unique(),
                info.bytes as f64 / 1e6,
                d["seconds_total"].as_f64().unwrap_or(0.0),
                d["seconds"]["load"],
                d["seconds"]["meshes"],
                d["seconds"]["keys"],
                d["blend"]["bytes"].as_f64().unwrap_or(0.0) / 1e6,
                d["blend"]["seconds"],
                d["glb"]["bytes"].as_f64().unwrap_or(0.0) / 1e6,
                d["glb"]["seconds"],
            );
            assert_eq!(d["objects"].as_u64(), Some(n as u64));
            let _ = std::fs::remove_file(dir.join(format!("{sub}.blend")));
            let _ = std::fs::remove_file(dir.join(format!("{sub}.glb")));
        }
    }
}
