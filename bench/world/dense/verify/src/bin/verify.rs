//! Independent verification of the dense track. Subcommands:
//!
//! * `trees [seed] [n]`      claim 1: random instance trees (rotation, non-uniform scale,
//!   mirroring, shear, nested scales 1e-3…1e3, degenerate triangles, exact overlaps) — two-level
//!   against a flat render of the flattened scene, ray by ray and image by image.
//! * `million [n]`           claim 1: one mesh instanced n (default 10⁶) times.
//! * `speed [reps]`          claim 4: flat vs two-level rays/s on single-mesh scenes, same rays?
//! * `determinism`           claim 9: bytes across runs and thread counts.
//! * `offset-compare <base_dir> <head_dir> <png>`  claim 3: the offset sheet.
//! * `converge <scene> ...`  claim 2: convergence of two-level vs flat (see `converge`).
//! * `furnace`, `leaks`      claim 2: energy and leaks with instanced / scaled geometry.
//! * `lod ...`               claim 5.

#[path = "../../../../../../crates/forma-render/tests/dense_common/mod.rs"]
#[allow(dead_code, unused_imports)]
mod dense_common;

#[path = "../../../src/scenes.rs"]
#[allow(dead_code, unused_imports)]
mod t36;

mod extra;
mod adv;
mod r3;

use std::sync::Arc;
use std::time::Instant;

use dense_verify::*;
use forma_render::accel::trace::Geo;
use forma_render::accel::xform::Affine;
use forma_render::math::{oct_decode, v3, V3};
use forma_render::scene::instances::{self, AccelMode, Instance, InstancedScene, MeshData};
use forma_render::scene::pack::{NONE, SMOOTH_BIT};
use forma_render::scenes;
use forma_render::{Backend, Prepared, RenderOutput, RenderSettings, Renderer};
use forma_world::film::{FrameScene, Light, WorldLight};

fn md(name: &str, m: &scenes::Mesh, slot: u32) -> MeshData {
    MeshData {
        name: name.into(),
        positions: Arc::new(m.v.iter().map(|p| p.arr()).collect()),
        tris: Arc::new(m.t.clone()),
        normals: m
            .n
            .as_ref()
            .map(|n| Arc::new(n.iter().map(|p| p.arr()).collect())),
        tri_material: Arc::new(vec![slot]),
    }
}

fn base_scene(w: u32, h: u32, eye: V3, target: V3) -> InstancedScene {
    InstancedScene {
        frame: 0,
        meshes: vec![],
        instances: vec![],
        bindings: vec![],
        materials: vec![],
        lights: vec![],
        world: WorldLight {
            radiance: [0.1, 0.1, 0.12],
        },
        camera: scenes::camera(eye, target, 35.0, w, h),
        notes: vec![],
    }
}

fn sun(dir: V3, e: f32) -> Light {
    let d = dir.norm();
    Light::Sun {
        direction: d.arr(),
        irradiance: [e, e, e],
        angle: 0.02,
    }
}

/// A mesh with degenerate triangles: zero-area (repeated vertex), collinear, a sliver, plus
/// a normal closed tetrahedron so it is visible.
fn degenerate_mesh() -> scenes::Mesh {
    let v = vec![
        v3(0.0, 0.0, 0.0),
        v3(1.0, 0.0, 0.0),
        v3(0.0, 1.0, 0.0),
        v3(0.0, 0.0, 1.0),
        v3(0.5, 0.0, 0.0),        // collinear with 0 and 1
        v3(0.5, 0.5, 1e-7),       // sliver apex
        v3(0.25, 0.25, 0.25),     // interior point
    ];
    let t = vec![
        [0, 2, 1],
        [0, 1, 3],
        [0, 3, 2],
        [1, 2, 3],
        [0, 0, 1], // zero area, repeated vertex
        [0, 4, 1], // collinear
        [1, 5, 2], // near-degenerate sliver
        [6, 6, 6], // a point
    ];
    scenes::Mesh { v, t, n: None }
}

/// Transform classes (the kind of each instance is reported per class):
/// 0 moderate: rotation × per-axis scale 0.3…1.5;
/// 1 nested: parent uniform scale s ∈ [1e-3, 1e3] (log-uniform) and rotation, child rotation ×
///   per-axis scale (0.3…1.5)/s — a scene-graph pair whose product is moderate, composed in f64
///   and rounded once to f32 (as `Affine::compose` does);
/// 2 anisotropic: per-axis scale log-uniform 0.01…10 (condition number up to 1e3);
/// 3 tiny: uniform scale 1e-3…1e-2 (millimetre parts);
/// each with probability 0.35 a mirror (negative determinant) and 0.35 a shear.
fn random_tf(r: &mut Sm, kind: u32) -> Affine {
    let axis = |r: &mut Sm| v3(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0));
    let mod3 = |r: &mut Sm| v3(r.range(0.3, 1.5), r.range(0.3, 1.5), r.range(0.3, 1.5));
    let mut m = match kind {
        0 => Affine::trs(V3::ZERO, axis(r), r.range(0.0, 6.283), mod3(r)),
        1 => {
            let s = r.log_range(1e-3, 1e3);
            let parent = Affine::trs(V3::ZERO, axis(r), r.range(0.0, 6.283), V3::splat(s));
            let c = mod3(r);
            let child = Affine::trs(V3::ZERO, axis(r), r.range(0.0, 6.283), c * (1.0 / s));
            parent.compose(&child)
        }
        2 => Affine::trs(
            V3::ZERO,
            axis(r),
            r.range(0.0, 6.283),
            v3(r.log_range(0.01, 10.0), r.log_range(0.01, 10.0), r.log_range(0.01, 10.0)),
        ),
        _ => Affine::trs(V3::ZERO, axis(r), r.range(0.0, 6.283), V3::splat(r.log_range(1e-3, 1e-2))),
    };
    if r.f() < 0.35 {
        let mut f = Affine::IDENTITY;
        let a = (r.next() % 3) as usize;
        f.m[a][a] = -1.0;
        m = m.compose(&f);
    }
    if r.f() < 0.35 {
        let mut sh = Affine::IDENTITY;
        sh.m[0][1] = r.range(-0.8, 0.8);
        sh.m[1][2] = r.range(-0.8, 0.8);
        m = m.compose(&sh);
    }
    m
}

/// Random instance scene with `n` instances in a 6 m cube; returns the kind of each instance.
fn tree_scene_k(seed: u64, n: usize, w: u32, h: u32, degenerate: bool) -> (InstancedScene, Vec<u32>) {
    let mut r = Sm(seed);
    let mut kinds = vec![];
    let mut s = base_scene(w, h, v3(1.0, -9.0, 5.0), v3(0.0, 0.0, 0.0));
    s.materials.push(scenes::mat("a", [0.7, 0.6, 0.5], 0.0, 0.6));
    s.materials.push(scenes::mat("b", [0.8, 0.8, 0.8], 1.0, 0.2));
    s.materials.push(scenes::mat("c", [0.2, 0.5, 0.8], 0.0, 0.9));
    s.meshes.push(md("bolt", &dense_common::bolt(10), 0));
    s.meshes
        .push(md("sphere", &scenes::sphere(V3::ZERO, 0.5, 20, 10, true), 1));
    s.meshes.push(md(
        "box",
        &scenes::box_rot(v3(-0.5, -0.5, -0.5), v3(0.5, 0.5, 0.5), 0.0),
        2,
    ));
    s.meshes.push(md(
        "sheet",
        &scenes::quad(v3(-0.5, -0.5, 0.0), v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0)),
        2,
    ));
    if degenerate {
        s.meshes.push(md("degenerate", &degenerate_mesh(), 0));
    }
    let nm = s.meshes.len() as u64;
    for k in 0..n {
        let kind = (r.next() % 4) as u32;
        let mut tf = random_tf(&mut r, kind);
        let p = v3(r.range(-3.0, 3.0), r.range(-3.0, 3.0), r.range(-3.0, 3.0));
        tf.m[0][3] = p.x;
        tf.m[1][3] = p.y;
        tf.m[2][3] = p.z;
        let mesh = (r.next() % nm) as u32;
        s.instances.push(Instance {
            mesh,
            transform: tf,
            object_id: 1 + k as u32,
            binding: NONE,
            visible: true,
        });
        kinds.push(kind);
        // ~8 %: an exact duplicate (same transform, same mesh) with another object id
        if r.f() < 0.08 {
            s.instances.push(Instance {
                mesh,
                transform: tf,
                object_id: 100_000 + k as u32,
                binding: NONE,
                visible: true,
            });
            kinds.push(kind);
        }
    }
    s.lights.push(sun(v3(0.3, -0.4, 1.0), 3.0));
    (s, kinds)
}

fn tree_scene(seed: u64, n: usize, w: u32, h: u32) -> InstancedScene {
    tree_scene_k(seed, n, w, h, true).0
}

fn world_point(tf: &Affine, p: [f32; 3]) -> [f64; 3] {
    let m = &tf.m;
    let p = [f64::from(p[0]), f64::from(p[1]), f64::from(p[2])];
    let mut o = [0.0; 3];
    for i in 0..3 {
        o[i] = f64::from(m[i][0]) * p[0]
            + f64::from(m[i][1]) * p[1]
            + f64::from(m[i][2]) * p[2]
            + f64::from(m[i][3]);
    }
    o
}

#[derive(Default, Debug)]
struct RayCmp {
    rays: usize,
    hit_miss: usize,
    obj: usize,
    obj_samedist: usize,
    shadow: usize,
    ng_flip: usize,
    ns_bad: usize,
    terr: Vec<f32>,
    /// per aimed-instance kind: (rays, rays with any disagreement)
    by_kind: [(usize, usize); 4],
}

/// Ray-by-ray comparison of two geometries on rays aimed at interior points of random
/// instance triangles, from distances proportional to the instance size.
fn compare_rays(sc: &InstancedScene, gf: &Geo, gt: &Geo, nrays: usize, seed: u64) -> RayCmp {
    compare_rays_k(sc, None, gf, gt, nrays, seed)
}

fn compare_rays_k(
    sc: &InstancedScene,
    kinds: Option<&[u32]>,
    gf: &Geo,
    gt: &Geo,
    nrays: usize,
    seed: u64,
) -> RayCmp {
    let mut r = Sm(seed);
    let mut c = RayCmp::default();
    let vis: Vec<usize> = (0..sc.instances.len()).filter(|&i| sc.instances[i].visible).collect();
    for _ in 0..nrays {
        let ii = vis[(r.next() % vis.len() as u64) as usize];
        let inst = &sc.instances[ii];
        let kind = kinds.map_or(0, |k| k[ii] as usize);
        let before = c.hit_miss + c.obj + c.shadow;
        let m = &sc.meshes[inst.mesh as usize];
        let t = m.tris[(r.next() % m.tris.len() as u64) as usize];
        let (mut a, mut b) = (r.range(0.05, 0.9), r.range(0.05, 0.9));
        if a + b > 0.95 {
            a = 0.95 - a.min(0.9);
            b = b.min(0.95 - a - 0.05).max(0.05);
        }
        let pw = |i: usize| world_point(&inst.transform, m.positions[t[i] as usize]);
        let (p0, p1, p2) = (pw(0), pw(1), pw(2));
        let mut p = [0.0f64; 3];
        for k in 0..3 {
            p[k] = p0[k] + f64::from(a) * (p1[k] - p0[k]) + f64::from(b) * (p2[k] - p0[k]);
        }
        let size = {
            let mut e = 0.0f64;
            for k in 0..3 {
                e = e.max((p1[k] - p0[k]).abs()).max((p2[k] - p0[k]).abs());
            }
            e.max(1e-6)
        };
        let dir = v3(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0)).norm();
        let dist = size * f64::from(r.log_range(0.5, 200.0));
        let o = v3(
            (p[0] + f64::from(dir.x) * dist) as f32,
            (p[1] + f64::from(dir.y) * dist) as f32,
            (p[2] + f64::from(dir.z) * dist) as f32,
        );
        let d = v3(
            (p[0] - f64::from(o.x)) as f32,
            (p[1] - f64::from(o.y)) as f32,
            (p[2] - f64::from(o.z)) as f32,
        )
        .norm();
        if !d.is_finite() {
            continue;
        }
        c.rays += 1;
        let hf = gf.trace(o, d, f32::MAX, false);
        let ht = gt.trace(o, d, f32::MAX, false);
        if (hf.tri == NONE) != (ht.tri == NONE) {
            c.hit_miss += 1;
        } else if hf.tri != NONE {
            let (tf_, tt) = (gf.hit_tri(&hf), gt.hit_tri(&ht));
            if tf_.obj != tt.obj {
                c.obj += 1;
                if (hf.t - ht.t).abs() <= 1e-5 * hf.t {
                    c.obj_samedist += 1;
                }
            } else {
                c.terr.push((hf.t - ht.t).abs() / hf.t.max(1e-30));
                let na = tf_.e1.cross(tf_.e2).norm();
                let nb = tt.e1.cross(tt.e2).norm();
                if na.dot(nb) < 0.999 && na.dot(nb) > -0.999 {
                    c.ng_flip += 1;
                }
                if tf_.flags & SMOOTH_BIT != 0 {
                    let interp = |tr: &forma_render::scene::pack::TriRec, u: f32, v: f32| {
                        (oct_decode(tr.n[0]) * (1.0 - u - v)
                            + oct_decode(tr.n[1]) * u
                            + oct_decode(tr.n[2]) * v)
                            .norm()
                    };
                    let (sa, sb) = (interp(&tf_, hf.u, hf.v), interp(&tt, ht.u, ht.v));
                    if sa.dot(sb) < 0.9999 {
                        c.ns_bad += 1;
                    }
                }
            }
        }
        let tm = (dist * f64::from(r.range(0.5, 1.5))) as f32;
        if gf.occluded(o, d, tm) != gt.occluded(o, d, tm) {
            c.shadow += 1;
        }
        c.by_kind[kind].0 += 1;
        if c.hit_miss + c.obj + c.shadow > before {
            c.by_kind[kind].1 += 1;
        }
    }
    c
}

fn q(v: &mut [f32], f: f64) -> f32 {
    if v.is_empty() {
        return f32::NAN;
    }
    v.sort_by(f32::total_cmp);
    v[((v.len() - 1) as f64 * f) as usize]
}

fn print_cmp(label: &str, mut c: RayCmp) {
    let n = c.terr.len();
    println!(
        "{label}: {} rays: hit/miss differ {}, object differs {} (of which equal t {}), shadow differs {}, geometric normal differs {}, shading normal > 0.8° {}; rel t err median {:.1e} p99.9 {:.1e} max {:.1e} (n={n})",
        c.rays,
        c.hit_miss,
        c.obj,
        c.obj_samedist,
        c.shadow,
        c.ng_flip,
        c.ns_bad,
        q(&mut c.terr, 0.5),
        q(&mut c.terr, 0.999),
        q(&mut c.terr, 1.0)
    );
    if c.by_kind.iter().map(|k| k.0).sum::<usize>() > c.by_kind[0].0 {
        let names = ["moderate", "nested 1e-3..1e3", "aniso cond<=1e3", "tiny 1e-3..1e-2"];
        let parts: Vec<String> = (0..4)
            .map(|k| {
                format!(
                    "{} {}/{} ({:.4}%)",
                    names[k],
                    c.by_kind[k].1,
                    c.by_kind[k].0,
                    100.0 * c.by_kind[k].1 as f64 / c.by_kind[k].0.max(1) as f64
                )
            })
            .collect();
        println!("      rays with any disagreement, by class of the aimed instance: {}", parts.join("; "));
    }
}

fn img_cmp(label: &str, a: &RenderOutput, b: &RenderOutput) {
    let same = a.color == b.color && a.object_id == b.object_id && a.depth == b.depth;
    let ids = a
        .object_id
        .iter()
        .zip(&b.object_id)
        .filter(|(x, y)| x != y)
        .count();
    let off = dense_common::beyond(a, b, 1e-3);
    println!(
        "{label}: bit-identical {same}; PSNR {:.1} dB; {:.4}% px > 1e-3; id px differ {ids}/{}; mean {:.5} vs {:.5}",
        psnr(&a.color, &b.color),
        100.0 * off as f64 / a.color.len() as f64,
        a.object_id.len(),
        mean(&a.color),
        mean(&b.color)
    );
}

fn cpu() -> Renderer {
    Renderer::new(Backend::Cpu).expect("cpu")
}

fn trees(args: &[String]) {
    let seed: u64 = args.first().and_then(|s| s.parse().ok()).unwrap_or(1);
    let n: usize = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(400);
    let (w, h) = (160, 100);
    for degenerate in [false, true] {
        for sd in seed..seed + 3 {
            let (sc, kinds) = tree_scene_k(sd, n, w, h, degenerate);
            let flat_scene = sc.flatten();
            let flat = instances::prepare_frame(&flat_scene, AccelMode::Flat).expect("flat");
            let two = instances::prepare(&sc).expect("two");
            let rec = instances::prepare_frame(&flat_scene, AccelMode::TwoLevel).expect("rec");
            let unique =
                instances::prepare_frame(&flat_scene, AccelMode::TwoLevelUnique).expect("u");
            println!(
                "trees seed {sd} (degenerate mesh {degenerate}): {} instances, {} instanced tris; loadavg {}",
                sc.instances.len(),
                sc.instanced_triangles(),
                loadavg()
            );
            print_cmp(
                "  rays two-level vs flat",
                compare_rays_k(&sc, Some(&kinds), &flat.geo(), &two.geo(), 200_000, sd),
            );
            print_cmp(
                "  rays recovered-instances vs flat",
                compare_rays_k(&sc, Some(&kinds), &flat.geo(), &rec.geo(), 100_000, sd + 7),
            );
            print_cmp(
                "  rays two-level-unique (identity) vs flat",
                compare_rays_k(&sc, Some(&kinds), &flat.geo(), &unique.geo(), 100_000, sd + 9),
            );
            let r = cpu();
            for b in [0u32, 4] {
                let s = settings(32, b, 3);
                let a = r.render(&flat, &s).expect("r");
                let t = r.render(&two, &s).expect("r");
                img_cmp(&format!("  image {b} bounces two-level vs flat"), &a, &t);
                let u = r.render(&unique, &s).expect("r");
                img_cmp(&format!("  image {b} bounces two-level-unique vs flat"), &a, &u);
                if b == 4 && sd == seed && degenerate {
                    save_png(&format!("{}/trees_{sd}.png", outdir()), w, h, &t.color, 0.0);
                }
            }
        }
    }
}

fn tree_depth(nodes: &[forma_render::accel::bvh::Node]) -> (usize, usize) {
    // (max depth, max simultaneous stack entries a traversal can need = depth - 1)
    let mut best = 0;
    let mut st = vec![(0usize, 1usize)];
    while let Some((i, d)) = st.pop() {
        best = best.max(d);
        let n = nodes[i];
        if n.count == 0 {
            st.push((n.left_first as usize, d + 1));
            st.push((n.left_first as usize + 1, d + 1));
        }
    }
    (best, best.saturating_sub(1))
}

fn depth_cmd(args: &[String]) {
    let seed: u64 = args.first().and_then(|s| s.parse().ok()).unwrap_or(1);
    let n: usize = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(400);
    let sc = tree_scene(seed, n, 160, 100);
    let flat = instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("flat");
    let unique = instances::prepare_frame(&sc.flatten(), AccelMode::TwoLevelUnique).expect("u");
    let two = instances::prepare(&sc).expect("t");
    println!("flat BVH depth {:?}", tree_depth(flat.geo().nodes));
    for (lab, p) in [("unique", &unique), ("two", &two)] {
        let st = p.instancing().expect("i");
        let bd = st.two.blas.iter().map(|b| tree_depth(&b.nodes).0).max();
        println!("{lab}: TLAS depth {:?}, max BLAS depth {:?}", tree_depth(&st.two.tlas), bd);
    }
}

fn debug_unique(args: &[String]) {
    let seed: u64 = args.first().and_then(|s| s.parse().ok()).unwrap_or(2);
    let sc = tree_scene(seed, 400, 160, 100);
    let fs = sc.flatten();
    let flat = instances::prepare_frame(&fs, AccelMode::Flat).expect("flat");
    let unique = instances::prepare_frame(&fs, AccelMode::TwoLevelUnique).expect("u");
    let (gf, gu) = (flat.geo(), unique.geo());
    let mut r = Sm(seed + 9);
    let mut shown = 0;
    let vis: Vec<&Instance> = sc.instances.iter().filter(|i| i.visible).collect();
    for _ in 0..50_000 {
        let inst = vis[(r.next() % vis.len() as u64) as usize];
        let m = &sc.meshes[inst.mesh as usize];
        let t = m.tris[(r.next() % m.tris.len() as u64) as usize];
        let (a, b) = (r.range(0.05, 0.45), r.range(0.05, 0.45));
        let pw = |i: usize| world_point(&inst.transform, m.positions[t[i] as usize]);
        let (p0, p1, p2) = (pw(0), pw(1), pw(2));
        let mut p = [0.0f64; 3];
        for k in 0..3 {
            p[k] = p0[k] + f64::from(a) * (p1[k] - p0[k]) + f64::from(b) * (p2[k] - p0[k]);
        }
        let dir = v3(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0)).norm();
        let dist = f64::from(r.log_range(0.01, 10.0));
        let o = v3((p[0] + f64::from(dir.x) * dist) as f32, (p[1] + f64::from(dir.y) * dist) as f32, (p[2] + f64::from(dir.z) * dist) as f32);
        let d = v3((p[0] - f64::from(o.x)) as f32, (p[1] - f64::from(o.y)) as f32, (p[2] - f64::from(o.z)) as f32).norm();
        let hf = gf.trace(o, d, f32::MAX, false);
        let hu = gu.trace(o, d, f32::MAX, false);
        let of = if hf.tri != NONE { gf.hit_tri(&hf).obj } else { 0 };
        let ou = if hu.tri != NONE { gu.hit_tri(&hu).obj } else { 0 };
        if of != ou && shown < 6 {
            shown += 1;
            let tf_ = if hf.tri != NONE { Some(gf.hit_tri(&hf)) } else { None };
            let tu = if hu.tri != NONE { Some(gu.hit_tri(&hu)) } else { None };
            println!("o {o:?} d {d:?}\n  flat t {:e} obj {of} prim {:?} v0 {:?}\n  uniq t {:e} obj {ou} prim {:?} v0 {:?}",
                hf.t, tf_.map(|x| x.flags & !SMOOTH_BIT), tf_.map(|x| x.v0), hu.t, tu.map(|x| x.flags & !SMOOTH_BIT), tu.map(|x| x.v0));
            // Brute force over all flat triangles
            let mut best = (f32::MAX, 0u32, 0u32);
            for tr in gf.tris.iter() {
                let (tt, _, _) = forma_render::accel::trace::tri_hit(tr, o, d);
                let pr = tr.flags & !SMOOTH_BIT;
                if tt < best.0 || (tt == best.0 && tt < f32::MAX && pr < best.2) { best = (tt, tr.obj, pr); }
            }
            println!("  brute force: t {:e} obj {} prim {}", best.0, best.1, best.2);
            let st = unique.instancing().expect("i");
            let two = &st.two;
            for (k, rec) in two.insts.iter().enumerate() {
                if two.cold[rec.id as usize].obj != of { continue; }
                let b = &two.blas[rec.blas as usize];
                let wb = two.fwd[rec.id as usize].bounds(&b.bounds);
                let inv = forma_render::accel::bvh::safe_inv(d);
                let e = forma_render::accel::bvh::ray_aabb(o, inv, wb.min, wb.max, f32::MAX);
                // single-instance structure
                let mut one = two.clone();
                one.insts = vec![*rec];
                one.tlas = vec![forma_render::accel::bvh::Node { bmin: wb.min, left_first: 0, bmax: wb.max, count: 1 }];
                let h1 = one.trace(o, d, f32::MAX, false);
                // brute force over the BLAS triangles
                let mut bb = f32::MAX;
                for tr in &b.tris { bb = bb.min(forma_render::accel::trace::tri_hit(tr, o, d).0); }
                let nb = forma_render::accel::bvh::ray_aabb(o, inv, b.nodes[0].bmin, b.nodes[0].bmax, f32::MAX);
                // which slot holds the brute-force triangle, and the node path to it
                let mut slot = usize::MAX;
                for (si, tr) in b.tris.iter().enumerate() { if forma_render::accel::trace::tri_hit(tr, o, d).0 == bb { slot = si; } }
                let mut bp = vec![];
                fn findb(t: &[forma_render::accel::bvh::Node], i: usize, k: u32, path: &mut Vec<usize>) -> bool {
                    let n = t[i];
                    if n.count > 0 { return k >= n.left_first && k < n.left_first + n.count; }
                    for c in [n.left_first as usize, n.left_first as usize + 1] {
                        path.push(c);
                        if findb(t, c, k, path) { return true; }
                        path.pop();
                    }
                    false
                }
                findb(&b.nodes, 0, slot as u32, &mut bp);
                let tr = b.tris[slot];
                let mut tb = forma_render::accel::bvh::Aabb::EMPTY;
                tb.grow(tr.v0); tb.grow(tr.v0 + tr.e1); tb.grow(tr.v0 + tr.e2);
                println!("  brute triangle slot {slot}: v0 {:?} e1 {:?} e2 {:?}; its box {:?}..{:?} entry {:e}", tr.v0, tr.e1, tr.e2, tb.min, tb.max, forma_render::accel::bvh::ray_aabb(o, inv, tb.min, tb.max, f32::MAX));
                for &ni in &bp {
                    let n = b.nodes[ni];
                    println!("    blas node {ni}: entry {:e} box {:?}..{:?} count {}", forma_render::accel::bvh::ray_aabb(o, inv, n.bmin, n.bmax, f32::MAX), n.bmin, n.bmax, n.count);
                }
                println!("  inst slot {k} id {} blas {} ({} tris, {} nodes): world box entry {e:e}, BLAS root entry {nb:e}; alone t {:e}; brute BLAS {bb:e}; root box {:?}..{:?}", rec.id, rec.blas, b.tris.len(), b.nodes.len(), h1.t, b.nodes[0].bmin, b.nodes[0].bmax);
                // find the TLAS path to slot k
                let mut path = vec![];
                fn find(t: &[forma_render::accel::bvh::Node], i: usize, k: u32, path: &mut Vec<usize>) -> bool {
                    let n = t[i];
                    if n.count > 0 { return k >= n.left_first && k < n.left_first + n.count; }
                    for c in [n.left_first as usize, n.left_first as usize + 1] {
                        path.push(c);
                        if find(t, c, k, path) { return true; }
                        path.pop();
                    }
                    false
                }
                find(&two.tlas, 0, k as u32, &mut path);
                for &ni in &path {
                    let n = two.tlas[ni];
                    let ent = forma_render::accel::bvh::ray_aabb(o, inv, n.bmin, n.bmax, f32::MAX);
                    let contains = n.bmin.x <= wb.min.x && n.bmin.y <= wb.min.y && n.bmin.z <= wb.min.z && n.bmax.x >= wb.max.x && n.bmax.y >= wb.max.y && n.bmax.z >= wb.max.z;
                    println!("    tlas node {ni}: entry {ent:e} contains-inst-box {contains} count {}", n.count);
                }
            }
        }
    }
}

/// Exact duplicates: which copy does each path report?
fn ties(args: &[String]) {
    let seed: u64 = args.first().and_then(|s| s.parse().ok()).unwrap_or(1);
    let (sc, kinds) = tree_scene_k(seed, 400, 160, 100, false);
    let flat = instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("flat");
    let two = instances::prepare(&sc).expect("two");
    let (gf, gt) = (flat.geo(), two.geo());
    let mut r = Sm(seed);
    let (mut pair_f_first, mut pair_f_second, mut pair_t_first, mut pair_t_second, mut other) = (0, 0, 0, 0, 0);
    let mut kinds_bad = [0usize; 4];
    let vis: Vec<usize> = (0..sc.instances.len()).collect();
    for _ in 0..200_000 {
        let ii = vis[(r.next() % vis.len() as u64) as usize];
        let inst = &sc.instances[ii];
        let m = &sc.meshes[inst.mesh as usize];
        let t = m.tris[(r.next() % m.tris.len() as u64) as usize];
        let (a, b) = (r.range(0.05, 0.45), r.range(0.05, 0.45));
        let pw = |i: usize| world_point(&inst.transform, m.positions[t[i] as usize]);
        let (p0, p1, p2) = (pw(0), pw(1), pw(2));
        let mut p = [0.0f64; 3];
        for k in 0..3 { p[k] = p0[k] + f64::from(a) * (p1[k] - p0[k]) + f64::from(b) * (p2[k] - p0[k]); }
        let dir = v3(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0)).norm();
        let size = (0..3).map(|k| (p1[k]-p0[k]).abs().max((p2[k]-p0[k]).abs())).fold(1e-6, f64::max);
        let dist = size * f64::from(r.log_range(0.5, 200.0));
        let o = v3((p[0] + f64::from(dir.x) * dist) as f32, (p[1] + f64::from(dir.y) * dist) as f32, (p[2] + f64::from(dir.z) * dist) as f32);
        let d = v3((p[0] - f64::from(o.x)) as f32, (p[1] - f64::from(o.y)) as f32, (p[2] - f64::from(o.z)) as f32).norm();
        let hf = gf.trace(o, d, f32::MAX, false);
        let ht = gt.trace(o, d, f32::MAX, false);
        if hf.tri == NONE || ht.tri == NONE { continue; }
        let (of, ot) = (gf.hit_tri(&hf).obj, gt.hit_tri(&ht).obj);
        if of == ot { continue; }
        let base = |x: u32| if x >= 100_000 { x - 100_000 + 1 } else { x };
        if base(of) == base(ot) {
            if pair_f_first + pair_f_second < 3 {
                let st = two.instancing().expect("i");
                let rec = st.two.insts[ht.inst as usize];
                println!("  tie case: mesh {} kind {} ht.t {:e} hf.t {:e} two-level picked id {} (slot {}) ; obj f {of} t {ot}", sc.meshes[inst.mesh as usize].name, kinds[ii], ht.t, hf.t, rec.id, ht.inst);
                // which slot holds the other copy
                for (k, x) in st.two.insts.iter().enumerate() { if st.two.cold[x.id as usize].obj == of { println!("    other copy id {} slot {k}", x.id); } }
            }
            if of < 100_000 { pair_f_first += 1 } else { pair_f_second += 1 }
            if ot < 100_000 { pair_t_first += 1 } else { pair_t_second += 1 }
        } else {
            other += 1;
            kinds_bad[kinds[ii] as usize] += 1;
        }
    }
    println!("ties seed {seed}: object mismatches between the two copies of a duplicated instance: flat picked first copy {pair_f_first} / second {pair_f_second}; two-level first {pair_t_first} / second {pair_t_second}; other mismatches {other} by aimed class {kinds_bad:?}");
}

/// Object-id coverage of every instance of mesh `k` in a T36 scene (pixel-centre rays),
/// written as PFM (1 = covered), for comparison with `scripts/cycles_mask.py`.
fn mask_cmd(args: &[String]) {
    let name = &args[0];
    let k: u32 = args[1].parse().expect("mesh index");
    let out = &args[2];
    let d = t36::by_name(name, 480, 270, 1).expect("scene");
    let ids: std::collections::HashSet<u32> = d
        .scene
        .instances
        .iter()
        .filter(|i| i.mesh == k)
        .map(|i| i.object_id)
        .collect();
    let n_ids = d.scene.instances.iter().map(|i| i.object_id).collect::<std::collections::HashSet<_>>().len();
    let p = instances::prepare(&d.scene).expect("prep");
    let o = cpu().render(&p, &settings(1, 0, 1)).expect("r");
    let m: Vec<[f32; 3]> = o.object_id.iter().map(|i| if ids.contains(i) { [1.0; 3] } else { [0.0; 3] }).collect();
    forma_render::output::pfm::write_pfm(std::path::Path::new(out), o.width, o.height, &m).expect("pfm");
    println!("mask {name} mesh {k}: {} instances, {n_ids} distinct object ids in the scene, coverage {:.4}", ids.len(), m.iter().map(|x| f64::from(x[0])).sum::<f64>() / m.len() as f64);
}

/// T36 warehouse without bolts, direct light only: two-level, and the flat path of the same
/// frame, written as PFM (`<prefix>_two.pfm`, `<prefix>_flat.pfm`).
fn nobolts(args: &[String]) {
    let prefix = &args[0];
    let spp: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(256);
    let bounces: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(0);
    let mut d = t36::by_name("warehouse", 480, 270, 1).expect("scene");
    for i in d.scene.instances.iter_mut() {
        if d.scene.meshes[i.mesh as usize].name.starts_with("bolt") {
            i.visible = false;
        }
    }
    let two = instances::prepare(&d.scene).expect("two");
    let flat = instances::prepare_frame(&d.scene.flatten(), AccelMode::Flat).expect("flat");
    let s = settings(spp, bounces, 1);
    let a = cpu().render(&two, &s).expect("r");
    let b = cpu().render(&flat, &s).expect("r");
    a.save_pfm(format!("{prefix}_two.pfm")).expect("pfm");
    b.save_pfm(format!("{prefix}_flat.pfm")).expect("pfm");
    img_cmp("warehouse without bolts: two-level vs flat", &b, &a);
}

/// Claim 9 on the GPU backend (software adapter): hash of repeated renders of two-level and
/// flat scenes; run the process under different LP_NUM_THREADS to compare across thread counts.
fn gpu_determinism(_args: &[String]) {
    let mut cfg = forma_render::RendererConfig::from_env();
    cfg.auto_allows_software_adapter = true;
    let r = match Renderer::with_config(Backend::Gpu, &cfg) {
        Ok(r) => r,
        Err(e) => {
            println!("gpu-determinism: no GPU backend ({e})");
            return;
        }
    };
    let (w, h) = (128, 80);
    let cases: Vec<(&str, Prepared)> = vec![
        ("bolts two-level", instances::prepare(&dense_common::bolts(w, h, 300, 5)).expect("p")),
        ("skewed two-level", instances::prepare(&dense_common::skewed(w, h, 7)).expect("p")),
        ("cornell flat", instances::prepare_frame(&scenes::cornell(w, h), AccelMode::Flat).expect("p")),
    ];
    for (name, p) in &cases {
        let hs: Vec<u64> = (0..3).map(|_| hash(&r.render(p, &settings(8, 4, 9)).expect("r"))).collect();
        let o = r.render(p, &settings(8, 4, 9)).expect("r");
        println!(
            "gpu-determinism {name} on {:?} (LP_NUM_THREADS={:?}): {hs:x?} -> identical {}; backend {}",
            r.info().adapter,
            std::env::var("LP_NUM_THREADS").ok(),
            hs.iter().all(|x| *x == hs[0]),
            o.diagnostics.backend
        );
    }
}

/// T-G1-style CPU↔GPU agreement on the Cornell box across seeds, sizes and bounce counts
/// (software adapter), with the T-G1 tolerance (PSNR ≥ 80 dB, ≤ 0.1 % px > 1e-3 relative).
fn cpu_gpu(args: &[String]) {
    let spp: u32 = args.first().and_then(|s| s.parse().ok()).unwrap_or(256);
    let mut cfg = forma_render::RendererConfig::from_env();
    cfg.auto_allows_software_adapter = true;
    let g = match Renderer::with_config(Backend::Gpu, &cfg) {
        Ok(r) => r,
        Err(e) => {
            println!("cpu-gpu: no GPU backend ({e})");
            return;
        }
    };
    let c = cpu();
    for &(w, h) in &[(320u32, 180u32), (256, 256), (480, 270)] {
        let scene = scenes::cornell(w, h);
        let pc = c.prepare(&scene).expect("p");
        let pg = g.prepare(&scene).expect("p");
        for &bounces in &[0u32, 1, 16] {
            for seed in 1..=3u32 {
                if bounces != 16 && seed > 1 {
                    continue;
                }
                let s = settings(spp, bounces, seed);
                let a = c.render(&pc, &s).expect("cpu");
                let b = g.render(&pg, &s).expect("gpu");
                let p = psnr(&a.color, &b.color);
                let frac = dense_common::beyond(&a, &b, 1e-3) as f64 / a.color.len() as f64;
                println!(
                    "cpu-gpu cornell {w}x{h} {spp} spp {bounces} bounces seed {seed}: PSNR {p:.1} dB, {:.3}% px > 1e-3 ({}), backend {}",
                    100.0 * frac,
                    if p >= 80.0 && frac <= 0.001 { "T-G1 pass" } else { "T-G1 FAIL" },
                    b.diagnostics.backend
                );
            }
        }
    }
}

/// The flat oracle computed in f64: world positions (and normals) from the same f32 instance
/// matrices, evaluated in f64 and rounded once — an equally valid (more accurate) flattening.
fn flatten64(sc: &InstancedScene) -> FrameScene {
    let mut f = sc.flatten();
    let vis: Vec<&Instance> = sc.instances.iter().filter(|i| i.visible).collect();
    for (fm, inst) in f.meshes.iter_mut().zip(vis) {
        let m = &sc.meshes[inst.mesh as usize];
        fm.positions = Arc::new(
            m.positions
                .iter()
                .map(|p| {
                    let w = world_point(&inst.transform, *p);
                    [w[0] as f32, w[1] as f32, w[2] as f32]
                })
                .collect(),
        );
    }
    f
}

/// Is "f32 instance-space rounding" the whole story for transformed instances?
fn oracle64(_args: &[String]) {
    let (w, h, spp) = (240, 160, 64);
    let r = cpu();
    for (name, sc) in [
        ("bolts", dense_common::bolts(w, h, 150, 11)),
        ("skewed", dense_common::skewed(w, h, 12)),
        ("scales", dense_common::scales(w, h)),
    ] {
        let f32o = instances::prepare_frame(&sc.flatten(), AccelMode::Flat).expect("p");
        let f64o = instances::prepare_frame(&flatten64(&sc), AccelMode::Flat).expect("p");
        let two = instances::prepare(&sc).expect("p");
        for b in [0u32, 8] {
            let s = settings(spp, b, 5);
            let a = r.render(&f32o, &s).expect("r");
            let c = r.render(&f64o, &s).expect("r");
            let t = r.render(&two, &s).expect("r");
            let pct = |x: &RenderOutput, y: &RenderOutput| 100.0 * dense_common::beyond(x, y, 1e-3) as f64 / x.color.len() as f64;
            println!(
                "oracle64 {name} {b} bounces: f32-oracle vs f64-oracle {:.1} dB ({:.3}% px); two-level vs f32-oracle {:.1} dB ({:.3}% px); two-level vs f64-oracle {:.1} dB ({:.3}% px)",
                psnr(&a.color, &c.color), pct(&a, &c),
                psnr(&t.color, &a.color), pct(&t, &a),
                psnr(&t.color, &c.color), pct(&t, &c)
            );
        }
    }
}

fn outdir() -> String {
    std::env::var("VERIFY_OUT").unwrap_or_else(|_| ".".into())
}

fn million(args: &[String]) {
    let n: usize = args.first().and_then(|s| s.parse().ok()).unwrap_or(1_000_000);
    let (w, h) = (192, 120);
    let mut r = Sm(42);
    let mut s = base_scene(w, h, v3(0.0, -120.0, 40.0), v3(0.0, 0.0, 0.0));
    s.materials.push(scenes::mat("a", [0.7, 0.6, 0.5], 0.0, 0.6));
    let tet = scenes::Mesh {
        v: vec![
            v3(0.0, 0.0, 0.0),
            v3(1.0, 0.0, 0.0),
            v3(0.0, 1.0, 0.0),
            v3(0.0, 0.0, 1.0),
        ],
        t: vec![[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]],
        n: None,
    };
    s.meshes.push(md("tet", &tet, 0));
    for k in 0..n {
        let p = v3(r.range(-50.0, 50.0), r.range(-50.0, 50.0), r.range(-50.0, 50.0));
        let tf = Affine::trs(
            p,
            v3(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0)),
            r.range(0.0, 6.28),
            V3::splat(r.range(0.05, 0.5)),
        );
        s.instances.push(Instance {
            mesh: 0,
            transform: tf,
            object_id: 1 + k as u32,
            binding: NONE,
            visible: true,
        });
    }
    s.lights.push(sun(v3(0.3, -0.4, 1.0), 3.0));
    let t = Instant::now();
    let two = instances::prepare(&s).expect("two");
    let t_two = t.elapsed().as_secs_f64() * 1e3;
    let st = two.instancing().expect("inst").stats;
    println!(
        "million: {n} instances of a 4-triangle mesh: two-level prepare {t_two:.0} ms (TLAS {:.1} ms), instance bytes {} ({:.1} B/instance), peak RSS so far {:.0} MB; loadavg {}",
        st.tlas_build_ms,
        st.instance_bytes,
        st.instance_bytes as f64 / n as f64,
        vmhwm_mb(),
        loadavg()
    );
    let t = Instant::now();
    let fs = s.flatten();
    let flat = instances::prepare_frame(&fs, AccelMode::Flat).expect("flat");
    println!(
        "million: flat {} tris prepare {:.0} ms; peak RSS {:.0} MB",
        flat.triangle_count(),
        t.elapsed().as_secs_f64() * 1e3,
        vmhwm_mb()
    );
    print_cmp("  rays two-level vs flat", compare_rays(&s, &flat.geo(), &two.geo(), 300_000, 5));
    let rr = cpu();
    let set = settings(16, 0, 1);
    let a = rr.render(&flat, &set).expect("r");
    let b = rr.render(&two, &set).expect("r");
    img_cmp("  image 0 bounces two-level vs flat", &a, &b);
    let set = settings(16, 3, 1);
    let a = rr.render(&flat, &set).expect("r");
    let b = rr.render(&two, &set).expect("r");
    img_cmp("  image 3 bounces two-level vs flat", &a, &b);
}

/// Claim 4: rays/s flat vs two-level (identity instances) on single-mesh scenes; checks that
/// both trace the same rays (equal ray counts, bit-identical images) and the same tree.
fn speed(args: &[String]) {
    let reps: usize = args.first().and_then(|s| s.parse().ok()).unwrap_or(5);
    let (w, h) = (320, 180);
    let big = {
        let mut b = scenes::Builder::new(scenes::camera(
            v3(0.0, -3.0, 1.2),
            v3(0.0, 0.0, 0.5),
            35.0,
            w,
            h,
        ));
        b.scene.world.radiance = [0.4, 0.45, 0.5];
        let m = b.mat(scenes::mat("m", [0.7, 0.6, 0.5], 0.0, 0.5));
        b.add(
            "ball",
            &scenes::sphere(v3(0.0, 0.0, 0.6), 0.6, 1000, 490, true),
            m,
            1,
        );
        b.scene.lights.push(sun(v3(0.3, -0.4, 1.0), 3.0));
        b.scene
    };
    let cases: Vec<(&str, FrameScene)> = vec![
        ("cornell", scenes::cornell(w, h)),
        ("character", scenes::character(w, h, 0.0)),
        ("sphere980k", big),
    ];
    let r = cpu();
    let s = settings(16, 4, 1);
    for (name, sc) in &cases {
        let flat = instances::prepare_frame(sc, AccelMode::Flat).expect("flat");
        let two = instances::prepare_frame(sc, AccelMode::TwoLevelUnique).expect("two");
        // Same tree for a single mesh: compare node arrays.
        let st = two.instancing().expect("i");
        let same_tree = st.two.blas.len() == 1 && st.two.blas[0].nodes == flat.geo().nodes;
        let (mut tf, mut tt) = (vec![], vec![]);
        let (mut rf, mut rt) = (0u64, 0u64);
        let mut identical = true;
        for _ in 0..reps {
            let a = r.render(&flat, &s).expect("r");
            let b = r.render(&two, &s).expect("r");
            tf.push(a.diagnostics.mrays_per_s);
            tt.push(b.diagnostics.mrays_per_s);
            rf = a.diagnostics.rays;
            rt = b.diagnostics.rays;
            identical &= a.color == b.color && a.object_id == b.object_id;
        }
        tf.sort_by(f64::total_cmp);
        tt.sort_by(f64::total_cmp);
        let (mf, mt) = (tf[reps / 2], tt[reps / 2]);
        println!(
            "speed {name}: {} tris, {} BLAS, same tree as flat {same_tree}; flat {mf:.2} Mrays/s, two-level {mt:.2} Mrays/s ({:+.1} %); rays {rf} vs {rt}; images identical {identical}; loadavg {}",
            flat.triangle_count(),
            st.two.blas.len(),
            100.0 * (mt / mf - 1.0),
            loadavg()
        );
    }
}

/// Micro-benchmark: the same rays through `Geo::trace` (flat) and `TwoLevel::trace` outside
/// the integrator (no inlining into `radiance`).
fn trace_bench(_args: &[String]) {
    let sc = scenes::cornell(320, 180);
    let flat = instances::prepare_frame(&sc, AccelMode::Flat).expect("flat");
    let two = instances::prepare_frame(&sc, AccelMode::TwoLevelUnique).expect("two");
    let mut r = Sm(3);
    let rays: Vec<(V3, V3)> = (0..2_000_000)
        .map(|_| {
            let o = v3(r.range(0.05, 1.95), r.range(0.05, 1.95), r.range(0.05, 1.95));
            let d = v3(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0)).norm();
            (o, d)
        })
        .collect();
    for rep in 0..3 {
        for (label, g) in [("flat", flat.geo()), ("two", two.geo())] {
            let t = Instant::now();
            let mut acc = 0u64;
            for &(o, d) in &rays {
                let hh = std::hint::black_box(g).trace(o, d, f32::MAX, false);
                acc = acc.wrapping_add(u64::from(hh.tri));
            }
            let dt = t.elapsed().as_secs_f64();
            println!(
                "trace-bench rep {rep} {label}: {:.2} Mrays/s single thread (checksum {acc})",
                rays.len() as f64 / dt / 1e6
            );
        }
    }
}

/// Merge every mesh of a frame into one mesh (per-triangle materials), as an instanced scene
/// with one identity instance: its BLAS has the flat BVH's split decisions.
fn merged(sc: &FrameScene) -> InstancedScene {
    let mut pos = vec![];
    let mut tris = vec![];
    let mut mat = vec![];
    for m in &sc.meshes {
        let o = pos.len() as u32;
        pos.extend(m.positions.iter().copied());
        for (k, t) in m.tris.iter().enumerate() {
            tris.push([t[0] + o, t[1] + o, t[2] + o]);
            mat.push(if m.tri_material.len() == m.tris.len() { m.tri_material[k] } else { m.tri_material[0] });
        }
    }
    InstancedScene {
        frame: 0,
        meshes: vec![MeshData {
            name: "merged".into(),
            positions: Arc::new(pos),
            tris: Arc::new(tris),
            normals: None,
            tri_material: Arc::new(mat),
        }],
        instances: vec![Instance { mesh: 0, transform: Affine::IDENTITY, object_id: 1, binding: NONE, visible: true }],
        bindings: vec![],
        materials: sc.materials.clone(),
        lights: sc.lights.clone(),
        world: sc.world,
        camera: sc.camera.clone(),
        notes: vec![],
    }
}

/// Claim 4, cause: traversal code (flat `Geo::trace` vs `TwoLevel::trace`) × node layout
/// (sequential `Bvh::build` vs parallel `Bvh::build_par`, same splits, different numbering),
/// on one merged mesh so both trees make identical split decisions. Single thread, same rays.
fn speed_cause(_args: &[String]) {
    let (w, h) = (320, 180);
    let big = {
        let mut b = scenes::Builder::new(scenes::camera(v3(0.0, -3.0, 1.2), v3(0.0, 0.0, 0.5), 35.0, w, h));
        let m = b.mat(scenes::mat("m", [0.7, 0.6, 0.5], 0.0, 0.5));
        b.add("ball", &scenes::sphere(v3(0.0, 0.0, 0.6), 0.6, 1000, 490, false), m, 1);
        b.scene
    };
    for (name, sc) in [("cornell", scenes::cornell(w, h)), ("character", scenes::character(w, h, 0.0)), ("sphere980k", big)] {
        let mi = merged(&sc);
        let flat_frame = mi.flatten();
        let flat = instances::prepare_frame(&flat_frame, AccelMode::Flat).expect("flat");
        let two = instances::prepare(&mi).expect("two");
        let st = two.instancing().expect("i");
        let blas = &st.two.blas[0];
        let fg = flat.geo();
        // flat code over the parallel-build layout
        let g_par = Geo { nodes: &blas.nodes, tris: &blas.tris, two: None };
        // two-level code over the sequential layout
        let mut tl_seq = st.two.clone();
        tl_seq.blas[0].nodes = fg.nodes.to_vec();
        tl_seq.blas[0].tris = fg.tris.to_vec();
        let g_two_seq = Geo { nodes: &[], tris: &[], two: Some(&tl_seq) };
        let g_two_par = two.geo();
        let same_multiset = {
            let mut a: Vec<_> = fg.nodes.iter().map(|n| (n.bmin.x.to_bits(), n.bmax.x.to_bits(), n.bmin.y.to_bits(), n.bmax.z.to_bits(), n.count)).collect();
            let mut b: Vec<_> = blas.nodes.iter().map(|n| (n.bmin.x.to_bits(), n.bmax.x.to_bits(), n.bmin.y.to_bits(), n.bmax.z.to_bits(), n.count)).collect();
            a.sort_unstable();
            b.sort_unstable();
            a == b
        };
        // rays: from the camera through random pixels, and random secondary rays from hit points
        let cam = forma_render::scene::camera::pack_camera(&sc.camera);
        let mut r = Sm(5);
        let mut rays = Vec::with_capacity(1_000_000);
        while rays.len() < 1_000_000 {
            let cr = forma_render::scene::camera::camera_ray(&cam, w, h, r.range(0.0, w as f32), r.range(0.0, h as f32));
            rays.push((cr.o, cr.d));
            let hh = fg.trace(cr.o, cr.d, cr.tmax, false);
            if hh.tri != NONE {
                let p = cr.o + cr.d * (hh.t * 0.9999);
                let d = v3(r.range(-1.0, 1.0), r.range(-1.0, 1.0), r.range(-1.0, 1.0)).norm();
                rays.push((p, d));
            }
        }
        let bench = |g: Geo| {
            let mut best = f64::MAX;
            let mut sum = 0u64;
            for _ in 0..3 {
                let t = Instant::now();
                let mut acc = 0u64;
                for &(o, d) in &rays {
                    let hh = std::hint::black_box(g).trace(o, d, f32::MAX, false);
                    acc = acc.wrapping_add(u64::from(hh.t.to_bits()));
                }
                best = best.min(t.elapsed().as_secs_f64());
                sum = acc;
            }
            (rays.len() as f64 / best / 1e6, sum)
        };
        let (a, ca) = bench(fg);
        let (b, cb) = bench(g_par);
        let (c, cc) = bench(g_two_seq);
        let (d, cd) = bench(g_two_par);
        println!(
            "speed-cause {name} ({} tris, same node multiset {same_multiset}): Mrays/s single thread — flat code: seq layout {a:.2}, par layout {b:.2}; two-level code: seq layout {c:.2}, par layout {d:.2}; t-checksums equal {}",
            fg.tris.len(),
            ca == cb && cb == cc && cc == cd
        );
    }
}

fn hash(o: &RenderOutput) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mut f = |x: u32| {
        h ^= u64::from(x);
        h = h.wrapping_mul(0x100_0000_01b3);
    };
    for p in &o.color {
        for c in p {
            f(c.to_bits());
        }
    }
    for &i in &o.object_id {
        f(i);
    }
    for d in &o.depth {
        f(d.to_bits());
    }
    h
}

fn determinism(_args: &[String]) {
    let (w, h) = (128, 80);
    let bolts = dense_common::bolts(w, h, 300, 5);
    let skew = dense_common::skewed(w, h, 7);
    let cases: Vec<(&str, Box<dyn Fn() -> Prepared + Send + Sync>)> = vec![
        ("cornell flat", Box::new(move || {
            instances::prepare_frame(&scenes::cornell(w, h), AccelMode::Flat).expect("p")
        })),
        ("bolts two-level", Box::new(move || instances::prepare(&bolts).expect("p"))),
        ("skewed two-level", Box::new(move || instances::prepare(&skew).expect("p"))),
        ("tree two-level", Box::new(move || {
            instances::prepare(&tree_scene(11, 300, w, h)).expect("p")
        })),
        ("character recovered", Box::new(move || {
            instances::prepare_frame(&scenes::character(w, h, 0.0), AccelMode::TwoLevel)
                .expect("p")
        })),
    ];
    for (name, mk) in &cases {
        let mut hs = vec![];
        for threads in [1usize, 2, 3, 4, 4] {
            let pool = rayon::ThreadPoolBuilder::new()
                .num_threads(threads)
                .build()
                .expect("pool");
            let o = pool.install(|| {
                let p = mk();
                cpu().render(&p, &settings(8, 4, 9)).expect("r")
            });
            hs.push((threads, hash(&o)));
        }
        let all = hs.iter().all(|x| x.1 == hs[0].1);
        println!("determinism {name}: {hs:x?} -> identical {all}");
    }
}

fn read_ids(p: &str) -> Vec<u8> {
    std::fs::read(p).unwrap_or_default()
}

/// Claim 3: compare the offset sheet of the base and the head revision.
fn offset_compare(args: &[String]) {
    let (bd, hd, png) = (&args[0], &args[1], &args[2]);
    let names = [
        "origin",
        "at_1e3m",
        "at_1e4m",
        "at_3e4m",
        "mm_scale_close",
        "mm_scale_cam_x100",
        "mm_scale_cam_x1000",
        "unit_cam_x100",
        "unit_cam_x1000",
        "km_scale",
        "tilted_origin",
        "tilted_at_1e3m",
        "tilted_at_1e4m",
        "origin_grazing",
        "at_1e3m_grazing",
        "at_1e4m_grazing",
    ];
    let load = |d: &str, n: &str| {
        forma_render::output::pfm::read_pfm(std::path::Path::new(&format!("{d}/{n}.pfm")))
            .expect("pfm")
    };
    let mut rows = vec![];
    for n in names {
        // Same framing, same perspective: a far camera (long lens) is compared with the unit-scale
        // scene seen from the same relative distance.
        let rn = if n.starts_with("tilted") {
            "tilted_origin"
        } else if n.ends_with("grazing") {
            "origin_grazing"
        } else if n.ends_with("x1000") {
            "unit_cam_x1000"
        } else if n.ends_with("x100") {
            "unit_cam_x100"
        } else {
            "origin"
        };
        // Reference: the base revision at the origin (fixed 0.1 mm offset is ~1e-4 of the scene
        // there and coordinates are near 1, so neither acne nor leaks are expected).
        let (w, h, reference) = load(bd, rn);
        let ref_ids = read_ids(&format!("{bd}/{rn}.ids"));
        // Lit floor level and shadow mask of the reference.
        let mut lit: Vec<f32> = reference
            .iter()
            .zip(&ref_ids)
            .filter(|(_, &i)| i == 1)
            .map(|(p, _)| p[1])
            .collect();
        let med = q(&mut lit, 0.75);
        let mut line = format!("{n:<20}");
        let mut imgs = vec![];
        for (tag, d) in [("base", bd), ("head", hd)] {
            let (_, _, im) = load(d, n);
            let ids = read_ids(&format!("{d}/{n}.ids"));
            let (mut lost, mut acne, mut nsh, mut nlit) = (0usize, 0usize, 0usize, 0usize);
            for k in 0..im.len() {
                if ref_ids.get(k) != Some(&1) || ids.get(k) != Some(&1) {
                    continue;
                }
                let rs = reference[k][1] < 0.3 * med;
                let ts = im[k][1] < 0.3 * med;
                if rs {
                    nsh += 1;
                    lost += usize::from(!ts);
                } else {
                    nlit += 1;
                    acne += usize::from(ts);
                }
            }
            line += &format!(
                " | {tag}: PSNR {:6.1} dB, shadow px lost {:5.1}%, lit px darkened (acne) {:5.1}%",
                psnr(&im, &reference),
                100.0 * lost as f64 / nsh.max(1) as f64,
                100.0 * acne as f64 / nlit.max(1) as f64
            );
            imgs.push(im);
        }
        println!("{line}");
        rows.push(montage(&[&reference, &imgs[0], &imgs[1]], w, h));
    }
    let (mw, mh, img) = vstack(&rows);
    save_png(png, mw, mh, &img, 0.0);
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let cmd = args.get(1).map(String::as_str).unwrap_or("");
    let rest = &args[2.min(args.len())..];
    match cmd {
        "trees" => trees(rest),
        "depth" => depth_cmd(rest),
        "debug-unique" => debug_unique(rest),
        "ties" => ties(rest),
        "mask" => mask_cmd(rest),
        "gpu-determinism" => gpu_determinism(rest),
        "cpu-gpu" => cpu_gpu(rest),
        "oracle64" => oracle64(rest),
        "nobolts" => nobolts(rest),
        "million" => million(rest),
        "speed" => speed(rest),
        "trace-bench" => trace_bench(rest),
        "speed-cause" => speed_cause(rest),
        "determinism" => determinism(rest),
        "offset-compare" => offset_compare(rest),
        "converge" => extra::converge(rest),
        "adv" => adv::adv(rest),
        "r3" => r3::r3(rest),
        "r3-occluder" => r3::r3_occluder(rest),
        "r3-origin" => r3::r3_origin(rest),
        "r3-wide" => r3::r3_wide(rest),
        "r3-acne" => r3::r3_acne(rest),
        "r3-travel" => r3::r3_travel(rest),
        "r3-t36-acne" => r3::r3_t36_acne(rest),
        "r3-bolts" => r3::r3_bolts(rest),
        "adv-coincident" => adv::adv_coincident(rest),
        "furnace" => extra::furnace(rest),
        "leaks" => extra::leaks(rest),
        "lod-hausdorff" => extra::lod_hausdorff(rest),
        "lod-move" => extra::lod_move(rest),
        "lod-converged" => extra::lod_converged(rest),
        "seed-control" => extra::seed_control(rest),
        _ => {
            eprintln!("unknown subcommand {cmd}");
            std::process::exit(2);
        }
    }
}

#[allow(dead_code)]
fn unused(_: RenderSettings, _: Light) {}
