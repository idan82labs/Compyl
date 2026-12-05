//! Compare our binned-SAH BVH2 with obvhs 0.4 (PLOC BVH2 and CWBVH) on the character scene:
//! build time and CPU closest-hit throughput on identical ray sets.
use glam34::Vec3A;
use obvhs::{ray::{Ray, RayHit}, triangle::Triangle, BvhBuildParams};
use rayon::prelude::*;
use render_spike::{rng::Rng, scene, scenes, v3::v3};
use std::time::{Duration, Instant};

fn main() {
    let (s, _) = scenes::character(4);
    let acc = scene::build_accel(&s);
    // ray set: camera rays at 1280x720 + 1M cosine-ish random rays from points on the floor/table
    let (w, h) = (1280u32, 720u32);
    let pl = s.camera.plane(w, h);
    let mut rays = vec![];
    for y in 0..h {
        for x in 0..w {
            rays.push((s.camera.pos, s.camera.ray_dir(x as f32 + 0.5, y as f32 + 0.5, w, h, pl)));
        }
    }
    let n_primary = rays.len();
    let mut rng = Rng::new(1, 2, 3);
    for _ in 0..1_000_000 {
        let o = v3(rng.f() * 4.0 - 1.5, rng.f() * 4.0 - 1.5, 0.01 + rng.f() * 1.6);
        let z = rng.f();
        let r = (1.0 - z * z).sqrt();
        let ph = 6.2831853 * rng.f();
        rays.push((o, v3(r * ph.cos(), r * ph.sin(), if rng.f() < 0.5 { z } else { -z })));
    }
    let to_a = |p: render_spike::v3::V3| Vec3A::new(p.x, p.y, p.z);
    let tris: Vec<Triangle> = s.tris.iter().map(|t| Triangle { v0: to_a(s.verts[t[0] as usize]), v1: to_a(s.verts[t[1] as usize]), v2: to_a(s.verts[t[2] as usize]) }).collect();

    // ours
    let t = Instant::now();
    let (b, c) = s.tri_bounds();
    let ours = render_spike::bvh::Bvh::build(&b, &c);
    let ours_build = t.elapsed().as_secs_f64();
    let t = Instant::now();
    let hits_ours: Vec<f32> = rays.par_iter().map(|(o, d)| acc.trace(*o, *d, f32::MAX, false).map(|h| h.t).unwrap_or(f32::MAX)).collect();
    let ours_trace = t.elapsed().as_secs_f64();
    println!("ours binned-SAH BVH2 (1 thread build): build {:.1} ms, nodes {}, SAH {:.1}; trace {} rays in {:.3} s = {:.1} Mrays/s (4 threads)", ours_build * 1e3, ours.nodes.len(), ours.sah_cost(), rays.len(), ours_trace, rays.len() as f64 / ours_trace / 1e6);

    for (name, params) in [("fastest_build", BvhBuildParams::fastest_build()), ("fast_build", BvhBuildParams::fast_build()), ("medium_build", BvhBuildParams::medium_build())] {
        let mut core = Duration::ZERO;
        let t = Instant::now();
        let bvh2 = obvhs::bvh2::builder::build_bvh2_from_tris(&tris, params.clone(), &mut core);
        let tb = t.elapsed().as_secs_f64();
        let reordered: Vec<Triangle> = bvh2.primitive_indices.iter().map(|&i| tris[i as usize]).collect();
        let t = Instant::now();
        let hits: Vec<f32> = rays
            .par_iter()
            .map(|(o, d)| {
                let ray = Ray::new(to_a(*o), to_a(*d), 1e-4, f32::INFINITY);
                let mut hit = RayHit::none();
                if bvh2.ray_traverse(ray, &mut hit, |r, id| reordered[id].intersect(r)) { hit.t } else { f32::MAX }
            })
            .collect();
        let tt = t.elapsed().as_secs_f64();
        let mism = hits.iter().zip(&hits_ours).filter(|(a, b)| (**a - **b).abs() > 1e-3 * b.abs().min(1e3)).count();
        println!("obvhs BVH2 {name}: build {:.1} ms (parallel); trace {:.1} Mrays/s; hit-t mismatches vs ours: {}", tb * 1e3, rays.len() as f64 / tt / 1e6, mism);
        let mut core = Duration::ZERO;
        let t = Instant::now();
        let cw = obvhs::cwbvh::builder::build_cwbvh_from_tris(&tris, params, &mut core);
        let tb = t.elapsed().as_secs_f64();
        let reordered: Vec<Triangle> = cw.primitive_indices.iter().map(|&i| tris[i as usize]).collect();
        let t = Instant::now();
        let hits: Vec<f32> = rays
            .par_iter()
            .map(|(o, d)| {
                let ray = Ray::new(to_a(*o), to_a(*d), 1e-4, f32::INFINITY);
                let mut hit = RayHit::none();
                if cw.ray_traverse(ray, &mut hit, |r, id| reordered[id].intersect(r)) { hit.t } else { f32::MAX }
            })
            .collect();
        let tt = t.elapsed().as_secs_f64();
        let mism = hits.iter().zip(&hits_ours).filter(|(a, b)| (**a - **b).abs() > 1e-3 * b.abs().min(1e3)).count();
        println!("obvhs CWBVH {name}: build {:.1} ms (parallel), {} nodes x 80 B = {:.1} MB; trace {:.1} Mrays/s; mismatches {}", tb * 1e3, cw.nodes.len(), cw.nodes.len() as f64 * 80.0 / 1e6, rays.len() as f64 / tt / 1e6, mism);
    }
    println!("(primary rays: {n_primary}, random rays: {})", rays.len() - n_primary);
}
