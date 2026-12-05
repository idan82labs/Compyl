//! CPU path-tracer spike driver.
//!   pt_cpu export <dir>
//!   pt_cpu render <cornell|character> <w> <h> <spp> <seed> <out_stem> [denoise]
//!   pt_cpu bvhbench
use render_spike::{bvh::Bvh, denoise, io, render, scene, scenes};
use std::time::Instant;

fn get_scene(name: &str) -> scene::Scene {
    match name {
        "cornell" => scenes::cornell(),
        "character" => scenes::character(4).0,
        _ => panic!("unknown scene"),
    }
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    match a.get(1).map(|s| s.as_str()) {
        Some("export") => {
            for n in ["cornell", "character"] {
                let s = get_scene(n);
                scenes::export(&s, &format!("{}/{}", a[2], n));
                println!("{n}: {} verts {} tris", s.verts.len(), s.tris.len());
            }
        }
        Some("render") => {
            let s = get_scene(&a[2]);
            let (w, h, spp, seed): (u32, u32, u32, u32) = (a[3].parse().unwrap(), a[4].parse().unwrap(), a[5].parse().unwrap(), a[6].parse().unwrap());
            let stem = &a[7];
            let t0 = Instant::now();
            let acc = scene::build_accel(&s);
            let t_build = t0.elapsed().as_secs_f64();
            let md: u32 = std::env::var("MAXDEPTH").ok().and_then(|v| v.parse().ok()).unwrap_or(16);
            let st = render::Settings { w, h, spp, seed, max_depth: md };
            let t1 = Instant::now();
            let img = render::render(&s, &acc, &st);
            let t_render = t1.elapsed().as_secs_f64();
            io::write_pfm(&format!("{stem}.pfm"), w, h, &img.color);
            io::write_png(&format!("{stem}.png"), w, h, &img.color, 1.0);
            let mut t_dn = 0.0;
            if a.get(8).map(|x| x == "denoise").unwrap_or(false) {
                let t2 = Instant::now();
                let dn = denoise::atrous(&img, 5);
                t_dn = t2.elapsed().as_secs_f64();
                io::write_pfm(&format!("{stem}_atrous.pfm"), w, h, &dn);
                io::write_png(&format!("{stem}_atrous.png"), w, h, &dn, 1.0);
                io::write_pfm(&format!("{stem}_albedo.pfm"), w, h, &img.albedo);
                let nrm: Vec<_> = img.normal.clone();
                io::write_pfm(&format!("{stem}_normal.pfm"), w, h, &nrm);
                let nvis: Vec<_> = img.normal.iter().map(|n| (*n + render_spike::v3::V3::ONE) * 0.5).collect();
                io::write_png(&format!("{stem}_normal.png"), w, h, &nvis, 1.0);
                io::write_png(&format!("{stem}_albedo.png"), w, h, &img.albedo, 1.0);
                let dmax = img.depth.iter().cloned().filter(|d| *d < 1e3).fold(0.0f32, f32::max);
                let dvis: Vec<_> = img.depth.iter().map(|d| render_spike::v3::V3::splat(1.0 - (d / dmax).min(1.0))).collect();
                io::write_png(&format!("{stem}_depth.png"), w, h, &dvis, 1.0);
            }
            println!(
                "{{\"scene\":\"{}\",\"w\":{w},\"h\":{h},\"spp\":{spp},\"seed\":{seed},\"tris\":{},\"bvh_build_s\":{:.4},\"render_s\":{:.3},\"rays\":{},\"mrays_per_s\":{:.2},\"denoise_s\":{:.3},\"peak_rss_mb\":{:.1},\"threads\":{}}}",
                a[2], s.tris.len(), t_build, t_render, img.rays, img.rays as f64 / t_render / 1e6, t_dn, io::peak_rss_mb(), rayon::current_num_threads()
            );
        }
        Some("bvhbench") => {
            let (mut s, info) = scenes::character(4);
            let rest = s.verts.clone();
            let (b, c) = s.tri_bounds();
            let mut tb = vec![];
            let mut bvh = Bvh::build(&b, &c);
            for _ in 0..3 {
                let t = Instant::now();
                bvh = Bvh::build(&b, &c);
                tb.push(t.elapsed().as_secs_f64());
            }
            let sah0 = bvh.sah_cost();
            println!("tris={} nodes={} build_s(min of 3)={:.4} sah={:.2}", s.tris.len(), bvh.nodes.len(), tb.iter().cloned().fold(9.0, f64::min), sah0);
            // 24-frame arm swing: refit vs rebuild
            let (mut tr, mut tbuild, mut tbounds) = (0.0, 0.0, 0.0);
            let mut sah_refit = 0.0;
            let mut sah_rebuild = 0.0;
            for f in 0..24 {
                let ang = -1.2 * (f as f32 / 23.0);
                scenes::pose_arm(&mut s, &rest, &info, ang);
                let t = Instant::now();
                let (b2, c2) = s.tri_bounds();
                tbounds += t.elapsed().as_secs_f64();
                let t = Instant::now();
                bvh.refit(&b2);
                tr += t.elapsed().as_secs_f64();
                let t = Instant::now();
                let nb = Bvh::build(&b2, &c2);
                tbuild += t.elapsed().as_secs_f64();
                sah_refit = bvh.sah_cost();
                sah_rebuild = nb.sah_cost();
            }
            println!(
                "per-frame (24 frames, arm swing 0..69 deg): tri_bounds_ms={:.2} refit_ms={:.2} rebuild_ms={:.2} sah_after_refit={:.2} sah_rebuild={:.2}",
                tbounds / 24.0 * 1e3, tr / 24.0 * 1e3, tbuild / 24.0 * 1e3, sah_refit, sah_rebuild
            );
            // rays/s with the refit tree vs rebuilt tree on the final pose (64 spp at 320x180)
            let st = render::Settings { w: 320, h: 180, spp: 16, seed: 1, max_depth: 16 };
            let mut acc = scene::build_accel(&s);
            let t = Instant::now();
            let im = render::render(&s, &acc, &st);
            let r_rebuild = im.rays as f64 / t.elapsed().as_secs_f64() / 1e6;
            acc.bvh = bvh;
            scene::pack(&s, &mut acc);
            let t = Instant::now();
            let im = render::render(&s, &acc, &st);
            let r_refit = im.rays as f64 / t.elapsed().as_secs_f64() / 1e6;
            println!("mrays/s final pose: rebuilt_tree={:.2} refit_tree={:.2}  peak_rss_mb={:.1}", r_rebuild, r_refit, io::peak_rss_mb());
        }
        _ => eprintln!("usage: see source"),
    }
}
