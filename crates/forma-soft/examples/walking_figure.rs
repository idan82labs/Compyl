//! A walking figure in a skirt and a loose shirt (slice 2, item 5), on the global solve.
//!   cargo run --release -p forma-soft --example walking_figure -- [frames] [--obj dir]
//! The figure walks for 3 s (legs ±0.35 rad at 1 Hz) and then stands still. Every frame: cloth
//! self-intersections (all layers) and cloth vertices more than 1 mm inside the body.
use forma_soft::coupling::NoRigid;
use forma_soft::garment::{tube_garment, BodyAttach, SkinnedBody, WalkingFigure};
use forma_soft::material::Fabric;
use forma_soft::metrics;
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::newton::NewtonOptions;
use forma_soft::world::{SleepParams, Solver};
use forma_soft::{Params, SoftWorld, V3};
use std::time::Instant;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let frames: usize = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(240);
    let obj_dir = args
        .iter()
        .position(|a| a == "--obj")
        .and_then(|i| args.get(i + 1).cloned());
    let dt = 1.0 / 30.0;
    let fig = WalkingFigure::new(0.35, 1.0, 3.0);
    let pos0 = fig.positions(0.0);
    let skirt = tube_garment(0.175, 0.95, 0.32, 0.55, 48, 16);
    let shirt = tube_garment(0.19, 1.38, 0.24, 0.85, 48, 20);
    let mut b = SceneBuilder::new();
    let s0 = b.add_cloth(
        &skirt,
        &Fabric::cotton(),
        &ClothOptions {
            name: "skirt".into(),
            long_range: None,
            ..Default::default()
        },
    );
    let s1 = b.add_cloth(
        &shirt,
        &Fabric::wool(),
        &ClothOptions {
            name: "shirt".into(),
            long_range: None,
            ..Default::default()
        },
    );
    // attach the top ring of each garment to the nearest body vertex
    let nearest = |p: [f64; 3]| {
        let mut best = (f64::MAX, 0usize);
        for (k, q) in pos0.iter().enumerate() {
            let d = (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2);
            if d < best.0 {
                best = (d, k);
            }
        }
        best.1
    };
    let mut attach = Vec::new();
    for (base, mesh) in [(s0, &skirt), (s1, &shirt)] {
        for i in 0..48 {
            let p = mesh.pos[i];
            let k = nearest(p);
            let q = pos0[k];
            b.pin(base + i);
            attach.push(BodyAttach {
                particle: (base + i) as u32,
                body: 0,
                vertex: k as u32,
                offset: [p[0] - q[0], p[1] - q[1], p[2] - q[2]],
            });
        }
    }
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            substeps: 4,
            broad_every: 1,
            self_collision: true,
            air_density: 0.0,
            sleep: Some(SleepParams::default()),
            solver: Solver::Newton(NewtonOptions {
                tol: 1e-5,
                ..Default::default()
            }),
            ..Default::default()
        },
    );
    w.skinned.push(SkinnedBody::new(
        "body",
        fig.tris.clone(),
        pos0.clone(),
        0.4,
    ));
    w.body_attach = attach;
    println!(
        "vertices {} (skirt {}, shirt {}), body triangles {}",
        w.model.n(),
        skirt.pos.len(),
        shirt.pos.len(),
        fig.tris.len()
    );
    let t0 = Instant::now();
    let (mut worst_x, mut worst_pen, mut worst_depth) = (0usize, 0usize, 0.0f64);
    for f in 0..frames {
        let t1 = (f + 1) as f64 * dt;
        w.skinned[0].set_frame(&fig.positions(t1), dt);
        let tf = Instant::now();
        w.step(dt, &mut NoRigid);
        let ms = 1e3 * tf.elapsed().as_secs_f64();
        let pos = w.model.positions();
        let x = metrics::self_intersections(&pos, &w.model.tris, &w.model.edges);
        let mut pen = 0;
        let mut depth: f64 = 0.0;
        for p in &pos {
            let d = w.skinned[0].signed_distance(*p);
            if d < -1e-3 {
                pen += 1;
            }
            depth = depth.max(-d);
        }
        worst_x = worst_x.max(x);
        worst_pen = worst_pen.max(pen);
        worst_depth = worst_depth.max(depth);
        if f % 15 == 14 || f + 1 == frames {
            println!(
                "t={t1:.2} s {ms:.0} ms/frame: crossings {x}, body penetrations > 1 mm {pen} (deepest {:.2} mm), cloth vmax {:.2e} m/s, asleep {}/{}, frozen {}",
                1e3 * depth,
                w.max_speed(),
                w.is_asleep(0),
                w.is_asleep(1),
                w.frozen_particles
            );
        }
        if let Some(dir) = &obj_dir {
            std::fs::create_dir_all(dir).expect("obj dir");
            let mut s = String::new();
            for p in &pos {
                s += &format!("v {:.6} {:.6} {:.6}\n", p.x, p.y, p.z);
            }
            for t in &w.model.tris {
                s += &format!("f {} {} {}\n", t[0] + 1, t[1] + 1, t[2] + 1);
            }
            let bp = fig.positions(t1);
            let off = pos.len();
            for p in &bp {
                s += &format!("v {:.6} {:.6} {:.6}\n", p[0], p[1], p[2]);
            }
            s += "o body\n";
            for t in &fig.tris {
                s += &format!(
                    "f {} {} {}\n",
                    t[0] as usize + off + 1,
                    t[1] as usize + off + 1,
                    t[2] as usize + off + 1
                );
            }
            std::fs::write(format!("{dir}/f{f:04}.obj"), s).expect("write obj");
        }
    }
    let _ = V3::<f64>::zero();
    println!(
        "summary: worst crossings {worst_x}, worst body penetrations > 1 mm {worst_pen}, deepest {:.2} mm, final vmax {:.2e} m/s, asleep {}/{}, wall {:.0} s",
        1e3 * worst_depth,
        w.max_speed(),
        w.is_asleep(0),
        w.is_asleep(1),
        t0.elapsed().as_secs_f64()
    );
}
