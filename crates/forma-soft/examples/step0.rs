//! Step 0 of the soft2 brief: XPBD (small steps) against VBD on the same energies.
//!
//! A: accuracy per unit of work. A 0.6 m square sheet pinned at two adjacent corners falls and
//!    swings for 0.5 s (15 frames at 30 fps), no damping, no contact. Reference: each method run
//!    far past convergence (XPBD 2,000 substeps; VBD 200 substeps × 30 iterations); the two
//!    references are compared with each other first. Error = RMS vertex distance to the
//!    reference at t = 0.5 s; also the largest membrane strain (overstretch) seen.
//! B: cost on the 20,000-vertex sphere drape (no self-collision), ms per 1/30 s frame.
use forma_soft::coupling::NoRigid;
use forma_soft::material::Fabric;
use forma_soft::mesh::{ClothMesh, Frame};
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::real::V3;
use forma_soft::scenes;
use forma_soft::vbd::Vbd;
use forma_soft::{Params, SoftWorld};
use std::time::Instant;

const FRAMES: usize = 15;
const DT: f64 = 1.0 / 30.0;

fn sheet(fab: &Fabric, n: usize, tethers: bool) -> SceneBuilder {
    let mut f = fab.clone();
    f.bend_damping_ratio = 0.0;
    f.membrane_damping_ratio = 0.0;
    let mesh = ClothMesh::grid(0.6, 0.6, n, n, Frame::horizontal([0.0, 0.0, 1.0]));
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &mesh,
        &f,
        &ClothOptions {
            aero: false,
            ..Default::default()
        },
    );
    for i in mesh.select(|uv| uv[0] < 1e-9 && (uv[1] < 1e-9 || uv[1] > 0.6 - 1e-9)) {
        b.pin(i as usize);
    }
    if tethers {
        b.tethers(0, 1.0);
    }
    b
}

fn max_strain(m: &forma_soft::model::Model<f64>) -> f64 {
    let mut e: f64 = 0.0;
    for c in &m.membranes.items {
        let p = [
            m.x.get(c.v[0] as usize),
            m.x.get(c.v[1] as usize),
            m.x.get(c.v[2] as usize),
        ];
        for k in 0..2 {
            let f = p[0] * c.c[0][k] + p[1] * c.c[1][k] + p[2] * c.c[2][k];
            e = e.max(f.norm() - 1.0);
        }
    }
    e
}

fn run_xpbd(fab: &Fabric, n: usize, substeps: usize, tethers: bool) -> (Vec<V3<f64>>, f64, f64) {
    let b = sheet(fab, n, tethers);
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            substeps,
            air_density: 0.0,
            frozen_gradients: std::env::var("FROZEN").map(|v| v == "1").unwrap_or(true),
            ..Default::default()
        },
    );
    let t = Instant::now();
    let mut ms: f64 = 0.0;
    for _ in 0..FRAMES {
        w.step(DT, &mut NoRigid);
        ms = ms.max(max_strain(&w.model));
    }
    (
        w.model.positions(),
        t.elapsed().as_secs_f64() * 1e3 / FRAMES as f64,
        ms,
    )
}

fn run_vbd(fab: &Fabric, n: usize, substeps: usize, iters: usize) -> (Vec<V3<f64>>, f64, f64) {
    let b = sheet(fab, n, false);
    let mut m = b.build::<f64>();
    let mut v = Vbd::new(&m, [0.0, 0.0, -9.80665], substeps, iters);
    let t = Instant::now();
    let mut ms: f64 = 0.0;
    for _ in 0..FRAMES {
        v.step(&mut m, DT);
        ms = ms.max(max_strain(&m));
    }
    (
        m.positions(),
        t.elapsed().as_secs_f64() * 1e3 / FRAMES as f64,
        ms,
    )
}

fn rms(a: &[V3<f64>], b: &[V3<f64>]) -> f64 {
    (a.iter().zip(b).map(|(p, q)| (*p - *q).norm2()).sum::<f64>() / a.len() as f64).sqrt()
}

fn main() {
    if std::env::var("QUICK").is_ok() {
        for fab in [Fabric::cotton()] {
            for s in [5, 10, 20, 40] {
                let (_, ms, st) = run_xpbd(&fab, 31, s, false);
                println!(
                    "Q {} xpbd substeps={s} ms={ms:.2} max_strain={st:.3e}",
                    fab.name
                );
            }
        }
        return;
    }
    let pool = rayon::ThreadPoolBuilder::new().num_threads(1).build().ok();
    let n = 31;
    let part_a = || {
        for fab in [Fabric::cotton(), Fabric::denim(), Fabric::rubber_sheet()] {
            let (rx, _, rs) = run_xpbd(&fab, n, 2000, false);
            let (rv, _, rvs) = run_vbd(&fab, n, 200, 30);
            println!(
                "A {} refs: xpbd(2000) vs vbd(200x30) rms {:.3e} m; ref max strain {:.3e} / {:.3e}",
                fab.name,
                rms(&rx, &rv),
                rs,
                rvs
            );
            for tet in [false, true] {
                for s in [5, 10, 20, 40, 80, 160] {
                    let (x, ms, st) = run_xpbd(&fab, n, s, tet);
                    println!(
                        "A {} xpbd{} substeps={s:<3} ms/frame={ms:8.3} rms_err={:.3e} max_strain={st:.3e}",
                        fab.name,
                        if tet { "+tethers" } else { "" },
                        rms(&x, &rx)
                    );
                }
            }
            for (s, it) in [(1, 10), (1, 40), (2, 20), (5, 10), (5, 40), (10, 20)] {
                let (x, ms, st) = run_vbd(&fab, n, s, it);
                println!(
                    "A {} vbd  substeps={s:<3} iters={it:<3} ms/frame={ms:8.3} rms_err={:.3e} max_strain={st:.3e}",
                    fab.name,
                    rms(&x, &rv)
                );
            }
        }
    };
    match &pool {
        Some(p) => p.install(part_a),
        None => part_a(),
    }
    // B: cost at 20k vertices, 4 threads and 1 thread
    for threads in [4, 1] {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .ok();
        let part_b = || {
            let mut s = scenes::drape_sphere::<f64>(141, &Fabric::cotton(), false);
            let t = Instant::now();
            for _ in 0..30 {
                s.step();
            }
            println!(
                "B threads={threads} xpbd(20 substeps) 20k drape ms/frame={:.1} max_strain={:.3e}",
                t.elapsed().as_secs_f64() * 1e3 / 30.0,
                max_strain(&s.world.model)
            );
            for (sub, it) in [(2, 10), (5, 10)] {
                let s2 = scenes::drape_sphere::<f64>(141, &Fabric::cotton(), false);
                let mut m = s2.world.model;
                let mut v = Vbd::new(&m, [0.0, 0.0, -9.80665], sub, it);
                v.obstacles = s2.world.obstacles;
                let t = Instant::now();
                for _ in 0..30 {
                    v.step(&mut m, 1.0 / 30.0);
                }
                println!(
                    "B threads={threads} vbd({sub}x{it}, {} colours) 20k drape ms/frame={:.1} max_strain={:.3e}",
                    v.num_colors(),
                    t.elapsed().as_secs_f64() * 1e3 / 30.0,
                    max_strain(&m)
                );
            }
        };
        match &pool {
            Some(p) => p.install(part_b),
            None => part_b(),
        }
    }
}
