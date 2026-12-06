//! The rest gates on the global solve: speed at the stated time, the next 10 s, and wake on
//! touch, plus wall time.  cargo run --release -p forma-soft --example rest_newton -- drape_box
use forma_soft::material::Fabric;
use forma_soft::newton::NewtonOptions;
use forma_soft::scenes::{self, Scene};
use forma_soft::world::Solver;
use forma_soft::V3;
use std::time::Instant;

fn speed(s: &Scene<f64>) -> f64 {
    let b = s
        .rigid
        .bodies
        .iter()
        .filter(|b| !b.kinematic)
        .map(|b| b.pose.v.norm())
        .fold(0.0, f64::max);
    s.world.max_speed().max(b)
}

fn main() {
    let which = std::env::args().nth(1).unwrap_or("drape_box".into());
    let substeps: usize = std::env::args()
        .nth(2)
        .and_then(|s| s.parse().ok())
        .unwrap_or(4);
    let cotton = Fabric::cotton();
    let (mut s, stated) = match which.as_str() {
        "drape_box" => (scenes::drape_box::<f64>(49, &cotton, true), 6.0),
        "tablecloth" => (scenes::tablecloth::<f64>(73, &cotton, true), 4.0),
        _ => (scenes::box_on_held_cloth::<f64>(41, &cotton), 3.0),
    };
    s.world.params.solver = Solver::Newton(NewtonOptions {
        tol: 1e-5,
        ..Default::default()
    });
    s.world.params.substeps = substeps;
    s.world.params.broad_every = 1;
    s.world.params.joint_rigid = std::env::var("JOINT").is_ok();
    let t0 = Instant::now();
    let frames = (stated / s.dt).round() as usize;
    for f in 0..frames {
        s.step();
        if f % 15 == 14 {
            if let Some(b) = s.rigid.bodies.first() {
                println!(
                    "  body z {:.4} vz {:.4}, cloth vmax {:.3e}, joint solves {}",
                    b.pose.p.z,
                    b.pose.v.z,
                    s.world.max_speed(),
                    s.world.newton.stats.solves
                );
            }
            println!(
                "t={:.2} s speed {:.3e} m/s wall {:.1} s newton {} unconverged {} frozen {}",
                (f + 1) as f64 * s.dt,
                speed(&s),
                t0.elapsed().as_secs_f64(),
                s.world.newton.stats.newton_iters,
                s.world.newton.stats.unconverged,
                s.world.frozen_particles
            );
        }
    }
    let at = speed(&s);
    let mut worst: f64 = 0.0;
    for f in 0..(10.0 / s.dt).round() as usize {
        s.step();
        worst = worst.max(speed(&s));
        if f % 15 == 14 {
            let bz = s.rigid.bodies.first().map(|b| (b.pose.p.z, b.pose.v.z));
            println!(
                "hold t={:.2} s speed {:.3e} body {:?} cloth asleep {} newton {} unconverged {}",
                stated + (f + 1) as f64 * s.dt,
                speed(&s),
                bz,
                s.world.is_asleep(0),
                s.world.newton.stats.newton_iters,
                s.world.newton.stats.unconverged
            );
        }
    }
    let mid = s.world.model.n() / 2;
    s.world.poke(mid, V3::new(0.0, 0.0, 0.5));
    s.step();
    let woke = !s.world.is_asleep(s.world.model.object_of[mid] as usize) && speed(&s) > 1e-3;
    println!(
        "{which}: speed at {stated} s {at:.3e} m/s, max over next 10 s {worst:.3e} m/s, woke {woke}, wall {:.1} s",
        t0.elapsed().as_secs_f64()
    );
}
