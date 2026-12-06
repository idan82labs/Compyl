//! Box on held cloth for 60 s with the joint rigid–cloth solve, at a given box : cloth mass ratio.
//! Reports the largest one-frame rise of the total energy (cloth kinetic + gravity + elastic,
//! box kinetic + gravity), the final speeds and wall time.
//!   cargo run --release -p forma-soft --example mass_ratio -- 100 60
use forma_soft::material::Fabric;
use forma_soft::newton::NewtonOptions;
use forma_soft::scenes;
use forma_soft::world::Solver;
use std::time::Instant;

fn main() {
    let ratio: f64 = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(1.0);
    let secs: f64 = std::env::args()
        .nth(2)
        .and_then(|s| s.parse().ok())
        .unwrap_or(60.0);
    let cotton = Fabric::cotton();
    let mut s = scenes::box_on_held_cloth::<f64>(41, &cotton);
    let cloth_mass: f64 = s.world.model.mass.iter().sum();
    let mb = ratio * cloth_mass;
    {
        let b = &mut s.rigid.bodies[0];
        let k = mb / b.mass;
        b.inertia = b.inertia * k;
        b.mass = mb;
    }
    s.world.params.solver = Solver::Newton(NewtonOptions {
        tol: 1e-5,
        ..Default::default()
    });
    s.world.params.substeps = 4;
    s.world.params.broad_every = 1;
    s.world.params.joint_rigid = true;
    let g = s.world.params.gravity;
    let energy = |s: &scenes::Scene<f64>| {
        let e = s.world.energy();
        let b = &s.rigid.bodies[0];
        let pe = -b.mass * (g[0] * b.pose.p.x + g[1] * b.pose.p.y + g[2] * b.pose.p.z);
        e.total() + b.kinetic_energy() + pe
    };
    println!("cloth mass {cloth_mass:.4} kg, box mass {mb:.4} kg (ratio {ratio})");
    let t0 = Instant::now();
    let mut prev = energy(&s);
    let mut worst_rise: f64 = 0.0;
    let mut worst_t = 0.0;
    let frames = (secs / s.dt).round() as usize;
    for f in 0..frames {
        s.step();
        let e = energy(&s);
        if e - prev > worst_rise {
            worst_rise = e - prev;
            worst_t = (f + 1) as f64 * s.dt;
        }
        prev = e;
        if f % 150 == 149 {
            let b = &s.rigid.bodies[0];
            println!(
                "t={:.1} s energy {e:.6e} J, box z {:.4} vz {:.2e}, cloth vmax {:.2e}, wall {:.0} s",
                (f + 1) as f64 * s.dt,
                b.pose.p.z,
                b.pose.v.z,
                s.world.max_speed(),
                t0.elapsed().as_secs_f64()
            );
        }
    }
    let b = &s.rigid.bodies[0];
    println!(
        "ratio {ratio}: largest one-frame energy rise {worst_rise:.3e} J at t = {worst_t:.2} s; final box z {:.4} speed {:.2e}; cloth vmax {:.2e}; wall {:.0} s",
        b.pose.p.z,
        b.pose.v.norm(),
        s.world.max_speed(),
        t0.elapsed().as_secs_f64()
    );
}
