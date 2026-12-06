//! Box on held cloth for 60 s with the joint rigid–cloth solve, at a given box : cloth mass ratio.
//! Reports the largest one-frame rise of the total energy (cloth kinetic + gravity + elastic,
//! box kinetic + gravity), with and without the contact potential stored in the barrier layer,
//! the per-term change over the worst frame, the final speeds and wall time.
//!   cargo run --release -p forma-soft --example mass_ratio -- 100 60
use forma_soft::material::Fabric;
use forma_soft::newton::{MembraneHessian, NewtonOptions};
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
        hessian: match std::env::var("HESSIAN").as_deref() {
            Ok("exact") => MembraneHessian::Exact,
            Ok("kinetic") => MembraneHessian::Kinetic,
            _ => MembraneHessian::GaussNewton,
        },
        self_contact: std::env::var("SELF_OUT").is_err(),
        ..Default::default()
    });
    s.world.params.substeps = 4;
    s.world.params.broad_every = 1;
    s.world.params.joint_rigid = true;
    let g = s.world.params.gravity;
    // terms: cloth kinetic, cloth gravity, cloth elastic, box kinetic, box gravity, contact
    let terms = |s: &scenes::Scene<f64>| {
        let e = s.world.energy();
        let b = &s.rigid.bodies[0];
        let pe = -b.mass * (g[0] * b.pose.p.x + g[1] * b.pose.p.y + g[2] * b.pose.p.z);
        [
            e.kinetic,
            e.gravity,
            e.elastic,
            b.kinetic_energy(),
            pe,
            s.world.newton.stats.contact_energy,
        ]
    };
    let energy = |t: &[f64; 6]| t[..5].iter().sum::<f64>();
    let names = [
        "cloth kinetic",
        "cloth gravity",
        "cloth elastic",
        "box kinetic",
        "box gravity",
        "contact potential",
    ];
    println!("cloth mass {cloth_mass:.4} kg, box mass {mb:.4} kg (ratio {ratio})");
    let t0 = Instant::now();
    let mut prev_t = terms(&s);
    let mut prev = energy(&prev_t);
    let mut worst_rise: f64 = 0.0;
    let mut worst_t = 0.0;
    let mut worst_terms = [0.0; 6];
    let mut worst_c: f64 = 0.0;
    let mut worst_c_t = 0.0;
    let frames = (secs / s.dt).round() as usize;
    for f in 0..frames {
        s.step();
        let t = terms(&s);
        let e = energy(&t);
        if e - prev > worst_rise {
            worst_rise = e - prev;
            worst_t = (f + 1) as f64 * s.dt;
            for k in 0..6 {
                worst_terms[k] = t[k] - prev_t[k];
            }
        }
        let rise_c = (e + t[5]) - (prev + prev_t[5]);
        if rise_c > worst_c {
            worst_c = rise_c;
            worst_c_t = (f + 1) as f64 * s.dt;
        }
        prev = e;
        prev_t = t;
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
    let parts: Vec<String> = names
        .iter()
        .zip(worst_terms.iter())
        .map(|(n, v)| format!("{n} {v:+.3e}"))
        .collect();
    println!("worst frame per-term change (J): {}", parts.join(", "));
    println!(
        "with the contact potential counted: largest one-frame rise {worst_c:.3e} J at t = {worst_c_t:.2} s"
    );
    println!(
        "ratio {ratio}: largest one-frame energy rise {worst_rise:.3e} J at t = {worst_t:.2} s; final box z {:.4} speed {:.2e}; cloth vmax {:.2e}; wall {:.0} s",
        b.pose.p.z,
        b.pose.v.norm(),
        s.world.max_speed(),
        t0.elapsed().as_secs_f64()
    );
}
