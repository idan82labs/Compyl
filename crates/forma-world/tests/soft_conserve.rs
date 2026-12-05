//! Conservation in free fall: no bodies, no air, seeded random internal velocities.
//!
//! Tolerances, fixed before the first run:
//! * mass: Σ particle masses = ρ·area (cloth), ρ_L·length (rope) or ρ·mesh volume (soft prop),
//!   relative 1e-12;
//! * momentum: |p(t) − p(0) − M·g·t| ≤ 1e-9·M·|g|·t (internal impulses cancel; round-off only);
//! * energy (kinetic + gravitational, no elastic term): never above its start value by more
//!   than 1e-4·(KE₀ + M·|g|·1 m), at any step.

mod sim_common;
mod soft_common;

use forma_world::math::V3;
use forma_world::rng::Rng;
use forma_world::sim::soft::SoftSim;
use forma_world::world::soft::{
    ClothShape, ClothSpec, Fidelity, RopeSpec, SoftPropSpec, SoftScene,
};
use forma_world::world::soft_materials;
use sim_common::{g_earth, world, G};
use soft_common::opts;

fn kick(sim: &mut SoftSim, k: usize, seed: u64, bulk: V3, spread: f64) {
    let mut rng = Rng::new(seed);
    let h = sim.objects()[k].handle;
    let sb = &mut sim.engine_mut().physics_mut().soft_bodies[h];
    for i in 0..sb.num_particles() {
        let v = bulk
            + V3::new(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            ) * spread;
        sb.set_particle_velocity(i, v);
    }
}

/// Runs `t_end` seconds; returns (worst momentum error / (M g t), worst energy rise / scale).
fn audit(sim: &mut SoftSim, k: usize, t_end: f64) -> (f64, f64) {
    let m = sim.objects()[k].mass;
    let g = sim.engine().rules().gravity;
    let p0 = sim.momentum(k);
    let e0 = sim.energy(k);
    let ke0: f64 = {
        let v = sim.velocities(k);
        sim.objects()[k]
            .masses
            .iter()
            .zip(&v)
            .map(|(mi, vi)| 0.5 * mi * vi.length_squared())
            .sum()
    };
    let scale = ke0 + m * G;
    let t0 = sim.time();
    let (mut dp, mut de) = (0.0f64, f64::MIN);
    while sim.time() < t0 + t_end {
        sim.step();
        let t = sim.time() - t0;
        let err = (sim.momentum(k) - p0 - g * (m * t)).length() / (m * G * t);
        dp = dp.max(err);
        de = de.max((sim.energy(k) - e0) / scale);
    }
    (dp, de)
}

#[test]
fn cloth_free_fall_conserves_mass_and_momentum() {
    let w = world(g_earth(), vec![]);
    let (a, b) = (0.5, 0.4);
    let corner = V3::new(0.0, 0.0, 10.0);
    let u = V3::new(a, 0.0, 0.1);
    let v = V3::new(0.0, b, 0.0);
    let area = u.cross(v).length();
    let mut scene = SoftScene::new();
    scene
        .add_cloth(ClothSpec::new(
            "sheet",
            ClothShape::Rect { corner, u, v },
            "cotton",
        ))
        .expect("cloth");
    let mut o = opts(&w, Fidelity::Proof, 1.0);
    o.sim.profile.can_sleep = false;
    let mut sim = SoftSim::new(&w, &scene, &o).expect("sim");
    let rho = soft_materials::find("cotton", None)
        .expect("mat")
        .density
        .value;
    let m = sim.objects()[0].mass;
    assert!(
        (m / (rho * area) - 1.0).abs() < 1e-12,
        "{m} vs {}",
        rho * area
    );
    kick(&mut sim, 0, 11, V3::new(0.3, -0.2, 1.0), 0.5);
    let (dp, de) = audit(&mut sim, 0, 1.0);
    eprintln!("cloth: mass {m:.6} kg, momentum error {dp:.2e}, energy rise {de:.2e}");
    assert!(dp <= 1e-9, "momentum {dp}");
    assert!(de <= 1e-4, "energy {de}");
}

#[test]
fn rope_free_fall_conserves_mass_and_momentum() {
    let w = world(g_earth(), vec![]);
    let pts: Vec<V3> = (0..=8)
        .map(|i| V3::new(0.1 * i as f64, 0.05 * ((i as f64) * 0.9).sin(), 10.0))
        .collect();
    let mut scene = SoftScene::new();
    scene
        .add_rope(RopeSpec::new("cord", pts, "hemp_rope"))
        .expect("rope");
    let len = scene.get("cord").map(|o| match o {
        forma_world::world::soft::SoftObject::Rope(r) => r.length(),
        _ => 0.0,
    });
    let len = len.expect("rope");
    let mut o = opts(&w, Fidelity::Preview, 1.0);
    o.sim.profile.can_sleep = false;
    let mut sim = SoftSim::new(&w, &scene, &o).expect("sim");
    let rho = soft_materials::find("hemp_rope", None)
        .expect("mat")
        .density
        .value;
    let m = sim.objects()[0].mass;
    assert!(
        (m / (rho * len) - 1.0).abs() < 1e-12,
        "{m} vs {}",
        rho * len
    );
    kick(&mut sim, 0, 12, V3::new(-0.5, 0.1, 2.0), 1.0);
    let (dp, de) = audit(&mut sim, 0, 1.0);
    eprintln!("rope: mass {m:.6} kg, momentum error {dp:.2e}, energy rise {de:.2e}");
    assert!(dp <= 1e-9, "momentum {dp}");
    assert!(de <= 1e-4, "energy {de}");
}

#[test]
fn soft_prop_free_fall_conserves_mass_and_momentum() {
    let w = world(g_earth(), vec![]);
    // A 20 cm foam cube (outward winding).
    let s = 0.1;
    let verts: Vec<V3> = (0..8)
        .map(|c| {
            V3::new(
                if c & 1 == 0 { -s } else { s },
                if c & 2 == 0 { -s } else { s },
                10.0 + if c & 4 == 0 { -s } else { s },
            )
        })
        .collect();
    let tris = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    let mut scene = SoftScene::new();
    scene
        .add_soft_prop(SoftPropSpec::new("cube", verts, tris, "foam"))
        .expect("prop");
    let mut o = opts(&w, Fidelity::Proof, 1.0);
    o.sim.profile.can_sleep = false;
    let mut sim = SoftSim::new(&w, &scene, &o).expect("sim");
    let rho = soft_materials::find("foam", None)
        .expect("mat")
        .density
        .value;
    let m = sim.objects()[0].mass;
    let want = rho * 8.0 * s * s * s;
    let cover: f64 = {
        let x = sim.positions(0);
        let t = &sim.objects()[0].tris;
        t.iter()
            .map(|t| {
                let [a, b, c] = t.map(|i| x[i as usize]);
                a.dot(b.cross(c)) / 6.0
            })
            .sum::<f64>()
    };
    eprintln!(
        "prop: mass {m:.6} kg vs rho*V {want:.6}; collision surface encloses {:.3}x the mesh volume",
        cover.abs() / (8.0 * s * s * s)
    );
    assert!((m / want - 1.0).abs() < 1e-12, "{m} vs {want}");
    kick(&mut sim, 0, 13, V3::new(0.2, 0.0, 0.5), 0.2);
    let (dp, de) = audit(&mut sim, 0, 1.0);
    eprintln!("prop: momentum error {dp:.2e}, energy rise {de:.2e}");
    assert!(dp <= 1e-9, "momentum {dp}");
    assert!(de <= 1e-4, "energy {de}");
}
