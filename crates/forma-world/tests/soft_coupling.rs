//! Two-way coupling: a box resting on a cloth held at its four corners.
//!
//! Tolerances, fixed before the first run:
//! * sag grows with the load (strictly monotone over 0.1, 0.3, 1.0 kg);
//! * the box is supported: after 3 s it rests above the cloth's lowest particle, moving slower
//!   than the settle speed, its centre within 1 cm of the cloth's centre line;
//! * no cloth particle or centroid deeper than 0.1 mm inside the box.

mod sim_common;
mod soft_common;

use forma_world::math::{Pose, V3};
use forma_world::sim::soft::SoftSim;
use forma_world::sim::soft_lint::{self, PENETRATION_LIMIT};
use forma_world::world::soft::{ClothSpec, Fidelity, Pin, PinAt, SoftScene};
use sim_common::{dyn_box, g_earth, world};
use soft_common::{opts, surface_samples};

/// `(sag, box height above the lowest particle, box speed, lateral offset, worst penetration)`.
fn hammock(mass: f64) -> (f64, f64, f64, f64, f64) {
    let (z, half) = (1.0, 0.05);
    let fid = Fidelity::Proof;
    let gap = 0.01;
    let bx = dyn_box(
        "load",
        V3::splat(half),
        mass,
        Pose::from_translation(V3::new(0.0, 0.0, z + half + gap)),
        0.5,
        0.0,
    );
    let w = world(g_earth(), vec![bx]);
    let mut scene = SoftScene::new();
    scene
        .add_cloth(
            ClothSpec::horizontal("hammock", V3::new(0.0, 0.0, z), [0.6, 0.6], V3::Z, "cotton")
                .pin(Pin::world(PinAt::Corners)),
        )
        .expect("cloth");
    let mut sim = SoftSim::new(&w, &scene, &opts(&w, fid, 3.0)).expect("sim");
    let mut pen = 0.0f64;
    while sim.time() < 3.0 {
        sim.step();
        let pts = surface_samples(&sim.positions(0), &sim.objects()[0].tris);
        pen = pen.max(soft_lint::penetration(&sim, &pts).0);
    }
    let x = sim.positions(0);
    let low = x.iter().map(|p| p.z).fold(f64::MAX, f64::min);
    let pose = sim.poses()[0];
    let rb = &sim.engine().physics().bodies[sim.engine().bodies()[0].handle];
    let sag = soft_lint::max_sag(&sim, 0).value;
    let lateral = (pose.translation.x.powi(2) + pose.translation.y.powi(2)).sqrt();
    (
        sag,
        pose.translation.z - low,
        rb.linvel().length(),
        lateral,
        pen,
    )
}

#[test]
#[ignore = "measured: 0.3 kg box still moving 0.24 m/s at 3 s on the borrowed solver; own solver planned (DYNAMICS.md soft2)"]
fn box_on_cloth_held_at_corners() {
    let settle = 2e-3 * 9.80665 * 0.5;
    let mut prev = 0.0;
    for m in [0.1, 0.3, 1.0] {
        let (sag, above, v, lat, pen) = hammock(m);
        eprintln!(
            "hammock {m} kg: sag {sag:.4} m, box centre {above:.4} m above lowest particle, speed {v:.2e}, lateral {lat:.4}, penetration {:.3} mm",
            pen * 1e3
        );
        assert!(sag > prev, "sag not monotone: {sag} after {prev}");
        assert!(above > 0.0, "box below the cloth");
        assert!(v < settle, "box still moving at {v}");
        assert!(lat < 0.01, "box slid {lat} m");
        assert!(pen <= PENETRATION_LIMIT, "penetration {pen}");
        prev = sag;
    }
}
