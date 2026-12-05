//! Sleeping of soft objects that hold rigid bodies.
//!
//! Regression: with the bounded-motion rest test, ropes holding a sign went to sleep while
//! the sign stayed awake, and the sign then fell out of them (seen in the hanging-sign
//! evidence render). A soft object and the dynamic bodies attached to it must sleep and wake
//! as one group, including chains (rope → sign → rope → weight).
//!
//! Tolerances, fixed before the first run:
//! * the whole group is asleep by 4 s (the rest test needs 4 × 0.5 s windows, plus 2 s to
//!   damp the release transient);
//! * between 1 s and 4 s the sign's height changes by ≤ 5 mm (rope stretch settling; the
//!   failure mode is a fall of about 1 m);
//! * after a sideways impulse on the weight, every rope is awake on the next step, and over
//!   the next second neither the sign nor the weight drops more than 2 cm below its rest
//!   height (a pendulum swing only rises).

mod sim_common;
mod soft_common;

use forma_world::math::{Pose, V3};
use forma_world::sim::soft::SoftSim;
use forma_world::world::soft::{Fidelity, Pin, PinAt, RopeSpec, SoftScene};
use sim_common::{dyn_box, g_earth, world};
use soft_common::opts;

#[test]
fn hanging_sign_sleeps_as_one_and_wakes_as_one() {
    let sign = dyn_box(
        "sign",
        V3::new(0.35, 0.02, 0.15),
        3.0,
        Pose::from_translation(V3::new(0.0, 0.0, 1.35)),
        0.5,
        0.0,
    );
    let weight = dyn_box(
        "weight",
        V3::new(0.06, 0.06, 0.06),
        2.0,
        Pose::from_translation(V3::new(0.0, 0.0, 0.85)),
        0.5,
        0.0,
    );
    let w = world(g_earth(), vec![sign, weight]);
    let mut scene = SoftScene::new();
    for (name, x) in [("left", -0.3), ("right", 0.3)] {
        scene
            .add_rope(
                RopeSpec::new(
                    name,
                    vec![V3::new(x, 0.0, 2.0), V3::new(x * 0.9, 0.0, 1.5)],
                    "hemp_rope",
                )
                .pin(Pin::world(PinAt::Start))
                .pin(Pin::body(PinAt::End, "sign")),
            )
            .expect("rope");
    }
    scene
        .add_rope(
            RopeSpec::new(
                "drop",
                vec![V3::new(0.0, 0.0, 1.2), V3::new(0.0, 0.0, 0.91)],
                "nylon_rope",
            )
            .pin(Pin::body(PinAt::Start, "sign"))
            .pin(Pin::body(PinAt::End, "weight")),
        )
        .expect("rope");
    let mut sim = SoftSim::new(&w, &scene, &opts(&w, Fidelity::Proof, 6.0)).expect("sim");
    sim.run_until(1.0);
    let z1 = sim.poses()[0].translation.z;
    let mut drift = 0.0f64;
    let mut all_asleep_at = None;
    while sim.time() < 4.0 {
        sim.step();
        drift = drift.max((sim.poses()[0].translation.z - z1).abs());
        if all_asleep_at.is_none() && (0..3).all(|k| sim.is_sleeping(k)) {
            all_asleep_at = Some(sim.time());
        }
    }
    let phys = sim.engine().physics();
    let handles: Vec<_> = sim.engine().bodies().iter().map(|b| b.handle).collect();
    let ropes_asleep: Vec<bool> = (0..3).map(|k| sim.is_sleeping(k)).collect();
    let bodies_asleep: Vec<bool> = handles
        .iter()
        .map(|h| phys.bodies[*h].is_sleeping())
        .collect();
    eprintln!(
        "sign drift 1-4 s {:.3} mm; ropes first all asleep at {all_asleep_at:?}; at 4 s ropes asleep {ropes_asleep:?}, bodies asleep {bodies_asleep:?}",
        drift * 1e3
    );
    assert!(drift <= 5e-3, "sign moved {drift} m while hanging");
    assert!(ropes_asleep.iter().all(|a| *a), "ropes not asleep by 4 s");
    assert!(bodies_asleep.iter().all(|a| *a), "bodies not asleep by 4 s");

    let rest: Vec<f64> = sim.poses().iter().map(|p| p.translation.z).collect();
    sim.engine_mut().physics_mut().bodies[handles[1]].apply_impulse(V3::new(0.0, 0.5, 0.0), true);
    sim.step();
    let awake: Vec<bool> = (0..3).map(|k| !sim.is_sleeping(k)).collect();
    let mut low = [0.0f64; 2];
    while sim.time() < 5.0 {
        sim.step();
        for (i, p) in sim.poses().iter().enumerate().take(2) {
            low[i] = low[i].max(rest[i] - p.translation.z);
        }
    }
    eprintln!(
        "after the kick: ropes awake {awake:?}; largest drop below rest: sign {:.2} mm, weight {:.2} mm",
        low[0] * 1e3,
        low[1] * 1e3
    );
    assert!(
        awake.iter().all(|a| *a),
        "ropes did not wake with the weight"
    );
    assert!(low[0] <= 0.02 && low[1] <= 0.02, "dropped {low:?}");
}
