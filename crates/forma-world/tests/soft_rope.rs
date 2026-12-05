//! Ropes against analytic statics and dynamics.
//!
//! Tolerances, fixed before the first run:
//! * catenary sag and end tension: 1 % (segment discretization ≈ (s/L)² ≈ 0.02 %; the rest is
//!   left to solver convergence);
//! * rope + bob period vs the compound pendulum (rope as a uniform rod, bob as a sphere): 1 %
//!   (flexibility and finite-amplitude corrections ≈ 0.1 %);
//! * rope holding a body: attachment force = m·g and top tension = (m + m_rope)·g: 1 %.

mod sim_common;
mod soft_common;

use forma_world::math::{Pose, V3};
use forma_world::sim::soft::SoftSim;
use forma_world::sim::soft_lint;
use forma_world::world::soft::{catenary_params, Fidelity, Pin, PinAt, RopeSpec, SoftScene};
use forma_world::world::soft_materials;
use sim_common::{dyn_box, dyn_sphere, g_earth, world, G};
use soft_common::{opts, period};

const FID: Fidelity = Fidelity::Preview;

#[test]
fn catenary_sag_and_end_tension() {
    let (span, length, h) = (1.6, 2.0, 1.5);
    let w = world(g_earth(), vec![]);
    let mut scene = SoftScene::new();
    let a = V3::new(-0.5 * span, 0.0, h);
    let b = V3::new(0.5 * span, 0.0, h);
    // Start from a V of the same length, not from the answer; settle budget 15 s.
    let half = 0.5 * length;
    let drop = (half * half - (0.5 * span) * (0.5 * span)).sqrt();
    let v = V3::new(0.0, 0.0, h - drop);
    scene
        .add_rope(
            RopeSpec::new("chain", vec![a, v, b], "nylon_rope")
                .pin(Pin::world(PinAt::Start))
                .pin(Pin::world(PinAt::End)),
        )
        .expect("rope");
    let mut sim = SoftSim::new(&w, &scene, &opts(&w, FID, 15.0)).expect("sim");
    sim.run_until(15.0);
    let settled = soft_lint::is_settled(&sim, 0);
    let rho = soft_materials::find("nylon_rope", None)
        .expect("mat")
        .density
        .value;
    let (ac, _, _) = catenary_params(span, 0.0, length);
    let sag_exact = ac * ((span / (2.0 * ac)).cosh() - 1.0);
    let sag = soft_lint::max_sag(&sim, 0).value;
    let obj = &sim.objects()[0];
    let nseg = obj.segments.len();
    let s = length / nseg as f64;
    let s_mid = 0.5 * length - 0.5 * s;
    let t_exact = rho * G * (ac * ac + s_mid * s_mid).sqrt();
    let t_first = sim.edge_force(0, 0);
    let t_last = sim.edge_force(0, nseg - 1);
    eprintln!(
        "catenary: settled={} v={:.2e} sag {sag:.5} vs {sag_exact:.5} ({:+.3} %), tension {t_first:.5}/{t_last:.5} vs {t_exact:.5} ({:+.3} %) [{}]",
        settled.value,
        sim.max_speed(0),
        100.0 * (sag / sag_exact - 1.0),
        100.0 * (t_first / t_exact - 1.0),
        settled.solver
    );
    assert!(settled.value, "not settled");
    assert!(
        (sag / sag_exact - 1.0).abs() < 0.01,
        "sag {sag} vs {sag_exact}"
    );
    assert!(
        (t_first / t_exact - 1.0).abs() < 0.01,
        "tension {t_first} vs {t_exact}"
    );
    assert!(
        (t_last / t_exact - 1.0).abs() < 0.01,
        "tension {t_last} vs {t_exact}"
    );
}

#[test]
fn rope_and_bob_pendulum_period() {
    let (l, r, mb) = (1.0, 0.03, 1.0);
    let pivot = V3::new(0.0, 0.0, 2.0);
    let th0: f64 = 0.0873; // 5°
    let dir = V3::new(th0.sin(), 0.0, -th0.cos());
    let end = pivot + dir * l;
    let centre = pivot + dir * (l + r);
    let bob = dyn_sphere("bob", r, mb, Pose::from_translation(centre), 0.5, 0.0);
    let w = world(g_earth(), vec![bob]);
    let mut scene = SoftScene::new();
    scene
        .add_rope(
            RopeSpec::new("string", vec![pivot, end], "nylon_rope")
                .pin(Pin::world(PinAt::Start))
                .pin(Pin::body(PinAt::End, "bob")),
        )
        .expect("rope");
    let mut o = opts(&w, FID, 8.0);
    o.sim.profile.can_sleep = false;
    let mut sim = SoftSim::new(&w, &scene, &o).expect("sim");
    let mr = sim.objects()[0].mass;
    let mut xs = Vec::new();
    while sim.time() < 8.0 {
        sim.step();
        xs.push((sim.time(), sim.poses()[0].translation.x));
    }
    let measured = period(&xs).expect("oscillates");
    let strain = soft_lint::max_strain(&sim, 0, &sim.positions(0)).0;
    eprintln!("pendulum: largest segment strain {strain:.2e}");
    let inertia = mr * l * l / 3.0 + mb * ((l + r) * (l + r) + 0.4 * r * r);
    let moment = mr * 0.5 * l + mb * (l + r);
    let exact = std::f64::consts::TAU * (inertia / (G * moment)).sqrt();
    eprintln!(
        "pendulum: rope {mr:.4} kg, period {measured:.5} vs {exact:.5} ({:+.3} %)",
        100.0 * (measured / exact - 1.0)
    );
    assert!(
        (measured / exact - 1.0).abs() < 0.01,
        "{measured} vs {exact}"
    );
}

#[test]
fn rope_holds_a_body_with_tension_mg() {
    let (l, m) = (0.5, 2.0);
    let top = V3::new(0.0, 0.0, 1.5);
    let half = V3::new(0.05, 0.05, 0.05);
    let bx = dyn_box(
        "weight",
        half,
        m,
        Pose::from_translation(top - V3::new(0.0, 0.0, l + half.z)),
        0.5,
        0.0,
    );
    let w = world(g_earth(), vec![bx]);
    let mut scene = SoftScene::new();
    scene
        .add_rope(
            RopeSpec::new("hanger", vec![top, top - V3::new(0.0, 0.0, l)], "hemp_rope")
                .pin(Pin::world(PinAt::Start))
                .pin(Pin::body(PinAt::End, "weight")),
        )
        .expect("rope");
    let mut sim = SoftSim::new(&w, &scene, &opts(&w, FID, 3.0)).expect("sim");
    sim.run_until(3.0);
    let mr = sim.objects()[0].mass;
    let f = sim.attachment_force(0);
    let strain = soft_lint::max_strain(&sim, 0, &sim.positions(0)).0;
    eprintln!("hanger: largest segment strain {strain:.2e}");
    let top_t = sim.edge_force(0, 0);
    let want = m * G;
    let want_top = (m + mr) * G;
    eprintln!(
        "hanger: attachment {:.5} N (z {:+.5}) vs {want:.5} ({:+.3} %), top {top_t:.5} vs {want_top:.5} ({:+.3} %)",
        f.length(),
        f.z,
        100.0 * (f.length() / want - 1.0),
        100.0 * (top_t / want_top - 1.0)
    );
    assert!((f.length() / want - 1.0).abs() < 0.01);
    assert!((top_t / want_top - 1.0).abs() < 0.01);
}
