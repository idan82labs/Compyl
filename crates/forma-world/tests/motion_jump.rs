//! Jumping down from a box: ballistic flight checked by finite differences on the 120 Hz
//! internal track, contacts on the output clip, and the lunar flight.

mod motion_support;

use forma_world::math::{G_EARTH, V3};
use forma_world::motion::{plan, Action, Plan, PlanOptions, Target};
use forma_world::skeleton::{Character, PhaseKind};
use forma_world::types::World;
use motion_support::*;

const BOX_H: f64 = 0.6;
const START_X: f64 = 0.15;
const LAND_X: f64 = 0.95;

fn box_world(g: f64) -> World {
    world(
        vec![
            floor(),
            stat("box", V3::new(-0.4, -0.4, 0.0), V3::new(0.4, 0.4, BOX_H)),
        ],
        g,
    )
}

/// Plan the jump and check contacts; returns the plan and the flight duration, s.
fn jump_case(g: f64, ch: &Character, label: &str) -> (Plan, f64) {
    let w = box_world(g);
    let acts = [Action::Jump {
        to: Target::Point(V3::new(LAND_X, 0.0, 0.0)),
    }];
    let p = plan(&w, ch, &acts, &PlanOptions::default()).expect("plan");
    print_notes(&p);
    let st = contact_stats(&w, ch, &p.clip);
    println!("{label}: {st:?}");
    assert!(st.drift <= 1e-3, "{label}: drift {:.3} mm", st.drift * 1e3);
    assert!(
        st.penetration <= 2e-3,
        "{label}: penetration {:.3} mm",
        st.penetration * 1e3
    );
    assert!(
        st.anchor_gap <= 2e-3,
        "{label}: anchor gap {:.3} mm",
        st.anchor_gap * 1e3
    );

    // Flight on the internal track: COM acceleration = gravity within 5 % on every interior
    // frame (central second differences need both neighbours inside the flight phase).
    let flights = phase_range(&p.internal, PhaseKind::Flight);
    assert_eq!(
        flights.len(),
        1,
        "{label}: one flight phase, got {flights:?}"
    );
    let (a, b) = flights[0];
    assert!(b > a + 4, "{label}: flight too short ({a}-{b})");
    let hz = p.internal.fps;
    assert!(hz >= 120.0);
    let c = coms(ch, &p.internal);
    let gv = w.rules.gravity;
    let mut worst: f64 = 0.0;
    for f in a + 1..b {
        let acc = (c[f + 1] - c[f] * 2.0 + c[f - 1]) * (hz * hz);
        worst = worst.max((acc - gv).length() / gv.length());
    }
    let t_flight = (b - a) as f64 / hz;
    println!(
        "{label}: flight {t_flight:.3} s over internal frames {a}-{b}, worst |a-g|/|g| {:.2} %",
        worst * 100.0
    );
    assert!(
        worst <= 0.05,
        "{label}: flight acceleration off gravity by {:.2} %",
        worst * 100.0
    );
    // No contact spans during the flight on the output clip.
    let out_f = phase_range(&p.clip, PhaseKind::Flight);
    assert_eq!(out_f.len(), 1);
    let (oa, ob) = out_f[0];
    for s in &p.clip.contacts {
        assert!(
            s.f1 < oa || s.f0 > ob,
            "{label}: contact span {}-{} during flight {oa}-{ob}",
            s.f0,
            s.f1
        );
    }
    // Lands on the floor near the target and ends standing.
    let end = *coms(ch, &p.clip).last().expect("non-empty");
    println!("{label}: end com {end:?}");
    assert!(
        (end.x - LAND_X).abs() < 0.2 && end.y.abs() < 0.1,
        "{label}: landed at {end:?}"
    );
    (p, t_flight)
}

#[test]
fn jump_down_from_box_earth_and_moon() {
    let (_, t_earth) = jump_case(G_EARTH, &man_at(START_X, 0.0, BOX_H), "earth jump");
    let (_, t_moon) = jump_case(G_MOON, &man_at(START_X, 0.0, BOX_H), "lunar jump");
    println!(
        "flight earth {t_earth:.3} s, moon {t_moon:.3} s, ratio {:.2} (sqrt(g ratio) {:.2})",
        t_moon / t_earth,
        (G_EARTH / G_MOON).sqrt()
    );
    assert!(t_moon > 1.5 * t_earth, "lunar flight not longer");
}

#[test]
fn jump_down_rig_b() {
    jump_case(
        G_EARTH,
        &rig_b(
            "b",
            forma_world::math::Pose::from_parts(
                V3::new(START_X, 0.0, BOX_H),
                forma_world::math::Quat::IDENTITY,
            ),
        ),
        "rig_b jump",
    );
}
