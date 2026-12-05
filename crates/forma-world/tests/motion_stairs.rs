//! Stairs up and down: one foot per tread, contacts on the treads, measured through FK.

mod motion_support;

use forma_world::math::{G_EARTH, V3};
use forma_world::motion::{plan, Action, PlanOptions, Speed, Target};
use motion_support::*;

fn check(name: &str, w: &forma_world::types::World, ch: &forma_world::skeleton::Character, to: V3) {
    let acts = [Action::Walk {
        to: Target::Point(to),
        speed: Speed::Auto,
    }];
    let p = plan(w, ch, &acts, &PlanOptions::default()).expect("plan");
    print_notes(&p);
    let st = contact_stats(w, ch, &p.clip);
    let fh = footholds(ch, &p.clip);
    let mut per_tread = Vec::new();
    for k in 1..=4 {
        let on: Vec<usize> = fh
            .iter()
            .filter(|h| h.1 == format!("stair_{k}"))
            .map(|h| h.0)
            .collect();
        per_tread.push(on);
    }
    let (jump, f, j) = max_joint_jump(&p.clip, &|_| false);
    let end = *coms(ch, &p.clip).last().expect("non-empty");
    println!(
        "{name}: drift {:.3} mm, penetration {:.3} mm, anchor gap {:.3} mm, feet per tread {:?}, max joint jump {jump:.1} deg (f {f} j {j}), end com {end:.3?}",
        st.drift * 1e3,
        st.penetration * 1e3,
        st.anchor_gap * 1e3,
        per_tread.iter().map(|v| v.len()).collect::<Vec<_>>()
    );
    assert!(st.drift <= 1e-3, "drift {}", st.drift);
    assert!(st.penetration <= 2e-3, "penetration {}", st.penetration);
    assert!(st.anchor_gap <= 2e-3, "anchor gap {}", st.anchor_gap);
    for (k, on) in per_tread.iter().enumerate() {
        assert_eq!(on.len(), 1, "tread {} has footholds {:?}", k + 1, on);
    }
    // Alternating feet up the flight.
    for k in 1..4 {
        assert_ne!(
            per_tread[k][0],
            per_tread[k - 1][0],
            "same foot on treads {k} and {}",
            k + 1
        );
    }
    assert!((end.x - to.x).abs() < 0.2, "end {end:?}");
}

#[test]
fn stairs_up_one_foot_per_tread() {
    let w = stairs_world(G_EARTH);
    let ch = man_at(0.0, 0.0, 0.0);
    check(
        "stairs up",
        &w,
        &ch,
        V3::new(STAIR_X0 + 4.0 * TREAD + 0.8, 0.0, 5.0 * RISER),
    );
}

#[test]
fn stairs_down_one_foot_per_tread() {
    let w = stairs_world(G_EARTH);
    let ch = man_yaw(
        STAIR_X0 + 4.0 * TREAD + 0.8,
        0.0,
        5.0 * RISER,
        std::f64::consts::PI,
    );
    check("stairs down", &w, &ch, V3::new(0.0, 0.0, 0.0));
}
