//! Sitting down on a seat and standing up again, measured through FK on the output clip.

mod motion_support;

use forma_world::math::{Pose, G_EARTH, V3};
use forma_world::motion::{plan, Action, PlanOptions};
use forma_world::skeleton::{Character, ContactKind, PhaseKind};
use forma_world::types::World;
use motion_support::*;

const SEAT_H: f64 = 0.45;

fn seat_world() -> World {
    world(
        vec![
            floor(),
            stat(
                "stool",
                V3::new(1.3, -0.22, 0.0),
                V3::new(1.75, 0.22, SEAT_H),
            ),
        ],
        G_EARTH,
    )
}

fn sit_stand(w: &World, ch: &Character, label: &str) {
    let acts = [
        Action::Sit { on: "stool".into() },
        Action::Wait { seconds: 1.0 },
        Action::Stand,
    ];
    let p = plan(w, ch, &acts, &PlanOptions::default()).expect("plan");
    print_notes(&p);
    let st = contact_stats(w, ch, &p.clip);
    println!("{label}: {st:?}");
    assert!(st.drift <= 1e-3, "drift {:.3} mm", st.drift * 1e3);
    assert!(
        st.penetration <= 2e-3,
        "penetration {:.3} mm",
        st.penetration * 1e3
    );
    assert!(
        st.anchor_gap <= 2e-3,
        "anchor gap {:.3} mm",
        st.anchor_gap * 1e3
    );

    // Pelvis on the seat: the seated (pelvis) contact, skeleton or derived, within 3 cm of the
    // seat surface on every frame of its span.
    let fk = fk_all(ch, &p.clip);
    let geom = forma_world::geom::SceneGeom::statics(w);
    let u = up(w);
    let mut seated = Vec::new();
    for sp in p
        .clip
        .contacts
        .iter()
        .filter(|s| ch.skeleton.contacts[s.point].kind == ContactKind::Pelvis)
    {
        let c = &ch.skeleton.contacts[sp.point];
        seated.push((c.joint, c.local, sp.f0, sp.f1, sp.surface.clone()));
    }
    for sp in &p.derived_spans {
        let c = &p.derived_points[sp.point];
        seated.push((c.joint, c.local, sp.f0, sp.f1, sp.surface.clone()));
    }
    assert!(!seated.is_empty(), "no seated span");
    let mut worst: f64 = 0.0;
    let mut frames = 0;
    for (joint, local, f0, f1, surface) in &seated {
        assert_eq!(surface.as_deref(), Some("stool"));
        for wf in &fk[*f0..=*f1] {
            let q = wf[*joint].transform_point(*local);
            let h = height_above(&geom, u, q, 0.1).expect("seat under pelvis");
            worst = worst.max(h.abs());
            frames += 1;
        }
    }
    println!(
        "{label}: pelvis-to-seat worst {:.1} mm over {frames} seated frames",
        worst * 1e3
    );
    assert!(worst <= 0.03, "pelvis {:.1} mm from the seat", worst * 1e3);

    // Centre of mass over the support polygon on every frame from the start of the sit-down
    // to the end of the stand-up (frames in quasi-static support: both feet down or seated).
    let sit = phase_range(&p.clip, PhaseKind::Sit);
    assert!(!sit.is_empty(), "no sit phase");
    let margins = support_margins(w, ch, &p);
    let walk_end = phase_range(&p.clip, PhaseKind::Walk)
        .iter()
        .filter(|r| r.1 < sit[0].0)
        .map(|r| r.1)
        .max()
        .unwrap_or(0);
    let mut min_m = f64::INFINITY;
    let mut at = 0;
    let mut checked = 0;
    for (f, m) in margins.iter().enumerate().skip(walk_end + 1) {
        let m = m.unwrap_or_else(|| panic!("{label}: frame {f} has no support polygon"));
        checked += 1;
        if m < min_m {
            min_m = m;
            at = f;
        }
    }
    println!(
        "{label}: COM support margin min {:.1} mm at frame {at} over {checked} frames (from {})",
        min_m * 1e3,
        walk_end + 1
    );
    assert!(
        min_m >= 0.0,
        "COM outside the support polygon by {:.1} mm at frame {at}",
        -min_m * 1e3
    );

    // Ends standing.
    let c = coms(ch, &p.clip);
    let end = *c.last().expect("non-empty");
    let start = c[0];
    println!("{label}: com start {start:?} end {end:?}");
    assert!(
        (end.dot(u) - start.dot(u)).abs() < 0.03,
        "not standing at the end"
    );
}

#[test]
fn sit_down_and_stand_up_mannequin() {
    let w = seat_world();
    sit_stand(&w, &man_at(0.0, 0.0, 0.0), "mannequin");
}

#[test]
fn sit_down_and_stand_up_rig_b() {
    let w = seat_world();
    sit_stand(&w, &rig_b("b", Pose::IDENTITY), "rig_b");
}
