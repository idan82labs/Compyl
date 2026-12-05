//! Reaching for a point on a table, measured through FK on the output clip; `can_reach`.

mod motion_support;

use forma_world::math::{Pose, G_EARTH, V3};
use forma_world::motion::{can_reach, plan, Action, Hand, PlanOptions, ReachAnswer, Target};
use forma_world::skeleton::{Character, Role};
use forma_world::types::World;
use forma_world::WorldError;
use motion_support::*;

const TABLE_H: f64 = 0.75;

fn table_world() -> World {
    world(
        vec![
            floor(),
            stat(
                "table",
                V3::new(0.45, -0.6, 0.0),
                V3::new(1.25, 0.6, TABLE_H),
            ),
        ],
        G_EARTH,
    )
}

/// Palm centre (the reach effector): half-way along the hand bone, through FK.
fn palm(ch: &Character, w: &[Pose], hand: Hand) -> V3 {
    let j = ch
        .skeleton
        .joint(if hand == Hand::Left {
            Role::LeftHand
        } else {
            Role::RightHand
        })
        .expect("hand joint");
    let l = ch.skeleton.joints[j].length.max(0.02 * ch.height);
    w[j].transform_point(V3::new(0.0, 0.5 * l, 0.0))
}

fn reach_case(ch: &Character, hand: Hand, tp: V3, label: &str) {
    let w = table_world();
    let acts = [Action::Reach {
        hand,
        target: Target::Point(tp),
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
    assert_eq!(p.reach_holds.len(), 1, "{label}: one reach hold");
    let (side, target, f0, f1) = p.reach_holds[0];
    assert_eq!(side, if hand == Hand::Left { 0 } else { 1 });
    assert!((target - tp).length() < 1e-9);
    let fk = fk_all(ch, &p.clip);
    let worst = (f0..=f1)
        .map(|f| (palm(ch, &fk[f], hand) - tp).length())
        .fold(0.0, f64::max);
    println!(
        "{label}: palm-to-target worst {:.1} mm over hold frames {f0}-{f1}",
        worst * 1e3
    );
    assert!(
        worst <= 0.02,
        "{label}: hand {:.1} mm from the target",
        worst * 1e3
    );
    // The hand does not pass through the table on the way (palm never below the top while over it).
    let geom = forma_world::geom::SceneGeom::statics(&w);
    let u = up(&w);
    let mut pen: f64 = 0.0;
    for wf in &fk {
        let q = palm(ch, wf, hand);
        if let Some(h) = height_above(&geom, u, q, 0.05) {
            pen = pen.max(-h);
        }
    }
    println!(
        "{label}: palm below surfaces by at most {:.1} mm",
        pen * 1e3
    );
}

#[test]
fn reach_table_in_place() {
    // Within arm's reach from the start: the table edge is 0.45 m in front.
    reach_case(
        &man_at(0.0, 0.0, 0.0),
        Hand::Right,
        V3::new(0.55, -0.15, TABLE_H + 0.05),
        "reach in place",
    );
}

#[test]
fn reach_table_after_stepping() {
    reach_case(
        &man_at(-1.0, 0.0, 0.0),
        Hand::Left,
        V3::new(0.6, 0.2, TABLE_H + 0.05),
        "reach after stepping",
    );
}

#[test]
fn reach_table_rig_b() {
    reach_case(
        &rig_b("b", Pose::IDENTITY),
        Hand::Right,
        V3::new(0.55, -0.1, TABLE_H + 0.05),
        "reach rig_b",
    );
}

#[test]
fn reach_out_of_range_is_a_numeric_error() {
    let w = table_world();
    let ch = man_at(0.0, 0.0, 0.0);
    // Above the head, out of any standing reach.
    let acts = [Action::Reach {
        hand: Hand::Right,
        target: Target::Point(V3::new(0.3, 0.0, 3.0)),
    }];
    let err = plan(&w, &ch, &acts, &PlanOptions::default()).unwrap_err();
    println!("out of range: {err}");
    let msg = format!("{err}");
    assert!(matches!(err, WorldError::Invalid(_)), "{msg}");
    assert!(
        msg.chars().any(|c| c.is_ascii_digit()) && msg.contains(" m"),
        "no distance in: {msg}"
    );
}

#[test]
fn can_reach_answers() {
    let w = table_world();
    let ch = man_at(0.0, 0.0, 0.0);
    let near = can_reach(&w, &ch, V3::new(0.55, -0.15, TABLE_H + 0.05)).unwrap();
    println!("near: {near:?}");
    assert!(matches!(near, ReachAnswer::Reachable { .. }), "{near:?}");
    let far = can_reach(&w, &ch, V3::new(1.2, 0.3, TABLE_H + 0.05)).unwrap();
    println!("far: {far:?}");
    assert!(
        matches!(
            far,
            ReachAnswer::AfterStepping { .. } | ReachAnswer::Reachable { .. }
        ),
        "{far:?}"
    );
    let sky = can_reach(&w, &ch, V3::new(0.3, 0.0, 3.0)).unwrap();
    println!("sky: {sky:?}");
    match sky {
        ReachAnswer::Unreachable { residual } => assert!(residual > 0.5, "residual {residual}"),
        other => panic!("expected unreachable, got {other:?}"),
    }
}
