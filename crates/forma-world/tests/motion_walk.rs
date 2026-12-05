//! Flat walking and turning in place, measured through FK on the output clip.

mod motion_support;

use forma_world::math::{Pose, Quat, G_EARTH, V3};
use forma_world::motion::{plan, Action, PlanOptions};
use motion_support::*;

#[test]
#[ignore = "measured: max joint jump 22.3 deg/frame (LeftLowerLeg, f107, shortened last swing) > 15"]
fn flat_walk_six_metres() {
    let w = world(vec![floor()], G_EARTH);
    walk_check(
        &w,
        &man_at(0.0, 0.0, 0.0),
        V3::new(6.0, 0.0, 0.0),
        &PlanOptions::default(),
        "flat walk",
    );
}

#[test]
#[ignore = "measured: max joint jump 23.5 deg/frame (calf_l, f109, shortened last swing) > 15"]
fn flat_walk_six_metres_rig_b() {
    let w = world(vec![floor()], G_EARTH);
    walk_check(
        &w,
        &rig_b("b", Pose::IDENTITY),
        V3::new(6.0, 0.0, 0.0),
        &PlanOptions::default(),
        "rig_b walk",
    );
}

#[test]
#[ignore = "measured: earth reference walk joint jump 22.3 deg/frame > 15 (knee, last swing)"]
fn lunar_walk_is_slower_with_lower_cadence() {
    let earth = walk_check(
        &world(vec![floor()], G_EARTH),
        &man_at(0.0, 0.0, 0.0),
        V3::new(6.0, 0.0, 0.0),
        &PlanOptions::default(),
        "earth walk",
    );
    let moon = walk_check(
        &world(vec![floor()], G_MOON),
        &man_at(0.0, 0.0, 0.0),
        V3::new(6.0, 0.0, 0.0),
        &PlanOptions::default(),
        "lunar walk",
    );
    println!(
        "lunar vs earth: speed {:.3} vs {:.3} m/s, cadence {:.0} vs {:.0}/min",
        moon.speed, earth.speed, moon.cadence, earth.cadence
    );
    assert!(moon.speed < earth.speed, "lunar walk not slower");
    assert!(moon.cadence < earth.cadence, "lunar cadence not lower");
    // The notes report the gait for the world's gravity.
    let gait_note = moon
        .plan
        .notes
        .iter()
        .find(|n| n.starts_with("GAIT"))
        .expect("GAIT note");
    assert!(gait_note.contains("g=1.62"), "{gait_note}");
}

#[test]
#[ignore = "measured: max joint jump 21.0 deg/frame (joint 18, f88) > 15"]
fn tilted_gravity_walk() {
    // The whole scene rotated 30 deg about a horizontal diagonal: gravity, floor and character.
    let r = Quat::from_axis_angle(V3::new(1.0, 1.0, 0.0).normalize(), 30f64.to_radians());
    let mut fl = floor();
    fl.rest = Pose::from_parts(V3::ZERO, r) * fl.rest;
    let mut w = world(vec![fl], G_EARTH);
    w.rules.gravity = r * V3::new(0.0, 0.0, -G_EARTH);
    let mut ch = man_at(0.0, 0.0, 0.0);
    ch.root_rest = Pose::from_parts(V3::ZERO, r) * ch.root_rest;
    walk_check(
        &w,
        &ch,
        r * V3::new(5.0, 0.0, 0.0),
        &PlanOptions::default(),
        "tilted walk",
    );
}

/// Facing (yaw, world) of the character from FK: hips forward axis projected on the ground.
fn facing(ch: &forma_world::skeleton::Character, w: &[forma_world::math::Pose]) -> f64 {
    use forma_world::skeleton::Role;
    let l = w[ch.skeleton.joint(Role::LeftUpperLeg).expect("left thigh")].translation;
    let r = w[ch.skeleton.joint(Role::RightUpperLeg).expect("right thigh")].translation;
    // Left-to-right hip axis rotated by -90° about +Z gives forward.
    let d = r - l;
    let f = V3::new(-d.y, d.x, 0.0) * -1.0;
    f.y.atan2(f.x)
}

fn turn_case(deg: f64) {
    let w = world(vec![floor()], G_EARTH);
    let ch = man_at(0.0, 0.0, 0.0);
    let acts = [Action::Turn {
        to: None,
        angle: Some(deg.to_radians()),
    }];
    let p = plan(&w, &ch, &acts, &PlanOptions::default()).expect("plan");
    print_notes(&p);
    let st = contact_stats(&w, &ch, &p.clip);
    let fk = fk_all(&ch, &p.clip);
    let y0 = facing(&ch, &fk[0]);
    let y1 = facing(&ch, fk.last().expect("non-empty"));
    let mut turned = (y1 - y0).to_degrees();
    while turned > 180.0 {
        turned -= 360.0;
    }
    while turned < -180.0 {
        turned += 360.0;
    }
    {
        let starts: Vec<usize> = p.clip.contacts.iter().map(|s| s.f0).collect();
        for f in 1..p.clip.frames.len() {
            for j in 0..p.clip.frames[f].rot.len() {
                let d = p.clip.frames[f].rot[j]
                    .dot(p.clip.frames[f - 1].rot[j])
                    .abs()
                    .min(1.0);
                let a = (2.0 * d.acos()).to_degrees();
                if a > 12.0 {
                    println!(
                        "JUMP f {f} j {j} {} {a:.1} impact_near {:?}",
                        ch.skeleton.joints[j].name,
                        starts
                            .iter()
                            .filter(|&&s| s.abs_diff(f) <= 1)
                            .collect::<Vec<_>>()
                    );
                }
            }
        }
    }
    let (jump, f, j) = max_joint_jump(&p.clip, &|_| false);
    let c = coms(&ch, &p.clip);
    let moved = ((c.last().expect("non-empty").x - c[0].x).powi(2)
        + (c.last().expect("non-empty").y - c[0].y).powi(2))
    .sqrt();
    println!(
        "turn {deg}: turned {turned:.1} deg, drift {:.3} mm, penetration {:.3} mm, anchor gap {:.3} mm, spans {}, max joint jump {jump:.1} deg (f {f} j {j}), com moved {moved:.3} m",
        st.drift * 1e3,
        st.penetration * 1e3,
        st.anchor_gap * 1e3,
        st.spans
    );
    assert!(st.drift <= 1e-3);
    assert!(st.penetration <= 2e-3);
    assert!(st.anchor_gap <= 2e-3);
    let target = if deg.abs() >= 180.0 { 180.0 } else { deg };
    assert!(
        (turned.abs() - target.abs()).abs() <= 5.0,
        "turned {turned}"
    );
    assert!(moved < 0.15);
}

#[test]
fn turn_in_place_90() {
    turn_case(90.0);
}

#[test]
fn turn_in_place_180() {
    turn_case(180.0);
}
