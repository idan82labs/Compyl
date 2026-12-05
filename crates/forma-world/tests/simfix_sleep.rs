//! Regression: sleeping must not freeze a body that is not in equilibrium (referee finding
//! F1). A box released a fraction of a degree past its tipping angle used to be put to sleep
//! mid-topple (27° instead of 90°) and `settle` answered `rests`.

mod sim_common;

use forma_world::math::{Pose, Quat, V3};
use forma_world::sim::queries::vec_angle;
use forma_world::sim::{settle, simulate, SettleOptions, SimOptions, SimProfile, Verdict};
use forma_world::types::World;
use forma_world::world::box_mesh;
use sim_common::{dyn_box, fixed_mesh, g_earth, incline, world};

const HALF: V3 = V3::new(0.1, 0.1, 0.2);

fn floor() -> forma_world::types::Body {
    fixed_mesh(
        "floor",
        box_mesh(V3::new(5.0, 5.0, 0.05)),
        Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
        0.8,
        0.0,
    )
}

/// Box (w 0.2, h 0.4, μ 0.8) released at rest on its bottom edge, `delta_deg` past
/// (positive) or short of (negative) the critical tilt `atan(w/h)` = 26.565°.
fn tipper(delta_deg: f64) -> World {
    let a = libm::atan(HALF.x / HALF.z) + delta_deg.to_radians();
    let rot = Quat::from_axis_angle(V3::Y, a);
    let centre = -(rot * V3::new(HALF.x, 0.0, -HALF.z));
    world(
        g_earth(),
        vec![
            floor(),
            dyn_box("block", HALF, 1.0, Pose::from_parts(centre, rot), 0.8, 0.0),
        ],
    )
}

fn profiles() -> [SimProfile; 3] {
    [
        SimProfile::accurate(),
        SimProfile::fast(),
        SimProfile::stiff_stack(),
    ]
}

fn settle_with(w: &World, p: &SimProfile) -> forma_world::sim::SettleReport {
    settle(
        w,
        &SettleOptions {
            profile: p.clone(),
            ..SettleOptions::default()
        },
    )
    .expect("settle")
}

#[test]
fn box_released_past_its_tipping_angle_topples_with_sleeping_on() {
    for delta in [0.01, 0.05, 0.1] {
        for p in profiles() {
            assert!(p.can_sleep);
            let r = settle_with(&tipper(delta), &p);
            let b = &r.bodies[0];
            assert_eq!(
                b.verdict,
                Verdict::Topples,
                "{delta}° past critical, {}: {b:?}",
                p.name
            );
            assert!(r.all_asleep, "{delta}° {}: settles in the end", p.name);
            // Lying on its side: the box's long axis is horizontal.
            let axis = b.final_pose.rotation * V3::Z;
            assert!(axis.z.abs() < 0.02, "{delta}° {}: axis {axis:?}", p.name);
        }
    }
}

#[test]
fn simulate_with_sleeping_on_does_not_freeze_a_topple() {
    for delta in [0.05, 0.1] {
        let tr = simulate(
            &tipper(delta),
            &SimOptions {
                duration: 5.0,
                fps: 10.0,
                profile: SimProfile::accurate(),
                contact_events: false,
                ..SimOptions::default()
            },
        )
        .expect("simulate");
        let q = tr.frames.last().expect("frames")[1].rotation;
        let tilt = vec_angle(q * V3::Z, V3::Z).to_degrees();
        assert!(tilt > 89.0, "{delta}°: final tilt {tilt:.2}° (frozen?)");
    }
}

#[test]
fn box_released_short_of_its_tipping_angle_falls_back_and_sleeps() {
    for delta in [-2.0, -1.0, -0.05] {
        for p in profiles() {
            let r = settle_with(&tipper(delta), &p);
            let b = &r.bodies[0];
            let axis = b.final_pose.rotation * V3::Z;
            assert!(
                vec_angle(axis, V3::Z) < 1f64.to_radians(),
                "{delta}° {}: back on its base, axis {axis:?}",
                p.name
            );
            assert!(r.all_asleep && b.asleep, "{delta}° {}", p.name);
        }
    }
}

/// Block on a 4 m incline at 30°, friction `ratio · tan 30°`.
fn incline_world(ratio: f64) -> World {
    let theta = 30f64.to_radians();
    let (q, n, _) = incline(g_earth(), theta);
    let mu = ratio * theta.tan();
    let half = V3::new(0.1, 0.1, 0.05);
    world(
        g_earth(),
        vec![
            fixed_mesh(
                "ramp",
                box_mesh(V3::new(4.0, 1.0, 0.1)),
                Pose::from_parts(-n * 0.1, q),
                1.0,
                0.0,
            ),
            dyn_box("block", half, 1.0, Pose::from_parts(n * half.z, q), mu, 0.0),
        ],
    )
}

#[test]
fn near_threshold_stick_slip_holds_with_sleeping_on() {
    // Pair friction is the geometric mean: block μ_b with ramp μ 1 gives sqrt(μ_b).
    // Solve for the block coefficient that makes the pair μ = ratio · tan θ.
    let pair = |ratio: f64| {
        let mut w = incline_world(ratio);
        let m = w.bodies[1].material.friction;
        w.bodies[1].material.friction = m * m;
        w
    };
    for p in [SimProfile::accurate(), SimProfile::stiff_stack()] {
        for ratio in [0.98, 0.995] {
            let r = settle_with(&pair(ratio), &p);
            let b = &r.bodies[0];
            assert!(
                matches!(
                    b.verdict,
                    Verdict::Slides | Verdict::StillMoving | Verdict::Falls
                ) && b.disp > 0.05,
                "μ = {ratio}·tanθ, {}: must slide, got {b:?}",
                p.name
            );
        }
        for ratio in [1.02, 1.05] {
            let r = settle_with(&pair(ratio), &p);
            let b = &r.bodies[0];
            assert_eq!(b.verdict, Verdict::Rests, "μ = {ratio}·tanθ, {}", p.name);
            assert!(b.disp < 1e-3, "creep {} m", b.disp);
            assert!(r.all_asleep);
        }
    }
}

#[test]
fn resting_stacks_still_fall_asleep_promptly() {
    let stack = |n: usize, off: f64| {
        let mut b = vec![floor()];
        for k in 0..n {
            b.push(dyn_box(
                &format!("b{k}"),
                V3::splat(0.1),
                2.0,
                Pose::from_translation(V3::new(off * k as f64, 0.0, 0.1 + 0.2 * k as f64)),
                0.6,
                0.0,
            ));
        }
        world(g_earth(), b)
    };
    for p in [SimProfile::accurate(), SimProfile::stiff_stack()] {
        for (n, off) in [(4, 0.03), (6, 0.0)] {
            let r = settle_with(&stack(n, off), &p);
            assert!(r.all_asleep, "{n} boxes, {}", p.name);
            assert!(
                r.t_end < 2.0,
                "{n} boxes, {}: asleep at {} s",
                p.name,
                r.t_end
            );
            assert!(
                r.bodies.iter().all(|b| b.verdict == Verdict::Rests),
                "{:?}",
                r.bodies
            );
        }
    }
}

#[test]
fn box_on_a_slowly_tilting_plane_tips_at_its_angle_with_sleeping_on() {
    // Plane tilts at 1°/s (driven kinematic body); the block (μ 1.5) must tip at
    // atan(w/h) = 26.57° ± 2° with sleeping on: no sleep test may freeze it on the plane.
    let rate = 1f64.to_radians();
    let plane_pose = |t: f64| {
        Pose::from_rotation(Quat::from_xyzw(
            0.0,
            libm::sin(0.5 * rate * t),
            0.0,
            libm::cos(0.5 * rate * t),
        ))
    };
    let w = world(
        g_earth(),
        vec![
            sim_common::kin_box("plane", V3::new(2.0, 2.0, 0.05), plane_pose(0.0), 1.5),
            dyn_box(
                "block",
                HALF,
                2.0,
                Pose::from_translation(V3::new(0.0, 0.0, 0.05 + 0.2)),
                1.5,
                0.0,
            ),
        ],
    );
    let fps = 24.0;
    let dur = 35.0;
    let drives = forma_world::types::Trajectory {
        fps,
        names: vec!["plane".into()],
        frames: (0..=(dur * fps) as usize)
            .map(|f| vec![plane_pose(f as f64 / fps)])
            .collect(),
        events: vec![],
        how: None,
    };
    for p in [SimProfile::accurate(), SimProfile::stiff_stack()] {
        let tr = simulate(
            &w,
            &SimOptions {
                duration: dur,
                fps,
                profile: p.clone(),
                drives: Some(drives.clone()),
                contact_events: false,
                ..SimOptions::default()
            },
        )
        .expect("simulate");
        let tip = tr.frames.iter().enumerate().find_map(|(f, poses)| {
            let rel = poses[0].rotation.inverse() * poses[1].rotation;
            (vec_angle(rel * V3::Z, V3::Z) > 1f64.to_radians()).then(|| rate * f as f64 / fps)
        });
        let tip = tip.expect("tips").to_degrees();
        assert!(
            (tip - 26.565).abs() <= 2.0,
            "{}: tipped at {tip:.2}°",
            p.name
        );
    }
}
