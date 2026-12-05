//! Regression: no impulse without contact (referee finding F2). A sphere falling past a box
//! edge with a sub-millimetre gap used to be kicked sideways (0.4–0.85 m/s on `accurate`) by
//! a speculative contact whose linearised distance went negative near the edge. Also guards
//! what the speculative-contact gate must not break: resting contact, stacks and CCD.

mod sim_common;

use forma_world::math::{Pose, V3};
use forma_world::sim::{simulate, Engine, SimOptions, SimProfile};
use forma_world::types::World;
use forma_world::world::box_mesh;
use sim_common::{dyn_box, dyn_sphere, fixed_box, fixed_mesh, g_earth, world};

const R: f64 = 0.03;

fn profiles() -> [SimProfile; 3] {
    [
        SimProfile::accurate(),
        SimProfile::fast(),
        SimProfile::stiff_stack(),
    ]
}

/// The referee's `repro-graze` scene: a static 0.2 m box (top at 0.2) and a sphere dropped
/// from 0.6 m, offset diagonally from the box's vertical edge so the closest approach is
/// `gap`. `as_box` selects an analytic box collider instead of the trimesh.
fn graze_world(gap: f64, as_box: bool) -> World {
    let half = V3::splat(0.1);
    let pose = Pose::from_translation(V3::new(0.0, 0.0, 0.1));
    let block = if as_box {
        fixed_box("block", half, pose, 0.5, 0.0)
    } else {
        fixed_mesh("block", box_mesh(half), pose, 0.5, 0.0)
    };
    let off = (R + gap) / std::f64::consts::SQRT_2;
    world(
        g_earth(),
        vec![
            block,
            dyn_sphere(
                "ball",
                R,
                0.1,
                Pose::from_translation(V3::new(0.1 + off, 0.1 + off, 0.6)),
                0.5,
                0.0,
            ),
        ],
    )
}

fn horizontal_speed(w: &World, p: &SimProfile) -> f64 {
    let tr = simulate(
        w,
        &SimOptions {
            duration: 0.6,
            fps: 60.0,
            profile: p.clone(),
            contact_events: false,
            ..SimOptions::default()
        },
    )
    .expect("simulate");
    let n = tr.frames.len();
    let v = (tr.frames[n - 1][1].translation - tr.frames[n - 2][1].translation) * 60.0;
    (v.x * v.x + v.y * v.y).sqrt()
}

#[test]
fn sphere_falling_past_an_edge_without_touching_gets_no_impulse() {
    for gap_mm in [0.25, 0.5, 1.0, 1.5, 2.0, 3.0] {
        for p in profiles() {
            for as_box in [false, true] {
                let v = horizontal_speed(&graze_world(gap_mm * 1e-3, as_box), &p);
                assert!(
                    v <= 1e-3,
                    "gap {gap_mm} mm, {}, box collider {as_box}: kicked to {v:.4} m/s",
                    p.name
                );
            }
        }
    }
}

#[test]
fn sphere_that_does_hit_the_edge_is_still_deflected() {
    // Overlap of 5 mm with the edge: a real collision must still happen.
    for p in profiles() {
        let v = horizontal_speed(&graze_world(-5e-3, false), &p);
        assert!(v > 0.05, "{}: real edge hit gave only {v:.4} m/s", p.name);
    }
}

#[test]
fn box_sliding_past_a_wall_with_a_gap_keeps_its_line() {
    // A box sliding at 2 m/s along +X past a static wall corner 0.5 mm to its side.
    for p in profiles() {
        let half = V3::new(0.05, 0.05, 0.05);
        let w = world(
            g_earth(),
            vec![
                fixed_box(
                    "floor",
                    V3::new(5.0, 5.0, 0.05),
                    Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
                    0.0,
                    0.0,
                ),
                fixed_mesh(
                    "wall",
                    box_mesh(V3::new(0.2, 0.05, 0.1)),
                    Pose::from_translation(V3::new(0.5, 0.1 + 5e-4, 0.1)),
                    0.5,
                    0.0,
                ),
                dyn_box(
                    "slider",
                    half,
                    1.0,
                    Pose::from_translation(V3::new(0.0, 0.0, 0.05)),
                    0.0,
                    0.0,
                ),
            ],
        );
        let mut e = Engine::new(&w, &p).expect("engine");
        e.set_velocity(2, V3::new(2.0, 0.0, 0.0), V3::ZERO);
        let steps = (0.6 / p.dt).round() as usize;
        for _ in 0..steps {
            e.step(&[]);
        }
        let pose = e.pose(2);
        assert!(
            pose.translation.x > 1.0,
            "{}: {:?}",
            p.name,
            pose.translation
        );
        assert!(
            pose.translation.y.abs() < 1e-4,
            "{}: pushed sideways to y = {:.2e}",
            p.name,
            pose.translation.y
        );
    }
}

#[test]
fn resting_contact_stays_quiet_with_the_gate() {
    for p in profiles() {
        let mut p = p;
        p.can_sleep = false;
        let w = world(
            g_earth(),
            vec![
                fixed_mesh(
                    "floor",
                    box_mesh(V3::new(5.0, 5.0, 0.05)),
                    Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
                    0.6,
                    0.0,
                ),
                dyn_box(
                    "box",
                    V3::new(0.1, 0.15, 0.05),
                    1.0,
                    Pose::from_translation(V3::new(0.0, 0.0, 0.05)),
                    0.6,
                    0.0,
                ),
            ],
        );
        let mut e = Engine::new(&w, &p).expect("engine");
        let steps = (2.0 / p.dt).round() as usize;
        let mut worst: f64 = 0.0;
        for k in 0..steps {
            e.step(&[]);
            if k > steps / 4 {
                worst = worst.max(e.linvel(1).length());
            }
        }
        let t = e.pose(1).translation;
        assert!(worst < 1e-3, "{}: resting jitter {worst:.2e} m/s", p.name);
        assert!(
            V3::new(t.x, t.y, 0.0).length() < 1e-4 && (t.z - 0.05).abs() < 2e-3,
            "{}: {t:?}",
            p.name
        );
    }
}

#[test]
fn ccd_still_stops_fast_small_bodies_at_thin_plates() {
    for p in profiles() {
        // Small fast sphere (CCD on) at 20 m/s onto a 4 mm plate.
        let w = world(
            g_earth(),
            vec![
                fixed_mesh(
                    "plate",
                    box_mesh(V3::new(0.5, 0.5, 0.002)),
                    Pose::from_translation(V3::new(0.0, 0.0, 0.5)),
                    0.5,
                    0.0,
                ),
                dyn_sphere(
                    "pellet",
                    0.008,
                    0.01,
                    Pose::from_translation(V3::new(0.0, 0.0, 1.0)),
                    0.5,
                    0.0,
                ),
            ],
        );
        let mut e = Engine::new(&w, &p).expect("engine");
        e.set_velocity(1, V3::new(0.0, 0.0, -20.0), V3::ZERO);
        let steps = (0.5 / p.dt).round() as usize;
        for _ in 0..steps {
            e.step(&[]);
        }
        let z = e.pose(1).translation.z;
        assert!(z > 0.5, "{}: pellet tunnelled to z = {z}", p.name);

        // Thin dynamic plate dropped flat from 2 m onto the floor.
        let w = world(
            g_earth(),
            vec![
                fixed_mesh(
                    "floor",
                    box_mesh(V3::new(5.0, 5.0, 0.05)),
                    Pose::from_translation(V3::new(0.0, 0.0, -0.05)),
                    0.5,
                    0.0,
                ),
                dyn_box(
                    "sheet",
                    V3::new(0.15, 0.1, 0.003),
                    0.2,
                    Pose::from_translation(V3::new(0.0, 0.0, 2.0)),
                    0.5,
                    0.0,
                ),
            ],
        );
        let mut e = Engine::new(&w, &p).expect("engine");
        let steps = (1.5 / p.dt).round() as usize;
        for _ in 0..steps {
            e.step(&[]);
        }
        let z = e.pose(1).translation.z;
        assert!(
            (0.0..0.05).contains(&z),
            "{}: sheet ended at z = {z}",
            p.name
        );
    }
}
