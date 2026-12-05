//! M15 prop consistency on rigid-body trajectories.

mod lint_common;

use forma_world::lint::{lint_props, LintOptions};
use forma_world::math::{Pose, V3};
use forma_world::types::{BodyKind, Report, Severity, Trajectory, World};
use lint_common::*;

const HALF: f64 = 0.2;

fn crate_world(g: V3) -> World {
    let mut w = world_with(g, 0.7, &standard());
    w.bodies.push(box_body(
        "crate",
        BodyKind::Dynamic,
        V3::splat(HALF),
        Pose::from_translation(V3::new(0.0, 0.0, HALF)),
        0.6,
        20.0,
    ));
    w
}

/// Trajectory of the crate centre `z(t)`/`y(t)` over `n` frames at 30 fps.
fn traj(n: usize, at: impl Fn(f64) -> V3) -> Trajectory {
    Trajectory {
        fps: FPS,
        names: vec!["crate".into()],
        frames: (0..n)
            .map(|f| vec![Pose::from_translation(at(f as f64 / FPS))])
            .collect(),
        events: Vec::new(),
        how: None,
    }
}

fn props(world: &World, t: &Trajectory) -> Report {
    lint_props(world, t, &LintOptions::default())
}

fn fall(g: V3, z0: f64) -> impl Fn(f64) -> V3 {
    move |t| V3::new(0.0, 0.0, z0) + g * (0.5 * t * t)
}

#[test]
fn translation_without_contact_fails() {
    let w = crate_world(earth());
    let r = props(&w, &traj(31, |t| V3::new(0.0, -t, 1.0)));
    let f = one(&r, "M15_TELEPORT");
    assert_eq!(f.severity, Severity::Fail, "\n{}", dump(&r));
    println!(
        "glide 1 m/s at 1 m -> {} {:.2} {} {:?}: {}",
        f.code, f.value, f.unit, f.severity, f.message
    );
}

#[test]
fn free_fall_passes_under_its_own_gravity() {
    for (name, world_g, fall_g, want) in [
        ("earth fall on earth", earth(), earth(), Severity::Pass),
        ("moon fall on moon", moon(), moon(), Severity::Pass),
        ("earth fall on moon", moon(), earth(), Severity::Fail),
    ] {
        let w = crate_world(world_g);
        // 0.5 s from 3 m: lands no lower than 1.77 m, well clear of the floor.
        let r = props(&w, &traj(16, fall(fall_g, 3.0)));
        assert_eq!(family(&r, "M15"), Some(want), "{name}\n{}", dump(&r));
        let f = r
            .findings
            .iter()
            .max_by_key(|f| f.severity)
            .expect("a finding");
        println!(
            "{name} -> {} {:?} {:.2} {}",
            f.code, f.severity, f.value, f.unit
        );
    }
}

#[test]
fn resting_on_the_floor_passes_and_hovering_fails() {
    let w = crate_world(earth());
    let rest = props(&w, &traj(31, |_| V3::new(0.0, 0.0, HALF)));
    assert_eq!(
        family(&rest, "M15"),
        Some(Severity::Pass),
        "\n{}",
        dump(&rest)
    );
    let hover = props(&w, &traj(31, |_| V3::new(0.0, 0.0, 1.0)));
    let f = one(&hover, "M15_UNSUPPORTED");
    assert_eq!(f.severity, Severity::Fail, "\n{}", dump(&hover));
    println!(
        "crate on floor -> {:?}; crate hovering at 0.8 m clearance -> {} {:?}: {}",
        family(&rest, "M15"),
        f.code,
        f.severity,
        f.message
    );
}
