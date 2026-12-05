//! Cloth carried by a kinematic tray: lifted 0.5 m (peak 1 m/s), then carried 1.82 m sideways
//! at walking pace (peak 1.4 m/s), with accelerations of 2 m/s² (below g and below μg, so a
//! real napkin stays on the tray). Checked at every step.
//!
//! Tolerances, fixed before the first run: no particle or triangle centroid deeper than 0.1 mm
//! inside the tray; no particle crossing from above the tray's top to below its bottom within
//! its footprint between two steps (tunnelling); every particle still over the tray at the end.

mod sim_common;
mod soft_common;

use forma_world::math::{Pose, V3};
use forma_world::sim::soft::SoftSim;
use forma_world::sim::soft_lint::{self, PENETRATION_LIMIT};
use forma_world::types::Trajectory;
use forma_world::world::soft::{ClothSpec, Fidelity, SoftScene};
use sim_common::{g_earth, kin_box, world};
use soft_common::{opts, surface_samples};

/// Distance along a trapezoid profile: accelerate `a` for `ta`, cruise, decelerate `a` for `ta`;
/// total time `total`.
fn trapezoid(t: f64, a: f64, ta: f64, total: f64) -> f64 {
    let v = a * ta;
    let cruise = total - 2.0 * ta;
    let t = t.clamp(0.0, total);
    if t < ta {
        0.5 * a * t * t
    } else if t < ta + cruise {
        0.5 * a * ta * ta + v * (t - ta)
    } else {
        let r = total - t;
        a * ta * ta + v * cruise - 0.5 * a * r * r
    }
}

fn tray_at(t: f64) -> V3 {
    let z = 0.5 + trapezoid(t, 2.0, 0.5, 1.0);
    let x = trapezoid(t - 1.0, 2.0, 0.7, 2.0);
    V3::new(x, 0.0, z)
}

#[test]
fn cloth_rides_a_moving_tray_without_tunnelling() {
    let half = V3::new(0.3, 0.3, 0.02);
    let tray = kin_box("tray", half, Pose::from_translation(tray_at(0.0)), 0.6);
    let w = world(g_earth(), vec![tray]);
    let mut scene = SoftScene::new();
    scene
        .add_cloth(
            ClothSpec::over_body(&w, "napkin", "tray", [0.4, 0.4], 0.005, "cotton").expect("spec"),
        )
        .expect("cloth");
    let fps = 240.0;
    let frames: Vec<Vec<Pose>> = (0..=(3.5 * fps) as usize)
        .map(|f| vec![Pose::from_translation(tray_at(f as f64 / fps))])
        .collect();
    let mut o = opts(&w, Fidelity::Preview, 3.5);
    o.sim.drives = Some(Trajectory {
        fps,
        names: vec!["tray".into()],
        frames,
        events: vec![],
        how: None,
    });
    let mut sim = SoftSim::new(&w, &scene, &o).expect("sim");
    let (mut pen, mut tunnels, mut worst_t) = (0.0f64, 0usize, 0.0);
    let mut prev = (sim.positions(0), sim.poses()[0].translation);
    while sim.time() < 3.5 {
        sim.step();
        let x = sim.positions(0);
        let pts = surface_samples(&x, &sim.objects()[0].tris);
        let d = soft_lint::penetration(&sim, &pts).0;
        let c = sim.poses()[0].translation;
        let inside = |p: V3, c: V3| (p.x - c.x).abs() < half.x && (p.y - c.y).abs() < half.y;
        for (p0, p1) in prev.0.iter().zip(&x) {
            if inside(*p0, prev.1)
                && inside(*p1, c)
                && p0.z >= prev.1.z + half.z
                && p1.z <= c.z - half.z
            {
                tunnels += 1;
            }
        }
        if d > pen {
            worst_t = sim.time();
        }
        pen = pen.max(d);
        prev = (x, c);
    }
    let c = sim.poses()[0].translation;
    let on_tray = sim
        .positions(0)
        .iter()
        .filter(|p| (p.x - c.x).abs() < half.x && (p.y - c.y).abs() < half.y && p.z > c.z + half.z)
        .count();
    let n = sim.objects()[0].settings.particles;
    eprintln!(
        "tray at x={:.3}: worst penetration {:.3} mm at t={worst_t:.3}, {tunnels} tunnelling crossings, {on_tray}/{n} particles on the tray at the end",
        c.x,
        pen * 1e3
    );
    assert!(pen <= PENETRATION_LIMIT, "penetration {pen}");
    assert_eq!(tunnels, 0);
    assert_eq!(on_tray, n);
}
