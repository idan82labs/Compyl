//! Self-collision of a folding cloth, checked by the independent triangle–triangle test in
//! `soft_common` (Möller's interval test, brute force over box-overlapping pairs).
//!
//! Tolerances, fixed before the first run: zero intersecting non-adjacent triangle pairs on
//! every output frame with self-collision on; the same drop without self-collision must show
//! some (positive control of the checker on real data).

mod sim_common;
mod soft_common;

use forma_world::math::{Pose, V3};
use forma_world::sim::soft::simulate_soft;
use forma_world::sim::soft_lint;
use forma_world::world::soft::{ClothShape, ClothSpec, Fidelity, SoftScene};
use sim_common::{fixed_box, g_earth, world};
use soft_common::{intersecting_pairs, opts, tri_tri};

/// Worst number of intersecting pairs over the frames, its frame, and the lint's count there.
fn fold_drop(self_collision: bool) -> (usize, usize, usize) {
    let ground = fixed_box(
        "ground",
        V3::new(2.0, 2.0, 0.5),
        Pose::from_translation(V3::new(0.0, 0.0, -0.5)),
        0.6,
        0.0,
    );
    let w = world(g_earth(), vec![ground]);
    // A tall strip, tilted 20° from vertical, its lower edge just above the floor: it buckles
    // and folds onto itself as it falls.
    let tilt: f64 = 0.35;
    let corner = V3::new(-0.15, 0.0, 0.02);
    let u = V3::new(0.3, 0.0, 0.0);
    let v = V3::new(0.0, tilt.sin(), tilt.cos()) * 1.0;
    let mut spec = ClothSpec::new("strip", ClothShape::Rect { corner, u, v }, "cotton");
    spec.self_collision = self_collision;
    let mut scene = SoftScene::new();
    scene.add_cloth(spec).expect("cloth");
    let run = simulate_soft(&w, &scene, &opts(&w, Fidelity::Proof, 3.0)).expect("run");
    let tris = &run.objects[0].tris;
    let mut worst = (0, 0, 0);
    for (f, fr) in run.frames.iter().enumerate() {
        let (n, _) = intersecting_pairs(&fr.positions[0], tris);
        if n > worst.0 {
            worst = (
                n,
                f,
                soft_lint::self_intersections(&fr.positions[0], tris).0,
            );
        }
    }
    eprintln!(
        "fold (self={self_collision}): worst {} pairs at frame {} (lint counts {}), final low {:.4}",
        worst.0,
        worst.1,
        worst.2,
        run.frames.last().map_or(0.0, |f| f.positions[0].iter().map(|p| p.z).fold(f64::MAX, f64::min))
    );
    worst
}

#[test]
fn checker_known_cases() {
    let t = |a: [f64; 3], b: [f64; 3], c: [f64; 3]| [V3::from(a), V3::from(b), V3::from(c)];
    let base = t([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
    // Piercing.
    assert!(tri_tri(
        base,
        t([0.2, 0.2, -0.5], [0.2, 0.2, 0.5], [0.8, 0.8, 0.5])
    ));
    // Parallel, apart.
    assert!(!tri_tri(
        base,
        t([0.0, 0.0, 0.1], [1.0, 0.0, 0.1], [0.0, 1.0, 0.1])
    ));
    // Coplanar overlap and coplanar apart.
    assert!(tri_tri(
        base,
        t([0.2, 0.2, 0.0], [1.2, 0.2, 0.0], [0.2, 1.2, 0.0])
    ));
    assert!(!tri_tri(
        base,
        t([2.0, 2.0, 0.0], [3.0, 2.0, 0.0], [2.0, 3.0, 0.0])
    ));
    // Crossing the plane outside the triangle.
    assert!(!tri_tri(
        base,
        t([2.0, 2.0, -0.5], [2.0, 2.0, 0.5], [3.0, 3.0, 0.5])
    ));
    // A folded mesh: two layers 1 mm apart do not intersect; one pushed through does.
    let x = vec![
        V3::new(0.0, 0.0, 0.0),
        V3::new(1.0, 0.0, 0.0),
        V3::new(0.0, 1.0, 0.0),
        V3::new(0.1, 0.1, 0.001),
        V3::new(0.9, 0.1, 0.001),
        V3::new(0.1, 0.9, 0.001),
    ];
    let tris = [[0, 1, 2], [3, 4, 5]];
    assert_eq!(intersecting_pairs(&x, &tris).0, 0);
    let mut y = x;
    y[3].z = -0.2;
    assert_eq!(intersecting_pairs(&y, &tris).0, 1);
    assert_eq!(soft_lint::self_intersections(&y, &tris).0, 1);
}

#[test]
fn folded_cloth_does_not_pass_through_itself() {
    let (n, f, _) = fold_drop(true);
    assert_eq!(n, 0, "{n} intersecting pairs at frame {f}");
}

#[test]
fn without_self_collision_the_checker_finds_crossings() {
    let (n, _, _) = fold_drop(false);
    assert!(n > 0, "positive control found no crossing");
}
