//! Reproducibility: same seed → bit-identical trajectories; ensemble reports independent of
//! thread count.

mod sim_common;

use forma_world::math::{Pose, Quat, V3};
use forma_world::rng::Rng;
use forma_world::sim::engine::SimProfile;
use forma_world::sim::ensemble::{ensemble, perturbed_world, EnsembleOptions, Perturbation};
use forma_world::sim::run::{simulate, SimOptions};
use forma_world::types::{Trajectory, World};
use sim_common::{dyn_box, dyn_sphere, fixed_box, g_earth, incline, world};

/// A pile of boxes and balls dropped with seeded random poses (portable trig).
fn pile(seed: u64, n: usize) -> World {
    let mut rng = Rng::new(seed);
    let mut bodies = vec![fixed_box(
        "ground",
        V3::new(20.0, 20.0, 0.5),
        Pose::from_translation(V3::new(0.0, 0.0, -0.5)),
        0.6,
        0.1,
    )];
    for i in 0..n {
        let p = V3::new(
            rng.range(-1.0, 1.0),
            rng.range(-1.0, 1.0),
            0.5 + 0.6 * i as f64,
        );
        let (ax, ang) = (
            V3::new(
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
                rng.range(-1.0, 1.0),
            ),
            rng.range(0.0, 3.0),
        );
        let axis = ax.try_normalize().unwrap_or(V3::Z);
        let (s, c) = (libm::sin(0.5 * ang), libm::cos(0.5 * ang));
        let q = Quat::from_xyzw(axis.x * s, axis.y * s, axis.z * s, c).normalize();
        let pose = Pose::from_parts(p, q);
        bodies.push(if i % 3 == 2 {
            dyn_sphere(&format!("b{i}"), 0.2, 1.0, pose, 0.6, 0.1)
        } else {
            dyn_box(
                &format!("b{i}"),
                V3::new(0.25, 0.2, 0.15),
                1.5,
                pose,
                0.6,
                0.1,
            )
        });
    }
    world(g_earth(), bodies)
}

fn hash(t: &Trajectory) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mut eat = |x: f64| {
        for b in x.to_bits().to_le_bytes() {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    };
    for f in &t.frames {
        for p in f {
            for x in [
                p.translation.x,
                p.translation.y,
                p.translation.z,
                p.rotation.x,
                p.rotation.y,
                p.rotation.z,
                p.rotation.w,
            ] {
                eat(x);
            }
        }
    }
    for e in &t.events {
        eat(e.t);
        eat(e.impulse);
    }
    h
}

fn run(seed: u64) -> u64 {
    let opts = SimOptions {
        duration: 4.0,
        fps: 30.0,
        profile: SimProfile::fast(),
        seed,
        ..SimOptions::default()
    };
    hash(&simulate(&pile(seed, 12), &opts).expect("simulate"))
}

#[test]
fn same_seed_gives_bit_identical_trajectory() {
    let a = run(42);
    let b = run(42);
    let c = run(43);
    println!("trajectory hash seed42 = {a:016x}, repeat = {b:016x}, seed43 = {c:016x}");
    assert_eq!(a, b);
    assert_ne!(a, c);
    let threaded: Vec<u64> = std::thread::scope(|s| {
        let hs: Vec<_> = (0..4).map(|_| s.spawn(|| run(42))).collect();
        hs.into_iter().map(|h| h.join().expect("thread")).collect()
    });
    assert!(
        threaded.iter().all(|&h| h == a),
        "concurrent runs differ: {threaded:x?}"
    );
}

/// Scene with outcomes that are mixed across seeds: a block exactly at its tipping angle,
/// a ball on a gentle slope and a box resting flat.
fn near_threshold() -> World {
    let g = g_earth();
    let thc = (0.2f64 / 0.4).atan();
    let (q, n, _) = incline(g, thc);
    world(
        g,
        vec![
            fixed_box(
                "ramp",
                V3::new(3.0, 3.0, 0.5),
                Pose::from_parts(V3::ZERO, q),
                1.5,
                0.0,
            ),
            dyn_box(
                "block",
                V3::new(0.1, 0.1, 0.2),
                2.0,
                Pose::from_parts(n * 0.7, q),
                1.5,
                0.0,
            ),
            fixed_box(
                "floor",
                V3::new(20.0, 20.0, 0.5),
                Pose::from_translation(V3::new(0.0, 10.0, -3.0)),
                0.6,
                0.0,
            ),
            dyn_box(
                "crate",
                V3::splat(0.2),
                3.0,
                Pose::from_translation(V3::new(0.0, 10.0, -2.3)),
                0.6,
                0.0,
            ),
        ],
    )
}

#[test]
fn ensemble_report_is_independent_of_thread_count() {
    let w = near_threshold();
    let base = EnsembleOptions {
        n: 24,
        seed: 7,
        ..EnsembleOptions::default()
    };
    let reports: Vec<_> = [1usize, 2, 3, 8]
        .iter()
        .map(|&t| {
            ensemble(
                &w,
                &EnsembleOptions {
                    threads: t,
                    ..base.clone()
                },
            )
            .expect("ensemble")
        })
        .collect();
    for (t, r) in [1, 2, 3, 8].iter().zip(&reports) {
        println!("threads {t}: digest {:016x}", r.digest());
    }
    for r in &reports[1..] {
        assert_eq!(r, &reports[0]);
        assert_eq!(r.digest(), reports[0].digest());
    }
    let block = reports[0].body("block").expect("block");
    println!(
        "near-threshold block over 24 seeds: counts {:?} mixed {}",
        block.counts, block.mixed
    );
    // Same seed again → identical; another seed → a different report.
    let again = ensemble(
        &w,
        &EnsembleOptions {
            threads: 4,
            ..base.clone()
        },
    )
    .expect("ensemble");
    assert_eq!(again.digest(), reports[0].digest());
    let other = ensemble(&w, &EnsembleOptions { seed: 8, ..base }).expect("ensemble");
    assert_ne!(other.digest(), reports[0].digest());
}

#[test]
fn perturbation_streams_do_not_depend_on_call_order() {
    let w = near_threshold();
    let p = Perturbation::default();
    let a5 = perturbed_world(&w, 3, 5, &p).expect("perturb");
    for i in 0..5 {
        let _ = perturbed_world(&w, 3, i, &p).expect("perturb");
    }
    let b5 = perturbed_world(&w, 3, 5, &p).expect("perturb");
    for (x, y) in a5.bodies.iter().zip(&b5.bodies) {
        assert_eq!(x.rest.translation, y.rest.translation);
        assert_eq!(x.rest.rotation, y.rest.rotation);
        assert_eq!(x.material.friction.to_bits(), y.material.friction.to_bits());
        assert_eq!(x.mass.mass.to_bits(), y.mass.mass.to_bits());
    }
    // Perturbation::none() leaves the world unchanged.
    let z = perturbed_world(&w, 3, 5, &Perturbation::none()).expect("perturb");
    for (x, y) in z.bodies.iter().zip(&w.bodies) {
        assert_eq!(x.rest.translation, y.rest.translation);
        assert_eq!(x.material.friction, y.material.friction);
        assert_eq!(x.mass.com_local, y.mass.com_local);
    }
}
