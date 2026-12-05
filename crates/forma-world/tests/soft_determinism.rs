//! Bit-identical soft runs: repeated, on concurrent threads, across checkpoint/restore, and an
//! empty soft scene leaves the rigid simulation untouched.

mod sim_common;
mod soft_common;

use forma_world::math::{Pose, Quat, V3};
use forma_world::rng::Rng;
use forma_world::sim::run::{simulate, SimOptions};
use forma_world::sim::soft::{simulate_soft, SoftOptions, SoftSim};
use forma_world::types::{Trajectory, World};
use forma_world::world::soft::{ClothSpec, Fidelity, Pin, PinAt, RopeSpec, SoftScene};
use sim_common::{dyn_box, dyn_sphere, fixed_box, g_earth, world};
use soft_common::opts;

fn eat(h: &mut u64, x: f64) {
    for b in x.to_bits().to_le_bytes() {
        *h ^= u64::from(b);
        *h = h.wrapping_mul(0x0100_0000_01b3);
    }
}

fn hash_points(h: &mut u64, xs: &[V3]) {
    for p in xs {
        eat(h, p.x);
        eat(h, p.y);
        eat(h, p.z);
    }
}

fn hash_traj(h: &mut u64, t: &Trajectory) {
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
                eat(h, x);
            }
        }
    }
}

/// A cloth falling on a box and a ball, a rope hanging a weight, wind and air on.
fn scene() -> (World, SoftScene) {
    let mut w = world(
        g_earth(),
        vec![
            fixed_box(
                "ground",
                V3::new(2.0, 2.0, 0.5),
                Pose::from_translation(V3::new(0.0, 0.0, -0.5)),
                0.6,
                0.0,
            ),
            dyn_box(
                "crate",
                V3::splat(0.1),
                1.0,
                Pose::from_translation(V3::new(0.0, 0.0, 0.1)),
                0.6,
                0.0,
            ),
            dyn_sphere(
                "ball",
                0.08,
                0.5,
                Pose::from_translation(V3::new(0.5, 0.0, 0.4)),
                0.5,
                0.0,
            ),
        ],
    );
    w.rules.air_density = 1.225;
    w.rules.wind = V3::new(1.0, 0.5, 0.0);
    let mut s = SoftScene::new();
    s.add_cloth(ClothSpec::horizontal(
        "sheet",
        V3::new(0.05, 0.0, 0.35),
        [0.4, 0.4],
        V3::Z,
        "silk",
    ))
    .expect("cloth");
    s.add_rope(
        RopeSpec::new(
            "cord",
            vec![V3::new(0.5, 0.0, 1.0), V3::new(0.5, 0.0, 0.48)],
            "nylon_rope",
        )
        .pin(Pin::world(PinAt::Start))
        .pin(Pin::body(PinAt::End, "ball")),
    )
    .expect("rope");
    (w, s)
}

fn run_hash(t_end: f64) -> u64 {
    let (w, s) = scene();
    let mut sim = SoftSim::new(&w, &s, &opts(&w, Fidelity::Proof, t_end)).expect("sim");
    let mut h = 0xcbf2_9ce4_8422_2325;
    while sim.time() < t_end {
        sim.step();
        for k in 0..sim.objects().len() {
            hash_points(&mut h, &sim.positions(k));
        }
    }
    h
}

#[test]
fn repeated_runs_are_bit_identical() {
    let a = run_hash(1.0);
    let b = run_hash(1.0);
    eprintln!("soft run hash {a:016x}");
    assert_eq!(a, b);
}

#[test]
fn concurrent_threads_give_the_same_bits() {
    let solo = run_hash(1.0);
    let hs: Vec<u64> = std::thread::scope(|sc| {
        let jobs: Vec<_> = (0..4).map(|_| sc.spawn(|| run_hash(1.0))).collect();
        jobs.into_iter()
            .map(|j| j.join().expect("thread"))
            .collect()
    });
    eprintln!("solo {solo:016x}, threads {hs:016x?}");
    assert!(hs.iter().all(|h| *h == solo));
}

#[test]
fn checkpoint_restore_is_bit_identical() {
    let (w, s) = scene();
    let mut sim = SoftSim::new(&w, &s, &opts(&w, Fidelity::Proof, 1.0)).expect("sim");
    sim.run_until(0.5);
    let cp = sim.checkpoint();
    let finish = |sim: &mut SoftSim| {
        let mut h = 0xcbf2_9ce4_8422_2325;
        while sim.time() < 1.0 {
            sim.step();
            for k in 0..sim.objects().len() {
                hash_points(&mut h, &sim.positions(k));
            }
            for p in sim.poses() {
                eat(&mut h, p.translation.x);
                eat(&mut h, p.rotation.w);
            }
        }
        h
    };
    let first = finish(&mut sim);
    sim.restore(&cp);
    let second = finish(&mut sim);
    // And a fresh simulation straight through.
    let mut fresh = SoftSim::new(&w, &s, &opts(&w, Fidelity::Proof, 1.0)).expect("sim");
    fresh.run_until(0.5);
    let third = finish(&mut fresh);
    eprintln!("after checkpoint {first:016x}, restored {second:016x}, fresh {third:016x}");
    assert_eq!(first, second);
    assert_eq!(first, third);
}

/// The pile of `sim_determinism.rs`: an empty soft scene must leave it bit-identical.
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

#[test]
fn empty_soft_scene_is_bit_neutral() {
    let w = pile(42, 8);
    let mut so = SimOptions::for_world(&w);
    so.duration = 3.0;
    so.contact_events = false;
    let rigid = simulate(&w, &so).expect("rigid");
    let soft = simulate_soft(
        &w,
        &SoftScene::new(),
        &SoftOptions {
            sim: so,
            fidelity: Fidelity::Preview,
        },
    )
    .expect("soft");
    let (mut a, mut b) = (0xcbf2_9ce4_8422_2325u64, 0xcbf2_9ce4_8422_2325u64);
    hash_traj(&mut a, &rigid);
    hash_traj(&mut b, &soft.rigid);
    eprintln!("rigid {a:016x}, empty soft {b:016x}");
    assert_eq!(rigid.frames.len(), soft.rigid.frames.len());
    assert_eq!(a, b);
}
