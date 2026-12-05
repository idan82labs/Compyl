//! Throughput (printed, not gated). Run in release for meaningful numbers:
//! `cargo test -p forma-world --release --test sim_throughput -- --nocapture`.

mod sim_common;

use std::time::Instant;

use forma_world::math::{Pose, V3};
use forma_world::rng::Rng;
use forma_world::sim::engine::{Engine, SimProfile};
use forma_world::sim::ensemble::{ensemble, EnsembleOptions};
use forma_world::sim::run::{simulate, SimOptions};
use forma_world::types::World;
use sim_common::{dyn_box, fixed_box, g_earth, world};

/// Ground + 5 boxes dropped into a pile (R4's "5-body scene").
fn five_body(seed: u64) -> World {
    let mut rng = Rng::new(seed);
    let mut bodies = vec![fixed_box(
        "ground",
        V3::new(20.0, 20.0, 0.5),
        Pose::from_translation(V3::new(0.0, 0.0, -0.5)),
        0.6,
        0.1,
    )];
    for i in 0..5 {
        bodies.push(dyn_box(
            &format!("box{i}"),
            V3::splat(0.25),
            1.0,
            Pose::from_translation(V3::new(
                rng.range(-0.75, 0.75),
                rng.range(-0.75, 0.75),
                1.0 + 0.6 * i as f64,
            )),
            0.6,
            0.1,
        ));
    }
    world(g_earth(), bodies)
}

#[test]
fn throughput_report() {
    let build = if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    };
    for prof in [SimProfile::fast(), SimProfile::accurate()] {
        let mut e = Engine::new(&five_body(1), &prof).expect("engine");
        let n = (5.0 / prof.dt).round() as usize;
        let t = Instant::now();
        for _ in 0..n {
            e.step(&[]);
        }
        let s = t.elapsed().as_secs_f64();
        println!(
            "THROUGHPUT [{build}] 5-body, {}: {n} steps in {:.1} ms = {:.0} steps/s",
            prof.label(),
            s * 1e3,
            n as f64 / s
        );
    }
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get());
    let opts = SimOptions {
        duration: 5.0,
        fps: 24.0,
        profile: SimProfile::fast(),
        contact_events: false,
        ..SimOptions::default()
    };
    let t = Instant::now();
    std::thread::scope(|s| {
        for tid in 0..threads {
            let opts = &opts;
            s.spawn(move || {
                let mut i = tid;
                while i < 64 {
                    let _ = simulate(&five_body(1000 + i as u64), opts).expect("simulate");
                    i += threads;
                }
            });
        }
    });
    println!(
        "THROUGHPUT [{build}] 64 rollouts x 5 s, 5-body, fast, {threads} threads: {:.1} ms wall",
        t.elapsed().as_secs_f64() * 1e3
    );
    let t = Instant::now();
    let rep = ensemble(&five_body(1), &EnsembleOptions::default()).expect("ensemble");
    println!(
        "THROUGHPUT [{build}] ensemble() 64 settle rollouts (<= 5 s, stops when asleep), 5-body: {:.1} ms wall, n={}",
        t.elapsed().as_secs_f64() * 1e3,
        rep.n
    );
}
