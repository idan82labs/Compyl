//! Determinism: identical bytes for identical inputs, independent of the thread count
//! (1, 2, 4 threads), in f64 and in f32, with self-collision and obstacles on.
use forma_soft::material::Fabric;
use forma_soft::metrics::hash_positions;
use forma_soft::real::Real;
use forma_soft::scenes;

fn run<R: Real>(threads: usize) -> u64 {
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(threads)
        .build()
        .expect("thread pool");
    pool.install(|| {
        let mut s = scenes::drape_sphere::<R>(41, &Fabric::cotton(), true);
        for _ in 0..30 {
            s.step();
        }
        hash_positions(&s.world.model.positions())
    })
}

#[test]
fn gate_determinism_bitwise_identical_across_threads_and_repeats_f64() {
    let a = run::<f64>(1);
    let b = run::<f64>(4);
    let c = run::<f64>(2);
    let d = run::<f64>(4);
    println!("f64 hashes: 1t {a:016x} 4t {b:016x} 2t {c:016x} 4t-again {d:016x}");
    assert_eq!(a, b);
    assert_eq!(a, c);
    assert_eq!(b, d);
}

#[test]
fn gate_determinism_bitwise_identical_across_threads_f32() {
    let a = run::<f32>(1);
    let b = run::<f32>(4);
    println!("f32 hashes: 1t {a:016x} 4t {b:016x}");
    assert_eq!(a, b);
}
