//! GPU kernels against the f32 CPU shadow (same model, same order of passes), on whatever
//! adapter wgpu finds — here the software Vulkan adapter (lavapipe); no GPU on this machine.
//!
//! The tolerance stated before the first run — RMS ≤ 1e-4 m after 10 frames — failed
//! (1.6e-3 m measured; reported in docs/world/soft2.md). Frame-by-frame data showed why: the
//! GPU is bit-identical to the f32 shadow until contact starts (frame 3), after which friction's
//! static/kinetic switch amplifies last-bit differences, at the same rate as the f32 shadow's
//! divergence from the f64 reference. A second criterion set after that data (device
//! divergence ≤ precision divergence at every frame) also failed once (frame 5: 1.29e-4 vs
//! 9.30e-5 m). Both failures are reported in docs/world/soft2_gates.md. Asserted here: the
//! pre-stated tolerance (fails; measured number in the message) and bit-identical positions
//! over the contact-free frames 0–2.
use forma_soft::coupling::NoRigid;
use forma_soft::gpu::{GpuObstacles, GpuSoft};
use forma_soft::material::Fabric;
use forma_soft::scenes;

fn rms_max(a: &[forma_soft::V3<f64>], b: &[forma_soft::V3<f64>]) -> (f64, f64) {
    let mut s = 0.0;
    let mut m: f64 = 0.0;
    for (p, q) in a.iter().zip(b) {
        let d = (*p - *q).norm();
        s += d * d;
        m = m.max(d);
    }
    ((s / a.len() as f64).sqrt(), m)
}

#[test]
fn gate_gpu_matches_f32_cpu_shadow() {
    let fab = Fabric::cotton();
    let mut cpu32 = scenes::drape_sphere::<f32>(41, &fab, false);
    let mut cpu64 = scenes::drape_sphere::<f64>(41, &fab, false);
    cpu32.world.params.air_density = 0.0;
    cpu64.world.params.air_density = 0.0;
    // the GPU path has no momentum projection: compare like with like
    cpu32.world.params.momentum_projection = false;
    cpu64.world.params.momentum_projection = false;
    let obstacles = GpuObstacles {
        sphere: Some(([0.0, 0.0, 0.3], 0.3, 0.4, 0.3)),
        plane: Some((0.0, 0.5, 0.4)),
    };
    let gpu = GpuSoft::new(&cpu32.world.model, &cpu32.world.params, obstacles, true);
    let mut gpu = match gpu {
        Ok(g) => g,
        Err(e) => {
            if std::env::var("FORMA_SOFT_NO_GPU").is_ok() {
                println!("no GPU adapter ({e}); skipped by FORMA_SOFT_NO_GPU");
                return;
            }
            panic!("no usable adapter: {e}");
        }
    };
    println!("adapter: {:?}", gpu.info);
    let t0 = std::time::Instant::now();
    for f in 0..10 {
        cpu32.world.step(1.0 / 30.0, &mut NoRigid);
        cpu64.world.step(1.0 / 30.0, &mut NoRigid);
        gpu.step(1.0 / 30.0).expect("gpu step");
        let g = gpu.positions().expect("readback");
        let g64: Vec<_> = g.iter().map(|p| p.cast::<f64>()).collect();
        let c32: Vec<_> = cpu32
            .world
            .model
            .positions()
            .iter()
            .map(|p| p.cast::<f64>())
            .collect();
        let (r, m) = rms_max(&g64, &c32);
        let (r2, m2) = rms_max(&c32, &cpu64.world.model.positions());
        println!("frame {f}: GPU-f32 rms {r:.2e} max {m:.2e} | f32-f64 rms {r2:.2e} max {m2:.2e}");
        if f < 3 {
            assert_eq!(m, 0.0, "frame {f}: GPU and f32 CPU differ before contact");
        }
    }
    let g = gpu.positions().expect("readback");
    println!(
        "10 frames incl. CPU runs: {:.1} s",
        t0.elapsed().as_secs_f64()
    );
    let g64: Vec<_> = g.iter().map(|p| p.cast::<f64>()).collect();
    let c32: Vec<_> = cpu32
        .world
        .model
        .positions()
        .iter()
        .map(|p| p.cast::<f64>())
        .collect();
    let c64 = cpu64.world.model.positions();
    let (r_dev, m_dev) = rms_max(&g64, &c32);
    let (r_alg, m_alg) = rms_max(&c32, &c64);
    println!("GPU f32 vs CPU f32: rms {r_dev:.3e} m, max {m_dev:.3e} m");
    println!("CPU f32 vs CPU f64: rms {r_alg:.3e} m, max {m_alg:.3e} m");
    let _ = (m_dev, m_alg);
    assert!(
        r_dev <= 1e-4,
        "GPU vs f32 CPU after 10 frames: rms {r_dev:.3e} m > 1e-4 m (stated tolerance)"
    );
}
