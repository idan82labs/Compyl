//! First mismatch between the GPU kernels and the f32 CPU shadow, one substep at a time.
//!   FORMA_SOFT_ALLOW_SOFTWARE_GPU=1 cargo run --release -p forma-soft --features gpu --example gpu_diff
use forma_soft::coupling::NoRigid;
use forma_soft::gpu::{GpuObstacles, GpuSoft};
use forma_soft::material::Fabric;
use forma_soft::scenes;

fn main() {
    let fab = Fabric::cotton();
    let mut cpu = scenes::drape_sphere::<f32>(41, &fab, false);
    cpu.world.params.air_density = 0.0;
    cpu.world.params.momentum_projection = false;
    let ns = cpu.world.params.substeps;
    let h = 1.0 / 30.0 / ns as f64;
    cpu.world.params.substeps = 1;
    let obstacles = GpuObstacles {
        sphere: Some(([0.0, 0.0, 0.3], 0.3, 0.4, 0.3)),
        plane: Some((0.0, 0.5, 0.4)),
    };
    let mut gpu =
        GpuSoft::new(&cpu.world.model, &cpu.world.params, obstacles, true).expect("adapter");
    for s in 0..(ns * 10) {
        let before: Vec<_> = cpu.world.model.positions();
        cpu.world.step(h, &mut NoRigid);
        gpu.step(h).expect("gpu step");
        let g = gpu.positions().expect("readback");
        let c = cpu.world.model.positions();
        let bad: Vec<usize> = (0..c.len())
            .filter(|&i| {
                g[i].x.to_bits() != c[i].x.to_bits()
                    || g[i].y.to_bits() != c[i].y.to_bits()
                    || g[i].z.to_bits() != c[i].z.to_bits()
            })
            .collect();
        if !bad.is_empty() {
            println!("substep {s}: {} particles differ", bad.len());
            for &i in bad.iter().take(6) {
                let p = before[i];
                let d = ((p.x * p.x + p.y * p.y + (p.z - 0.3) * (p.z - 0.3)).sqrt()) - 0.3;
                println!(
                    "  particle {i}: cpu {:?} gpu {:?} | before {:?}, sphere distance before {d:.3e}, z before {:.3e}",
                    c[i], g[i], p, p.z
                );
            }
            return;
        }
    }
    println!("bit-identical for {} substeps", ns * 10);
}
