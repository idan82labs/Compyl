#![expect(
    clippy::unwrap_used,
    reason = "measurement example: panics on malformed arguments"
)]
use forma_soft::coupling::NoRigid;
use forma_soft::material::Fabric;
use forma_soft::mesh::{ClothMesh, Frame};
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::{Params, SoftWorld};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let (sub, it, secs): (usize, usize, f64) = (
        a[1].parse().unwrap(),
        a[2].parse().unwrap(),
        a[3].parse().unwrap(),
    );
    let fab = Fabric::cotton();
    let (w, l) = (0.1, 1.0);
    let mesh = ClothMesh::grid(w, l, 9, 41, Frame::vertical([0.0, 0.0, 2.0]));
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &mesh,
        &fab,
        &ClothOptions {
            aero: false,
            ..Default::default()
        },
    );
    for i in mesh.select(|uv| uv[1] < 1e-9) {
        b.pin(i as usize);
    }
    let bottom = mesh.select(|uv| uv[1] > l - 1e-9);
    let mut world: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            substeps: sub,
            iterations: it,
            air_density: 0.0,
            settle_damping: 5.0,
            ..Default::default()
        },
    );
    let exact = fab.areal_density * 9.80665 / (2.0 * fab.stretch_v);
    let t = std::time::Instant::now();
    let frames = (secs * 30.0) as usize;
    for f in 0..frames {
        world.step(1.0 / 30.0, &mut NoRigid);
        if f % 30 == 29 {
            let d = bottom
                .iter()
                .map(|&i| (2.0 - l) - world.model.x.get(i as usize).z)
                .sum::<f64>()
                / bottom.len() as f64;
            print!("{:+.2}% ", 100.0 * (d - exact) / exact);
        }
    }
    println!(
        " [cotton 9x41 sub {sub} it {it}] {:.1}s wall",
        t.elapsed().as_secs_f64()
    );
}
