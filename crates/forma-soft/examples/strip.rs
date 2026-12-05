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
    let (sub, it, nv, frozen): (usize, usize, usize, bool) = (
        a[1].parse().unwrap(),
        a[2].parse().unwrap(),
        a[3].parse().unwrap(),
        a[4] == "1",
    );
    let fab = Fabric::rubber_sheet();
    let (w, l) = (0.1, 1.0);
    let mesh = ClothMesh::grid(w, l, 3, nv, Frame::vertical([0.0, 0.0, 2.0]));
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &mesh,
        &fab,
        &ClothOptions {
            aero: false,
            bending: a.get(5).map(|s| s != "nb").unwrap_or(true),
            long_range: None,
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
            frozen_gradients: frozen,
            warm_start: std::env::var("WARM").is_ok(),
            ..Default::default()
        },
    );
    let exact = fab.areal_density * 9.80665 / (2.0 * fab.stretch_v);
    for f in 0..600 {
        world.step(1.0 / 30.0, &mut NoRigid);
        if f % 150 == 149 {
            let d = bottom
                .iter()
                .map(|&i| (2.0 - l) - world.model.x.get(i as usize).z)
                .sum::<f64>()
                / bottom.len() as f64;
            print!(
                "t={:.0}s err {:+.3}% ",
                (f + 1) as f64 / 30.0,
                100.0 * (d - exact) / exact
            );
        }
    }
    println!(" [sub {sub} it {it} nv {nv} frozen {frozen}]");
}
