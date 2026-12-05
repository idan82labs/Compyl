use forma_soft::coupling::NoRigid;
use forma_soft::material::Fabric;
use forma_soft::mesh::{ClothMesh, Frame};
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::{Params, SoftWorld};
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let sub: usize = a[1].parse().unwrap();
    let tethers = a[2] == "1";
    let fab = Fabric::cotton();
    let mesh = ClothMesh::grid(0.6, 0.4, 25, 17, Frame::horizontal([0.0, 0.0, 1.0]));
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &mesh,
        &fab,
        &ClothOptions {
            aero: false,
            ..Default::default()
        },
    );
    for i in mesh.select(|uv| uv[0] < 1e-9) {
        b.pin(i as usize);
    }
    if tethers {
        b.tethers(0, 1.0);
    }
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            substeps: sub,
            air_density: 0.0,
            ..Default::default()
        },
    );
    let mut prev = w.energy().total();
    let mut worst: f64 = 0.0;
    let mut nrise = 0;
    for _ in 0..90 {
        w.step(1.0 / 30.0, &mut NoRigid);
        let e = w.energy().total();
        if e > prev {
            nrise += 1;
        }
        worst = worst.max(e - prev);
        prev = e;
    }
    let e = w.energy();
    println!("substeps {sub} tethers {tethers}: worst rise {worst:.3e} J, frames with a rise {nrise}/90, end KE {:.2e} elastic {:.2e}", e.kinetic, e.elastic);
}
