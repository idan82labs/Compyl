use forma_soft::coupling::NoRigid;
use forma_soft::material::Solid;
use forma_soft::mesh::TetMesh;
use forma_soft::model::SceneBuilder;
use forma_soft::{Params, SoftWorld};
fn main() {
    let mut b = SceneBuilder::new();
    let m = TetMesh::block([0.0; 3], [0.2, 0.1, 0.1], [4, 2, 2]);
    b.add_solid(&m, &Solid::foam(), "t");
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            gravity: [0.0; 3],
            air_density: 0.0,
            substeps: 1,
            frozen_gradients: std::env::var("FROZEN").map(|v| v == "1").unwrap_or(true),
            ..Default::default()
        },
    );
    println!(
        "tets {} colours {}",
        w.model.tets.len(),
        w.model.tets.colors.len()
    );
    for s in 0..6 {
        w.step(1.0 / 600.0, &mut NoRigid);
        let mut md: f64 = 0.0;
        for i in 0..w.model.n() {
            md = md.max((w.model.x.get(i) - w.model.rest[i]).norm());
        }
        println!(
            "substep {s}: max disp {md:.3e} elastic {:.3e}",
            w.energy().elastic
        );
    }
}
