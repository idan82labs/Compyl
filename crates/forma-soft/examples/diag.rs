use forma_soft::coupling::NoRigid;
use forma_soft::material::Fabric;
use forma_soft::mesh::{ClothMesh, Frame};
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::{Params, SoftWorld};
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let substeps: usize = args[1].parse().unwrap_or(10);
    let damp = args[2] == "1";
    let no_shear = args[3] == "1";
    let bending = args[4] == "1";
    let frozen = args[5] == "1";
    let mut f = Fabric::cotton();
    if !damp {
        f.bend_damping_ratio = 0.0;
        f.membrane_damping_ratio = 0.0;
    }
    if no_shear {
        f.shear = 1e-9;
    }
    let mesh = ClothMesh::grid(0.6, 0.6, 31, 31, Frame::horizontal([0.0, 0.0, 1.0]));
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &mesh,
        &f,
        &ClothOptions {
            aero: false,
            bending,
            ..Default::default()
        },
    );
    for i in mesh.select(|uv| uv[0] < 1e-9 && (uv[1] < 1e-9 || uv[1] > 0.6 - 1e-9)) {
        b.pin(i as usize);
    }
    if args.get(6).map(|s| s == "1").unwrap_or(false) {
        b.tethers(0, 1.0);
    }
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            substeps,
            air_density: 0.0,
            frozen_gradients: frozen,
            ..Default::default()
        },
    );
    for fr in 0..15 {
        w.step(1.0 / 30.0, &mut NoRigid);
        let m = &w.model;
        let mut e: f64 = 0.0;
        let mut sh: f64 = 0.0;
        for c in &m.membranes.items {
            let p = [
                m.x.get(c.v[0] as usize),
                m.x.get(c.v[1] as usize),
                m.x.get(c.v[2] as usize),
            ];
            let f0 = p[0] * c.c[0][0] + p[1] * c.c[1][0] + p[2] * c.c[2][0];
            let f1 = p[0] * c.c[0][1] + p[1] * c.c[1][1] + p[2] * c.c[2][1];
            e = e.max(f0.norm() - 1.0).max(f1.norm() - 1.0);
            sh = sh.max((f0.dot(f1) / (f0.norm() * f1.norm())).abs());
        }
        print!("{fr}:{e:.2e}/{sh:.2} ");
    }
    println!();
}
