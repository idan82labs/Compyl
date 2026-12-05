use forma_soft::coupling::NoRigid;
use forma_soft::material::Solid;
use forma_soft::mesh::TetMesh;
use forma_soft::model::SceneBuilder;
use forma_soft::{Params, SoftWorld};
fn main() {
    let mode = std::env::args().nth(1).unwrap_or_default();
    let mut b = SceneBuilder::new();
    b.add_solid(
        &TetMesh::block([0.0; 3], [0.2, 0.1, 0.1], [4, 2, 2]),
        &(if std::env::var("FOAM").is_ok() {
            Solid::foam()
        } else if std::env::var("NU").is_ok() {
            Solid {
                poisson: std::env::var("NU").unwrap().parse().unwrap(),
                ..Solid::rubber()
            }
        } else {
            Solid::rubber()
        }),
        "block",
    );
    let g = if mode == "g" {
        [0.0, 0.0, -9.80665]
    } else {
        [0.0; 3]
    };
    if mode == "g" {
        for i in 0..b.pos.len() {
            if b.pos[i][0] < 1e-9 {
                b.pin(i);
            }
        }
    }
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            gravity: g,
            air_density: 0.0,
            substeps: std::env::var("SUB")
                .ok()
                .and_then(|s| s.parse().ok())
                .unwrap_or(20),
            solid_sweeps: std::env::var("SW")
                .ok()
                .and_then(|s| s.parse().ok())
                .unwrap_or(1),
            frozen_gradients: std::env::var("FROZEN").map(|v| v == "1").unwrap_or(true),
            ..Default::default()
        },
    );
    if mode == "spin" {
        for i in 0..w.model.n() {
            let x = w.model.x.get(i);
            w.model.v[i] = forma_soft::V3::new(-(x.y - 0.05), x.x - 0.1, 0.0) * 2.0;
        }
    }
    for f in 0..30 {
        w.step(1.0 / 30.0, &mut NoRigid);
        let e = w.energy();
        if f % 5 == 0 {
            println!(
                "{mode} frame {f}: KE {:.4e} elastic {:.4e} grav {:.4e}",
                e.kinetic, e.elastic, e.gravity
            );
        }
    }
}
