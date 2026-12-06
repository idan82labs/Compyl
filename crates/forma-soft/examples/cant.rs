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
    let (n, sub, it, scale): (usize, usize, usize, f64) = (
        a[1].parse().unwrap(),
        a[2].parse().unwrap(),
        a[3].parse().unwrap(),
        a[4].parse().unwrap(),
    );
    let fab = Fabric::cotton();
    let c = fab.bending_length_u(9.80665);
    let l = 0.7 * c;
    // scale lengths: L→ s·L requires B→ s³·B for the same δ/L
    let mut f = fab;
    f.bend_u *= scale.powi(3);
    f.bend_v *= scale.powi(3);
    if std::env::var("NODAMP").is_ok() {
        f.bend_damping_ratio = 0.0;
        f.membrane_damping_ratio = 0.0;
    }
    let l = l * scale;
    let dx = l / n as f64;
    let total = l + dx;
    let width = 0.4 * l;
    let nv = ((width / dx).round() as usize).max(2) + 1;
    let mesh = ClothMesh::grid(total, width, n + 2, nv, Frame::horizontal([0.0, 0.0, 1.0]));
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &mesh,
        &f,
        &ClothOptions {
            aero: false,
            long_range: None,
            ..Default::default()
        },
    );
    for i in mesh.select(|uv| uv[0] < dx + 1e-12) {
        b.pin(i as usize);
    }
    let tip = mesh.select(|uv| uv[0] > total - 1e-12);
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            substeps: sub,
            iterations: it,
            air_density: 0.0,
            warm_start: std::env::var("WARM").is_ok(),
            ..Default::default()
        },
    );
    let exact = f.areal_density * 9.80665 * l.powi(4) / (8.0 * f.bend_u);
    for fr in 0..300 {
        w.step(1.0 / 30.0, &mut NoRigid);
        if fr % 60 == 59 {
            let d = tip
                .iter()
                .map(|&i| 1.0 - w.model.x.get(i as usize).z)
                .sum::<f64>()
                / tip.len() as f64;
            print!("{:+.1}% ", 100.0 * (d - exact) / exact);
        }
    }
    println!(
        " [n {n} sub {sub} it {it} scale {scale}] exact {exact:.3e} δ/L {:.3}",
        exact / l
    );
}
