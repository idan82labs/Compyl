//! Derivation checks of the discrete energies against continuum closed forms (not gates:
//! these fix no constant, they confirm the ones derived in the code).
use forma_soft::material::Fabric;
use forma_soft::mesh::{ClothMesh, Frame};
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::{Params, SoftWorld};

fn bend_energy_on_cylinder(n: usize, radius: f64, along_u: bool) -> (f64, f64) {
    let fab = Fabric::cotton();
    let (lu, lv) = (0.3, 0.2);
    let mesh = ClothMesh::grid(lu, lv, n, (n * 2) / 3 + 1, Frame::horizontal([0.0; 3]));
    let mut b = SceneBuilder::new();
    b.add_cloth(&mesh, &fab, &ClothOptions::default());
    // bend the rest mesh isometrically onto a cylinder
    for (p, uv) in b.pos.iter_mut().zip(mesh.uv.iter()) {
        let (s, t) = if along_u {
            (uv[0], uv[1])
        } else {
            (uv[1], uv[0])
        };
        let a = s / radius;
        let q = [radius * a.sin(), t, radius * (1.0 - a.cos())];
        *p = if along_u { q } else { [q[1], q[0], q[2]] };
    }
    let w: SoftWorld<f64> = SoftWorld::new(b.build(), Params::default());
    let mut e_bend = 0.0;
    for h in &w.model.hinges.items {
        let mut c = forma_soft::V3::<f64>::zero();
        for k in 0..4 {
            c += w.model.x.get(h.v[k] as usize) * h.k[k];
        }
        e_bend += 0.5 * c.norm2() / h.alpha;
    }
    let bb = if along_u { fab.bend_u } else { fab.bend_v };
    let exact = 0.5 * bb / (radius * radius) * lu * lv;
    (e_bend, exact)
}

#[test]
fn regress_quadratic_bending_matches_plate_energy_on_a_cylinder() {
    for &n in &[16usize, 31, 61] {
        for &u in &[true, false] {
            let (e, ex) = bend_energy_on_cylinder(n, 0.25, u);
            println!(
                "n={n} along_u={u}: discrete {e:.6e} exact {ex:.6e} ratio {:.4}",
                e / ex
            );
            // boundary edges carry no hinge: the deficit is O(1/n)
            let tol = 4.0 / n as f64;
            assert!(
                (e / ex - 1.0).abs() < tol,
                "ratio {} outside 1 ± {tol}",
                e / ex
            );
        }
    }
}
