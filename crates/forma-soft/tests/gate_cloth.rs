//! Cloth accuracy gates (tolerances fixed here before the runs):
//! * hanging strip, top edge held: bottom-edge extension within 0.5 % of ρ g L² / (2 k)
//!   (exact for this membrane model with ν = 0 at any strain) at three meshes, and the three
//!   meshes within a 0.5 % band of each other (resolution independence);
//! * cantilever strip under its own weight, small-deflection range (δ/L ≈ 4 %): tip
//!   deflection within 3 % of q L⁴ / (8 B) at each of three meshes (the brief's gate read as
//!   mesh independence, per the lead), with the error shrinking with resolution;
//! * Cusick drape of cotton (30 cm specimen clamped on an 18 cm disc): drape coefficient inside
//!   0.30–0.63, the measured range for cotton quoted by the engine's material table
//!   (`world/soft_materials.rs`: AJER review 29.8–56.9 %; Žunič Lojen 2007, 0.34–0.63).
use forma_soft::collide::{Geom, Obstacle, Pose};
use forma_soft::coupling::NoRigid;
use forma_soft::material::Fabric;
use forma_soft::mesh::{ClothMesh, Frame};
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::newton::NewtonOptions;
use forma_soft::real::V3;
use forma_soft::world::SleepParams;
use forma_soft::world::Solver;
use forma_soft::{Params, SoftWorld};

const G: f64 = 9.80665;
/// Reference quality for static gates: one Gauss–Seidel sweep per substep from λ = 0 has a
/// static bias that grows with resolution (measured +188 % on a 41-row strip at 40 × 1), so
/// static answers are computed with converged substeps (80 × 16) and settle-only damping
/// (stated in docs/world/soft2.md).
const REF_SUBSTEPS: usize = 80;
const REF_ITERATIONS: usize = 16;

/// The global solve used by the static gates (slice 2): backward Euler minimised by Newton
/// with the plate-bending triangles; XPBD is the labelled preview mode.
fn newton_params(substeps: usize) -> Params {
    Params {
        substeps,
        air_density: 0.0,
        solver: Solver::Newton(NewtonOptions::default()),
        ..Default::default()
    }
}

fn strip_extension(fab: &Fabric, nu: usize, nv: usize) -> f64 {
    let (w, l) = (0.1, 1.0);
    let mesh = ClothMesh::grid(w, l, nu, nv, Frame::vertical([0.0, 0.0, 2.0]));
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &mesh,
        fab,
        &ClothOptions {
            aero: false,
            ..Default::default()
        },
    );
    for i in mesh.select(|uv| uv[1] < 1e-9) {
        b.pin(i as usize);
    }
    let bottom = mesh.select(|uv| uv[1] > l - 1e-9);
    let mut world: SoftWorld<f64> = SoftWorld::new(b.build(), newton_params(1));
    for _ in 0..(3 * 30) {
        world.step(1.0 / 30.0, &mut NoRigid);
    }
    bottom
        .iter()
        .map(|&i| (2.0 - l) - world.model.x.get(i as usize).z)
        .sum::<f64>()
        / bottom.len() as f64
}

#[test]
fn gate_strip_static_stretch_matches_closed_form() {
    // Every mesh of both fabrics is held to the gate; all numbers print before the asserts so
    // an unmet case shows its measured value (cotton at 41 rows: not met, docs/world/soft2_gates.md).
    let mut failures = Vec::new();
    for fab in [Fabric::rubber_sheet(), Fabric::cotton()] {
        let exact = fab.areal_density * G * 1.0 / (2.0 * fab.stretch_v);
        let mut got = Vec::new();
        for (nu, nv) in [(3usize, 11usize), (5, 21), (9, 41)] {
            let d = strip_extension(&fab, nu, nv);
            let e = (d - exact) / exact;
            println!(
                "strip {} {nu}x{nv}: extension {:.4e} m, closed form {exact:.4e} m, error {:+.3} %",
                fab.name,
                d,
                100.0 * e
            );
            got.push(d);
            if e.abs() > 5e-3 {
                failures.push(format!("{} {nu}x{nv}: error {:+.3} %", fab.name, 100.0 * e));
            }
        }
        let band = (got.iter().cloned().fold(f64::MIN, f64::max)
            - got.iter().cloned().fold(f64::MAX, f64::min))
            / exact;
        println!("strip {}: resolution band {:.3} %", fab.name, 100.0 * band);
        if band > 5e-3 {
            failures.push(format!(
                "{}: resolution band {:.3} %",
                fab.name,
                100.0 * band
            ));
        }
    }
    assert!(failures.is_empty(), "strip gate not met: {failures:?}");
}

fn cantilever_tip(fab: &Fabric, n_free: usize, l: f64) -> (f64, f64) {
    let dx = l / n_free as f64;
    let total = l + dx;
    let width = 0.4 * l;
    let nv = ((width / dx).round() as usize).max(2) + 1;
    let mesh = ClothMesh::grid(
        total,
        width,
        n_free + 2,
        nv,
        Frame::horizontal([0.0, 0.0, 1.0]),
    );
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &mesh,
        fab,
        &ClothOptions {
            aero: false,
            ..Default::default()
        },
    );
    // clamp: the first two columns
    for i in mesh.select(|uv| uv[0] < dx + 1e-12) {
        b.pin(i as usize);
    }
    let tip = mesh.select(|uv| uv[0] > total - 1e-12);
    let mut world: SoftWorld<f64> = SoftWorld::new(b.build(), newton_params(4));
    for _ in 0..(2 * 30) {
        world.step(1.0 / 30.0, &mut NoRigid);
    }
    let d = tip
        .iter()
        .map(|&i| 1.0 - world.model.x.get(i as usize).z)
        .sum::<f64>()
        / tip.len() as f64;
    let q = fab.areal_density * G;
    (d, q * l.powi(4) / (8.0 * fab.bend_u))
}

#[test]
fn gate_cantilever_matches_beam_theory_in_small_deflection() {
    let mut failures = Vec::new();
    for fab in [Fabric::cotton(), Fabric::denim()] {
        let c = fab.bending_length_u(G);
        let l = 0.7 * c;
        let mut errs = Vec::new();
        for n in [8usize, 16, 32] {
            let (d, exact) = cantilever_tip(&fab, n, l);
            let e = (d - exact) / exact;
            println!(
                "cantilever {} n={n}: L={l:.4} m tip {d:.4e} m, beam theory {exact:.4e} m (δ/L {:.3}), error {:+.2} %",
                fab.name,
                exact / l,
                100.0 * e
            );
            errs.push(e);
        }
        // every resolution within the tolerance (mesh independence), not only the finest
        for (n, e) in [8, 16, 32].iter().zip(&errs) {
            if e.abs() > 0.03 {
                failures.push(format!("{} n={n}: error {:+.2} %", fab.name, 100.0 * e));
            }
        }
        if errs[2].abs() > errs[0].abs() + 1e-3 {
            failures.push(format!(
                "{}: error does not shrink with resolution",
                fab.name
            ));
        }
    }
    assert!(failures.is_empty(), "cantilever gate not met: {failures:?}");
}

/// Union area of the triangles projected on the XY plane, rasterised on a fine grid.
fn projected_area(pos: &[V3<f64>], tris: &[[u32; 3]], half: f64, res: usize) -> f64 {
    let cell = 2.0 * half / res as f64;
    let mut hit = vec![false; res * res];
    for t in tris {
        let p = [pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]];
        let lo = p[0].cmin(p[1]).cmin(p[2]);
        let hi = p[0].cmax(p[1]).cmax(p[2]);
        let i0 = (((lo.x + half) / cell).floor().max(0.0)) as usize;
        let i1 = (((hi.x + half) / cell).ceil() as usize).min(res);
        let j0 = (((lo.y + half) / cell).floor().max(0.0)) as usize;
        let j1 = (((hi.y + half) / cell).ceil() as usize).min(res);
        let edge = |a: V3<f64>, b: V3<f64>, x: f64, y: f64| {
            (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x)
        };
        for j in j0..j1 {
            for i in i0..i1 {
                let (x, y) = (
                    -half + (i as f64 + 0.5) * cell,
                    -half + (j as f64 + 0.5) * cell,
                );
                let e0 = edge(p[0], p[1], x, y);
                let e1 = edge(p[1], p[2], x, y);
                let e2 = edge(p[2], p[0], x, y);
                if (e0 >= 0.0 && e1 >= 0.0 && e2 >= 0.0) || (e0 <= 0.0 && e1 <= 0.0 && e2 <= 0.0) {
                    hit[j * res + i] = true;
                }
            }
        }
    }
    hit.iter().filter(|&&h| h).count() as f64 * cell * cell
}

#[test]
fn gate_cusick_drape_coefficient_of_cotton_in_measured_range() {
    let fab = Fabric::cotton();
    let (r, rd) = (0.15, 0.09);
    let mut mesh = ClothMesh::disc(r, 30, Frame::horizontal([0.0, 0.0, 0.5]));
    // break the mesh's six-fold symmetry with a seeded 0.1 mm height noise
    let mut s = 0x2545_f491_4f6c_dd1du64;
    for p in &mut mesh.pos {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        p[2] += 1e-4 * ((s >> 11) as f64 / (1u64 << 53) as f64 - 0.5);
    }
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &mesh,
        &fab,
        &ClothOptions {
            aero: false,
            ..Default::default()
        },
    );
    for i in mesh.select(|uv| uv[0] * uv[0] + uv[1] * uv[1] <= rd * rd + 1e-12) {
        b.pin(i as usize);
    }
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            self_collision: true,
            substeps: REF_SUBSTEPS / 2,
            iterations: REF_ITERATIONS / 2,
            air_density: 0.0,
            sleep: Some(SleepParams::default()),
            ..Default::default()
        },
    );
    w.obstacles.push(Obstacle::new(
        "pedestal",
        Geom::Cylinder {
            r: rd,
            hh: 0.25,
            round: 0.001,
        },
        Pose::at(V3::new(0.0, 0.0, 0.25 - fab.thickness)),
        0.3,
        0.25,
    ));
    let mut t = 0.0;
    while t < 8.0 && !w.is_asleep(0) {
        w.step(1.0 / 30.0, &mut NoRigid);
        t += 1.0 / 30.0;
    }
    let pos = w.model.positions();
    let a = projected_area(&pos, &w.model.tris, 0.16, 1600);
    let pi = std::f64::consts::PI;
    let dc = (a - pi * rd * rd) / (pi * r * r - pi * rd * rd);
    let crossings = forma_soft::metrics::self_intersections(&pos, &w.model.tris, &w.model.edges);
    println!(
        "cusick cotton: drape coefficient {dc:.3} (asleep {} at {t:.2} s), self-intersections {crossings}",
        w.is_asleep(0)
    );
    assert!(
        (0.30..=0.63).contains(&dc),
        "drape coefficient {dc:.3} outside 0.30–0.63"
    );
    assert_eq!(crossings, 0);
}
