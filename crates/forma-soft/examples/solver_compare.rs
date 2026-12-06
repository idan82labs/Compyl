//! Error against the closed form versus wall time, XPBD and Newton, on the static gates.
//!
//!   cargo run --release -p forma-soft --example solver_compare -- strip cotton 41 newton 1 0 120
//!   args: case (strip|cant) fabric n solver (xpbd|newton|pcg) substeps iterations frames
//!
//! strip: n rows (width 0.1 m, length 1 m, top edge held) — error of the bottom-edge extension
//! against ρ g L² / (2 k). cant: n free elements of a cantilever at 0.7 × the bending length —
//! error of the tip deflection against q L⁴ / (8 B). Both after `frames` frames of 1/30 s
//! from rest (the error is printed every 30 frames to show convergence in time).
use forma_soft::coupling::NoRigid;
use forma_soft::material::Fabric;
use forma_soft::mesh::{ClothMesh, Frame};
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::newton::{Linear, NewtonOptions};
use forma_soft::world::Solver;
use forma_soft::{Params, SoftWorld};
use std::time::Instant;

const G: f64 = 9.80665;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let case = a.get(1).map(String::as_str).unwrap_or("strip");
    let fab = Fabric::by_name(a.get(2).map(String::as_str).unwrap_or("cotton")).expect("fabric");
    let n: usize = a.get(3).and_then(|s| s.parse().ok()).unwrap_or(41);
    let solver = a.get(4).map(String::as_str).unwrap_or("newton");
    let substeps: usize = a.get(5).and_then(|s| s.parse().ok()).unwrap_or(1);
    let iterations: usize = a.get(6).and_then(|s| s.parse().ok()).unwrap_or(1);
    let frames: usize = a.get(7).and_then(|s| s.parse().ok()).unwrap_or(120);
    let solver = match solver {
        "xpbd" => Solver::Xpbd,
        "pcg" => Solver::Newton(NewtonOptions {
            linear: Linear::Pcg {
                max_iters: 2000,
                rel_tol: 1e-10,
            },
            ..Default::default()
        }),
        _ => Solver::Newton(NewtonOptions::default()),
    };
    let params = Params {
        substeps,
        iterations: iterations.max(1),
        settle_damping: if matches!(solver, Solver::Xpbd) {
            5.0
        } else {
            0.0
        },
        air_density: 0.0,
        solver,
        ..Default::default()
    };
    let (mut world, probe, exact, base): (SoftWorld<f64>, Vec<u32>, f64, f64) = match case {
        "strip" => {
            let (w, l) = (0.1, 1.0);
            let nu = (n / 5).max(3) | 1;
            let mesh = ClothMesh::grid(w, l, nu, n, Frame::vertical([0.0, 0.0, 2.0]));
            let mut b = SceneBuilder::new();
            b.add_cloth(
                &mesh,
                &fab,
                &ClothOptions {
                    aero: false,
                    long_range: if std::env::var("NOLR").is_ok() {
                        None
                    } else {
                        Some(0.0)
                    },
                    ..Default::default()
                },
            );
            for i in mesh.select(|uv| uv[1] < 1e-9) {
                b.pin(i as usize);
            }
            let bottom = mesh.select(|uv| uv[1] > l - 1e-9);
            let exact = fab.areal_density * G * l * l / (2.0 * fab.stretch_v);
            (
                SoftWorld::new(b.build(), params.clone()),
                bottom,
                exact,
                2.0 - l,
            )
        }
        _ => {
            let c = fab.bending_length_u(G);
            let l = 0.7 * c;
            let dx = l / n as f64;
            let total = l + dx;
            let width = 0.4 * l;
            let nv = ((width / dx).round() as usize).max(2) + 1;
            let mesh = ClothMesh::grid(total, width, n + 2, nv, Frame::horizontal([0.0, 0.0, 1.0]));
            let mut b = SceneBuilder::new();
            b.add_cloth(
                &mesh,
                &fab,
                &ClothOptions {
                    aero: false,
                    long_range: if std::env::var("NOLR").is_ok() {
                        None
                    } else {
                        Some(0.0)
                    },
                    ..Default::default()
                },
            );
            for i in mesh.select(|uv| uv[0] < dx + 1e-12) {
                b.pin(i as usize);
            }
            let tip = mesh.select(|uv| uv[0] > total - 1e-12);
            if std::env::var("ENERGY").is_ok() {
                // exact beam shape imposed on the rest mesh: discrete bending energy vs ∫ ½ B w''²
                let q = fab.areal_density * G;
                let w_of = |x: f64| {
                    if x <= 0.0 {
                        0.0
                    } else {
                        q * x * x * (6.0 * l * l - 4.0 * l * x + x * x) / (24.0 * fab.bend_u)
                    }
                };
                let mut b2 = SceneBuilder::new();
                b2.add_cloth(
                    &mesh,
                    &fab,
                    &ClothOptions {
                        aero: false,
                        ..Default::default()
                    },
                );
                for i in mesh.select(|uv| uv[0] < dx + 1e-12) {
                    b2.pin(i as usize);
                }
                for (p, uv) in b2.pos.iter_mut().zip(mesh.uv.iter()) {
                    p[2] = 1.0 - w_of(uv[0] - dx);
                }
                let w0: SoftWorld<f64> = SoftWorld::new(b2.build(), params);
                let mut e = 0.0;
                for h in &w0.model.hinges.items {
                    let mut c = forma_soft::V3::<f64>::zero();
                    for k in 0..4 {
                        c += w0.model.x.get(h.v[k] as usize) * h.k[k];
                    }
                    e += 0.5 * c.norm2() / h.alpha;
                }
                let et = forma_soft::newton::tribend_energy(&w0.model);
                // ∫_0^L ½ B w''² dx · width, w'' = q (L − x)² / (2B)
                let exact = 0.5 * q * q * l.powi(5) / (20.0 * fab.bend_u) * width;
                println!(
                    "n={n}: hinge energy ratio {:.4}, plate-triangle energy ratio {:.4}",
                    e / exact,
                    et / exact
                );
                std::process::exit(0);
            }
            if std::env::var("PROFILE").is_ok() {
                let mut w0: SoftWorld<f64> = SoftWorld::new(b.build(), params);
                for _ in 0..frames {
                    w0.step(1.0 / 30.0, &mut NoRigid);
                }
                let q = fab.areal_density * G;
                let mid = nv / 2;
                for col in 1..n + 2 {
                    let vi = mid * (n + 2) + col;
                    let x = col as f64 * dx - dx;
                    let ws = 1.0 - w0.model.x.get(vi).z;
                    let we = q * x * x * (6.0 * l * l - 4.0 * l * x + x * x) / (24.0 * fab.bend_u);
                    println!(
                        "x={x:.5} w_sim={ws:.5e} w_beam={we:.5e} ratio={:.4}",
                        ws / we
                    );
                }
                std::process::exit(0);
            }
            let q = fab.areal_density * G;
            (
                SoftWorld::new(b.build(), params.clone()),
                tip,
                q * l.powi(4) / (8.0 * fab.bend_u),
                1.0,
            )
        }
    };
    let measure = |w: &SoftWorld<f64>| {
        probe
            .iter()
            .map(|&i| base - w.model.x.get(i as usize).z)
            .sum::<f64>()
            / probe.len() as f64
    };
    println!(
        "{case} {} n={n} vertices={} solver={:?} substeps={substeps} iterations={iterations}",
        fab.name,
        world.model.n(),
        params.solver
    );
    let t0 = Instant::now();
    for f in 1..=frames {
        world.step(1.0 / 30.0, &mut NoRigid);
        if f % 30 == 0 || f == frames {
            let d = measure(&world);
            println!(
                "t={:5.2} s wall={:8.3} s error={:+.4} % (value {:.6e}, exact {:.6e}) newton_iters={} cg={} unconverged={} last_v={:.2e} cuts={}",
                f as f64 / 30.0,
                t0.elapsed().as_secs_f64(),
                100.0 * (d - exact) / exact,
                d,
                exact,
                world.newton.stats.newton_iters,
                world.newton.stats.cg_iters,
                world.newton.stats.unconverged,
                world.newton.stats.last_residual_v,
                world.newton.stats.line_search_cuts
            );
        }
    }
}
