//! Cusick drape on the global solve, frame by frame (diagnostics for the drape gate).
//!   cargo run --release -p forma-soft --example cusick_probe -- cotton 4 120
use forma_soft::collide::{Geom, Obstacle, Pose};
use forma_soft::coupling::NoRigid;
use forma_soft::material::Fabric;
use forma_soft::mesh::{ClothMesh, Frame};
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::newton::NewtonOptions;
use forma_soft::world::{SleepParams, Solver};
use forma_soft::{Params, SoftWorld, V3};
use std::time::Instant;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let fab = Fabric::by_name(a.get(1).map(String::as_str).unwrap_or("cotton")).expect("fabric");
    let substeps: usize = a.get(2).and_then(|s| s.parse().ok()).unwrap_or(4);
    let frames: usize = a.get(3).and_then(|s| s.parse().ok()).unwrap_or(120);
    let (r, rd) = (0.15, 0.09);
    let mut mesh = ClothMesh::disc(r, 30, Frame::horizontal([0.0, 0.0, 0.5]));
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
            bending: std::env::var("NOBEND").is_err(),
            long_range: if std::env::var("NOLR").is_ok() {
                None
            } else {
                Some(0.0)
            },
            ..Default::default()
        },
    );
    for i in mesh.select(|uv| uv[0] * uv[0] + uv[1] * uv[1] <= rd * rd + 1e-12) {
        b.pin(i as usize);
    }
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            substeps,
            air_density: 0.0,
            self_collision: true,
            sleep: Some(SleepParams::default()),
            broad_every: std::env::var("BE")
                .ok()
                .and_then(|v| v.parse().ok())
                .unwrap_or(1),
            solver: Solver::Newton(NewtonOptions {
                tol: std::env::var("TOL")
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(1e-9),
                ..Default::default()
            }),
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
    println!("vertices {}", w.model.n());
    let t0 = Instant::now();
    for f in 0..frames {
        let t = Instant::now();
        w.step(1.0 / 30.0, &mut NoRigid);
        let st = w.newton.stats;
        println!(
            "frame {f}: {:.1} ms (assemble {:.2} s, linear {:.2} s, line search {:.2} s), newton iters {} cuts {} unconverged {} last_v {:.1e}, contacts {}, vmax {:.3}, frozen {}, asleep {}",
            1e3 * t.elapsed().as_secs_f64(),
            st.t_assemble,
            st.t_linear,
            st.t_line_search,
            st.newton_iters,
            st.line_search_cuts,
            st.unconverged,
            st.last_residual_v,
            w.last_contacts,
            w.max_speed(),
            w.frozen_particles,
            w.is_asleep(0)
        );
        if w.is_asleep(0) {
            break;
        }
    }
    let pos = w.model.positions();
    let a = forma_soft::metrics::projected_area(&pos, &w.model.tris, 0.16, 1600);
    let pi = std::f64::consts::PI;
    let dc = (a - pi * rd * rd) / (pi * r * r - pi * rd * rd);
    let x = forma_soft::metrics::self_intersections(&pos, &w.model.tris, &w.model.edges);
    println!(
        "total {:.1} s; drape coefficient {dc:.3}; self-intersections {x}; frozen {}",
        t0.elapsed().as_secs_f64(),
        w.frozen_particles
    );
}
