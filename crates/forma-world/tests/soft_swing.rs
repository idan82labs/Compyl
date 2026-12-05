//! Fundamental swing of a hanging rope and of a cloth strip pinned along its top edge.
//!
//! Reference: the lowest eigenvalue of the *discrete* hanging chain with the run's own lumped
//! masses (row sums for the cloth), `K x = ω² M x`, `K` from the gravity tensions. The continuum
//! value `ω₁ = (j₀,₁/2)·√(g/L)`, `j₀,₁ = 2.404826`, is printed for comparison.
//! Each body starts straight and at rest in position, with the discrete mode shape as velocity.
//!
//! Tolerance, fixed before the first run: 1.5 % on the period (internal damping 1/s lowers the
//! frequency by ≈ ζ²/2 < 0.5 %; zero-crossing timing over ≥ 4 periods ≈ 0.1 %).

mod sim_common;
mod soft_common;

use forma_world::math::V3;
use forma_world::sim::soft::SoftSim;
use forma_world::world::soft::{
    grid_mesh, ClothShape, ClothSpec, Fidelity, Pin, PinAt, RopeSpec, SoftScene,
};
use sim_common::{g_earth, world, G};
use soft_common::{opts, period};

const J01: f64 = 2.404_825_557_695_773;

/// Lowest `ω²` and its mode (top pinned, index 0 is the first free row) of a chain of
/// `rows.len()` free point masses `rows` spaced `s` below a fixed point.
fn chain_mode(rows: &[f64], s: f64) -> (f64, Vec<f64>) {
    let n = rows.len();
    // Tension in the segment above row i: weight of rows i..n.
    let t: Vec<f64> = (0..n).map(|i| G * rows[i..].iter().sum::<f64>()).collect();
    // Shooting: x_{-1} = 0 (pin), x_0 = 1, rows' equations give x_{i+1}; the residual at the
    // free bottom row must vanish. Bisection on ω² below the first sign change.
    let residual = |w2: f64| -> (f64, Vec<f64>) {
        let mut x = vec![0.0; n];
        x[0] = 1.0;
        let mut prev = 0.0;
        for i in 0..n {
            let below = if i + 1 < n { t[i + 1] } else { 0.0 };
            let f = t[i] * (x[i] - prev) / s - rows[i] * w2 * x[i];
            if i + 1 < n {
                // below*(x_{i+1} − x_i)/s = f
                let next = x[i] + f * s / below;
                prev = x[i];
                x[i + 1] = next;
            } else {
                return (f, x);
            }
        }
        unreachable!()
    };
    // The residual at ω² = 0 is positive (T(x−prev)/s > 0); scan up to the first sign change.
    let w_cont = (J01 / 2.0).powi(2) * G / (s * n as f64);
    let (mut lo, mut hi) = (0.0, 0.5 * w_cont);
    while residual(hi).0 > 0.0 {
        lo = hi;
        hi *= 1.2;
    }
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if residual(mid).0 > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let w2 = 0.5 * (lo + hi);
    (w2, residual(w2).1)
}

#[test]
fn hanging_rope_fundamental() {
    let l = 1.0;
    let fid = Fidelity::Preview;
    let top = V3::new(0.0, 0.0, 2.0);
    let w = world(g_earth(), vec![]);
    let mut scene = SoftScene::new();
    scene
        .add_rope(
            RopeSpec::new("chain", vec![top, top - V3::new(0.0, 0.0, l)], "nylon_rope")
                .pin(Pin::world(PinAt::Start)),
        )
        .expect("rope");
    let mut o = opts(&w, fid, 10.0);
    o.sim.profile.can_sleep = false;
    let mut sim = SoftSim::new(&w, &scene, &o).expect("sim");
    let obj = sim.objects()[0].clone();
    let n = obj.segments.len();
    let s = l / n as f64;
    let (w2, mode) = chain_mode(&obj.masses[1..], s);
    let amp = 0.05 / mode.iter().fold(0.0f64, |a, b| a.max(b.abs()));
    let h = obj.handle;
    let sb = &mut sim.engine_mut().physics_mut().soft_bodies[h];
    for (i, x) in mode.iter().enumerate() {
        sb.set_particle_velocity(i + 1, V3::new(amp * x, 0.0, 0.0));
    }
    let mut xs = Vec::new();
    while sim.time() < 10.0 {
        sim.step();
        xs.push((sim.time(), sim.positions(0)[n].x));
    }
    let measured = period(&xs).expect("swings");
    let exact = std::f64::consts::TAU / w2.sqrt();
    let cont = std::f64::consts::TAU / ((J01 / 2.0) * (G / l).sqrt());
    eprintln!(
        "rope swing: n={n} period {measured:.5} vs discrete {exact:.5} ({:+.3} %), continuum {cont:.5}",
        100.0 * (measured / exact - 1.0)
    );
    assert!(
        (measured / exact - 1.0).abs() < 0.015,
        "{measured} vs {exact}"
    );
}

#[test]
fn pinned_cloth_strip_fundamental() {
    let (width, l) = (0.2, 0.6);
    let fid = Fidelity::Proof;
    let corner = V3::new(-0.5 * width, 0.0, 1.5);
    let (verts, tris, (nu, nv)) = grid_mesh(
        corner,
        V3::new(width, 0.0, 0.0),
        V3::new(0.0, 0.0, -l),
        fid.cloth_edge(),
        fid.cloth_max_vertices(),
    );
    let w = world(g_earth(), vec![]);
    let mut spec = ClothSpec::new("strip", ClothShape::Mesh { verts, tris }, "cotton");
    for i in 0..nu {
        spec = spec.pin(Pin::world(PinAt::Vertex((i * nv) as u32)));
    }
    let mut scene = SoftScene::new();
    scene.add_cloth(spec).expect("cloth");
    let mut o = opts(&w, fid, 10.0);
    o.sim.profile.can_sleep = false;
    let mut sim = SoftSim::new(&w, &scene, &o).expect("sim");
    let obj = sim.objects()[0].clone();
    let s = l / (nv - 1) as f64;
    let rows: Vec<f64> = (1..nv)
        .map(|j| (0..nu).map(|i| obj.masses[i * nv + j]).sum())
        .collect();
    let (w2, mode) = chain_mode(&rows, s);
    let amp = 0.05 / mode.iter().fold(0.0f64, |a, b| a.max(b.abs()));
    let h = obj.handle;
    let sb = &mut sim.engine_mut().physics_mut().soft_bodies[h];
    for i in 0..nu {
        for (j, x) in mode.iter().enumerate() {
            sb.set_particle_velocity(i * nv + j + 1, V3::new(0.0, amp * x, 0.0));
        }
    }
    let bottom: Vec<usize> = (0..nu).map(|i| i * nv + nv - 1).collect();
    let mut ys = Vec::new();
    while sim.time() < 10.0 {
        sim.step();
        let x = sim.positions(0);
        ys.push((
            sim.time(),
            bottom.iter().map(|&k| x[k].y).sum::<f64>() / nu as f64,
        ));
    }
    let measured = period(&ys).expect("swings");
    let exact = std::f64::consts::TAU / w2.sqrt();
    let cont = std::f64::consts::TAU / ((J01 / 2.0) * (G / l).sqrt());
    eprintln!(
        "cloth swing: {nu}x{nv} period {measured:.5} vs discrete {exact:.5} ({:+.3} %), continuum {cont:.5} [{}]",
        100.0 * (measured / exact - 1.0),
        obj.settings.label()
    );
    assert!(
        (measured / exact - 1.0).abs() < 0.015,
        "{measured} vs {exact}"
    );
}
