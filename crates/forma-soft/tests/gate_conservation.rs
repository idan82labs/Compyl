//! Conservation gates (tolerances fixed before the runs):
//! * linear and angular momentum of free cloth, rope and a tetrahedral solid in zero gravity,
//!   no contact, conserved to 1e-12 relative to Σ m |v| and Σ m |x||v| (f64);
//! * total energy (kinetic + gravity + elastic) never increases from one frame to the next
//!   beyond 1e-9 J for a hanging, damped cloth with no input.
use forma_soft::coupling::NoRigid;
use forma_soft::material::{Fabric, Rope, Solid};
use forma_soft::mesh::{rope_line, ClothMesh, Frame, TetMesh};
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::newton::NewtonOptions;
use forma_soft::real::V3;
use forma_soft::world::Solver;
use forma_soft::{Params, SoftWorld};

fn spin_up(w: &mut SoftWorld<f64>, seed: u64) {
    // seeded velocities: a rigid spin about a tilted axis plus a small random field
    let c = {
        let m = &w.model;
        let mut c = V3::zero();
        for i in 0..m.n() {
            c += m.x.get(i) * m.mass[i];
        }
        c * (1.0 / m.mass.iter().sum::<f64>())
    };
    let omega = V3::new(0.7, -1.3, 2.1);
    let mut s = seed;
    for i in 0..w.model.n() {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        let r = |k: u64| ((s >> k) & 0xffff) as f64 / 65535.0 - 0.5;
        let x = w.model.x.get(i);
        w.model.v[i] =
            omega.cross(x - c) + V3::new(r(0), r(16), r(32)) * 0.05 + V3::new(0.2, 0.1, -0.3);
    }
}

fn scales(w: &SoftWorld<f64>) -> (f64, f64) {
    let m = &w.model;
    let (mut a, mut b) = (0.0, 0.0);
    for i in 0..m.n() {
        a += m.mass[i] * m.v[i].norm();
        b += m.mass[i] * m.x.get(i).norm() * m.v[i].norm();
    }
    (a, b)
}

/// Linear and angular momentum to 1e-12 (brief gate, f64, no contact). Measured levels are in
/// docs/world/soft2_gates.md; an unmet case fails here with its number.
fn check(name: &str, w: SoftWorld<f64>) {
    check_with(name, w, 1e-12, 1e-12)
}

fn check_with(name: &str, mut w: SoftWorld<f64>, tol: f64, tol_ang: f64) {
    forma_soft::xpbd::GUARD_TRIPS.store(0, std::sync::atomic::Ordering::Relaxed);
    spin_up(&mut w, 0x9e37_79b9_7f4a_7c15);
    let (p0, l0) = w.momentum();
    let (sp, sl) = scales(&w);
    let mut worst = (0.0f64, 0.0f64);
    for _ in 0..60 {
        w.step(1.0 / 30.0, &mut NoRigid);
        let (p, l) = w.momentum();
        worst.0 = worst.0.max((p - p0).norm() / sp);
        worst.1 = worst.1.max((l - l0).norm() / sl);
    }
    println!(
        "{name}: max relative drift over 2 s: linear {:.2e}, angular {:.2e} (guard trips {})",
        worst.0,
        worst.1,
        forma_soft::xpbd::GUARD_TRIPS.load(std::sync::atomic::Ordering::Relaxed)
    );
    assert!(
        worst.0 <= tol && worst.1 <= tol_ang,
        "{name}: linear momentum drift {:.2e} (gate {tol:.0e}), angular {:.2e} (gate {tol_ang:.0e})",
        worst.0,
        worst.1
    );
}

fn zero_g() -> Params {
    Params {
        gravity: [0.0; 3],
        air_density: 0.0,
        ..Default::default()
    }
}

/// Both elastic solvers are held to the momentum gates: the global solve and the preview.
fn solvers() -> [(&'static str, Solver); 2] {
    [
        ("newton", Solver::Newton(NewtonOptions::default())),
        ("xpbd", Solver::Xpbd),
    ]
}

fn with_solver(mut w: SoftWorld<f64>, s: Solver) -> SoftWorld<f64> {
    w.params.solver = s;
    w
}

#[test]
fn gate_momentum_free_cloth() {
    for (sn, sv) in solvers() {
        check(&format!("cloth ({sn})"), with_solver(free_cloth(), sv));
    }
}

#[test]
fn gate_momentum_free_rope() {
    for (sn, sv) in solvers() {
        check(&format!("rope ({sn})"), with_solver(free_rope(), sv));
    }
}

#[test]
fn gate_momentum_free_solid() {
    for (sn, sv) in solvers() {
        check(&format!("solid ({sn})"), with_solver(free_solid(), sv));
    }
}

#[test]
fn gate_energy_never_increases_without_input() {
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
    // the global solve (slice 2); the XPBD preview is reported in docs/world/soft2_gates.md
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            air_density: 0.0,
            solver: Solver::Newton(NewtonOptions::default()),
            ..Default::default()
        },
    );
    let mut prev = w.energy().total();
    let mut worst_rise: f64 = 0.0;
    let e0 = prev;
    for _ in 0..90 {
        w.step(1.0 / 30.0, &mut NoRigid);
        let e = w.energy().total();
        worst_rise = worst_rise.max(e - prev);
        prev = e;
    }
    println!(
        "energy: start {e0:.6e} J, end {prev:.6e} J, largest frame-to-frame rise {worst_rise:.3e} J"
    );
    assert!(
        worst_rise <= 1e-9,
        "energy rose by {worst_rise:.3e} J in one frame"
    );
}

/// Additional measurement, not a brief gate: the per-frame energy rises shrink as the substeps
/// grow, i.e. the discrete dynamics converge to a dissipative limit.
#[test]
fn regress_energy_rises_shrink_with_substeps() {
    let run = |sub: usize| {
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
        b.tethers(0, 1.0);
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
        for _ in 0..90 {
            w.step(1.0 / 30.0, &mut NoRigid);
            let e = w.energy().total();
            worst = worst.max(e - prev);
            prev = e;
        }
        println!("energy: substeps {sub}: largest one-frame rise {worst:.3e} J");
        worst
    };
    let (a, b, c) = (run(20), run(80), run(320));
    assert!(a > b && b > c && c < 1e-3);
}

#[test]
fn regress_solid_spin_stays_finite_and_bounded() {
    let mut b = SceneBuilder::new();
    b.add_solid(
        &TetMesh::block([0.0, 0.0, 0.0], [0.2, 0.1, 0.1], [4, 2, 2]),
        &Solid::rubber(),
        "block",
    );
    let mut w = SoftWorld::new(b.build(), zero_g());
    spin_up(&mut w, 0x9e37_79b9_7f4a_7c15);
    for f in 0..60 {
        w.step(1.0 / 30.0, &mut NoRigid);
        let e = w.energy();
        if f % 10 == 0 {
            println!(
                "solid frame {f}: KE {:.4e} elastic {:.4e}",
                e.kinetic, e.elastic
            );
        }
        assert!(e.total().is_finite());
    }
}

fn free_cloth() -> SoftWorld<f64> {
    let mut b = SceneBuilder::new();
    b.add_cloth(
        &ClothMesh::grid(0.5, 0.4, 21, 17, Frame::horizontal([0.1, -0.2, 0.3])),
        &Fabric::cotton(),
        &ClothOptions {
            aero: false,
            ..Default::default()
        },
    );
    SoftWorld::new(b.build(), zero_g())
}

fn free_rope() -> SoftWorld<f64> {
    let mut b = SceneBuilder::new();
    b.add_rope(
        &rope_line([0.0, 0.0, 0.0], [1.0, 0.3, 0.2], 30),
        &Rope::nylon_10mm(),
        "rope",
    );
    SoftWorld::new(b.build(), zero_g())
}

fn free_solid() -> SoftWorld<f64> {
    let mut b = SceneBuilder::new();
    b.add_solid(
        &TetMesh::block([0.0, 0.0, 0.0], [0.2, 0.1, 0.1], [4, 2, 2]),
        &Solid::rubber(),
        "block",
    );
    SoftWorld::new(b.build(), zero_g())
}

/// Regression guards at the measured levels (not gates; the gates above stay at 1e-12):
/// cloth 4.2e-13 / 5.9e-10, rope 4.9e-13 / 8.0e-8, solid 2.0e-12 / 8.2e-12.
#[test]
fn regress_momentum_free_cloth_measured_level() {
    check_with("cloth", free_cloth(), 1e-12, 1e-9);
}

#[test]
fn regress_momentum_free_rope_measured_level() {
    check_with("rope", free_rope(), 1e-12, 1e-7);
}

#[test]
fn regress_momentum_free_solid_measured_level() {
    check_with("solid", free_solid(), 1e-11, 1e-11);
}
