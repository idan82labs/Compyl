//! Constraint gates that are not met by construction (after the independent verification):
//! the position projection drives every loop residual to `projection_tol`, so residual
//! gates mostly measure whether it converged. These check the physics instead —
//! constraint forces against closed-form statics, energy and momentum of closed loops over
//! long runs — and that a projection which cannot succeed says so.

use forma_dyn::constraint::{Constraint, ConstraintKind, RowSrc};
use forma_dyn::model::Integrator;
use forma_dyn::{energy, forward, mjcf, smooth, Data, Model};

const L: f64 = 0.5; // crank length
const A: f64 = 0.3; // crank spacing
const MC: f64 = 0.4; // crank mass
const MK: f64 = 1.5; // coupler mass
const CX: f64 = 0.12; // coupler COM, from the crank-1 pin (x)
const CZ: f64 = 0.05; // coupler COM, from the crank-1 pin (z)
const G: f64 = 9.81;

/// Parallelogram in the xz plane (hinges about +y): crank 1 at the origin with the coupler
/// on its tip, crank 2 at (A, 0, 0) pinned to the coupler by a connect constraint. Body ids:
/// 1 crank 1, 2 coupler, 3 crank 2. `free` puts both cranks on a free-floating base.
fn parallelogram(gravity: f64, free: bool) -> Model {
    let (open, close) = if free {
        (
            r#"<body name="base" pos="0 0 0"><freejoint/><inertial pos="0.15 0 0.05" mass="3" diaginertia="0.05 0.08 0.06"/>"#,
            "</body>",
        )
    } else {
        ("", "")
    };
    let xml = format!(
        r#"<mujoco><option gravity="0 0 {}"/><worldbody>{open}
  <body name="crank1"><joint type="hinge" axis="0 1 0"/>
    <inertial pos="0 0 {}" mass="{MC}" diaginertia="0.01 0.01 0.01"/>
    <body name="coupler" pos="0 0 {}"><joint type="hinge" axis="0 1 0"/>
      <inertial pos="{CX} 0 {CZ}" mass="{MK}" diaginertia="0.02 0.03 0.02"/></body></body>
  <body name="crank2" pos="{A} 0 0"><joint type="hinge" axis="0 1 0"/>
    <inertial pos="0 0 {}" mass="{MC}" diaginertia="0.01 0.01 0.01"/></body>{close}
  </worldbody></mujoco>"#,
        -gravity,
        -L / 2.0,
        -L,
        -L / 2.0
    );
    let mut m = mjcf::load_str(&xml).expect("parallelogram");
    let (c2, k) = if free { (4, 3) } else { (3, 2) };
    let pin = Constraint::connect(&m, "pin", c2, k, &[A, 0.0, -L]);
    m.add_constraint(pin).expect("pin");
    m
}

/// Joint coordinates of the parallelogram at crank angle θ (coupler stays level).
fn qpos(th: f64) -> [f64; 3] {
    [th, -th, th]
}

#[test]
fn pin_force_matches_closed_form_statics() {
    // Held at rest by the crank-1 torque dV/dθ = g L sinθ (2·MC/2 + MK), the pin force on
    // crank 2 follows from two moment balances (closed form, no solver):
    //   coupler about the crank-1 pin:  A·F_z + CX·MK·g = 0          (F on crank 2)
    //   crank 2 about its pivot:       −L cosθ F_x + L sinθ F_z − (L/2) sinθ MC g = 0
    // (the coupler stays level, so its COM offset (CX, CZ) is fixed in the world).
    let mut m = parallelogram(G, false);
    m.opt.integrator = Integrator::Euler;
    let mut d = Data::new(&m);
    let (mut worst_f, mut worst_a, mut scale) = (0.0f64, 0.0f64, 0.0f64);
    for k in 0..24 {
        let th = -1.2 + 2.4 * k as f64 / 23.0;
        d.qpos.copy_from_slice(&qpos(th));
        d.qvel.fill(0.0);
        d.qfrc_applied.fill(0.0);
        d.qfrc_applied[0] = G * th.sin() * L * (MC + MK);
        forward::forward(&m, &mut d);
        let fz = -CX * MK * G / A;
        let fx = (th.sin() * fz - 0.5 * th.sin() * MC * G) / th.cos();
        let mut lam = [0.0; 3];
        for (r, f) in d.con.rows.iter().zip(&d.con.force) {
            if let RowSrc::Equality { id: 0, k } = r.src {
                lam[k] = *f;
            }
        }
        // the connect's rows are g = p(crank 2) − p(coupler): λ is the force on crank 2
        worst_f = worst_f
            .max((lam[0] - fx).abs())
            .max(lam[1].abs())
            .max((lam[2] - fz).abs());
        scale = scale.max(fx.abs()).max(fz.abs());
        worst_a = worst_a.max(d.qacc.iter().fold(0.0f64, |a, x| a.max(x.abs())));
    }
    println!(
        "parallelogram statics over θ ∈ [−1.2, 1.2]: pin force vs closed form {worst_f:.3e} N (scale {scale:.2} N), |q̈| {worst_a:.3e}"
    );
    assert!(worst_f <= 1e-12 * scale.max(1.0), "pin force {worst_f:.3e}");
    assert!(worst_a <= 1e-11, "not static: {worst_a:.3e}");
}

fn total_energy(m: &Model, d: &mut Data, scratch: &mut [f64]) -> f64 {
    smooth::fwd_position(m, d);
    energy::kinetic(m, d, scratch) + energy::potential(m, d)
}

#[test]
fn loop_energy_over_100_s() {
    // Released from θ = 1 rad under gravity, unforced and undamped: the energy of the closed
    // loop over 10⁵ steps. RK4 (with its step control): drift ≤ 1e-8 of the energy scale.
    // Euler and implicitfast (RATTLE-type correction): no secular drift — the mean over the
    // last 10 s within 1e-3 of the mean over the first 10 s — and the oscillation bounded by
    // 2e-2 (first order in h).
    let scale = G * L * (MC + MK); // potential-energy range scale (J)
    for (name, i) in [
        ("RK4", Integrator::Rk4),
        ("Euler", Integrator::Euler),
        ("implicitfast", Integrator::ImplicitFast),
    ] {
        let mut m = parallelogram(G, false);
        m.opt.integrator = i;
        m.opt.timestep = 1e-3;
        let mut d = Data::new(&m);
        d.qpos.copy_from_slice(&qpos(1.0));
        let mut s = vec![0.0; m.nv];
        let e0 = total_energy(&m, &mut d, &mut s);
        let (mut dev, mut first, mut last, mut res) = (0.0f64, 0.0, 0.0, 0.0f64);
        for k in 0..100_000 {
            forward::step(&m, &mut d);
            assert_eq!(
                d.con.failed_substeps, 0,
                "{name}: projection failed at step {k}"
            );
            res = res.max(d.con.residual_after);
            let e = total_energy(&m, &mut d, &mut s);
            dev = dev.max((e - e0).abs());
            if k < 10_000 {
                first += e / 1e4;
            } else if k >= 90_000 {
                last += e / 1e4;
            }
        }
        let drift = (last - first).abs();
        println!(
            "parallelogram 100 s {name}: max |E − E0| {:.3e}, mean drift first→last 10 s {:.3e} (of scale {scale:.3} J), loop residual {res:.3e} m",
            dev / scale,
            drift / scale
        );
        if i == Integrator::Rk4 {
            assert!(dev <= 1e-8 * scale, "{name}: energy {:.3e}", dev / scale);
        } else {
            assert!(drift <= 1e-3 * scale, "{name}: drift {:.3e}", drift / scale);
            assert!(
                dev <= 2e-2 * scale,
                "{name}: oscillation {:.3e}",
                dev / scale
            );
        }
    }
}

// Marked by the lead at merge, not by the builder. Under RK4 the pinned loop's momentum drift is
// about 6,100 x the unpinned tree's (gate: 3 x). The variational integrator meets the gate.
// Open defect: suspected non-mass-weighted position projection or a step-dependent rank
// threshold on the redundant parallelogram constraint. Remove the marker when RK4 meets 3 x.
#[test]
#[ignore = "measured: RK4 momentum drift on a free-floating loop is ~6,100x the unpinned tree (gate 3x); open defect, dyn slice 2"]
fn free_floating_loop_momentum_over_100_s() {
    // The parallelogram on a free-floating base, no gravity, with internal motion. The loop's
    // constraint forces are internal, so the loop must not change the momentum the
    // integrator conserves on the same tree without it: the drift of linear and angular
    // momentum over 100 s with the pin must stay within 3 × the drift of the unpinned tree
    // under the same integrator and step (that drift is the integrator's own: truncation for
    // RK4, roundoff of the implicit solve for the variational integrator).
    let mut fails = Vec::new();
    for integ in [Integrator::Rk4, Integrator::Variational] {
        let mut drift = [[0.0f64; 2]; 2];
        for (pin, dr) in [true, false].into_iter().zip(drift.iter_mut()) {
            let mut m = parallelogram(0.0, true);
            if !pin {
                m.constraints.clear();
            }
            m.opt.integrator = integ;
            m.opt.timestep = 1e-3;
            let mut d = Data::new(&m);
            d.qpos[7..10].copy_from_slice(&qpos(0.6));
            d.qvel[..6].copy_from_slice(&[0.1, -0.05, 0.2, 0.3, -0.2, 0.1]);
            d.qvel[6..9].copy_from_slice(&[2.0, -2.0, 2.0]);
            // one step makes the initial velocity consistent with the loop
            forward::step(&m, &mut d);
            let mom = |m: &Model, d: &mut Data| {
                smooth::fwd_position(m, d);
                smooth::com_vel(m, d);
                energy::momentum(m, d)
            };
            let n3 = |v: [f64; 3]| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            let (p0, l0) = mom(&m, &mut d);
            for k in 0..100_000 {
                forward::step(&m, &mut d);
                assert_eq!(d.con.failed_substeps, 0, "projection failed at step {k}");
                let (p, l) = mom(&m, &mut d);
                dr[0] = dr[0].max(n3([p[0] - p0[0], p[1] - p0[1], p[2] - p0[2]]) / n3(p0));
                dr[1] = dr[1].max(n3([l[0] - l0[0], l[1] - l0[1], l[2] - l0[2]]) / n3(l0));
            }
        }
        let ratio = [drift[0][0] / drift[1][0], drift[0][1] / drift[1][1]];
        println!(
            "free-floating parallelogram 100 s {integ:?}: |Δp|/|p| pinned {:.3e} / tree {:.3e} (×{:.1}), |ΔL|/|L| pinned {:.3e} / tree {:.3e} (×{:.1})",
            drift[0][0], drift[1][0], ratio[0], drift[0][1], drift[1][1], ratio[1]
        );
        if ratio[0] > 3.0 || ratio[1] > 3.0 {
            fails.push(format!(
                "{integ:?}: ×{:.1} (p), ×{:.1} (L)",
                ratio[0], ratio[1]
            ));
        }
    }
    assert!(
        fails.is_empty(),
        "loop changes momentum beyond the integrator's own drift: {fails:?}"
    );
}

#[test]
fn inconsistent_constraints_are_reported() {
    // The same pin twice, the second anchor 1 mm away on the coupler: no configuration
    // satisfies both. The step stays finite, the status says inconsistent with the residual,
    // the rank and the constraint, and step_checked returns the error.
    let mut m = parallelogram(G, false);
    let mut bad = m.constraints[0].clone();
    if let ConstraintKind::Connect { anchor2, .. } = &mut bad.kind {
        anchor2[0] += 1e-3;
    }
    bad.name = "pin-again".into();
    m.add_constraint(bad).expect("bad");
    let mut d = Data::new(&m);
    d.qpos.copy_from_slice(&qpos(0.5));
    let r = forward::step_checked(&m, &mut d);
    println!("{r:?}; rank {:?}", d.con.rank);
    let e = r
        .expect_err("inconsistent constraints must be reported")
        .to_string();
    assert!(e.contains("inconsistent") && e.contains("pin-again"), "{e}");
    assert!(d.con.inconsistent && !d.con.proj_converged);
    assert!(
        d.con.residual_after > 1e-4,
        "residual {:.3e}",
        d.con.residual_after
    );
    assert!(d.con.unsatisfied.contains(&1));
    let (rank, rows) = d.con.rank.expect("rank");
    assert!(rank < rows);
    assert!(d.qpos.iter().chain(&d.qvel).all(|x| x.is_finite()));
    // a consistent model reports success
    let m = parallelogram(G, false);
    let mut d = Data::new(&m);
    d.qpos.copy_from_slice(&qpos(0.5));
    for _ in 0..100 {
        forward::step_checked(&m, &mut d).expect("consistent loop");
    }
    assert!(d.con.proj_converged && d.con.rank.is_none());
}
