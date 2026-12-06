//! Verifier's conservation tests (own models and own closed forms; not `tests/suite.rs`).

use forma_dyn::math;
use forma_dyn::model::Integrator;
use forma_dyn::{energy, forward, mjcf, Data, Model};

fn quat_rot(q: &[f64], v: [f64; 3]) -> [f64; 3] {
    let r = math::quat2mat(&[q[0], q[1], q[2], q[3]]);
    math::mat_vec(&r, &v)
}

/// A free asymmetric body (principal moments 1, 2, 3 about its COM) spinning near its
/// intermediate axis. World angular momentum L = R I ω_body and E = ½ ω·Iω are exact
/// invariants of the continuous problem.
#[test]
fn verify_free_tumbling_body_invariants() {
    let xml = r#"<mujoco><option gravity="0 0 0" timestep="0.001"/><worldbody>
      <body pos="0 0 1"><freejoint/><inertial pos="0 0 0" mass="2" diaginertia="1 2 3"/></body>
      </worldbody></mujoco>"#;
    let inertia = [1.0, 2.0, 3.0];
    let mut worst_vi = 0.0f64;
    for (name, i) in [
        ("Euler", Integrator::Euler),
        ("implicitfast", Integrator::ImplicitFast),
        ("RK4", Integrator::Rk4),
        ("variational", Integrator::Variational),
    ] {
        let mut m = mjcf::load_str(xml).expect("body");
        m.opt.integrator = i;
        let mut d = Data::new(&m);
        d.qvel.copy_from_slice(&[0.1, -0.2, 0.3, 0.01, 2.0, 0.02]);
        let lw = |d: &Data| {
            let w = &d.qvel[3..6];
            quat_rot(
                &d.qpos[3..7],
                [inertia[0] * w[0], inertia[1] * w[1], inertia[2] * w[2]],
            )
        };
        let en = |d: &Data| {
            let w = &d.qvel[3..6];
            0.5 * (inertia[0] * w[0] * w[0] + inertia[1] * w[1] * w[1] + inertia[2] * w[2] * w[2])
        };
        let (l0, e0) = (lw(&d), en(&d));
        let (mut dl, mut de, mut flips, mut last_sign) = (0.0f64, 0.0f64, 0, d.qvel[4] > 0.0);
        for _ in 0..100_000 {
            forward::step(&m, &mut d);
            let l = lw(&d);
            dl = dl.max(math::norm3(&math::sub3(&l, &l0)) / math::norm3(&l0));
            de = de.max(((en(&d) - e0) / e0).abs());
            let s = d.qvel[4] > 0.0;
            if s != last_sign {
                flips += 1;
                last_sign = s;
            }
        }
        println!("free tumbling body {name}, 100 s at 1 ms: max |ΔL_world|/|L| {dl:.3e}, max |ΔE|/E {de:.3e}, flips {flips}");
        if name == "variational" {
            worst_vi = dl;
        }
    }
    // R18 test 5 gates angular momentum at 1e-9
    assert!(
        worst_vi <= 1e-9,
        "variational integrator angular momentum {worst_vi:.3e}"
    );
}

/// Heavy symmetric top on a ball joint in steady precession (own parameters). Closed form:
/// m g l = Ω (I3 ω3 − I1 Ω cos θ), I1 about the pivot. Measured: precession rate and the
/// nutation (variation of the tilt) over 3 s.
#[test]
fn verify_heavy_top_steady_precession() {
    let (mass, l, i1c, i3, th, w3, g) =
        (1.7f64, 0.12f64, 4e-3f64, 6e-3f64, 0.7f64, 120.0f64, 9.81f64);
    let i1 = i1c + mass * l * l;
    let disc = i3 * i3 * w3 * w3 - 4.0 * i1 * th.cos() * mass * g * l;
    let omega = (i3 * w3 - disc.sqrt()) / (2.0 * i1 * th.cos());
    for (name, i, h) in [
        ("RK4", Integrator::Rk4, 1e-4),
        ("variational", Integrator::Variational, 1e-4),
    ] {
        let xml = format!(
            r#"<mujoco><option gravity="0 0 -{g}" timestep="{h}"/><worldbody>
          <body><joint type="ball"/><inertial pos="0 0 {l}" mass="{mass}" diaginertia="{i1c} {i1c} {i3}"/></body>
          </worldbody></mujoco>"#
        );
        let mut m: Model = mjcf::load_str(&xml).expect("top");
        m.opt.integrator = i;
        let mut d = Data::new(&m);
        // tilt by θ about world x: body z axis e3 = (0, −sin θ, cos θ)
        let q = [(th / 2.0).cos(), (th / 2.0).sin(), 0.0, 0.0];
        d.qpos.copy_from_slice(&q);
        let e3 = quat_rot(&q, [0.0, 0.0, 1.0]);
        let psid = w3 - omega * th.cos();
        let ww = math::add3(&[0.0, 0.0, omega], &math::scl3(&e3, psid));
        let r = math::quat2mat(&q);
        let wl = math::mat_t_vec(&r, &ww);
        d.qvel.copy_from_slice(&wl);
        let az0 = e3[1].atan2(e3[0]);
        let (mut tilt_dev, mut unwrapped, mut prev) = (0.0f64, 0.0f64, az0);
        let n = (3.0 / h) as usize;
        for _ in 0..n {
            forward::step(&m, &mut d);
            let e = quat_rot(&d.qpos[0..4], [0.0, 0.0, 1.0]);
            tilt_dev = tilt_dev.max((e[2].acos() - th).abs());
            let az = e[1].atan2(e[0]);
            let mut da = az - prev;
            if da > std::f64::consts::PI {
                da -= 2.0 * std::f64::consts::PI;
            }
            if da < -std::f64::consts::PI {
                da += 2.0 * std::f64::consts::PI;
            }
            unwrapped += da;
            prev = az;
        }
        let rate = unwrapped / (n as f64 * h);
        let rel = (rate - omega).abs() / omega;
        println!("heavy top {name} h={h}: closed-form Ω {omega:.9}, measured {rate:.9}, rel err {rel:.3e}, nutation {tilt_dev:.3e} rad");
        // gate for RK4 (R18 heavy top: 1e-4; held here to 1e-6); the second-order variational
        // integrator is reported only
        if name == "RK4" {
            assert!(
                rel <= 1e-6 && tilt_dev <= 1e-6,
                "{name}: precession {rel:.3e}, nutation {tilt_dev:.3e}"
            );
        }
    }
}

/// Free-floating three-body chain (ball + two hinges) with internal joint torques and joint
/// dampers: linear momentum and angular momentum about the origin are invariants (no
/// gravity, no external force). Energy is not (internal work).
#[test]
fn verify_free_chain_internal_torques_momentum() {
    let xml = r#"<mujoco><option gravity="0 0 0" timestep="0.001"/><worldbody>
      <body pos="0.1 -0.2 0.5" quat="0.8 0.2 0.4 0.4"><freejoint/>
        <inertial pos="0.05 0 0" mass="3" fullinertia="0.04 0.05 0.06 0.001 -0.002 0.003"/>
        <body pos="0.2 0 0"><joint type="ball" damping="0.05"/>
          <inertial pos="0.1 0.02 0" mass="0.7" diaginertia="0.002 0.01 0.011"/>
          <body pos="0.25 0 0"><joint type="hinge" axis="0 1 0.3" damping="0.02"/>
            <joint type="hinge" axis="1 0 0" pos="0.01 0 0"/>
            <inertial pos="0.08 0 0.01" mass="0.4" diaginertia="0.001 0.004 0.0045"/></body></body>
      </body></worldbody></mujoco>"#;
    let mut vi = (0.0f64, 0.0f64);
    for (name, i) in [
        ("RK4", Integrator::Rk4),
        ("Euler", Integrator::Euler),
        ("variational", Integrator::Variational),
    ] {
        let mut m = mjcf::load_str(xml).expect("chain");
        m.opt.integrator = i;
        let mut d = Data::new(&m);
        for (k, v) in d.qvel.iter_mut().enumerate() {
            *v = 0.6 * ((k as f64) * 1.3 + 0.2).cos();
        }
        forward::forward(&m, &mut d);
        let (p0, l0) = energy::momentum(&m, &d);
        let (mut dp, mut dl) = (0.0f64, 0.0f64);
        for k in 0..3000 {
            let t = k as f64 * 1e-3;
            // internal torques on the non-root joints only
            d.qfrc_applied.fill(0.0);
            d.qfrc_applied[6] = 0.3 * (7.0 * t).sin();
            d.qfrc_applied[7] = -0.2 * (5.0 * t).cos();
            d.qfrc_applied[8] = 0.25 * (3.0 * t).sin();
            d.qfrc_applied[9] = 0.4 * (11.0 * t).cos();
            d.qfrc_applied[10] = -0.1;
            forward::step(&m, &mut d);
            forward::forward(&m, &mut d);
            let (p, l) = energy::momentum(&m, &d);
            dp = dp.max(math::norm3(&math::sub3(&p, &p0)) / math::norm3(&p0));
            dl = dl.max(math::norm3(&math::sub3(&l, &l0)) / math::norm3(&l0));
        }
        println!("free chain + internal torques {name}, 3 s at 1 ms: |Δp|/|p| {dp:.3e}, |ΔL|/|L| {dl:.3e}");
        if name == "variational" {
            vi = (dp, dl);
        }
    }
    assert!(
        vi.0 <= 1e-12 && vi.1 <= 1e-9,
        "variational momentum {:.3e} {:.3e}",
        vi.0,
        vi.1
    );
}

/// Long-run energy of a conservative 4-link pendulum (gravity, no damping): a symplectic
/// integrator keeps the energy error bounded; compare the error envelope of the first and
/// the last tenth of a 200 s run.
#[test]
fn verify_long_run_energy_envelope() {
    let xml = r#"<mujoco><option gravity="0 0 -9.81" timestep="0.001"/><worldbody>
      <body><joint type="hinge" axis="0 1 0"/><inertial pos="0 0 -0.15" mass="1" diaginertia="0.003 0.003 0.0001"/>
        <body pos="0 0 -0.3"><joint type="hinge" axis="0 1 0"/><inertial pos="0 0 -0.15" mass="0.8" diaginertia="0.003 0.003 0.0001"/>
          <body pos="0 0 -0.3"><joint type="hinge" axis="0 1 0"/><inertial pos="0 0 -0.15" mass="0.6" diaginertia="0.003 0.003 0.0001"/>
            <body pos="0 0 -0.3"><joint type="hinge" axis="1 0 0"/><inertial pos="0 0 -0.15" mass="0.5" diaginertia="0.003 0.003 0.0001"/></body></body></body></body>
      </worldbody></mujoco>"#;
    for (name, i) in [
        ("RK4", Integrator::Rk4),
        ("Euler", Integrator::Euler),
        ("variational", Integrator::Variational),
    ] {
        let mut m = mjcf::load_str(xml).expect("chain");
        m.opt.integrator = i;
        let mut d = Data::new(&m);
        d.qpos.copy_from_slice(&[1.2, -0.5, 0.8, 0.3]);
        let mut scratch = vec![0.0; m.nv];
        forward::forward(&m, &mut d);
        let e =
            |m: &Model, d: &Data, s: &mut [f64]| energy::kinetic(m, d, s) + energy::potential(m, d);
        let e0 = e(&m, &d, &mut scratch);
        let n = 200_000;
        let (mut first, mut last) = (0.0f64, 0.0f64);
        for k in 0..n {
            forward::step(&m, &mut d);
            forward::forward(&m, &mut d);
            let de = ((e(&m, &d, &mut scratch) - e0) / e0.abs()).abs();
            if k < n / 10 {
                first = first.max(de);
            } else if k >= n - n / 10 {
                last = last.max(de);
            }
        }
        println!("4-link pendulum {name}, 200 s at 1 ms: |ΔE|/|E| envelope first 20 s {first:.3e}, last 20 s {last:.3e}");
    }
}
