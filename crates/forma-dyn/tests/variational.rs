//! The Lie-group variational integrator: its trivialised kinetic-energy derivative against
//! finite differences, exact momentum under internal forces, second-order convergence, and
//! bounded energy.

use forma_dyn::model::Integrator;
use forma_dyn::{energy, forward, math, mjcf, smooth, variational, Data, Model};

fn load(xml: &str) -> Model {
    mjcf::load_str(xml).unwrap_or_else(|e| panic!("{e}"))
}

/// Every joint type, two hinges on one body, a slide, off-centre masses, gravity on.
const MIXED: &str = r#"
<mujoco>
  <option gravity="0.3 -0.2 -9.81"/>
  <worldbody>
    <body name="base" pos="0.1 0.2 1">
      <freejoint/>
      <geom type="box" size="0.2 0.1 0.05" pos="0.03 -0.02 0.01" mass="5"/>
      <body name="a" pos="0.2 0 0">
        <joint type="hinge" axis="0 1 0"/>
        <joint type="hinge" axis="1 0 0.3" pos="0.02 0 0"/>
        <geom type="capsule" fromto="0 0 0 0.3 0.05 -0.1" size="0.03" mass="1.5"/>
        <body name="b" pos="0.3 0.05 -0.1">
          <joint type="ball"/>
          <geom type="box" size="0.05 0.08 0.02" pos="0.05 0.02 0" mass="0.7"/>
          <body name="c" pos="0.1 0 0">
            <joint type="slide" axis="0.2 1 0"/>
            <geom type="sphere" size="0.04" pos="0.01 0 0.02" mass="0.4"/>
          </body>
        </body>
      </body>
      <body name="d" pos="-0.2 0 0">
        <joint type="ball" pos="0 0.01 0"/>
        <geom type="capsule" fromto="0 0 0 -0.2 0 -0.2" size="0.03" mass="1"/>
      </body>
    </body>
  </worldbody>
</mujoco>"#;

fn kinetic(m: &Model, d: &mut Data, xi: &[f64]) -> f64 {
    smooth::fwd_position(m, d);
    let mut mv = vec![0.0; m.nv];
    smooth::mul_m(m, &d.qm, xi, &mut mv);
    0.5 * mv.iter().zip(xi).map(|(a, b)| a * b).sum::<f64>()
}

/// `∂T/∂q` at fixed trivialised velocity against central differences along `q ⊕ ε eᵢ`.
#[test]
fn kinetic_derivative_matches_finite_differences() {
    let m = load(MIXED);
    let mut d = Data::new(&m);
    for (i, q) in d.qpos.iter_mut().enumerate().skip(7) {
        *q += 0.3 * ((i as f64) * 1.3).sin();
    }
    forward::normalize_quat(&m, &mut d.qpos);
    let xi: Vec<f64> = (0..m.nv)
        .map(|i| 1.1 * ((i as f64) * 0.71 + 0.2).cos())
        .collect();
    let q0 = d.qpos.clone();
    smooth::fwd_position(&m, &mut d);
    let mut tq = vec![0.0; m.nv];
    variational::kinetic_dq(&m, &d, &xi, &mut tq);
    let eps = 1e-5;
    let mut worst = 0.0f64;
    let scale = tq.iter().fold(0.0f64, |a, x| a.max(x.abs()));
    for i in 0..m.nv {
        let mut e = vec![0.0; m.nv];
        e[i] = 1.0;
        let mut tp = 0.0;
        for (s, w) in [(1.0, 1.0), (-1.0, -1.0)] {
            d.qpos.copy_from_slice(&q0);
            forward::integrate_pos(&m, &mut d.qpos, &e, s * eps);
            tp += w * kinetic(&m, &mut d, &xi);
        }
        let fd = tp / (2.0 * eps);
        worst = worst.max((fd - tq[i]).abs() / scale);
    }
    println!(
        "∂T/∂q vs central differences (ε = 1e-5), nv {}: max rel {worst:.3e} (scale {scale:.3e})",
        m.nv
    );
    assert!(worst <= 1e-8, "{worst}");
}

const ASTRONAUT: &str = r#"
<mujoco>
  <option timestep="TS" gravity="0 0 0"/>
  <worldbody>
    <body name="torso" pos="0 0 1">
      <freejoint/>
      <geom type="box" size="0.15 0.1 0.3" mass="30"/>
      <body name="arm1" pos="0 0.15 0.25">
        <joint type="hinge" axis="0 1 0" damping="0.5"/>
        <geom type="capsule" fromto="0 0 0 0 0.3 -0.1" size="0.04" mass="3"/>
        <body name="fore1" pos="0 0.3 -0.1">
          <joint type="hinge" axis="0 0 1" stiffness="20"/>
          <geom type="capsule" fromto="0 0 0 0.25 0.05 0" size="0.035" mass="2"/>
        </body>
      </body>
      <body name="arm2" pos="0 -0.15 0.25">
        <joint type="ball" damping="0.2"/>
        <geom type="capsule" fromto="0 0 0 0 -0.3 -0.1" size="0.04" mass="3"/>
      </body>
      <body name="leg" pos="0 0 -0.3">
        <joint type="hinge" axis="1 0 0"/>
        <geom type="capsule" fromto="0 0 0 0.05 0 -0.45" size="0.06" mass="9"/>
      </body>
    </body>
  </worldbody>
</mujoco>"#;

fn astronaut(h: f64, t: f64, amp: f64) -> (Model, Data) {
    let mut m = load(&ASTRONAUT.replace("TS", &format!("{h}")));
    m.opt.integrator = Integrator::Variational;
    let mut d = Data::new(&m);
    for (i, v) in d.qvel.iter_mut().enumerate() {
        *v = 0.8 * ((i as f64) * 0.77 + 0.3).sin();
    }
    let n = (t / h).round() as usize;
    for k in 0..n {
        let tk = k as f64 * h;
        for j in &m.joints {
            if j.jtype == forma_dyn::model::JointType::Hinge {
                d.qfrc_applied[j.dofadr] = amp * (3.0 * tk + j.dofadr as f64).sin();
            }
        }
        forward::step(&m, &mut d);
    }
    (m, d)
}

/// Internal torques, a spring and dampers: linear and angular momentum stay at their initial
/// values to rounding.
#[test]
fn momentum_exact_under_internal_forces() {
    let h = 1e-3;
    let mut m = load(&ASTRONAUT.replace("TS", &format!("{h}")));
    m.opt.integrator = Integrator::Variational;
    let mut d = Data::new(&m);
    for (i, v) in d.qvel.iter_mut().enumerate() {
        *v = 0.8 * ((i as f64) * 0.77 + 0.3).sin();
    }
    smooth::fwd_position(&m, &mut d);
    smooth::com_vel(&m, &mut d);
    let (p0, l0) = energy::momentum(&m, &d);
    let (mut ep, mut el, mut it) = (0.0f64, 0.0f64, 0usize);
    for k in 0..3000 {
        let tk = k as f64 * h;
        for j in &m.joints {
            if j.jtype == forma_dyn::model::JointType::Hinge {
                d.qfrc_applied[j.dofadr] = 2.0 * (3.0 * tk + j.dofadr as f64).sin();
            }
        }
        forward::step(&m, &mut d);
        it = it.max(d.var.iters);
        smooth::fwd_position(&m, &mut d);
        smooth::com_vel(&m, &mut d);
        let (p, l) = energy::momentum(&m, &d);
        ep = ep.max(math::norm3(&math::sub3(&p, &p0)));
        el = el.max(math::norm3(&math::sub3(&l, &l0)));
    }
    let (rp, rl) = (ep / math::norm3(&p0), el / math::norm3(&l0));
    println!("variational, internal torques + spring + dampers, 3 s at 1 ms: |Δp|/|p| {rp:.3e}, |ΔL|/|L| {rl:.3e}, ≤ {it} iterations per step");
    assert!(rp <= 1e-12 && rl <= 1e-12, "{rp} {rl}");
}

/// Observed global order on the astronaut with its spring and dampers, no applied torque
/// (held torques are piecewise constant at the step size, which is first order by
/// construction); reference at h/16 of the finest step.
#[test]
fn second_order_convergence() {
    let t = 1.0;
    let state = |h: f64| {
        let (_, d) = astronaut(h, t, 0.0);
        d.qpos.iter().chain(&d.qvel).copied().collect::<Vec<f64>>()
    };
    let r = state(1e-3 / 16.0);
    let err = |h: f64| {
        state(h)
            .iter()
            .zip(&r)
            .fold(0.0f64, |a, (p, q)| a.max((p - q).abs()))
    };
    let e = [err(4e-3), err(2e-3), err(1e-3)];
    let p = [(e[0] / e[1]).log2(), (e[1] / e[2]).log2()];
    println!(
        "variational global error at h = 4, 2, 1 ms: {:.3e}, {:.3e}, {:.3e}; observed order {:.3}, {:.3}",
        e[0], e[1], e[2], p[0], p[1]
    );
    assert!(p[0] >= 1.9 && p[1] >= 1.9);
}

fn total_energy(m: &Model, d: &mut Data) -> f64 {
    smooth::fwd_position(m, d);
    let mut s = vec![0.0; m.nv];
    energy::kinetic(m, d, &mut s) + energy::potential(m, d)
}

/// The four-bar (one connect loop, one redundant out-of-plane row) under gravity, free: the
/// energy error stays bounded and the loop closed to rounding by the variational constraint
/// alone (without the post-step projection), and the projection then changes nothing.
#[test]
fn constrained_four_bar_energy_bounded() {
    let fb = forma_dyn::fixtures::FourBar::standard();
    for proj in [
        forma_dyn::model::Projection::None,
        forma_dyn::model::Projection::Full,
    ] {
        let mut m = fb.model("RK4", 1e-3, 9.81).expect("four-bar");
        m.opt.integrator = Integrator::Variational;
        m.opt.projection = proj;
        let mut d = Data::new(&m);
        d.qpos.copy_from_slice(&fb.qpos(fb.phi1_0));
        let mut dd = d.clone();
        let e0 = total_energy(&m, &mut dd);
        let (mut worst, mut res, mut it) = (0.0f64, 0.0f64, 0usize);
        for _ in 0..20_000 {
            forward::step(&m, &mut d);
            it = it.max(d.var.iters);
            let mut dd = d.clone();
            worst = worst.max((total_energy(&m, &mut dd) - e0).abs() / e0.abs());
            res = res.max(forma_dyn::constraint::max_residual(&m, &mut dd));
        }
        println!("four-bar variational {proj:?}, 20 s at 1 ms: max |ΔE|/|E0| {worst:.3e} (E0 {e0:.4}), loop residual {res:.2e}, ≤ {it} iterations");
        // second order: the energy error oscillates at O(h²) without drift
        assert!(
            worst <= 1e-5 && res <= 1e-12 && it < 60,
            "{worst} {res} {it}"
        );
    }
}
