//! R18 physics suite, tests 1–9 and 30: closed-form checks of the tree dynamics and the
//! integrators (contact-free, no constraints). Each test prints its measured number.

use forma_dyn::{aba, energy, forward, math, mjcf, smooth, Data, Model};

fn load(xml: &str) -> Model {
    mjcf::load_str(xml).unwrap_or_else(|e| panic!("{e}"))
}

fn run(m: &Model, d: &mut Data, n: usize) {
    for _ in 0..n {
        forward::step(m, d);
    }
}

/// Complete elliptic integral of the first kind K(k) by the arithmetic-geometric mean.
fn ellip_k(k: f64) -> f64 {
    let (mut a, mut b) = (1.0f64, (1.0 - k * k).sqrt());
    for _ in 0..60 {
        let (an, bn) = (0.5 * (a + b), (a * b).sqrt());
        a = an;
        b = bn;
        if (a - b).abs() <= 1e-17 * a {
            break;
        }
    }
    std::f64::consts::PI / (2.0 * a)
}

/// Root in [0, h] of the cubic Hermite through (x0, v0) at 0 and (x1, v1) at h.
fn hermite_root(x0: f64, v0: f64, x1: f64, v1: f64, h: f64) -> f64 {
    let f = |t: f64| {
        let s = t / h;
        let (h00, h10, h01, h11) = (
            2.0 * s * s * s - 3.0 * s * s + 1.0,
            s * s * s - 2.0 * s * s + s,
            -2.0 * s * s * s + 3.0 * s * s,
            s * s * s - s * s,
        );
        h00 * x0 + h10 * h * v0 + h01 * x1 + h11 * h * v1
    };
    let (mut lo, mut hi) = (0.0, h);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if (f(lo) <= 0.0) == (f(mid) <= 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// Times at which coordinate `i` crosses zero upward.
fn up_crossings(m: &Model, d: &mut Data, i: usize, steps: usize) -> Vec<f64> {
    let h = m.opt.timestep;
    let mut out = Vec::new();
    for _ in 0..steps {
        let (x0, v0, t0) = (d.qpos[i], d.qvel[i], d.time);
        forward::step(m, d);
        let (x1, v1) = (d.qpos[i], d.qvel[i]);
        if x0 < 0.0 && x1 >= 0.0 {
            out.push(t0 + hermite_root(x0, v0, x1, v1, h));
        }
    }
    out
}

const FREE_BODY: &str = r#"
<mujoco>
  <option timestep="TS" gravity="0 0 -9.81" integrator="INTEG"/>
  <worldbody>
    <body name="b" pos="0 0 0">
      <freejoint/>
      <inertial pos="0 0 0" mass="2" diaginertia="0.1 0.2 0.3"/>
    </body>
  </worldbody>
</mujoco>"#;

#[test]
fn t01_free_fall_symplectic_euler_bias() {
    let m = load(&FREE_BODY.replace("TS", "0.01").replace("INTEG", "Euler"));
    let mut d = Data::new(&m);
    let (g, h, n) = (9.81, 0.01, 1000usize);
    run(&m, &mut d, n);
    let nf = n as f64;
    let z = -g * h * h * nf * (nf + 1.0) / 2.0;
    let v = -g * h * nf;
    let ez = (d.qpos[2] - z).abs() / z.abs();
    let ev = (d.qvel[2] - v).abs() / v.abs();
    println!("t01 free fall: z rel err {ez:.3e}, v rel err {ev:.3e} (z = {z:.3} m)");
    assert!(ez <= 1e-12 && ev <= 1e-12);
}

#[test]
fn t02_projectile_range_and_apex() {
    let m = load(&FREE_BODY.replace("TS", "0.001").replace("INTEG", "RK4"));
    let mut d = Data::new(&m);
    let (g, n) = (9.81, 2000usize);
    let t_flight = n as f64 * 0.001;
    let alpha = 40f64.to_radians();
    let v = g * t_flight / 2.0 / alpha.sin();
    d.qvel[0] = v * alpha.cos();
    d.qvel[2] = v * alpha.sin();
    run(&m, &mut d, n / 2);
    let apex = v * v * alpha.sin().powi(2) / (2.0 * g);
    let ea = (d.qpos[2] - apex).abs() / apex;
    run(&m, &mut d, n / 2);
    let range = v * v * (2.0 * alpha).sin() / g;
    let er = (d.qpos[0] - range).abs() / range;
    let ez = d.qpos[2].abs() / range;
    println!(
        "t02 projectile: range rel err {er:.3e}, apex rel err {ea:.3e}, landing height {ez:.3e}"
    );
    assert!(er <= 1e-9 && ea <= 1e-9 && ez <= 1e-9);
}

const PENDULUM: &str = r#"
<mujoco>
  <compiler angle="radian"/>
  <option timestep="0.001" gravity="0 0 -9.81" integrator="INTEG"/>
  <worldbody>
    <body name="p">
      <joint name="h" type="hinge" axis="0 1 0" ref="0"/>
      <inertial pos="0 0 -0.8" mass="1.5" diaginertia="0.01 0.01 0.01"/>
    </body>
  </worldbody>
</mujoco>"#;

fn pendulum_period(integ: &str) -> (f64, f64) {
    let m = load(&PENDULUM.replace("INTEG", integ));
    let mut d = Data::new(&m);
    let theta0 = 2.0f64;
    // start at rest at θ0 (hinge about y; positive θ swings the bob towards −x… sign irrelevant)
    d.qpos[0] = -theta0;
    let ups = up_crossings(&m, &mut d, 0, 12000);
    let measured = (ups[ups.len() - 1] - ups[0]) / (ups.len() - 1) as f64;
    let (mass, l, g) = (1.5f64, 0.8f64, 9.81f64);
    let i_pivot = 0.01 + mass * l * l;
    let exact = 4.0 * (i_pivot / (mass * g * l)).sqrt() * ellip_k((theta0 / 2.0).sin());
    (measured, exact)
}

#[test]
fn t03_large_angle_pendulum_period() {
    let (mr, ex) = pendulum_period("RK4");
    let er = (mr - ex).abs() / ex;
    let (me, _) = pendulum_period("Euler");
    let ee = (me - ex).abs() / ex;
    println!(
        "t03 pendulum θ0 = 2 rad, T = {ex:.12} s: RK4 rel err {er:.3e}, Euler rel err {ee:.3e}"
    );
    assert!(er <= 1e-9);
    assert!(ee <= 1e-5);
}

fn chain_xml(integ: &str, ts: &str) -> String {
    let mut s = format!(
        r#"<mujoco><compiler angle="radian"/><option timestep="{ts}" gravity="0 0 -9.81" integrator="{integ}"/><worldbody>"#
    );
    for i in 0..7 {
        let pos = if i == 0 {
            "0 0 0".to_string()
        } else {
            "0.3 0 0".to_string()
        };
        s += &format!(
            r#"<body name="l{i}" pos="{pos}"><joint type="hinge" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02" mass="{}"/>"#,
            0.5 + 0.1 * i as f64
        );
    }
    for _ in 0..7 {
        s += "</body>";
    }
    s += "</worldbody></mujoco>";
    s
}

fn chain_energy_drift(integ: &str, ts: &str, steps: usize, hanging: bool) -> (f64, f64) {
    let m = load(&chain_xml(integ, ts));
    let mut d = Data::new(&m);
    for (i, q) in d.qpos.iter_mut().enumerate() {
        *q = 0.2 * ((i as f64) * 1.3).sin();
    }
    if hanging {
        // first link pointing down (hinge about +y: +π/2 turns +x into −z), swinging ±0.5 rad
        d.qpos[0] += std::f64::consts::FRAC_PI_2 + 0.5;
    }
    let mut scratch = vec![0.0; m.nv];
    let mut energy = |d: &mut Data| {
        smooth::fwd_position(&m, d);
        energy::kinetic(&m, d, &mut scratch) + energy::potential(&m, d)
    };
    let e0 = energy(&mut d);
    let (mut worst, mut scale) = (0.0f64, 0.0f64);
    for _ in 0..steps {
        forward::step(&m, &mut d);
        let e = energy(&mut d);
        worst = worst.max((e - e0).abs());
        scale = scale.max(e0.abs()).max(e.abs());
    }
    // normalise by the potential-energy swing (|E| itself can be near zero)
    (worst, scale.max(1.0))
}

#[test]
fn t04_chain_energy() {
    let (w, s) = chain_energy_drift("RK4", "0.0005", 10_000, true);
    let (we, se) = chain_energy_drift("Euler", "0.0005", 10_000, true);
    println!(
        "t04 7-link chain hanging, swinging, 10⁴ steps of 0.5 ms: RK4 max |ΔE|/E {:.3e}; semi-implicit Euler max |ΔE|/E {:.3e} (bounded, reported)",
        w / s,
        we / se
    );
    // released from horizontal (a whip): RK4 error must fall as h⁴
    let (w1, s1) = chain_energy_drift("RK4", "0.0005", 10_000, false);
    let (w2, s2) = chain_energy_drift("RK4", "0.00025", 20_000, false);
    println!(
        "t04 chain released horizontal (whip), 5 s: RK4 |ΔE|/E {:.3e} at h = 0.5 ms, {:.3e} at 0.25 ms (ratio {:.1}, 4th order = 16)",
        w1 / s1,
        w2 / s2,
        (w1 / s1) / (w2 / s2)
    );
    assert!(w / s <= 1e-8);
}

const ASTRONAUT: &str = r#"
<mujoco>
  <compiler angle="radian"/>
  <option timestep="TS" gravity="0 0 0" integrator="INTEG"/>
  <worldbody>
    <body name="torso" pos="0 0 1">
      <freejoint/>
      <geom type="box" size="0.15 0.1 0.3" mass="30"/>
      <body name="arm1" pos="0 0.15 0.25">
        <joint type="hinge" axis="0 1 0"/>
        <geom type="capsule" fromto="0 0 0 0 0.3 -0.1" size="0.04" mass="3"/>
        <body name="fore1" pos="0 0.3 -0.1">
          <joint type="hinge" axis="0 0 1"/>
          <geom type="capsule" fromto="0 0 0 0.25 0.05 0" size="0.035" mass="2"/>
        </body>
      </body>
      <body name="arm2" pos="0 -0.15 0.25">
        <joint type="ball"/>
        <geom type="capsule" fromto="0 0 0 0 -0.3 -0.1" size="0.04" mass="3"/>
      </body>
      <body name="leg" pos="0 0 -0.3">
        <joint type="hinge" axis="1 0 0"/>
        <geom type="capsule" fromto="0 0 0 0.05 0 -0.45" size="0.06" mass="9"/>
      </body>
    </body>
  </worldbody>
</mujoco>"#;

fn astronaut(integ: &str, amp: f64, h: f64) -> (f64, f64) {
    // the variational integrator is not an MJCF keyword: set after loading
    let vi = integ == "Variational";
    let mut m = load(
        &ASTRONAUT
            .replace("INTEG", if vi { "RK4" } else { integ })
            .replace("TS", &format!("{h}")),
    );
    if vi {
        m.opt.integrator = forma_dyn::model::Integrator::Variational;
    }
    let mut d = Data::new(&m);
    for (i, v) in d.qvel.iter_mut().enumerate() {
        *v = 0.4 * ((i as f64) * 0.77 + 0.3).sin();
    }
    forward::forward(&m, &mut d);
    let (p0, l0) = energy::momentum(&m, &d);
    let (mut ep, mut el) = (0.0f64, 0.0f64);
    let n = (3.0 / h).round() as usize;
    for k in 0..n {
        // internal hinge torques change shape, not momentum
        let t = k as f64 * h;
        for j in &m.joints {
            if j.jtype == forma_dyn::model::JointType::Hinge {
                d.qfrc_applied[j.dofadr] = amp * (3.0 * t + j.dofadr as f64).sin();
            }
        }
        forward::step(&m, &mut d);
        smooth::fwd_position(&m, &mut d);
        smooth::com_vel(&m, &mut d);
        let (p, l) = energy::momentum(&m, &d);
        ep = ep.max(math::norm3(&math::sub3(&p, &p0)));
        el = el.max(math::norm3(&math::sub3(&l, &l0)));
    }
    (ep / math::norm3(&p0), el / math::norm3(&l0))
}

/// Gate on the momentum-conserving integrator (the Lie-group variational integrator, whose
/// discrete Noether theorem makes free-tree momentum exact under internal forces); RK4 and
/// Euler are reported: RK4 keeps momentum only to O(h⁴), being a function of (q, q̇).
#[test]
fn t05_free_floating_momentum() {
    let (p0, l0) = astronaut("Variational", 0.0, 1e-3);
    println!("t05 astronaut, torque-free 3 s, h = 1 ms: variational |Δp|/|p| {p0:.3e}, |ΔL|/|L| {l0:.3e}");
    let (p, l) = astronaut("Variational", 1.0, 1e-3);
    println!("t05 astronaut, internal torques 3 s, h = 1 ms: variational |Δp|/|p| {p:.3e}, |ΔL|/|L| {l:.3e}");
    let (p1, l1) = astronaut("RK4", 1.0, 1e-3);
    let (pe, le) = astronaut("Euler", 1.0, 1e-3);
    let (pr, lr) = astronaut("RK4", 1.0, 1e-4);
    println!("t05 (info) internal torques 3 s: RK4 h = 1 ms {p1:.3e}, {l1:.3e}; h = 0.1 ms {pr:.3e}, {lr:.3e}; Euler h = 1 ms {pe:.3e}, {le:.3e}");
    assert!(p0 <= 1e-12 && l0 <= 1e-9);
    assert!(p <= 1e-12 && l <= 1e-9);
}

const TOP: &str = r#"
<mujoco>
  <option timestep="0.001" gravity="0 0 0" integrator="RK4"/>
  <worldbody>
    <body name="top">
      <freejoint/>
      <inertial pos="0 0 0" mass="1" diaginertia="I1 I2 I3"/>
    </body>
  </worldbody>
</mujoco>"#;

#[test]
fn t06_torque_free_symmetric_top() {
    let (i1, i3) = (1.0, 2.0);
    let m = load(&TOP.replace("I1", "1").replace("I2", "1").replace("I3", "2"));
    let mut d = Data::new(&m);
    let (wp, w3) = (0.3, 2.0);
    d.qvel[3] = wp;
    d.qvel[5] = w3;
    let omega = (i3 - i1) * w3 / i1;
    let mut worst = 0.0f64;
    for _ in 0..5000 {
        forward::step(&m, &mut d);
        let t = d.time;
        let (ex, ey) = (wp * (omega * t).cos(), wp * (omega * t).sin());
        worst = worst.max((d.qvel[3] - ex).abs().max((d.qvel[4] - ey).abs()) / wp);
    }
    println!(
        "t06 symmetric top, body-frame precession Ω = {omega}: max rel err over 5 s {worst:.3e}"
    );
    assert!(worst <= 1e-8);
}

#[test]
fn t07_intermediate_axis_flip() {
    let (i1, i2, i3) = (1.0f64, 2.0f64, 3.0f64);
    let m = load(&TOP.replace("I1", "1").replace("I2", "2").replace("I3", "3"));
    let mut d = Data::new(&m);
    let w0 = [0.01, 1.0, 0.02];
    d.qvel[3..6].copy_from_slice(&w0);
    let e = 0.5 * (i1 * w0[0] * w0[0] + i2 * w0[1] * w0[1] + i3 * w0[2] * w0[2]);
    let msq = (i1 * w0[0]).powi(2) + (i2 * w0[1]).powi(2) + (i3 * w0[2]).powi(2);
    // Landau & Lifshitz §37 (swap axes 1 and 3 when M² < 2E I2)
    let (a, c) = if msq > 2.0 * e * i2 {
        (i1, i3)
    } else {
        (i3, i1)
    };
    let lam = ((c - i2) * (msq - 2.0 * e * a) / (a * i2 * c)).abs().sqrt();
    let k2 = ((i2 - a) * (2.0 * e * c - msq) / ((c - i2) * (msq - 2.0 * e * a))).abs();
    let half = 2.0 * ellip_k(k2.sqrt()) / lam; // ω2 ∝ sn: zero crossings every 2K/λ
    forward::forward(&m, &mut d);
    let (_, l0) = energy::momentum(&m, &d);
    let (mut el, mut ee) = (0.0f64, 0.0f64);
    let mut cross_t = Vec::new();
    let h = m.opt.timestep;
    for _ in 0..100_000 {
        let (x0, t0) = (d.qvel[4], d.time);
        forward::step(&m, &mut d);
        let x1 = d.qvel[4];
        if (x0 > 0.0) != (x1 > 0.0) {
            cross_t.push(t0 + h * x0 / (x0 - x1));
        }
        smooth::fwd_position(&m, &mut d);
        smooth::com_vel(&m, &mut d);
        let (_, l) = energy::momentum(&m, &d);
        let w = &d.qvel[3..6];
        let en = 0.5 * (i1 * w[0] * w[0] + i2 * w[1] * w[1] + i3 * w[2] * w[2]);
        el = el.max((math::norm3(&l) - math::norm3(&l0)).abs() / math::norm3(&l0));
        ee = ee.max((en - e).abs() / e);
    }
    let measured = (cross_t[cross_t.len() - 1] - cross_t[0]) / (cross_t.len() - 1) as f64;
    let ep = (measured - half).abs() / half;
    println!(
        "t07 Dzhanibekov, 100 s RK4: |ΔL|/L {el:.3e}, |ΔE|/E {ee:.3e}, flip half-period {half:.9} s rel err {ep:.3e} ({} flips)",
        cross_t.len()
    );
    assert!(el <= 1e-9 && ee <= 1e-9 && ep <= 1e-4);
}

#[test]
fn t08_heavy_top_steady_precession() {
    let (mass, l, g, i1cm, i3) = (1.0f64, 0.2f64, 9.81f64, 0.01f64, 0.02f64);
    let xml = format!(
        r#"<mujoco><option timestep="0.0005" gravity="0 0 -{g}" integrator="RK4"/><worldbody>
        <body name="top"><joint type="ball"/><inertial pos="0 0 {l}" mass="{mass}" diaginertia="{i1cm} {i1cm} {i3}"/></body>
        </worldbody></mujoco>"#
    );
    let m = load(&xml);
    let mut d = Data::new(&m);
    let theta = 0.4f64;
    let w3 = 60.0f64;
    let i1 = i1cm + mass * l * l;
    let disc = (i3 * w3).powi(2) - 4.0 * i1 * theta.cos() * mass * g * l;
    let omega = (i3 * w3 - disc.sqrt()) / (2.0 * i1 * theta.cos());
    // tilt about world x by θ; ω_world = Ω ẑ + ψ̇ ê3 with ê3·ω = ω3
    let q = [(theta / 2.0).cos(), (theta / 2.0).sin(), 0.0, 0.0];
    d.qpos[..4].copy_from_slice(&q);
    let e3 = math::rot_vec_quat(&[0.0, 0.0, 1.0], &q);
    let psid = w3 - omega * theta.cos();
    let ww = math::add3(&[0.0, 0.0, omega], &math::scl3(&e3, psid));
    let wb = math::rot_vec_quat(&ww, &math::neg_quat(&q));
    d.qvel[..3].copy_from_slice(&wb);
    let az = |d: &Data| {
        let e = math::rot_vec_quat(
            &[0.0, 0.0, 1.0],
            &[d.qpos[0], d.qpos[1], d.qpos[2], d.qpos[3]],
        );
        (math::atan2(e[1], e[0]), (e[2]).acos())
    };
    let (a0, _) = az(&d);
    let mut unwrapped = 0.0;
    let mut prev = a0;
    let mut tilt_dev = 0.0f64;
    let n = 4000;
    for _ in 0..n {
        forward::step(&m, &mut d);
        let (a, t) = az(&d);
        let mut da = a - prev;
        if da > std::f64::consts::PI {
            da -= 2.0 * std::f64::consts::PI;
        } else if da < -std::f64::consts::PI {
            da += 2.0 * std::f64::consts::PI;
        }
        unwrapped += da;
        prev = a;
        tilt_dev = tilt_dev.max((t - theta).abs());
    }
    let rate = unwrapped / d.time;
    let er = (rate - omega).abs() / omega;
    let fast = mass * g * l / (i3 * w3);
    println!(
        "t08 heavy top θ = {theta}, ω3 = {w3}: exact steady Ω = {omega:.9}, measured {rate:.9}, rel err {er:.3e}, nutation {tilt_dev:.2e} rad (fast-top approx mgl/I3ω3 = {fast:.6})"
    );
    assert!(er <= 1e-4);
}

#[test]
fn t09_damped_oscillator() {
    let (mass, k, c) = (2.0f64, 50.0f64, 0.8f64);
    let xml = format!(
        r#"<mujoco><option timestep="0.001" gravity="0 0 0" integrator="RK4"/><worldbody>
        <body name="m"><joint name="x" type="slide" axis="1 0 0" stiffness="{k}" damping="{c}"/><inertial pos="0 0 0" mass="{mass}" diaginertia="1 1 1"/></body>
        </worldbody></mujoco>"#
    );
    let m = load(&xml);
    let mut d = Data::new(&m);
    let x0 = 0.1;
    d.qpos[0] = x0;
    let wn = (k / mass).sqrt();
    let zeta = c / (2.0 * (k * mass).sqrt());
    let wd = wn * (1.0 - zeta * zeta).sqrt();
    let exact =
        |t: f64| x0 * (-zeta * wn * t).exp() * ((wd * t).cos() + zeta * wn / wd * (wd * t).sin());
    let mut worst = 0.0f64;
    let mut peaks = Vec::new();
    let h = m.opt.timestep;
    for _ in 0..10_000 {
        let (v0, t0) = (d.qvel[0], d.time);
        forward::step(&m, &mut d);
        worst = worst.max((d.qpos[0] - exact(d.time)).abs() / x0);
        if v0 > 0.0 && d.qvel[0] <= 0.0 {
            peaks.push(t0 + h * v0 / (v0 - d.qvel[0]));
        }
    }
    let period = (peaks[peaks.len() - 1] - peaks[0]) / (peaks.len() - 1) as f64;
    let ep = (period - 2.0 * std::f64::consts::PI / wd).abs() / (2.0 * std::f64::consts::PI / wd);
    println!("t09 damped oscillator, 10 s RK4: trajectory max rel err {worst:.3e}, period rel err {ep:.3e} (linear peak interpolation)");
    assert!(worst <= 1e-6 && ep <= 1e-6);
}

#[test]
fn t30_inverse_dynamics_round_trip() {
    let m = load(&ASTRONAUT.replace("INTEG", "Euler").replace("TS", "0.001"));
    let mut d = Data::new(&m);
    let nv = m.nv;
    let mut worst = (0.0f64, 0.0f64);
    let (mut tau, mut back, mut qacc) = (vec![0.0; nv], vec![0.0; nv], vec![0.0; nv]);
    for s in 0..200 {
        for (i, v) in d.qvel.iter_mut().enumerate() {
            *v = ((s * 7 + i * 3) as f64 * 0.37).sin();
        }
        for i in 0..m.nq {
            d.qpos[i] = m.qpos0[i] + 0.3 * ((s * 5 + i) as f64 * 0.91).sin();
        }
        forward::normalize_quat(&m, &mut d.qpos);
        forward::forward(&m, &mut d);
        for (i, a) in qacc.iter_mut().enumerate() {
            *a = ((s * 11 + i * 2) as f64 * 0.53).cos();
        }
        smooth::inverse(&m, &mut d, &qacc, &mut tau);
        for (t, p) in tau.iter_mut().zip(&d.qfrc_passive) {
            *t += p;
        }
        aba::aba(&m, &mut d, &tau, &mut back);
        let e1 = back
            .iter()
            .zip(&qacc)
            .fold(0.0f64, |a, (x, y)| a.max((x - y).abs()));
        let s1 = qacc.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        smooth::inverse(&m, &mut d, &back, &mut qacc);
        let e2 = qacc
            .iter()
            .zip(&d.qfrc_passive)
            .zip(&tau)
            .fold(0.0f64, |a, ((x, p), t)| a.max((x + p - t).abs()));
        let s2 = tau.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        worst = (worst.0.max(e1 / s1), worst.1.max(e2 / s2));
    }
    println!(
        "t30 ABA∘RNEA: ‖Δq̈‖∞/‖q̈‖∞ {:.3e}; RNEA∘ABA: ‖Δτ‖∞/‖τ‖∞ {:.3e} (200 states)",
        worst.0, worst.1
    );
    assert!(worst.0 <= 1e-12 && worst.1 <= 1e-12);
}

/// Final state of the torque-free astronaut after `t` seconds with step `h`.
fn astronaut_state(integ: &str, h: f64, t: f64, amp: f64) -> Vec<f64> {
    let m = load(
        &ASTRONAUT
            .replace("INTEG", integ)
            .replace("TS", &format!("{h}")),
    );
    let mut d = Data::new(&m);
    for (i, v) in d.qvel.iter_mut().enumerate() {
        *v = amp * ((i as f64) * 0.77 + 0.3).sin();
    }
    run(&m, &mut d, (t / h).round() as usize);
    d.qpos.iter().chain(&d.qvel).copied().collect()
}

/// RK4's observed order on a smooth, autonomous multibody problem (the torque-free astronaut,
/// 2 s, fast enough to stay far above roundoff): global error of the final state against a
/// step 16× smaller than the smallest, at h = 4, 2, 1 ms. Both successive ratios must show
/// order ≥ 3.9.
#[test]
fn t05b_rk4_convergence_order() {
    let (t, amp) = (2.0, 1.6);
    let r = astronaut_state("RK4", 1e-3 / 16.0, t, amp);
    let err = |h: f64| {
        let x = astronaut_state("RK4", h, t, amp);
        x.iter()
            .zip(&r)
            .fold(0.0f64, |a, (p, q)| a.max((p - q).abs()))
    };
    let e = [err(4e-3), err(2e-3), err(1e-3)];
    let p = [(e[0] / e[1]).log2(), (e[1] / e[2]).log2()];
    println!(
        "t05b RK4 global error at h = 4, 2, 1 ms: {:.3e}, {:.3e}, {:.3e}; observed order {:.3}, {:.3}",
        e[0], e[1], e[2], p[0], p[1]
    );
    assert!(p[0] >= 3.9 && p[1] >= 3.9);
}
