//! Contact gates with closed forms (R18 §3 suite): resting forces, sliding, stick–slip,
//! rolling, impact, stacking, a two-sided grasp, the Painlevé rod; compliance-implied
//! penetration, no energy created by contact, and friction that never does positive work.
//! Contacts come from the crate's reference narrowphase.
//!
//! Every test runs under two contact profiles and both cones: the engine default
//! ([`ContactProfile::forma`]) is gated; MuJoCo's defaults
//! ([`ContactProfile::mujoco_defaults`], the parity profile) are reported, each number marked
//! with whether it would meet the gate. No test sets `impratio` or `solref`: the closed-form
//! predictions read the parameters of the active profile.

use forma_dyn::contact::reference::ReferenceContacts;
use forma_dyn::contact::Contact;
use forma_dyn::model::{Cone, ContactDamping, ContactProfile};
use forma_dyn::solver::EfcType;
use forma_dyn::{energy, forward, mjcf, smooth, solver, Data, Model};

const G: f64 = 9.81;

/// One configuration of a test: a profile with a cone, gated or reported.
#[derive(Clone, Copy)]
struct Run {
    label: &'static str,
    p: ContactProfile,
    gated: bool,
}

/// The Forma profile (gated) and MuJoCo's defaults (reported), each with both cones.
fn runs() -> [Run; 4] {
    let f = ContactProfile::forma();
    let mj = ContactProfile::mujoco_defaults();
    [
        Run {
            label: "forma elliptic",
            p: ContactProfile {
                cone: Cone::Elliptic,
                ..f
            },
            gated: true,
        },
        Run {
            label: "forma pyramidal",
            p: ContactProfile {
                cone: Cone::Pyramidal,
                ..f
            },
            gated: true,
        },
        Run {
            label: "mujoco elliptic",
            p: ContactProfile {
                cone: Cone::Elliptic,
                ..mj
            },
            gated: false,
        },
        Run {
            label: "mujoco pyramidal",
            p: ContactProfile {
                cone: Cone::Pyramidal,
                ..mj
            },
            gated: false,
        },
    ]
}

/// Collects gate results: gated runs fail the test (after every number is printed),
/// reported runs only print.
#[derive(Default)]
struct Gates {
    fails: Vec<String>,
}

impl Gates {
    fn check(&mut self, r: &Run, ok: bool, what: String) {
        let tag = match (r.gated, ok) {
            (true, true) => "pass",
            (true, false) => "FAIL",
            (false, true) => "reported, meets gate",
            (false, false) => "reported, exceeds gate",
        };
        println!("  [{tag}] {}: {what}", r.label);
        if r.gated && !ok {
            self.fails.push(format!("{}: {what}", r.label));
        }
    }

    fn done(self) {
        assert!(self.fails.is_empty(), "{:#?}", self.fails);
    }
}

fn load(xml: &str, r: &Run) -> Model {
    mjcf::load_str_with(xml, &r.p).unwrap_or_else(|e| panic!("{e}\n{xml}"))
}

/// The inverse weight `w` that turns the per-contact normal force at rest into the
/// compliance: `f_n = d(x)²·K·|x| / ((1 − d)·w)`. `tran` is the bodies' translational
/// `invweight0` sum (MuJoCo's `diagApprox` of the normal). Every model but MuJoCo's soft
/// pyramidal cone has `w = tran`; there the `2(dim − 1)` edges each carry
/// `R = 2(μ₀²/impratio)·(1 + μ₀²)·tran·(1 − d)/d`, so `w = μ₀²(1 + μ₀²)·tran/((dim − 1)·impratio)`.
fn w_normal(m: &Model, c: &Contact, tran: f64) -> f64 {
    if m.opt.cone == Cone::Pyramidal && m.opt.contact_damping == ContactDamping::Solref && c.dim > 1
    {
        let f0 = c.friction[0];
        f0 * f0 * (1.0 + f0 * f0) * tran / ((c.dim - 1) as f64 * m.opt.impratio)
    } else {
        tran
    }
}

/// Penetration `x < 0` at which a contact carries `f` at rest (fixed point of
/// `f = d(x)²·K·|x| / ((1 − d(x))·w)`).
fn rest_depth(m: &Model, c: &Contact, f: f64, tran: f64) -> f64 {
    let (k, _) = solver::stiffness_damping(&c.solref, &c.solimp, m.opt.timestep);
    let w = w_normal(m, c, tran);
    let mut x = -1e-4;
    for _ in 0..200 {
        let imp = solver::impedance_at(&c.solimp, x);
        x = -f * (1.0 - imp) * w / (imp * imp * k);
    }
    x
}

/// Acceleration from a least-squares quadratic fit of positions `x(t)`.
#[expect(
    clippy::needless_range_loop,
    reason = "3×3 Gaussian elimination written with indices"
)]
fn fit_acc(t: &[f64], x: &[f64]) -> f64 {
    let n = t.len() as f64;
    let tm = t.iter().sum::<f64>() / n;
    // fit x = c0 + c1 τ + c2 τ² with τ = t − tm by the normal equations
    let mut a = [[0.0f64; 3]; 3];
    let mut b = [0.0f64; 3];
    for (ti, xi) in t.iter().zip(x) {
        let tau = ti - tm;
        let p = [1.0, tau, tau * tau];
        for r in 0..3 {
            for c in 0..3 {
                a[r][c] += p[r] * p[c];
            }
            b[r] += p[r] * xi;
        }
    }
    // Gaussian elimination
    for k in 0..3 {
        for r in k + 1..3 {
            let f = a[r][k] / a[k][k];
            for c in k..3 {
                a[r][c] -= f * a[k][c];
            }
            b[r] -= f * b[k];
        }
    }
    let mut c = [0.0; 3];
    for k in (0..3).rev() {
        let mut s = b[k];
        for j in k + 1..3 {
            s -= a[k][j] * c[j];
        }
        c[k] = s / a[k][k];
    }
    2.0 * c[2]
}

/// Least-squares slope of `y(t)`.
fn fit_slope(t: &[f64], y: &[f64]) -> f64 {
    let n = t.len() as f64;
    let (tm, ym) = (t.iter().sum::<f64>() / n, y.iter().sum::<f64>() / n);
    t.iter()
        .zip(y)
        .map(|(a, b)| (a - tm) * (b - ym))
        .sum::<f64>()
        / t.iter().map(|a| (a - tm) * (a - tm)).sum::<f64>()
}

/// Position of the free body along the downhill direction.
fn downhill_pos(d: &Data, theta: f64) -> f64 {
    d.qpos[0] * theta.cos() - d.qpos[2] * theta.sin()
}

/// A plane (tilted about `y` by `tilt` rad) and one body given as MJCF.
fn scene(opt: &str, tilt: f64, bodies: &str) -> String {
    let (s, c) = ((tilt / 2.0).sin(), (tilt / 2.0).cos());
    format!(
        r#"<mujoco><option {opt}/><worldbody>
<geom name="floor" type="plane" size="0 0 1" quat="{c} 0 {s} 0" friction="FLOORMU 0.005 0.0001"/>
{bodies}</worldbody></mujoco>"#
    )
}

fn step(m: &Model, d: &mut Data, src: &mut ReferenceContacts) {
    forward::step_with(m, d, src).unwrap_or_else(|e| panic!("{e}"));
}

/// Total normal force and per-contact normal forces of the last solve.
fn normal_forces(m: &Model, d: &Data) -> Vec<f64> {
    (0..d.contacts.len())
        .map(|i| solver::contact_force(m, d, i)[0])
        .collect()
}

fn total_energy(m: &Model, d: &Data) -> f64 {
    let mut dd = d.clone();
    smooth::fwd_position(m, &mut dd);
    let mut s = vec![0.0; m.nv];
    energy::kinetic(m, &dd, &mut s) + energy::potential(m, &dd)
}

const BOX: &str = r#"<body name="box" pos="0 0 0.1"><freejoint/>
<geom type="box" size="0.1 0.1 0.1" mass="2" friction="1 0.005 0.0001"/></body>"#;

/// R18 #31 and #24: a box at rest carries `mg` in total (≤ 1e-6 relative) and `mg/4` at each
/// corner (≤ 1 %); its penetration equals the compliance the parameters imply (≤ 1e-6
/// relative; [`rest_depth`]).
#[test]
fn resting_box_forces_and_compliance() {
    let mut g = Gates::default();
    for r in runs() {
        let xml = scene("timestep=\"0.002\"", 0.0, BOX).replace("FLOORMU", "1");
        let m = load(&xml, &r);
        let mut d = Data::new(&m);
        let mut src = ReferenceContacts::new();
        for _ in 0..1500 {
            step(&m, &mut d, &mut src);
        }
        forward::forward_with(&m, &mut d, &mut src).expect("forward");
        let f = normal_forces(&m, &d);
        let mg = 2.0 * G;
        let sum: f64 = f.iter().sum();
        let worst_leg = f
            .iter()
            .fold(0.0f64, |a, x| a.max((x / (mg / 4.0) - 1.0).abs()));
        let x = rest_depth(&m, &d.contacts[0], mg / 4.0, m.body_invweight0[1][0]);
        let dist: Vec<f64> = d.contacts.iter().map(|c| c.dist).collect();
        let worst_pen = dist
            .iter()
            .fold(0.0f64, |a, dd| a.max((dd / x - 1.0).abs()));
        g.check(
            &r,
            f.len() == 4
                && (sum / mg - 1.0).abs() <= 1e-6
                && worst_leg <= 0.01
                && worst_pen <= 1e-6,
            format!(
                "{} contacts, Σf_n/mg − 1 = {:.2e}, worst leg |f/(mg/4) − 1| = {worst_leg:.2e}, \
                 penetration {:.4e} m vs predicted {x:.4e} (worst rel {worst_pen:.2e}), |qvel| {:.1e}, {} iterations",
                f.len(),
                sum / mg - 1.0,
                dist[0],
                d.qvel.iter().fold(0.0f64, |a, v| a.max(v.abs())),
                d.efc.stats.iterations
            ),
        );
    }
    g.done();
}

/// A box on the plane, tilted with it, sliding along the downhill direction.
fn incline_box(theta: f64, mu: f64, h: f64, r: &Run) -> (Model, Data) {
    let (s, c) = ((theta / 2.0).sin(), (theta / 2.0).cos());
    let n = [theta.sin(), 0.0, theta.cos()];
    let p = [0.1 * n[0], 0.0, 0.1 * n[2]];
    let body = format!(
        r#"<body name="box" pos="{} {} {}" quat="{c} 0 {s} 0"><freejoint/>
<geom type="box" size="0.1 0.1 0.1" mass="2" friction="{mu} 0.005 0.0001"/></body>"#,
        p[0], p[1], p[2]
    );
    let xml = scene(&format!("timestep=\"{h}\""), theta, &body).replace("FLOORMU", &mu.to_string());
    let m = load(&xml, r);
    let d = Data::new(&m);
    (m, d)
}

/// Velocity of the free body along the downhill direction `(cos θ, 0, −sin θ)`.
fn downhill(d: &Data, theta: f64) -> f64 {
    d.qvel[0] * theta.cos() - d.qvel[2] * theta.sin()
}

/// R18 #10: a block sliding down an incline accelerates at `g(sin θ − μ cos θ)` (gate
/// ≤ 1e-3 m/s²).
#[test]
fn sliding_on_incline() {
    let theta = 20f64.to_radians();
    let mut g = Gates::default();
    for r in runs() {
        for mu in [0.3, 0.1] {
            let (m, mut d) = incline_box(theta, mu, 1e-3, &r);
            let mut src = ReferenceContacts::new();
            let (mut t, mut x) = (Vec::new(), Vec::new());
            for k in 0..2000 {
                step(&m, &mut d, &mut src);
                if k >= 500 {
                    t.push(d.time);
                    x.push(downhill_pos(&d, theta));
                }
            }
            let a = fit_acc(&t, &x);
            let a0 = G * (theta.sin() - mu * theta.cos());
            g.check(
                &r,
                (a - a0).abs() <= 1e-3,
                format!(
                    "incline 20°, μ {mu}: a = {a:.6} m/s² (fit over 0.5–2 s) vs g(sin θ − μ cos θ) = {a0:.6}, error {:.2e}",
                    a - a0
                ),
            );
        }
    }
    g.done();
}

/// R18 #11: at `μ = 1.01 tan θ` the block sticks (creep ≤ 0.1 mm/s after 2 s), at
/// `μ = 0.99 tan θ` it slides at `g(sin θ − μ cos θ)`.
#[test]
fn stick_slip_threshold() {
    let theta = 20f64.to_radians();
    let mut g = Gates::default();
    for r in runs() {
        for ratio in [1.01, 0.99] {
            let mu = ratio * theta.tan();
            let (m, mut d) = incline_box(theta, mu, 1e-3, &r);
            let mut src = ReferenceContacts::new();
            for _ in 0..2000 {
                step(&m, &mut d, &mut src);
            }
            let v = downhill(&d, theta);
            let a0 = G * (theta.sin() - mu * theta.cos());
            if ratio > 1.0 {
                g.check(
                    &r,
                    v.abs() <= 1e-4,
                    format!("μ = 1.01 tan θ: creep {v:.3e} m/s after 2 s"),
                );
            } else {
                // slides: far above the creep bound and accelerating at the Coulomb rate
                g.check(
                    &r,
                    v >= 0.5 * a0 * 2.0 && v >= 100.0 * 1e-4,
                    format!(
                        "μ = 0.99 tan θ: v = {v:.5} m/s after 2 s vs {:.5} (a0 t)",
                        a0 * 2.0
                    ),
                );
            }
        }
    }
    g.done();
}

/// Sliding to rest on a flat plane under Coulomb friction: the distance is `v₀²/(2μg)`; with
/// semi-implicit Euler at step `h` exactly `v₀²/(2μg) − v₀h/2` (gate 1e-3 relative against the
/// discrete value; the error against the continuous value is reported). At rest the box
/// stays (|v| ≤ 0.1 mm/s after 1 s).
#[test]
fn sliding_to_rest_distance() {
    let mut g = Gates::default();
    for r in runs() {
        let (mu, v0, h) = (0.5, 2.0, 1e-3);
        let (m, mut d) = incline_box(0.0, mu, h, &r);
        let mut src = ReferenceContacts::new();
        for _ in 0..300 {
            step(&m, &mut d, &mut src);
        }
        let x0 = d.qpos[0];
        d.qvel[0] = v0;
        let mut t = 0.0;
        while d.qvel[0] > 1e-9 && t < 2.0 {
            step(&m, &mut d, &mut src);
            t += h;
        }
        for _ in 0..1000 {
            step(&m, &mut d, &mut src);
        }
        let dist = d.qpos[0] - x0;
        let cont = v0 * v0 / (2.0 * mu * G);
        let disc = cont - v0 * h / 2.0;
        g.check(
            &r,
            (dist / disc - 1.0).abs() <= 1e-3 && d.qvel[0].abs() <= 1e-4,
            format!(
                "slid {dist:.6} m in {t:.3} s; v0²/(2μg) = {cont:.6} (rel {:.2e}), discrete {disc:.6} (rel {:.2e}); |v| after 1 s at rest {:.1e}",
                dist / cont - 1.0,
                dist / disc - 1.0,
                d.qvel[0].abs()
            ),
        );
    }
    g.done();
}

/// A sphere of radius 0.1 on the plane (tilted by `theta`), `condim` and frictions given.
fn sphere_on(theta: f64, condim: usize, fr: [f64; 3], h: f64, r: &Run) -> (Model, Data) {
    let n = [theta.sin(), 0.0, theta.cos()];
    let body = format!(
        r#"<body name="ball" pos="{} 0 {}"><freejoint/>
<geom type="sphere" size="0.1" mass="1" condim="{condim}" friction="{} {} {}"/></body>"#,
        0.1 * n[0],
        0.1 * n[2],
        fr[0],
        fr[1],
        fr[2]
    );
    let xml = scene(&format!("timestep=\"{h}\""), theta, &body).replace(
        r#"friction="FLOORMU 0.005 0.0001""#,
        r#"friction="0.00001 0.00001 0.00001""#,
    );
    let m = load(&xml, r);
    let d = Data::new(&m);
    (m, d)
}

/// R18 #12: a solid sphere rolls down an incline at `g sin θ/(1 + I/mr²) = 5/7 g sin θ`
/// (gate ≤ 0.1 %) without slipping (slip velocity at the contact ≤ 0.1 mm/s).
#[test]
fn rolling_down_incline() {
    let theta = 20f64.to_radians();
    let mut g = Gates::default();
    for r in runs() {
        let (m, mut d) = sphere_on(theta, 3, [1.0, 0.005, 0.0001], 1e-3, &r);
        let mut src = ReferenceContacts::new();
        let (mut t, mut x) = (Vec::new(), Vec::new());
        for k in 0..1000 {
            step(&m, &mut d, &mut src);
            if k >= 200 {
                t.push(d.time);
                x.push(downhill_pos(&d, theta));
            }
        }
        let a = fit_acc(&t, &x);
        let a0 = G * theta.sin() * 5.0 / 7.0;
        forward::forward_with(&m, &mut d, &mut src).expect("forward");
        // slip: velocity of the ball's material point at the contact point, v + ω × (p − x)
        // (what the friction rows see; the contact point sits below the undeformed radius
        // by half the penetration)
        let w = [d.qvel[3], d.qvel[4], d.qvel[5]];
        let pc = d.contacts[0].pos;
        let rr = [pc[0] - d.qpos[0], pc[1] - d.qpos[1], pc[2] - d.qpos[2]];
        let slip = [
            d.qvel[0] + w[1] * rr[2] - w[2] * rr[1],
            d.qvel[1] + w[2] * rr[0] - w[0] * rr[2],
            d.qvel[2] + w[0] * rr[1] - w[1] * rr[0],
        ];
        let slip = (slip[0] * slip[0] + slip[1] * slip[1] + slip[2] * slip[2]).sqrt();
        g.check(
            &r,
            (a / a0 - 1.0).abs() <= 1e-3 && slip <= 1e-4,
            format!(
                "rolling sphere: a = {a:.6} vs 5/7 g sin θ = {a0:.6} (rel {:.2e}); slip {slip:.2e} m/s",
                a / a0 - 1.0
            ),
        );
    }
    g.done();
}

/// R18 #13: a bowling ball launched sliding (`v₀`, no spin) starts rolling at
/// `t = 2v₀/(7μg)` with `v = 5v₀/7` (gate ≤ 0.5 %).
#[test]
fn bowling_ball() {
    let mut g = Gates::default();
    for r in runs() {
        let (mu, v0, h) = (0.2, 3.0, 1e-3);
        let (m, mut d) = sphere_on(0.0, 3, [mu, 0.005, 0.0001], h, &r);
        let mut src = ReferenceContacts::new();
        for _ in 0..200 {
            step(&m, &mut d, &mut src);
        }
        d.qvel[0] = v0;
        // the slip falls linearly while sliding: fit it over slip ∈ (0.2, 0.9)·v₀ and
        // extrapolate to zero
        let (mut ts, mut ss) = (Vec::new(), Vec::new());
        let mut t = 0.0;
        for _ in 0..1500 {
            step(&m, &mut d, &mut src);
            t += h;
            let slip = d.qvel[0] - 0.1 * d.qvel[4];
            if slip > 0.2 * v0 && slip < 0.9 * v0 {
                ts.push(t);
                ss.push(slip);
            }
        }
        let k = fit_slope(&ts, &ss);
        let n = ts.len() as f64;
        let (tm, sm) = (ts.iter().sum::<f64>() / n, ss.iter().sum::<f64>() / n);
        let t_roll = tm - sm / k;
        let (tr0, vr0) = (2.0 * v0 / (7.0 * mu * G), 5.0 * v0 / 7.0);
        g.check(
            &r,
            (t_roll / tr0 - 1.0).abs() <= 5e-3 && (d.qvel[0] / vr0 - 1.0).abs() <= 5e-3,
            format!(
                "bowling ball: rolls at t = {t_roll:.4} s (rel {:.2e}) with v = {:.5} (rel {:.2e})",
                t_roll / tr0 - 1.0,
                d.qvel[0],
                d.qvel[0] / vr0 - 1.0
            ),
        );
    }
    g.done();
}

/// `condim` 4 and 6: a sphere spinning about the normal stops after
/// `t = I ω₀/(μ_spin m g)`; a sphere rolling with rolling friction `μ_roll` decelerates at
/// `μ_roll g/(r (1 + I/mr²))` (MuJoCo's torsional and rolling friction are torques bounded by
/// `μ·f_n`). Gate 1 %.
#[test]
fn torsional_and_rolling_friction() {
    let h = 1e-3;
    let mut g = Gates::default();
    for r in runs() {
        let (mu_s, w0) = (0.02, 10.0);
        let (m, mut d) = sphere_on(0.0, 4, [1.0, mu_s, 0.0001], h, &r);
        let mut src = ReferenceContacts::new();
        for _ in 0..200 {
            step(&m, &mut d, &mut src);
        }
        d.qvel[5] = w0;
        let i = 0.4 * 1.0 * 0.01;
        // the spin falls linearly at μ_spin m g / I: fit it over ω ∈ (0.2, 0.9)·ω₀
        let (mut ts, mut ws) = (Vec::new(), Vec::new());
        for _ in 0..300 {
            step(&m, &mut d, &mut src);
            if d.qvel[5] > 0.2 * w0 && d.qvel[5] < 0.9 * w0 {
                ts.push(d.time);
                ws.push(d.qvel[5]);
            }
        }
        let slope = fit_slope(&ts, &ws);
        let s0 = -mu_s * 1.0 * G / i;
        g.check(
            &r,
            (slope / s0 - 1.0).abs() <= 0.01,
            format!(
                "condim 4: spin deceleration {slope:.5} rad/s² vs μ_spin m g / I = {s0:.5} (rel {:.2e})",
                slope / s0 - 1.0
            ),
        );
        let (mu_r, v0) = (0.01, 1.0);
        let (m, mut d) = sphere_on(0.0, 6, [1.0, 0.005, mu_r], h, &r);
        for _ in 0..200 {
            step(&m, &mut d, &mut src);
        }
        d.qvel[0] = v0;
        d.qvel[4] = v0 / 0.1;
        let mut v = Vec::new();
        for k in 0..400 {
            step(&m, &mut d, &mut src);
            if k == 99 || k == 399 {
                v.push(d.qvel[0]);
            }
        }
        let a = (v[1] - v[0]) / 0.3;
        let a0 = -mu_r * G / (0.1 * 1.4);
        g.check(
            &r,
            (a / a0 - 1.0).abs() <= 0.01,
            format!(
                "condim 6: rolling deceleration {a:.5} vs μ_r g/(r(1 + I/mr²)) = {a0:.5} (rel {:.2e})",
                a / a0 - 1.0
            ),
        );
    }
    g.done();
}

/// Two spheres colliding head-on without gravity (`a` 1 kg at 1 m/s, `b` 2 kg at −0.25 m/s),
/// optional geom attributes `extra`; returns the worst momentum error over 3 s and the final
/// velocities relative to the common velocity.
fn head_on(r: &Run, extra: &str) -> (f64, f64, f64) {
    let xml = format!(
        r#"<mujoco><option gravity="0 0 0" timestep="0.001"/><worldbody>
<body name="a" pos="-0.3 0 0"><freejoint/><geom type="sphere" size="0.1" mass="1" condim="1" {extra}/></body>
<body name="b" pos="0.3 0 0"><freejoint/><geom type="sphere" size="0.1" mass="2" condim="1" {extra}/></body>
</worldbody></mujoco>"#
    );
    let m = load(&xml, r);
    let mut d = Data::new(&m);
    d.qvel[0] = 1.0;
    d.qvel[6] = -0.25;
    let p0 = 1.0 * 1.0 + 2.0 * -0.25;
    let vc = p0 / 3.0;
    let mut src = ReferenceContacts::new();
    let mut worst = 0.0f64;
    for _ in 0..3000 {
        step(&m, &mut d, &mut src);
        let p = [
            d.qvel[0] + 2.0 * d.qvel[6],
            d.qvel[1] + 2.0 * d.qvel[7],
            d.qvel[2] + 2.0 * d.qvel[8],
        ];
        worst = worst.max((p[0] - p0).abs()).max(p[1].abs()).max(p[2].abs());
    }
    (worst, d.qvel[0] / vc - 1.0, d.qvel[6] / vc - 1.0)
}

/// R18 #18 (e = 0): two spheres collide head-on without gravity. Momentum is conserved to
/// rounding at every step (≤ 1e-12) and the impact is perfectly inelastic (both final
/// velocities within 1 % of the common velocity). MuJoCo's soft contact releases when its
/// spring–damper force reaches zero, which leaves a residual restitution that falls with the
/// damping ratio `ζ` (`solref[1]`): the sweep is reported (momentum gated for every `ζ`,
/// restitution at `ζ = 20` as before).
#[test]
fn head_on_inelastic_impact() {
    let mut g = Gates::default();
    for r in runs().into_iter().filter(|r| r.p.cone == Cone::Elliptic) {
        let (worst, ea, eb) = head_on(&r, "");
        g.check(
            &r,
            worst <= 1e-12 && ea.abs() <= 0.01 && eb.abs() <= 0.01,
            format!("head-on, profile solref: |Δp| ≤ {worst:.2e} over 3 s; final v rel to common {ea:.2e}, {eb:.2e}"),
        );
    }
    let r = runs()[2];
    for zeta in [1.0, 2.0, 4.0, 10.0, 20.0] {
        let (worst, ea, eb) = head_on(&r, &format!(r#"solref="0.02 {zeta}""#));
        println!(
            "  [sweep] {}: head-on ζ = {zeta}: |Δp| ≤ {worst:.2e}; final v rel to common {ea:.2e}, {eb:.2e}",
            r.label
        );
        assert!(worst <= 1e-12);
        if zeta >= 20.0 {
            assert!(ea.abs() <= 0.01 && eb.abs() <= 0.01);
        }
    }
    g.done();
}

/// Energy is never created by contact: drops and throws of a box, a sphere and a capsule,
/// with friction (sliding, rolling, spinning) and without, both cones: while in contact the
/// mechanical energy (kinetic plus gravity) never exceeds its value at touchdown (the
/// contact is a passive spring–damper whose stored energy is not counted, and Coulomb
/// friction dissipates). Gate: no contact step ends above `E_touchdown + 1e-12·|E₀|`.
#[test]
fn contact_never_creates_energy() {
    let bodies = [
        r#"<body pos="0 0 0.6" quat="0.9 0.3 0.2 0.1"><freejoint/><geom type="box" size="0.1 0.07 0.05" mass="2" FR/></body>"#,
        r#"<body pos="0 0 0.4"><freejoint/><geom type="sphere" size="0.1" mass="1" condim="6" FR/></body>"#,
        r#"<body pos="0 0 0.5" quat="0.8 0.6 0 0"><freejoint/><geom type="capsule" size="0.05 0.2" mass="1.5" condim="4" FR/></body>"#,
    ];
    let mut g = Gates::default();
    for r in runs() {
        let mut worst = f64::NEG_INFINITY;
        for fr in [
            r#"friction="0.8 0.01 0.001""#,
            r#"friction="0.00001 0.00001 0.00001""#,
        ] {
            for (bi, b) in bodies.iter().enumerate() {
                let xml = scene("timestep=\"0.002\"", 0.0, &b.replace("FR", fr))
                    .replace("FLOORMU", "0.00001");
                let m = load(&xml, &r);
                let mut d = Data::new(&m);
                d.qvel[..6].copy_from_slice(&[1.0, -0.5, 0.0, 3.0, -2.0, 5.0]);
                let mut src = ReferenceContacts::new();
                let e0 = total_energy(&m, &d);
                // reference: the energy of the last contact-free state (contact may only
                // remove energy from what the body had when it touched down)
                let mut eref = e0;
                let mut up = f64::NEG_INFINITY;
                for _ in 0..1500 {
                    step(&m, &mut d, &mut src);
                    let e = total_energy(&m, &d);
                    if d.contacts.is_empty() {
                        eref = e;
                    } else {
                        up = up.max((e - eref) / e0.abs());
                    }
                }
                let e1 = total_energy(&m, &d);
                println!(
                    "  {} body {bi} {}: max (E − E_touchdown)/|E0| = {up:.2e}, final (E − E0)/|E0| {:.3e}",
                    r.label,
                    if fr.contains("0.8") {
                        "friction"
                    } else {
                        "frictionless"
                    },
                    (e1 - e0) / e0.abs()
                );
                worst = worst.max(up);
            }
        }
        g.check(
            &r,
            worst <= 1e-12,
            format!("worst (E − E_touchdown)/|E0| = {worst:.2e}"),
        );
    }
    g.done();
}

/// Friction never does positive work. Random scenes (boxes, or spheres and capsules, piled
/// on the plane and on each other, random poses, velocities, frictions, `condim` 1/3/4/6, both
/// cones, h ∈ {0.5, 1, 2} ms): at every step the work of the friction forces over the step,
/// `h·Σ f_k·(J_k v⁺)` (the contact-frame friction components against the end-of-step
/// velocity), is ≤ 0 under the Forma profile (`aref = −J v/h`, so `J v⁺ = h·y` and the
/// friction cost is convex with its minimum at `y = 0`: `fᵀy ≤ 0`). Gate: `≤ 1e-12` of the
/// rounding scale `h·Σ_k |f_k|·Σ_i |J_ki|·(|v_i| + h·|a_i|)`. MuJoCo's soft model is
/// reported.
#[test]
fn friction_never_does_positive_work() {
    let mut g = Gates::default();
    let mut rng = 0x9e37_79b9_7f4a_7c15u64;
    let mut u = move || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        (rng >> 11) as f64 / (1u64 << 53) as f64
    };
    let mut scenes = Vec::new();
    for _ in 0..40 {
        let nb = 1 + (u() * 4.0) as usize;
        let boxes = u() < 0.5;
        let mut bodies = String::new();
        for k in 0..nb {
            let condim = [1, 3, 4, 6][(u() * 4.0) as usize];
            let fr = format!(
                r#"friction="{:.3} {:.4} {:.5}" condim="{condim}""#,
                0.05 + 1.45 * u(),
                0.05 * u(),
                0.01 * u()
            );
            // the reference narrowphase pairs boxes with boxes and planes, and spheres and
            // capsules with each other and planes: a scene is boxes or round bodies
            let kind = if boxes { 0 } else { 1 + (u() * 2.0) as usize };
            let geom = match kind {
                0 => format!(
                    r#"<geom type="box" size="{:.3} {:.3} {:.3}" mass="{:.2}" {fr}/>"#,
                    0.04 + 0.08 * u(),
                    0.04 + 0.08 * u(),
                    0.04 + 0.08 * u(),
                    0.3 + 3.0 * u()
                ),
                1 => format!(
                    r#"<geom type="sphere" size="{:.3}" mass="{:.2}" {fr}/>"#,
                    0.04 + 0.08 * u(),
                    0.3 + 3.0 * u()
                ),
                _ => format!(
                    r#"<geom type="capsule" size="{:.3} {:.3}" mass="{:.2}" {fr}/>"#,
                    0.03 + 0.05 * u(),
                    0.05 + 0.15 * u(),
                    0.3 + 3.0 * u()
                ),
            };
            let q = [u() - 0.5, u() - 0.5, u() - 0.5, u() - 0.5];
            bodies += &format!(
                r#"<body pos="{:.3} {:.3} {:.3}" quat="{:.3} {:.3} {:.3} {:.3}"><freejoint/>{geom}</body>"#,
                0.25 * (u() - 0.5),
                0.25 * (u() - 0.5),
                0.08 + 0.15 * k as f64 + 0.05 * u(),
                q[0] + 1.5,
                q[1],
                q[2],
                q[3]
            );
        }
        let h = [0.0005, 0.001, 0.002][(u() * 3.0) as usize];
        let mut v = vec![0.0; 6 * nb];
        for (i, x) in v.iter_mut().enumerate() {
            *x = if i % 6 < 3 { 2.0 } else { 10.0 } * (u() - 0.5);
        }
        scenes.push((h, bodies, v, (u() * 1.2).to_string()));
    }
    for r in runs() {
        let (mut worst, mut steps, mut slipping) = (f64::NEG_INFINITY, 0usize, 0usize);
        for (h, bodies, v0, floor_mu) in &scenes {
            let xml = scene(&format!("timestep=\"{h}\""), 0.0, bodies).replace("FLOORMU", floor_mu);
            let m = load(&xml, &r);
            let mut d = Data::new(&m);
            for b in 0..v0.len() / 6 {
                d.qvel[6 * b..6 * b + 6].copy_from_slice(&v0[6 * b..6 * b + 6]);
            }
            let mut src = ReferenceContacts::new();
            for _ in 0..150 {
                step(&m, &mut d, &mut src);
                let (w, scale, sl) = friction_work(&m, &d, *h);
                if scale > 0.0 {
                    steps += 1;
                    slipping += sl;
                    worst = worst.max(w / scale);
                }
            }
        }
        g.check(
            &r,
            worst <= 1e-12,
            format!(
                "{} scenes, {steps} steps with friction: worst friction work per step / its rounding scale = {worst:.2e} ({slipping} sliding contact-steps)",
                scenes.len()
            ),
        );
    }
    g.done();
}

/// Work of the friction forces of the last solve over the step just taken, `h·Σ f_k·(J_k v⁺)`
/// with `J_k` the contact-frame friction rows (pyramidal edges recombined:
/// `J_t = (J₊ − J₋)/(2μ)`), its rounding scale `h·Σ_k |f_k|·Σ_i |J_ki|·(|v_i| + h·|a_i|)`,
/// and the number of sliding contacts.
fn friction_work(m: &Model, d: &Data, h: f64) -> (f64, f64, usize) {
    let e = &d.efc;
    let nv = m.nv;
    let jrow = |r: usize| &e.j[r * nv..(r + 1) * nv];
    let dot = |a: &[f64]| a.iter().zip(&d.qvel).map(|(x, y)| x * y).sum::<f64>();
    // rounding scale of J·v⁺ with v⁺ = v + h·a: Σ |J_i|·(|v_i| + h·|a_i|)
    let mag = |a: &[f64]| {
        a.iter()
            .zip(d.qvel.iter().zip(&d.qacc))
            .map(|(x, (v, acc))| x.abs() * ((v - h * acc).abs() + h * acc.abs()))
            .sum::<f64>()
    };
    let (mut w, mut s, mut sl) = (0.0, 0.0, 0);
    for (ci, c) in d.contacts.iter().enumerate() {
        let Some(&adr) = e.efc_adr.get(ci) else {
            continue;
        };
        if adr == usize::MAX || c.dim == 1 {
            continue;
        }
        let f = solver::contact_force(m, d, ci);
        let mut slide = false;
        for (k, &fk) in f.iter().enumerate().take(c.dim).skip(1) {
            let (vk, mk) = match e.typ[adr] {
                EfcType::ContactPyramidal => {
                    let (p, q) = (jrow(adr + 2 * (k - 1)), jrow(adr + 2 * (k - 1) + 1));
                    let mu2 = 2.0 * c.friction[k - 1];
                    ((dot(p) - dot(q)) / mu2, (mag(p) + mag(q)) / mu2)
                }
                _ => (dot(jrow(adr + k)), mag(jrow(adr + k))),
            };
            w += h * fk * vk;
            s += h * fk.abs() * mk;
            slide |= vk.abs() > 1e-6;
        }
        sl += usize::from(slide);
    }
    (w, s, sl)
}

/// No penetration beyond the compliance the parameters imply: a sphere dropped on the plane
/// feels, while in contact, the reference acceleration `−d·B·ẋ − d²·K·x` blended with
/// `(1 − d)` of gravity (`B = 1/h` at velocity level, MuJoCo's `B` from `solref` otherwise),
/// so its deepest penetration cannot exceed the depth at which the spring work
/// `∫ d(s)²·K·s ds` equals the impact energy plus the work of `(1 − d)·g` (damping only
/// shortens it); the impact speed is the free-fall speed at the surface from the last
/// contact-free state. Three drop heights (gate: measured ≤ bound); the ratio is reported.
#[test]
fn penetration_within_compliance_bound() {
    let mut g = Gates::default();
    for r in runs().into_iter().filter(|r| r.p.cone == Cone::Elliptic) {
        for z0 in [0.12, 0.3, 1.0] {
            let body = format!(
                r#"<body pos="0 0 {z0}"><freejoint/><geom type="sphere" size="0.1" mass="1" condim="1"/></body>"#
            );
            let xml = scene("timestep=\"0.001\"", 0.0, &body).replace("FLOORMU", "1");
            let m = load(&xml, &r);
            let mut d = Data::new(&m);
            let mut src = ReferenceContacts::new();
            let mut deepest = 0.0f64;
            let mut v_impact = 0.0;
            for _ in 0..3000 {
                if d.contacts.is_empty() {
                    // free-fall speed at the surface from the last contact-free state
                    let gap = d.qpos[2] - 0.1;
                    v_impact = (d.qvel[2] * d.qvel[2] + 2.0 * G * gap.max(0.0)).sqrt();
                }
                step(&m, &mut d, &mut src);
                for c in &d.contacts {
                    deepest = deepest.min(c.dist);
                }
            }
            let c = d.contacts[0];
            let (k, _) = solver::stiffness_damping(&c.solref, &c.solimp, m.opt.timestep);
            // bound: smallest x < 0 with ∫₀^|x| (d² K s − (1−d) g) ds ≥ ½ v²
            let (mut x, mut work, dx) = (0.0f64, 0.0f64, 1e-7);
            while work < 0.5 * v_impact * v_impact && x < 1.0 {
                let imp = solver::impedance_at(&c.solimp, -(x + 0.5 * dx));
                work += (imp * imp * k * (x + 0.5 * dx) - (1.0 - imp) * G) * dx;
                x += dx;
            }
            g.check(
                &r,
                -deepest <= x,
                format!(
                    "drop from {z0} m (impact {v_impact:.3} m/s): deepest {:.4e} m, bound {:.4e} m (ratio {:.3})",
                    -deepest,
                    x,
                    -deepest / x
                ),
            );
        }
    }
    g.done();
}

/// R18 #21: a stack of 10 boxes rests for 60 s: horizontal drift ≤ 1 mm, the sag equals the
/// compliance the parameters imply at every interface ([`rest_depth`] per corner with `w`
/// the two bodies' `invweight0`; ≤ 1e-3 relative), and it is at rest at the end
/// (|qvel| ≤ 0.1 mm/s).
#[test]
fn stack_of_ten_boxes() {
    let mut g = Gates::default();
    for r in runs() {
        let mut bodies = String::new();
        for k in 0..10 {
            bodies += &format!(
                r#"<body pos="0 0 {}"><freejoint/><geom type="box" size="0.1 0.1 0.1" mass="1"/></body>"#,
                0.1 + 0.2 * k as f64
            );
        }
        let xml = scene("timestep=\"0.002\"", 0.0, &bodies).replace("FLOORMU", "1");
        let m = load(&xml, &r);
        let mut d = Data::new(&m);
        let q0 = d.qpos.clone();
        let mut src = ReferenceContacts::new();
        let (mut drift, mut iters, mut solves) = (0.0f64, 0, 0);
        for _ in 0..30_000 {
            step(&m, &mut d, &mut src);
            iters = iters.max(d.efc.stats.iterations);
            solves = solves.max(d.efc.stats.solves);
            for b in 0..10 {
                let (dx, dy) = (d.qpos[7 * b] - q0[7 * b], d.qpos[7 * b + 1] - q0[7 * b + 1]);
                drift = drift.max((dx * dx + dy * dy).sqrt());
            }
        }
        let sag = q0[7 * 9 + 2] - d.qpos[7 * 9 + 2];
        // predicted sag: interfaces carry (10 − k) m g over four corners
        let c = &d.contacts[0];
        let mut pred = 0.0;
        for k in 0..10 {
            let f = (10 - k) as f64 * G / 4.0;
            let w = if k == 0 {
                m.body_invweight0[1][0]
            } else {
                m.body_invweight0[k][0] + m.body_invweight0[k + 1][0]
            };
            pred -= rest_depth(&m, c, f, w);
        }
        let vmax = d.qvel.iter().fold(0.0f64, |a, v| a.max(v.abs()));
        g.check(
            &r,
            drift <= 1e-3 && (sag / pred - 1.0).abs() <= 1e-3 && vmax <= 1e-4,
            format!(
                "stack of 10, 60 s at 2 ms: {} contacts, drift {drift:.3e} m, sag {sag:.5e} m vs predicted {pred:.5e} (rel {:.2e}), |qvel| {vmax:.1e}, ≤ {iters} iterations, ≤ {solves} solves",
                d.contacts.len(),
                sag / pred - 1.0
            ),
        );
    }
    g.done();
}

/// Two-sided friction (a grasp): a 0.5 kg box squeezed between two 1 m tall plates on slide
/// joints, each pushed with `P` = 10 N, against gravity. It is held when `2μP ≥ mg`: at
/// `μ = 1.01·mg/(2P)` the box creeps ≤ 0.1 mm/s after 2 s; at `μ = 0.99·mg/(2P)` it slides
/// down at `g − 2μP/m` (gate 1e-3 m/s² on the fitted acceleration).
#[test]
fn grasp_two_sided_friction() {
    let (mass, p) = (0.5, 10.0);
    let mu0 = mass * G / (2.0 * p);
    let mut g = Gates::default();
    for r in runs() {
        for ratio in [1.01, 0.99] {
            let mu = ratio * mu0;
            let fr = format!(r#"friction="{mu} 0.005 0.0001""#);
            let bodies = format!(
                r#"<body pos="-0.06 0 1"><joint type="slide" axis="1 0 0"/><geom type="box" size="0.01 0.1 0.5" mass="1" {fr}/></body>
<body pos="0.06 0 1"><joint type="slide" axis="1 0 0"/><geom type="box" size="0.01 0.1 0.5" mass="1" {fr}/></body>
<body pos="0 0 1.4"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="{mass}" {fr}/></body>"#
            );
            let xml = scene("timestep=\"0.001\"", 0.0, &bodies).replace("FLOORMU", "1");
            let m = load(&xml, &r);
            let mut d = Data::new(&m);
            d.qfrc_applied[0] = p;
            d.qfrc_applied[1] = -p;
            let mut src = ReferenceContacts::new();
            let (mut t, mut z) = (Vec::new(), Vec::new());
            for k in 0..2000 {
                step(&m, &mut d, &mut src);
                if k >= 500 {
                    t.push(d.time);
                    z.push(d.qpos[4]);
                }
            }
            let vz = d.qvel[4];
            if ratio > 1.0 {
                g.check(
                    &r,
                    vz.abs() <= 1e-4,
                    format!(
                        "grasp μ = 1.01·mg/(2P): creep {vz:.3e} m/s after 2 s, {} contacts",
                        d.contacts.len()
                    ),
                );
            } else {
                let a = -fit_acc(&t, &z);
                let a0 = G - 2.0 * mu * p / mass;
                g.check(
                    &r,
                    (a - a0).abs() <= 1e-3,
                    format!(
                        "grasp μ = 0.99·mg/(2P): slides at {a:.6} m/s² vs g − 2μP/m = {a0:.6}, slid {:.3} m in 2 s",
                        1.4 - d.qpos[4]
                    ),
                );
            }
        }
    }
    g.done();
}

/// R18 #20, the Painlevé rod: a rod sliding on its lower end with friction above the
/// critical value (no consistent rigid solution exists). Reported, not hidden: the
/// compliant solve has a unique solution at every step, the forces stay finite, nothing is
/// NaN, and the energy never exceeds its initial value (gate ≤ 1e-12 relative; the rod
/// starts in contact).
#[test]
fn painleve_rod() {
    let mut g = Gates::default();
    for r in runs() {
        for mu in [0.5, 2.0, 5.0] {
            let th = 30f64.to_radians();
            // capsule axis (z of the geom) tilted by th from the horizontal x axis
            let qa = (90f64.to_radians() - th) / 2.0;
            let body = format!(
                r#"<body pos="0 0 {}" quat="{} 0 {} 0"><freejoint/><geom type="capsule" size="0.02 0.5" mass="1" friction="{mu} 0.005 0.0001"/></body>"#,
                0.02 + 0.5 * th.sin() - 1e-4,
                qa.cos(),
                qa.sin()
            );
            let xml = scene("timestep=\"0.001\"", 0.0, &body).replace("FLOORMU", &format!("{mu}"));
            let m = load(&xml, &r);
            let mut d = Data::new(&m);
            // slide so that the lower end leads (toward −x)
            d.qvel[0] = -2.0;
            let mut src = ReferenceContacts::new();
            let (mut e_prev, mut rise, mut fmax, mut iters) =
                (total_energy(&m, &d), f64::NEG_INFINITY, 0.0f64, 0);
            let e0 = e_prev;
            let mut finite = true;
            for _ in 0..1000 {
                step(&m, &mut d, &mut src);
                finite &= d.qpos.iter().chain(&d.qvel).all(|x| x.is_finite());
                let e = total_energy(&m, &d);
                rise = rise.max((e - e0) / e0.abs());
                e_prev = e;
                iters = iters.max(d.efc.stats.iterations);
                for i in 0..d.contacts.len() {
                    fmax = fmax.max(solver::contact_force(&m, &d, i)[0]);
                }
            }
            g.check(
                &r,
                finite && rise <= 1e-12 && fmax.is_finite(),
                format!(
                    "Painlevé rod μ = {mu}: max (E − E0)/|E0| {rise:.2e}, E/E0 at 1 s {:.4}, max normal force {fmax:.2} N (impulse per step {:.3} N·s, weight 9.81 N), ≤ {iters} iterations",
                    e_prev / e0,
                    fmax * 1e-3
                ),
            );
        }
    }
    g.done();
}
