//! Verifier's contact tests (own scenes, own closed forms; not `tests/contact.rs`).
//!
//! Under the engine's own profile ([`ContactProfile::forma`]) the claims are gated; under
//! MuJoCo's defaults the numbers are printed (that profile is for parity, and MuJoCo's soft
//! model is not passive). Contacts come from the crate's reference narrowphase.

#![allow(
    clippy::needless_range_loop,
    reason = "per-body and per-joint arrays indexed together, as in the closed forms"
)]

use forma_dyn::contact::reference::ReferenceContacts;
use forma_dyn::model::{Cone, ContactProfile};
use forma_dyn::{energy, forward, mjcf, smooth, Data, Model};

const G: f64 = 9.81;

fn profiles() -> [(&'static str, ContactProfile, bool); 4] {
    let f = ContactProfile::forma();
    let mj = ContactProfile::mujoco_defaults();
    [
        (
            "forma elliptic",
            ContactProfile {
                cone: Cone::Elliptic,
                ..f
            },
            true,
        ),
        (
            "forma pyramidal",
            ContactProfile {
                cone: Cone::Pyramidal,
                ..f
            },
            true,
        ),
        (
            "mujoco elliptic",
            ContactProfile {
                cone: Cone::Elliptic,
                ..mj
            },
            false,
        ),
        (
            "mujoco pyramidal",
            ContactProfile {
                cone: Cone::Pyramidal,
                ..mj
            },
            false,
        ),
    ]
}

fn total_energy(m: &Model, d: &Data) -> f64 {
    let mut dd = d.clone();
    smooth::fwd_position(m, &mut dd);
    let mut s = vec![0.0; m.nv];
    energy::kinetic(m, &dd, &mut s) + energy::potential(m, &dd)
}

/// ½ ΔvᵀMΔv at the current position (constant M for free spheres).
fn half_dv_m_dv(m: &Model, d: &Data, dv: &[f64]) -> f64 {
    let mut dd = d.clone();
    dd.qvel.copy_from_slice(dv);
    smooth::fwd_position(m, &mut dd);
    let mut s = vec![0.0; m.nv];
    energy::kinetic(m, &dd, &mut s)
}

/// One step and the integrator's free-flight loss ½Δv_bᵀM_bΔv_b summed over the free bodies
/// that had no contact in that step (every body here is a free sphere: six dofs per body).
fn step_loss(m: &Model, d: &mut Data, src: &mut ReferenceContacts) -> f64 {
    let v0 = d.qvel.clone();
    step(m, d, src);
    let mut touched = vec![false; m.nbody()];
    for c in &d.contacts {
        for g in c.geom {
            touched[m.geoms[g].body] = true;
        }
    }
    let mut dv: Vec<f64> = d.qvel.iter().zip(&v0).map(|(a, b)| a - b).collect();
    for b in 1..m.nbody() {
        if touched[b] {
            let a = m.bodies[b].dofadr;
            dv[a..a + 6].fill(0.0);
        }
    }
    half_dv_m_dv(m, d, &dv)
}

fn step(m: &Model, d: &mut Data, src: &mut ReferenceContacts) {
    forward::step_with(m, d, src).unwrap_or_else(|e| panic!("{e}"));
}

struct Rng(u64);
impl Rng {
    fn u(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn r(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.u()
    }
}

/// Spheres only (free joints, constant M). In free flight semi-implicit Euler (and implicitfast
/// without damping) loses exactly ½ΔvᵀMΔv = ½mh²g² per step and per body; a sphere's free
/// rotation is exact. The test adds that loss back for every body that had no contact in the
/// step, `E_mod(n) = E(n) + Σ_{contact-free bodies, steps} ½Δv_bᵀM_bΔv_b`, and requires
/// `E_mod ≤ E₀` and `E_mod ≤ E_mod(last contact-free state)` throughout: contact may store
/// energy in a penetration spring and give it back, but the mechanical energy may never exceed
/// what the bodies brought into the contact. Random scenes of 1–5 spheres (radii, masses over 3 decades, friction, condim
/// 1/3/4/6, spins up to 40 rad/s, approach speeds up to 6 m/s, sphere–sphere and
/// sphere–plane contacts), h ∈ {0.5, 1, 2, 4} ms, Euler and implicitfast, 1.5 s each.
/// Gate (Forma profile): max over the run of (E − E₀)/E₀ ≤ 1e-12.
#[test]
fn verify_contact_energy_random_spheres() {
    let mut fails = Vec::new();
    for (label, p, gated) in profiles() {
        let mut rng = Rng(0x5eed_1234_abcd_0042);
        let (mut worst, mut worst_scene) = (f64::NEG_INFINITY, 0);
        for scene in 0..40 {
            let ns = 1 + (rng.u() * 5.0) as usize;
            let h = [0.0005, 0.001, 0.002, 0.004][(rng.u() * 4.0) as usize];
            let integ = if rng.u() < 0.5 {
                "Euler"
            } else {
                "implicitfast"
            };
            let mut bodies = String::new();
            let mut qvel = Vec::new();
            for i in 0..ns {
                let rad = rng.r(0.04, 0.15);
                let mass = 10f64.powf(rng.r(-1.0, 2.0));
                let mu = rng.r(0.05, 1.5);
                let condim = [1, 3, 4, 6][(rng.u() * 4.0) as usize];
                let x = -0.8 + 0.4 * i as f64 + rng.r(-0.05, 0.05);
                let z = rng.r(0.2, 0.9);
                bodies += &format!(
                    r#"<body pos="{x} {} {z}"><freejoint/><geom type="sphere" size="{rad}" mass="{mass}" condim="{condim}" friction="{mu} {} {}"/></body>"#,
                    rng.r(-0.03, 0.03),
                    rng.r(0.0, 0.02),
                    rng.r(0.0, 0.005)
                );
                // approach the centre of the row, random spin
                qvel.extend_from_slice(&[
                    -x.signum() * rng.r(0.0, 6.0),
                    rng.r(-0.5, 0.5),
                    rng.r(-4.0, 1.0),
                    rng.r(-40.0, 40.0),
                    rng.r(-40.0, 40.0),
                    rng.r(-40.0, 40.0),
                ]);
            }
            let xml = format!(
                r#"<mujoco><option timestep="{h}" integrator="{integ}"/><worldbody>
<geom type="plane" size="0 0 1" friction="0.8 0.01 0.001"/>{bodies}</worldbody></mujoco>"#
            );
            let m = mjcf::load_str_with(&xml, &p).expect("scene");
            let mut d = Data::new(&m);
            d.qvel.copy_from_slice(&qvel);
            let mut src = ReferenceContacts::new();
            let e0 = total_energy(&m, &d);
            let (mut up, mut lost, mut eref) = (f64::NEG_INFINITY, 0.0, e0);
            for _ in 0..(1.5 / h) as usize {
                lost += step_loss(&m, &mut d, &mut src);
                let em = total_energy(&m, &d) + lost;
                if d.contacts.is_empty() {
                    eref = em;
                }
                up = up.max((em - e0) / e0).max((em - eref) / e0);
                assert!(
                    d.qpos.iter().all(|x| x.is_finite()),
                    "{label} scene {scene}: NaN"
                );
            }
            if up > worst {
                worst = up;
                worst_scene = scene;
            }
        }
        println!("random sphere scenes {label}: max (E_mod − E0)/E0 = {worst:.3e} (scene {worst_scene}){}", if gated { "" } else { " (reported)" });
        if gated && worst > 1e-12 {
            fails.push(format!("{label}: {worst:.3e}"));
        }
    }
    assert!(fails.is_empty(), "contact created energy: {fails:?}");
}

/// Hard impacts: a 20 m/s sphere at h = 2 ms (one step moves it 4 cm, 4× the Forma
/// speculative band), a sphere spinning at 200 rad/s landing obliquely, a 100 kg sphere
/// landing on a 10 g sphere resting on the floor. `E_mod` as above (spheres only);
/// penetration reported.
#[test]
fn verify_contact_energy_hard_impacts() {
    let cases = [
        (
            "20 m/s drop",
            r#"<body pos="0 0 0.5"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body>"#,
            vec![0.0, 0.0, -20.0, 0.0, 0.0, 0.0],
        ),
        (
            "200 rad/s spin, oblique",
            r#"<body pos="0 0 0.3"><freejoint/><geom type="sphere" size="0.1" mass="1" condim="6" friction="1 0.02 0.005"/></body>"#,
            vec![3.0, 0.0, -2.0, 120.0, -150.0, 60.0],
        ),
        (
            "100 kg on 10 g",
            r#"<body pos="0 0 0.05"><freejoint/><geom type="sphere" size="0.05" mass="0.01"/></body>
<body pos="0.01 0 0.6"><freejoint/><geom type="sphere" size="0.2" mass="100"/></body>"#,
            vec![0.0; 12],
        ),
    ];
    let mut fails = Vec::new();
    for (name, body, v0) in &cases {
        for (label, p, gated) in profiles() {
            let xml = format!(
                r#"<mujoco><option timestep="0.002"/><worldbody><geom type="plane" size="0 0 1"/>{body}</worldbody></mujoco>"#
            );
            let m = mjcf::load_str_with(&xml, &p).expect("scene");
            let mut d = Data::new(&m);
            d.qvel.copy_from_slice(v0);
            let mut src = ReferenceContacts::new();
            let e0 = total_energy(&m, &d);
            let (mut up, mut pen, mut lost, mut eref) = (f64::NEG_INFINITY, 0.0f64, 0.0, e0);
            for _ in 0..1000 {
                lost += step_loss(&m, &mut d, &mut src);
                let em = total_energy(&m, &d) + lost;
                if d.contacts.is_empty() {
                    eref = em;
                }
                up = up.max((em - e0) / e0).max((em - eref) / e0);
                for c in &d.contacts {
                    pen = pen.max(-c.dist);
                }
            }
            let finite = d.qpos.iter().chain(&d.qvel).all(|x| x.is_finite());
            println!("hard impact '{name}' {label}: max (E_mod − E0)/E0 = {up:.3e}, max penetration {pen:.3e} m, finite {finite}");
            assert!(finite);
            if gated && up > 1e-12 {
                fails.push(format!("{name} {label}: {up:.3e}"));
            }
        }
    }
    assert!(fails.is_empty(), "contact created energy: {fails:?}");
}

/// A box on a flat floor under tilted gravity g(sin θ, 0, −cos θ): slides with
/// a = g(sin θ − μ cos θ) for tan θ = 1.03 μ and sticks for tan θ = 0.97 μ, at μ = 0.2, 0.6,
/// 1.2. Gates (Forma): |a − a₀| ≤ 1e-3 m/s², creep ≤ 0.1 mm/s.
#[test]
fn verify_friction_incline_by_gravity_tilt() {
    let mut fails = Vec::new();
    for (label, p, gated) in profiles() {
        for mu in [0.2f64, 0.6, 1.2] {
            for k in [1.03f64, 0.97] {
                let th = (k * mu).atan();
                let xml = format!(
                    r#"<mujoco><option timestep="0.001" gravity="{} 0 {}"/><worldbody>
<geom type="plane" size="0 0 1" friction="{mu} 0.005 0.0001"/>
<body pos="0 0 0.05"><freejoint/><geom type="box" size="0.08 0.05 0.05" mass="2" friction="{mu} 0.005 0.0001"/></body>
</worldbody></mujoco>"#,
                    G * th.sin(),
                    -G * th.cos()
                );
                let m = mjcf::load_str_with(&xml, &p).expect("scene");
                let mut d = Data::new(&m);
                let mut src = ReferenceContacts::new();
                let (mut t, mut x) = (Vec::new(), Vec::new());
                for i in 0..1000 {
                    step(&m, &mut d, &mut src);
                    if i >= 300 {
                        t.push(d.time);
                        x.push(d.qpos[0]);
                    }
                }
                // a from the second difference of a least-squares quadratic
                let n = t.len() as f64;
                let tm = t.iter().sum::<f64>() / n;
                let (mut s2, mut s3, mut s4, mut sx, mut stx, mut st2x) =
                    (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
                for (ti, xi) in t.iter().zip(&x) {
                    let u = ti - tm;
                    s2 += u * u;
                    s3 += u * u * u;
                    s4 += u * u * u * u;
                    sx += xi;
                    stx += u * xi;
                    st2x += u * u * xi;
                }
                // normal equations for x = c0 + c1 u + c2 u² (Σu = 0)
                let a = [[n, 0.0, s2], [0.0, s2, s3], [s2, s3, s4]];
                let b = [sx, stx, st2x];
                let det = |m: [[f64; 3]; 3]| {
                    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
                };
                let mut a2 = a;
                for r in 0..3 {
                    a2[r][2] = b[r];
                }
                let acc = 2.0 * det(a2) / det(a);
                let a0 = (G * (th.sin() - mu * th.cos())).max(0.0);
                let v = d.qvel[0].abs();
                let ok = if k > 1.0 {
                    (acc - a0).abs() <= 1e-3
                } else {
                    v <= 1e-4
                };
                println!(
                    "incline {label} μ={mu} tanθ={k}μ: a {acc:.6} vs {a0:.6} (Δ {:.2e}), final |v_x| {v:.2e} {}",
                    acc - a0,
                    if ok { "ok" } else if gated { "FAIL" } else { "(reported, exceeds)" }
                );
                if gated && !ok {
                    fails.push(format!("{label} μ={mu} k={k}"));
                }
            }
        }
    }
    assert!(fails.is_empty(), "{fails:?}");
}

/// A box pushed along the floor at 45° to the contact frame's tangents with
/// |F| = 0.9 μmg must stick (Coulomb: |f_t| ≤ μ f_n), and with |F| = 1.05 μmg slide along F
/// with a = (|F| − μmg)/m. Elliptic cones are gated; pyramidal cones are reported (their
/// friction set is the square |f₁| + |f₂| ≤ μ f_n, which at 45° allows only μ f_n/√2).
#[test]
fn verify_friction_off_axis_push() {
    let mut fails = Vec::new();
    for (label, p, gated) in profiles() {
        for k in [0.9f64, 1.05] {
            let mu = 0.5;
            let mass = 2.0;
            let xml = format!(
                r#"<mujoco><option timestep="0.001"/><worldbody>
<geom type="plane" size="0 0 1" friction="{mu} 0.005 0.0001"/>
<body pos="0 0 0.05"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="{mass}" friction="{mu} 0.005 0.0001"/></body>
</worldbody></mujoco>"#
            );
            let m = mjcf::load_str_with(&xml, &p).expect("scene");
            let mut d = Data::new(&m);
            let mut src = ReferenceContacts::new();
            let f = k * mu * mass * G;
            let s = std::f64::consts::FRAC_1_SQRT_2;
            for _ in 0..300 {
                step(&m, &mut d, &mut src); // settle
            }
            let (x0, y0, t0) = (d.qpos[0], d.qpos[1], d.time);
            let (vx0, vy0) = (d.qvel[0], d.qvel[1]);
            for _ in 0..500 {
                d.xfrc_applied[1] = [f * s, f * s, 0.0, 0.0, 0.0, 0.0];
                step(&m, &mut d, &mut src);
            }
            let dt = d.time - t0;
            let (dx, dy) = (d.qpos[0] - x0 - vx0 * dt, d.qpos[1] - y0 - vy0 * dt);
            let dist = (dx * dx + dy * dy).sqrt();
            let a = 2.0 * dist / (dt * dt);
            let a0 = ((f - mu * mass * G) / mass).max(0.0);
            let dir = if dist > 0.0 {
                ((dx - dy) / dist).abs()
            } else {
                0.0
            };
            let ok = if k < 1.0 {
                dist <= 1e-5
            } else {
                (a - a0).abs() <= 1e-3 * a0.max(1.0) && dir <= 1e-6
            };
            println!(
                "45° push {label} |F| = {k} μmg: displacement {dist:.3e} m in {dt:.2} s, a {a:.5} vs Coulomb {a0:.5}, direction error {dir:.1e} {}",
                if ok { "ok" } else if gated && p.cone == Cone::Elliptic { "FAIL" } else { "(reported)" }
            );
            if gated && p.cone == Cone::Elliptic && !ok {
                fails.push(format!("{label} k={k}"));
            }
        }
    }
    assert!(fails.is_empty(), "{fails:?}");
}

/// A sphere at rest on the floor for 2 s: residual speed, and under MuJoCo's profile the
/// resting penetration equals MuJoCo 4.1.0's (−3.67181842460151397e-4 m, both cones,
/// accuracy setting, h = 2 ms).
#[test]
fn verify_resting_sphere() {
    let mut fails = Vec::new();
    for (label, p, gated) in profiles() {
        let xml = r#"<mujoco><option timestep="0.002"/><worldbody><geom type="plane" size="0 0 1"/>
<body pos="0 0 0.1"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body></worldbody></mujoco>"#;
        let mut m = mjcf::load_str_with(xml, &p).expect("scene");
        m.opt.tolerance = 0.0;
        m.opt.iterations = 1000;
        m.opt.ls_iterations = 100;
        let mut d = Data::new(&m);
        let mut src = ReferenceContacts::new();
        for _ in 0..1000 {
            step(&m, &mut d, &mut src);
        }
        let pen = d.qpos[2] - 0.1;
        let v = d.qvel.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        let mj = -3.671_818_424_601_514e-4;
        let rel = (pen - mj).abs() / mj.abs();
        println!("resting sphere {label}: penetration {pen:.6e} m (MuJoCo {mj:.6e}, rel {rel:.2e}), max |q̇| {v:.2e}");
        if gated && v > 1e-4 {
            fails.push(format!("{label}: creep {v:.2e}"));
        }
        if !gated && rel > 1e-6 {
            fails.push(format!(
                "{label}: penetration differs from MuJoCo by {rel:.2e}"
            ));
        }
    }
    assert!(fails.is_empty(), "{fails:?}");
}

/// A staggered stack of five boxes with masses alternating 1 kg / 10 kg (heavy above light),
/// each offset 2 cm so the centre of mass stays over the support, 20 s at h = 2 ms.
/// Gates (Forma): top box drifts ≤ 1 mm horizontally, final speeds ≤ 0.1 mm/s.
#[test]
fn verify_staggered_mass_ratio_stack() {
    let mut fails = Vec::new();
    for (label, p, gated) in profiles() {
        let mut bodies = String::new();
        for i in 0..5 {
            let mass = if i % 2 == 0 { 1.0 } else { 10.0 };
            bodies += &format!(
                r#"<body pos="{} 0 {}"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="{mass}"/></body>"#,
                0.02 * i as f64,
                0.05 + 0.1 * i as f64
            );
        }
        let xml = format!(
            r#"<mujoco><option timestep="0.002"/><worldbody><geom type="plane" size="0 0 1"/>{bodies}</worldbody></mujoco>"#
        );
        let m = mjcf::load_str_with(&xml, &p).expect("stack");
        let mut d = Data::new(&m);
        let mut src = ReferenceContacts::new();
        for _ in 0..500 {
            step(&m, &mut d, &mut src);
        }
        let (x1, y1) = (d.qpos[28], d.qpos[29]);
        for _ in 0..10_000 {
            step(&m, &mut d, &mut src);
        }
        let drift = ((d.qpos[28] - x1).powi(2) + (d.qpos[29] - y1).powi(2)).sqrt();
        let v = d.qvel.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        let ztop = d.qpos[30];
        let finite = d.qpos.iter().all(|x| x.is_finite());
        let ok = finite && drift <= 1e-3 && v <= 1e-4;
        println!("staggered 1/10 kg stack {label}: top drift {drift:.2e} m over 20 s, top z {ztop:.6} (rest 0.45), max |q̇| {v:.2e} {}", if ok { "ok" } else if gated { "FAIL" } else { "(reported)" });
        if gated && !ok {
            fails.push(format!("{label}: drift {drift:.2e}, v {v:.2e}"));
        }
    }
    assert!(fails.is_empty(), "{fails:?}");
}

fn hash_run(m: &Model, n: usize) -> u64 {
    let mut d = Data::new(m);
    for (i, v) in d.qvel.iter_mut().enumerate() {
        *v = 0.7 * ((i as f64) * 1.7 + 0.4).sin();
    }
    let mut src = ReferenceContacts::new();
    for _ in 0..n {
        step(m, &mut d, &mut src);
    }
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in d.state_bytes() {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

const DET_SCENE: &str = r#"<mujoco><option timestep="0.002"/><worldbody><geom type="plane" size="0 0 1" contype="3" conaffinity="3"/>
<body pos="0 0 0.3"><freejoint/><geom type="sphere" size="0.1" mass="1" condim="6" contype="2" conaffinity="2"/></body>
<body pos="0.15 0.02 0.6"><freejoint/><geom type="capsule" size="0.04 0.1" mass="0.7" condim="4" contype="2" conaffinity="2"/></body>
<body pos="-0.3 0 0.05"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="2"/></body>
<body pos="-0.29 0.01 0.2"><freejoint/><geom type="box" size="0.08 0.08 0.05" mass="1"/></body>
</worldbody></mujoco>"#;

/// Identical bytes on the calling thread and on four concurrent threads, for both profiles;
/// the printed hashes are compared between `cargo test` and `cargo test --release`.
#[test]
fn verify_contact_determinism_threads() {
    for (label, p, _) in profiles() {
        let m = std::sync::Arc::new(mjcf::load_str_with(DET_SCENE, &p).expect("scene"));
        let h0 = hash_run(&m, 2000);
        let hs: Vec<u64> = (0..4)
            .map(|_| {
                let m = std::sync::Arc::clone(&m);
                std::thread::spawn(move || hash_run(&m, 2000))
            })
            .collect::<Vec<_>>()
            .into_iter()
            .map(|j| j.join().expect("thread"))
            .collect();
        println!("determinism {label}: {h0:016x}; 4 threads {:x?}", hs);
        assert!(
            hs.iter().all(|h| *h == h0),
            "{label}: thread results differ"
        );
        // recorded from the release build; the debug build must give the same bytes
        let want = match label {
            "forma elliptic" => 0x54de_bfe7_f456_0165u64,
            "forma pyramidal" => 0x6e21_0fef_57b4_aad7,
            "mujoco elliptic" => 0x6118_ae22_31f9_a80f,
            _ => 0x169e_af68_7dad_ae5e,
        };
        assert_eq!(
            h0, want,
            "{label}: bytes differ from the recorded release run"
        );
    }
}

/// Coulomb's law is isotropic: a box pushed at 45° to the contact tangents must slide once
/// |F| exceeds μmg. Under the Forma profile with a pyramidal cone the friction rows are
/// bounded per tangent direction (|f_i| ≤ μ f_n each), a square that holds up to √2·μmg at
/// 45°. Scan |F|/μmg and report where the box starts to slide; gate: it slides at 1.05.
#[test]
fn verify_forma_pyramidal_coulomb_off_axis() {
    let p = ContactProfile {
        cone: Cone::Pyramidal,
        ..ContactProfile::forma()
    };
    let (mu, mass) = (0.5, 2.0);
    let xml = format!(
        r#"<mujoco><option timestep="0.001"/><worldbody>
<geom type="plane" size="0 0 1" friction="{mu} 0.005 0.0001"/>
<body pos="0 0 0.05"><freejoint/><geom type="box" size="0.05 0.05 0.05" mass="{mass}" friction="{mu} 0.005 0.0001"/></body>
</worldbody></mujoco>"#
    );
    let m = mjcf::load_str_with(&xml, &p).expect("scene");
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let mut first_slide = None;
    let mut at105 = 0.0;
    for k in [1.05, 1.1, 1.2, 1.3, 1.4, 1.41, 1.42, 1.45, 1.5] {
        let mut d = Data::new(&m);
        let mut src = ReferenceContacts::new();
        for _ in 0..300 {
            step(&m, &mut d, &mut src);
        }
        let (x0, y0) = (d.qpos[0], d.qpos[1]);
        let f = k * mu * mass * G;
        for _ in 0..500 {
            d.xfrc_applied[1] = [f * s, f * s, 0.0, 0.0, 0.0, 0.0];
            step(&m, &mut d, &mut src);
        }
        let dist = ((d.qpos[0] - x0).powi(2) + (d.qpos[1] - y0).powi(2)).sqrt();
        if k == 1.05 {
            at105 = dist;
        }
        println!("forma pyramidal, 45° push |F| = {k} μmg: displacement {dist:.3e} m in 0.5 s (Coulomb: {:.3e} m)", 0.5 * (k - 1.0) * mu * G * 0.25);
        if dist > 1e-4 && first_slide.is_none() {
            first_slide = Some(k);
        }
    }
    println!("forma pyramidal: first slides at |F| = {first_slide:?} μmg (Coulomb: 1.0; square bound √2 = 1.414)");
    assert!(
        at105 > 1e-3,
        "box sticks at 1.05 μmg pushed at 45°: friction exceeds Coulomb's limit"
    );
}

/// Free-flight energy change of a free rigid body under semi-implicit Euler (COM at the body
/// origin, so M is block-diagonal and constant in MuJoCo's coordinates): gravity loses
/// ½m|Δv|², the gyroscopic force (ω·(ω×Iω) = 0) gains ½ΔωᵀIΔω. Returns the sum over the
/// bodies without contact in the step of (½m|Δv|² − ½ΔωᵀIΔω), i.e. minus the integrator's
/// own energy change, so that E + Σ(this) changes only by what contact does.
fn step_flight_correction(m: &Model, d: &mut Data, src: &mut ReferenceContacts) -> f64 {
    let v0 = d.qvel.clone();
    step(m, d, src);
    // a body counts as in contact when one of its contacts carried force in this step (a
    // contact inside the speculative band may be listed with zero force)
    let mut touched = vec![false; m.nbody()];
    for (i, c) in d.contacts.iter().enumerate() {
        if forma_dyn::solver::contact_force(m, d, i)
            .iter()
            .any(|f| *f != 0.0)
        {
            for g in c.geom {
                touched[m.geoms[g].body] = true;
            }
        }
    }
    let mut corr = 0.0;
    for b in 1..m.nbody() {
        if touched[b] {
            continue;
        }
        let a = m.bodies[b].dofadr;
        let mut lin = vec![0.0; m.nv];
        let mut ang = vec![0.0; m.nv];
        for k in 0..3 {
            lin[a + k] = d.qvel[a + k] - v0[a + k];
            ang[a + 3 + k] = d.qvel[a + 3 + k] - v0[a + 3 + k];
        }
        corr += half_dv_m_dv(m, d, &lin) - half_dv_m_dv(m, d, &ang);
    }
    corr
}

/// Thrown, spinning boxes and capsules (single bodies and pairs of capsules colliding with
/// each other), with and without friction, condim 1/3/4/6, Euler at h = 0.5/1/2 ms, 2 s: with
/// the exact free-flight correction above, the mechanical energy may never exceed its value at
/// the last contact-free state (gate 1e-12 of E₀ under the Forma profile; MuJoCo's profile
/// reported — its soft friction rows are not passive).
#[test]
fn verify_contact_energy_tumbling_bodies() {
    let mut rng = Rng(0x007a_110f_be11);
    let mut scenes = Vec::new();
    for _ in 0..24 {
        let h = [0.0005, 0.001, 0.002][(rng.u() * 3.0) as usize];
        let fr = if rng.u() < 0.5 {
            format!(
                r#"friction="{} {} {}""#,
                rng.r(0.2, 1.5),
                rng.r(0.0, 0.03),
                rng.r(0.0, 0.005)
            )
        } else {
            r#"friction="0.00001 0.00001 0.00001""#.to_string()
        };
        let condim = [1, 3, 4, 6][(rng.u() * 4.0) as usize];
        let kind = (rng.u() * 3.0) as usize;
        let q = {
            let mut q = [
                rng.r(-1.0, 1.0),
                rng.r(-1.0, 1.0),
                rng.r(-1.0, 1.0),
                rng.r(-1.0, 1.0),
            ];
            let n = q.iter().map(|x| x * x).sum::<f64>().sqrt();
            for x in &mut q {
                *x /= n;
            }
            q
        };
        let body = match kind {
            0 => format!(
                r#"<body pos="0 0 0.5" quat="{} {} {} {}"><freejoint/><geom type="box" size="{} {} {}" mass="{}" condim="{condim}" {fr}/></body>"#,
                q[0],
                q[1],
                q[2],
                q[3],
                rng.r(0.03, 0.15),
                rng.r(0.03, 0.15),
                rng.r(0.03, 0.15),
                rng.r(0.2, 5.0)
            ),
            1 => format!(
                r#"<body pos="0 0 0.5" quat="{} {} {} {}"><freejoint/><geom type="capsule" size="{} {}" mass="{}" condim="{condim}" {fr}/></body>"#,
                q[0],
                q[1],
                q[2],
                q[3],
                rng.r(0.02, 0.08),
                rng.r(0.05, 0.25),
                rng.r(0.2, 5.0)
            ),
            _ => format!(
                r#"<body pos="-0.25 0 0.4" quat="{} {} {} {}"><freejoint/><geom type="capsule" size="0.04 0.15" mass="1" condim="{condim}" {fr}/></body>
<body pos="0.25 0 0.45"><freejoint/><geom type="capsule" size="0.05 0.12" mass="2.5" condim="{condim}" {fr}/></body>"#,
                q[0], q[1], q[2], q[3]
            ),
        };
        let nb = if kind == 2 { 2 } else { 1 };
        let mut v = Vec::new();
        for b in 0..nb {
            let toward = if nb == 2 {
                if b == 0 {
                    3.0
                } else {
                    -3.0
                }
            } else {
                rng.r(-3.0, 3.0)
            };
            v.extend_from_slice(&[
                toward,
                rng.r(-1.0, 1.0),
                rng.r(-3.0, 0.5),
                rng.r(-25.0, 25.0),
                rng.r(-25.0, 25.0),
                rng.r(-25.0, 25.0),
            ]);
        }
        scenes.push((h, body, v));
    }
    let mut fails = Vec::new();
    for (label, p, gated) in profiles() {
        let (mut worst, mut worst_s) = (f64::NEG_INFINITY, 0);
        for (si, (h, body, v)) in scenes.iter().enumerate() {
            let xml = format!(
                r#"<mujoco><option timestep="{h}" integrator="Euler"/><worldbody><geom type="plane" size="0 0 1" friction="0.8 0.01 0.001"/>{body}</worldbody></mujoco>"#
            );
            let m = mjcf::load_str_with(&xml, &p).expect("scene");
            let mut d = Data::new(&m);
            d.qvel.copy_from_slice(v);
            let mut src = ReferenceContacts::new();
            let e0 = total_energy(&m, &d);
            let (mut corr, mut eref, mut up) = (0.0, e0, f64::NEG_INFINITY);
            for _ in 0..(2.0 / h) as usize {
                corr += step_flight_correction(&m, &mut d, &mut src);
                let em = total_energy(&m, &d) + corr;
                let forced = (0..d.contacts.len()).any(|i| {
                    forma_dyn::solver::contact_force(&m, &d, i)
                        .iter()
                        .any(|f| *f != 0.0)
                });
                if !forced {
                    eref = em;
                } else {
                    up = up.max((em - eref) / e0.abs());
                }
            }
            if up > worst {
                worst = up;
                worst_s = si;
            }
        }
        println!(
            "tumbling bodies {label}: max (E_mod − E_mod(touchdown))/|E0| = {worst:.3e} (scene {worst_s}: h {} {}){}",
            scenes[worst_s].0,
            &scenes[worst_s].1[..60],
            if gated { "" } else { " (reported)" }
        );
        if let Ok(dir) = std::env::var("VERIFY_DUMP") {
            let (h, body, v) = &scenes[worst_s];
            let xml = format!(
                r#"<mujoco><option timestep="{h}" integrator="Euler"/><worldbody><geom type="plane" size="0 0 1" friction="0.8 0.01 0.001"/>{body}</worldbody></mujoco>"#
            );
            let tag = label.replace(' ', "_");
            std::fs::write(format!("{dir}/tumble_{tag}.xml"), xml).expect("dump");
            std::fs::write(format!("{dir}/tumble_{tag}.qvel"), format!("{v:?}")).expect("dump");
        }
        if gated && worst > 1e-12 {
            fails.push(format!("{label}: {worst:.3e}"));
        }
    }
    assert!(fails.is_empty(), "contact created energy: {fails:?}");
}

/// The reference narrowphase against MuJoCo 4.1.0's contact sets on a box stack
/// (`bench/world/dyncore/verify/mjcf/c06_box_stack.xml`): (a) at the initial pose, where the
/// boxes rest exactly on each other and on the floor (dist = 0.0), MuJoCo makes 12 contacts
/// (4 per pair; it keeps dist = 0); (b) at step 150 of MuJoCo's own run (elliptic, accuracy
/// setting) MuJoCo makes 13 (its box–box routine adds a fifth, edge point on the lower pair).
/// Different contact sets give different accelerations (q̈ off by O(1) there), so trajectories
/// of box stacks are not comparable with MuJoCo's.
#[test]
fn verify_box_box_contact_sets_match_mujoco() {
    use forma_dyn::contact::ContactSource;
    let xml = r#"<mujoco><option timestep="0.002"/><worldbody>
    <geom name="floor" type="plane" size="0 0 1"/>
    <body pos="0 0 0.05"><freejoint/><geom type="box" size="0.1 0.1 0.05" mass="1"/></body>
    <body pos="0.02 0 0.15"><freejoint/><geom type="box" size="0.08 0.08 0.05" mass="5"/></body>
    <body pos="0.03 0.01 0.25"><freejoint/><geom type="box" size="0.06 0.06 0.05" mass="0.5"/></body>
  </worldbody></mujoco>"#;
    let m = mjcf::load_str_with(xml, &ContactProfile::mujoco_defaults()).expect("stack");
    let q150 = [
        2.4690205472959565e-05,
        3.262224194051172e-06,
        0.04950130238916862,
        0.9999999671942644,
        -1.6481149998354748e-05,
        0.0002556142452995293,
        -1.0955868493784768e-06,
        0.02004478028309142,
        3.5015234983648184e-05,
        0.1490388345840922,
        0.999999969555687,
        -0.0002405963882753883,
        -5.466840103984633e-05,
        -3.6562326172285196e-06,
        0.030033361449878223,
        0.010088085159265578,
        0.2489169844628945,
        0.9999999687498854,
        -0.00024352377066971806,
        -5.591161318118134e-05,
        -8.384112419972841e-06,
    ];
    let mut d = Data::new(&m);
    let mut out = Vec::new();
    let mut counts = Vec::new();
    for (q, mj) in [(None, 12usize), (Some(q150), 13usize)] {
        if let Some(q) = q {
            d.qpos.copy_from_slice(&q);
        }
        smooth::fwd_position(&m, &mut d);
        ReferenceContacts::new()
            .contacts(&m, &d, &mut out)
            .expect("contacts");
        let ours = out.iter().filter(|c| !c.exclude).count();
        println!(
            "box stack {}: contacts ours {ours}, MuJoCo {mj}",
            if q.is_none() {
                "initial (touching)"
            } else {
                "step 150"
            }
        );
        counts.push((ours, mj));
    }
    for (ours, mj) in counts {
        assert_eq!(ours, mj, "contact set differs from MuJoCo's");
    }
}
