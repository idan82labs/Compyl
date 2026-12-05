//! Rapier 0.36.1 (f64, enhanced-determinism) validation spike.
//! Usage: spike [all|freefall|incline|bounce|stack|pendulum|determinism|throughput|bowl|rolling|kinematic|massprops|hash]
use rapier3d_f64::prelude::*;
use rapier3d_f64::parry::transformation::vhacd::VHACDParameters;
use std::f64::consts::PI;
use std::time::Instant;

const G: f64 = 9.81;

fn world(dt: f64, substeps: usize) -> PhysicsWorld {
    let mut w = PhysicsWorld::new();
    w.gravity = Vector::new(0.0, -G, 0.0);
    w.integration_parameters.dt = dt;
    w.integration_parameters.num_solver_iterations = substeps;
    if let Ok(hz) = std::env::var("CONTACT_HZ") {
        let hz: f64 = hz.parse().unwrap();
        w.integration_parameters.contact_softness.natural_frequency = hz;
        w.integration_parameters.static_contact_softness.natural_frequency = 2.0 * hz;
    }
    w
}

fn ground(w: &mut PhysicsWorld, friction: f64, restitution: f64) -> RigidBodyHandle {
    let (h, _) = w.insert(
        RigidBodyBuilder::fixed().translation(Vector::new(0.0, -0.5, 0.0)),
        ColliderBuilder::cuboid(50.0, 0.5, 50.0)
            .friction(friction)
            .restitution(restitution),
    );
    h
}

// ---------------------------------------------------------------- (i) free fall
fn freefall() {
    println!("\n## (i) free fall of a sphere, 1 s, y0 = 100 m (no ground)");
    println!("dt\tsubsteps\ty(1s)\tanalytic\tabs_err_m\tpredicted_err g*t*h/2");
    for &(dt, ss) in &[
        (1.0 / 60.0, 1),
        (1.0 / 60.0, 4),
        (1.0 / 240.0, 1),
        (1.0 / 240.0, 4),
        (1.0 / 1000.0, 1),
    ] {
        let mut w = world(dt, ss);
        let (b, _) = w.insert(
            RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 100.0, 0.0)),
            ColliderBuilder::ball(0.1),
        );
        let n = (1.0 / dt).round() as usize;
        for _ in 0..n {
            w.step();
        }
        let y = w.bodies[b].translation().y;
        let an = 100.0 - 0.5 * G * 1.0;
        let h = dt / ss as f64;
        println!(
            "1/{:.0}\t{}\t{:.6}\t{:.6}\t{:.3e}\t{:.3e}",
            1.0 / dt,
            ss,
            y,
            an,
            (y - an).abs(),
            G * 1.0 * h / 2.0
        );
    }
}

// ---------------------------------------------------------------- (ii) incline
fn incline_run(theta: f64, mu: f64, dt: f64, ss: usize, coulomb: bool) -> (f64, f64) {
    let mut w = world(dt, ss);
    if coulomb {
        w.integration_parameters.friction_model = FrictionModel::Coulomb;
    }
    if std::env::var("FRIC_BIAS").is_ok() {
        w.integration_parameters.friction_in_bias_pass = true;
    }
    if let Ok(v) = std::env::var("PGS") {
        w.integration_parameters.num_internal_pgs_iterations = v.parse().unwrap();
    }
    if std::env::var("NO_RECYCLE").is_ok() {
        w.integration_parameters.contact_recycling = false;
        w.integration_parameters.contact_clustering = false;
    }
    let rot = Vector::new(0.0, 0.0, theta); // scaled axis
    let n = Vector::new(-theta.sin(), theta.cos(), 0.0);
    let down = Vector::new(-theta.cos(), -theta.sin(), 0.0);
    w.insert(
        RigidBodyBuilder::fixed().rotation(rot),
        ColliderBuilder::cuboid(40.0, 0.5, 5.0)
            .friction(mu)
            .friction_combine_rule(CoefficientCombineRule::Average),
    );
    let p0 = n * 1.0; // ground half-height 0.5 + box half 0.5
    let (b, _) = w.insert(
        RigidBodyBuilder::dynamic()
            .translation(p0)
            .rotation(rot)
            .can_sleep(false),
        ColliderBuilder::cuboid(0.5, 0.5, 0.5)
            .friction(mu)
            .friction_combine_rule(CoefficientCombineRule::Average),
    );
    // let contact establish for 0.25 s, then measure displacement over the next 2 s
    let settle = (0.25 / dt).round() as usize;
    for _ in 0..settle {
        w.step();
    }
    let s0 = (w.bodies[b].translation() - p0).dot(down);
    let v0 = w.bodies[b].linvel().dot(down);
    let t = 2.0;
    let nsteps = (t / dt).round() as usize;
    for _ in 0..nsteps {
        w.step();
    }
    let s1 = (w.bodies[b].translation() - p0).dot(down);
    // s1 - s0 = v0 t + a t^2/2
    let a = 2.0 * ((s1 - s0) - v0 * t) / (t * t);
    (a, s1 - s0)
}

fn incline() {
    println!("\n## (ii) unit box on 30 deg incline, mu = k * tan(30)");
    let theta = PI / 6.0;
    println!("dt\tsubsteps\tfriction_model\tk\tmu\ta_sim\ta_analytic\tabs_err\tdisp_2s_m\tverdict");
    for &(dt, ss) in &[(1.0 / 60.0, 4), (1.0 / 240.0, 1), (1.0 / 240.0, 4)] {
        for &coulomb in &[false, true] {
            for &k in &[0.5, 0.9, 0.98, 1.02, 1.1] {
                let mu = k * theta.tan();
                let (a, disp) = incline_run(theta, mu, dt, ss, coulomb);
                let an = (G * (theta.sin() - mu * theta.cos())).max(0.0);
                let slides = disp > 1e-3;
                let should = k < 1.0;
                println!(
                    "1/{:.0}\t{}\t{}\t{:.2}\t{:.4}\t{:.5}\t{:.5}\t{:.2e}\t{:.4}\t{}",
                    1.0 / dt,
                    ss,
                    if coulomb { "Coulomb" } else { "Simplified" },
                    k,
                    mu,
                    a,
                    an,
                    (a - an).abs(),
                    disp,
                    if slides == should { "OK" } else { "WRONG" }
                );
            }
        }
    }
}

// ---------------------------------------------------------------- (iii) bounce
fn bounce() {
    println!("\n## (iii) ball (r=0.1) dropped from 1 m (bottom) onto ground, e = 0.5 (both colliders)");
    println!("dt\tsubsteps\th1/h0\th2/h1\tanalytic e^2\terr1\terr2");
    for &(dt, ss) in &[(1.0 / 60.0, 4), (1.0 / 240.0, 1), (1.0 / 240.0, 4), (1.0 / 1000.0, 1)] {
        let mut w = world(dt, ss);
        ground(&mut w, 0.5, 0.5);
        let r = 0.1;
        let (b, _) = w.insert(
            RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 1.0 + r, 0.0)),
            ColliderBuilder::ball(r).restitution(0.5),
        );
        let mut peaks = vec![];
        let mut prev_vy = 0.0;
        let mut was_down = false;
        let n = (4.0 / dt) as usize;
        let mut maxy: f64 = 0.0;
        for _ in 0..n {
            w.step();
            let rb = &w.bodies[b];
            let vy = rb.linvel().y;
            let y = rb.translation().y - r;
            if vy < 0.0 {
                was_down = true;
            }
            if was_down && prev_vy > 0.0 && vy <= 0.0 {
                // apex between steps: refine with parabola using current state
                peaks.push(maxy.max(y));
                maxy = 0.0;
            }
            if vy > 0.0 {
                maxy = maxy.max(y + vy * vy / (2.0 * G) * 0.0);
                maxy = maxy.max(y);
            }
            prev_vy = vy;
        }
        let h0 = 1.0;
        let r1 = peaks.first().copied().unwrap_or(f64::NAN) / h0;
        let r2 = if peaks.len() > 1 { peaks[1] / peaks[0] } else { f64::NAN };
        println!(
            "1/{:.0}\t{}\t{:.5}\t{:.5}\t0.25\t{:.2e}\t{:.2e}",
            1.0 / dt,
            ss,
            r1,
            r2,
            (r1 - 0.25).abs(),
            (r2 - 0.25).abs()
        );
    }
}

// ---------------------------------------------------------------- (iv) stack
fn stack() {
    println!("\n## (iv) stack of 10 unit boxes (1 m cubes, mu 0.5), 5 s");
    println!("dt\tsubsteps\tmax_horiz_drift_m\ttop_box_sag_m\tmax_tilt_deg\tsleeping/10\tray_top_hit_err");
    for &(dt, ss) in &[(1.0 / 60.0, 4), (1.0 / 60.0, 8), (1.0 / 240.0, 1), (1.0 / 240.0, 4)] {
        let mut w = world(dt, ss);
        ground(&mut w, 0.5, 0.0);
        let mut hs = vec![];
        for i in 0..10 {
            let (h, _) = w.insert(
                RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 0.5 + i as f64, 0.0)),
                ColliderBuilder::cuboid(0.5, 0.5, 0.5).friction(0.5),
            );
            hs.push(h);
        }
        let n = (5.0 / dt).round() as usize;
        for _ in 0..n {
            w.step();
        }
        let mut drift: f64 = 0.0;
        let mut tilt: f64 = 0.0;
        let mut sleeping = 0;
        for (i, h) in hs.iter().enumerate() {
            let rb = &w.bodies[*h];
            let t = rb.translation();
            drift = drift.max((t.x * t.x + t.z * t.z).sqrt());
            let up = *rb.rotation() * Vector::Y;
            tilt = tilt.max(up.y.clamp(-1.0, 1.0).acos().to_degrees());
            if rb.is_sleeping() {
                sleeping += 1;
            }
            let _ = i;
        }
        let top = w.bodies[hs[9]].translation().y;
        // ray cast from above onto the stack top
        let ray = Ray::new(Vector::new(0.0, 20.0, 0.0), Vector::new(0.0, -1.0, 0.0));
        let hit = w.cast_ray(&ray, 100.0, true, QueryFilter::default());
        let hit_err = hit.map(|(_, toi)| (20.0 - toi) - (top + 0.5)).unwrap_or(f64::NAN);
        println!(
            "1/{:.0}\t{}\t{:.3e}\t{:.3e}\t{:.3e}\t{}\t{:.1e}",
            1.0 / dt,
            ss,
            drift,
            9.5 - top,
            tilt,
            sleeping,
            hit_err
        );
    }
}

// ---------------------------------------------------------------- (v) pendulum
fn agm(mut a: f64, mut b: f64) -> f64 {
    for _ in 0..60 {
        let an = 0.5 * (a + b);
        b = (a * b).sqrt();
        a = an;
    }
    a
}
fn ellip_k(k: f64) -> f64 {
    PI / (2.0 * agm(1.0, (1.0 - k * k).sqrt()))
}

fn pendulum_run(theta0: f64, dt: f64, ss: usize, kind: &str) -> (f64, f64, f64) {
    let mut w = world(dt, ss);
    let l = 1.0;
    let r = 0.05;
    let pivot = w.insert_body(RigidBodyBuilder::fixed());
    let bob_pos = Vector::new(l * theta0.sin(), -l * theta0.cos(), 0.0);
    let (bob, _) = w.insert(
        RigidBodyBuilder::dynamic().translation(bob_pos).can_sleep(false),
        ColliderBuilder::ball(r).density(1000.0),
    );
    let anchor2 = -bob_pos;
    match kind {
        "revolute-impulse" => {
            w.insert_impulse_joint(
                pivot,
                bob,
                RevoluteJointBuilder::new(Vector::Z)
                    .local_anchor1(Vector::ZERO)
                    .local_anchor2(anchor2),
            );
        }
        "spherical-impulse" => {
            w.insert_impulse_joint(
                pivot,
                bob,
                SphericalJointBuilder::new()
                    .local_anchor1(Vector::ZERO)
                    .local_anchor2(anchor2),
            );
        }
        "revolute-multibody" | "revolute-multibody-nodamp" => {
            let h = w
                .insert_multibody_joint(
                    pivot,
                    bob,
                    RevoluteJointBuilder::new(Vector::Z)
                        .local_anchor1(Vector::ZERO)
                        .local_anchor2(anchor2),
                )
                .expect("multibody");
            if kind.ends_with("nodamp") {
                // Rapier sets a default 0.1 N.m.s/rad damping on free angular multibody DOFs
                let (mb, _) = w.multibody_joints.get_mut(h).unwrap();
                mb.damping_mut().fill(0.0);
            }
        }
        _ => unreachable!(),
    }
    // physical pendulum: I_p = 2/5 m r^2 + m L^2
    let ip_over_m = 0.4 * r * r + l * l;
    let t0 = 2.0 * PI * (ip_over_m / (G * l)).sqrt();
    let t_an = t0 * (2.0 / PI) * ellip_k((theta0 / 2.0).sin());
    let total = 10.0 * t_an;
    let n = (total / dt).round() as usize;
    let mut prev = theta0;
    let mut crossings = vec![];
    let mut last_amp: f64 = 0.0;
    let mut maxlen_err: f64 = 0.0;
    for i in 0..n {
        w.step();
        let p = w.bodies[bob].translation();
        maxlen_err = maxlen_err.max((p.length() - l).abs());
        let th = p.x.atan2(-p.y);
        let t = (i + 1) as f64 * dt;
        if prev < 0.0 && th >= 0.0 {
            let f = -prev / (th - prev);
            crossings.push(t - dt + f * dt);
        }
        if t > total - t_an {
            last_amp = last_amp.max(th.abs());
        }
        prev = th;
    }
    let per = if crossings.len() >= 2 {
        (crossings.last().unwrap() - crossings[0]) / (crossings.len() - 1) as f64
    } else {
        f64::NAN
    };
    let _ = maxlen_err;
    ((per - t_an) / t_an, t_an, last_amp / theta0)
}

fn pendulum() {
    println!("\n## (v) pendulum L=1 m, bob ball r=0.05 (physical pendulum, exact K(k) formula), 10 periods");
    println!("joint\tdt\tsubsteps\ttheta0_deg\tT_analytic_s\tperiod_rel_err\tamp_ratio_after_10T");
    for kind in ["revolute-impulse", "spherical-impulse", "revolute-multibody", "revolute-multibody-nodamp"] {
        for &(dt, ss) in &[(1.0 / 60.0, 4), (1.0 / 240.0, 1), (1.0 / 240.0, 4), (1.0 / 1000.0, 4)] {
            for &deg in &[10.0f64, 45.0, 90.0] {
                let (err, t_an, amp) = pendulum_run(deg.to_radians(), dt, ss, kind);
                println!(
                    "{}\t1/{:.0}\t{}\t{}\t{:.5}\t{:+.2e}\t{:.4}",
                    kind,
                    1.0 / dt,
                    ss,
                    deg,
                    t_an,
                    err,
                    amp
                );
            }
        }
    }
}

// ---------------------------------------------------------------- pile (determinism + throughput)
struct SplitMix64(u64);
impl SplitMix64 {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E3779B97F4A7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D049BB133111EB);
        z ^ (z >> 31)
    }
    fn unif(&mut self) -> f64 {
        (self.next() >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }
}

fn pile_world(seed: u64, nboxes: usize, dt: f64, ss: usize) -> (PhysicsWorld, Vec<RigidBodyHandle>) {
    let mut w = world(dt, ss);
    ground(&mut w, 0.6, 0.1);
    let mut rng = SplitMix64(seed);
    let mut hs = vec![];
    for i in 0..nboxes {
        let x = (rng.unif() - 0.5) * 3.0;
        let z = (rng.unif() - 0.5) * 3.0;
        let y = 1.0 + i as f64 * 0.6;
        let ang = Vector::new(rng.unif() - 0.5, rng.unif() - 0.5, rng.unif() - 0.5) * 2.0;
        let (h, _) = w.insert(
            RigidBodyBuilder::dynamic().translation(Vector::new(x, y, z)).rotation(ang),
            ColliderBuilder::cuboid(0.25, 0.25, 0.25).friction(0.6).restitution(0.1),
        );
        hs.push(h);
    }
    (w, hs)
}

fn state_hash(w: &PhysicsWorld, hs: &[RigidBodyHandle]) -> u64 {
    // FNV-1a over raw f64 bits of pose + velocity
    let mut h: u64 = 0xcbf29ce484222325;
    let mut eat = |x: f64| {
        for b in x.to_bits().to_le_bytes() {
            h ^= b as u64;
            h = h.wrapping_mul(0x100000001b3);
        }
    };
    for hd in hs {
        let rb = &w.bodies[*hd];
        let t = rb.translation();
        let q = rb.rotation();
        let v = rb.linvel();
        for x in [t.x, t.y, t.z, v.x, v.y, v.z] {
            eat(x);
        }
        let qq = format!("{:?}", q); // rotation printed with full precision
        for b in qq.bytes() {
            eat(b as f64);
        }
    }
    h
}

fn pile_hash(seed: u64, steps: usize) -> u64 {
    let (mut w, hs) = pile_world(seed, 50, 1.0 / 60.0, 4);
    for _ in 0..steps {
        w.step();
    }
    state_hash(&w, &hs)
}

fn determinism() {
    println!("\n## (vi) determinism: 50-box pile, 600 steps (10 s) at 1/60 x4 substeps");
    let a = pile_hash(42, 600);
    let b = pile_hash(42, 600);
    let c = pile_hash(43, 600);
    println!("run1 seed42 hash = {:016x}", a);
    println!("run2 seed42 hash = {:016x}  identical = {}", b, a == b);
    println!("run3 seed43 hash = {:016x}  differs = {}", c, a != c);
    // same scene run in 4 threads concurrently must give the same bits
    let hs: Vec<u64> = std::thread::scope(|s| {
        let v: Vec<_> = (0..4).map(|_| s.spawn(|| pile_hash(42, 600))).collect();
        v.into_iter().map(|j| j.join().unwrap()).collect()
    });
    println!("4 concurrent threads seed42: all identical to run1 = {}", hs.iter().all(|&x| x == a));
}

fn throughput() {
    println!("\n## (vii) throughput: 50-box pile (0.5 m cubes, dropped), single thread");
    println!("dt\tsubsteps\tsim_s\tsteps\twall_ms\tsteps_per_s\tsleeping_at_end");
    for &(dt, ss, simt) in &[(1.0 / 60.0, 4, 5.0), (1.0 / 60.0, 8, 5.0), (1.0 / 240.0, 1, 5.0), (1.0 / 240.0, 4, 5.0)] {
        let (mut w, hs) = pile_world(7, 50, dt, ss);
        let n = (simt / dt as f64).round() as usize;
        let t = Instant::now();
        for _ in 0..n {
            w.step();
        }
        let el = t.elapsed().as_secs_f64();
        let sl = hs.iter().filter(|h| w.bodies[**h].is_sleeping()).count();
        println!(
            "1/{:.0}\t{}\t{}\t{}\t{:.1}\t{:.0}\t{}",
            1.0 / dt,
            ss,
            simt,
            n,
            el * 1e3,
            n as f64 / el,
            sl
        );
    }
    if std::env::args().nth(1).as_deref() == Some("throughput1") {
        // single-thread sequential ensemble (works under WASI without threads)
        for (nbox, label) in [(50usize, "50-box pile"), (5, "5-box simple scene")] {
            let t = Instant::now();
            for seed in 0..64u64 {
                let (mut w, _hs) = pile_world(1000 + seed, nbox, 1.0 / 60.0, 4);
                for _ in 0..300 { w.step(); }
            }
            println!("sequential ensemble: 64 x 5 s rollouts of {} at 1/60 x4, 1 thread: {:.1} ms", label, t.elapsed().as_secs_f64() * 1e3);
        }
        return;
    }
    // Monte-Carlo ensemble: 64 perturbed 5 s rollouts, 4 threads, 1/60 x4
    for (nbox, label) in [(50usize, "50-box pile"), (5, "5-box simple scene")] {
        let t = Instant::now();
        let results: Vec<u64> = std::thread::scope(|s| {
            let js: Vec<_> = (0..4u64)
                .map(|tid| {
                    s.spawn(move || {
                        let mut out = vec![];
                        for k in 0..16u64 {
                            let seed = tid * 16 + k;
                            let (mut w, hs) = pile_world(1000 + seed, nbox, 1.0 / 60.0, 4);
                            for _ in 0..300 {
                                w.step();
                            }
                            out.push(state_hash(&w, &hs));
                        }
                        out
                    })
                })
                .collect();
            js.into_iter().flat_map(|j| j.join().unwrap()).collect()
        });
        println!(
            "ensemble: 64 x 5 s rollouts of {} at 1/60 x4, 4 threads: {:.1} ms wall ({} results)",
            label,
            t.elapsed().as_secs_f64() * 1e3,
            results.len()
        );
    }
}

// ---------------------------------------------------------------- (viii) bowl
/// Closed hemispherical bowl: outer radius ro, inner ri, opening up (+y), rim at y=0.
fn bowl_mesh(ro: f64, ri: f64, nphi: usize, nth: usize) -> (Vec<Vector>, Vec<[u32; 3]>) {
    let mut v = vec![];
    let mut idx = vec![];
    // outer: bottom pole index 0, then rings phi=1..=nphi (phi from bottom pole to rim)
    v.push(Vector::new(0.0, -ro, 0.0));
    let ring = |rad: f64, j: usize, k: usize| {
        let phi = (j as f64 / nphi as f64) * (PI / 2.0);
        let th = (k as f64 / nth as f64) * 2.0 * PI;
        // libm (not std) trig so the mesh is bit-identical on native and wasm
        Vector::new(rad * libm::sin(phi) * libm::cos(th), -rad * libm::cos(phi), rad * libm::sin(phi) * libm::sin(th))
    };
    for j in 1..=nphi {
        for k in 0..nth {
            v.push(ring(ro, j, k));
        }
    }
    let inner0 = v.len() as u32;
    v.push(Vector::new(0.0, -ri, 0.0));
    for j in 1..=nphi {
        for k in 0..nth {
            v.push(ring(ri, j, k));
        }
    }
    let o = |j: usize, k: usize| -> u32 { if j == 0 { 0 } else { (1 + (j - 1) * nth + (k % nth)) as u32 } };
    let i = |j: usize, k: usize| -> u32 {
        if j == 0 { inner0 } else { inner0 + (1 + (j - 1) * nth + (k % nth)) as u32 }
    };
    for j in 0..nphi {
        for k in 0..nth {
            // outer surface, normals outward (away from centre)
            if j == 0 {
                idx.push([o(0, 0), o(1, k + 1), o(1, k)]);
                idx.push([i(0, 0), i(1, k), i(1, k + 1)]);
            } else {
                idx.push([o(j, k), o(j, k + 1), o(j + 1, k + 1)]);
                idx.push([o(j, k), o(j + 1, k + 1), o(j + 1, k)]);
                idx.push([i(j, k), i(j + 1, k + 1), i(j, k + 1)]);
                idx.push([i(j, k), i(j + 1, k), i(j + 1, k + 1)]);
            }
        }
    }
    // shells above were generated with inward winding: flip them (rim below is already outward)
    let mut idx: Vec<[u32; 3]> = idx.into_iter().map(|t| [t[0], t[2], t[1]]).collect();
    // rim annulus at j = nphi joining outer and inner rings (normal +y)
    for k in 0..nth {
        idx.push([o(nphi, k), i(nphi, k), i(nphi, k + 1)]);
        idx.push([o(nphi, k), i(nphi, k + 1), o(nphi, k + 1)]);
    }
    (v, idx)
}

/// Polyhedral mass properties (Mirtich 1996 / Eberly "Polyhedral Mass Properties").
/// Returns (volume, com, inertia tensor about COM for unit density [Ixx,Iyy,Izz,Ixy,Iyz,Ixz]).
fn poly_mass(v: &[Vector], idx: &[[u32; 3]]) -> (f64, Vector, [f64; 6]) {
    let mut intg = [0.0f64; 10]; // 1, x, y, z, x2, y2, z2, xy, yz, zx
    fn sub(w0: f64, w1: f64, w2: f64) -> (f64, f64, f64, f64, f64, f64) {
        let t0 = w0 + w1;
        let f1 = t0 + w2;
        let t1 = w0 * w0;
        let t2 = t1 + w1 * t0;
        let f2 = t2 + w2 * f1;
        let f3 = w0 * t1 + w1 * t2 + w2 * f2;
        let g0 = f2 + w0 * (f1 + w0);
        let g1 = f2 + w1 * (f1 + w1);
        let g2 = f2 + w2 * (f1 + w2);
        let _ = (g1, g2);
        (f1, f2, f3, g0, g1, g2)
    }
    for t in idx {
        let (p0, p1, p2) = (v[t[0] as usize], v[t[1] as usize], v[t[2] as usize]);
        let d = (p1 - p0).cross(p2 - p0);
        let (f1x, f2x, f3x, g0x, g1x, g2x) = sub(p0.x, p1.x, p2.x);
        let (_f1y, f2y, f3y, g0y, g1y, g2y) = sub(p0.y, p1.y, p2.y);
        let (_f1z, f2z, f3z, g0z, g1z, g2z) = sub(p0.z, p1.z, p2.z);
        intg[0] += d.x * f1x;
        intg[1] += d.x * f2x;
        intg[2] += d.y * f2y;
        intg[3] += d.z * f2z;
        intg[4] += d.x * f3x;
        intg[5] += d.y * f3y;
        intg[6] += d.z * f3z;
        intg[7] += d.x * (p0.y * g0x + p1.y * g1x + p2.y * g2x);
        intg[8] += d.y * (p0.z * g0y + p1.z * g1y + p2.z * g2y);
        intg[9] += d.z * (p0.x * g0z + p1.x * g1z + p2.x * g2z);
    }
    let mult = [1.0 / 6.0, 1.0 / 24.0, 1.0 / 24.0, 1.0 / 24.0, 1.0 / 60.0, 1.0 / 60.0, 1.0 / 60.0, 1.0 / 120.0, 1.0 / 120.0, 1.0 / 120.0];
    for k in 0..10 {
        intg[k] *= mult[k];
    }
    let m = intg[0];
    let c = Vector::new(intg[1] / m, intg[2] / m, intg[3] / m);
    let ixx = intg[5] + intg[6] - m * (c.y * c.y + c.z * c.z);
    let iyy = intg[4] + intg[6] - m * (c.z * c.z + c.x * c.x);
    let izz = intg[4] + intg[5] - m * (c.x * c.x + c.y * c.y);
    let ixy = -(intg[7] - m * c.x * c.y);
    let iyz = -(intg[8] - m * c.y * c.z);
    let ixz = -(intg[9] - m * c.z * c.x);
    (m, c, [ixx, iyy, izz, ixy, iyz, ixz])
}

/// Cyclic Jacobi eigen-decomposition of a symmetric 3x3 matrix using only +,-,*,/,sqrt
/// (all IEEE-754 correctly rounded => bit-identical on every platform).
fn jacobi_eigen3(a_in: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut a = a_in;
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _sweep in 0..50 {
        let off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
        if off == 0.0 { break; }
        for &(p, q) in &[(0usize, 1usize), (0, 2), (1, 2)] {
            if a[p][q] == 0.0 { continue; }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for k in 0..3 {
                let akp = a[k][p];
                let akq = a[k][q];
                a[k][p] = c * akp - s * akq;
                a[k][q] = s * akp + c * akq;
            }
            for k in 0..3 {
                let apk = a[p][k];
                let aqk = a[q][k];
                a[p][k] = c * apk - s * aqk;
                a[q][k] = s * apk + c * aqk;
            }
            for k in 0..3 {
                let vkp = v[k][p];
                let vkq = v[k][q];
                v[k][p] = c * vkp - s * vkq;
                v[k][q] = s * vkp + c * vkq;
            }
        }
    }
    ([a[0][0], a[1][1], a[2][2]], v)
}

/// Deterministic mass properties from a closed mesh (Eberly integrals + Jacobi), for density rho.
fn deterministic_mass_props(v: &[Vector], idx: &[[u32; 3]], rho: f64) -> MassProperties {
    let (vol, com, i) = poly_mass(v, idx);
    let m = [[i[0], i[3], i[5]], [i[3], i[1], i[4]], [i[5], i[4], i[2]]];
    let (ev, mut vecs) = jacobi_eigen3(m);
    // ensure right-handed frame
    let det = vecs[0][0] * (vecs[1][1] * vecs[2][2] - vecs[1][2] * vecs[2][1])
        - vecs[0][1] * (vecs[1][0] * vecs[2][2] - vecs[1][2] * vecs[2][0])
        + vecs[0][2] * (vecs[1][0] * vecs[2][1] - vecs[1][1] * vecs[2][0]);
    if det < 0.0 { for k in 0..3 { vecs[k][2] = -vecs[k][2]; } }
    let cols = rapier3d_f64::math::Matrix::from_cols(
        Vector::new(vecs[0][0], vecs[1][0], vecs[2][0]),
        Vector::new(vecs[0][1], vecs[1][1], vecs[2][1]),
        Vector::new(vecs[0][2], vecs[1][2], vecs[2][2]),
    );
    let q = Rotation::from_mat3(&cols);
    MassProperties::with_principal_inertia_frame(com, vol * rho, Vector::new(ev[0], ev[1], ev[2]) * rho, q)
}

fn massprops() {
    println!("\n## mass-property oracle check: closed hemispherical bowl ro=1, ri=0.9 (unit density)");
    let (ro, ri) = (1.0f64, 0.9f64);
    let vol_an = 2.0 / 3.0 * PI * (ro.powi(3) - ri.powi(3));
    // COM of solid hemisphere (pointing down): -3R/8; shell = difference
    let m_o = 2.0 / 3.0 * PI * ro.powi(3);
    let m_i = 2.0 / 3.0 * PI * ri.powi(3);
    let com_an = -(m_o * 3.0 * ro / 8.0 - m_i * 3.0 * ri / 8.0) / (m_o - m_i);
    // inertia about symmetry axis through centre of sphere: 2/5 m R^2 (hemisphere), Iyy same about COM (axis passes through COM)
    let iyy_an = 0.4 * (m_o * ro * ro - m_i * ri * ri);
    // Ixx about sphere centre: 2/5 m R^2 ; shift to COM: I - m d^2
    let ixx_an = iyy_an - (m_o - m_i) * com_an * com_an;
    println!("mesh_res\ttris\tvol_err_rel\tcom_y\tcom_y_analytic\tIxx_rel_err\tIyy_rel_err\tparry_vol_rel_err");
    for &(np, nt) in &[(16usize, 32usize), (64, 128), (256, 512)] {
        let (v, idx) = bowl_mesh(ro, ri, np, nt);
        let (m, c, ii) = poly_mass(&v, &idx);
        let parry_mp = SharedShape::trimesh(v.clone(), idx.clone()).unwrap().mass_properties(1.0);
        println!(
            "{}x{}\t{}\t{:+.2e}\t{:.5}\t{:.5}\t{:+.2e}\t{:+.2e}\t{:+.2e}",
            np,
            nt,
            idx.len(),
            (m - vol_an) / vol_an,
            c.y,
            com_an,
            (ii[0] - ixx_an) / ixx_an,
            (ii[1] - iyy_an) / iyy_an,
            (parry_mp.mass() - vol_an) / vol_an
        );
    }
    // unit cube sanity: I = m/6
    let cube_v: Vec<Vector> = (0..8)
        .map(|k| Vector::new((k & 1) as f64 - 0.5, ((k >> 1) & 1) as f64 - 0.5, ((k >> 2) & 1) as f64 - 0.5))
        .collect();
    let cube_i: Vec<[u32; 3]> = vec![
        [0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5],
    ];
    let (m, c, ii) = poly_mass(&cube_v, &cube_i);
    println!("unit cube: vol={} com={:?} Ixx={} (exact 1/6={:.6}) Ixy={}", m, c, ii[0], 1.0 / 6.0, ii[3]);
}

fn bowl() {
    println!("\n## (viii) concave: sphere r=0.1 dropped into hemispherical bowl (ro=1, ri=0.9, 32x64 mesh)");
    let (v, idx) = bowl_mesh(1.0, 0.9, 32, 64);
    println!("mesh: {} verts, {} tris", v.len(), idx.len());
    let dt = 1.0 / 60.0;
    let ss = 4;
    // expected rest: inner bottom y=-0.9 + r
    let expect = Vector::new(0.0, -0.9 + 0.1, 0.0);
    // A) fixed trimesh bowl; A1 undamped (ball should roll forever, staying on the inner surface |p| = 0.8),
    // A2 with angular damping 2.0 (should settle at the bottom).
    for &(label, adamp) in &[("A1 undamped", 0.0f64), ("A2 ang.damping 2.0", 2.0)] {
        let mut w = world(dt, ss);
        w.insert(
            RigidBodyBuilder::fixed(),
            ColliderBuilder::trimesh_with_flags(v.clone(), idx.clone(), TriMeshFlags::FIX_INTERNAL_EDGES | TriMeshFlags::ORIENTED)
                .unwrap()
                .friction(0.3),
        );
        let (b, _) = w.insert(
            RigidBodyBuilder::dynamic().translation(Vector::new(0.4, 0.5, 0.2)).angular_damping(adamp),
            ColliderBuilder::ball(0.1).friction(0.3).density(1000.0),
        );
        let n = (20.0 / dt) as usize;
        let (mut rmin, mut rmax, mut ymax) = (f64::MAX, 0.0f64, -1.0f64);
        let mut e_first = 0.0;
        let mut e_last = 0.0;
        for i in 0..n {
            w.step();
            let rb = &w.bodies[b];
            let p = rb.translation();
            let e = 0.5 * rb.mass() * rb.linvel().length_squared() + rb.mass() * G * p.y;
            if i == (2.0 / dt) as usize { e_first = e; }
            if i >= (15.0 / dt) as usize {
                rmin = rmin.min(p.length());
                rmax = rmax.max(p.length());
                ymax = ymax.max(p.y);
            }
            e_last = e;
        }
        let p = w.bodies[b].translation();
        println!(
            "{} fixed trimesh bowl: final {:.4?}; last 5 s: |p| in [{:.4},{:.4}] (contact => 0.8), max y {:.3} (rim 0); dist to bottom rest {:.2e} m; trans.energy t=2s {:.3} J -> t=20s {:.3} J; sleeping {}",
            label, p, rmin, rmax, ymax, (p - expect).length(), e_first, e_last, w.bodies[b].is_sleeping()
        );
    }
    // B) dynamic bowl via VHACD convex decomposition resting on ground
    {
        let t = Instant::now();
        let params = VHACDParameters { concavity: 0.01, ..Default::default() };
        let cb = ColliderBuilder::convex_decomposition_with_params(&v, &idx, &params).density(500.0).friction(0.3);
        let el = t.elapsed().as_secs_f64();
        let nparts = cb.shape.as_compound().map(|c| c.shapes().len()).unwrap_or(0);
        let mut w = world(dt, ss);
        ground(&mut w, 0.5, 0.0);
        let (bowl_h, _) = w.insert(RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 1.0, 0.0)), cb);
        let (b, _) = w.insert(
            RigidBodyBuilder::dynamic().translation(Vector::new(0.4, 1.5, 0.2)),
            ColliderBuilder::ball(0.1).friction(0.3).density(1000.0),
        );
        for _ in 0..(20.0 / dt) as usize {
            w.step();
        }
        let bp = w.bodies[bowl_h].translation();
        let up = *w.bodies[bowl_h].rotation() * Vector::Y;
        let p = w.bodies[b].translation() - bp;
        println!(
            "B dynamic VHACD bowl (concavity 0.01): {} convex parts, decomposition {:.0} ms; bowl pos {:.3?} tilt {:.2} deg; sphere rel {:.4?}, dist to expected {:.3} m, inside {}",
            nparts,
            el * 1e3,
            bp,
            up.y.clamp(-1.0, 1.0).acos().to_degrees(),
            p,
            (p - expect).length(),
            p.y < 0.0 && (p.x * p.x + p.z * p.z).sqrt() < 0.9
        );
    }
    // C) dynamic trimesh bowl on cuboid ground + sphere inside
    {
        let mut w = world(dt, ss);
        ground(&mut w, 0.5, 0.0);
        let (bowl_h, _) = w.insert(
            RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 1.0, 0.0)),
            ColliderBuilder::trimesh_with_flags(v.clone(), idx.clone(), TriMeshFlags::FIX_INTERNAL_EDGES | TriMeshFlags::ORIENTED)
                .unwrap()
                .density(500.0)
                .friction(0.3),
        );
        let (b, _) = w.insert(
            RigidBodyBuilder::dynamic().translation(Vector::new(0.4, 1.5, 0.2)),
            ColliderBuilder::ball(0.1).friction(0.3).density(1000.0),
        );
        for _ in 0..(20.0 / dt) as usize {
            w.step();
        }
        let bp = w.bodies[bowl_h].translation();
        let p = w.bodies[b].translation() - bp;
        println!(
            "C dynamic trimesh bowl on box ground: bowl y {:.4} (expect 1.0), sphere rel {:.4?}, dist to expected {:.3} m",
            bp.y,
            p,
            (p - expect).length()
        );
    }
    // D) dynamic trimesh bowl dropped on a FIXED TRIMESH floor (trimesh-vs-trimesh)
    {
        let mut w = world(dt, ss);
        let fv = vec![
            Vector::new(-5.0, 0.0, -5.0), Vector::new(5.0, 0.0, -5.0), Vector::new(5.0, 0.0, 5.0), Vector::new(-5.0, 0.0, 5.0),
            Vector::new(-5.0, -1.0, -5.0), Vector::new(5.0, -1.0, -5.0), Vector::new(5.0, -1.0, 5.0), Vector::new(-5.0, -1.0, 5.0),
        ];
        let fi = vec![[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7], [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5], [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]];
        w.insert(RigidBodyBuilder::fixed(), ColliderBuilder::trimesh_with_flags(fv, fi, TriMeshFlags::FIX_INTERNAL_EDGES | TriMeshFlags::ORIENTED).unwrap());
        let (bowl_h, _) = w.insert(
            RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 1.5, 0.0)),
            ColliderBuilder::trimesh_with_flags(v.clone(), idx.clone(), TriMeshFlags::FIX_INTERNAL_EDGES | TriMeshFlags::ORIENTED)
                .unwrap()
                .density(500.0),
        );
        let mut miny: f64 = 10.0;
        for _ in 0..(5.0 / dt) as usize {
            w.step();
            miny = miny.min(w.bodies[bowl_h].translation().y);
        }
        let bp = w.bodies[bowl_h].translation();
        let up = *w.bodies[bowl_h].rotation() * Vector::Y;
        println!(
            "D dynamic trimesh bowl dropped 0.5 m onto FIXED TRIMESH floor: final y {:.4} (expect 1.0), min y {:.4}, tilt {:.2} deg",
            bp.y,
            miny,
            up.y.clamp(-1.0, 1.0).acos().to_degrees()
        );
    }
}

// ---------------------------------------------------------------- extra: rolling sphere
fn rolling() {
    println!("\n## extra: solid sphere rolling (no slip) down 20 deg incline, mu=0.8; a = 5/7 g sin(theta)");
    let theta = 20f64.to_radians();
    println!("dt\tsubsteps\ta_sim\ta_analytic\trel_err");
    for &(dt, ss) in &[(1.0 / 60.0, 4), (1.0 / 240.0, 4)] {
        let mut w = world(dt, ss);
        let rot = Vector::new(0.0, 0.0, theta);
        let n = Vector::new(-theta.sin(), theta.cos(), 0.0);
        let down = Vector::new(-theta.cos(), -theta.sin(), 0.0);
        w.insert(RigidBodyBuilder::fixed().rotation(rot), ColliderBuilder::cuboid(40.0, 0.5, 5.0).friction(0.8));
        let p0 = n * 0.75;
        let (b, _) = w.insert(
            RigidBodyBuilder::dynamic().translation(p0).can_sleep(false),
            ColliderBuilder::ball(0.25).friction(0.8),
        );
        for _ in 0..(0.1 / dt).round() as usize {
            w.step();
        }
        let s0 = (w.bodies[b].translation() - p0).dot(down);
        let v0 = w.bodies[b].linvel().dot(down);
        let t = 2.0;
        for _ in 0..(t / dt).round() as usize {
            w.step();
        }
        let s1 = (w.bodies[b].translation() - p0).dot(down);
        let a = 2.0 * ((s1 - s0) - v0 * t) / (t * t);
        let an = 5.0 / 7.0 * G * theta.sin();
        println!("1/{:.0}\t{}\t{:.5}\t{:.5}\t{:+.2e}", 1.0 / dt, ss, a, an, (a - an) / an);
    }
}

// ---------------------------------------------------------------- extra: kinematic pusher
fn kinematic() {
    println!("\n## extra: kinematic paddle (1 m/s) pushes a 1 kg-ish box on frictionless ground");
    let dt = 1.0 / 60.0;
    let mut w = world(dt, 4);
    ground(&mut w, 0.0, 0.0);
    let (pad, _) = w.insert(
        RigidBodyBuilder::kinematic_position_based().translation(Vector::new(-1.0, 0.5, 0.0)),
        ColliderBuilder::cuboid(0.1, 0.5, 0.5).friction(0.0),
    );
    let (b, _) = w.insert(
        RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 0.25, 0.0)),
        ColliderBuilder::cuboid(0.25, 0.25, 0.25).friction(0.0),
    );
    for i in 0..180 {
        let x = -1.0 + (i + 1) as f64 * dt * 1.0;
        w.bodies[pad].set_next_kinematic_translation(Vector::new(x, 0.5, 0.0));
        w.step();
    }
    let padx = w.bodies[pad].translation().x;
    let bx = w.bodies[b].translation().x;
    println!(
        "after 3 s: paddle x {:.3}, box x {:.3}, gap (box_left - paddle_right) {:.4} m, box vx {:.3} m/s",
        padx,
        bx,
        (bx - 0.25) - (padx + 0.1),
        w.bodies[b].linvel().x
    );
}

fn main() {
    let arg = std::env::args().nth(1).unwrap_or_else(|| "all".into());
    let all = arg == "all";
    if all || arg == "freefall" { freefall(); }
    if all || arg == "incline" { incline(); }
    if all || arg == "bounce" { bounce(); }
    if all || arg == "stack" { stack(); }
    if all || arg == "pendulum" { pendulum(); }
    if all || arg == "determinism" { determinism(); }
    if all || arg == "throughput" || arg == "throughput1" { throughput(); }
    if all || arg == "massprops" { massprops(); }
    if all || arg == "bowl" { bowl(); }
    if all || arg == "rolling" { rolling(); }
    if all || arg == "kinematic" { kinematic(); }
    if arg == "mpdebug" {
        let (v, idx) = bowl_mesh(1.0, 0.9, 64, 128);
        let mp = MassProperties::from_trimesh(1.0, &v, &idx);
        let (vol, com) = rapier3d_f64::parry::mass_properties::details::trimesh_signed_volume_and_center_of_mass(&v, &idx);
        println!("from_trimesh mass {} com {:?} | signed_vol {} com {:?} | inv_mass {}", mp.mass(), mp.local_com, vol, com, mp.inv_mass);
        let shp = SharedShape::trimesh(v.clone(), idx.clone()).unwrap();
        let tm = shp.as_trimesh().unwrap();
        let (m2, c2, _) = poly_mass(&v, &idx);
        let shift: Vec<Vector> = v.iter().map(|p| *p + Vector::new(3.0, -7.0, 2.0)).collect();
        let (m3, c3, _) = poly_mass(&shift, &idx);
        println!("closedness check: vol at origin {} vs translated {} ; com shift {:?}", m2, m3, c3 - c2);
        println!("shape verts {} tris {} (input {} {})", tm.vertices().len(), tm.indices().len(), v.len(), idx.len());
    }
    if arg == "vhacdhash" {
        let (v, idx) = bowl_mesh(1.0, 0.9, 32, 64);
        let params = VHACDParameters { concavity: 0.01, ..Default::default() };
        let sh = SharedShape::convex_decomposition_with_params(&v, &idx, &params);
        let c = sh.as_compound().unwrap();
        let mut h: u64 = 0xcbf29ce484222325;
        let mut nv = 0;
        for (_, part) in c.shapes() {
            let poly = part.as_convex_polyhedron().unwrap();
            for p in poly.points() {
                nv += 1;
                for x in [p.x, p.y, p.z] {
                    for b in x.to_bits().to_le_bytes() { h ^= b as u64; h = h.wrapping_mul(0x100000001b3); }
                }
            }
        }
        println!("vhacd parts {} hull verts {} hash {:016x}", c.shapes().len(), nv, h);
        let mp = sh.mass_properties(500.0);
        println!("compound mass props: {:?}", mp);
        for (pose, part) in c.shapes().iter().take(3) {
            println!("part pose {:?} mp {:?}", pose, part.mass_properties(500.0));
        }
        // repeat bowl input hash
        let mut hv: u64 = 0xcbf29ce484222325;
        for p in &v { for x in [p.x, p.y, p.z] { for b in x.to_bits().to_le_bytes() { hv ^= b as u64; hv = hv.wrapping_mul(0x100000001b3); } } }
        println!("input mesh hash {:016x}", hv);
    }
    if arg == "hullhash" {
        // 30 random convex hulls (12-point clouds) dropped on ground; hash after 600 steps
        let mut w = world(1.0 / 60.0, 4);
        ground(&mut w, 0.6, 0.1);
        let mut rng = SplitMix64(5);
        let mut hs = vec![];
        for i in 0..30 {
            let pts: Vec<Vector> = (0..12).map(|_| Vector::new(rng.unif() - 0.5, rng.unif() - 0.5, rng.unif() - 0.5) * 0.6).collect();
            let (h, _) = w.insert(
                RigidBodyBuilder::dynamic().translation(Vector::new((rng.unif() - 0.5) * 2.0, 1.0 + i as f64 * 0.5, (rng.unif() - 0.5) * 2.0)),
                ColliderBuilder::convex_hull(&pts).unwrap().friction(0.6),
            );
            hs.push(h);
        }
        let mut first_diff_probe = vec![];
        for k in 0..600 {
            w.step();
            if k % 50 == 49 { first_diff_probe.push(state_hash(&w, &hs)); }
        }
        for (k, h) in first_diff_probe.iter().enumerate() { println!("hull pile step {} hash {:016x}", (k + 1) * 50, h); }
    }
    if arg == "bowlhash" {
        let (v, idx) = bowl_mesh(1.0, 0.9, 32, 64);
        let params = VHACDParameters { concavity: 0.01, ..Default::default() };
        let dmp = deterministic_mass_props(&v, &idx, 500.0);
        println!("deterministic mp: {:?}", dmp);
        for &(with_ball, compound, det_mp) in &[(false, true, false), (true, true, false), (true, false, false), (false, true, true), (true, true, true)] {
            let mut w = world(1.0 / 60.0, 4);
            ground(&mut w, 0.5, 0.0);
            let cb = if compound {
                ColliderBuilder::convex_decomposition_with_params(&v, &idx, &params)
            } else {
                ColliderBuilder::trimesh_with_flags(v.clone(), idx.clone(), TriMeshFlags::FIX_INTERNAL_EDGES | TriMeshFlags::ORIENTED).unwrap()
            };
            let cb = if det_mp { cb.mass_properties(dmp) } else { cb.density(500.0) };
            let (bowl_h, _) = w.insert(RigidBodyBuilder::dynamic().translation(Vector::new(0.0, 1.0, 0.0)), cb.friction(0.3));
            let mut hs = vec![bowl_h];
            if with_ball {
                let (b, _) = w.insert(
                    RigidBodyBuilder::dynamic().translation(Vector::new(0.4, 1.5, 0.2)),
                    ColliderBuilder::ball(0.1).friction(0.3).density(1000.0),
                );
                hs.push(b);
            }
            let mut line = format!("ball={} compound={} det_mp={}:", with_ball, compound, det_mp);
            for k in 0..1200 {
                w.step();
                if k % 100 == 99 { line += &format!(" {:04x}", state_hash(&w, &hs) & 0xffff); }
            }
            println!("{}", line);
        }
    }
    if arg == "trighash" {
        // compare std vs libm trig bit patterns over 100k arguments
        let (mut hs, mut hl) = (0xcbf29ce484222325u64, 0xcbf29ce484222325u64);
        let mut ndiff = 0;
        for k in 0..100_000u64 {
            let x = (k as f64) * 0.000_123_456_7 - 3.0;
            let a = [x.sin(), x.cos(), x.atan2(0.7), x.acos().max(-9.0) * 0.0 + (x * 0.3).acos(), x.exp()];
            let b = [libm::sin(x), libm::cos(x), libm::atan2(x, 0.7), libm::acos(x * 0.3), libm::exp(x)];
            for (u, v) in a.iter().zip(b.iter()) {
                if u.to_bits() != v.to_bits() { ndiff += 1; }
                for bb in u.to_bits().to_le_bytes() { hs ^= bb as u64; hs = hs.wrapping_mul(0x100000001b3); }
                for bb in v.to_bits().to_le_bytes() { hl ^= bb as u64; hl = hl.wrapping_mul(0x100000001b3); }
            }
        }
        println!("std trig hash {:016x} | libm trig hash {:016x} | std!=libm on this platform: {} of 500000", hs, hl, ndiff);
    }
    if arg == "hash" {
        println!("{:016x}", pile_hash(42, 600));
    }
}
