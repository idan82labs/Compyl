//! Tunnelling attacks on `query::time_of_impact` (conservative advancement), with closed-form
//! impact times.

use forma_collide::query::{time_of_impact, Motion};
use forma_collide::Shape;

const I: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

fn case(name: &str, s1: &Shape, p1: [f64; 3], m1: Motion, s2: &Shape, p2: [f64; 3], m2: Motion, tmax: f64, exact: Option<f64>) -> bool {
    let t0 = std::time::Instant::now();
    let r = time_of_impact(s1, &p1, &I, &m1, s2, &p2, &I, &m2, tmax, 0.0, 1e-9);
    let el = t0.elapsed().as_secs_f64();
    let ok = match (r, exact) {
        (Some(t), Some(x)) => t <= x + 1e-12 && t >= x - 1e-6 * tmax,
        (None, None) => true,
        _ => false,
    };
    println!(
        "{:<62} ours {:<24} exact {:<24} {:.1} ms  {}",
        name,
        format!("{r:?}"),
        format!("{exact:?}"),
        1e3 * el,
        if ok { "PASS" } else { "FAIL (tunnels or wrong)" }
    );
    ok
}

pub fn run() {
    let plate = Shape::Box {
        half: [1.0, 1.0, 0.005],
    };
    let still = Motion::default();
    let r = 0.0025;
    let ball = Shape::Sphere { radius: r };
    let mut fails = 0;
    // 1. the track's own scenario: 5 mm ball, 1000 m/s, straight down through a 1 cm plate
    let h = 0.5;
    fails += usize::from(!case(
        "bullet 1000 m/s, normal incidence",
        &ball,
        [0.0, 0.0, 0.005 + r + h],
        Motion { lin: [0.0, 0.0, -1000.0], ang: [0.0; 3] },
        &plate,
        [0.0; 3],
        still,
        1e-3,
        Some(h / 1000.0),
    ));
    // 2. grazing incidence: same bullet, 1000 m/s at angles below the plate's plane
    for ang in [1e-1f64, 1e-2, 1e-3, 1e-4, 1e-5] {
        let v = [1000.0 * ang.cos(), 0.0, -1000.0 * ang.sin()];
        let gap = 0.5e-3 * 1000.0 * ang.sin(); // hits at t = 0.5 ms
        fails += usize::from(!case(
            &format!("bullet 1000 m/s, grazing at {ang:e} rad"),
            &ball,
            [-0.6, 0.0, 0.005 + r + gap],
            Motion { lin: v, ang: [0.0; 3] },
            &plate,
            [0.0; 3],
            still,
            1e-3,
            Some(0.5e-3),
        ));
    }
    // 3. a thin needle (capsule r = 0.5 mm, 20 cm long) falling flat at 300 m/s onto the plate
    let needle = Shape::Capsule {
        radius: 5e-4,
        half_length: 0.1,
    };
    let mut nm = I;
    // lying along x: rotate z-axis to x
    nm = [0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0];
    let r1 = time_of_impact(
        &needle,
        &[0.0, 0.0, 0.005 + 5e-4 + 0.1],
        &nm,
        &Motion { lin: [0.0, 0.0, -300.0], ang: [0.0; 3] },
        &plate,
        &[0.0; 3],
        &I,
        &still,
        1e-3,
        0.0,
        1e-9,
    );
    let ok = matches!(r1, Some(t) if (t - 0.1 / 300.0).abs() < 1e-8);
    fails += usize::from(!ok);
    println!("{:<62} ours {:<24} exact {:<24}        {}", "needle flat, 300 m/s", format!("{r1:?}"), format!("{:?}", Some(0.1 / 300.0)), if ok { "PASS" } else { "FAIL" });
    // 4. a fast spinning thin plate edge passing a small ball (rotation dominated): a 2 m bar
    //    spinning at 2000 rad/s about z, ball at radius 0.9 m in its plane; it is hit within a
    //    quarter turn.
    let bar = Shape::Box {
        half: [1.0, 0.002, 0.01],
    };
    let r2 = time_of_impact(
        &bar,
        &[0.0; 3],
        &I,
        &Motion { lin: [0.0; 3], ang: [0.0, 0.0, 2000.0] },
        &Shape::Sphere { radius: 1e-3 },
        &[0.0, 0.9, 0.0],
        &I,
        &still,
        1e-3,
        0.0,
        1e-9,
    );
    // contact when the bar's side face reaches the ball: angle θ with 0.9 sin θ ... approx
    // π/2 − (0.002 + 0.001)/0.9 rad
    let th = std::f64::consts::FRAC_PI_2 - ((0.002f64 + 0.001) / 0.9).asin();
    let ok = matches!(r2, Some(t) if t <= th / 2000.0 + 1e-9 && t > 0.9 * th / 2000.0);
    fails += usize::from(!ok);
    println!("{:<62} ours {:<24} approx {:<23}        {}", "bar spinning 2000 rad/s", format!("{r2:?}"), format!("{:?}", Some(th / 2000.0)), if ok { "PASS" } else { "FAIL" });
    let _ = nm;
    println!("toi: {fails} failures");
}

/// Signed distance sphere (centre c, radius r) – box (half h, rotation R about its centre at
/// the origin): closed form (point–box) minus r.
fn sphere_box_sd(c: [f64; 3], r: f64, rm: &[f64; 9], h: [f64; 3]) -> f64 {
    let q = [
        rm[0] * c[0] + rm[3] * c[1] + rm[6] * c[2],
        rm[1] * c[0] + rm[4] * c[1] + rm[7] * c[2],
        rm[2] * c[0] + rm[5] * c[1] + rm[8] * c[2],
    ];
    let mut out = 0.0f64;
    let mut inside = f64::INFINITY;
    for k in 0..3 {
        let e = q[k].abs() - h[k];
        if e > 0.0 {
            out += e * e;
        }
        inside = inside.min(-e);
    }
    (if out > 0.0 { out.sqrt() } else { -inside }) - r
}

fn rot_y(th: f64) -> [f64; 9] {
    let (s, c) = th.sin_cos();
    [c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c]
}

/// Rotating plate (about y through its centre) and a fast sphere moving along x just above it:
/// the plate turns into the sphere's path. Ground truth by a dense scan of the closed form.
pub fn rotating() {
    let h = [1.0, 1.0, 0.01];
    let r = 0.01;
    let plate = Shape::Box { half: h };
    let ball = Shape::Sphere { radius: r };
    let mut fails = 0;
    for &(v, w, gap) in &[
        (1000.0, -1.0, 0.01),
        (1000.0, -5.0, 0.01),
        (1000.0, -20.0, 0.02),
        (300.0, -2.0, 0.005),
        (2000.0, -10.0, 0.05),
        (100.0, -3.0, 0.002),
    ] {
        let c0 = [-0.95, 0.0, h[2] + r + gap];
        let tmax: f64 = 1.9 / v;
        // dense scan for the first contact time (sd <= 0)
        let n = 2_000_000;
        let mut first = None;
        for i in 0..=n {
            let t = tmax * i as f64 / n as f64;
            let c = [c0[0] + v * t, c0[1], c0[2]];
            if sphere_box_sd(c, r, &rot_y(w * t), h) <= 0.0 {
                first = Some(t);
                break;
            }
        }
        let ours = time_of_impact(
            &plate,
            &[0.0; 3],
            &I,
            &Motion { lin: [0.0; 3], ang: [0.0, w, 0.0] },
            &ball,
            &c0,
            &I,
            &Motion { lin: [v, 0.0, 0.0], ang: [0.0; 3] },
            tmax,
            0.0,
            1e-9,
        );
        // penetration at ours' time (negative: it advanced past the first contact)
        let sd_at = ours.map(|t| sphere_box_sd([c0[0] + v * t, c0[1], c0[2]], r, &rot_y(w * t), h));
        let ok = match (ours, first) {
            (Some(t), Some(f)) => t <= f + tmax / n as f64,
            (None, None) => true,
            _ => false,
        };
        fails += usize::from(!ok);
        println!(
            "v {v:>6} m/s, plate ω {w:>5} rad/s, gap {gap}: ours {ours:?} (sd there {sd_at:?}), first contact {first:?}  {}",
            if ok { "PASS" } else { "FAIL (advanced past the first contact)" }
        );
    }
    println!("rotating: {fails} failures");
}
