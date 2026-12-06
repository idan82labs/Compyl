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
