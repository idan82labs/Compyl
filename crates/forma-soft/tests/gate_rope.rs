//! Rope accuracy gates (tolerances fixed here before the runs):
//! * catenary sag of a flexible chain pinned at both ends within 0.1 % of the elastic catenary
//!   (Irvine, *Cable Structures*, 1981, §2.2) at 64, 128 and 256 segments, with the observed
//!   convergence order reported (static solve: settle-only damping);
//! * period of a rope-suspended mass within 0.3 % of the exact compound-pendulum period
//!   (complete elliptic integral for the amplitude, static rope stretch included).
use forma_soft::coupling::NoRigid;
use forma_soft::material::Rope;
use forma_soft::mesh::rope_line;
use forma_soft::metrics::convergence_order;
use forma_soft::model::SceneBuilder;
use forma_soft::{Params, SoftWorld};

const G: f64 = 9.80665;
/// Ropes use the direct chain solve, exact per substep: the default real-time budget.
const REF_SUBSTEPS: usize = 40;
const REF_ITERATIONS: usize = 1;

/// Elastic catenary between level supports `span` apart; unstretched length `l0`, weight per
/// unstretched length `w`, axial stiffness `ea`. Returns the mid-span sag.
fn elastic_catenary_sag(span: f64, l0: f64, w: f64, ea: f64) -> f64 {
    let wt = w * l0;
    let span_of = |h: f64| 2.0 * h * l0 / wt * (wt / (2.0 * h)).asinh() + h * l0 / ea;
    // bisection on the horizontal tension H
    let (mut lo, mut hi) = (1e-6 * wt, 1e3 * wt);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if span_of(mid) < span {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let h = 0.5 * (lo + hi);
    h * l0 / wt * ((1.0 + (wt / (2.0 * h)).powi(2)).sqrt() - 1.0) + wt * l0 / (8.0 * ea)
}

fn chain() -> Rope {
    // a perfectly flexible chain: the closed form has no bending stiffness
    Rope {
        ei: 0.0,
        gj: 0.0,
        ..Rope::polyester_10mm()
    }
}

fn simulate_sag(segments: usize) -> f64 {
    let rope = chain();
    let (span, l0): (f64, f64) = (1.0, 1.2);
    // rest shape: a symmetric V of the right length between the supports
    let half = 0.5 * l0;
    let drop = (half * half - 0.25 * span * span).sqrt();
    let mut pts = rope_line([-0.5, 0.0, 2.0], [0.0, 0.0, 2.0 - drop], segments / 2);
    pts.extend(
        rope_line([0.0, 0.0, 2.0 - drop], [0.5, 0.0, 2.0], segments / 2)
            .into_iter()
            .skip(1),
    );
    let mut b = SceneBuilder::new();
    let base = b.add_rope(&pts, &rope, "rope");
    b.pin(base);
    b.pin(base + segments);
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            substeps: REF_SUBSTEPS,
            iterations: REF_ITERATIONS,
            air_density: 0.0,
            settle_damping: 5.0,
            ..Default::default()
        },
    );
    // settle (static solve)
    for _ in 0..(20 * 30) {
        w.step(1.0 / 30.0, &mut NoRigid);
    }
    let mid = w.model.x.get(base + segments / 2);
    2.0 - mid.z
}

#[test]
fn gate_catenary_sag_within_0p1_percent_at_three_resolutions() {
    let rope = chain();
    let exact = elastic_catenary_sag(1.0, 1.2, rope.linear_density * G, rope.ea);
    let mut hs = Vec::new();
    let mut errs = Vec::new();
    for n in [64usize, 128, 256] {
        let s = simulate_sag(n);
        let e = (s - exact) / exact;
        println!(
            "catenary n={n}: sag {s:.6} m, elastic catenary {exact:.6} m, error {:+.4} %",
            100.0 * e
        );
        hs.push(1.0 / n as f64);
        errs.push(e);
    }
    println!(
        "observed convergence order {:.2}",
        convergence_order(&hs, &errs)
    );
    for e in &errs {
        assert!(e.abs() <= 1e-3, "sag error {:.4} % > 0.1 %", 100.0 * e);
    }
}

/// Exact period of a compound pendulum: T = 4 √(I / (M g d)) K(sin(θ0/2)).
fn compound_period(i_pivot: f64, m: f64, d: f64, theta0: f64) -> f64 {
    let k = (0.5 * theta0).sin();
    // K(k) by the arithmetic–geometric mean
    let (mut a, mut b) = (1.0f64, (1.0 - k * k).sqrt());
    for _ in 0..40 {
        let an = 0.5 * (a + b);
        b = (a * b).sqrt();
        a = an;
    }
    let kk = std::f64::consts::PI / (2.0 * a);
    4.0 * (i_pivot / (m * G * d)).sqrt() * kk
}

#[test]
fn gate_pendulum_period_within_0p3_percent() {
    let rope = Rope::nylon_10mm();
    let (l, bob, segs) = (1.0, 10.0, 20usize);
    let theta0: f64 = 5f64.to_radians();
    let pivot = [0.0, 0.0, 2.0];
    let end = [l * theta0.sin(), 0.0, 2.0 - l * theta0.cos()];
    let mut b = SceneBuilder::new();
    let base = b.add_rope(&rope_line(pivot, end, segs), &rope, "rope");
    b.pin(base);
    b.add_mass(base + segs, bob);
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            substeps: REF_SUBSTEPS,
            iterations: REF_ITERATIONS,
            air_density: 0.0,
            ..Default::default()
        },
    );
    // closed form: rigid rod of the rope's mass plus the bob, length stretched by the static
    // tension (bob weight at the bottom, plus half the rope weight on average)
    let mr = rope.linear_density * l;
    let stretch = (bob * G + 0.5 * mr * G) / rope.ea;
    let le = l * (1.0 + stretch);
    let m = bob + mr;
    let d = (bob * le + mr * le / 2.0) / m;
    let i = bob * le * le + mr * le * le / 3.0;
    let t_exact = compound_period(i, m, d, theta0);
    // measure upward zero crossings of x over 5 periods
    let dt = 1.0 / 30.0;
    let sub = 10;
    let mut crossings = Vec::new();
    let mut prev_x = w.model.x.get(base + segs).x;
    let mut t = 0.0;
    while crossings.len() < 6 && t < 20.0 {
        w.params.substeps = REF_SUBSTEPS / sub;
        w.step(dt / sub as f64, &mut NoRigid);
        t += dt / sub as f64;
        let x = w.model.x.get(base + segs).x;
        if prev_x < 0.0 && x >= 0.0 {
            // linear interpolation of the crossing time
            crossings.push(t - (dt / sub as f64) * x / (x - prev_x));
        }
        prev_x = x;
    }
    assert!(crossings.len() >= 6, "pendulum did not swing");
    let period = (crossings[5] - crossings[0]) / 5.0;
    let err = (period - t_exact) / t_exact;
    println!(
        "pendulum: period {period:.6} s, exact {t_exact:.6} s, error {:+.4} %",
        100.0 * err
    );
    assert!(
        err.abs() <= 3e-3,
        "period error {:.4} % > 0.3 %",
        100.0 * err
    );
}
