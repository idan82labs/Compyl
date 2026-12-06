//! Signed-distance gate (`forma_collide::sdf`) against closed forms:
//!
//! * sphere field vs sphere: `max(|c| − r, 0) − R`; vs box: box point distance of the centre − R;
//! * torus field vs sphere (separated or penetrating less than half the tube radius):
//!   `φ(c) − r`;
//! * torus field vs capsule (separated): `min over the segment of φ − r`, the segment
//!   minimum by 4,000 samples refined by golden section.

use forma_collide::collider::{narrow_shapes, MAX_CONTACT_PAIR};
use forma_collide::math::{add_scl, axis_angle_quat, col, norm, quat2mat, sub, IDENTITY, M3, V3};
use forma_collide::sdf::{SdfSphere, SdfTorus};
use forma_collide::shape::{point_distance, SignedDistance};
use forma_collide::{CollideOptions, PreContact, Shape};
use std::sync::Arc;

struct Rng(u64);
impl Rng {
    fn u(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn sym(&mut self) -> f64 {
        2.0 * self.u() - 1.0
    }
    fn unit(&mut self) -> V3 {
        loop {
            let v = [self.sym(), self.sym(), self.sym()];
            let n = norm(&v);
            if n > 0.1 && n <= 1.0 {
                return [v[0] / n, v[1] / n, v[2] / n];
            }
        }
    }
}

fn deepest(s: &Shape, c: &V3, m: &M3, f: &Shape, margin: f64) -> Option<f64> {
    let mut con = vec![PreContact::default(); MAX_CONTACT_PAIR];
    let n = narrow_shapes(
        &mut con,
        margin,
        s,
        c,
        m,
        f,
        &[0.0; 3],
        &IDENTITY,
        &CollideOptions::default(),
    )
    .expect("sdf");
    (n > 0).then(|| {
        con[..n]
            .iter()
            .map(|x| x.dist)
            .fold(f64::INFINITY, f64::min)
    })
}

pub fn gate(n: usize) -> usize {
    let mut rng = Rng(0x7e57_5df0_1234_5678);
    let margin = 1.0;
    let mut fails = 0;
    let ball = SdfSphere { radius: 0.3 };
    let fball = Shape::Sdf(Arc::new(ball));
    let torus = SdfTorus {
        big: 0.4,
        small: 0.1,
    };
    let ftorus = Shape::Sdf(Arc::new(torus));
    let mut worst = [0.0f64; 4];
    let mut counts = [0usize; 4];
    let t0 = std::time::Instant::now();
    for _ in 0..n {
        let m = quat2mat(&axis_angle_quat(
            &rng.unit(),
            std::f64::consts::PI * rng.sym(),
        ));
        // sphere field vs sphere
        let r = 0.05 + 0.2 * rng.u();
        let c = forma_collide::math::scl(&rng.unit(), 0.3 + r + 0.4 * rng.sym());
        // the field centre may lie inside the ball: min over the ball of |x| − R
        let ex = (norm(&c) - r).max(0.0) - 0.3;
        if let Some(d) = deepest(&Shape::Sphere { radius: r }, &c, &m, &fball, margin) {
            worst[0] = worst[0].max((d - ex).abs());
            counts[0] += 1;
        }
        // sphere field vs box (centre of the field outside the box)
        let h = [
            0.05 + 0.2 * rng.u(),
            0.05 + 0.2 * rng.u(),
            0.05 + 0.2 * rng.u(),
        ];
        let c = forma_collide::math::scl(&rng.unit(), 0.3 + norm(&h) + 0.3 * rng.sym());
        let bx = Shape::Box { half: h };
        let local = forma_collide::math::mul_mtv(&m, &sub(&[0.0; 3], &c));
        let pd = point_distance(&bx, &local);
        if pd > 0.0 {
            let ex = pd - 0.3;
            if let Some(d) = deepest(&bx, &c, &m, &fball, margin) {
                worst[1] = worst[1].max((d - ex).abs());
                counts[1] += 1;
            }
        }
        // torus vs sphere
        let r = 0.02 + 0.08 * rng.u();
        let c = [0.7 * rng.sym(), 0.7 * rng.sym(), 0.3 * rng.sym()];
        let ex = torus.distance(&c) - r;
        if ex > -0.05 {
            if let Some(d) = deepest(&Shape::Sphere { radius: r }, &c, &m, &ftorus, margin) {
                worst[2] = worst[2].max((d - ex).abs());
                counts[2] += 1;
            }
        }
        // torus vs capsule (separated)
        let (r, hl) = (0.02 + 0.05 * rng.u(), 0.05 + 0.2 * rng.u());
        let c = [0.8 * rng.sym(), 0.8 * rng.sym(), 0.4 * rng.sym()];
        let a = col(&m, 2);
        let seg = |t: f64| add_scl(&c, &a, hl * (2.0 * t - 1.0));
        let f = |t: f64| torus.distance(&seg(t));
        let (mut bt, mut bv) = (0.0, f64::INFINITY);
        for k in 0..=4000 {
            let t = k as f64 / 4000.0;
            let v = f(t);
            if v < bv {
                bv = v;
                bt = t;
            }
        }
        let (mut lo, mut hi) = ((bt - 2.5e-4).max(0.0), (bt + 2.5e-4).min(1.0));
        for _ in 0..100 {
            let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
            if f(m1) < f(m2) {
                hi = m2;
            } else {
                lo = m1;
            }
        }
        let ex = f(0.5 * (lo + hi)).min(bv) - r;
        if ex > 1e-6 {
            if let Some(d) = deepest(
                &Shape::Capsule {
                    radius: r,
                    half_length: hl,
                },
                &c,
                &m,
                &ftorus,
                margin,
            ) {
                worst[3] = worst[3].max((d - ex).abs());
                counts[3] += 1;
            }
        }
    }
    let names = [
        "sphere field–sphere",
        "sphere field–box",
        "torus field–sphere",
        "torus field–capsule",
    ];
    for k in 0..4 {
        println!(
            "sdf {}: {} poses, max |deepest − closed form| {:.2e} m",
            names[k], counts[k], worst[k]
        );
        if worst[k] > 1e-9 {
            fails += 1;
        }
    }
    println!(
        "sdf: {:.1} us per query (mean over all four)",
        t0.elapsed().as_secs_f64() / (4 * n) as f64 * 1e6
    );
    usize::from(fails > 0)
}
