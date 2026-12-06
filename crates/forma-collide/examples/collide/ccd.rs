//! Continuous-collision gate: fast thin bullets through a 1 mm sheet at 300 m/s.
//!
//! The sheet is a box 1 m × 1 m × 1 mm at the origin. Each bullet (sphere, capsule, thin box
//! or convex mesh, 0.5–5 mm features) starts 0.15 m before the sheet plane along a random
//! direction up to 80° from the normal, at 300 m/s with a random spin up to 2,000 rad/s, and is
//! advanced over one 1 ms step (0.3 m travel, the sheet is crossed mid-step: discrete checks
//! at both ends of the step see no contact); aims span ±0.55 m, so some bullets pass beside
//! the sheet. Truth: the signed distance sampled every 2 µm of travel (rotation included)
//! over the window in which the bullet's bounding sphere overlaps the sheet's slab. A miss is a step where sampling finds penetration and time of
//! impact returns none (gate: 0). Also reported: time of impact later than the first sampled
//! penetration (must not happen: conservative advancement never overshoots), and hits whose
//! sampled minimum distance stays above 1e-6 m (grazing contacts between samples, informative).

use forma_collide::convex::{query, ConvexOptions, Placed};
use forma_collide::math::{add_scl, axis_angle_quat, mul_mm, norm, quat2mat, M3, V3};
use forma_collide::mesh::ConvexHull;
use forma_collide::query::{time_of_impact, Motion};
use forma_collide::Shape;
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

fn pose(p0: &V3, m0: &M3, m: &Motion, t: f64) -> (V3, M3) {
    let p = add_scl(p0, &m.lin, t);
    let w = norm(&m.ang);
    if w * t == 0.0 {
        return (p, *m0);
    }
    let q = axis_angle_quat(&[m.ang[0] / w, m.ang[1] / w, m.ang[2] / w], w * t);
    (p, mul_mm(&quat2mat(&q), m0))
}

pub fn gate(n: usize) -> usize {
    let sheet = Shape::Box {
        half: [0.5, 0.5, 0.0005],
    };
    let ident = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    let opt = ConvexOptions::default();
    let mut rng = Rng(0x2545_f491_4f6c_dd1d);
    let dt = 1e-3;
    let speed = 300.0;
    let (mut hits, mut misses, mut late, mut grazing, mut toi_only) = (0, 0, 0, 0, 0);
    let mut worst_gap: f64 = 0.0;
    let mut toi_time = 0.0;
    let names = ["sphere", "capsule", "thin box", "mesh"];
    let mut per = [[0usize; 2]; 4];
    let t0 = std::time::Instant::now();
    for i in 0..n {
        let kind = i % 4;
        let s = match kind {
            0 => Shape::Sphere {
                radius: 0.0005 + 0.0045 * rng.u(),
            },
            1 => Shape::Capsule {
                radius: 0.0005 + 0.002 * rng.u(),
                half_length: 0.001 + 0.004 * rng.u(),
            },
            2 => Shape::Box {
                half: [0.00025, 0.001 + 0.004 * rng.u(), 0.001 + 0.004 * rng.u()],
            },
            _ => {
                let pts: Vec<V3> = (0..12)
                    .map(|_| {
                        let d = rng.unit();
                        [0.003 * d[0], 0.003 * d[1], 0.0006 * d[2]]
                    })
                    .collect();
                Shape::Convex(Arc::new(ConvexHull::new(&pts).expect("hull")))
            }
        };
        // direction within 80° of -z, start 0.15 m before the plane along it
        let dir = loop {
            let d = rng.unit();
            if -d[2] > (80f64).to_radians().cos() {
                break d;
            }
        };
        let aim = [0.55 * rng.sym(), 0.55 * rng.sym(), 0.0];
        let p0 = add_scl(&aim, &dir, -0.15);
        let m0 = quat2mat(&axis_angle_quat(
            &rng.unit(),
            std::f64::consts::PI * rng.sym(),
        ));
        let w = rng.unit();
        let spin = 2000.0 * rng.u();
        let mo = Motion {
            lin: [speed * dir[0], speed * dir[1], speed * dir[2]],
            ang: [spin * w[0], spin * w[1], spin * w[2]],
        };
        // truth by dense sampling: 2 µm of travel per sample
        let samples = (speed * dt / 2e-6) as usize;
        let mut first: Option<f64> = None;
        let mut dmin = f64::INFINITY;
        let dist_at = |t: f64| {
            let (p, m) = pose(&p0, &m0, &mo, t);
            query(
                &Placed {
                    shape: &s,
                    pos: p,
                    mat: m,
                },
                &Placed {
                    shape: &sheet,
                    pos: [0.0; 3],
                    mat: ident,
                },
                &opt,
            )
            .dist
        };
        // only the window in which the bullet's bounding sphere overlaps the sheet's slab can
        // touch it; sample that window at the same spacing
        let tc = -p0[2] / mo.lin[2];
        let half_w = (s.rbound() + 0.0005) / mo.lin[2].abs();
        let (ta, tb) = ((tc - half_w).max(0.0), (tc + half_w).min(dt));
        let ks = ((tb - ta) / dt * samples as f64).ceil() as usize + 1;
        for k in 0..=ks {
            let t = ta + (tb - ta) * k as f64 / ks as f64;
            let d = dist_at(t);
            dmin = dmin.min(d);
            if d <= 0.0 && first.is_none() {
                first = Some(t);
            }
        }
        assert!(
            dist_at(0.0) > 0.0 && dist_at(dt) > 0.0,
            "the step ends must not touch"
        );
        let tt = std::time::Instant::now();
        let toi = time_of_impact(
            &s,
            &p0,
            &m0,
            &mo,
            &sheet,
            &[0.0; 3],
            &ident,
            &Motion::default(),
            dt,
            0.0,
            1e-9,
        );
        toi_time += tt.elapsed().as_secs_f64();
        match (first, toi) {
            (Some(tf), Some(ti)) => {
                hits += 1;
                per[kind][0] += 1;
                if ti > tf + 1e-12 {
                    late += 1;
                }
            }
            (Some(_), None) => {
                misses += 1;
                per[kind][1] += 1;
            }
            (None, Some(_)) => {
                toi_only += 1;
                if dmin > 1e-6 {
                    grazing += 1;
                    worst_gap = worst_gap.max(dmin);
                }
            }
            (None, None) => {}
        }
    }
    for (k, nm) in names.iter().enumerate() {
        println!(
            "ccd {nm}: {} crossings found, {} missed",
            per[k][0], per[k][1]
        );
    }
    println!(
        "ccd: {n} bullets at {speed} m/s through a 1 mm sheet, 1 ms step: {hits} crossings (dense sampling), \
         {misses} missed by time of impact, {late} impacts later than the first sampled penetration, \
         {toi_only} impacts with no sampled penetration ({grazing} with sampled minimum > 1e-6 m, worst {worst_gap:.2e} m); time of impact {:.1} us per bullet; {:.1} s",
        toi_time / n as f64 * 1e6,
        t0.elapsed().as_secs_f64()
    );
    usize::from(misses > 0 || late > 0)
}
