//! Convex decomposition gate (`forma_collide::decompose`) on the triangulated torus of the
//! triangle-mesh gate (R = 0.3, r = 0.1, 4,096 triangles), at three tolerances:
//!
//! * containment: 20,000 random points inside the mesh's solid (winding number) must lie in
//!   some hull (signed distance ≤ 1e-12 m);
//! * the certified bound must not be below an independent estimate: 50,000 random points in
//!   the hulls' union, their distance outside the solid (closest point + winding number).

use forma_collide::decompose::decompose;
use forma_collide::math::V3;
use forma_collide::shape::point_distance;
use forma_collide::Shape;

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
}

pub fn gate() -> usize {
    let m = crate::trimesh::torus(0.3, 0.1, 64, 32);
    let mut fails = 0;
    for (tol, maxd) in [(0.02, 12), (0.01, 12), (0.005, 12)] {
        let t0 = std::time::Instant::now();
        let d = decompose(&m, tol, 256, maxd).expect("decompose");
        let secs = t0.elapsed().as_secs_f64();
        let shapes: Vec<Shape> = d
            .hulls
            .iter()
            .map(|h| Shape::Convex(std::sync::Arc::clone(h)))
            .collect();
        let mut rng = Rng(0x00de_c0de_5eed_0001);
        let boxes: Vec<(V3, V3)> = d.hulls.iter().map(|h| h.aabb).collect();
        let in_union = |p: &V3| {
            shapes.iter().zip(&boxes).any(|(s, (c, e))| {
                (0..3).all(|k| (p[k] - c[k]).abs() <= e[k] + 1e-9) && point_distance(s, p) <= 1e-12
            })
        };
        let (mut inside, mut missed) = (0, 0);
        while inside < 20_000 {
            let p = [0.41 * rng.sym(), 0.41 * rng.sym(), 0.11 * rng.sym()];
            if m.winding_number(&p) > 0.5 {
                inside += 1;
                if !in_union(&p) {
                    missed += 1;
                }
            }
        }
        let (mut sampled, mut worst) = (0, 0.0f64);
        let mut tries = 0;
        while sampled < 50_000 && tries < 1_000_000 {
            tries += 1;
            let p = [0.42 * rng.sym(), 0.42 * rng.sym(), 0.12 * rng.sym()];
            if !in_union(&p) {
                continue;
            }
            sampled += 1;
            let dd = m.closest_point(&p).dist;
            if dd > worst && m.winding_number(&p) <= 0.5 {
                worst = dd;
            }
        }
        println!(
            "decompose torus tol {tol}: {} hulls (converged {}), certified bound {:.4} m, sampled excess {:.4} m over {sampled} points in the union, {missed} of {inside} solid points outside the union; {secs:.1} s",
            d.hulls.len(),
            d.converged,
            d.bound,
            worst
        );
        if missed > 0 || worst > d.bound || !d.converged {
            fails += 1;
        }
    }
    usize::from(fails > 0)
}
