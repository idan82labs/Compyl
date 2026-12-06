//! Gate for the non-convex triangle-mesh queries (`forma_collide::trimesh`) on a triangulated
//! torus (a closed, non-convex mesh), against independent computations:
//!
//! * point distance: tree search vs every triangle with the closed form (must be equal), and
//!   vs every triangle with the convex solver on the triangle (independent algorithm);
//! * inside/outside from the winding number vs the analytic torus (points ≥ 1 cm from it);
//! * sphere–mesh distance vs point distance minus radius (separated spheres);
//! * mesh–mesh distance: simultaneous tree descent vs every triangle pair.
//!
//! Costs are reported with the triangles the trees let us skip.

use forma_collide::convex::{query, ConvexOptions, Placed};
use forma_collide::math::{axis_angle_quat, norm, quat2mat, sub, IDENTITY, V3};
use forma_collide::shape::Poly;
use forma_collide::trimesh::{closest_on_triangle, TriMesh};
use forma_collide::Shape;
use std::time::Instant;

pub fn torus(big: f64, small: f64, nu: usize, nv: usize) -> TriMesh {
    let mut v = Vec::new();
    for i in 0..nu {
        let u = 2.0 * std::f64::consts::PI * i as f64 / nu as f64;
        for j in 0..nv {
            let w = 2.0 * std::f64::consts::PI * j as f64 / nv as f64;
            let r = big + small * w.cos();
            v.push([r * u.cos(), r * u.sin(), small * w.sin()]);
        }
    }
    let id = |i: usize, j: usize| ((i % nu) * nv + (j % nv)) as u32;
    let mut t = Vec::new();
    for i in 0..nu {
        for j in 0..nv {
            // outward orientation
            t.push([id(i, j), id(i + 1, j), id(i + 1, j + 1)]);
            t.push([id(i, j), id(i + 1, j + 1), id(i, j + 1)]);
        }
    }
    TriMesh::new(v, t).expect("torus")
}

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

pub fn gate(npts: usize) -> usize {
    let (big, small) = (0.3, 0.1);
    let m = torus(big, small, 64, 32);
    let ntri = m.tris.len();
    let opt = ConvexOptions::default();
    let mut rng = Rng(0x5eed_1234_abcd_ef01);
    let mut fails = 0;
    let pts: Vec<V3> = (0..npts)
        .map(|_| [0.6 * rng.sym(), 0.6 * rng.sym(), 0.25 * rng.sym()])
        .collect();

    // 1–2. point distance
    let (mut neq, mut worst_gjk, mut tested) = (0, 0.0f64, 0usize);
    let (mut t_tree, mut t_brute) = (0.0, 0.0);
    for p in &pts {
        let t0 = Instant::now();
        let r = m.closest_point(p);
        t_tree += t0.elapsed().as_secs_f64();
        tested += r.tested;
        let t0 = Instant::now();
        let mut b = f64::INFINITY;
        for i in 0..ntri {
            let [a, bb, c] = m.triangle(i);
            b = b.min(norm(&sub(p, &closest_on_triangle(p, &a, &bb, &c))));
        }
        t_brute += t0.elapsed().as_secs_f64();
        if b.to_bits() != r.dist.to_bits() {
            neq += 1;
        }
    }
    // independent: convex solver on each triangle (a subset of points: it is slow)
    for p in pts.iter().take(200) {
        let pt = Shape::Poly(Poly::new(&[*p]));
        let mut g = f64::INFINITY;
        for i in 0..ntri {
            let tri = Shape::Poly(Poly::new(&m.triangle(i)));
            let d = query(
                &Placed {
                    shape: &pt,
                    pos: [0.0; 3],
                    mat: IDENTITY,
                },
                &Placed {
                    shape: &tri,
                    pos: [0.0; 3],
                    mat: IDENTITY,
                },
                &opt,
            )
            .dist;
            g = g.min(d.max(0.0));
        }
        worst_gjk = worst_gjk.max((g - m.closest_point(p).dist).abs());
    }
    println!(
        "trimesh point distance: {npts} points, {ntri} triangles: tree vs all triangles bit-equal on {} (mismatches {neq}); \
         vs convex solver on every triangle (200 points) max |diff| {worst_gjk:.2e} m; tree {:.2} us/query testing {:.1} triangles, all triangles {:.2} us",
        npts - neq,
        t_tree / npts as f64 * 1e6,
        tested as f64 / npts as f64,
        t_brute / npts as f64 * 1e6
    );
    if neq > 0 || worst_gjk > 1e-12 {
        fails += 1;
    }

    // 3. inside/outside
    let mut checked = 0;
    let mut wrong = 0;
    for p in pts.iter().take(2000) {
        let rho = (p[0] * p[0] + p[1] * p[1]).sqrt();
        let sd = ((rho - big).powi(2) + p[2] * p[2]).sqrt() - small;
        if sd.abs() < 0.01 {
            continue;
        }
        checked += 1;
        if (m.winding_number(p) > 0.5) != (sd < 0.0) {
            wrong += 1;
        }
    }
    // pseudo-normal inside test vs the winding number, on every point (near the surface too)
    let mut disagree = 0;
    for p in &pts {
        if m.distance_inside(p).1 != (m.winding_number(p) > 0.5) {
            disagree += 1;
        }
    }
    println!(
        "trimesh inside/outside: {checked} points ≥ 1 cm from the torus, {wrong} misclassified by the winding number; pseudo-normal test disagrees with the winding number on {disagree} of {npts}"
    );
    if wrong > 0 || disagree > 0 {
        fails += 1;
    }

    // 4. sphere–mesh
    let mut worst_s: f64 = 0.0;
    let mut ns = 0;
    let (mut ts, mut tt) = (0.0, 0usize);
    for p in pts.iter().take(2000) {
        let r = 0.02 + 0.03 * rng.u();
        let pd = m.closest_point(p).dist;
        if pd <= r + 1e-6 {
            continue;
        }
        ns += 1;
        let t0 = Instant::now();
        let (d, _) = m
            .shape_distance(
                &[0.0; 3],
                &IDENTITY,
                &Shape::Sphere { radius: r },
                p,
                &IDENTITY,
                &opt,
            )
            .expect("distance");
        ts += t0.elapsed().as_secs_f64();
        tt += d.tested;
        worst_s = worst_s.max((d.dist - (pd - r)).abs());
    }
    println!(
        "trimesh sphere distance: {ns} separated spheres, max |tree convex − (point distance − r)| {worst_s:.2e} m; {:.1} us/query testing {:.1} triangles",
        ts / ns.max(1) as f64 * 1e6,
        tt as f64 / ns.max(1) as f64
    );
    if worst_s > 1e-12 {
        fails += 1;
    }

    // 5. mesh–mesh
    let m2 = torus(0.15, 0.04, 32, 16);
    let mut mm_bad = 0;
    let (mut t_mm, mut t_bf, mut mm_tested, mut nmm) = (0.0, 0.0, 0usize, 0);
    for _ in 0..30 {
        let ax = [rng.sym(), rng.sym(), rng.sym()];
        let an = norm(&ax);
        let rot = quat2mat(&axis_angle_quat(
            &[ax[0] / an, ax[1] / an, ax[2] / an],
            3.0 * rng.sym(),
        ));
        let pos = [0.5 * rng.sym(), 0.5 * rng.sym(), 0.3 * rng.sym()];
        let t0 = Instant::now();
        let d = m.mesh_distance(&[0.0; 3], &IDENTITY, &m2, &pos, &rot, &opt);
        t_mm += t0.elapsed().as_secs_f64();
        mm_tested += d.tested;
        nmm += 1;
        // brute force over every pair
        let t0 = Instant::now();
        let mut b = f64::INFINITY;
        for i in 0..m.tris.len() {
            let pa = Shape::Poly(Poly::new(&m.triangle(i)));
            for j in 0..m2.tris.len() {
                let pb = Shape::Poly(Poly::new(&m2.triangle(j)));
                let r = query(
                    &Placed {
                        shape: &pa,
                        pos: [0.0; 3],
                        mat: IDENTITY,
                    },
                    &Placed {
                        shape: &pb,
                        pos,
                        mat: rot,
                    },
                    &opt,
                );
                b = b.min(r.dist.max(0.0));
            }
        }
        t_bf += t0.elapsed().as_secs_f64();
        if (b - d.dist).abs() > 1e-12 {
            mm_bad += 1;
        }
    }
    println!(
        "trimesh mesh–mesh: {nmm} poses ({} × {} triangles), tree vs all pairs differ (> 1e-12 m) on {mm_bad}; tree {:.0} us testing {:.0} pairs, all pairs {:.0} us",
        m.tris.len(),
        m2.tris.len(),
        t_mm / nmm as f64 * 1e6,
        mm_tested as f64 / nmm as f64,
        t_bf / nmm as f64 * 1e6
    );
    if mm_bad > 0 {
        fails += 1;
    }
    usize::from(fails > 0)
}
