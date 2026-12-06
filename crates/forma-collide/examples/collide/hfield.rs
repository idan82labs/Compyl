//! Height-field gate (`forma_collide::hfield`), against closed forms and an independent
//! computation (no reference: the dynamics core's loader rejects `hfield` geoms).
//!
//! * planar fields (flat, and tilted: elevations linear in x and y, so the triangulated
//!   surface is exactly a plane): smooth shapes (sphere, capsule, ellipsoid) and boxes within
//!   5 cm of the surface or penetrating up to 1 % of their size, away from the field's edges.
//!   The deepest/closest contact distance must equal the plane collider's on the same plane;
//! * a random bumpy field: separated spheres — the closest prism distance must equal the exact
//!   point distance to the triangulated surface (a `TriMesh` of the top triangles) minus the
//!   radius.

use forma_collide::collider::{narrow_shapes, MAX_CONTACT_PAIR};
use forma_collide::hfield::GridHeightField;
use forma_collide::math::{axis_angle_quat, dot, mul_mtv, norm, quat2mat, IDENTITY, M3, V3};
use forma_collide::shape::support_local;
use forma_collide::trimesh::TriMesh;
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

fn rot(rng: &mut Rng) -> M3 {
    quat2mat(&axis_angle_quat(
        &rng.unit(),
        std::f64::consts::PI * rng.sym(),
    ))
}

pub fn gate(n: usize) -> usize {
    let mut rng = Rng(0x0000_ddb1_a5e5_eed5);
    let opts = CollideOptions::default();
    let margin = 0.05;
    let mut fails = 0;
    // planar fields
    let (nr, nc) = (21, 31);
    let size = [1.5, 1.0, 0.4, 0.2];
    let mut worst = [0.0f64; 2];
    let mut counts = [0usize; 3];
    let mut over = 0;
    let mut over_pen = 0;
    let mut worst_sep: f64 = 0.0;
    for i in 0..n {
        // e = e0 + gx * x + gy * y, kept in [0, 1]
        let tilted = i % 2 == 1;
        let (gx, gy) = if tilted {
            (0.15 * rng.sym(), 0.15 * rng.sym())
        } else {
            (0.0, 0.0)
        };
        let e0 = 0.5;
        let mut data = Vec::with_capacity(nr * nc);
        for r in 0..nr {
            for c in 0..nc {
                let x = -size[0] + 2.0 * size[0] * c as f64 / (nc - 1) as f64;
                let y = -size[1] + 2.0 * size[1] * r as f64 / (nr - 1) as f64;
                data.push(e0 + gx * x + gy * y);
            }
        }
        let hf = GridHeightField::new(size, nr, nc, data).expect("field");
        let hshape = Shape::HeightField(Arc::new(hf));
        // the plane: z = sz (e0 + gx x + gy y), normal (-sz gx, -sz gy, 1)/|.|
        let nrm = {
            let v = [-size[2] * gx, -size[2] * gy, 1.0];
            let l = norm(&v);
            [v[0] / l, v[1] / l, v[2] / l]
        };
        let p0 = [0.0, 0.0, size[2] * e0];
        // plane frame: z axis = nrm
        let mut pf = [0.0; 9];
        pf[0..3].copy_from_slice(&nrm);
        forma_collide::math::make_frame(&mut pf);
        // make_frame gives rows (normal, t1, t2); plane geom matrix columns (t1, t2, normal)
        let pmat = [
            pf[3], pf[6], pf[0], pf[4], pf[7], pf[1], pf[5], pf[8], pf[2],
        ];
        let kind = i % 4;
        let s = match kind {
            0 => Shape::Sphere {
                radius: 0.05 + 0.1 * rng.u(),
            },
            1 => Shape::Capsule {
                radius: 0.03 + 0.05 * rng.u(),
                half_length: 0.05 + 0.1 * rng.u(),
            },
            2 => Shape::Ellipsoid {
                radii: [
                    0.05 + 0.1 * rng.u(),
                    0.05 + 0.1 * rng.u(),
                    0.05 + 0.1 * rng.u(),
                ],
            },
            _ => Shape::Box {
                half: [
                    0.03 + 0.1 * rng.u(),
                    0.03 + 0.1 * rng.u(),
                    0.03 + 0.1 * rng.u(),
                ],
            },
        };
        let m = rot(&mut rng);
        // place the lowest point at a signed distance in [-1 % size, 5 cm] from the plane
        let (lp, _) = support_local(&s, &mul_mtv(&m, &[-nrm[0], -nrm[1], -nrm[2]]), usize::MAX);
        let lw = forma_collide::math::mul_mv(&m, &lp);
        let target = if rng.u() < 0.5 {
            -0.01 * s.rbound() * rng.u()
        } else {
            margin * rng.u()
        };
        let xy = [0.8 * rng.sym(), 0.5 * rng.sym()];
        let surf = [xy[0], xy[1], size[2] * (e0 + gx * xy[0] + gy * xy[1])];
        // centre = surf + target n - lw (lowest point at distance target above the surface point)
        let c = [
            surf[0] + target * nrm[0] - lw[0],
            surf[1] + target * nrm[1] - lw[1],
            surf[2] + target * nrm[2] - lw[2],
        ];
        let mut con = vec![PreContact::default(); MAX_CONTACT_PAIR];
        let k = narrow_shapes(
            &mut con, margin, &hshape, &[0.0; 3], &IDENTITY, &s, &c, &m, &opts,
        )
        .expect("hfield");
        let mut pc = vec![PreContact::default(); MAX_CONTACT_PAIR];
        let kp = narrow_shapes(
            &mut pc,
            margin,
            &Shape::Plane,
            &p0,
            &pmat,
            &s,
            &c,
            &m,
            &opts,
        )
        .expect("plane");
        let dh = con[..k]
            .iter()
            .map(|x| x.dist)
            .fold(f64::INFINITY, f64::min);
        let dp = pc[..kp]
            .iter()
            .map(|x| x.dist)
            .fold(f64::INFINITY, f64::min);
        let exact = dot(
            &nrm,
            &[
                c[0] + lw[0] - p0[0],
                c[1] + lw[1] - p0[1],
                c[2] + lw[2] - p0[2],
            ],
        );
        let _ = dp;
        let e = (dh - exact).abs();
        let w = usize::from(kind == 3);
        counts[w] += 1;
        if k == 0 {
            counts[2] += 1;
            over += 1;
            continue;
        }
        worst[w] = worst[w].max(e);
        if exact >= 0.0 {
            worst_sep = worst_sep.max(e);
        }
        if e > 1e-9 {
            over += 1;
            if exact < 0.0 {
                over_pen += 1;
            }
        }
    }
    println!(
        "hfield planar fields: {n} shapes ({} smooth, {} boxes) within 5 cm or ≤ 1 % deep: max |deepest − exact plane distance| smooth {:.2e} m, boxes {:.2e} m; {over} beyond 1e-9 m ({over_pen} penetrating, {} without contact); separated poses max {worst_sep:.2e} m",
        counts[0], counts[1], worst[0], worst[1], counts[2]
    );
    if over > 0 {
        fails += 1;
    }

    // random bumpy field vs the triangulated surface
    let (nr, nc) = (16, 16);
    let size = [1.0, 1.0, 0.3, 0.2];
    let data: Vec<f64> = (0..nr * nc).map(|_| rng.u()).collect();
    let hf = GridHeightField::new(size, nr, nc, data).expect("field");
    let (v, t) = hf.surface_triangles();
    let tm = TriMesh::new(v, t).expect("surface");
    let hfa = Arc::new(hf);
    let hshape = Shape::HeightField(Arc::<GridHeightField>::clone(&hfa));
    let (mut worst_b, mut nb, mut bad) = (0.0f64, 0, 0);
    let t0 = std::time::Instant::now();
    for _ in 0..n {
        let r = 0.03 + 0.1 * rng.u();
        let c = [0.6 * rng.sym(), 0.6 * rng.sym(), 0.4 * rng.u()];
        let pd = tm.closest_point(&c);
        let above = c[2] > hfa.height(c[0], c[1]);
        let exact = pd.dist - r;
        if !(above && exact > 1e-6 && exact < margin) {
            continue;
        }
        nb += 1;
        let mut con = vec![PreContact::default(); MAX_CONTACT_PAIR];
        let k = narrow_shapes(
            &mut con,
            margin,
            &hshape,
            &[0.0; 3],
            &IDENTITY,
            &Shape::Sphere { radius: r },
            &c,
            &IDENTITY,
            &opts,
        )
        .expect("hfield");
        let d = con[..k]
            .iter()
            .map(|x| x.dist)
            .fold(f64::INFINITY, f64::min);
        let e = (d - exact).abs();
        worst_b = worst_b.max(e);
        if e > 1e-12 {
            bad += 1;
        }
    }
    println!(
        "hfield random 16x16 field: {nb} separated spheres within the margin: max |closest prism − (surface distance − r)| {worst_b:.2e} m, {bad} beyond 1e-12 m; {:.1} us per query (all)",
        t0.elapsed().as_secs_f64() / n as f64 * 1e6
    );
    if bad > 0 {
        fails += 1;
    }
    usize::from(fails > 0)
}
