//! Re-verification of the slice-2 additions with independent referees (written here, sharing
//! no code with forma-collide): batched collision across thread counts, SDF contacts, triangle
//! mesh distance and inside test, certified convex decomposition.
//!
//!   cd bench/world/collide/verify && cargo test --release --test slice2 -- --nocapture

use std::sync::Arc;

use forma_collide::batch::Batch;
use forma_collide::collider::{narrow_shapes, MAX_CONTACT_PAIR};
use forma_collide::decompose::decompose;
use forma_collide::sdf::{SdfSphere, SdfTorus};
use forma_collide::trimesh::TriMesh;
use forma_collide::{CollideOptions, Collider, PreContact, Shape};

type V3 = [f64; 3];
const I: [f64; 9] = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

struct Rng(u64);
impl Rng {
    fn u(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
    fn r(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.u()
    }
    fn rot(&mut self) -> [f64; 9] {
        let mut q = [0.0; 4];
        for x in &mut q {
            *x = self.r(-1.0, 1.0);
        }
        let l = q.iter().map(|x| x * x).sum::<f64>().sqrt();
        let (w, x, y, z) = (q[0] / l, q[1] / l, q[2] / l, q[3] / l);
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - w * z),
            2.0 * (x * z + w * y),
            2.0 * (x * y + w * z),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x),
            2.0 * (x * z - w * y),
            2.0 * (y * z + w * x),
            1.0 - 2.0 * (x * x + y * y),
        ]
    }
}

fn sub(a: &V3, b: &V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: &V3, b: &V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn norm(a: &V3) -> f64 {
    dot(a, a).sqrt()
}

// ------------------------------------------------------------------ batch
#[test]
fn batch_bit_identical_across_thread_counts() {
    let mut xml = String::from("<mujoco><worldbody><geom type=\"plane\" size=\"0 0 1\"/>");
    let types = ["sphere", "capsule", "box", "cylinder", "ellipsoid"];
    for i in 0..40 {
        xml += &format!(
            "<body><freejoint/><geom type=\"{}\" size=\"0.06 0.05 0.04\"/></body>",
            types[i % 5]
        );
    }
    xml += "</worldbody></mujoco>";
    let m = forma_dyn::mjcf::load_str(&xml).expect("model");
    let c = Collider::new(&m, CollideOptions::default()).expect("collider");
    let ng = c.geoms.len();
    let nenv = 37;
    let mut rng = Rng(5);
    let mut xpos = Vec::new();
    let mut xmat = Vec::new();
    for _ in 0..nenv {
        xpos.push([0.0; 3]);
        xmat.push(I);
        for _ in 1..ng {
            xpos.push([rng.r(-0.3, 0.3), rng.r(-0.3, 0.3), rng.r(-0.02, 0.3)]);
            xmat.push(rng.rot());
        }
    }
    let mut reference: Option<String> = None;
    for threads in [1, 2, 3, 4, 7, 16] {
        let mut b = Batch::new(&c, threads);
        let mut out = vec![Vec::new(); nenv];
        // two passes: the second runs on warmed workers
        b.collide(&xpos, &xmat, &mut out).expect("batch");
        b.collide(&xpos, &xmat, &mut out).expect("batch");
        let mut s = String::new();
        let mut n = 0;
        for o in &out {
            for k in o {
                n += 1;
                s += &format!("{:?} {:x?} {:x?} {:x}|", k.geom, k.pos.map(f64::to_bits), k.frame.map(f64::to_bits), k.dist.to_bits());
            }
        }
        assert!(n > 100, "too few contacts ({n}) for a meaningful check");
        match &reference {
            None => reference = Some(s),
            Some(r) => assert_eq!(r, &s, "threads = {threads} differs from 1"),
        }
    }
}

// ------------------------------------------------------------------ SDF
fn sdf_deepest(s: &Shape, pos: V3, mat: [f64; 9], field: Shape) -> Option<f64> {
    let mut con = [PreContact::default(); MAX_CONTACT_PAIR];
    let n = narrow_shapes(&mut con, 10.0, s, &pos, &mat, &field, &[0.0; 3], &I, &CollideOptions::default())
        .expect("sdf");
    con[..n].iter().map(|c| c.dist).reduce(f64::min)
}

#[test]
fn sdf_contacts_against_closed_forms() {
    let mut rng = Rng(9);
    let (mut worst_s, mut worst_t, mut worst_b) = (0.0f64, 0.0f64, 0.0f64);
    let mut missing = 0;
    for _ in 0..300 {
        // sphere vs SDF sphere: exact |c| − R − r
        let rr = rng.r(0.05, 0.5);
        let big = rng.r(0.5, 2.0);
        let c = [rng.r(-3.0, 3.0), rng.r(-3.0, 3.0), rng.r(-3.0, 3.0)];
        let exact = norm(&c) - big - rr;
        if exact > -rr {
            match sdf_deepest(&Shape::Sphere { radius: rr }, c, I, Shape::Sdf(Arc::new(SdfSphere { radius: big }))) {
                Some(d) => worst_s = worst_s.max((d - exact).abs()),
                None => missing += 1,
            }
        }
        // sphere vs torus: min of a distance function over a ball = φ(c) − r (outside)
        let (rb, rs) = (rng.r(0.8, 1.5), rng.r(0.1, 0.4));
        let tor = SdfTorus { big: rb, small: rs };
        let rho = (c[0] * c[0] + c[1] * c[1]).sqrt();
        let c2 = [c[0] * 0.5, c[1] * 0.5, c[2] * 0.2];
        let rho2 = (c2[0] * c2[0] + c2[1] * c2[1]).sqrt();
        let phi = ((rho2 - rb).powi(2) + c2[2] * c2[2]).sqrt() - rs;
        let _ = rho;
        if phi - rr > -0.5 * rs {
            let ex = phi - rr;
            match sdf_deepest(&Shape::Sphere { radius: rr }, c2, I, Shape::Sdf(Arc::new(tor))) {
                Some(d) => worst_t = worst_t.max((d - ex).abs()),
                None => missing += 1,
            }
        }
        // box vs SDF sphere, origin outside the box: min over the box of |x| − R
        let h = [rng.r(0.1, 0.6), rng.r(0.1, 0.6), rng.r(0.1, 0.6)];
        let m = rng.rot();
        // origin in box frame
        let q = [
            -(m[0] * c[0] + m[3] * c[1] + m[6] * c[2]),
            -(m[1] * c[0] + m[4] * c[1] + m[7] * c[2]),
            -(m[2] * c[0] + m[5] * c[1] + m[8] * c[2]),
        ];
        let out: f64 = (0..3).map(|k| (q[k].abs() - h[k]).max(0.0).powi(2)).sum::<f64>().sqrt();
        if out > 0.0 {
            let ex = out - big;
            if ex > -0.5 * h[0].min(h[1]).min(h[2]) {
                match sdf_deepest(&Shape::Box { half: h }, c, m, Shape::Sdf(Arc::new(SdfSphere { radius: big }))) {
                    Some(d) => worst_b = worst_b.max((d - ex).abs()),
                    None => missing += 1,
                }
            }
        }
    }
    println!("SDF worst |ours − exact|: sphere–sphere {worst_s:.2e}, sphere–torus {worst_t:.2e}, box–sphere {worst_b:.2e}; missing contacts {missing}");
    assert!(missing == 0 && worst_s < 1e-9 && worst_t < 1e-9 && worst_b < 1e-6);
}

// ------------------------------------------------------------------ triangle meshes
/// An L-shaped prism (non-convex), outward triangles.
fn l_prism() -> (Vec<V3>, Vec<[u32; 3]>) {
    let p2 = [[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [1.0, 1.0], [1.0, 2.0], [0.0, 2.0]];
    let mut v: Vec<V3> = Vec::new();
    for z in [0.0, 0.5] {
        for p in &p2 {
            v.push([p[0], p[1], z]);
        }
    }
    // bottom (z = 0, normal −z) and top, as two convex pieces: [0,1,2,3] and [0,3,4,5]
    let mut t: Vec<[u32; 3]> = vec![[0, 2, 1], [0, 3, 2], [0, 4, 3], [0, 5, 4]];
    t.extend([[6, 7, 8], [6, 8, 9], [6, 9, 10], [6, 10, 11]]);
    for i in 0..6u32 {
        let j = (i + 1) % 6;
        t.push([i, j, j + 6]);
        t.push([i, j + 6, i + 6]);
    }
    (v, t)
}

fn closest_on_tri(p: &V3, a: &V3, b: &V3, c: &V3) -> f64 {
    // brute force: dense barycentric sampling refined by the three edges and the plane
    let ab = sub(b, a);
    let ac = sub(c, a);
    let n = [ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]];
    let nn = norm(&n);
    let mut best = f64::INFINITY;
    // projection inside the triangle?
    let d = dot(&sub(p, a), &n) / nn;
    let q = [p[0] - d * n[0] / nn, p[1] - d * n[1] / nn, p[2] - d * n[2] / nn];
    let inside = |x: &V3, y: &V3, z: &V3| {
        let e = sub(y, x);
        let w = sub(&q, x);
        let cr = [e[1] * w[2] - e[2] * w[1], e[2] * w[0] - e[0] * w[2], e[0] * w[1] - e[1] * w[0]];
        dot(&cr, &n) >= 0.0
    };
    if inside(a, b, c) && inside(b, c, a) && inside(c, a, b) {
        best = d.abs();
    }
    for (x, y) in [(a, b), (b, c), (c, a)] {
        let e = sub(y, x);
        let t = (dot(&sub(p, x), &e) / dot(&e, &e)).clamp(0.0, 1.0);
        let s = [x[0] + t * e[0], x[1] + t * e[1], x[2] + t * e[2]];
        best = best.min(norm(&sub(p, &s)));
    }
    best
}

fn inside_l(p: &V3) -> bool {
    p[2] > 0.0
        && p[2] < 0.5
        && p[0] > 0.0
        && p[1] > 0.0
        && ((p[0] < 2.0 && p[1] < 1.0) || (p[0] < 1.0 && p[1] < 2.0))
}

#[test]
fn trimesh_signed_distance_l_prism() {
    let (v, t) = l_prism();
    let mesh = TriMesh::new(v.clone(), t.clone()).expect("mesh");
    let mut rng = Rng(3);
    let mut worst = 0.0f64;
    let mut sign_err = 0;
    for _ in 0..20_000 {
        let p = [rng.r(-0.5, 2.5), rng.r(-0.5, 2.5), rng.r(-0.5, 1.0)];
        let d = t
            .iter()
            .map(|tr| closest_on_tri(&p, &v[tr[0] as usize], &v[tr[1] as usize], &v[tr[2] as usize]))
            .fold(f64::INFINITY, f64::min);
        let exact = if inside_l(&p) { -d } else { d };
        let ours = mesh.signed_distance(&p);
        if ours.signum() != exact.signum() && exact.abs() > 1e-12 {
            sign_err += 1;
        }
        worst = worst.max((ours - exact).abs());
    }
    println!("trimesh L-prism signed distance: worst {worst:.2e}, sign errors {sign_err}");
    assert!(worst < 1e-12 && sign_err == 0);
}

#[test]
fn decomposition_certificate_l_prism() {
    let (v0, t) = l_prism();
    // ROT=1: the same prism under a generic rotation (no axis-aligned faces)
    let rot = std::env::var("ROT").is_ok();
    let r = if rot { Rng(77).rot() } else { I };
    let v: Vec<V3> = v0
        .iter()
        .map(|p| [
            r[0] * p[0] + r[1] * p[1] + r[2] * p[2],
            r[3] * p[0] + r[4] * p[1] + r[5] * p[2],
            r[6] * p[0] + r[7] * p[1] + r[8] * p[2],
        ])
        .collect();
    let back = |p: &V3| -> V3 {
        [
            r[0] * p[0] + r[3] * p[1] + r[6] * p[2],
            r[1] * p[0] + r[4] * p[1] + r[7] * p[2],
            r[2] * p[0] + r[5] * p[1] + r[8] * p[2],
        ]
    };
    let fwd = |p: &V3| -> V3 {
        [
            r[0] * p[0] + r[1] * p[1] + r[2] * p[2],
            r[3] * p[0] + r[4] * p[1] + r[5] * p[2],
            r[6] * p[0] + r[7] * p[1] + r[8] * p[2],
        ]
    };
    let inside_l = |p: &V3| inside_l(&back(p));
    let mesh = TriMesh::new(v.clone(), t.clone()).expect("mesh");
    // DECOMP="tol,pieces,depth" (default 1e-3,64,8)
    let cfg = std::env::var("DECOMP").unwrap_or_else(|_| "1e-3,64,8".into());
    let f: Vec<f64> = cfg.split(',').map(|x| x.parse().expect("num")).collect();
    let dec = decompose(&mesh, f[0], f[1] as usize, f[2] as usize).expect("decompose");
    let mut rng = Rng(4);
    // every inside point is in some hull
    let in_hull = |h: &forma_collide::mesh::ConvexHull, p: &V3| {
        h.tri_normals.iter().zip(&h.tri_offsets).all(|(n, o)| dot(n, p) - o <= 1e-12)
    };
    let mut uncovered = 0;
    for _ in 0..50_000 {
        let p = fwd(&[rng.r(0.0, 2.0), rng.r(0.0, 2.0), rng.r(0.0, 0.5)]);
        if inside_l(&p) && !dec.hulls.iter().any(|h| in_hull(h, &p)) {
            uncovered += 1;
        }
    }
    // every hull vertex and sampled hull surface point lies within `bound` of the solid
    let mut excess = 0.0f64;
    let dist_out = |p: &V3| {
        if inside_l(p) {
            0.0
        } else {
            t.iter()
                .map(|tr| closest_on_tri(p, &v[tr[0] as usize], &v[tr[1] as usize], &v[tr[2] as usize]))
                .fold(f64::INFINITY, f64::min)
        }
    };
    for h in &dec.hulls {
        for p in &h.verts {
            excess = excess.max(dist_out(p));
        }
        for tr in &h.tris {
            let (a, b, c) = (h.verts[tr[0] as usize], h.verts[tr[1] as usize], h.verts[tr[2] as usize]);
            for _ in 0..20 {
                let (mut u, mut w) = (rng.u(), rng.u());
                if u + w > 1.0 {
                    u = 1.0 - u;
                    w = 1.0 - w;
                }
                let p = [
                    a[0] + u * (b[0] - a[0]) + w * (c[0] - a[0]),
                    a[1] + u * (b[1] - a[1]) + w * (c[1] - a[1]),
                    a[2] + u * (b[2] - a[2]) + w * (c[2] - a[2]),
                ];
                excess = excess.max(dist_out(&p));
            }
        }
    }
    println!(
        "decomposition: {} hulls, certified bound {:.2e}, converged {}, measured excess {excess:.2e}, uncovered inside samples {uncovered}",
        dec.hulls.len(),
        dec.bound,
        dec.converged
    );
    assert!(uncovered == 0 && excess <= dec.bound + 1e-12);
}
