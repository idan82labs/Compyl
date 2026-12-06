//! Round 3: certified convex decomposition on non-convex solids of our own, built as voxel
//! unions (closed, outward triangle surfaces): U, T, cross, stair, a bracket (plate with two
//! square through-holes and a flange), and a thin-walled closed box (a shell around a void).
//! Each shape is tested axis-aligned and under a generic rotation. Checks: every sampled point
//! of the solid lies in some hull; every sampled point of every hull lies within the certified
//! bound of the solid (closest point on the surface, brute force).
//!
//!   cargo test --release --test decomp_shapes -- --nocapture

use forma_collide::decompose::decompose;
use forma_collide::trimesh::TriMesh;

type V3 = [f64; 3];

fn shape(name: &str) -> (Vec<Vec<Vec<bool>>>, f64) {
    // grid (nx, ny, nz) of occupancy, voxel size h
    let (n, h): ([usize; 3], f64) = match name {
        "hollow" => ([10, 10, 10], 0.1),
        "bracket" => ([12, 8, 3], 0.1),
        _ => ([6, 6, 2], 0.2),
    };
    let mut g = vec![vec![vec![false; n[2]]; n[1]]; n[0]];
    for i in 0..n[0] {
        for j in 0..n[1] {
            for k in 0..n[2] {
                g[i][j][k] = match name {
                    "U" => j < 2 || i < 2 || i >= 4,
                    "T" => j >= 4 || (2..4).contains(&i),
                    "cross" => (2..4).contains(&i) || (2..4).contains(&j),
                    "stair" => j <= i,
                    "bracket" => {
                        let plate = k == 0 && !((2..4).contains(&i) && (3..5).contains(&j)) && !((8..10).contains(&i) && (3..5).contains(&j));
                        let flange = i < 1;
                        plate || flange
                    }
                    "hollow" => i == 0 || j == 0 || k == 0 || i == n[0] - 1 || j == n[1] - 1 || k == n[2] - 1,
                    _ => unreachable!(),
                };
            }
        }
    }
    (g, h)
}

fn surface(g: &[Vec<Vec<bool>>], h: f64) -> (Vec<V3>, Vec<[u32; 3]>) {
    let n = [g.len(), g[0].len(), g[0][0].len()];
    let occ = |i: isize, j: isize, k: isize| {
        i >= 0 && j >= 0 && k >= 0 && (i as usize) < n[0] && (j as usize) < n[1] && (k as usize) < n[2] && g[i as usize][j as usize][k as usize]
    };
    let mut vid = std::collections::HashMap::new();
    let mut v: Vec<V3> = Vec::new();
    let mut t = Vec::new();
    let mut id = |p: [usize; 3], v: &mut Vec<V3>| -> u32 {
        *vid.entry(p).or_insert_with(|| {
            v.push([p[0] as f64 * h, p[1] as f64 * h, p[2] as f64 * h]);
            (v.len() - 1) as u32
        })
    };
    for i in 0..n[0] {
        for j in 0..n[1] {
            for k in 0..n[2] {
                if !g[i][j][k] {
                    continue;
                }
                for ax in 0..3 {
                    for s in [-1isize, 1] {
                        let mut q = [i as isize, j as isize, k as isize];
                        q[ax] += s;
                        if occ(q[0], q[1], q[2]) {
                            continue;
                        }
                        // the face at coordinate c along ax, corners in the other two axes
                        let (a, b) = ((ax + 1) % 3, (ax + 2) % 3);
                        let base = [i, j, k];
                        let c = if s > 0 { base[ax] + 1 } else { base[ax] };
                        let corner = |da: usize, db: usize| {
                            let mut p = [0usize; 3];
                            p[ax] = c;
                            p[a] = base[a] + da;
                            p[b] = base[b] + db;
                            p
                        };
                        let q00 = id(corner(0, 0), &mut v);
                        let q10 = id(corner(1, 0), &mut v);
                        let q11 = id(corner(1, 1), &mut v);
                        let q01 = id(corner(0, 1), &mut v);
                        // (a, b, ax) is right-handed: a × b = ax, so (00,10,11) faces +ax
                        if s > 0 {
                            t.push([q00, q10, q11]);
                            t.push([q00, q11, q01]);
                        } else {
                            t.push([q00, q11, q10]);
                            t.push([q00, q01, q11]);
                        }
                    }
                }
            }
        }
    }
    (v, t)
}

fn closest_on_tri(p: &V3, a: &V3, b: &V3, c: &V3) -> f64 {
    let sub = |x: &V3, y: &V3| [x[0] - y[0], x[1] - y[1], x[2] - y[2]];
    let dot = |x: &V3, y: &V3| x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
    let ab = sub(b, a);
    let ac = sub(c, a);
    let n = [ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2], ab[0] * ac[1] - ab[1] * ac[0]];
    let nn = dot(&n, &n).sqrt();
    let d = dot(&sub(p, a), &n) / nn;
    let q = [p[0] - d * n[0] / nn, p[1] - d * n[1] / nn, p[2] - d * n[2] / nn];
    let inside = |x: &V3, y: &V3| {
        let e = sub(y, x);
        let w = sub(&q, x);
        let cr = [e[1] * w[2] - e[2] * w[1], e[2] * w[0] - e[0] * w[2], e[0] * w[1] - e[1] * w[0]];
        dot(&cr, &n) >= 0.0
    };
    let mut best = if inside(a, b) && inside(b, c) && inside(c, a) { d.abs() } else { f64::INFINITY };
    for (x, y) in [(a, b), (b, c), (c, a)] {
        let e = sub(y, x);
        let tt = (dot(&sub(p, x), &e) / dot(&e, &e)).clamp(0.0, 1.0);
        let s = [x[0] + tt * e[0], x[1] + tt * e[1], x[2] + tt * e[2]];
        best = best.min(dot(&sub(p, &s), &sub(p, &s)).sqrt());
    }
    best
}

struct Rng(u64);
impl Rng {
    fn u(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
    }
}

fn run(name: &str, rotate: bool) -> Result<String, String> {
    let (g, h) = shape(name);
    let (v0, t) = surface(&g, h);
    let r: [f64; 9] = if rotate {
        // a fixed generic rotation (axis (1, 2, 3), 0.7 rad)
        let ax = [1.0f64, 2.0, 3.0];
        let l = (ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]).sqrt();
        let (x, y, z) = (ax[0] / l, ax[1] / l, ax[2] / l);
        let (s, c) = 0.7f64.sin_cos();
        let cc = 1.0 - c;
        [c + x * x * cc, x * y * cc - z * s, x * z * cc + y * s, y * x * cc + z * s, c + y * y * cc, y * z * cc - x * s, z * x * cc - y * s, z * y * cc + x * s, c + z * z * cc]
    } else {
        [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    };
    let fwd = |p: &V3| [r[0] * p[0] + r[1] * p[1] + r[2] * p[2], r[3] * p[0] + r[4] * p[1] + r[5] * p[2], r[6] * p[0] + r[7] * p[1] + r[8] * p[2]];
    let back = |p: &V3| [r[0] * p[0] + r[3] * p[1] + r[6] * p[2], r[1] * p[0] + r[4] * p[1] + r[7] * p[2], r[2] * p[0] + r[5] * p[1] + r[8] * p[2]];
    let v: Vec<V3> = v0.iter().map(fwd).collect();
    let n = [g.len(), g[0].len(), g[0][0].len()];
    let inside = |p: &V3| {
        let q = back(p);
        let (i, j, k) = ((q[0] / h).floor(), (q[1] / h).floor(), (q[2] / h).floor());
        i >= 0.0 && j >= 0.0 && k >= 0.0 && (i as usize) < n[0] && (j as usize) < n[1] && (k as usize) < n[2] && g[i as usize][j as usize][k as usize]
    };
    let mesh = TriMesh::new(v.clone(), t.clone()).map_err(|e| format!("mesh: {e:?}"))?;
    let t0 = std::time::Instant::now();
    let dec = decompose(&mesh, 1e-3, 256, 12).map_err(|e| format!("{e:?}"))?;
    let secs = t0.elapsed().as_secs_f64();
    let in_hull = |hh: &forma_collide::mesh::ConvexHull, p: &V3| {
        hh.tri_normals.iter().zip(&hh.tri_offsets).all(|(nn, o)| nn[0] * p[0] + nn[1] * p[1] + nn[2] * p[2] - o <= 1e-12)
    };
    let mut rng = Rng(11);
    let mut uncovered = 0;
    let mut deepest_gap = 0.0f64;
    let mut sign_mismatch = 0;
    for _ in 0..30_000 {
        let q = [rng.u() * n[0] as f64 * h, rng.u() * n[1] as f64 * h, rng.u() * n[2] as f64 * h];
        let p = fwd(&q);
        // the crate's own inside test must agree with ours (checks the mesh we built)
        if (mesh.signed_distance(&p) < 0.0) != inside(&p) {
            sign_mismatch += 1;
        }
        if inside(&p) && !dec.hulls.iter().any(|hh| in_hull(hh, &p)) {
            uncovered += 1;
            let d = t.iter().map(|tr| closest_on_tri(&p, &v[tr[0] as usize], &v[tr[1] as usize], &v[tr[2] as usize])).fold(f64::INFINITY, f64::min);
            deepest_gap = deepest_gap.max(d);
        }
    }
    let mut excess = 0.0f64;
    let dist_out = |p: &V3| {
        if inside(p) {
            0.0
        } else {
            t.iter().map(|tr| closest_on_tri(p, &v[tr[0] as usize], &v[tr[1] as usize], &v[tr[2] as usize])).fold(f64::INFINITY, f64::min)
        }
    };
    for hh in &dec.hulls {
        for p in &hh.verts {
            excess = excess.max(dist_out(p));
        }
        for tr in &hh.tris {
            let (a, b, c) = (hh.verts[tr[0] as usize], hh.verts[tr[1] as usize], hh.verts[tr[2] as usize]);
            for _ in 0..8 {
                let (mut u, mut w) = (rng.u(), rng.u());
                if u + w > 1.0 {
                    u = 1.0 - u;
                    w = 1.0 - w;
                }
                let p = [a[0] + u * (b[0] - a[0]) + w * (c[0] - a[0]), a[1] + u * (b[1] - a[1]) + w * (c[1] - a[1]), a[2] + u * (b[2] - a[2]) + w * (c[2] - a[2])];
                excess = excess.max(dist_out(&p));
            }
        }
    }
    let ok = uncovered == 0 && excess <= dec.bound + 1e-12;
    let s = format!(
        "{name:<8} {:<8} {} tris: {:>3} hulls, bound {:.2e}, converged {}, measured excess {:.2e}, uncovered {uncovered} (deepest {deepest_gap:.2e} m inside), inside-test mismatches {sign_mismatch}, {:.1} s  {}",
        if rotate { "rotated" } else { "aligned" },
        t.len(),
        dec.hulls.len(),
        dec.bound,
        dec.converged,
        excess,
        secs,
        if ok { "OK" } else { "CERTIFICATE WRONG" }
    );
    if ok { Ok(s) } else { Err(s) }
}

#[test]
fn decomposition_own_shapes() {
    let mut fails = Vec::new();
    for name in ["U", "T", "cross", "stair", "bracket", "hollow"] {
        for rot in [false, true] {
            match run(name, rot) {
                Ok(s) => println!("{s}"),
                Err(s) => {
                    println!("{s}");
                    fails.push(format!("{name} rot={rot}: {s}"));
                }
            }
        }
    }
    assert!(fails.is_empty(), "{fails:#?}");
}
