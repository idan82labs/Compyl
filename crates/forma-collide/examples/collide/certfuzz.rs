//! Adversarial certificate fuzz with closed-form truths: the convex query's interval
//! `dist ± err` must contain the exact signed distance in non-generic poses — aligned, concentric,
//! deep, exactly touching, and 1e4 m from the origin — where GJK's simplex passes through the
//! origin and EPA's start is degenerate. Truths (computed in f64; their own rounding is
//! allowed as `16 eps (|position| + size)`):
//!
//! * sphere in/near a box, cylinder or capsule, axis-aligned, centre offset along axes or
//!   diagonals: signed distance of the centre (closed form per shape) minus the radius;
//! * aligned boxes (rotations by multiples of 90°): the 15-axis separation, which for aligned
//!   boxes is `max_k (|Δ_k| − h1_k − h2_k)` when penetrating or touching;
//! * capsule parallel to a box axis inside the box: `max(segment-endpoint depths…)` per axis.

use forma_collide::convex::{query, ConvexOptions, Placed};
use forma_collide::math::{norm, M3, V3};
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
    fn pick(&mut self, n: usize) -> usize {
        ((self.u() * n as f64) as usize).min(n - 1)
    }
}

/// One of the 24 proper axis-aligned rotations.
fn aligned_rot(rng: &mut Rng) -> M3 {
    let perms = [
        [0, 1, 2],
        [1, 2, 0],
        [2, 0, 1],
        [1, 0, 2],
        [0, 2, 1],
        [2, 1, 0],
    ];
    let p = perms[rng.pick(6)];
    let mut m = [0.0; 9];
    for i in 0..3 {
        m[3 * i + p[i]] = if rng.u() < 0.5 { -1.0 } else { 1.0 };
    }
    let det = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6])
        + m[2] * (m[3] * m[7] - m[4] * m[6]);
    if det < 0.0 {
        for k in 0..3 {
            m[3 * k] = -m[3 * k];
        }
    }
    m
}

fn mtv(m: &M3, v: &V3) -> V3 {
    [
        m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
        m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
        m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
    ]
}

/// A structured offset: zero, along one axis, along a diagonal, or random; scaled by `s`.
fn offset(rng: &mut Rng, s: f64) -> V3 {
    match rng.pick(4) {
        0 => [0.0; 3],
        1 => {
            let mut o = [0.0; 3];
            o[rng.pick(3)] = s * rng.sym();
            o
        }
        2 => {
            let t = s * rng.sym();
            [
                t,
                t * if rng.u() < 0.5 { 1.0 } else { -1.0 },
                if rng.u() < 0.5 { t } else { 0.0 },
            ]
        }
        _ => [s * rng.sym(), s * rng.sym(), s * rng.sym()],
    }
}

fn box_sd(h: &V3, q: &V3) -> f64 {
    let d = [q[0].abs() - h[0], q[1].abs() - h[1], q[2].abs() - h[2]];
    let out = norm(&[d[0].max(0.0), d[1].max(0.0), d[2].max(0.0)]);
    out + d[0].max(d[1]).max(d[2]).min(0.0)
}

pub fn run(n: usize, seed: u64) -> usize {
    let mut rng = Rng(seed | 1);
    let names = [
        "sphere-box",
        "sphere-cylinder",
        "sphere-capsule",
        "box-box aligned",
        "capsule-box parallel",
    ];
    let mut stats = [(0usize, 0usize, 0.0f64, 0.0f64); 5];
    let mut wide = [(0usize, 0.0f64); 5];
    let opt = ConvexOptions::default();
    for _ in 0..n {
        let fam = rng.pick(5);
        let size = [1e-3, 1.0, 1e3][rng.pick(3)];
        let far = if rng.u() < 0.3 { 1e4 * size } else { 0.0 };
        let base = [far * rng.sym(), far * rng.sym(), far * rng.sym()];
        let m2 = aligned_rot(&mut rng);
        let h: V3 = [
            size * (0.2 + rng.u()),
            size * (0.2 + rng.u()),
            size * (0.2 + rng.u()),
        ];
        let (s1, p1, m1, s2, exact) = match fam {
            0 => {
                let r = size * (0.05 + 0.5 * rng.u());
                let q = offset(&mut rng, 1.5 * size);
                (
                    Shape::Sphere { radius: r },
                    q,
                    forma_collide::math::IDENTITY,
                    Shape::Box { half: h },
                    box_sd(&h, &mtv(&m2, &q)) - r,
                )
            }
            1 => {
                let r = size * (0.05 + 0.5 * rng.u());
                let (rc, hc) = (h[0], h[1]);
                let q = offset(&mut rng, 1.5 * size);
                let l = mtv(&m2, &q);
                let rho = (l[0] * l[0] + l[1] * l[1]).sqrt();
                let (dr, dz) = (rho - rc, l[2].abs() - hc);
                let sd = if dr <= 0.0 && dz <= 0.0 {
                    dr.max(dz)
                } else {
                    norm(&[dr.max(0.0), dz.max(0.0), 0.0])
                };
                (
                    Shape::Sphere { radius: r },
                    q,
                    forma_collide::math::IDENTITY,
                    Shape::Cylinder {
                        radius: rc,
                        half_length: hc,
                    },
                    sd - r,
                )
            }
            2 => {
                let r = size * (0.05 + 0.5 * rng.u());
                let (rc, hc) = (h[0], h[1]);
                let q = offset(&mut rng, 1.5 * size);
                let l = mtv(&m2, &q);
                let z = l[2].clamp(-hc, hc);
                let sd = norm(&[l[0], l[1], l[2] - z]) - rc;
                (
                    Shape::Sphere { radius: r },
                    q,
                    forma_collide::math::IDENTITY,
                    Shape::Capsule {
                        radius: rc,
                        half_length: hc,
                    },
                    sd - r,
                )
            }
            3 => {
                let h1: V3 = [
                    size * (0.2 + rng.u()),
                    size * (0.2 + rng.u()),
                    size * (0.2 + rng.u()),
                ];
                let m1 = aligned_rot(&mut rng);
                // both aligned: half-extents of box 1 along world axes
                let e1 = [
                    m1[0].abs() * h1[0] + m1[1].abs() * h1[1] + m1[2].abs() * h1[2],
                    m1[3].abs() * h1[0] + m1[4].abs() * h1[1] + m1[5].abs() * h1[2],
                    m1[6].abs() * h1[0] + m1[7].abs() * h1[1] + m1[8].abs() * h1[2],
                ];
                let e2 = [
                    m2[0].abs() * h[0] + m2[1].abs() * h[1] + m2[2].abs() * h[2],
                    m2[3].abs() * h[0] + m2[4].abs() * h[1] + m2[5].abs() * h[2],
                    m2[6].abs() * h[0] + m2[7].abs() * h[1] + m2[8].abs() * h[2],
                ];
                // overlapping or touching only (the 15-axis value is then the signed distance)
                let q = offset(
                    &mut rng,
                    0.999 * (e1[0] + e2[0]).min(e1[1] + e2[1]).min(e1[2] + e2[2]),
                );
                let sd = (0..3)
                    .map(|k| q[k].abs() - e1[k] - e2[k])
                    .fold(f64::NEG_INFINITY, f64::max);
                (Shape::Box { half: h1 }, q, m1, Shape::Box { half: h }, sd)
            }
            _ => {
                // capsule along box axis k, segment inside the box
                let k = rng.pick(3);
                let r = size * (0.02 + 0.2 * rng.u());
                let hl = h[k] * 0.5 * rng.u();
                let mut q = [0.0; 3];
                for j in 0..3 {
                    let room = if j == k { h[j] - hl } else { h[j] };
                    q[j] = 0.9 * room * rng.sym() * if rng.u() < 0.3 { 0.0 } else { 1.0 };
                }
                // capsule frame: z along box axis k (box axis-aligned here)
                let mut m1 = [0.0; 9];
                let (a, b) = ((k + 1) % 3, (k + 2) % 3);
                m1[3 * a] = 1.0;
                m1[3 * b + 1] = 1.0;
                m1[3 * k + 2] = 1.0;
                let det = m1[0] * (m1[4] * m1[8] - m1[5] * m1[7])
                    - m1[1] * (m1[3] * m1[8] - m1[5] * m1[6])
                    + m1[2] * (m1[3] * m1[7] - m1[4] * m1[6]);
                if det < 0.0 {
                    m1[3 * a] = -1.0;
                }
                // penetration depth of the segment: escape along an axis needs the whole segment out
                let mut depth = f64::INFINITY;
                for j in 0..3 {
                    let ext = if j == k { hl } else { 0.0 };
                    depth = depth.min(h[j] - q[j].abs() + ext);
                }
                let ident = forma_collide::math::IDENTITY;
                let _ = m2;
                let ex = -(depth + r);
                let s1 = Shape::Capsule {
                    radius: r,
                    half_length: hl,
                };
                let r_ = query(
                    &Placed {
                        shape: &s1,
                        pos: [q[0] + base[0], q[1] + base[1], q[2] + base[2]],
                        mat: m1,
                    },
                    &Placed {
                        shape: &Shape::Box { half: h },
                        pos: base,
                        mat: ident,
                    },
                    &opt,
                );
                let slack = 16.0 * f64::EPSILON * (norm(&base) + 4.0 * size);
                let st = &mut stats[4];
                st.0 += 1;
                let off = (r_.dist - ex).abs() - r_.err;
                st.2 = st.2.max(off);
                st.3 = st.3.max(r_.err);
                if r_.err > 1e-6 * size {
                    wide[4].0 += 1;
                    wide[4].1 = wide[4].1.max((r_.dist - ex).abs() / size);
                }
                if off > slack {
                    st.1 += 1;
                }
                continue;
            }
        };
        let p1w = [p1[0] + base[0], p1[1] + base[1], p1[2] + base[2]];
        let r = query(
            &Placed {
                shape: &s1,
                pos: p1w,
                mat: m1,
            },
            &Placed {
                shape: &s2,
                pos: base,
                mat: m2,
            },
            &opt,
        );
        let slack = 16.0 * f64::EPSILON * (norm(&base) + 4.0 * size);
        let st = &mut stats[fam];
        st.0 += 1;
        let off = (r.dist - exact).abs() - r.err;
        st.2 = st.2.max(off);
        st.3 = st.3.max(r.err);
        if r.err > 1e-6 * size {
            wide[fam].0 += 1;
            wide[fam].1 = wide[fam].1.max((r.dist - exact).abs() / size);
            if std::env::var("CERTFUZZ_WIDE").is_ok() && wide[fam].0 <= 2 {
                eprintln!("wide {}: ours {} ± {}, exact {exact}, base {base:?} p1 {p1:?} m1 {m1:?} m2 {m2:?} s1 {s1:?} s2 {s2:?}", names[fam], r.dist, r.err);
            }
        }
        if off > slack || !r.dist.is_finite() || !r.err.is_finite() {
            st.1 += 1;
            if std::env::var("CERTFUZZ_DUMP").is_ok() && st.1 <= 3 {
                eprintln!(
                    "{}: ours {} ± {}, exact {exact}, base {base:?} p1 {p1:?} size {size}",
                    names[fam], r.dist, r.err
                );
            }
        }
    }
    let mut viol = 0;
    for (k, s) in stats.iter().enumerate() {
        println!(
            "certfuzz {:<22} {:>8} pairs, {:>6} violations (truth outside dist ± err beyond 16 eps of the problem), worst excess {:.2e} m, widest certificate {:.2e} m; {} certificates wider than 1e-6 x size (worst |dist - exact| there {:.2e} x size)",
            names[k], s.0, s.1, s.2, s.3, wide[k].0, wide[k].1
        );
        viol += s.1;
    }
    println!("certfuzz: {n} pairs, seed {seed}, {viol} violations");
    usize::from(viol > 0)
}
