//! Fuzz of the convex solver's certificate against the independent referee.
//!
//! For random pairs (sphere, capsule, ellipsoid, cylinder, box, point-cloud hull) in several
//! regimes (separated, near touching, penetrating, deep, parallel features, size ratios up to
//! 1e7, far from the origin), compare `convex::query` (dist ± err) with the referee's certified
//! interval [lo, hi]. A violation is a pose where the two intervals are disjoint by more than the
//! referee's own slack: the reported interval does not contain the true value.

use crate::referee::{signed_distance, M3, V3};
use crate::{fmt_geo, our_shape, ref_shape, Geo, Rng};
use forma_collide::convex::{query, ConvexOptions, Placed};

const TYPES: [usize; 6] = [2, 3, 4, 5, 6, 7];

fn name(t: usize) -> &'static str {
    match t {
        2 => "sphere",
        3 => "capsule",
        4 => "ellipsoid",
        5 => "cylinder",
        6 => "box",
        7 => "mesh",
        _ => "?",
    }
}

fn mm(a: &M3, b: &M3) -> M3 {
    let mut r = [0.0; 9];
    for i in 0..3 {
        for j in 0..3 {
            r[3 * i + j] = (0..3).map(|k| a[3 * i + k] * b[3 * k + j]).sum();
        }
    }
    r
}

fn small_rot(rng: &mut Rng, ang: f64) -> M3 {
    let ax = rng.unit();
    let (s, c) = (0.5 * ang).sin_cos();
    crate::quat2mat(&[c, s * ax[0], s * ax[1], s * ax[2]])
}

/// Axis-aligned rotation (one of the 24 cube symmetries; here the 6 axis permutations with signs
/// kept proper) times a tiny perturbation: near-parallel faces and edges.
fn near_aligned(rng: &mut Rng) -> M3 {
    let perms: [[usize; 3]; 6] = [[0, 1, 2], [1, 2, 0], [2, 0, 1], [1, 0, 2], [0, 2, 1], [2, 1, 0]];
    let p = perms[(rng.next() % 6) as usize];
    let mut m = [0.0; 9];
    for i in 0..3 {
        m[3 * i + p[i]] = if rng.u() < 0.5 { 1.0 } else { -1.0 };
    }
    // fix handedness
    let det = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6])
        + m[2] * (m[3] * m[7] - m[4] * m[6]);
    if det < 0.0 {
        for k in 0..3 {
            m[k] = -m[k];
        }
    }
    let eps = if rng.u() < 0.3 { 0.0 } else { rng.logu(1e-12, 1e-2) };
    mm(&m, &small_rot(rng, eps))
}

fn rand_geo(rng: &mut Rng, t: usize, s: f64) -> Geo {
    let mut f = || s * rng.logu(0.05, 1.0);
    let size = match t {
        2 => [f(), 0.0, 0.0],
        3 | 5 => [f(), f(), 0.0],
        _ => [f(), f(), f()],
    };
    // FUZZ_FAM=3 (round 3): mesh families not used before — dense near-curved hulls (points on
    // an ellipsoid) and n-gon prisms (many coplanar side faces, sharp parallel caps)
    let fam3 = std::env::var("FUZZ_FAM").is_ok_and(|v| v == "3");
    if t == 7 && fam3 {
        let ax = [s * rng.logu(0.05, 1.0), s * rng.logu(0.05, 1.0), s * rng.logu(0.05, 1.0)];
        let pts: Vec<V3> = if rng.u() < 0.5 {
            let n = 60 + (rng.next() % 240) as usize;
            (0..n)
                .map(|_| {
                    let u = rng.unit();
                    [ax[0] * u[0], ax[1] * u[1], ax[2] * u[2]]
                })
                .collect()
        } else {
            let n = 3 + (rng.next() % 30) as usize;
            let mut v = Vec::new();
            for k in 0..n {
                let a = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
                for z in [-ax[2], ax[2]] {
                    v.push([ax[0] * a.cos(), ax[1] * a.sin(), z]);
                }
            }
            v
        };
        return Geo { t, size: [0.0; 3], pos: [0.0; 3], mat: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], pts };
    }
    let pts = if t == 7 {
        let n = 4 + (rng.next() % 40) as usize;
        let ax = [rng.logu(0.05, 1.0), rng.logu(0.05, 1.0), rng.logu(0.05, 1.0)];
        let cube = rng.u() < 0.3;
        (0..n)
            .map(|_| {
                if cube {
                    // many coplanar points: corners and face points of a box
                    let mut p = [0.0; 3];
                    for k in 0..3 {
                        p[k] = s * ax[k] * if rng.u() < 0.6 { if rng.u() < 0.5 { -1.0 } else { 1.0 } } else { rng.r(-1.0, 1.0) };
                    }
                    p
                } else {
                    [s * ax[0] * rng.gauss(), s * ax[1] * rng.gauss(), s * ax[2] * rng.gauss()]
                }
            })
            .collect()
    } else {
        Vec::new()
    };
    Geo {
        t,
        size,
        pos: [0.0; 3],
        mat: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        pts,
    }
}

fn rb(g: &Geo) -> f64 {
    crate::referee::radius(&ref_shape(g))
}

pub struct Stats {
    pub n: usize,
    pub viol: usize,
    pub worst_excess: f64,
    pub max_err_claimed: f64,
    pub max_true_err: f64,
    pub unconverged: usize,
    pub worst_line: String,
    /// violations whose excess exceeds 1e-6 of the problem scale (not rounding)
    pub gross: usize,
}

/// `out`: optional path to write the violating poses (pose records, for the failing test).
pub fn run(n: usize, seed: u64, out: &str) {
    let mut rng = Rng::new(seed);
    let mut stats: std::collections::BTreeMap<(usize, usize, &str), Stats> = Default::default();
    let mut bad = String::new();
    let mut all = String::new();
    // FUZZ_DUMP=1: every pose record to OUT.poses (for the MuJoCo and collision-pass comparison)
    let dump_all = std::env::var("FUZZ_DUMP").is_ok();
    let mut all_poses = String::new();
    for it in 0..n {
        let t1 = TYPES[(rng.next() % 6) as usize];
        let t2 = TYPES[(rng.next() % 6) as usize];
        // FUZZ_NEW=1: re-verification families (exact concentric, extreme ratios, thin shapes,
        // exact quarter-turn alignment, 1e5 m from the origin)
        let newfam = std::env::var("FUZZ_NEW").is_ok();
        let s1 = rng.logu(1e-4, 1e3);
        let s2 = if newfam && rng.u() < 0.25 {
            s1 * 10f64.powf(if rng.u() < 0.5 { 1.0 } else { -1.0 } * rng.r(3.0, 6.0))
        } else if rng.u() < 0.6 {
            s1 * rng.logu(0.3, 3.0)
        } else {
            rng.logu(1e-4, 1e3)
        };
        // a point cloud whose hull is degenerate (coplanar) is rejected loudly by both
        // engines: draw again
        let draw = |rng: &mut Rng, t: usize, s: f64| loop {
            let g = rand_geo(rng, t, s);
            if t != 7 || forma_collide::mesh::ConvexHull::new(&g.pts).is_ok() {
                break g;
            }
        };
        let mut a = draw(&mut rng, t1, s1);
        let mut b = draw(&mut rng, t2, s2);
        if newfam && rng.u() < 0.2 {
            // a thin shape: one size component 1e-3 of the others
            let g = if rng.u() < 0.5 { &mut a } else { &mut b };
            if g.t != 7 && g.t != 2 {
                let k = if g.t == 3 || g.t == 5 { (rng.next() % 2) as usize } else { (rng.next() % 3) as usize };
                g.size[k] *= 1e-3;
            }
        }
        let aligned = rng.u() < if newfam { 0.6 } else { 0.3 };
        if aligned {
            a.mat = near_aligned(&mut rng);
            b.mat = near_aligned(&mut rng);
        } else {
            a.mat = rng.rot();
            b.mat = rng.rot();
        }
        let far = if rng.u() < 0.15 { if newfam && rng.u() < 0.5 { 1e5 } else { 1e4 } } else { 0.0 };
        let off = rng.unit();
        a.pos = [far * off[0], far * off[1], far * off[2]];
        let u = if aligned && rng.u() < 0.7 {
            // along a coordinate axis: face-to-face configurations
            let mut v = [0.0; 3];
            v[(rng.next() % 3) as usize] = if rng.u() < 0.5 { 1.0 } else { -1.0 };
            v
        } else {
            rng.unit()
        };
        let (r1, r2) = (rb(&a), rb(&b));
        let regime: &str;
        let x = rng.u();
        let c = if newfam && x < 0.1 {
            regime = "deep";
            0.0
        } else if x < 0.35 {
            regime = "random";
            rng.r(0.0, 1.3)
        } else if x < 0.55 {
            regime = "deep";
            rng.r(0.0, 0.3)
        } else {
            regime = "near";
            1.0
        };
        let mut dpos = [u[0] * c * (r1 + r2), u[1] * c * (r1 + r2), u[2] * c * (r1 + r2)];
        b.pos = [a.pos[0] + dpos[0], a.pos[1] + dpos[1], a.pos[2] + dpos[2]];
        let (ra, rbsh) = (ref_shape(&a), ref_shape(&b));
        let tol_ref = |a: &Geo, b: &Geo| 1e-12 * (rb(a) + rb(b)).max(1e-3);
        if regime == "near" {
            // move B so that the gap is a tiny signed epsilon (near touching), along the
            // referee's own normal
            let iv = signed_distance(
                &crate::referee::Placed { s: &ra, p: a.pos, m: a.mat },
                &crate::referee::Placed { s: &rbsh, p: b.pos, m: b.mat },
                tol_ref(&a, &b),
                200_000,
            );
            let d0 = 0.5 * (iv.lo + iv.hi);
            let eps = (if rng.u() < 0.5 { -1.0 } else { 1.0 }) * (r1 + r2) * rng.logu(1e-12, 1e-2);
            // the minimising direction of h_D points from A towards B: moving B by
            // (eps - d0) along it sets the gap to about eps
            let k = eps - d0;
            for j in 0..3 {
                dpos[j] += iv.n[j] * k;
            }
            b.pos = [a.pos[0] + dpos[0], a.pos[1] + dpos[1], a.pos[2] + dpos[2]];
        }
        let iv = signed_distance(
            &crate::referee::Placed { s: &ra, p: a.pos, m: a.mat },
            &crate::referee::Placed { s: &rbsh, p: b.pos, m: b.mat },
            tol_ref(&a, &b),
            400_000,
        );
        let (sa, sb) = (our_shape(&a), our_shape(&b));
        let r = query(
            &Placed { shape: &sa, pos: a.pos, mat: a.mat },
            &Placed { shape: &sb, pos: b.pos, mat: b.mat },
            &ConvexOptions::default(),
        );
        let key = (t1.min(t2), t1.max(t2), regime);
        let st = stats.entry(key).or_insert(Stats {
            n: 0,
            viol: 0,
            worst_excess: 0.0,
            max_err_claimed: 0.0,
            max_true_err: 0.0,
            unconverged: 0,
            worst_line: String::new(),
            gross: 0,
        });
        st.n += 1;
        all += &format!("{t1} {t2} {regime} {:e} {:e} {:e} {:e} {}\n", r.dist, r.err, iv.lo, iv.hi, u8::from(iv.converged));
        if dump_all {
            all_poses += &format!("{} {} {:e}\n", fmt_geo(&a), fmt_geo(&b), 0.0);
        }
        if !iv.converged {
            st.unconverged += 1;
        }
        st.max_err_claimed = st.max_err_claimed.max(r.err);
        // distance of ours from the referee interval
        let off_int = if r.dist < iv.lo {
            iv.lo - r.dist
        } else if r.dist > iv.hi {
            r.dist - iv.hi
        } else {
            0.0
        };
        st.max_true_err = st.max_true_err.max(off_int);
        // violation: true value (in [lo, hi]) cannot be within dist ± err
        let excess = off_int - r.err;
        let nan = !r.dist.is_finite() || !r.err.is_finite();
        if excess > 1e-6 * (r1 + r2) || nan {
            st.gross += 1;
        }
        // FUZZ_POINT=x: also dump poses whose point estimate is more than x from the truth
        let mid = 0.5 * (iv.lo + iv.hi);
        let point_bad = std::env::var("FUZZ_POINT")
            .ok()
            .and_then(|x| x.parse::<f64>().ok())
            .is_some_and(|x| r.dist - iv.hi > x || iv.lo - r.dist > x);
        if point_bad && excess <= 0.0 {
            bad += &format!(
                "# point it {it} {}-{} {regime}: ours {:e} ± {:e}, referee [{:e}, {:e}]\n{} {} {:e}\n",
                name(t1), name(t2), r.dist, r.err, iv.lo, iv.hi, fmt_geo(&a), fmt_geo(&b), 0.0
            );
        }
        if excess > 0.0 || nan {
            st.viol += 1;
            let line = format!("{} {} {:e}", fmt_geo(&a), fmt_geo(&b), 0.0);
            if excess > st.worst_excess || nan {
                st.worst_excess = if nan { f64::INFINITY } else { excess };
                st.worst_line = line.clone();
            }
            bad += &format!(
                "# it {it} {}-{} {regime}: ours {:e} ± {:e}, referee [{:e}, {:e}] (conv {}), scale {:e}\n{line}\n",
                name(t1), name(t2), r.dist, r.err, iv.lo, iv.hi, iv.converged, r1 + r2
            );
        }
    }
    println!(
        "{:<22} {:>6} {:>6} {:>6} {:>6} {:>11} {:>11} {:>11}",
        "pair/regime", "n", "unconv", "VIOL", "GROSS", "max err", "max |off|", "worst exc"
    );
    let mut tot = (0, 0, 0);
    for ((t1, t2, reg), s) in &stats {
        tot.0 += s.n;
        tot.1 += s.viol;
        tot.2 += s.gross;
        println!(
            "{:<22} {:>6} {:>6} {:>6} {:>6} {:>11.2e} {:>11.2e} {:>11.2e}",
            format!("{}-{} {}", name(*t1), name(*t2), reg),
            s.n,
            s.unconverged,
            s.viol,
            s.gross,
            s.max_err_claimed,
            s.max_true_err,
            s.worst_excess
        );
    }
    println!(
        "total {} pairs, {} certificate violations, {} gross (excess > 1e-6 x scale)",
        tot.0, tot.1, tot.2
    );
    if !out.is_empty() {
        std::fs::write(out, bad).expect("write");
        std::fs::write(format!("{out}.all"), all).expect("write");
        if dump_all {
            std::fs::write(format!("{out}.poses"), all_poses).expect("write");
        }
    }
}
