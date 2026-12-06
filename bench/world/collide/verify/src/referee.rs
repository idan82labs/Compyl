//! Independent signed-distance referee (written for verification; shares no code with
//! forma-collide).
//!
//! For two compact convex sets A and B, with D = A − B (Minkowski difference) and support
//! function h_D(n) = h_A(n) + h_B(−n), the signed distance is
//!
//!     sd(A, B) = −min_{|n| = 1} h_D(n)
//!
//! (separated: the distance; penetrating: minus the penetration depth). h_D is convex and
//! 1-homogeneous on R³, with subgradient ∇h_D(n) = x_A(n) − x_B(−n) (support points), and
//! ∇h_D(n)·n = h_D(n). Hence, for a unit n at angle θ ≤ δ from a unit centre c,
//!
//!     h_D(n) ≥ h_D(c) + ∇h_D(c)·(n − c) = h_D(c) cos θ + sin θ (∇h_D(c)·u) ≥ h_D(c) cos θ − |t| sin θ
//!
//! with t the tangential part of ∇h_D(c). A best-first branch and bound over the cube-sphere
//! (face squares map to geodesic quadrilaterals) gives a certified interval
//! [L, U] ∋ min h_D, so sd ∈ [−U, −L]. Every evaluation is a support query: exact formulas
//! for each primitive, the maximum over the points for a point cloud (its hull's support).
//! Rounding is covered by an explicit slack proportional to the scale of the problem.

pub type V3 = [f64; 3];
pub type M3 = [f64; 9];

#[derive(Clone, Debug)]
pub enum Sh {
    Sphere(f64),
    Capsule(f64, f64),
    Ellipsoid(V3),
    Cylinder(f64, f64),
    Box(V3),
    Points(Vec<V3>),
}

fn dot(a: &V3, b: &V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn nrm(a: &V3) -> f64 {
    dot(a, a).sqrt()
}
fn mtv(m: &M3, v: &V3) -> V3 {
    [
        m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
        m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
        m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
    ]
}
fn mv(m: &M3, v: &V3) -> V3 {
    [
        m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
        m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
        m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
    ]
}

/// Support point in the shape frame for direction `d` (any length).
pub fn support(s: &Sh, d: &V3) -> V3 {
    match s {
        Sh::Sphere(r) => {
            let l = nrm(d);
            if l == 0.0 {
                [*r, 0.0, 0.0]
            } else {
                [r * d[0] / l, r * d[1] / l, r * d[2] / l]
            }
        }
        Sh::Capsule(r, hl) => {
            let l = nrm(d);
            let z = if d[2] >= 0.0 { *hl } else { -hl };
            if l == 0.0 {
                [0.0, 0.0, z]
            } else {
                [r * d[0] / l, r * d[1] / l, z + r * d[2] / l]
            }
        }
        Sh::Ellipsoid(a) => {
            let q = [a[0] * d[0], a[1] * d[1], a[2] * d[2]];
            let l = nrm(&q);
            if l == 0.0 {
                [a[0], 0.0, 0.0]
            } else {
                [a[0] * q[0] / l, a[1] * q[1] / l, a[2] * q[2] / l]
            }
        }
        Sh::Cylinder(r, hl) => {
            let l = (d[0] * d[0] + d[1] * d[1]).sqrt();
            let z = if d[2] >= 0.0 { *hl } else { -hl };
            if l == 0.0 {
                [0.0, 0.0, z]
            } else {
                [r * d[0] / l, r * d[1] / l, z]
            }
        }
        Sh::Box(h) => [
            if d[0] >= 0.0 { h[0] } else { -h[0] },
            if d[1] >= 0.0 { h[1] } else { -h[1] },
            if d[2] >= 0.0 { h[2] } else { -h[2] },
        ],
        Sh::Points(p) => {
            let mut best = p[0];
            let mut bv = dot(&p[0], d);
            for q in &p[1..] {
                let v = dot(q, d);
                if v > bv {
                    bv = v;
                    best = *q;
                }
            }
            best
        }
    }
}

/// Radius of the shape about its origin (bound used for the rounding slack).
pub fn radius(s: &Sh) -> f64 {
    match s {
        Sh::Sphere(r) => *r,
        Sh::Capsule(r, hl) => r + hl,
        Sh::Ellipsoid(a) => a[0].max(a[1]).max(a[2]),
        Sh::Cylinder(r, hl) => (r * r + hl * hl).sqrt(),
        Sh::Box(h) => nrm(h),
        Sh::Points(p) => p.iter().map(nrm).fold(0.0, f64::max),
    }
}

pub struct Placed<'a> {
    pub s: &'a Sh,
    pub p: V3,
    pub m: M3,
}

/// h_D(n) and its subgradient, with the origin moved to B's position (translation invariance:
/// only pA − pB enters, which keeps far-from-origin poses well conditioned).
fn eval(a: &Placed, b: &Placed, dp: &V3, n: &V3) -> (f64, V3) {
    let xa = mv(&a.m, &support(a.s, &mtv(&a.m, n)));
    let nb = [-n[0], -n[1], -n[2]];
    let xb = mv(&b.m, &support(b.s, &mtv(&b.m, &nb)));
    let g = [dp[0] + xa[0] - xb[0], dp[1] + xa[1] - xb[1], dp[2] + xa[2] - xb[2]];
    (dot(&g, n), g)
}

#[derive(Clone, Copy, Debug)]
pub struct Interval {
    /// Certified signed-distance interval.
    pub lo: f64,
    pub hi: f64,
    /// Direction of the best upper bound on min h_D (a separating/penetration direction).
    pub n: V3,
    pub evals: usize,
    pub converged: bool,
}

#[derive(Clone, Copy)]
struct Patch {
    // ordered by lb (min-heap through Ord below)
    lb: f64,
    face: u8,
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
}

impl PartialEq for Patch {
    fn eq(&self, o: &Self) -> bool {
        self.lb.total_cmp(&o.lb).is_eq()
    }
}
impl Eq for Patch {}
impl PartialOrd for Patch {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Patch {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        // reversed: BinaryHeap pops the smallest lower bound first
        o.lb.total_cmp(&self.lb)
    }
}

fn cube_dir(face: u8, u: f64, v: f64) -> V3 {
    let s = if face & 1 == 0 { 1.0 } else { -1.0 };
    match face >> 1 {
        0 => [s, u, v],
        1 => [v, s, u],
        _ => [u, v, s],
    }
}
fn unit(v: V3) -> V3 {
    let l = nrm(&v);
    [v[0] / l, v[1] / l, v[2] / l]
}

/// Certified interval for sd(A, B) to absolute width `tol` (or until `max_evals`).
pub fn signed_distance(a: &Placed, b: &Placed, tol: f64, max_evals: usize) -> Interval {
    let dp = [a.p[0] - b.p[0], a.p[1] - b.p[1], a.p[2] - b.p[2]];
    let scale = nrm(&dp) + radius(a.s) + radius(b.s);
    // rounding slack of one evaluation (a few dozen flops on numbers of size `scale`)
    let slack = 64.0 * f64::EPSILON * scale;
    let mut heap: std::collections::BinaryHeap<Patch> = std::collections::BinaryHeap::new();
    struct St {
        ub: f64,
        ub_n: V3,
        evals: usize,
    }
    let mut st = St {
        ub: f64::INFINITY,
        ub_n: [0.0, 0.0, 1.0],
        evals: 0,
    };
    let process = |face: u8, u0: f64, u1: f64, v0: f64, v1: f64, heap: &mut std::collections::BinaryHeap<Patch>, st: &mut St| {
        let c = unit(cube_dir(face, 0.5 * (u0 + u1), 0.5 * (v0 + v1)));
        // angular radius from the chord (acos of a cosine near 1 loses all precision)
        let mut chord = 0.0f64;
        for (u, v) in [(u0, v0), (u0, v1), (u1, v0), (u1, v1)] {
            let k = unit(cube_dir(face, u, v));
            chord = chord.max(nrm(&[c[0] - k[0], c[1] - k[1], c[2] - k[2]]));
        }
        // a hair of extra angle for the rounding of the directions
        let delta = 2.0 * (0.5 * chord).min(1.0).asin() * (1.0 + 1e-9) + 4.0 * f64::EPSILON;
        let (g, grad) = eval(a, b, &dp, &c);
        st.evals += 1;
        if g < st.ub {
            st.ub = g;
            st.ub_n = c;
        }
        let gn = dot(&grad, &c);
        let t = [grad[0] - gn * c[0], grad[1] - gn * c[1], grad[2] - gn * c[2]];
        let tl = nrm(&t);
        // min over θ ∈ [0, δ] of g cos θ − tl sin θ
        let mut lb = g.min(g * delta.cos() - tl * delta.sin());
        let phi = tl.atan2(g);
        let th = std::f64::consts::PI - phi;
        if th >= 0.0 && th <= delta {
            lb = lb.min(-(g * g + tl * tl).sqrt());
        }
        heap.push(Patch {
            lb: lb - slack,
            face,
            u0,
            u1,
            v0,
            v1,
        });
    };
    let k0 = 4;
    for f in 0..6u8 {
        for i in 0..k0 {
            for j in 0..k0 {
                let u0 = -1.0 + 2.0 * i as f64 / k0 as f64;
                let v0 = -1.0 + 2.0 * j as f64 / k0 as f64;
                process(f, u0, u0 + 2.0 / k0 as f64, v0, v0 + 2.0 / k0 as f64, &mut heap, &mut st);
            }
        }
    }
    let mut converged = false;
    let mut lb_global;
    loop {
        // best-first: the patch of smallest lower bound
        let p = heap.pop().expect("non-empty");
        lb_global = p.lb;
        if st.ub + slack - lb_global <= tol {
            converged = true;
            heap.push(p);
            break;
        }
        if st.evals >= max_evals {
            heap.push(p);
            break;
        }
        let (um, vm) = (0.5 * (p.u0 + p.u1), 0.5 * (p.v0 + p.v1));
        process(p.face, p.u0, um, p.v0, vm, &mut heap, &mut st);
        process(p.face, um, p.u1, p.v0, vm, &mut heap, &mut st);
        process(p.face, p.u0, um, vm, p.v1, &mut heap, &mut st);
        process(p.face, um, p.u1, vm, p.v1, &mut heap, &mut st);
    }
    Interval {
        lo: -(st.ub + slack),
        hi: -lb_global,
        n: st.ub_n,
        evals: st.evals,
        converged,
    }
}
