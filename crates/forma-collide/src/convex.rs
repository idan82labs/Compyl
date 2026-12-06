//! Convex–convex distance and penetration: GJK with the signed-volume distance subalgorithm
//! (Montanari, Petrinic and Barbieri, ACM TOG 36(3), 2017) and the expanding polytope algorithm
//! (van den Bergen, 2001), both in f64 with termination on a certified gap.
//!
//! The query returns the signed distance between the two surfaces, a unit normal from shape 1
//! to shape 2 and a witness point on each surface. Both algorithms bound their own error:
//! GJK's lower bound `v·w/|v|` and upper bound `|v|`, EPA's face distance (lower) and support
//! distance (upper); iteration stops when the bounds are within `tol`, which is reported.

use crate::math::{add, add_scl, cross, dot, make_frame, mul_mtv, mul_mv, norm, scl, sub, M3, V3};
use crate::mesh::ConvexHull;
use crate::shape::{support_local, Shape};

/// A shape placed in the world, optionally reduced to its core and inflated.
#[derive(Clone, Copy, Debug)]
pub struct Placed<'a> {
    pub shape: &'a Shape,
    pub pos: V3,
    pub mat: M3,
}

/// What a support query returns.
#[derive(Clone, Copy, Debug)]
struct Sup {
    p: V3,
    feat: usize,
}

/// Core of a shape for GJK: spheres become points and capsules segments (the radius is added
/// afterwards, which is exact), everything else is itself.
#[derive(Clone, Copy, Debug)]
struct Core<'a> {
    obj: Placed<'a>,
    /// 0: full shape; 1: point (sphere centre); 2: segment (capsule axis).
    kind: u8,
    radius: f64,
}

impl<'a> Core<'a> {
    fn new(obj: Placed<'a>) -> Core<'a> {
        match obj.shape {
            Shape::Sphere { radius } => Core {
                obj,
                kind: 1,
                radius: *radius,
            },
            Shape::Capsule { radius, .. } => Core {
                obj,
                kind: 2,
                radius: *radius,
            },
            _ => Core {
                obj,
                kind: 0,
                radius: 0.0,
            },
        }
    }
    fn full(obj: Placed<'a>) -> Core<'a> {
        Core {
            obj,
            kind: 0,
            radius: 0.0,
        }
    }
    fn support(&self, dir: &V3, hint: usize) -> Sup {
        let o = &self.obj;
        match self.kind {
            1 => Sup { p: o.pos, feat: 0 },
            2 => {
                let hl = match o.shape {
                    Shape::Capsule { half_length, .. } => *half_length,
                    _ => 0.0,
                };
                let ax = [o.mat[2], o.mat[5], o.mat[8]];
                let s = if dot(&ax, dir) >= 0.0 { hl } else { -hl };
                Sup {
                    p: add_scl(&o.pos, &ax, s),
                    feat: usize::from(s < 0.0),
                }
            }
            _ => {
                let ld = mul_mtv(&o.mat, dir);
                let (lp, feat) = support_local(o.shape, &ld, hint);
                Sup {
                    p: add(&mul_mv(&o.mat, &lp), &o.pos),
                    feat,
                }
            }
        }
    }
    fn center(&self) -> V3 {
        match self.obj.shape {
            Shape::Convex(h) => add(&mul_mv(&self.obj.mat, &h.centroid), &self.obj.pos),
            Shape::Poly(p) => add(&mul_mv(&self.obj.mat, &p.centroid()), &self.obj.pos),
            _ => self.obj.pos,
        }
    }
}

/// Result of a convex query.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ConvexResult {
    /// Signed distance between the surfaces (negative: penetration depth).
    pub dist: f64,
    /// Unit normal from shape 1 to shape 2.
    pub normal: V3,
    /// Witness points on the surfaces of shape 1 and shape 2.
    pub p1: V3,
    pub p2: V3,
    /// Bound on `|dist − exact|` certified by the algorithm at termination.
    pub err: f64,
    /// Iterations used (GJK + EPA).
    pub iterations: usize,
}

/// Options of the convex solver.
#[derive(Clone, Copy, Debug)]
pub struct ConvexOptions {
    /// Absolute tolerance on the distance (m); the default 1e-12 m is far below the
    /// reference's `ccd_tolerance` (1e-6).
    pub tol: f64,
    pub max_gjk: usize,
    pub max_epa: usize,
    /// Nesterov-accelerated GJK (Montaut, Le Lidec, Petrik, Sivic, Carpentier, RSS 2022,
    /// Alg. 7 with the normalized directions of Alg. 8): the support direction carries
    /// momentum until a fixed point, then plain GJK finishes. The certificate is unchanged (a
    /// support plane bounds the distance from below in any direction).
    pub nesterov: bool,
}

impl ConvexOptions {
    /// Accuracy mode (the default): every convex distance certified to 1e-12 m.
    pub fn accurate() -> Self {
        Self::default()
    }
    /// Fast mode: GJK/EPA stop once the certified interval is 1e-9 m wide (still three orders
    /// of magnitude inside the reference's `ccd_tolerance`).
    pub fn fast() -> Self {
        ConvexOptions {
            tol: 1e-9,
            ..Self::default()
        }
    }
}

impl Default for ConvexOptions {
    fn default() -> Self {
        ConvexOptions {
            tol: 1e-12,
            max_gjk: 200,
            max_epa: 400,
            nesterov: false,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct SV {
    w: V3,
    a: V3,
    b: V3,
}

/// Signed distance between two placed convex shapes.
pub fn query(o1: &Placed, o2: &Placed, opt: &ConvexOptions) -> ConvexResult {
    query_cutoff(o1, o2, opt, f64::INFINITY)
}

/// As [`query`], but GJK may stop as soon as it proves the distance exceeds `cutoff`; the
/// returned `dist` is then a certified lower bound greater than `cutoff` (enough to decide
/// that there is no contact), not the distance itself.
pub fn query_cutoff(o1: &Placed, o2: &Placed, opt: &ConvexOptions, cutoff: f64) -> ConvexResult {
    // Work in a frame centred on shape 1: far from the origin, world coordinates carry an
    // absolute rounding error of eps·|position| that no certificate on the shapes' scale
    // covers, while the relative position is exact to rounding of its own size.
    let base = o1.pos;
    let l1 = Placed {
        shape: o1.shape,
        pos: [0.0; 3],
        mat: o1.mat,
    };
    let l2 = Placed {
        shape: o2.shape,
        pos: sub(&o2.pos, &base),
        mat: o2.mat,
    };
    let mut r = query_local(&l1, &l2, opt, cutoff);
    polish(&l1, &l2, &mut r, opt, cutoff);
    // rounding of the computation itself (support points, simplex, witness differences) on
    // the scale of the problem, added to the algorithm's certificate
    let c1 = Core::new(l1);
    let c2 = Core::new(l2);
    r.err += 64.0 * f64::EPSILON * scale_of(&c1, &c2);
    r.p1 = add(&r.p1, &base);
    r.p2 = add(&r.p2, &base);
    r
}

fn query_local(o1: &Placed, o2: &Placed, opt: &ConvexOptions, cutoff: f64) -> ConvexResult {
    // a sphere against a sphere, capsule, box or cylinder: the signed distance of its centre
    // minus its radius, in closed form (exact also where the minimal translation is not unique,
    // e.g. a sphere at the centre of a cylinder, which leaves EPA slow and its certificate wide)
    for (sph, other, swap) in [(o1, o2, false), (o2, o1, true)] {
        let Shape::Sphere { radius } = sph.shape else {
            continue;
        };
        // ellipsoids stay with GJK/EPA: the closest-point bisection is not reliable for points
        // inside (the verifier's fuzz found 9e-3 m errors on deep sphere–ellipsoid poses)
        if matches!(other.shape, Shape::Ellipsoid { .. }) {
            continue;
        }
        let lp = mul_mtv(&other.mat, &sub(&sph.pos, &other.pos));
        let Some((sd, lq, ln)) = crate::shape::point_closest(other.shape, &lp) else {
            continue;
        };
        let n = mul_mv(&other.mat, &ln);
        let q = add(&mul_mv(&other.mat, &lq), &other.pos);
        let s_pt = add_scl(&sph.pos, &n, -radius);
        let scale = radius + other.shape.rbound() + norm(&sub(&sph.pos, &other.pos));
        let (normal, p1, p2) = if swap {
            (n, q, s_pt)
        } else {
            (scl(&n, -1.0), s_pt, q)
        };
        return ConvexResult {
            dist: sd - radius,
            normal,
            p1,
            p2,
            err: 16.0 * f64::EPSILON * scale,
            iterations: 0,
        };
    }
    let c1 = Core::new(*o1);
    let c2 = Core::new(*o2);
    let rsum = c1.radius + c2.radius;
    let scale = scale_of(&c1, &c2);
    let tol = opt.tol.max(16.0 * f64::EPSILON * scale);
    if rsum > 0.0 {
        let g = gjk(&c1, &c2, opt.max_gjk, tol, cutoff + rsum, opt.nesterov);
        // only a certified separation of the cores (lower bound above the threshold) may be
        // inflated by the radii; anything else goes to the full shapes
        if !g.inside && g.dist - g.err > tol.max(1e-9 * scale) {
            // separated cores: exact inflation by the radii
            let n = separation_normal(&g);
            let p1 = add_scl(&g.a, &n, c1.radius);
            let p2 = add_scl(&g.b, &n, -c2.radius);
            return ConvexResult {
                dist: g.dist - rsum,
                normal: n,
                p1,
                p2,
                err: g.err,
                iterations: g.iters,
            };
        }
    }
    let f1 = Core::full(*o1);
    let f2 = Core::full(*o2);
    let g = gjk(&f1, &f2, opt.max_gjk, tol, cutoff, opt.nesterov);
    if !g.inside {
        let n = if g.dist > 0.0 {
            separation_normal(&g)
        } else {
            [0.0, 0.0, 1.0]
        };
        let mut res = ConvexResult {
            dist: g.dist,
            normal: n,
            p1: g.a,
            p2: g.b,
            err: g.err,
            iterations: g.iters,
        };
        // a wide interval after GJK stalled (face-aligned polytopes, very large shapes): the
        // support plane along the simplex's face normal, the exact separating axis of aligned
        // faces, may certify a much higher lower bound
        if g.err > tol && g.dist > 0.0 {
            let lb = lower_along(&f1, &f2, &n);
            if lb > g.dist - g.err && lb <= g.dist {
                res.err = g.dist - lb;
            }
        }
        // box pairs: the separating axes of the boxes' faces and edges (SAT axes) bound it
        if res.err > tol {
            let lb = box_axes_lower(&f1, &f2);
            if lb > res.dist - res.err && lb <= res.dist {
                res.err = res.dist - lb;
            }
        }
        let g = Gjk { err: res.err, ..g };
        // GJK stalled with an interval that contains 0 (contact undecided): EPA from its
        // simplex (certified only if the origin ends inside) and restarts from generic
        // directions; the narrowest certified interval wins
        if g.dist - g.err < 0.0 && g.err > tol && cutoff >= 0.0 {
            let mut best = res;
            let mut iters = g.iters;
            if let Some(r) = epa(&f1, &f2, &g.simplex[..g.n], opt.max_epa, tol) {
                if r.err < best.err {
                    best = r;
                }
            }
            for d in RESTARTS {
                if best.err <= tol {
                    break;
                }
                let g2 = gjk_from(&f1, &f2, opt.max_gjk, tol, cutoff, false, Some(d));
                iters += g2.iters;
                let cand = if g2.inside {
                    epa(&f1, &f2, &g2.simplex[..g2.n], opt.max_epa, tol)
                } else {
                    Some(ConvexResult {
                        dist: g2.dist,
                        normal: if g2.dist > 0.0 {
                            separation_normal(&g2)
                        } else {
                            [0.0, 0.0, 1.0]
                        },
                        p1: g2.a,
                        p2: g2.b,
                        err: g2.err,
                        iterations: 0,
                    })
                };
                if let Some(r) = cand {
                    if r.err < best.err {
                        best = r;
                    }
                }
            }
            best.iterations = iters;
            return best;
        }
        return res;
    }
    let mut first = epa(&f1, &f2, &g.simplex[..g.n], opt.max_epa, tol);
    let mut iters = g.iters;
    // EPA could not finish from GJK's simplex (degenerate in symmetric poses): restart GJK
    // from generic directions and take the first certified answer
    if first.is_none() {
        for d in RESTARTS {
            let g2 = gjk_from(&f1, &f2, opt.max_gjk, tol, cutoff, false, Some(d));
            iters += g2.iters;
            if !g2.inside {
                // certified separated (or touching) from this start
                if g2.err < g.err {
                    let n = if g2.dist > 0.0 {
                        separation_normal(&g2)
                    } else {
                        [0.0, 0.0, 1.0]
                    };
                    return ConvexResult {
                        dist: g2.dist,
                        normal: n,
                        p1: g2.a,
                        p2: g2.b,
                        err: g2.err,
                        iterations: iters,
                    };
                }
                continue;
            }
            if let Some(r) = epa(&f1, &f2, &g2.simplex[..g2.n], opt.max_epa, tol) {
                first = Some(r);
                break;
            }
        }
    }
    match first {
        Some(mut r) => {
            r.iterations += iters;
            r
        }
        // the origin is not strictly inside EPA's initial polytope: the shapes touch or nearly
        // touch, and GJK's interval [lower, |v|] (always valid) is the honest answer
        None => {
            let d = sub(&g.b, &g.a);
            let l = norm(&d);
            let normal = if l > 0.0 {
                scl(&d, 1.0 / l)
            } else {
                [0.0, 0.0, 1.0]
            };
            let mut err = g.err;
            if err > tol {
                // the support planes along the witness direction and the boxes' SAT axes
                let mut lb = box_axes_lower(&f1, &f2);
                if l > 0.0 {
                    lb = lb.max(lower_along(&f1, &f2, &normal));
                }
                if lb > g.dist - err && lb <= g.dist {
                    err = g.dist - lb;
                }
            }
            ConvexResult {
                dist: g.dist,
                normal,
                p1: g.a,
                p2: g.b,
                err,
                iterations: iters,
            }
        }
    }
}

/// Unit normal from shape 1 to shape 2 of a separated pair. When GJK ends on a face of the
/// Minkowski difference (vertex–face or edge–edge features), the face normal from a cross
/// product is used: unlike the closest-point difference it does not lose accuracy as the
/// distance shrinks.
fn separation_normal(g: &Gjk) -> V3 {
    let d = sub(&g.b, &g.a);
    let fallback = scl(&d, 1.0 / g.dist);
    if g.n == 3 {
        let (w0, w1, w2) = (g.simplex[0].w, g.simplex[1].w, g.simplex[2].w);
        let c = cross(&sub(&w1, &w0), &sub(&w2, &w0));
        let l = norm(&c);
        if l > 0.0 && l.is_finite() {
            let mut n = scl(&c, 1.0 / l);
            if dot(&n, &d) < 0.0 {
                n = scl(&n, -1.0);
            }
            // accept only if consistent with the closest-point direction
            if dot(&n, &fallback) > 1.0 - 1e-6 {
                return n;
            }
        }
    }
    fallback
}

fn scale_of(c1: &Core, c2: &Core) -> f64 {
    let r1 = c1.obj.shape.rbound();
    let r2 = c2.obj.shape.rbound();
    let d = norm(&sub(&c1.obj.pos, &c2.obj.pos));
    (r1 + r2 + d).max(1e-300)
}

struct Gjk {
    dist: f64,
    // `dist - err` is the certified lower bound on the signed distance (`-inf` if none)
    a: V3,
    b: V3,
    err: f64,
    iters: usize,
    inside: bool,
    simplex: [SV; 4],
    n: usize,
}

thread_local! {
    static UNDECIDED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// Count a pair whose certified interval straddles the contact margin (see
/// [`undecided_pairs`]).
pub(crate) fn note_undecided() {
    UNDECIDED.with(|c| c.set(c.get() + 1));
}

/// Number of convex pairs on this thread whose certified distance interval could not decide
/// contact at the margin (they were given a contact at the interval's deepest end).
pub fn undecided_pairs() -> u64 {
    UNDECIDED.with(std::cell::Cell::get)
}

/// Whether `p` lies inside a placed shape: GJK between the point and the shape ends with the
/// origin inside their difference. Points within rounding of the surface may go either way.
pub(crate) fn point_inside(obj: &Placed, p: &V3) -> bool {
    let pt = Shape::Sphere { radius: 0.0 };
    let ident = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    let c1 = Core::new(Placed {
        shape: &pt,
        pos: *p,
        mat: ident,
    });
    let c2 = Core::full(*obj);
    let tol = 16.0 * f64::EPSILON * scale_of(&c1, &c2);
    gjk(&c1, &c2, 200, tol, 0.0, false).inside
}

fn gjk(c1: &Core, c2: &Core, max_iter: usize, tol: f64, cutoff: f64, nesterov: bool) -> Gjk {
    gjk_from(c1, c2, max_iter, tol, cutoff, nesterov, None)
}

/// Certified lower bound on the signed distance from the support plane of the Minkowski
/// difference normal to the unit direction `u` (shape 1 to shape 2), with its rounding.
fn lower_along(c1: &Core, c2: &Core, u: &V3) -> f64 {
    let a = c1.support(u, crate::mesh::NO_HINT).p;
    let b = c2.support(&scl(u, -1.0), crate::mesh::NO_HINT).p;
    let w = sub(&b, &a);
    dot(u, &w) - 8.0 * f64::EPSILON * (norm(&a) + norm(&b) + norm(&w))
}

/// Narrow a wide interval of a non-penetrating estimate (in the collision pass only one that
/// cannot decide contact at the margin): the distance is at most the witness
/// points' separation (they lie in the shapes) and at least the best support-plane bound over
/// candidate normals (the witness direction, the boxes' SAT axes, the cylinders' axes, and the
/// planes through a mesh's support vertex and pairs of its neighbours: faces of flat contacts,
/// where a witness direction off by θ loses θ × the face size).
fn polish(o1: &Placed, o2: &Placed, r: &mut ConvexResult, opt: &ConvexOptions, cutoff: f64) {
    let (c1, c2) = (Core::full(*o1), Core::full(*o2));
    let scale = scale_of(&c1, &c2);
    let tol = opt.tol.max(16.0 * f64::EPSILON * scale);
    // with a cutoff (the collision pass: the contact margin) only where the interval cannot
    // decide contact at it; without one (distance queries) wherever the width matters
    if r.err.is_nan() || r.err <= tol.max(1e-7) || r.dist < 0.0 {
        return;
    }
    if cutoff.is_finite() && r.dist - r.err >= cutoff.max(0.0) {
        return;
    }
    let d = sub(&r.p2, &r.p1);
    let hi = norm(&d) + 8.0 * f64::EPSILON * (norm(&r.p1) + norm(&r.p2));
    let mut lb = box_axes_lower(&c1, &c2);
    let mut best_u = r.normal;
    let mut try_u = |u: &V3| {
        let l = norm(u);
        if l > 0.0 && l.is_finite() {
            for u in [scl(u, 1.0 / l), scl(u, -1.0 / l)] {
                let x = lower_along(&c1, &c2, &u);
                if x > lb {
                    lb = x;
                    best_u = u;
                }
            }
        }
    };
    try_u(&r.normal);
    try_u(&d);
    // curved contacts: the support-point iteration u <- (b(u) - a(u)) / |.| (the dual ascent of
    // the separation), from the witness direction
    let mut u = r.normal;
    for _ in 0..32 {
        let a = c1.support(&u, crate::mesh::NO_HINT).p;
        let b = c2.support(&scl(&u, -1.0), crate::mesh::NO_HINT).p;
        let w = sub(&b, &a);
        let l = norm(&w);
        if l.is_nan() || l <= 0.0 || dot(&w, &u) <= 0.0 {
            break;
        }
        u = scl(&w, 1.0 / l);
        try_u(&u);
    }
    // world edge directions at each mesh's support vertex (for edge–edge candidates)
    let mut edges = [[[0.0f64; 3]; 16]; 2];
    let mut ne = [0usize; 2];
    for (k, c) in [&c1, &c2].into_iter().enumerate() {
        let m = &c.obj.mat;
        match c.obj.shape {
            Shape::Cylinder { .. } => {
                try_u(&[m[2], m[5], m[8]]);
                edges[k][0] = [m[2], m[5], m[8]];
                ne[k] = 1;
            }
            Shape::Box { .. } => {
                for (j, e) in [[m[0], m[3], m[6]], [m[1], m[4], m[7]], [m[2], m[5], m[8]]]
                    .into_iter()
                    .enumerate()
                {
                    edges[k][j] = e;
                }
                ne[k] = 3;
            }
            Shape::Convex(h) => {
                // the support vertex towards the other shape, in the hull's frame
                let dir = if k == 0 {
                    r.normal
                } else {
                    scl(&r.normal, -1.0)
                };
                let v = h.support_index(&mul_mtv(m, &dir), crate::mesh::NO_HINT);
                let nb = &h.neighbors[v];
                for i in 0..nb.len() {
                    let ei = sub(&h.verts[nb[i] as usize], &h.verts[v]);
                    if ne[k] < 16 {
                        edges[k][ne[k]] = mul_mv(m, &ei);
                        ne[k] += 1;
                    }
                    for j in i + 1..nb.len() {
                        let ej = sub(&h.verts[nb[j] as usize], &h.verts[v]);
                        try_u(&mul_mv(m, &cross(&ei, &ej)));
                    }
                }
            }
            _ => {}
        }
    }
    for a in &edges[0][..ne[0]] {
        for b in &edges[1][..ne[1]] {
            try_u(&cross(a, b));
        }
    }
    // pattern search on the direction around the best candidate (the bound is a maximum over
    // directions; steps from 1e-2 down to 1e-13 rad in the two tangent directions)
    if lb < hi - tol {
        let mut f = [0.0; 9];
        f[0..3].copy_from_slice(&best_u);
        make_frame(&mut f);
        let (mut t1, mut t2) = ([f[3], f[4], f[5]], [f[6], f[7], f[8]]);
        let mut step = 1e-2;
        while step > 1e-13 && lb < hi - tol {
            let mut moved = false;
            for (a, b) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
                let u = add(&best_u, &add(&scl(&t1, a * step), &scl(&t2, b * step)));
                let u = scl(&u, 1.0 / norm(&u));
                let x = lower_along(&c1, &c2, &u);
                if x > lb {
                    lb = x;
                    best_u = u;
                    moved = true;
                }
            }
            if moved {
                f[0..3].copy_from_slice(&best_u);
                f[3..6].copy_from_slice(&t1);
                make_frame(&mut f);
                (t1, t2) = ([f[3], f[4], f[5]], [f[6], f[7], f[8]]);
            } else {
                step *= 0.5;
            }
        }
    }
    // upper bound along the best normal: from shape 1's support point, the ray to shape 2
    // (both ends lie in the shapes)
    let mut hi = hi;
    let mut ray_pts = None;
    let a = c1.support(&best_u, crate::mesh::NO_HINT).p;
    let reach = 4.0 * scale + 1.0;
    if let Some((t, _)) = crate::query::ray_shape(o2.shape, &o2.pos, &o2.mat, &a, &best_u, reach) {
        let h = t + 8.0 * f64::EPSILON * (norm(&a) + t);
        if h < hi {
            hi = h;
            ray_pts = Some((a, add_scl(&a, &best_u, t)));
        }
    }
    if lb > r.dist - r.err {
        // both bounds are certified; rounding can cross them by a few ulps of the problem
        let hi = hi.min(r.dist + r.err).max(lb);
        r.dist = hi;
        r.err = hi - lb + 64.0 * f64::EPSILON * scale;
        if let Some((p1, p2)) = ray_pts {
            r.p1 = p1;
            r.p2 = p2;
            r.normal = best_u;
        }
    }
}

/// Best certified lower bound over the separating-axis candidates of box shapes (face
/// normals of either box, cross products of their edges); `-inf` if neither is a box.
fn box_axes_lower(c1: &Core, c2: &Core) -> f64 {
    let axes = |c: &Core| -> Option<[V3; 3]> {
        match c.obj.shape {
            Shape::Box { .. } => {
                let m = &c.obj.mat;
                Some([[m[0], m[3], m[6]], [m[1], m[4], m[7]], [m[2], m[5], m[8]]])
            }
            _ => None,
        }
    };
    let (x1, x2) = (axes(c1), axes(c2));
    let mut cand = [[0.0; 3]; 15];
    let mut nc = 0;
    for ax in [x1, x2].iter().flatten() {
        for a in ax {
            cand[nc] = *a;
            nc += 1;
        }
    }
    if let (Some(a1), Some(a2)) = (x1, x2) {
        for a in &a1 {
            for b in &a2 {
                let c = cross(a, b);
                let l = norm(&c);
                if l > 1e-6 {
                    cand[nc] = scl(&c, 1.0 / l);
                    nc += 1;
                }
            }
        }
    }
    let mut best = f64::NEG_INFINITY;
    for u in &cand[..nc] {
        best = best
            .max(lower_along(c1, c2, u))
            .max(lower_along(c1, c2, &scl(u, -1.0)));
    }
    best
}

/// Generic start directions for a restart (no two components equal, none aligned with an
/// axis or a diagonal): a symmetric pose cannot make the restart's simplex degenerate the
/// same way.
const RESTARTS: [V3; 3] = [
    [
        0.267_261_241_912_424_4,
        0.534_522_483_824_848_8,
        0.801_783_725_737_273_2,
    ],
    [
        -0.861_640_436_855_329_1,
        0.123_091_490_979_332_7,
        0.492_365_963_917_330_8,
    ],
    [
        0.329_690_236_697_738_1,
        -0.879_173_964_527_301_6,
        0.344_101_163_808_168_3,
    ],
];

fn gjk_from(
    c1: &Core,
    c2: &Core,
    max_iter: usize,
    tol: f64,
    cutoff: f64,
    nesterov: bool,
    start: Option<V3>,
) -> Gjk {
    let wide = scale_of(c1, c2);
    let mut s = [SV::default(); 4];
    let mut n = 0usize;
    let mut v = start.unwrap_or_else(|| sub(&c1.center(), &c2.center()));
    if dot(&v, &v) == 0.0 {
        v = [1.0, 0.0, 0.0];
    }
    let mut h1 = crate::mesh::NO_HINT;
    let mut h2 = crate::mesh::NO_HINT;
    let mut lam = [1.0, 0.0, 0.0, 0.0];
    let mut iters = 0;
    // certified lower bound on the signed distance: min over the Minkowski difference of
    // x·v̂ is ≤ the signed distance for every v (also when the shapes overlap, where it is
    // negative); it starts unknown, never at 0, or an overlap would be certified as touching
    let mut lower = f64::NEG_INFINITY;
    // Nesterov state: momentum direction and the previous support point
    let mut accel = nesterov;
    let mut dir = v;
    let mut s_prev = v;
    let mut k_acc = 0usize;
    loop {
        iters += 1;
        if accel {
            let delta = (k_acc + 1) as f64 / (k_acc + 3) as f64;
            k_acc += 1;
            let y = add(&scl(&v, delta), &scl(&s_prev, 1.0 - delta));
            let (dn, yn) = (norm(&dir), norm(&y));
            if dn > 0.0 && yn > 0.0 {
                dir = add(&scl(&dir, delta / dn), &scl(&y, (1.0 - delta) / yn));
            } else {
                dir = v;
            }
        } else {
            dir = v;
        }
        let d = scl(&dir, -1.0);
        let sa = c1.support(&d, h1);
        let sb = c2.support(&dir, h2);
        h1 = sa.feat;
        h2 = sb.feat;
        let w = sub(&sa.p, &sb.p);
        let vv = dot(&v, &v);
        let vn = vv.sqrt();
        // lower bound on the distance from the support plane along `dir` (any direction gives
        // one); `dir` is `v` unless accelerated
        let dn = norm(&dir);
        if vn > 0.0 && dn > 0.0 {
            // v is a convex combination of the simplex points, exact to ~4 eps max|wᵢ|; its
            // direction to that over |v|, which a tiny |v| makes large: the bound carries it
            let wmax = s[..n].iter().map(|x| norm(&x.w)).fold(norm(&w), f64::max);
            let wn = norm(&w);
            let delta = 4.0 * f64::EPSILON * wmax * wn / dn.min(vn) + 2.0 * f64::EPSILON * wn;
            lower = lower.max(dot(&dir, &w) / dn - delta);
        }
        s_prev = w;
        if accel {
            // fixed point of the momentum (Alg. 7, Eq. 28–29): the support adds nothing along
            // the gradient; finish with plain GJK
            let g = 2.0 * dot(&v, &sub(&v, &w));
            if g <= tol * vn.max(tol) || s[..n].iter().any(|x| x.w == w) {
                accel = false;
                continue;
            }
        }
        // termination: certified gap (the distance lies in [lower, vn]), or proven beyond the
        // cutoff; at a repeated support point or the iteration cap, an interval narrower than
        // 1e-6 of the size is returned as it is (err = its width), a wider one hands over to EPA
        let repeated = s[..n].iter().any(|x| x.w == w);
        let certified = vn - lower <= tol;
        // converged (repeated support) or capped with a usable interval: report it honestly
        // (err = its width); a wide one (an overlap is possible) goes to EPA
        let usable = vn - lower <= 1e-6 * wide;
        if n > 0 && (certified || lower > cutoff || ((repeated || iters > max_iter) && usable)) {
            let (a, b) = witness(&s[..n], &lam[..n]);
            return Gjk {
                dist: vn,
                a,
                b,
                err: (vn - lower).max(0.0),
                iters,
                inside: false,
                simplex: s,
                n,
            };
        }
        if n > 0 && (repeated || iters > max_iter) {
            // no certificate of separation: the origin may be inside; let EPA decide
            let (a, b) = witness(&s[..n], &lam[..n]);
            return Gjk {
                dist: vn,
                a,
                b,
                err: (vn - lower).max(0.0),
                iters,
                inside: true,
                simplex: s,
                n,
            };
        }
        s[n] = SV {
            w,
            a: sa.p,
            b: sb.p,
        };
        n += 1;
        let (nn, l, vnew) = signed_volumes(&mut s, n);
        n = nn;
        lam = l;
        v = vnew;
        if n == 4 || dot(&v, &v) <= (tol * 1e-3).powi(2) {
            // origin inside (or on) the simplex
            let (a, b) = witness(&s[..n], &lam[..n]);
            let vn = norm(&v);
            return Gjk {
                dist: vn,
                a,
                b,
                err: (vn - lower).max(0.0),
                iters,
                inside: true,
                simplex: s,
                n,
            };
        }
    }
}

fn witness(s: &[SV], lam: &[f64]) -> (V3, V3) {
    let mut a = [0.0; 3];
    let mut b = [0.0; 3];
    for (x, l) in s.iter().zip(lam) {
        a = add_scl(&a, &x.a, *l);
        b = add_scl(&b, &x.b, *l);
    }
    (a, b)
}

/// Signed-volume subalgorithm: reduce the simplex to the smallest sub-simplex containing the
/// point closest to the origin; returns (size, barycentric weights, closest point).
fn signed_volumes(s: &mut [SV; 4], n: usize) -> (usize, [f64; 4], V3) {
    match n {
        1 => (1, [1.0, 0.0, 0.0, 0.0], s[0].w),
        2 => {
            let (keep, l) = s1d(&s[0].w, &s[1].w);
            compact(s, &keep, &l)
        }
        3 => {
            let (keep, l) = s2d(&s[0].w, &s[1].w, &s[2].w);
            compact(s, &keep, &l)
        }
        _ => {
            let (keep, l) = s3d(&s[0].w, &s[1].w, &s[2].w, &s[3].w);
            compact(s, &keep, &l)
        }
    }
}

fn compact(s: &mut [SV; 4], keep: &[bool; 4], l: &[f64; 4]) -> (usize, [f64; 4], V3) {
    let mut out = [SV::default(); 4];
    let mut lo = [0.0; 4];
    let mut k = 0;
    let mut v = [0.0; 3];
    for i in 0..4 {
        if keep[i] {
            out[k] = s[i];
            lo[k] = l[i];
            v = add_scl(&v, &s[i].w, l[i]);
            k += 1;
        }
    }
    *s = out;
    (k, lo, v)
}

fn s1d(p: &V3, q: &V3) -> ([bool; 4], [f64; 4]) {
    let d = sub(q, p);
    let dd = dot(&d, &d);
    if dd == 0.0 {
        return ([true, false, false, false], [1.0, 0.0, 0.0, 0.0]);
    }
    let t = -dot(p, &d) / dd;
    if t <= 0.0 {
        ([true, false, false, false], [1.0, 0.0, 0.0, 0.0])
    } else if t >= 1.0 {
        ([false, true, false, false], [0.0, 1.0, 0.0, 0.0])
    } else {
        ([true, true, false, false], [1.0 - t, t, 0.0, 0.0])
    }
}

/// Closest point of a triangle to the origin by Voronoi regions (Ericson §5.1.5).
fn s2d(a: &V3, b: &V3, c: &V3) -> ([bool; 4], [f64; 4]) {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = scl(a, -1.0);
    let d1 = dot(&ab, &ap);
    let d2 = dot(&ac, &ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return ([true, false, false, false], [1.0, 0.0, 0.0, 0.0]);
    }
    let bp = scl(b, -1.0);
    let d3 = dot(&ab, &bp);
    let d4 = dot(&ac, &bp);
    if d3 >= 0.0 && d4 <= d3 {
        return ([false, true, false, false], [0.0, 1.0, 0.0, 0.0]);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return ([true, true, false, false], [1.0 - v, v, 0.0, 0.0]);
    }
    let cp = scl(c, -1.0);
    let d5 = dot(&ab, &cp);
    let d6 = dot(&ac, &cp);
    if d6 >= 0.0 && d5 <= d6 {
        return ([false, false, true, false], [0.0, 0.0, 1.0, 0.0]);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return ([true, false, true, false], [1.0 - w, 0.0, w, 0.0]);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return ([false, true, true, false], [0.0, 1.0 - w, w, 0.0]);
    }
    let denom = va + vb + vc;
    if denom <= 0.0 {
        // degenerate triangle: best edge
        return best_edge(&[*a, *b, *c]);
    }
    let v = vb / denom;
    let w = vc / denom;
    ([true, true, true, false], [1.0 - v - w, v, w, 0.0])
}

fn best_edge(p: &[V3; 3]) -> ([bool; 4], [f64; 4]) {
    let mut best = ([true, false, false, false], [1.0, 0.0, 0.0, 0.0]);
    let mut bd = f64::MAX;
    for (i, j) in [(0usize, 1usize), (0, 2), (1, 2)] {
        let (k, l) = s1d(&p[i], &p[j]);
        let mut keep = [false; 4];
        let mut lam = [0.0; 4];
        let mut v = [0.0; 3];
        if k[0] {
            keep[i] = true;
            lam[i] = l[0];
            v = add_scl(&v, &p[i], l[0]);
        }
        if k[1] {
            keep[j] = true;
            lam[j] = l[1];
            v = add_scl(&v, &p[j], l[1]);
        }
        let d = dot(&v, &v);
        if d < bd {
            bd = d;
            best = (keep, lam);
        }
    }
    best
}

fn det3(a: &V3, b: &V3, c: &V3) -> f64 {
    dot(a, &cross(b, c))
}

/// Closest point of a tetrahedron to the origin.
fn s3d(a: &V3, b: &V3, c: &V3, d: &V3) -> ([bool; 4], [f64; 4]) {
    let p = [*a, *b, *c, *d];
    let vol = det3(&sub(b, a), &sub(c, a), &sub(d, a));
    // barycentric coordinates of the origin
    if vol != 0.0 {
        let l0 = det3(&sub(b, &[0.0; 3]), &sub(c, &[0.0; 3]), &sub(d, &[0.0; 3]));
        let l1 = -det3(a, c, d);
        let l2 = det3(a, b, d);
        let l3 = -det3(a, b, c);
        // with the sign convention vol = det(b-a, c-a, d-a) = l0 + l1 + l2 + l3
        let lam = [l0 / vol, l1 / vol, l2 / vol, l3 / vol];
        if lam.iter().all(|&x| x > 0.0) {
            return ([true; 4], lam);
        }
    }
    // origin outside (or degenerate): best face
    let faces = [(0usize, 1usize, 2usize), (0, 1, 3), (0, 2, 3), (1, 2, 3)];
    let mut best = ([true, false, false, false], [1.0, 0.0, 0.0, 0.0]);
    let mut bd = f64::MAX;
    for (i, j, k) in faces {
        let (kk, l) = s2d(&p[i], &p[j], &p[k]);
        let idx = [i, j, k];
        let mut keep = [false; 4];
        let mut lam = [0.0; 4];
        let mut v = [0.0; 3];
        for m in 0..3 {
            if kk[m] {
                keep[idx[m]] = true;
                lam[idx[m]] = l[m];
                v = add_scl(&v, &p[idx[m]], l[m]);
            }
        }
        let dd = dot(&v, &v);
        if dd < bd {
            bd = dd;
            best = (keep, lam);
        }
    }
    best
}

#[derive(Clone, Copy, Debug)]
struct Face {
    v: [u32; 3],
    /// Neighbour across edge `v[e] → v[e+1]`.
    adj: [u32; 3],
    n: V3,
    d: f64,
    /// How far the face plane `n·x = d` can be off its vertices (rounding of the normal of a
    /// sliver face, and of the vertices): `min over vertices of n·v − 8 eps |v|` ≥ `d − slack`
    /// is a certified distance from the origin to the face.
    slack: f64,
    alive: bool,
}

/// Rounding pad of a vertex of the Minkowski difference: `8 eps (|a| + |b| + |w|)`.
fn pad_of(v: &SV) -> f64 {
    8.0 * f64::EPSILON * (norm(&v.a) + norm(&v.b) + norm(&v.w))
}

fn make_face(pts: &[SV], pads: &[f64], i: u32, j: u32, k: u32) -> Option<Face> {
    let a = pts[i as usize].w;
    let n = cross(&sub(&pts[j as usize].w, &a), &sub(&pts[k as usize].w, &a));
    let l = norm(&n);
    if l == 0.0 || !l.is_finite() {
        return None;
    }
    let n = scl(&n, 1.0 / l);
    let d = dot(&n, &a);
    let mut cert = f64::INFINITY;
    for &q in &[i, j, k] {
        cert = cert.min(dot(&n, &pts[q as usize].w) - pads[q as usize]);
    }
    Some(Face {
        v: [i, j, k],
        adj: [u32::MAX; 3],
        n,
        d,
        slack: (d - cert).max(0.0),
        alive: true,
    })
}

#[derive(Default)]
struct EpaScratch {
    pts: Vec<SV>,
    /// `pad_of` of each point, computed once.
    pads: Vec<f64>,
    faces: Vec<Face>,
    stack: Vec<u32>,
    /// Per vertex: the new face starting / ending there (horizon fan linking).
    fan_start: Vec<u32>,
    fan_end: Vec<u32>,
    horizon_out: Vec<(u32, u32, u32)>,
    visible: Vec<u32>,
    horizon: Vec<(u32, u32)>,
    mark: Vec<u32>,
    heap: std::collections::BinaryHeap<HeapFace>,
}

/// Face in the EPA priority queue: smallest distance first, then smallest index (a
/// deterministic order); removed faces are skipped lazily.
#[derive(Clone, Copy, Debug)]
struct HeapFace(f64, u32);
impl PartialEq for HeapFace {
    fn eq(&self, o: &Self) -> bool {
        self.cmp(o) == std::cmp::Ordering::Equal
    }
}
impl Eq for HeapFace {}
impl PartialOrd for HeapFace {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for HeapFace {
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        o.0.total_cmp(&self.0).then(o.1.cmp(&self.1))
    }
}

thread_local! {
    static EPA_SCRATCH: std::cell::RefCell<EpaScratch> = std::cell::RefCell::new(EpaScratch::default());
}

/// EPA from a GJK simplex that encloses (or touches) the origin.
/// Penetration by EPA from GJK's final simplex; `None` when the origin is not strictly inside
/// the initial polytope (degenerate or touching configurations), where EPA's bounds do not hold.
fn epa(c1: &Core, c2: &Core, init: &[SV], max_iter: usize, tol: f64) -> Option<ConvexResult> {
    EPA_SCRATCH.with(|s| epa_impl(c1, c2, init, max_iter, tol, &mut s.borrow_mut()))
}

/// Whether the initial faces, as listed, point inwards (then every face is flipped).
fn flip(pts: &[SV], pads: &[f64], tri_faces: &[(u32, u32, u32)], cen: &V3) -> bool {
    let (i, j, k) = tri_faces[0];
    match make_face(pts, pads, i, j, k) {
        Some(f) => dot(&f.n, &sub(&pts[i as usize].w, cen)) < 0.0,
        None => false,
    }
}

fn epa_impl(
    c1: &Core,
    c2: &Core,
    init: &[SV],
    max_iter: usize,
    tol: f64,
    sc: &mut EpaScratch,
) -> Option<ConvexResult> {
    let EpaScratch {
        pts,
        pads,
        faces,
        fan_start,
        fan_end,
        horizon_out,
        stack,
        visible,
        horizon,
        mark,
        heap,
    } = sc;
    heap.clear();
    pts.clear();
    faces.clear();
    mark.clear();
    pts.extend_from_slice(init);
    // warm-started support queries (mesh hill climbs start from the last support vertex)
    let (h1, h2) = (
        std::cell::Cell::new(crate::mesh::NO_HINT),
        std::cell::Cell::new(crate::mesh::NO_HINT),
    );
    let sup = |dir: &V3| -> SV {
        let a = c1.support(dir, h1.get());
        let b = c2.support(&scl(dir, -1.0), h2.get());
        h1.set(a.feat);
        h2.set(b.feat);
        SV {
            w: sub(&a.p, &b.p),
            a: a.p,
            b: b.p,
        }
    };
    let touching = |_: &SV| None;
    // initial polytope enclosing the origin (as in MuJoCo's polytope2/3/4): a tetrahedron,
    // a bipyramid on a triangle, or a hexahedron around a segment
    let tri_faces: &[(u32, u32, u32)];
    if pts.len() == 1 {
        return touching(&pts[0]);
    }
    if pts.len() == 2 {
        let d = sub(&pts[1].w, &pts[0].w);
        let dn = norm(&d);
        if dn <= tol {
            return touching(&pts[0]);
        }
        let dh = scl(&d, 1.0 / dn);
        let ax = if dh[0].abs() < 0.57 {
            [1.0, 0.0, 0.0]
        } else if dh[1].abs() < 0.57 {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        let mut e1 = cross(&dh, &ax);
        e1 = scl(&e1, 1.0 / norm(&e1));
        let e2 = cross(&dh, &e1);
        let (c, sn) = (-0.5, 0.866_025_403_784_438_6);
        for dir in [
            e1,
            add(&scl(&e1, c), &scl(&e2, sn)),
            add(&scl(&e1, c), &scl(&e2, -sn)),
        ] {
            pts.push(sup(&dir));
        }
        tri_faces = &[
            (0, 2, 3),
            (0, 3, 4),
            (0, 4, 2),
            (1, 3, 2),
            (1, 4, 3),
            (1, 2, 4),
        ];
    } else if pts.len() == 3 {
        let n = cross(&sub(&pts[1].w, &pts[0].w), &sub(&pts[2].w, &pts[0].w));
        if norm(&n) == 0.0 {
            return touching(&pts[0]);
        }
        pts.push(sup(&n));
        pts.push(sup(&scl(&n, -1.0)));
        tri_faces = &[
            (3, 0, 1),
            (3, 1, 2),
            (3, 2, 0),
            (4, 1, 0),
            (4, 2, 1),
            (4, 0, 2),
        ];
    } else {
        let vol = det3(
            &sub(&pts[1].w, &pts[0].w),
            &sub(&pts[2].w, &pts[0].w),
            &sub(&pts[3].w, &pts[0].w),
        );
        if vol == 0.0 {
            return touching(&pts[0]);
        }
        if vol < 0.0 {
            pts.swap(1, 2);
        }
        tri_faces = &[(0, 2, 1), (0, 1, 3), (1, 2, 3), (0, 3, 2)];
    }
    let mut cen = [0.0; 3];
    for q in pts.iter() {
        cen = add(&cen, &q.w);
    }
    cen = scl(&cen, 1.0 / pts.len() as f64);
    // The bipyramid on GJK's triangle is outward by construction (apexes are the supports
    // along ±its normal) and may be non-convex (an apex projecting outside the triangle), where
    // the centroid test below is wrong; the tetrahedron and the hexahedron are tested.
    let bipyramid = init.len() == 3;
    pads.clear();
    pads.extend(pts.iter().map(pad_of));
    let flipped = !bipyramid && flip(pts, pads, tri_faces, &cen);
    let mut max_slack: f64 = 0.0;
    for &(i, j, k) in tri_faces {
        let (j, k) = if flipped { (k, j) } else { (j, k) };
        match make_face(pts, pads, i, j, k) {
            Some(f) => {
                max_slack = max_slack.max(f.slack);
                faces.push(f)
            }
            None => return touching(&pts[0]),
        }
    }
    // initial adjacency by brute force (at most six faces)
    for a in 0..faces.len() {
        for e in 0..3 {
            let (x, y) = (faces[a].v[e], faces[a].v[(e + 1) % 3]);
            for b in 0..faces.len() {
                let w = faces[b].v;
                if (0..3).any(|f| w[f] == y && w[(f + 1) % 3] == x) {
                    faces[a].adj[e] = b as u32;
                }
            }
            if faces[a].adj[e] == u32::MAX {
                return touching(&pts[0]);
            }
        }
    }
    // EPA's bounds hold with the origin inside the initial polytope. GJK often ends with the
    // origin on a face of its simplex (a plane through the origin, deep inside the shapes);
    // a face offset below zero by rounding only (64 eps of the problem size) is accepted and
    // the certificate widened by it, anything else is not EPA's case
    let round = 64.0 * f64::EPSILON * scale_of(c1, c2);
    let min_d = faces.iter().map(|f| f.d).fold(f64::INFINITY, f64::min);
    if min_d.is_nan() || (min_d <= 0.0 && faces.iter().all(|f| f.d <= round)) {
        return None;
    }
    // A face with the origin on its outer side (d < 0) is expanded first (the heap pops the
    // smallest d): its support point grows the polytope towards the origin. The bounds are
    // only claimed if, at the end, every face has the origin inside (up to rounding).
    for (i, f) in faces.iter().enumerate() {
        heap.push(HeapFace(f.d, i as u32));
    }
    let max_faces = 8 * max_iter + 16;
    let mut upper = f64::MAX;
    let mut best_face = faces[0];
    let mut best_fd = f64::MIN;
    let mut iters = 0;
    // A later face with the origin on its outer side means the polytope degenerated (an
    // inverted sliver in symmetric poses); the closest face popped before that was the minimum
    // over all live faces of a polytope with the origin inside, so its bound stands.
    let mut degenerate = false;
    loop {
        iters += 1;
        let mut fi = usize::MAX;
        while let Some(HeapFace(_, i)) = heap.pop() {
            if faces[i as usize].alive {
                fi = i as usize;
                break;
            }
        }
        if fi == usize::MAX {
            break;
        }
        let f = faces[fi];
        let fd = f.d;
        // in exact arithmetic the closest-face distance never decreases; a drop beyond
        // rounding means the polytope has degenerated: keep the best certified iterate
        if fd < best_fd - 1e3 * tol {
            degenerate = true;
            break;
        }
        let s = sup(&f.n);
        let sd = dot(&s.w, &f.n);
        let spad = pad_of(&s);
        // certified: the support value along a (nearly) unit direction, with its rounding
        upper = upper.min(sd + spad);
        if fd >= best_fd {
            best_fd = fd;
            best_face = f;
        }
        if sd - f.d <= tol
            || upper - best_fd <= tol
            || iters >= max_iter
            || faces.len() + 64 > max_faces
        {
            break;
        }
        // connected region of faces visible from the new point, from the closest face
        let k = pts.len() as u32;
        pts.push(s);
        pads.push(spad);
        let tag = iters as u32;
        mark.resize(faces.len(), 0);
        visible.clear();
        stack.clear();
        stack.push(fi as u32);
        mark[fi] = tag;
        while let Some(g) = stack.pop() {
            visible.push(g);
            for e in 0..3 {
                let h = faces[g as usize].adj[e];
                let hf = &faces[h as usize];
                // a face whose plane holds the new point (to rounding) is visible too: kept,
                // it would be joined to the new point by an inverted sliver face
                if hf.alive && mark[h as usize] != tag && dot(&hf.n, &s.w) - hf.d > -round {
                    mark[h as usize] = tag;
                    stack.push(h);
                }
            }
        }
        // horizon: edges of visible faces whose neighbour is not visible, with that neighbour
        horizon_out.clear();
        for &g in visible.iter() {
            let f = faces[g as usize];
            for e in 0..3 {
                let h = f.adj[e];
                if mark[h as usize] != tag {
                    horizon_out.push((f.v[e], f.v[(e + 1) % 3], h));
                }
            }
        }
        for &g in visible.iter() {
            faces[g as usize].alive = false;
        }
        horizon.clear();
        let mut ok = true;
        let first_new = faces.len();
        if fan_start.len() < pts.len() {
            fan_start.resize(pts.len(), u32::MAX);
            fan_end.resize(pts.len(), u32::MAX);
        }
        for &(x, y, h) in horizon_out.iter() {
            match make_face(pts, pads, x, y, k) {
                Some(mut nf) => {
                    max_slack = max_slack.max(nf.slack);
                    let id = faces.len() as u32;
                    nf.adj[0] = h;
                    // the outside neighbour now sees the new face across (y, x)
                    let hv = faces[h as usize].v;
                    for e in 0..3 {
                        if hv[e] == y && hv[(e + 1) % 3] == x {
                            faces[h as usize].adj[e] = id;
                        }
                    }
                    fan_start[x as usize] = id;
                    fan_end[y as usize] = id;
                    faces.push(nf);
                }
                None => ok = false,
            }
        }
        if ok {
            // link the fan around the new vertex: edge (y, k) meets the face starting at y,
            // edge (k, x) the face ending at x
            for i in first_new..faces.len() {
                let (x, y) = (faces[i].v[0], faces[i].v[1]);
                faces[i].adj[1] = fan_start[y as usize];
                faces[i].adj[2] = fan_end[x as usize];
            }
        }
        for i in first_new..faces.len() {
            heap.push(HeapFace(faces[i].d, i as u32));
        }
        if !ok {
            break;
        }
    }
    let min_alive = if degenerate {
        best_fd
    } else {
        faces
            .iter()
            .filter(|f| f.alive)
            .map(|f| f.d)
            .fold(f64::INFINITY, f64::min)
    };
    if min_alive.is_nan() || min_alive < -round {
        return None;
    }
    let widen = (-min_alive).max(0.0);
    // witness on the best face
    let f = best_face;
    let p = scl(&f.n, f.d);
    let (a, b, c) = (
        pts[f.v[0] as usize],
        pts[f.v[1] as usize],
        pts[f.v[2] as usize],
    );
    let l = bary(&p, &a.w, &b.w, &c.w);
    let p1 = add(&add(&scl(&a.a, l[0]), &scl(&b.a, l[1])), &scl(&c.a, l[2]));
    let p2 = add(&add(&scl(&a.b, l[0]), &scl(&b.b, l[1])), &scl(&c.b, l[2]));
    Some(ConvexResult {
        dist: -f.d,
        normal: f.n,
        p1,
        p2,
        err: (upper - f.d).max(0.0) + widen + max_slack,
        iterations: iters,
    })
}

fn bary(p: &V3, a: &V3, b: &V3, c: &V3) -> [f64; 3] {
    let v0 = sub(b, a);
    let v1 = sub(c, a);
    let v2 = sub(p, a);
    let d00 = dot(&v0, &v0);
    let d01 = dot(&v0, &v1);
    let d11 = dot(&v1, &v1);
    let d20 = dot(&v2, &v0);
    let d21 = dot(&v2, &v1);
    let den = d00 * d11 - d01 * d01;
    if den == 0.0 {
        return [1.0, 0.0, 0.0];
    }
    let v = (d11 * d20 - d01 * d21) / den;
    let w = (d00 * d21 - d01 * d20) / den;
    [1.0 - v - w, v, w]
}

/// Distance from an outside point to a convex hull (exact: closest point on the boundary).
pub fn point_hull_distance(h: &ConvexHull, p: &V3) -> f64 {
    let mut best = f64::MAX;
    for t in &h.tris {
        let (a, b, c) = (
            h.verts[t[0] as usize],
            h.verts[t[1] as usize],
            h.verts[t[2] as usize],
        );
        let (keep, l) = s2d(&sub(&a, p), &sub(&b, p), &sub(&c, p));
        let pts = [a, b, c];
        let mut q = [0.0; 3];
        for m in 0..3 {
            if keep[m] {
                q = add_scl(&q, &pts[m], l[m]);
            }
        }
        best = best.min(norm(&sub(&q, p)));
    }
    best
}
