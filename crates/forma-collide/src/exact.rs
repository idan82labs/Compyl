//! Closed-form patch manifolds: the default ([`crate::patch::ManifoldMode::Auto`]) for
//! boxes, capsules, cylinders and convex meshes on planes, and for box–box, box–mesh and
//! mesh–mesh.
//!
//! The contact patch of a penetrating pair is the projection of the intersection of the two
//! solids onto the contact plane (see [`crate::patch`]). Under rigid contact the centres of
//! pressure a manifold can carry are the convex hull of its points, so a manifold spans the
//! patch when its points' hull is the patch. For these types the patch has a closed form:
//!
//! * **polytope on a plane** (box, convex mesh): the solid below the plane is the convex hull
//!   of the vertices below it and the crossings of the edges with the plane, so those points
//!   span the patch exactly. Vertices keep MuJoCo's plane–box convention (distance: the
//!   vertex height; position: midway to the plane); crossings lie on the plane (distance 0).
//!   On a mesh the vertices below the plane are collected by a walk over the hull's edges
//!   from the deepest vertex (the sublevel set of a linear function on a polytope's edge graph
//!   is connected), so the cost is that of the vertices below, not of the mesh.
//! * **capsule on a plane**: the part below the plane projects onto the union of the discs of
//!   radius `ρ(t) = r` (centre at or below the plane) or `√(r² − z(t)²)` (centre at height
//!   `z(t) < r`) around the projected axis points; `t ↦ u·c(t) + ρ(t)` is concave, so the
//!   patch's support point along each of [`EXACT_DIRS`] in-plane directions has a closed form
//!   (stationary point `z = r m / √(1 + m²)`, `m = (u·ċ)/(n·ċ)`, clamped to the axis). The
//!   points lie on the patch boundary (distance 0), at fixed world directions of the plane, so
//!   they move continuously with the pose; the reference's end-sphere contacts are kept.
//! * **cylinder on a plane**: the part below is the convex hull of the cap discs' parts below
//!   and of the cylinder's cross-section by the plane, so the support point along each
//!   direction is the best of each cap's own support point (if below), the ends of each cap's
//!   chord on the plane, and the support point of the side's elliptic cross-section (if
//!   between the caps): all closed forms. Same placement and kept reference contacts as the
//!   capsule. (Points on the boundary along [`EXACT_DIRS`] directions: an inscribed polygon of
//!   the curved patch, its sides within `ρ (1 − cos(π/16))` = 0.019 ρ of the boundary.)
//! * **mesh–mesh**: as below, with mesh 1's triangles clipped by mesh 2's planes; only the
//!   triangles meeting `R`, the overlap of the two meshes' bounds, take part (inside `R` a
//!   convex mesh is `R` cut by its own faces that meet `R`), and pairs above
//!   [`MESH_PAIR_WORK`] candidate-triangle products keep the reference manifold.
//! * **box–box and box–mesh**: the vertices of the intersection polytope are the mesh's (or
//!   the second box's) face polygons clipped to the box (Sutherland–Hodgman) plus the box's
//!   corners inside the other solid. Their projections onto the contact plane span the patch;
//!   at each vertex of its hull, the line along the normal meets the intersection in a vertex
//!   or an edge parallel to the normal whose ends are intersection vertices, so the local
//!   overlap there is exact: distance minus the overlap, position midway. The reference
//!   points are kept (they carry the deepest contact); one off the patch (an approximate
//!   multi-contact point) is moved to the nearest point of the patch polygon, keeping its
//!   depth.
//!
//! On meshes, only the triangles whose bounds meet the box are visited (the hull's triangle
//! hierarchy), the box's corners are tested against the mesh by GJK, and of the mesh vertices
//! inside the box only those on the mesh's silhouette along the normal are candidates (the
//! others cannot be extreme in the projection). Candidate sets larger than the free contact
//! slots are thinned to the deepest point and the extreme points along [`EXACT_DIRS`]
//! in-plane directions; sets above 64 points skip the exact hull and select those extreme
//! points directly. Scratch is per thread and grows only during warm-up.

use crate::contact::PreContact;
use crate::math::{add, add_scl, col, dot, make_frame, mul_mtv, mul_mv, scl, sqrt, sub, M3, V3};
use crate::mesh::{ConvexHull, NO_HINT};

use std::f64::consts::FRAC_1_SQRT_2;

/// In-plane directions of the capsule's support points and of the thinning.
pub const EXACT_DIRS: usize = 16;

/// `(cos, sin)` of `2πk / 16`.
const DIR16: [[f64; 2]; EXACT_DIRS] = [
    [1.0, 0.0],
    [0.923_879_532_511_286_7, 0.382_683_432_365_089_8],
    [FRAC_1_SQRT_2, FRAC_1_SQRT_2],
    [0.382_683_432_365_089_8, 0.923_879_532_511_286_7],
    [0.0, 1.0],
    [-0.382_683_432_365_089_8, 0.923_879_532_511_286_7],
    [-FRAC_1_SQRT_2, FRAC_1_SQRT_2],
    [-0.923_879_532_511_286_7, 0.382_683_432_365_089_8],
    [-1.0, 0.0],
    [-0.923_879_532_511_286_7, -0.382_683_432_365_089_8],
    [-FRAC_1_SQRT_2, -FRAC_1_SQRT_2],
    [-0.382_683_432_365_089_8, -0.923_879_532_511_286_7],
    [0.0, -1.0],
    [0.382_683_432_365_089_8, -0.923_879_532_511_286_7],
    [FRAC_1_SQRT_2, -FRAC_1_SQRT_2],
    [0.923_879_532_511_286_7, -0.382_683_432_365_089_8],
];

/// Box corner `i` (bit k set: +half[k]).
fn corner(half: &V3, i: usize) -> V3 {
    [
        if i & 1 != 0 { half[0] } else { -half[0] },
        if i & 2 != 0 { half[1] } else { -half[1] },
        if i & 4 != 0 { half[2] } else { -half[2] },
    ]
}

/// The 12 edges of a box (corners differing in one coordinate).
const BOX_EDGES: [(u8, u8); 12] = [
    (0, 1),
    (2, 3),
    (4, 5),
    (6, 7),
    (0, 2),
    (1, 3),
    (4, 6),
    (5, 7),
    (0, 4),
    (1, 5),
    (2, 6),
    (3, 7),
];

/// The 6 faces of a box, counter-clockwise from outside.
const BOX_FACES: [[u8; 4]; 6] = [
    [0, 4, 6, 2], // -x
    [1, 3, 7, 5], // +x
    [0, 1, 5, 4], // -y
    [2, 6, 7, 3], // +y
    [0, 2, 3, 1], // -z
    [4, 5, 7, 6], // +z
];

#[derive(Clone, Copy, Default)]
struct Pt {
    pos: V3,
    dist: f64,
}

/// Candidate points, in a growable scratch (no allocation once warmed up).
struct Cands<'a> {
    p: &'a mut Vec<Pt>,
}

impl Cands<'_> {
    fn push(&mut self, pos: V3, dist: f64) {
        self.p.push(Pt { pos, dist });
    }
}

/// Per-thread scratch of the closed forms.
#[derive(Default)]
struct Scratch {
    pts: Vec<Pt>,
    out: Vec<Pt>,
    mark: Vec<bool>,
    queue: Vec<u32>,
    verts: Vec<(V3, u8)>,
    stamp: Vec<u32>,
    gen: u32,
    tris: Vec<u32>,
    tris2: Vec<u32>,
    stack: Vec<u32>,
    planes1: Vec<(V3, f64)>,
    planes2: Vec<(V3, f64)>,
    clip: [Vec<V3>; 2],
    created: Vec<V3>,
    uv: Vec<[f64; 2]>,
    hz: Vec<f64>,
    rep: Vec<([f64; 2], f64, f64)>,
    idx: Vec<usize>,
    hull: Vec<usize>,
}

thread_local! {
    static SCRATCH: std::cell::RefCell<Scratch> = std::cell::RefCell::new(Scratch::default());
}

/// Tangents of the contact frame of `normal` (as the contacts' own frames).
fn tangents(normal: &V3, hint: &V3) -> (V3, V3) {
    let mut f = [0.0; 9];
    f[0..3].copy_from_slice(normal);
    f[3..6].copy_from_slice(hint);
    make_frame(&mut f);
    ([f[3], f[4], f[5]], [f[6], f[7], f[8]])
}

/// Append the candidates to `con[kept..]`, thinned to the free slots: the deepest point and
/// the extreme points along [`EXACT_DIRS`] in-plane directions.
fn emit(con: &mut [PreContact], kept: usize, c: &[Pt], normal: &V3, t: (&V3, &V3)) -> usize {
    let free = con.len().saturating_sub(kept);
    let mut out = kept;
    let put = |con: &mut [PreContact], out: &mut usize, p: &Pt| {
        con[*out] = PreContact {
            dist: p.dist,
            pos: p.pos,
            normal: *normal,
            tangent: [0.0; 3],
        };
        *out += 1;
    };
    if c.len() <= free {
        for p in c {
            put(con, &mut out, p);
        }
        return out;
    }
    let mut chosen = [0usize; EXACT_DIRS + 1];
    let mut deep = 0;
    for i in 1..c.len() {
        if c[i].dist < c[deep].dist {
            deep = i;
        }
    }
    chosen[0] = deep;
    for (k, d) in DIR16.iter().enumerate() {
        let u = add(&scl(t.0, d[0]), &scl(t.1, d[1]));
        let mut best = 0;
        let mut bv = dot(&u, &c[0].pos);
        for (i, p) in c.iter().enumerate().skip(1) {
            let v = dot(&u, &p.pos);
            if v > bv {
                bv = v;
                best = i;
            }
        }
        chosen[k + 1] = best;
    }
    chosen.sort_unstable();
    let mut last = usize::MAX;
    for &i in &chosen {
        if i != last && out < con.len() {
            put(con, &mut out, &c[i]);
        }
        last = i;
    }
    out
}

/// Vertices below the plane `z·x = zoff` and edge crossings of a small polytope (local
/// vertices `vl`, placed at `pos`, `mat`).
#[expect(clippy::too_many_arguments, reason = "a placed polytope and a plane")]
fn small_poly_plane(
    c: &mut Cands,
    vl: &[V3],
    edges: &[(u8, u8)],
    pos: &V3,
    mat: &M3,
    z: &V3,
    zoff: f64,
    margin: f64,
) {
    const MAXV: usize = 8;
    let nv = vl.len().min(MAXV);
    let zl = mul_mtv(mat, z);
    let h0 = dot(z, pos) - zoff;
    let mut h = [0.0; MAXV];
    let mut w = [[0.0; 3]; MAXV];
    for i in 0..nv {
        h[i] = h0 + dot(&zl, &vl[i]);
        w[i] = add(&mul_mv(mat, &vl[i]), pos);
        if h[i] <= margin {
            c.push(add_scl(&w[i], z, -0.5 * h[i]), h[i]);
        }
    }
    for &(i, j) in edges {
        let (i, j) = (i as usize, j as usize);
        if (h[i] < 0.0 && h[j] > 0.0) || (h[i] > 0.0 && h[j] < 0.0) {
            let t = h[i] / (h[i] - h[j]);
            c.push(add_scl(&w[i], &sub(&w[j], &w[i]), t), 0.0);
        }
    }
}

/// Vertices of a convex mesh within the margin of the plane and the crossings of its edges,
/// by a walk over the edges from the deepest vertex.
#[expect(
    clippy::too_many_arguments,
    reason = "a placed mesh, a plane and scratch"
)]
fn hull_plane(
    c: &mut Cands,
    h: &ConvexHull,
    pos: &V3,
    mat: &M3,
    z: &V3,
    zoff: f64,
    margin: f64,
    mark: &mut Vec<bool>,
    queue: &mut Vec<u32>,
) {
    let zl = mul_mtv(mat, z);
    let h0 = dot(z, pos) - zoff;
    let height = |i: usize| h0 + dot(&zl, &h.verts[i]);
    let world = |i: usize| add(&mul_mv(mat, &h.verts[i]), pos);
    let start = h.support_index(&scl(&zl, -1.0), NO_HINT);
    if height(start) > margin {
        return;
    }
    if mark.len() < h.verts.len() {
        mark.resize(h.verts.len(), false);
    }
    queue.clear();
    queue.push(start as u32);
    mark[start] = true;
    let mut q = 0;
    while q < queue.len() {
        let v = queue[q] as usize;
        q += 1;
        let hv = height(v);
        let wv = world(v);
        c.push(add_scl(&wv, z, -0.5 * hv), hv);
        for &nb in &h.neighbors[v] {
            let hn = height(nb as usize);
            if hn <= margin && !mark[nb as usize] {
                mark[nb as usize] = true;
                queue.push(nb);
            }
            if hv < 0.0 && hn > 0.0 {
                let t = hv / (hv - hn);
                let wn = world(nb as usize);
                c.push(add_scl(&wv, &sub(&wn, &wv), t), 0.0);
            }
        }
    }
    for &v in queue.iter() {
        mark[v as usize] = false;
    }
}

/// Support points of the projected part of a capsule below the plane along the
/// [`EXACT_DIRS`] in-plane directions (see the module docs).
#[expect(clippy::too_many_arguments, reason = "a placed capsule and a plane")]
fn capsule_plane(
    c: &mut impl FnMut(V3, f64),
    r: f64,
    hl: f64,
    pos: &V3,
    mat: &M3,
    z: &V3,
    zoff: f64,
    t: (&V3, &V3),
) {
    let ax = col(mat, 2);
    let a = add_scl(pos, &ax, -hl);
    let e = scl(&ax, 2.0 * hl);
    let za = dot(z, &a) - zoff;
    let s = dot(z, &e);
    // axis parameters whose sphere reaches below the plane: za + t s < r
    let (mut tlo, mut thi) = (0.0f64, 1.0f64);
    if s > 0.0 {
        thi = thi.min((r - za) / s);
    } else if s < 0.0 {
        tlo = tlo.max((r - za) / s);
    } else if za >= r {
        return;
    }
    if tlo.is_nan() || thi.is_nan() || tlo > thi {
        return;
    }
    let rho = |zt: f64| {
        if zt <= 0.0 {
            r
        } else {
            sqrt((r * r - zt * zt).max(0.0))
        }
    };
    let (rlo, rhi) = (rho(za + tlo * s), rho(za + thi * s));
    let (e1, e2) = (dot(t.0, &e), dot(t.1, &e));
    for d in DIR16 {
        let alpha = d[0] * e1 + d[1] * e2;
        // f(t) = alpha t + rho(z(t)) is concave: the best of the ends and the stationary
        // point z = r m / sqrt(1 + m^2) (where rho = r / sqrt(1 + m^2)), m = alpha / s
        let (mut best, mut fb, mut rb) = (tlo, alpha * tlo + rlo, rlo);
        if alpha * thi + rhi > fb {
            (best, fb, rb) = (thi, alpha * thi + rhi, rhi);
        }
        if s != 0.0 {
            let m = alpha / s;
            if m > 0.0 && m.is_finite() {
                let q = sqrt(1.0 + m * m);
                let ts = (r * m / q - za) / s;
                if ts > tlo && ts < thi {
                    let rs = r / q;
                    if alpha * ts + rs > fb {
                        (best, rb) = (ts, rs);
                    }
                }
            }
        }
        let zc = za + best * s;
        let base = add_scl(&add_scl(&a, &e, best), z, -zc);
        let u = add(&scl(t.0, d[0]), &scl(t.1, d[1]));
        c(add_scl(&base, &u, rb), 0.0);
    }
}

/// Support points of the projected part of a cylinder below the plane along the
/// [`EXACT_DIRS`] in-plane directions. The part below is the convex hull of the cap discs'
/// parts below and of the cylinder's cross-section by the plane, so the support point along
/// `u` is the best of: each cap's own support point (if below the plane), the ends of each
/// cap's chord on the plane, and the support point of the side's elliptic cross-section
/// (if between the caps). All are closed forms.
#[expect(clippy::too_many_arguments, reason = "a placed cylinder and a plane")]
fn cylinder_plane(
    c: &mut impl FnMut(V3, f64),
    r: f64,
    hl: f64,
    pos: &V3,
    mat: &M3,
    z: &V3,
    zoff: f64,
    t: (&V3, &V3),
) {
    let (e1, e2, ax) = (col(mat, 0), col(mat, 1), col(mat, 2));
    let (pa, pb) = (dot(z, &e1), dot(z, &e2));
    let za = dot(z, &ax);
    let zc0 = dot(z, pos) - zoff;
    let rab = sqrt(pa * pa + pb * pb);
    // per cap: centre, centre height, fully below, chord ends
    let mut caps = [([0.0; 3], 0.0f64, false); 2];
    let mut chord = [[0.0f64; 3]; 4];
    let mut nch = 0;
    for (k, sg) in [-1.0f64, 1.0].iter().enumerate() {
        let ck = add_scl(pos, &ax, sg * hl);
        let hk = zc0 + sg * hl * za;
        let below = hk + r * rab <= 0.0;
        caps[k] = (ck, hk, below);
        if !below && hk - r * rab <= 0.0 && rab > 0.0 {
            // chord A x + B y = -hk on the circle of radius r (disc coordinates on e1, e2)
            let f = -hk / (rab * rab);
            let (fx, fy) = (f * pa, f * pb);
            let l = sqrt((r * r - hk * hk / (rab * rab)).max(0.0)) / rab;
            for sgn in [-1.0f64, 1.0] {
                let (x, y) = (fx - sgn * l * pb, fy + sgn * l * pa);
                chord[nch] = add(&add_scl(&ck, &e1, x), &scl(&e2, y));
                nch += 1;
            }
        }
    }
    // in-plane directions expressed on the cylinder frame
    let (t1, t2) = t;
    let (a1, a2) = (dot(t1, &e1), dot(t2, &e1));
    let (b1, b2) = (dot(t1, &e2), dot(t2, &e2));
    let (x1, x2) = (dot(t1, &ax), dot(t2, &ax));
    for d in DIR16 {
        let u = add(&scl(t1, d[0]), &scl(t2, d[1]));
        let (ux, uy, ua) = (
            d[0] * a1 + d[1] * a2,
            d[0] * b1 + d[1] * b2,
            d[0] * x1 + d[1] * x2,
        );
        let mut best = [0.0f64; 3];
        let mut bv = f64::NEG_INFINITY;
        let take = |p: V3, bv: &mut f64, best: &mut V3| {
            let v = dot(&u, &p);
            if v > *bv {
                *bv = v;
                *best = p;
            }
        };
        let lu = sqrt(ux * ux + uy * uy);
        for &(ck, hk, below) in &caps {
            if lu > 0.0 {
                let (cx, cy) = (r * ux / lu, r * uy / lu);
                if hk + cx * pa + cy * pb <= 0.0 {
                    take(
                        add(&add_scl(&ck, &e1, cx), &scl(&e2, cy)),
                        &mut bv,
                        &mut best,
                    );
                }
            } else if below || hk <= 0.0 {
                take(ck, &mut bv, &mut best);
            }
        }
        for &p in &chord[..nch] {
            take(p, &mut bv, &mut best);
        }
        if za != 0.0 {
            // side points on the plane: w = -(zc0 + r (cos A + sin B)) / za
            let kk = ua / za;
            let (gx, gy) = (ux - kk * pa, uy - kk * pb);
            let g = sqrt(gx * gx + gy * gy);
            if g > 0.0 {
                let (cs, sn) = (gx / g, gy / g);
                let w = -(zc0 + r * (cs * pa + sn * pb)) / za;
                if w.abs() <= hl {
                    let p = add(
                        &add_scl(pos, &ax, w),
                        &add(&scl(&e1, r * cs), &scl(&e2, r * sn)),
                    );
                    take(p, &mut bv, &mut best);
                }
            }
        }
        if bv > f64::NEG_INFINITY {
            let hb = dot(z, &best) - zoff;
            c(add_scl(&best, z, -hb), 0.0);
        }
    }
}

/// A clipped polygon vertex: position and whether clipping created it.
type CV = (V3, bool);
/// Clipped-polygon size: a triangle or a quadrilateral gains at most one vertex per plane.
const MAXPOLY: usize = 10;

/// Clip `poly` (B-frame vertices, at most 4) to the box `|x_k| ≤ half_k`; the new vertices
/// are pushed as candidates.
fn clip_to_box(c: &mut Cands, poly: &[CV], half: &V3) {
    debug_assert!(poly.len() <= MAXPOLY - 6);
    let mut bufs = [[([0.0; 3], false); MAXPOLY]; 2];
    bufs[0][..poly.len()].copy_from_slice(poly);
    let mut na = poly.len();
    let mut cur = 0;
    for k in 0..3 {
        for sg in [1.0f64, -1.0] {
            let lim = half[k];
            // nothing to clip when every vertex is inside
            let (src, dst) = {
                let (x, y) = bufs.split_at_mut(1);
                if cur == 0 {
                    (&x[0], &mut y[0])
                } else {
                    (&y[0], &mut x[0])
                }
            };
            if src[..na].iter().all(|(p, _)| sg * p[k] <= lim) {
                continue;
            }
            let mut nb = 0;
            let mut prev = na - 1;
            for i in 0..na {
                let (p, _) = src[prev];
                let (q, qn) = src[i];
                let (dp, dq) = (sg * p[k] - lim, sg * q[k] - lim);
                if (dp <= 0.0) != (dq <= 0.0) {
                    let t = dp / (dp - dq);
                    let mut x = add_scl(&p, &sub(&q, &p), t);
                    x[k] = sg * lim;
                    dst[nb] = (x, true);
                    nb += 1;
                }
                if dq <= 0.0 {
                    dst[nb] = (q, qn);
                    nb += 1;
                }
                prev = i;
            }
            na = nb;
            cur = 1 - cur;
            if na == 0 {
                return;
            }
        }
    }
    for &(p, is_new) in &bufs[cur][..na] {
        if is_new {
            c.push(p, 0.0);
        }
    }
}

fn outcode(p: &V3, half: &V3) -> u8 {
    let mut o = 0;
    for k in 0..3 {
        if p[k] > half[k] {
            o |= 1 << (2 * k);
        }
        if p[k] < -half[k] {
            o |= 2 << (2 * k);
        }
    }
    o
}

/// The other solid of a box pair, in the box's frame (`rot`, `off`: other frame → box frame).
enum Other<'a> {
    Box(V3),
    /// A mesh, and the contact normal in its frame.
    Hull(&'a ConvexHull, &'a crate::Shape, V3),
}

/// Scratch of the box–mesh intersection: transformed vertices with their outcodes (valid
/// where `stamp == gen`), candidate triangles, traversal stack.
struct HullScratch<'a> {
    v: &'a mut Vec<(V3, u8)>,
    stamp: &'a mut Vec<u32>,
    gen: &'a mut u32,
    tris: &'a mut Vec<u32>,
    stack: &'a mut Vec<u32>,
}

/// Vertices of the intersection of the box `half_b` (frame B) with the other solid, in frame
/// B (see the module docs).
fn box_intersection(
    c: &mut Cands,
    half_b: &V3,
    other: &Other,
    rot: &M3,
    off: &V3,
    hs: HullScratch,
) {
    let to_b = |p: &V3| add(&mul_mv(rot, p), off);
    match other {
        Other::Box(half_a) => {
            let mut v = [([0.0; 3], 0u8); 8];
            for i in 0..8 {
                let p = to_b(&corner(half_a, i));
                let o = outcode(&p, half_b);
                if o == 0 {
                    c.push(p, 0.0);
                }
                v[i] = (p, o);
            }
            for f in BOX_FACES {
                let (and, or) = f.iter().fold((0xffu8, 0u8), |(a, o), &i| {
                    (a & v[i as usize].1, o | v[i as usize].1)
                });
                if and != 0 || or == 0 {
                    continue;
                }
                let poly: [CV; 4] = [
                    (v[f[0] as usize].0, false),
                    (v[f[1] as usize].0, false),
                    (v[f[2] as usize].0, false),
                    (v[f[3] as usize].0, false),
                ];
                clip_to_box(c, &poly, half_b);
            }
            // corners of B inside A
            for i in 0..8 {
                let p = corner(half_b, i);
                let pa = mul_mtv(rot, &sub(&p, off));
                if (0..3).all(|k| pa[k].abs() <= half_a[k]) {
                    c.push(p, 0.0);
                }
            }
        }
        Other::Hull(h, shape, nl) => {
            // only the triangles near the box (the hull's triangle hierarchy, queried with
            // the box in the hull's frame); each vertex is transformed once
            let HullScratch {
                v,
                stamp,
                gen,
                tris,
                stack,
            } = hs;
            let centre = scl(&mul_mtv(rot, off), -1.0);
            tris.clear();
            h.tri_bvh.overlapping(&centre, rot, half_b, tris, stack);
            if stamp.len() < h.verts.len() {
                stamp.resize(h.verts.len(), 0);
                v.resize(h.verts.len(), ([0.0; 3], 0));
            }
            *gen = gen.wrapping_add(1);
            if *gen == 0 {
                stamp.iter_mut().for_each(|x| *x = 0);
                *gen = 1;
            }
            for &t in tris.iter() {
                let f = h.tris[t as usize];
                for &i in &f {
                    let i = i as usize;
                    if stamp[i] != *gen {
                        stamp[i] = *gen;
                        let q = to_b(&h.verts[i]);
                        let o = outcode(&q, half_b);
                        // a mesh vertex inside the box projects onto the patch boundary only
                        // if it is on the mesh's silhouette along the normal (incident faces
                        // on both sides; 0.02 slack: merged polygons are planar to 0.01 rad)
                        if o == 0 {
                            let (mut up, mut down) = (false, false);
                            for &f in &h.vert_polys[i] {
                                let d = dot(&h.poly_normals[f as usize], nl);
                                up |= d >= -0.02;
                                down |= d <= 0.02;
                            }
                            if up && down {
                                c.push(q, 0.0);
                            }
                        }
                        v[i] = (q, o);
                    }
                }
                let (and, or) = f.iter().fold((0xffu8, 0u8), |(a, o), &i| {
                    (a & v[i as usize].1, o | v[i as usize].1)
                });
                if and != 0 || or == 0 {
                    continue;
                }
                let poly = [
                    (v[f[0] as usize].0, false),
                    (v[f[1] as usize].0, false),
                    (v[f[2] as usize].0, false),
                ];
                clip_to_box(c, &poly, half_b);
            }
            // corners of B inside the hull (GJK in the hull's frame)
            let ident = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
            let placed = crate::convex::Placed {
                shape,
                pos: [0.0; 3],
                mat: ident,
            };
            let (ac, ah) = h.aabb;
            for i in 0..8 {
                let p = corner(half_b, i);
                let pa = mul_mtv(rot, &sub(&p, off));
                if (0..3).any(|k| (pa[k] - ac[k]).abs() > ah[k]) {
                    continue;
                }
                if crate::convex::point_inside(&placed, &pa) {
                    c.push(p, 0.0);
                }
            }
        }
    }
}

/// Candidate sets above this size skip the exact hull (see [`large_polygon`]).
const LARGE: usize = 64;

/// The patch manifold of a large candidate set (a finely tessellated mesh crossing the box):
/// the output is thinned to the extreme points along [`EXACT_DIRS`] in-plane directions anyway,
/// so those are selected directly (the same points the thinning picks from the hull), with
/// the overlap of the points within `tol` of each; the reference points kept are those inside
/// their polygon (within `tol`).
#[expect(clippy::too_many_arguments, reason = "the polygon step's state")]
fn large_polygon(
    con: &mut [PreContact],
    n: usize,
    pts: &[Pt],
    uv: &[[f64; 2]],
    hz: &[f64],
    idx: &[usize],
    tol: f64,
    normal: &V3,
    t: (&V3, &V3),
) -> usize {
    let _ = pts;
    let mut sel = [0usize; EXACT_DIRS];
    for (k, d) in DIR16.iter().enumerate() {
        let mut bv = f64::NEG_INFINITY;
        for &i in idx {
            let v = d[0] * uv[i][0] + d[1] * uv[i][1];
            if v > bv {
                bv = v;
                sel[k] = i;
            }
        }
    }
    // polygon of the selected points (counter-clockwise: increasing direction angle)
    let mut poly = [[0.0f64; 2]; EXACT_DIRS];
    let mut np = 0;
    for &i in &sel {
        if np == 0 || poly[np - 1] != uv[i] {
            poly[np] = uv[i];
            np += 1;
        }
    }
    while np > 1 && poly[np - 1] == poly[0] {
        np -= 1;
    }
    let inside = |q: &[f64; 2]| {
        np >= 3
            && (0..np).all(|i| {
                let (a, b) = (poly[i], poly[(i + 1) % np]);
                let e = [b[0] - a[0], b[1] - a[1]];
                let l = (e[0] * e[0] + e[1] * e[1]).sqrt();
                e[0] * (q[1] - a[1]) - e[1] * (q[0] - a[0]) >= -tol * l
            })
    };
    let mut kept = 0;
    let mut kuv = [[0.0f64; 2]; 8];
    for i in 0..n {
        let k = con[i];
        let q = [dot(&k.pos, t.0), dot(&k.pos, t.1)];
        if inside(&q) {
            con[kept] = k;
            if kept < kuv.len() {
                kuv[kept] = q;
            }
            kept += 1;
        }
    }
    let mut out = kept;
    let mut last = usize::MAX;
    for &i in &sel {
        if i == last || out >= con.len() {
            continue;
        }
        last = i;
        let q = uv[i];
        if kuv[..kept.min(kuv.len())]
            .iter()
            .any(|p| (p[0] - q[0]).abs() <= tol && (p[1] - q[1]).abs() <= tol)
        {
            continue;
        }
        let (mut lo, mut hi) = (hz[i], hz[i]);
        for (j, p) in uv.iter().enumerate() {
            if (p[0] - q[0]).abs() <= tol && (p[1] - q[1]).abs() <= tol {
                lo = lo.min(hz[j]);
                hi = hi.max(hz[j]);
            }
        }
        con[out] = PreContact {
            dist: -(hi - lo),
            pos: add(
                &add(&scl(t.0, q[0]), &scl(t.1, q[1])),
                &scl(normal, 0.5 * (lo + hi)),
            ),
            normal: *normal,
            tangent: [0.0; 3],
        };
        out += 1;
    }
    out
}

/// A half-space `n·x ≤ d`.
type PlaneN = (V3, f64);

/// Largest product of candidate triangles of the two meshes clipped exactly (above it the
/// pair keeps the reference manifold).
const MESH_PAIR_WORK: usize = 4_000;

/// Clip a convex polygon (in `buf[0]`) by half-spaces `n·x ≤ d`; the result is left in
/// `buf[0]`. Points created by clipping are recorded in `created`.
fn clip_polygon(buf: &mut [Vec<V3>; 2], planes: &[(V3, f64)], created: &mut Vec<V3>) {
    created.clear();
    for (n, d) in planes {
        let [src, dst] = buf;
        if src.iter().all(|p| dot(n, p) <= *d) {
            continue;
        }
        dst.clear();
        let m = src.len();
        for i in 0..m {
            let (p, q) = (src[(i + m - 1) % m], src[i]);
            let (sp, sq) = (dot(n, &p) - d, dot(n, &q) - d);
            if (sp <= 0.0) != (sq <= 0.0) {
                let t = sp / (sp - sq);
                let x = add_scl(&p, &sub(&q, &p), t);
                dst.push(x);
                created.push(x);
            }
            if sq <= 0.0 {
                dst.push(q);
            }
        }
        std::mem::swap(src, dst);
        if src.is_empty() {
            return;
        }
    }
}

/// Vertices of the intersection of two convex meshes, in mesh 1's frame (`rot`, `off`: mesh
/// 2's frame to mesh 1's); `false` above [`MESH_PAIR_WORK`]. `R`, the overlap of the two
/// meshes' bounds, contains the intersection, and inside `R` each mesh is `R` cut by the
/// planes of its own triangles meeting `R` (a point of `R` outside the mesh is cut off by the
/// face its segment to the intersection leaves through, which lies in `R`). So mesh 1's
/// triangles meeting `R` are clipped by `R` and by mesh 2's triangle planes meeting `R`; the
/// vertices of either mesh inside the other and `R`'s corners inside both complete the set.
#[expect(clippy::too_many_arguments, reason = "two placed meshes and scratch")]
fn mesh_intersection(
    c: &mut Cands,
    h1: &ConvexHull,
    h2: &ConvexHull,
    rot: &M3,
    off: &V3,
    sc_tris: (&mut Vec<u32>, &mut Vec<u32>, &mut Vec<u32>),
    planes: (&mut Vec<PlaneN>, &mut Vec<PlaneN>),
    clip: &mut [Vec<V3>; 2],
    created: &mut Vec<V3>,
) -> bool {
    let (tris1, tris2, stack) = sc_tris;
    let (pl1, pl2) = planes;
    // R in mesh 1's frame
    let (c1, e1) = h1.aabb;
    let (c2, e2) = h2.aabb;
    let c2w = add(&mul_mv(rot, &c2), off);
    let e2w = [
        rot[0].abs() * e2[0] + rot[1].abs() * e2[1] + rot[2].abs() * e2[2],
        rot[3].abs() * e2[0] + rot[4].abs() * e2[1] + rot[5].abs() * e2[2],
        rot[6].abs() * e2[0] + rot[7].abs() * e2[1] + rot[8].abs() * e2[2],
    ];
    let mut lo = [0.0; 3];
    let mut hi = [0.0; 3];
    for k in 0..3 {
        lo[k] = (c1[k] - e1[k]).max(c2w[k] - e2w[k]);
        hi[k] = (c1[k] + e1[k]).min(c2w[k] + e2w[k]);
        if lo[k] > hi[k] {
            return true;
        }
    }
    let rc = scl(&add(&lo, &hi), 0.5);
    let rh = scl(&sub(&hi, &lo), 0.5);
    let ident = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    tris1.clear();
    tris2.clear();
    h1.tri_bvh.overlapping(&rc, &ident, &rh, tris1, stack);
    h2.tri_bvh
        .overlapping(&mul_mtv(rot, &sub(&rc, off)), rot, &rh, tris2, stack);
    if tris1.len() * tris2.len() > MESH_PAIR_WORK {
        return false;
    }
    // R's planes, then each mesh's planes meeting R (mesh 2's in mesh 1's frame)
    let mut rplanes = [([0.0; 3], 0.0); 6];
    for k in 0..3 {
        let mut n = [0.0; 3];
        n[k] = 1.0;
        rplanes[2 * k] = (n, hi[k]);
        n[k] = -1.0;
        rplanes[2 * k + 1] = (n, -lo[k]);
    }
    pl1.clear();
    pl1.extend_from_slice(&rplanes);
    pl1.extend(
        tris1
            .iter()
            .map(|&t| (h1.tri_normals[t as usize], h1.tri_offsets[t as usize])),
    );
    pl2.clear();
    pl2.extend_from_slice(&rplanes);
    pl2.extend(tris2.iter().map(|&t| {
        let n = mul_mv(rot, &h2.tri_normals[t as usize]);
        (n, h2.tri_offsets[t as usize] + dot(&n, off))
    }));
    let inside = |p: &V3, pls: &[(V3, f64)]| pls.iter().all(|(n, d)| dot(n, p) <= *d);
    // mesh 1's triangles clipped by mesh 2 (and R)
    for &t in tris1.iter() {
        let tr = h1.tris[t as usize];
        clip[0].clear();
        clip[0].extend(tr.iter().map(|&i| h1.verts[i as usize]));
        clip_polygon(clip, pl2, created);
        if !clip[0].is_empty() {
            for p in created.iter() {
                if clip[0].contains(p) {
                    c.push(*p, 0.0);
                }
            }
        }
    }
    // vertices of each mesh inside the other
    for &t in tris1.iter() {
        for &i in &h1.tris[t as usize] {
            let p = h1.verts[i as usize];
            if inside(&p, pl2) {
                c.push(p, 0.0);
            }
        }
    }
    for &t in tris2.iter() {
        for &i in &h2.tris[t as usize] {
            let p = add(&mul_mv(rot, &h2.verts[i as usize]), off);
            // against mesh 1 (and R) only: on its own planes rounding could reject it
            if inside(&p, pl1) {
                c.push(p, 0.0);
            }
        }
    }
    // R's corners inside both
    for k in 0..8 {
        let p = [
            if k & 1 == 0 { lo[0] } else { hi[0] },
            if k & 2 == 0 { lo[1] } else { hi[1] },
            if k & 4 == 0 { lo[2] } else { hi[2] },
        ];
        if inside(&p, pl1) && inside(&p, pl2) {
            c.push(p, 0.0);
        }
    }
    true
}

/// Patch manifold of a box pair or a box–mesh pair from the vertices of the intersection
/// (world positions in `pts`): the reference points inside the patch, then the vertices of the
/// patch polygon with their exact local overlap.
fn polygon_manifold(
    con: &mut [PreContact],
    n: usize,
    pts: &[Pt],
    deep: &PreContact,
    scale: f64,
    sc: &mut Scratch,
) -> usize {
    let normal = deep.normal;
    let (t1, t2) = tangents(&normal, &deep.tangent);
    let m = pts.len();
    if m == 0 {
        return n;
    }
    // projected coordinates, heights and the patch extent
    let (uv, hz) = (&mut sc.uv, &mut sc.hz);
    uv.clear();
    hz.clear();
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in pts {
        let q = [dot(&p.pos, &t1), dot(&p.pos, &t2)];
        for k in 0..2 {
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
        }
        uv.push(q);
        hz.push(dot(&p.pos, &normal));
    }
    let ext = (hi[0] - lo[0]).max(hi[1] - lo[1]);
    if ext.is_nan() || ext <= 1e-9 * scale {
        return n;
    }
    // Points closer than 1e-6 of the patch extent are one point (the two ends of an edge of
    // the intersection parallel to the normal; a crossing next to a corner), and points within
    // that distance of a hull edge are on it: decisions at rounding level would flip under
    // tiny pose changes and make the manifold flicker.
    let tol = (1e-6 * ext).max(1e-12 * scale);
    // Akl–Toussaint: points more than `tol` inside the polygon of the extreme points along 8
    // directions cannot be on the hull (nor within `tol` of it)
    const OCT: [[f64; 2]; 8] = [
        [1.0, 0.0],
        [1.0, 1.0],
        [0.0, 1.0],
        [-1.0, 1.0],
        [-1.0, 0.0],
        [-1.0, -1.0],
        [0.0, -1.0],
        [1.0, -1.0],
    ];
    let mut oct = [0usize; 8];
    for (k, d) in OCT.iter().enumerate().filter(|_| m > 32) {
        let mut bv = f64::NEG_INFINITY;
        for (i, q) in uv.iter().enumerate() {
            let v = d[0] * q[0] + d[1] * q[1];
            if v > bv {
                bv = v;
                oct[k] = i;
            }
        }
    }
    let idx = &mut sc.idx;
    idx.clear();
    for (i, q) in uv.iter().enumerate() {
        if m <= 32 {
            // small sets: the filter costs more than it saves
            idx.push(i);
            continue;
        }
        let mut strictly_in = true;
        let mut edges = 0;
        for k in 0..8 {
            let (a, b) = (uv[oct[k]], uv[oct[(k + 1) % 8]]);
            let e = [b[0] - a[0], b[1] - a[1]];
            let l = (e[0] * e[0] + e[1] * e[1]).sqrt();
            if l == 0.0 {
                continue;
            }
            edges += 1;
            if e[0] * (q[1] - a[1]) - e[1] * (q[0] - a[0]) <= tol * l {
                strictly_in = false;
                break;
            }
        }
        if !strictly_in || edges < 3 {
            idx.push(i);
        }
    }
    if idx.len() > LARGE {
        return large_polygon(con, n, pts, uv, hz, idx, tol, &normal, (&t1, &t2));
    }
    idx.sort_unstable_by(|&a, &b| {
        uv[a][0]
            .total_cmp(&uv[b][0])
            .then(uv[a][1].total_cmp(&uv[b][1]))
            .then(a.cmp(&b))
    });
    // clusters in x order (representative, height range): a point joins a cluster whose
    // representative is within `tol`, searched back over the window of x within `tol`
    let rep = &mut sc.rep;
    rep.clear();
    for &i in idx.iter() {
        let q = uv[i];
        let mut found = None;
        for r in (0..rep.len()).rev() {
            if rep[r].0[0] < q[0] - tol {
                break;
            }
            if (rep[r].0[1] - q[1]).abs() <= tol {
                found = Some(r);
                break;
            }
        }
        match found {
            Some(r) => {
                rep[r].1 = rep[r].1.min(hz[i]);
                rep[r].2 = rep[r].2.max(hz[i]);
            }
            None => rep.push((q, hz[i], hz[i])),
        }
    }
    // the representatives are in x order (ties: y order up to `tol`): monotone chain, with a
    // point within `tol` of the line through its neighbours dropped
    let nr = rep.len();
    let turn = |o: usize, a: usize, b: usize| {
        let (ax, ay) = (rep[a].0[0] - rep[o].0[0], rep[a].0[1] - rep[o].0[1]);
        let (bx, by) = (rep[b].0[0] - rep[o].0[0], rep[b].0[1] - rep[o].0[1]);
        ax * by - ay * bx > tol * (bx * bx + by * by).sqrt()
    };
    let hull = &mut sc.hull;
    hull.clear();
    for i in 0..nr {
        while hull.len() >= 2 && !turn(hull[hull.len() - 2], hull[hull.len() - 1], i) {
            hull.pop();
        }
        hull.push(i);
    }
    let lower = hull.len() + 1;
    for i in (0..nr.saturating_sub(1)).rev() {
        while hull.len() >= lower && !turn(hull[hull.len() - 2], hull[hull.len() - 1], i) {
            hull.pop();
        }
        hull.push(i);
    }
    hull.pop();
    let nh = hull.len();
    if nh < 3 {
        // a degenerate patch (a segment or a point): the reference manifold spans it
        return n;
    }
    // reference points inside the patch (or within `tol` of it)
    let inside = |q: &[f64; 2]| {
        (0..nh).all(|i| {
            let (a, b) = (rep[hull[i]].0, rep[hull[(i + 1) % nh]].0);
            let e = [b[0] - a[0], b[1] - a[1]];
            let l = (e[0] * e[0] + e[1] * e[1]).sqrt();
            e[0] * (q[1] - a[1]) - e[1] * (q[0] - a[0]) >= -tol * l
        })
    };
    // a reference point off the patch (an approximate multi-contact point) is moved to the
    // nearest point of the patch polygon, keeping its depth: the deepest contacts stay, and no
    // point lies off the patch
    let clamp = |q: &[f64; 2]| -> [f64; 2] {
        let mut best = *q;
        let mut bd = f64::INFINITY;
        for i in 0..nh {
            let (a, b) = (rep[hull[i]].0, rep[hull[(i + 1) % nh]].0);
            let e = [b[0] - a[0], b[1] - a[1]];
            let ee = e[0] * e[0] + e[1] * e[1];
            let t = if ee > 0.0 {
                (((q[0] - a[0]) * e[0] + (q[1] - a[1]) * e[1]) / ee).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let c = [a[0] + t * e[0], a[1] + t * e[1]];
            let d = (c[0] - q[0]).powi(2) + (c[1] - q[1]).powi(2);
            if d < bd {
                bd = d;
                best = c;
            }
        }
        best
    };
    let mut kept = 0;
    let mut kuv = [[0.0f64; 2]; 8];
    for i in 0..n {
        let mut k = con[i];
        let mut q = [dot(&k.pos, &t1), dot(&k.pos, &t2)];
        if !inside(&q) {
            let c = clamp(&q);
            k.pos = add(&k.pos, &add(&scl(&t1, c[0] - q[0]), &scl(&t2, c[1] - q[1])));
            q = c;
        }
        con[kept] = k;
        if kept < kuv.len() {
            kuv[kept] = q;
        }
        kept += 1;
    }
    // patch polygon vertices (those not already a reference point), with the exact overlap
    // of their cluster
    let out = &mut sc.out;
    out.clear();
    for &r in hull.iter() {
        let (q, rl, rh) = rep[r];
        if kuv[..kept.min(kuv.len())]
            .iter()
            .any(|p| (p[0] - q[0]).abs() <= tol && (p[1] - q[1]).abs() <= tol)
        {
            continue;
        }
        let pos = add(
            &add(&scl(&t1, q[0]), &scl(&t2, q[1])),
            &scl(&normal, 0.5 * (rl + rh)),
        );
        out.push(Pt {
            pos,
            dist: -(rh - rl),
        });
    }
    emit(con, kept, out, &normal, (&t1, &t2))
}

/// Box on a plane, written straight into `con` (at most 8 corners and 6 crossings): the
/// same points as the general polytope rule, without scratch.
fn plane_box_direct(
    con: &mut [PreContact],
    margin: f64,
    z: &V3,
    zoff: f64,
    half: &V3,
    pos: &V3,
    mat: &M3,
) -> Option<usize> {
    let zl = mul_mtv(mat, z);
    let h0 = dot(z, pos) - zoff;
    let lowest = h0 - (half[0] * zl[0].abs() + half[1] * zl[1].abs() + half[2] * zl[2].abs());
    if lowest.is_nan() || lowest >= 0.0 {
        return None;
    }
    // corner i = pos + sum_k (+-half_k) col_k
    let cols = [
        scl(&col(mat, 0), half[0]),
        scl(&col(mat, 1), half[1]),
        scl(&col(mat, 2), half[2]),
    ];
    let hz = [half[0] * zl[0], half[1] * zl[1], half[2] * zl[2]];
    let mut h = [0.0; 8];
    let mut w = [[0.0; 3]; 8];
    let mut n = 0;
    for i in 0..8 {
        let mut p = *pos;
        let mut hi = h0;
        for k in 0..3 {
            if i & (1 << k) != 0 {
                p = add(&p, &cols[k]);
                hi += hz[k];
            } else {
                p = sub(&p, &cols[k]);
                hi -= hz[k];
            }
        }
        h[i] = hi;
        w[i] = p;
        if hi <= margin {
            con[n] = PreContact {
                dist: hi,
                pos: add_scl(&p, z, -0.5 * hi),
                normal: *z,
                tangent: [0.0; 3],
            };
            n += 1;
        }
    }
    for &(i, j) in &BOX_EDGES {
        let (i, j) = (i as usize, j as usize);
        if (h[i] < 0.0 && h[j] > 0.0) || (h[i] > 0.0 && h[j] < 0.0) {
            let t = h[i] / (h[i] - h[j]);
            con[n] = PreContact {
                dist: 0.0,
                pos: add_scl(&w[i], &sub(&w[j], &w[i]), t),
                normal: *z,
                tangent: [0.0; 3],
            };
            n += 1;
        }
    }
    Some(n)
}

/// Contacts of a box or a convex mesh (shape 2) on a plane (shape 1) in the default mode,
/// without the reference manifold: where the solid penetrates the plane, its vertices within
/// the margin and the crossings of its edges with the plane (see the module docs); `None`
/// where it does not (the reference manifold applies).
pub fn plane_polytope(
    con: &mut [PreContact],
    margin: f64,
    p1: &V3,
    m1: &M3,
    s2: &crate::Shape,
    p2: &V3,
    m2: &M3,
) -> Option<usize> {
    use crate::Shape;
    let z = col(m1, 2);
    let zoff = dot(&z, p1);
    if let Shape::Box { half } = s2 {
        if con.len() >= 14 {
            return plane_box_direct(con, margin, &z, zoff, half, p2, m2);
        }
    }
    SCRATCH.with(|sc| {
        let sc = &mut *sc.borrow_mut();
        sc.pts.clear();
        let mut c = Cands { p: &mut sc.pts };
        match s2 {
            Shape::Box { half } => {
                // penetration first (the deepest corner), so that touching boxes keep the
                // reference manifold
                let zl = mul_mtv(m2, &z);
                let lowest = dot(&z, p2)
                    - zoff
                    - (half[0] * zl[0].abs() + half[1] * zl[1].abs() + half[2] * zl[2].abs());
                if lowest.is_nan() || lowest >= 0.0 {
                    return None;
                }
                let mut vl = [[0.0; 3]; 8];
                for (i, v) in vl.iter_mut().enumerate() {
                    *v = corner(half, i);
                }
                small_poly_plane(&mut c, &vl, &BOX_EDGES, p2, m2, &z, zoff, margin);
            }
            Shape::Convex(h) => {
                let zl = mul_mtv(m2, &z);
                let v = h.support_index(&scl(&zl, -1.0), NO_HINT);
                let lowest = dot(&z, p2) - zoff + dot(&zl, &h.verts[v]);
                if lowest.is_nan() || lowest >= 0.0 {
                    return None;
                }
                hull_plane(
                    &mut c,
                    h,
                    p2,
                    m2,
                    &z,
                    zoff,
                    margin,
                    &mut sc.mark,
                    &mut sc.queue,
                );
            }
            _ => return None,
        }
        // the frame's tangents only matter when the set must be thinned
        if sc.pts.len() <= con.len() {
            for (k, p) in sc.pts.iter().enumerate() {
                con[k] = PreContact {
                    dist: p.dist,
                    pos: p.pos,
                    normal: z,
                    tangent: [0.0; 3],
                };
            }
            return Some(sc.pts.len());
        }
        let (t1, t2) = tangents(&z, &[0.0; 3]);
        Some(emit(con, 0, &sc.pts, &z, (&t1, &t2)))
    })
}

/// Closed-form patch manifold of the pair, replacing the reference manifold `con[..n]`
/// (normals from shape 1 to shape 2); `None` where no closed form applies (the caller keeps
/// the reference manifold or builds the general patch).
#[expect(
    clippy::too_many_arguments,
    reason = "two placed shapes and a manifold"
)]
pub fn exact_manifold(
    con: &mut [PreContact],
    n: usize,
    s1: &crate::Shape,
    p1: &V3,
    m1: &M3,
    s2: &crate::Shape,
    p2: &V3,
    m2: &M3,
) -> Option<usize> {
    use crate::Shape;
    if n == 0 {
        return Some(0);
    }
    let mut k = 0;
    for i in 1..n {
        if con[i].dist < con[k].dist {
            k = i;
        }
    }
    let deep = con[k];
    if deep.dist.is_nan() || deep.dist >= 0.0 {
        return Some(n);
    }
    SCRATCH.with(|sc| {
        let sc = &mut *sc.borrow_mut();
        sc.pts.clear();
        match (s1, s2) {
            (Shape::Plane, _) => {
                let z = col(m1, 2);
                let zoff = dot(&z, p1);
                // the plane's own axes: fixed in-plane directions, continuous in the pose
                let (t1, t2) = (col(m1, 0), col(m1, 1));
                // the reference contacts (the exact deepest points, and those within the
                // margin) are kept; the support points of the patch are added, straight into
                // the output when it has room
                let direct = con.len() >= n + EXACT_DIRS;
                let mut k = n;
                let mut sink = |pos: V3, dist: f64| {
                    if direct {
                        con[k] = PreContact {
                            dist,
                            pos,
                            normal: z,
                            tangent: [0.0; 3],
                        };
                        k += 1;
                    } else {
                        sc.pts.push(Pt { pos, dist });
                    }
                };
                match s2 {
                    Shape::Capsule {
                        radius,
                        half_length,
                    } => capsule_plane(
                        &mut sink,
                        *radius,
                        *half_length,
                        p2,
                        m2,
                        &z,
                        zoff,
                        (&t1, &t2),
                    ),
                    Shape::Cylinder {
                        radius,
                        half_length,
                    } => cylinder_plane(
                        &mut sink,
                        *radius,
                        *half_length,
                        p2,
                        m2,
                        &z,
                        zoff,
                        (&t1, &t2),
                    ),
                    _ => return None,
                }
                if direct {
                    return Some(k);
                }
                Some(emit(con, n, &sc.pts, &z, (&t1, &t2)))
            }
            (Shape::Box { half: hb }, Shape::Box { .. } | Shape::Convex(_)) => {
                let other = match s2 {
                    Shape::Box { half } => Other::Box(*half),
                    Shape::Convex(h) => Other::Hull(h, s2, mul_mtv(m2, &deep.normal)),
                    _ => return None,
                };
                // shape 2 in the frame of the box (shape 1)
                let rot = crate::math::mul_mtm(m1, m2);
                let off = mul_mtv(m1, &sub(p2, p1));
                let mut c = Cands { p: &mut sc.pts };
                let hs = HullScratch {
                    v: &mut sc.verts,
                    stamp: &mut sc.stamp,
                    gen: &mut sc.gen,
                    tris: &mut sc.tris,
                    stack: &mut sc.stack,
                };
                box_intersection(&mut c, hb, &other, &rot, &off, hs);
                let mut pts = std::mem::take(&mut sc.pts);
                for p in pts.iter_mut() {
                    p.pos = add(&mul_mv(m1, &p.pos), p1);
                }
                let scale = s1.rbound() + s2.rbound();
                let k = polygon_manifold(con, n, &pts, &deep, scale, sc);
                sc.pts = pts;
                Some(k)
            }
            (Shape::Convex(h1), Shape::Convex(h2)) => {
                let rot = crate::math::mul_mtm(m1, m2);
                let off = mul_mtv(m1, &sub(p2, p1));
                let mut created = std::mem::take(&mut sc.created);
                let mut clip = std::mem::take(&mut sc.clip);
                let mut c = Cands { p: &mut sc.pts };
                let ok = mesh_intersection(
                    &mut c,
                    h1,
                    h2,
                    &rot,
                    &off,
                    (&mut sc.tris, &mut sc.tris2, &mut sc.stack),
                    (&mut sc.planes1, &mut sc.planes2),
                    &mut clip,
                    &mut created,
                );
                sc.clip = clip;
                sc.created = created;
                if !ok {
                    // too large for the exact construction: the reference manifold
                    return Some(n);
                }
                let mut pts = std::mem::take(&mut sc.pts);
                for p in pts.iter_mut() {
                    p.pos = add(&mul_mv(m1, &p.pos), p1);
                }
                let scale = s1.rbound() + s2.rbound();
                let k = polygon_manifold(con, n, &pts, &deep, scale, sc);
                sc.pts = pts;
                Some(k)
            }
            _ => None,
        }
    })
}

/// Make the patch's boundary points active contacts. A point on the patch boundary has
/// overlap 0 there, and a contact with `dist` ≥ its margin is excluded by the solver (MuJoCo's
/// rule), so it would carry no load. Each point shallower than half the overlap at the
/// manifold's centre gets that depth: the overlap is concave along the segment from the
/// boundary to the centre, so half the centre's overlap is a lower bound of the overlap
/// halfway back (the general patch construction uses the overlap halfway back as well).
/// Points above the surface (within the margin) are left as they are.
#[expect(
    clippy::too_many_arguments,
    reason = "two placed shapes and a manifold"
)]
pub fn activate(
    con: &mut [PreContact],
    n: usize,
    s1: &crate::Shape,
    p1: &V3,
    m1: &M3,
    s2: &crate::Shape,
    p2: &V3,
    m2: &M3,
) {
    if n < 2 {
        return;
    }
    let normal = con[0].normal;
    let mut c = [0.0; 3];
    for k in &con[..n] {
        c = add_scl(&c, &k.pos, 1.0 / n as f64);
    }
    let fin = |s: &crate::Shape, p: &V3| match s {
        crate::Shape::Plane => 0.0,
        _ => s.rbound() + crate::math::norm(&sub(&c, p)),
    };
    let far = 4.0 * fin(s1, p1).max(fin(s2, p2)) + 1.0;
    let (Some(a), Some(b)) = (
        crate::patch::interval(s1, p1, m1, &c, &normal, far),
        crate::patch::interval(s2, p2, m2, &c, &normal, far),
    ) else {
        return;
    };
    let overlap = a.1.min(b.1) - a.0.max(b.0);
    if overlap.is_nan() || overlap <= 0.0 {
        return;
    }
    let half = 0.5 * overlap;
    for k in &mut con[..n] {
        if k.dist <= 0.0 && k.dist > -half {
            k.dist = -half;
        }
    }
}
