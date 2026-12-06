//! Convex pairs without a closed form (MuJoCo's `mjc_Convex` and `mjc_PlaneConvex` cells):
//! one contact from the convex solver, then, as MuJoCo 4.1's `mjc_multicontact` does, a
//! multi-point manifold by clipping the two contact features (face–face or edge–face) when
//! they are aligned within MuJoCo's tolerances (faces anti-parallel within ~5.1°, an edge
//! parallel to a face within ~5.1°).
//!
//! Differences from the reference, stated: the reference recovers the contact features from
//! the vertex indices of its GJK/EPA simplex; here they are recovered geometrically from the
//! witness points (the faces whose planes contain the witness within a relative 1e-9). On
//! generic poses both select the same features; where they differ the manifold is compared by
//! the wrench space it spans (see `docs/world/collide.md`).

use crate::collider::CollideOptions;
use crate::contact::PreContact;
use crate::convex::{query_cutoff, Placed};
use crate::math::{
    add, add_scl, col, cross, dot, mul_mtv, mul_mv, norm, normalize, scl, sub, M3, MINVAL, V3,
};
use crate::mesh::ConvexHull;
use crate::primitive::GeomFrame;
use crate::shape::{support_local, Shape};

/// Face alignment tolerance: cosine of ~5.1° (MuJoCo `mjFACE_TOL`).
pub const FACE_TOL: f64 = 0.996;
/// Edge–face alignment tolerance (MuJoCo `mjEDGE_TOL`).
pub const EDGE_TOL: f64 = 0.0888;
const MAXF: usize = 16;

pub(crate) struct Ctx<'a> {
    pub opts: &'a CollideOptions,
}

/// Plane : convex (ellipsoid or mesh). Deepest support point, plus for meshes the other
/// vertices of the face most anti-aligned with the plane normal (pruned to a maximal-area
/// quadrilateral), as MuJoCo's `mjc_PlaneConvex`.
pub fn plane_convex(
    con: &mut [PreContact],
    margin: f64,
    g1: GeomFrame,
    s2: &Shape,
    g2: GeomFrame,
) -> usize {
    let normal = col(g1.mat, 2);
    let dir = scl(&normal, -1.0);
    let (lv, vi) = support_local(s2, &mul_mtv(g2.mat, &dir), crate::mesh::NO_HINT);
    let v = add(&mul_mv(g2.mat, &lv), g2.pos);
    let dist = dot(&normal, &sub(&v, g1.pos));
    if dist > margin {
        return 0;
    }
    con[0] = PreContact {
        dist,
        pos: add_scl(&v, &normal, -0.5 * dist),
        normal,
        tangent: [0.0; 3],
    };
    let Shape::Convex(h) = s2 else {
        return 1;
    };
    let local_n = mul_mtv(g2.mat, &normal);
    let mut best = usize::MAX;
    let mut best_dot = 1.0;
    for &p in &h.vert_polys[vi] {
        let d = dot(&h.poly_normals[p as usize], &local_n);
        if d < best_dot {
            best_dot = d;
            best = p as usize;
        }
    }
    if best == usize::MAX {
        return 1;
    }
    let poly = &h.polys[best];
    let a = poly.iter().position(|&x| x as usize == vi).unwrap_or(0);
    let mut idx = [0usize; 4];
    let n = hull4_anchor(&mut idx, h, poly, a);
    let mut ncon = 1;
    for &k in idx.iter().take(n).skip(1) {
        let lp = h.verts[poly[k] as usize];
        let pnt = add(&mul_mv(g2.mat, &lp), g2.pos);
        let vdist = dot(&normal, &sub(&pnt, g1.pos));
        if vdist > margin || dot(&normal, &sub(&pnt, g2.pos)) > 0.0 {
            continue;
        }
        con[ncon] = PreContact {
            dist: vdist,
            pos: add_scl(&pnt, &normal, -0.5 * vdist),
            normal,
            tangent: [0.0; 3],
        };
        ncon += 1;
    }
    ncon
}

fn area4<P: std::ops::Index<usize, Output = V3> + ?Sized>(
    p: &P,
    a: usize,
    b: usize,
    c: usize,
    d: usize,
) -> f64 {
    0.5 * norm(&cross(&sub(&p[a], &p[c]), &sub(&p[b], &p[d])))
}

/// The vertices of one hull polygon, indexable without copying.
struct PolyView<'a> {
    h: &'a ConvexHull,
    poly: &'a [u32],
}

impl std::ops::Index<usize> for PolyView<'_> {
    type Output = V3;
    fn index(&self, i: usize) -> &V3 {
        &self.h.verts[self.poly[i] as usize]
    }
}

/// MuJoCo's `hull4f`: maximal-area quadrilateral of a convex polygon with a fixed anchor.
fn hull4_anchor(res: &mut [usize; 4], h: &ConvexHull, poly: &[u32], a: usize) -> usize {
    let nh = poly.len();
    let pts = PolyView { h, poly };
    let (mut b, mut c, mut d) = ((a + 1) % nh, (a + 2) % nh, (a + 3) % nh);
    *res = [a, b, c, d];
    if nh <= 4 {
        for (k, r) in res.iter_mut().enumerate() {
            *r = (a + k) % nh;
        }
        return nh;
    }
    let mut m = area4(&pts, a, b, c, d);
    loop {
        let dn = (d + 1) % nh;
        let mn = area4(&pts, a, b, c, dn);
        if mn <= m {
            break;
        }
        d = dn;
        m = mn;
        *res = [a, b, c, d];
        loop {
            let cn = (c + 1) % nh;
            let mn = area4(&pts, a, b, cn, d);
            if mn <= m {
                break;
            }
            c = cn;
            m = mn;
            *res = [a, b, c, d];
        }
        loop {
            let bn = (b + 1) % nh;
            let mn = area4(&pts, a, bn, c, d);
            if mn <= m {
                break;
            }
            b = bn;
            m = mn;
            *res = [a, b, c, d];
        }
    }
    4
}

/// MuJoCo's `hull4`: maximal-area quadrilateral of a convex polygon.
fn hull4(res: &mut [usize; 4], p: &[V3]) {
    let nh = p.len();
    let (mut a, mut b, mut c, mut d) = (0usize, 1usize, 2usize, 3usize);
    *res = [0, 1, 2, 3];
    let mut m = area4(p, a, b, c, d);
    while a < nh {
        loop {
            let dn = (d + 1) % nh;
            let mn = area4(p, a, b, c, dn);
            if mn <= m {
                break;
            }
            d = dn;
            m = mn;
            *res = [a, b, c, d];
            loop {
                let cn = (c + 1) % nh;
                let mn = area4(p, a, b, cn, d);
                if mn <= m {
                    break;
                }
                c = cn;
                m = mn;
                *res = [a, b, c, d];
            }
            loop {
                let bn = (b + 1) % nh;
                let mn = area4(p, a, bn, c, d);
                if mn <= m {
                    break;
                }
                b = bn;
                m = mn;
                *res = [a, b, c, d];
            }
        }
        if b == a {
            b = (b + 1) % nh;
            if c == b {
                c = (c + 1) % nh;
                if d == c {
                    d = (d + 1) % nh;
                }
            }
        }
        a += 1;
    }
}

/// Contact features of a shape at a witness point.
struct Feat {
    /// Face normals (world) and an id to recover the face polygon.
    normals: [V3; MAXF],
    ids: [usize; MAXF],
    nn: usize,
    /// Edge directions (world) and their segments (start, end).
    edges: [V3; MAXF],
    estart: [V3; MAXF],
    eend: [V3; MAXF],
    ne: usize,
    /// 1 vertex, 2 edge, 3 face (MuJoCo's simplex dimension).
    dim: usize,
}

impl Feat {
    fn new() -> Feat {
        Feat {
            normals: [[0.0; 3]; MAXF],
            ids: [0; MAXF],
            nn: 0,
            edges: [[0.0; 3]; MAXF],
            estart: [[0.0; 3]; MAXF],
            eend: [[0.0; 3]; MAXF],
            ne: 0,
            dim: 3,
        }
    }
    fn push_n(&mut self, n: V3, id: usize) {
        if self.nn < MAXF {
            self.normals[self.nn] = n;
            self.ids[self.nn] = id;
            self.nn += 1;
        }
    }
    fn push_e(&mut self, a: V3, b: V3) {
        if self.ne < MAXF {
            let mut d = sub(&b, &a);
            normalize(&mut d);
            self.edges[self.ne] = d;
            self.estart[self.ne] = a;
            self.eend[self.ne] = b;
            self.ne += 1;
        }
    }
}

fn to_world(f: &GeomFrame, p: &V3) -> V3 {
    add(&mul_mv(f.mat, p), f.pos)
}

fn features(shape: &Shape, f: &GeomFrame, w: &V3, scale: f64, outward: &V3) -> Feat {
    let mut out = Feat::new();
    let q = mul_mtv(f.mat, &sub(w, f.pos));
    let tol = 1e-9 * scale;
    match shape {
        Shape::Box { half } => {
            let mut on = [0i32; 3];
            for k in 0..3 {
                if q[k] >= half[k] - tol {
                    on[k] = 1;
                } else if q[k] <= -half[k] + tol {
                    on[k] = -1;
                }
            }
            for k in 0..3 {
                if on[k] != 0 {
                    let mut n = [0.0; 3];
                    n[k] = on[k] as f64;
                    out.push_n(mul_mv(f.mat, &n), 2 * k + usize::from(on[k] < 0));
                }
            }
            let c = on.iter().filter(|&&x| x != 0).count();
            out.dim = match c {
                1 => 3,
                2 => 2,
                _ => 1,
            };
            if c == 2 {
                let k = (0..3).find(|&k| on[k] == 0).unwrap_or(0);
                let mut a = [0.0; 3];
                for m in 0..3 {
                    a[m] = on[m] as f64 * half[m];
                }
                let mut b = a;
                a[k] = -half[k];
                b[k] = half[k];
                out.push_e(to_world(f, &a), to_world(f, &b));
            } else if c == 3 {
                let v = [
                    on[0] as f64 * half[0],
                    on[1] as f64 * half[1],
                    on[2] as f64 * half[2],
                ];
                for k in 0..3 {
                    let mut e = v;
                    e[k] = -e[k];
                    out.push_e(to_world(f, &v), to_world(f, &e));
                }
            }
        }
        Shape::Convex(h) => {
            // local search: the polygons around the support vertex in the outward direction
            // (and its neighbours) whose planes contain the witness
            let sv = h.support_index(&mul_mtv(f.mat, outward), crate::mesh::NO_HINT);
            let mut seen = [u32::MAX; MAXF];
            let mut nseen = 0;
            let mut consider = |p: u32, out: &mut Feat| {
                if seen[..nseen].contains(&p) || nseen >= MAXF {
                    return;
                }
                seen[nseen] = p;
                nseen += 1;
                let (n, d) = (&h.poly_normals[p as usize], h.poly_offsets[p as usize]);
                if (dot(n, &q) - d).abs() <= tol {
                    out.push_n(mul_mv(f.mat, n), p as usize);
                }
            };
            for &p in &h.vert_polys[sv] {
                consider(p, &mut out);
            }
            for &nb in &h.neighbors[sv] {
                for &p in &h.vert_polys[nb as usize] {
                    consider(p, &mut out);
                }
            }
            out.dim = match out.nn {
                0 | 1 => 3,
                2 => 2,
                _ => 1,
            };
            if out.nn == 2 {
                // shared edge of the two polygons
                let (pa, pb) = (&h.polys[out.ids[0]], &h.polys[out.ids[1]]);
                let mut common = [0u32; 2];
                let mut nc = 0;
                for &x in pa.iter() {
                    if nc < 2 && pb.contains(&x) {
                        common[nc] = x;
                        nc += 1;
                    }
                }
                if nc == 2 {
                    out.push_e(
                        to_world(f, &h.verts[common[0] as usize]),
                        to_world(f, &h.verts[common[1] as usize]),
                    );
                }
            } else if out.nn >= 3 {
                // vertex: the support vertex or its nearest neighbour to the witness
                let mut vi = sv;
                let mut bd = norm(&sub(&h.verts[sv], &q));
                for &nb in &h.neighbors[sv] {
                    let dd = norm(&sub(&h.verts[nb as usize], &q));
                    if dd < bd {
                        bd = dd;
                        vi = nb as usize;
                    }
                }
                for &p in &h.vert_polys[vi] {
                    let poly = &h.polys[p as usize];
                    if let Some(j) = poly.iter().position(|&x| x as usize == vi) {
                        let k = (j + 1) % poly.len();
                        out.push_e(
                            to_world(f, &h.verts[vi]),
                            to_world(f, &h.verts[poly[k] as usize]),
                        );
                    }
                }
            }
        }
        Shape::Cylinder {
            radius,
            half_length,
        } => {
            let on_cap = q[2].abs() >= half_length - tol;
            if on_cap {
                let s = if q[2] > 0.0 { 1.0 } else { -1.0 };
                out.push_n(mul_mv(f.mat, &[0.0, 0.0, s]), usize::from(s < 0.0));
                out.dim = 1;
            } else {
                out.dim = 2;
            }
            let _ = radius;
            let ax = col(f.mat, 2);
            out.edges[0] = ax;
            out.ne = 1;
        }
        Shape::Capsule { half_length, .. } => {
            let ax = col(f.mat, 2);
            let pr = dot(&sub(w, f.pos), &ax);
            out.dim = 2;
            out.push_e(
                add_scl(w, &ax, -pr - half_length),
                add_scl(w, &ax, -pr + half_length),
            );
        }
        _ => {
            out.dim = 3;
        }
    }
    out
}

/// Face polygon (world), clockwise seen from outside (MuJoCo's winding for clipping faces).
fn face_polygon(shape: &Shape, f: &GeomFrame, id: usize, out: &mut [V3; 64]) -> usize {
    match shape {
        Shape::Box { half } => {
            let (x, y, z) = (half[0], half[1], half[2]);
            let c: [[f64; 3]; 4] = match id {
                0 => [[x, y, z], [x, y, -z], [x, -y, -z], [x, -y, z]],
                1 => [[-x, y, -z], [-x, y, z], [-x, -y, z], [-x, -y, -z]],
                2 => [[-x, y, -z], [x, y, -z], [x, y, z], [-x, y, z]],
                3 => [[-x, -y, z], [x, -y, z], [x, -y, -z], [-x, -y, -z]],
                4 => [[-x, y, z], [x, y, z], [x, -y, z], [-x, -y, z]],
                _ => [[x, y, -z], [-x, y, -z], [-x, -y, -z], [x, -y, -z]],
            };
            for k in 0..4 {
                out[k] = to_world(f, &c[k]);
            }
            4
        }
        Shape::Convex(h) => {
            let poly = &h.polys[id];
            let n = poly.len().min(64);
            for k in 0..n {
                out[k] = to_world(f, &h.verts[poly[poly.len() - 1 - k] as usize]);
            }
            n
        }
        Shape::Cylinder {
            radius,
            half_length,
        } => {
            let sgn = if id == 1 { -1.0 } else { 1.0 };
            for (i, o) in out.iter_mut().enumerate().take(16) {
                let t = std::f64::consts::PI * (i as f64) / 8.0;
                let (cs, sn) = (cyl_cos(i, t), cyl_sin(i, t));
                *o = to_world(f, &[cs * radius, -sn * radius * sgn, sgn * half_length]);
            }
            16
        }
        _ => 0,
    }
}

// the reference's tabulated 16-gon (exact decimal constants)
#[expect(
    clippy::approx_constant,
    reason = "the reference's tabulated decimal constants, kept digit for digit"
)]
const COS16: [f64; 16] = [
    1.0,
    0.923879532511287,
    0.707106781186548,
    0.382683432365090,
    0.0,
    -0.382683432365090,
    -0.707106781186547,
    -0.923879532511287,
    -1.0,
    -0.923879532511287,
    -0.707106781186548,
    -0.382683432365090,
    0.0,
    0.382683432365090,
    0.707106781186547,
    0.923879532511287,
];
#[expect(
    clippy::approx_constant,
    reason = "the reference's tabulated decimal constants, kept digit for digit"
)]
const SIN16: [f64; 16] = [
    0.0,
    0.382683432365090,
    0.707106781186547,
    0.923879532511287,
    1.0,
    0.923879532511287,
    0.707106781186548,
    0.382683432365090,
    0.0,
    -0.382683432365090,
    -0.707106781186547,
    -0.923879532511287,
    -1.0,
    -0.923879532511287,
    -0.707106781186548,
    -0.382683432365090,
];
fn cyl_cos(i: usize, _t: f64) -> f64 {
    COS16[i]
}
fn cyl_sin(i: usize, _t: f64) -> f64 {
    SIN16[i]
}

/// The edge of a cylinder's side facing a face with normal `n` (MuJoCo `cylinderEdge`).
fn cylinder_edge(
    radius: f64,
    half_length: f64,
    f: &GeomFrame,
    n: &V3,
    out: &mut [V3; 64],
) -> usize {
    let ax = col(f.mat, 2);
    let proj = add_scl(n, &ax, -dot(n, &ax));
    let l = norm(&proj);
    if l < MINVAL {
        return 0;
    }
    let center = add_scl(f.pos, &proj, -radius / l);
    out[0] = add_scl(&center, &ax, -half_length);
    out[1] = add_scl(&center, &ax, half_length);
    2
}

impl Ctx<'_> {
    /// One convex pair; returns the number of contacts written.
    #[expect(
        clippy::too_many_arguments,
        reason = "two placed shapes and the pair scale"
    )]
    pub fn convex(
        &self,
        con: &mut [PreContact],
        margin: f64,
        s1: &Shape,
        g1: GeomFrame,
        s2: &Shape,
        g2: GeomFrame,
        _scale: f64,
    ) -> usize {
        let o1 = Placed {
            shape: s1,
            pos: *g1.pos,
            mat: *g1.mat,
        };
        let o2 = Placed {
            shape: s2,
            pos: *g2.pos,
            mat: *g2.mat,
        };
        let r = query_cutoff(&o1, &o2, &self.opts.convex, margin);
        // a contact unless the certified interval lies at or beyond the margin: a pair whose
        // interval reaches below it is never dropped (undecided pairs get the interval's
        // deepest end and are counted, `crate::convex::undecided_pairs`)
        if r.dist.is_nan() || r.dist - r.err >= margin {
            return 0;
        }
        let dist = if r.dist < margin {
            r.dist
        } else {
            crate::convex::note_undecided();
            r.dist - r.err
        };
        con[0] = PreContact {
            dist,
            pos: scl(&add(&r.p1, &r.p2), 0.5),
            normal: r.normal,
            tangent: [0.0; 3],
        };
        let maxc = max_contacts(s1, s2);
        if maxc <= 1 || !self.opts.multiccd {
            return 1;
        }
        let scale = s1.rbound().max(s2.rbound()).max(1e-6);
        let n = self.multicontact(
            con, margin, s1, &g1, s2, &g2, &r.p1, &r.p2, &r.normal, maxc, scale,
        );
        n.max(1)
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "the reference's multicontact signature"
    )]
    fn multicontact(
        &self,
        con: &mut [PreContact],
        margin: f64,
        s1: &Shape,
        g1: &GeomFrame,
        s2: &Shape,
        g2: &GeomFrame,
        x1: &V3,
        x2: &V3,
        nrm: &V3,
        nconmax: usize,
        scale: f64,
    ) -> usize {
        let mut f1 = features(s1, g1, x1, scale, nrm);
        let mut f2 = features(s2, g2, x2, scale, &scl(nrm, -1.0));
        // aligned faces: obj1 faces towards obj2, obj2 faces towards obj1
        let mut best = -FACE_TOL;
        let mut res: Option<(usize, usize)> = None;
        for i in 0..f1.nn {
            if dot(&f1.normals[i], nrm) <= EDGE_TOL {
                continue;
            }
            for j in 0..f2.nn {
                if dot(&f2.normals[j], nrm) >= -EDGE_TOL {
                    continue;
                }
                let t = dot(&f1.normals[i], &f2.normals[j]);
                if t < best {
                    best = t;
                    res = Some((i, j));
                }
            }
        }
        let mut edgecon1 = false;
        let mut edgecon2 = false;
        if res.is_none() {
            let mut order = [1, 2];
            if (f2.dim < f1.dim || f2.nn == 0) && f2.dim < 3 && f1.nn > 0 {
                order = [2, 1];
            }
            for k in order {
                if k == 1 && f1.dim < 3 && f2.nn > 0 {
                    if let Some((e, fi)) = aligned_face_edge(&f1, &f2, nrm, -1.0) {
                        res = Some((e, fi));
                        edgecon1 = true;
                        break;
                    }
                } else if k == 2 && f2.dim < 3 && f1.nn > 0 {
                    if let Some((e, fi)) = aligned_face_edge(&f2, &f1, nrm, 1.0) {
                        res = Some((e, fi));
                        edgecon2 = true;
                        break;
                    }
                }
            }
            if !edgecon1 && !edgecon2 {
                // The witness points can sit on a vertex or edge of two exactly level faces
                // (a box-like mesh foot on a mesh floor), where the features found from them
                // miss the faces. Faces facing the other shape within MuJoCo's tolerance
                // (supporting faces along the contact normal) are the faces in contact.
                match (
                    aligned_face(s1, g1, nrm),
                    aligned_face(s2, g2, &scl(nrm, -1.0)),
                ) {
                    (Some((n1, id1)), Some((n2, id2))) => {
                        let mut a = Feat::new();
                        a.push_n(n1, id1);
                        let mut b = Feat::new();
                        b.push_n(n2, id2);
                        f1 = a;
                        f2 = b;
                        res = Some((0, 0));
                    }
                    _ => return 1,
                }
            }
        }
        let Some((i, j)) = res else { return 1 };
        let mut face1 = [[0.0; 3]; 64];
        let mut face2 = [[0.0; 3]; 64];
        let nf1;
        let nf2;
        if edgecon1 {
            nf1 = match s1 {
                Shape::Cylinder {
                    radius,
                    half_length,
                } => cylinder_edge(*radius, *half_length, g1, &f2.normals[j], &mut face1),
                _ => {
                    face1[0] = f1.estart[i];
                    face1[1] = f1.eend[i];
                    2
                }
            };
            if nf1 == 0 {
                return 1;
            }
        } else {
            let ind = if edgecon2 { f1.ids[j] } else { f1.ids[i] };
            nf1 = face_polygon(s1, g1, ind, &mut face1);
        }
        if edgecon2 {
            nf2 = match s2 {
                Shape::Cylinder {
                    radius,
                    half_length,
                } => cylinder_edge(*radius, *half_length, g2, &f1.normals[j], &mut face2),
                _ => {
                    face2[0] = f2.estart[i];
                    face2[1] = f2.eend[i];
                    2
                }
            };
            if nf2 == 0 {
                return 1;
            }
        } else {
            nf2 = face_polygon(s2, g2, f2.ids[j], &mut face2);
        }
        let mut px = [[0.0; 3]; 8];
        let mut qx = [[0.0; 3]; 8];
        let mut dd = [0.0; 8];
        let (nx, normal, swap) = if edgecon1 {
            let n2 = f2.normals[j];
            let dir = scl(&n2, -1.0);
            let nx = polygon_clip(
                &mut px,
                &mut qx,
                &mut dd,
                nconmax,
                &face2[..nf2],
                &face1[..nf1],
                &n2,
                &dir,
                margin,
            );
            (nx, dir, true)
        } else if edgecon2 {
            let n1 = f1.normals[j];
            let dir = scl(&n1, -1.0);
            let nx = polygon_clip(
                &mut px,
                &mut qx,
                &mut dd,
                nconmax,
                &face1[..nf1],
                &face2[..nf2],
                &n1,
                &dir,
                margin,
            );
            (nx, n1, false)
        } else {
            let n1 = f1.normals[i];
            let n2 = f2.normals[j];
            let nx = polygon_clip(
                &mut px,
                &mut qx,
                &mut dd,
                nconmax,
                &face1[..nf1],
                &face2[..nf2],
                &n1,
                &n2,
                margin,
            );
            (nx, scl(&n2, -1.0), false)
        };
        if nx == 0 {
            return 1;
        }
        let _ = swap;
        for k in 0..nx {
            con[k] = PreContact {
                dist: dd[k],
                pos: scl(&add(&px[k], &qx[k]), 0.5),
                normal,
                tangent: [0.0; 3],
            };
        }
        nx
    }
}

/// The face of a polytope (box, hull, cylinder cap) whose outward normal is within MuJoCo's
/// face tolerance of `dir` (world): its world normal and face id; for hulls, among the
/// polygons at the support vertex along `dir`.
fn aligned_face(shape: &Shape, f: &GeomFrame, dir: &V3) -> Option<(V3, usize)> {
    let d = mul_mtv(f.mat, dir);
    match shape {
        Shape::Box { .. } => {
            let k = (0..3).max_by(|&a, &b| d[a].abs().total_cmp(&d[b].abs()))?;
            if d[k].abs() < FACE_TOL {
                return None;
            }
            let mut n = [0.0; 3];
            n[k] = d[k].signum();
            Some((mul_mv(f.mat, &n), 2 * k + usize::from(d[k] < 0.0)))
        }
        Shape::Convex(h) => {
            let sv = h.support_index(&d, crate::mesh::NO_HINT);
            let mut best = (f64::NEG_INFINITY, usize::MAX);
            for &p in &h.vert_polys[sv] {
                let c = dot(&h.poly_normals[p as usize], &d);
                if c > best.0 {
                    best = (c, p as usize);
                }
            }
            (best.0 >= FACE_TOL).then(|| (mul_mv(f.mat, &h.poly_normals[best.1]), best.1))
        }
        Shape::Cylinder { .. } => (d[2].abs() >= FACE_TOL).then(|| {
            (
                mul_mv(f.mat, &[0.0, 0.0, d[2].signum()]),
                usize::from(d[2] < 0.0),
            )
        }),
        _ => None,
    }
}

/// MuJoCo's `alignedFaceEdge` with the edges of `fe` and the faces of `ff`; `sgn` selects the
/// faces facing the other object (`sgn·n·nrm > 0`).
fn aligned_face_edge(fe: &Feat, ff: &Feat, nrm: &V3, sgn: f64) -> Option<(usize, usize)> {
    for i in 0..ff.nn {
        if sgn * dot(&ff.normals[i], nrm) <= MINVAL {
            continue;
        }
        for j in 0..fe.ne {
            if dot(&fe.edges[j], &ff.normals[i]).abs() < EDGE_TOL {
                return Some((j, i));
            }
        }
    }
    None
}

/// MuJoCo's maximum contacts per convex pair (`maxContacts` with multiccd on).
pub fn max_contacts(s1: &Shape, s2: &Shape) -> usize {
    let face = |s: &Shape| {
        matches!(
            s,
            Shape::Box { .. } | Shape::Convex(_) | Shape::Cylinder { .. }
        )
    };
    let edge = |s: &Shape| matches!(s, Shape::Capsule { .. });
    if matches!(s1, Shape::Box { .. }) && matches!(s2, Shape::Box { .. }) {
        return 8;
    }
    if face(s1) && face(s2) {
        4
    } else if (edge(s1) && face(s2)) || (face(s1) && edge(s2)) || (edge(s1) && edge(s2)) {
        2
    } else {
        1
    }
}

/// MuJoCo's `polygonClip`: clip `clipped` by the side planes of `clipper` (clockwise, normal
/// `n`), keep vertices within `margin` of the clipper plane, reduce to `nconmax`; witnesses
/// `x1` on the clipper plane, `x2 = x1 − dir·dist`.
#[expect(
    clippy::too_many_arguments,
    reason = "the reference's polygonClip signature"
)]
fn polygon_clip(
    x1: &mut [V3; 8],
    x2: &mut [V3; 8],
    dist: &mut [f64; 8],
    nconmax: usize,
    clipper: &[V3],
    clipped: &[V3],
    n: &V3,
    dir: &V3,
    margin: f64,
) -> usize {
    let nf1 = clipper.len();
    if nf1 != 0 && nf1 < 3 {
        return 0;
    }
    let mut pn = [[0.0; 3]; 64];
    for i in 0..nf1 {
        let a = clipper[i];
        let b = clipper[(i + 1) % nf1];
        let v3 = add(&a, n);
        let mut r = cross(&sub(&b, &a), &sub(&v3, &a));
        normalize(&mut r);
        pn[i] = r;
    }
    CLIP.with(|c| {
        let (poly, clip) = &mut *c.borrow_mut();
        polygon_clip_in(
            x1, x2, dist, nconmax, clipper, clipped, n, dir, margin, &pn, poly, clip,
        )
    })
}

thread_local! {
    static CLIP: std::cell::RefCell<(Vec<V3>, Vec<V3>)> =
        std::cell::RefCell::new((vec![[0.0; 3]; CLIPMAX], vec![[0.0; 3]; CLIPMAX]));
}
const CLIPMAX: usize = 160;

#[expect(
    clippy::too_many_arguments,
    reason = "the reference's polygonClip signature, plus buffers"
)]
fn polygon_clip_in(
    x1: &mut [V3; 8],
    x2: &mut [V3; 8],
    dist: &mut [f64; 8],
    nconmax: usize,
    clipper: &[V3],
    clipped: &[V3],
    n: &V3,
    dir: &V3,
    margin: f64,
    pn: &[V3; 64],
    poly_buf: &mut Vec<V3>,
    clip_buf: &mut Vec<V3>,
) -> usize {
    let nf1 = clipper.len();
    let (mut poly, mut clip) = (std::mem::take(poly_buf), std::mem::take(clip_buf));
    let r = clip_core(
        x1, x2, dist, nconmax, clipper, clipped, n, dir, margin, pn, nf1, &mut poly, &mut clip,
    );
    *poly_buf = poly;
    *clip_buf = clip;
    r
}

#[expect(
    clippy::too_many_arguments,
    reason = "the reference's polygonClip body"
)]
fn clip_core(
    x1: &mut [V3; 8],
    x2: &mut [V3; 8],
    dist: &mut [f64; 8],
    nconmax: usize,
    clipper: &[V3],
    clipped: &[V3],
    n: &V3,
    dir: &V3,
    margin: f64,
    pn: &[V3; 64],
    nf1: usize,
    poly: &mut Vec<V3>,
    clip: &mut Vec<V3>,
) -> usize {
    let mut np = clipped.len();
    poly[..np].copy_from_slice(clipped);
    for e in 0..nf1 {
        let mut nc = 0;
        let a = clipper[e];
        let half = |p: &V3| dot(&sub(p, &a), &pn[e]) > -MINVAL;
        for i in 0..np {
            let p = poly[i];
            let q = if i + 1 < np { poly[i + 1] } else { poly[0] };
            let (in1, in2) = (half(&p), half(&q));
            if !in1 && !in2 {
                continue;
            }
            if in1 && in2 {
                if nc < 160 {
                    clip[nc] = q;
                    nc += 1;
                }
                continue;
            }
            let dp = dot(&sub(&p, &a), &pn[e]);
            let dq = dot(&sub(&q, &a), &pn[e]);
            let den = dp - dq;
            if den != 0.0 {
                let t = dp / den;
                if (0.0..=1.0).contains(&t) && nc < 160 {
                    clip[nc] = add_scl(&p, &sub(&q, &p), t);
                    nc += 1;
                }
            }
            if in2 && nc < 160 {
                clip[nc] = q;
                nc += 1;
            }
        }
        std::mem::swap(poly, clip);
        np = nc;
    }
    let f0 = if nf1 > 0 { clipper[0] } else { [0.0; 3] };
    let mut m = 0;
    for i in 0..np {
        if dot(&sub(&poly[i], &f0), n) <= margin {
            poly[m] = poly[i];
            m += 1;
        }
    }
    let np = m;
    if np < 1 {
        return 0;
    }
    let wit = |v: &V3, w1: &mut V3, w2: &mut V3| -> f64 {
        let d = sub(v, &f0);
        *w1 = add_scl(v, n, -dot(&d, n));
        let dd = dot(&sub(w1, v), dir);
        *w2 = add_scl(w1, dir, -dd);
        dd
    };
    if nconmax < 5 && np > 4 {
        let mut idx = [0usize; 4];
        hull4(&mut idx, &poly[..np]);
        for i in 0..4 {
            dist[i] = wit(&poly[idx[i]], &mut x1[i], &mut x2[i]);
        }
        return 4;
    }
    if clipped.len() == 2 && np > 2 {
        let (mut b1, mut b2) = (0, 1);
        let mut d = 0.0;
        for i in 0..np {
            for j in i + 1..np {
                let df = sub(&poly[j], &poly[i]);
                let d2 = dot(&df, &df);
                if d2 > d {
                    d = d2;
                    b1 = i;
                    b2 = j;
                }
            }
        }
        dist[0] = wit(&poly[b1], &mut x1[0], &mut x2[0]);
        dist[1] = wit(&poly[b2], &mut x1[1], &mut x2[1]);
        return 2;
    }
    let np = np.min(nconmax).min(8);
    for i in 0..np {
        dist[i] = wit(&poly[i], &mut x1[i], &mut x2[i]);
    }
    np
}

/// Rotation helper used by tests.
pub fn rot_about(axis: &V3, angle: f64) -> M3 {
    crate::math::quat2mat(&crate::math::axis_angle_quat(axis, angle))
}
