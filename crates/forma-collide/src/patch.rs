//! Patch manifolds: contact points that span the true contact region (opt-in).
//!
//! MuJoCo's manifolds (the default here, reproduced exactly) are one point for smooth
//! contacts and vertex/edge points for polytopes. Under rigid contact, normal forces at a set
//! of points can only produce a centre of pressure inside the convex hull of those points, so
//! a one-point manifold cannot carry a tilting moment that the real contact patch carries.
//!
//! [`ManifoldMode::Patch`] replaces the manifold of a penetrating pair by [`PATCH_POINTS`]
//! points on the boundary of the patch: the projection of the intersection of the two solids
//! onto the contact plane (the plane through the deepest contact, normal to its normal). The
//! projection is the super-level set `{q : overlap(q) > 0}` of the overlap length of the line
//! through `q` along the normal, which is concave for convex solids, so along each of
//! [`PATCH_POINTS`] equally spaced in-plane directions from the deepest contact it crosses
//! zero once; the crossing is found by bisection to `PATCH_REL_TOL` of the support extent.
//! Each point is placed midway between the two surfaces on its line; its `dist` is minus the
//! overlap half-way back to the centre along its direction (the boundary itself has overlap
//! 0). Direction 0 is the contact frame's first tangent, so the points move continuously with
//! the pose (no reselection, no flicker from the point choice).

use crate::contact::PreContact;
use crate::math::{add, add_scl, dot, make_frame, mul_mtv, mul_mv, scl, sub, M3, V3};
use crate::mesh::NO_HINT;
use crate::query::ray_shape;
use crate::shape::{support_local, Shape};

/// How a pair's contact set is built.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ManifoldMode {
    /// MuJoCo 4.1's manifolds, reproduced exactly.
    Reference,
    /// Points spanning the contact patch of penetrating pairs (see the module docs).
    Patch,
    /// Closed-form patch manifolds ([`crate::exact`]) for boxes, capsules, cylinders and
    /// convex meshes on planes and for box–box, box–mesh and mesh–mesh pairs; the reference
    /// manifold for every other pair (default).
    #[default]
    Auto,
}

/// Number of boundary points of a patch manifold.
pub const PATCH_POINTS: usize = 16;
/// Bisection tolerance, relative to the distance from the centre to the boundary.
pub const PATCH_REL_TOL: f64 = 1e-7;
/// Centring passes (the first starts at the deepest contact).
pub const PATCH_PASSES: usize = 4;

/// Interval of the line `o + t n` inside a placed shape (a plane: the half-space below it).
pub(crate) fn interval(
    s: &Shape,
    pos: &V3,
    mat: &M3,
    o: &V3,
    n: &V3,
    far: f64,
) -> Option<(f64, f64)> {
    if let Shape::Plane = s {
        let z = [mat[2], mat[5], mat[8]];
        let dn = dot(&z, n);
        let h = dot(&z, &sub(o, pos));
        if dn.abs() < 1e-15 {
            return if h <= 0.0 { Some((-far, far)) } else { None };
        }
        let t = -h / dn;
        return Some(if dn > 0.0 { (-far, t) } else { (t, far) });
    }
    // start each ray just outside the shape's bounding sphere, not `far` away: the ray
    // quadratics lose digits with the start distance
    let r = s.rbound() * (1.0 + 1e-9) + 1e-300;
    let tc = dot(n, &sub(pos, o));
    let a = add_scl(o, n, tc - r);
    let b = add_scl(o, n, tc + r);
    let (t_in, _) = ray_shape(s, pos, mat, &a, n, 2.0 * r)?;
    let (t_out, _) = ray_shape(s, pos, mat, &b, &scl(n, -1.0), 2.0 * r)?;
    Some((tc - r + t_in, tc + r - t_out))
}

/// Largest `u·x` over a placed shape (infinite for a plane).
fn support_extent(s: &Shape, pos: &V3, mat: &M3, u: &V3) -> f64 {
    if let Shape::Plane = s {
        return f64::INFINITY;
    }
    let (lp, _) = support_local(s, &mul_mtv(mat, u), NO_HINT);
    dot(&add(&mul_mv(mat, &lp), pos), u)
}

struct Pair<'a> {
    s1: &'a Shape,
    p1: &'a V3,
    m1: &'a M3,
    s2: &'a Shape,
    p2: &'a V3,
    m2: &'a M3,
    n: V3,
    far: f64,
}

fn direction2(j: usize) -> [f64; 2] {
    let ang = 2.0 * std::f64::consts::PI * j as f64 / PATCH_POINTS as f64;
    [ang.cos(), ang.sin()]
}

impl Pair<'_> {
    /// Distance from `centre` (inside the patch) to the patch boundary along the in-plane
    /// unit direction `u`, to `tol` relative, and the overlap interval just inside it.
    /// `guess` (> 0) is a likely boundary distance used to bracket the root. Where both
    /// lines meet their solids the signed overlap is concave along the ray, so the root is
    /// found by false position with the Illinois modification; where a line misses a solid
    /// the step falls back to bisection.
    #[expect(clippy::too_many_arguments, reason = "two placed shapes and a ray")]
    fn boundary(
        &self,
        s1: &Shape,
        p1: &V3,
        m1: &M3,
        s2: &Shape,
        p2: &V3,
        m2: &M3,
        centre: &V3,
        u: &V3,
        guess: f64,
        tol: f64,
    ) -> (f64, (f64, f64)) {
        let ou = dot(centre, u);
        let smax = (support_extent(s1, p1, m1, u).min(support_extent(s2, p2, m2, u)) - ou).max(0.0);
        let Some(mut inside) = self.signed(centre).filter(|iv| iv.1 > iv.0) else {
            return (0.0, (0.0, 0.0));
        };
        let (mut lo, mut flo) = (0.0, inside.1 - inside.0);
        let (mut hi, mut fhi): (f64, Option<f64>);
        let g = guess.min(smax);
        let probe = self.signed(&add_scl(centre, u, g));
        match probe {
            Some(iv) if iv.1 > iv.0 => {
                lo = g;
                flo = iv.1 - iv.0;
                inside = iv;
                if g >= smax {
                    // the support extent is itself in the patch (touching faces)
                    return (smax, iv);
                }
                hi = smax;
                let far_end = self.signed(&add_scl(centre, u, smax));
                if let Some(iv) = far_end.filter(|iv| iv.1 > iv.0) {
                    return (smax, iv);
                }
                fhi = far_end.map(|iv| iv.1 - iv.0);
            }
            other => {
                hi = g;
                fhi = other.map(|iv| iv.1 - iv.0);
            }
        }
        let mut side = 0i8;
        while hi - lo > tol * hi && hi > 1e-300 {
            let x = match fhi {
                Some(fh) if fh < flo => {
                    let x = hi - fh * (hi - lo) / (fh - flo);
                    if x > lo && x < hi {
                        x
                    } else {
                        0.5 * (lo + hi)
                    }
                }
                _ => 0.5 * (lo + hi),
            };
            match self.signed(&add_scl(centre, u, x)) {
                Some(iv) if iv.1 > iv.0 => {
                    lo = x;
                    flo = iv.1 - iv.0;
                    inside = iv;
                    if side == 1 {
                        fhi = fhi.map(|f| 0.5 * f);
                    }
                    side = 1;
                }
                other => {
                    hi = x;
                    fhi = other.map(|iv| iv.1 - iv.0);
                    if side == -1 {
                        flo *= 0.5;
                    }
                    side = -1;
                }
            }
            // a root located to rounding: stop
            if fhi.is_some_and(|f| f > -1e-15 * self.far) && flo < 1e-15 * self.far {
                break;
            }
        }
        (lo, inside)
    }

    /// Signed overlap interval of the line through `q` (`None`: a line misses a solid).
    fn signed(&self, q: &V3) -> Option<(f64, f64)> {
        let a = interval(self.s1, self.p1, self.m1, q, &self.n, self.far)?;
        let b = interval(self.s2, self.p2, self.m2, q, &self.n, self.far)?;
        Some((a.0.max(b.0), a.1.min(b.1)))
    }

    /// Overlap interval of the line through `q` (`None`: no overlap).
    fn overlap(&self, q: &V3) -> Option<(f64, f64)> {
        self.signed(q).filter(|iv| iv.1 > iv.0)
    }
}

/// A point of the contact plane inside the patch. The deepest contact is often a vertex of
/// the patch (its normal line only touches a vertex of a polytope) and switches between the
/// corners of a face contact under small pose changes, so the centroid of the manifold is
/// tried first, then the deepest contact, then points moved from the deepest contact towards each shape's
/// centre (projected on the plane): a convex solid lies in its tangent cone at the vertex, so
/// small steps along such a direction enter the patch.
fn interior_start(
    pr: &Pair<'_>,
    con: &[PreContact],
    n: usize,
    c: &PreContact,
    centres: [(&Shape, &V3); 2],
) -> Option<V3> {
    let c = *c;
    // the manifold centroid first: it moves continuously with the pose when the deepest
    // point switches between the corners of a face contact
    if n > 1 {
        let mut m = [0.0; 3];
        for k in con.iter().take(n) {
            m = add_scl(&m, &k.pos, 1.0 / n as f64);
        }
        let m = add_scl(&m, &c.normal, -dot(&sub(&m, &c.pos), &c.normal));
        if pr.overlap(&m).is_some() {
            return Some(m);
        }
    }
    if pr.overlap(&c.pos).is_some() {
        return Some(c.pos);
    }
    for k in std::iter::once(&c).chain(con.iter().take(n)) {
        let base = add_scl(&k.pos, &c.normal, -dot(&sub(&k.pos, &c.pos), &c.normal));
        for (s, p) in centres {
            if let Shape::Plane = s {
                continue;
            }
            let d = sub(p, &base);
            let d = add_scl(&d, &c.normal, -dot(&d, &c.normal));
            let mut e = 0.5;
            for _ in 0..48 {
                let q = add_scl(&base, &d, e);
                if pr.overlap(&q).is_some() {
                    return Some(q);
                }
                e *= 0.5;
            }
        }
    }
    None
}

/// Replace the `n` contacts in `con` (a penetrating pair's manifold, normals from shape 1 to
/// shape 2) by a patch manifold; returns the new count. Pairs that do not penetrate, or
/// whose patch is degenerate, are left unchanged. `con` must hold [`PATCH_POINTS`] entries.
#[expect(
    clippy::too_many_arguments,
    reason = "two placed shapes and a manifold"
)]
pub fn patch_manifold(
    con: &mut [PreContact],
    n: usize,
    s1: &Shape,
    p1: &V3,
    m1: &M3,
    s2: &Shape,
    p2: &V3,
    m2: &M3,
) -> usize {
    if n == 0 || con.len() < n + PATCH_POINTS {
        return n;
    }
    let mut k = 0;
    for i in 1..n {
        if con[i].dist < con[k].dist {
            k = i;
        }
    }
    let c = con[k];
    if c.dist.is_nan() || c.dist >= 0.0 {
        return n;
    }
    // every line through the patch meets the solids within `reach` of the deepest contact
    let fin = |s: &Shape, p: &V3| match s {
        Shape::Plane => 0.0,
        _ => s.rbound() + crate::math::norm(&sub(&c.pos, p)),
    };
    let reach = fin(s1, p1).max(fin(s2, p2));
    let pr = Pair {
        s1,
        p1,
        m1,
        s2,
        p2,
        m2,
        n: c.normal,
        far: 4.0 * reach + 1.0,
    };
    let Some(start) = interior_start(&pr, con, n, &c, [(s1, p1), (s2, p2)]) else {
        return n;
    };
    let mut frame = [0.0; 9];
    frame[0..3].copy_from_slice(&c.normal);
    frame[3..6].copy_from_slice(&c.tangent);
    make_frame(&mut frame);
    let t1 = [frame[3], frame[4], frame[5]];
    let t2 = [frame[6], frame[7], frame[8]];
    // pass 1 casts isotropic rays from the deepest contact (a vertex of polytope patches: on
    // the boundary); pass 2 from the centroid of the boundary points found (inside the
    // patch); later passes from the centroid along `C^(1/2) e_j`, where `C` is the second
    // moment of the previous boundary points: in coordinates where the patch is round the
    // rays are uniform, so the tips of sliver patches are reached. The map is continuous in
    // the pose (no eigenvector choice), and so are the points.
    let mut centre = start;
    let mut found = [(0.0, (0.0, 0.0)); PATCH_POINTS];
    let mut dirs = [[0.0; 3]; PATCH_POINTS];
    let mut affine = [1.0, 0.0, 1.0];
    let mut extent: f64 = 0.0;
    let mut guess = f64::INFINITY;
    for pass in 0..PATCH_PASSES {
        let last = pass + 1 == PATCH_PASSES;
        // early passes only place the centre and the affine map: half the rays, coarse
        let (step, tol) = if last { (1, PATCH_REL_TOL) } else { (2, 1e-6) };
        let prev = extent;
        extent = 0.0;
        let mut pts = [[0.0f64; 2]; PATCH_POINTS];
        let mut cnt = 0;
        for j in (0..PATCH_POINTS).step_by(step) {
            let e = direction2(j);
            let d = [
                affine[0] * e[0] + affine[1] * e[1],
                affine[1] * e[0] + affine[2] * e[1],
            ];
            let l = (d[0] * d[0] + d[1] * d[1]).sqrt();
            let u = add(&scl(&t1, d[0] / l), &scl(&t2, d[1] / l));
            dirs[j] = u;
            if pass > 0 {
                guess = 2.0 * prev;
            }
            let f = pr.boundary(s1, p1, m1, s2, p2, m2, &centre, &u, guess, tol);
            found[j] = f;
            extent = extent.max(f.0);
            pts[cnt] = [f.0 * d[0] / l, f.0 * d[1] / l];
            cnt += 1;
        }
        let pts = &pts[..cnt];
        if pass + 1 == PATCH_PASSES {
            break;
        }
        // area centroid of the polygon of boundary points (in ray order, star-shaped around
        // the centre): nearly independent of where the rays started, unlike the vertex mean,
        // so the final points do not inherit jumps of the start point
        let (mut ar, mut cx, mut cy) = (0.0, 0.0, 0.0);
        for i in 0..cnt {
            let (a, b) = (pts[i], pts[(i + 1) % cnt]);
            let cr = a[0] * b[1] - a[1] * b[0];
            ar += cr;
            cx += (a[0] + b[0]) * cr;
            cy += (a[1] + b[1]) * cr;
        }
        let m = if ar.abs() > 1e-30 * extent * extent && ar.is_finite() {
            [cx / (3.0 * ar), cy / (3.0 * ar)]
        } else {
            let v = pts
                .iter()
                .fold([0.0, 0.0], |a, q| [a[0] + q[0], a[1] + q[1]]);
            [v[0] / cnt as f64, v[1] / cnt as f64]
        };
        let next = add(&centre, &add(&scl(&t1, m[0]), &scl(&t2, m[1])));
        if pr.overlap(&next).is_none() {
            break;
        }
        centre = next;
        if pass >= 1 {
            let (mut ca, mut cb, mut cc) = (0.0, 0.0, 0.0);
            for q in pts {
                let (x, y) = (q[0] - m[0], q[1] - m[1]);
                ca += x * x;
                cb += x * y;
                cc += y * y;
            }
            // regularise collinear point sets
            let tr = ca + cc;
            if tr.is_nan() || tr <= 0.0 {
                break;
            }
            ca += 1e-6 * tr;
            cc += 1e-6 * tr;
            let det = (ca * cc - cb * cb).max(0.0);
            let sd = det.sqrt();
            let t = (ca + cc + 2.0 * sd).sqrt();
            affine = [(ca + sd) / t, cb / t, (cc + sd) / t];
        }
    }
    let mut out = [PreContact::default(); PATCH_POINTS];
    for (j, slot) in out.iter_mut().enumerate() {
        let u = dirs[j];
        let (s, inside) = found[j];
        let q = add_scl(&centre, &u, s);
        // the normal offset is taken 1e-3 of the way back from the boundary: right at the rim
        // of a face contact the line can leave a solid through a side face, which makes the
        // interval (not the patch) jump under tiny tilts
        let inside = pr
            .overlap(&add_scl(&centre, &u, s * (1.0 - 1e-3)))
            .unwrap_or(inside);
        let half = pr
            .overlap(&add_scl(&centre, &u, 0.5 * s))
            .map_or(0.0, |iv| iv.1 - iv.0);
        *slot = PreContact {
            dist: -half,
            pos: add_scl(&q, &c.normal, 0.5 * (inside.0 + inside.1)),
            normal: c.normal,
            tangent: c.tangent,
        };
    }
    // a patch below the bisection resolution is a point contact: keep the reference manifold
    let scale = s1.rbound().min(s2.rbound());
    if extent.is_nan() || extent <= 1e-9 * scale {
        return n;
    }
    // keep the reference points that lie in the patch (polytope vertices: the corners of
    // sliver patches); a point on the boundary is tested 1e-6 of the extent inwards
    let mut kept = 0;
    for i in 0..n {
        let k = con[i];
        let q = add_scl(&k.pos, &c.normal, -dot(&sub(&k.pos, &centre), &c.normal));
        let to_c = sub(&centre, &q);
        let l = crate::math::norm(&to_c);
        let q2 = if l > 0.0 {
            add_scl(&q, &to_c, 1e-6 * extent / l)
        } else {
            q
        };
        if pr.overlap(&q).is_some() || pr.overlap(&q2).is_some() {
            con[kept] = k;
            kept += 1;
        }
    }
    con[kept..kept + PATCH_POINTS].copy_from_slice(&out);
    kept + PATCH_POINTS
}
