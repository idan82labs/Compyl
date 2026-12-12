//! A minimal reference narrowphase: plane, sphere, capsule and box pairs, so that this crate's
//! contact tests run without the collision layer.
//!
//! **Test and reference implementation only — not a production collision path.** Production
//! contacts come from the collision layer (`forma-collide`), which implements
//! [`ContactSource`] with MuJoCo-identical candidate pairs and manifolds. This one follows
//! MuJoCo 4.1.0 where it is simple to:
//! - the pair filter, and parameter mixing at the default `solmix`/`fricmix`;
//! - margins and gaps: the pair's are the sums of the geoms'; points are generated up to
//!   `margin + gap` and are active below `margin` (`includemargin`). Points at or beyond
//!   `margin` (`dist = 0` at zero margin included) are kept, marked `exclude`, as MuJoCo keeps
//!   them;
//! - geom order and `mju_makeFrame`;
//! - the plane–sphere/capsule/box/cylinder (`mjc_PlaneCylinder`, up to 4 points),
//!   sphere–sphere and sphere–capsule manifolds;
//! - box–box: `mjraw_BoxBox` statement for statement (separating axes over faces and edges,
//!   one edge–edge point or the clipped incident face, up to 8 points). It matches MuJoCo's
//!   point list to 2e-15 (`tests/contact_sets.rs`).
//!
//! It is deliberately simpler elsewhere:
//! - capsule–capsule gives one point (MuJoCo gives two for near-parallel axes);
//! - there are no explicit pairs and no `solmix = series`;
//! - there are no ellipsoid, mesh or height-field geoms, and no capsule–box, sphere–box,
//!   sphere/capsule/box/cylinder–cylinder pairs (MuJoCo's `mjc_SphereBox`, `mjc_CapsuleBox`,
//!   `mjc_SphereCylinder` and its general convex path).
//!
//! Anything outside that fails loudly ([`DynError::Unsupported`]) instead of being skipped.

use super::{Contact, ContactKey, ContactSource};
use crate::geom::GeomType;
use crate::math::{self, add3, cross, dot3, mat_mul, mat_vec, scl3, sub3, M3, V3};
use crate::model::{FRICMIX_GEOMETRIC, FRICMIX_MAX, FRICMIX_MIN, SOLMIX_AVERAGE};
use crate::{Data, DynError, Model};

/// MuJoCo's `mjMINMU`.
const MINMU: f64 = 1e-5;

/// The reference narrowphase (stateless apart from scratch).
#[derive(Clone, Debug, Default)]
pub struct ReferenceContacts {
    xpos: Vec<V3>,
    xmat: Vec<M3>,
    pre: Vec<Pre>,
}

#[derive(Clone, Debug)]
struct Pre {
    pos: V3,
    normal: V3,
    tangent: V3,
    dist: f64,
}

impl ContactSource for ReferenceContacts {
    fn contacts(&mut self, m: &Model, d: &Data, out: &mut Vec<Contact>) -> Result<(), DynError> {
        out.clear();
        if !m.contact_pairs.is_empty() {
            return Err(DynError::Unsupported(
                "reference narrowphase: explicit <pair> contacts".into(),
            ));
        }
        if m.opt.solmix != SOLMIX_AVERAGE {
            return Err(DynError::Unsupported(
                "reference narrowphase: solmix other than average".into(),
            ));
        }
        let ng = m.geoms.len();
        self.xpos.resize(ng, [0.0; 3]);
        self.xmat.resize(ng, [0.0; 9]);
        for (i, g) in m.geoms.iter().enumerate() {
            let b = g.body;
            self.xpos[i] = add3(&d.xpos[b], &mat_vec(&d.xmat[b], &g.pos));
            self.xmat[i] = mat_mul(&d.xmat[b], &math::quat2mat(&g.quat));
        }
        let weld = |mut b: usize| {
            while b != 0 && m.bodies[b].jntnum == 0 {
                b = m.bodies[b].parent;
            }
            b
        };
        let mut pre = std::mem::take(&mut self.pre);
        for g1 in 0..ng {
            for g2 in g1 + 1..ng {
                let (a, b) = (&m.geoms[g1], &m.geoms[g2]);
                if (a.contype & b.conaffinity) == 0 && (b.contype & a.conaffinity) == 0 {
                    continue;
                }
                let (w1, w2) = (weld(a.body), weld(b.body));
                if w1 == w2 {
                    continue;
                }
                if !m.opt.disable.filterparent && w1 != 0 && w2 != 0 {
                    let (p1, p2) = (weld(m.bodies[w1].parent), weld(m.bodies[w2].parent));
                    if w1 == p2 || w2 == p1 {
                        continue;
                    }
                }
                let (lo, hi) = (a.body.min(b.body), a.body.max(b.body));
                if m.contact_excludes
                    .iter()
                    .any(|e| e.body1 == lo && e.body2 == hi)
                {
                    continue;
                }
                // MuJoCo 4.1 (`getMargin`, `getGap`): the pair's margin and gap are the sums
                // of the geoms'; contacts are generated up to `margin + gap` and active below
                // `margin` (`includemargin`)
                let margin = a.margin + b.margin;
                let gap = a.gap + b.gap;
                let detect = margin + gap;
                // MuJoCo order: smaller type first; equal types keep (g1, g2)
                let (i, j) = if (a.gtype as u8) <= (b.gtype as u8) {
                    (g1, g2)
                } else {
                    (g2, g1)
                };
                // bounding-sphere rejection (planes are unbounded)
                let (ri, rj) = (self.rbound(m, i), self.rbound(m, j));
                if ri.is_finite() && rj.is_finite() {
                    let dd = sub3(&self.xpos[i], &self.xpos[j]);
                    if math::norm3(&dd) > ri + rj + detect {
                        continue;
                    }
                }
                pre.clear();
                if let Err(err) = self.collide(m, i, j, detect, &mut pre) {
                    self.pre = pre;
                    return Err(err);
                }
                if pre.is_empty() {
                    continue;
                }
                let (condim, friction, solref, solimp) = mix(m, i, j);
                // every point the pair routine returns is kept (MuJoCo keeps `dist` up to
                // `margin + gap`, the points at or beyond `margin` as excluded)
                for (slot, p) in pre.iter().enumerate() {
                    let mut frame = [0.0; 9];
                    frame[..3].copy_from_slice(&p.normal);
                    frame[3..6].copy_from_slice(&p.tangent);
                    make_frame(&mut frame);
                    out.push(Contact {
                        geom: [i, j],
                        pos: p.pos,
                        frame,
                        dist: p.dist,
                        includemargin: margin,
                        dim: condim,
                        friction,
                        solref,
                        solreffriction: [0.0, 0.0],
                        solimp,
                        exclude: p.dist >= margin,
                        pair: None,
                        key: ContactKey {
                            geom1: i as u32,
                            geom2: j as u32,
                            slot: slot as u16,
                        },
                    });
                }
            }
        }
        self.pre = pre;
        Ok(())
    }
}

impl ReferenceContacts {
    pub fn new() -> ReferenceContacts {
        ReferenceContacts::default()
    }

    fn rbound(&self, m: &Model, g: usize) -> f64 {
        let s = &m.geoms[g].size;
        match m.geoms[g].gtype {
            GeomType::Plane => f64::INFINITY,
            GeomType::Sphere => s[0],
            GeomType::Capsule => s[0] + s[1],
            GeomType::Box => (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt(),
            GeomType::Cylinder => (s[0] * s[0] + s[1] * s[1]).sqrt(),
            // unsupported shapes are never rejected here, so the pair fails loudly below
            _ => f64::INFINITY,
        }
    }

    fn collide(
        &self,
        m: &Model,
        i: usize,
        j: usize,
        margin: f64,
        out: &mut Vec<Pre>,
    ) -> Result<(), DynError> {
        let (gi, gj) = (&m.geoms[i], &m.geoms[j]);
        let (p1, m1, s1) = (&self.xpos[i], &self.xmat[i], &gi.size);
        let (p2, m2, s2) = (&self.xpos[j], &self.xmat[j], &gj.size);
        let zaxis = |r: &M3| [r[2], r[5], r[8]];
        match (gi.gtype, gj.gtype) {
            (GeomType::Plane, GeomType::Plane) => {}
            (GeomType::Plane, GeomType::Sphere) => plane_sphere(p1, m1, p2, s2[0], margin, out),
            (GeomType::Plane, GeomType::Capsule) => {
                let axis = zaxis(m2);
                let seg = scl3(&axis, s2[1]);
                for e in [add3(p2, &seg), sub3(p2, &seg)] {
                    let n0 = out.len();
                    plane_sphere(p1, m1, &e, s2[0], margin, out);
                    if out.len() > n0 {
                        out[n0].tangent = axis;
                    }
                }
            }
            (GeomType::Plane, GeomType::Box) => {
                let n = zaxis(m1);
                let dist = dot3(&sub3(p2, p1), &n);
                for c in 0..8 {
                    let v = [
                        if c & 1 != 0 { s2[0] } else { -s2[0] },
                        if c & 2 != 0 { s2[1] } else { -s2[1] },
                        if c & 4 != 0 { s2[2] } else { -s2[2] },
                    ];
                    let corner = mat_vec(m2, &v);
                    let ld = dot3(&n, &corner);
                    if dist + ld > margin || ld > 0.0 {
                        continue;
                    }
                    let dd = dist + ld;
                    out.push(Pre {
                        pos: add3(&add3(&corner, p2), &scl3(&n, -dd / 2.0)),
                        normal: n,
                        tangent: [0.0; 3],
                        dist: dd,
                    });
                    if out.len() >= 4 {
                        break;
                    }
                }
            }
            (GeomType::Plane, GeomType::Cylinder) => {
                plane_cylinder(p1, m1, p2, m2, s2, margin, out)
            }
            (GeomType::Sphere, GeomType::Sphere) => {
                sphere_sphere(p1, m1, s1[0], p2, m2, s2[0], margin, out)
            }
            (GeomType::Sphere, GeomType::Capsule) => {
                let axis = zaxis(m2);
                let x = dot3(&axis, &sub3(p1, p2)).clamp(-s2[1], s2[1]);
                let c = add3(p2, &scl3(&axis, x));
                sphere_sphere(p1, m1, s1[0], &c, m2, s2[0], margin, out);
            }
            (GeomType::Capsule, GeomType::Capsule) => {
                let (a1, a2) = (zaxis(m1), zaxis(m2));
                let (c1, c2) = closest_segments(p1, &a1, s1[1], p2, &a2, s2[1]);
                sphere_sphere(&c1, m1, s1[0], &c2, m2, s2[0], margin, out);
            }
            (GeomType::Box, GeomType::Box) => box_box(p1, m1, s1, p2, m2, s2, margin, out),
            (a, b) => {
                return Err(DynError::Unsupported(format!(
                    "reference narrowphase: {} – {} pair (geoms {i}, {j})",
                    a.name(),
                    b.name()
                )))
            }
        }
        Ok(())
    }
}

fn plane_sphere(p1: &V3, m1: &M3, p2: &V3, r: f64, margin: f64, out: &mut Vec<Pre>) {
    let n = [m1[2], m1[5], m1[8]];
    let cd = dot3(&sub3(p2, p1), &n);
    if cd > margin + r {
        return;
    }
    let dist = cd - r;
    out.push(Pre {
        pos: add3(p2, &scl3(&n, -dist / 2.0 - r)),
        normal: n,
        tangent: [0.0; 3],
        dist,
    });
}

/// MuJoCo 4.1.0's `mjc_PlaneCylinder`: the rim point nearest the plane on each cap (the second
/// only if within the margin), and when the nearer cap's rim is within the margin two more
/// points at ±60° on it (up to 4 points).
fn plane_cylinder(
    p1: &V3,
    m1: &M3,
    p2: &V3,
    m2: &M3,
    s2: &[f64; 3],
    margin: f64,
    out: &mut Vec<Pre>,
) {
    let normal = [m1[2], m1[5], m1[8]];
    let mut axis = [m2[2], m2[5], m2[8]];
    let mut prjaxis = dot3(&normal, &axis);
    if prjaxis > 0.0 {
        axis = scl3(&axis, -1.0);
        prjaxis = -prjaxis;
    }
    let dist0 = dot3(&sub3(p2, p1), &normal);
    let tmp = cross(&axis, &normal);
    let mut vec = cross(&axis, &tmp);
    let len_sqr = dot3(&vec, &vec);
    if len_sqr >= math::MINVAL * math::MINVAL {
        vec = scl3(&vec, s2[0] / len_sqr.sqrt());
    } else {
        vec = [m2[0] * s2[0], m2[3] * s2[0], m2[6] * s2[0]];
    }
    let prjvec = dot3(&vec, &normal);
    axis = scl3(&axis, s2[1]);
    prjaxis *= s2[1];
    let mut push = |dist: f64, pos: V3| {
        out.push(Pre {
            pos: add3(&pos, &scl3(&normal, -dist * 0.5)),
            normal,
            tangent: [0.0; 3],
            dist,
        });
    };
    let d1 = dist0 + prjaxis + prjvec;
    if d1 > margin {
        return;
    }
    push(d1, add3(&add3(p2, &vec), &axis));
    let d2 = dist0 - prjaxis + prjvec;
    if d2 <= margin {
        push(d2, sub3(&add3(p2, &vec), &axis));
    }
    let prjvec1 = -prjvec * 0.5;
    let d3 = dist0 + prjaxis + prjvec1;
    if d3 <= margin {
        let mut vec1 = cross(&vec, &axis);
        math::normalize3(&mut vec1);
        vec1 = scl3(&vec1, s2[0] * 3.0f64.sqrt() / 2.0);
        let base = add3(&axis, &scl3(&vec, -0.5));
        push(d3, add3(&add3(p2, &vec1), &base));
        push(d3, add3(&sub3(p2, &vec1), &base));
    }
}

#[expect(
    clippy::too_many_arguments,
    reason = "MuJoCo's raw sphere–sphere signature"
)]
fn sphere_sphere(
    p1: &V3,
    m1: &M3,
    r1: f64,
    p2: &V3,
    m2: &M3,
    r2: f64,
    margin: f64,
    out: &mut Vec<Pre>,
) {
    let dif = sub3(p1, p2);
    let cd2 = dot3(&dif, &dif);
    let md = margin + r1 + r2;
    if cd2 > md * md {
        return;
    }
    let dist = cd2.sqrt() - r1 - r2;
    let mut n = sub3(p2, p1);
    let len = math::normalize3(&mut n);
    if len < math::MINVAL {
        n = cross(&[m1[2], m1[5], m1[8]], &[m2[2], m2[5], m2[8]]);
        math::normalize3(&mut n);
    }
    out.push(Pre {
        pos: add3(p1, &scl3(&n, r1 + dist / 2.0)),
        normal: n,
        tangent: [0.0; 3],
        dist,
    });
}

/// Closest points of segments `p1 ± h1 a1` and `p2 ± h2 a2` (unit axes).
fn closest_segments(p1: &V3, a1: &V3, h1: f64, p2: &V3, a2: &V3, h2: f64) -> (V3, V3) {
    let r = sub3(p1, p2);
    let b = dot3(a1, a2);
    let (c, f) = (dot3(a1, &r), dot3(a2, &r));
    let den = 1.0 - b * b;
    let mut s = if den > 1e-12 {
        ((b * f - c) / den).clamp(-h1, h1)
    } else {
        0.0
    };
    let mut t = (b * s + f).clamp(-h2, h2);
    s = (b * t - c).clamp(-h1, h1);
    t = (b * s + f).clamp(-h2, h2);
    (add3(p1, &scl3(a1, s)), add3(p2, &scl3(a2, t)))
}

// MuJoCo 4.1.0's `mjraw_BoxBox` tolerances (engine_collision_box.c)
const BOXBOX_SEPEPS: f64 = 1e-13;
const BOXBOX_PAREPS: f64 = 1e-16;
const BOXBOX_SGNEPS: f64 = 1e-9;
const BOXBOX_DUPEPS: f64 = 1e-14;
const BOXBOX_EDGEBIAS: f64 = 1e-6;
const BOXBOX_MAXVERT: usize = 12;
/// MuJoCo's `mjMAXVAL`.
const MAXVAL: f64 = 1e10;

type Poly = [[f64; 3]; BOXBOX_MAXVERT];

/// MuJoCo's `clipHalfPlane`: clips `poly[*cur]` (`nin` vertices) against
/// `sign·v[coord] ≤ limit` (Sutherland–Hodgman, `z` interpolated as an attribute); swaps the
/// buffers only when some vertex is outside.
fn clip_half_plane(
    nin: usize,
    poly: &mut [Poly; 2],
    cur: &mut usize,
    coord: usize,
    sign: f64,
    limit: f64,
) -> usize {
    let mut d = [0.0; BOXBOX_MAXVERT];
    let mut all_inside = true;
    for k in 0..nin {
        d[k] = sign * poly[*cur][k][coord] - limit;
        all_inside &= d[k] <= 0.0;
    }
    if all_inside {
        return nin;
    }
    let input = poly[*cur];
    let out = &mut poly[1 - *cur];
    let mut nout = 0;
    for k in 0..nin {
        let p = input[k];
        let k1 = if k + 1 == nin { 0 } else { k + 1 };
        let (dp, dq) = (d[k], d[k1]);
        if dp <= 0.0 && nout < BOXBOX_MAXVERT {
            out[nout] = p;
            nout += 1;
        }
        if ((dp < 0.0 && dq > 0.0) || (dp > 0.0 && dq < 0.0)) && nout < BOXBOX_MAXVERT {
            let q = input[k1];
            let t = dp / (dp - dq);
            out[nout] = [
                p[0] + t * (q[0] - p[0]),
                p[1] + t * (q[1] - p[1]),
                p[2] + t * (q[2] - p[2]),
            ];
            nout += 1;
        }
    }
    *cur = 1 - *cur;
    nout
}

/// MuJoCo 4.1.0's `mjraw_BoxBox`, statement for statement: separating-axis test over the 6
/// face and 9 edge axes (with its tie rules: an edge axis must beat the best face by a relative
/// 1e-6, and a winning edge nearly parallel to the best face within 5 % of its depth is
/// replaced by the face), then either one edge–edge point or the incident face clipped against
/// the reference face's four side planes (Sutherland–Hodgman), every clipped vertex within
/// `margin` a contact (up to 8; near-duplicates dropped). Matrices are row-major
/// (`world = mat · local`), as MuJoCo's.
#[expect(clippy::too_many_arguments, reason = "MuJoCo's raw box–box signature")]
fn box_box(
    pos1: &V3,
    mat1: &M3,
    size1: &[f64; 3],
    pos2: &V3,
    mat2: &M3,
    size2: &[f64; 3],
    margin: f64,
    out: &mut Vec<Pre>,
) {
    let mt_v = |m: &M3, v: &V3| {
        [
            m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
            m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
            m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
        ]
    };
    let pos21 = mt_v(mat1, &sub3(pos2, pos1));
    let pos12 = mt_v(mat2, &sub3(pos1, pos2));
    // rot = mat1ᵀ mat2: box 2's axes (columns) in box 1's frame
    let mut rot = [0.0; 9];
    for i in 0..3 {
        for j in 0..3 {
            rot[3 * i + j] =
                mat1[i] * mat2[j] + mat1[3 + i] * mat2[3 + j] + mat1[6 + i] * mat2[6 + j];
        }
    }
    let rotabs = rot.map(f64::abs);

    // stage 1: separating-axis test
    let septol =
        margin + BOXBOX_SEPEPS * (size1[0] + size1[1] + size1[2] + size2[0] + size2[1] + size2[2]);
    let mut sep_best = -MAXVAL;
    let mut code: i32 = -1;
    for i in 0..3 {
        let radius2 =
            rotabs[3 * i] * size2[0] + rotabs[3 * i + 1] * size2[1] + rotabs[3 * i + 2] * size2[2];
        let sep = pos21[i].abs() - size1[i] - radius2;
        if sep > septol {
            return;
        }
        if sep > sep_best {
            sep_best = sep;
            code = i as i32;
        }
    }
    for j in 0..3 {
        let radius1 = rotabs[j] * size1[0] + rotabs[3 + j] * size1[1] + rotabs[6 + j] * size1[2];
        let sep = pos12[j].abs() - size2[j] - radius1;
        if sep > septol {
            return;
        }
        if sep > sep_best {
            sep_best = sep;
            code = 3 + j as i32;
        }
    }
    let sep_face = sep_best;
    let code_face = code;
    for i in 0..3 {
        for j in 0..3 {
            let (i1, i2) = ((i + 1) % 3, (i + 2) % 3);
            let (mut ax1, mut ax2) = (-rot[3 * i2 + j], rot[3 * i1 + j]);
            let norm2 = ax1 * ax1 + ax2 * ax2;
            if norm2 < BOXBOX_PAREPS {
                continue;
            }
            let inv = 1.0 / norm2.sqrt();
            ax1 *= inv;
            ax2 *= inv;
            let radius1 = size1[i1] * ax1.abs() + size1[i2] * ax2.abs();
            let (j1, j2) = ((j + 1) % 3, (j + 2) % 3);
            let a2_1 = ax1 * rot[3 * i1 + j1] + ax2 * rot[3 * i2 + j1];
            let a2_2 = ax1 * rot[3 * i1 + j2] + ax2 * rot[3 * i2 + j2];
            let radius2 = size2[j1] * a2_1.abs() + size2[j2] * a2_2.abs();
            let sep = (ax1 * pos21[i1] + ax2 * pos21[i2]).abs() - radius1 - radius2;
            if sep > septol {
                return;
            }
            if sep - BOXBOX_EDGEBIAS * sep.abs() > sep_best && sep > sep_face {
                sep_best = sep;
                code = 6 + 3 * i as i32 + j as i32;
            }
        }
    }
    if code < 0 {
        return;
    }
    let edge_axis = |i: usize, j: usize| {
        let (i1, i2) = ((i + 1) % 3, (i + 2) % 3);
        let mut axis = [0.0; 3];
        axis[i1] = -rot[3 * i2 + j];
        axis[i2] = rot[3 * i1 + j];
        math::normalize3(&mut axis);
        axis
    };
    if code >= 6 {
        let (i, j) = (((code - 6) / 3) as usize, ((code - 6) % 3) as usize);
        let axis = edge_axis(i, j);
        let face_dot = if code_face < 3 {
            axis[code_face as usize].abs()
        } else {
            let f = (code_face - 3) as usize;
            (axis[0] * rot[f] + axis[1] * rot[3 + f] + axis[2] * rot[6 + f]).abs()
        };
        if face_dot > 0.99 && sep_best < sep_face + 0.05 * sep_face.abs() + math::MINVAL {
            code = code_face;
        }
    }

    // stage 2a: edge–edge contact
    if code >= 6 {
        let (i, j) = (((code - 6) / 3) as usize, ((code - 6) % 3) as usize);
        let (i1, i2) = ((i + 1) % 3, (i + 2) % 3);
        let (j1, j2) = ((j + 1) % 3, (j + 2) % 3);
        let mut axis = edge_axis(i, j);
        if dot3(&axis, &pos21) < 0.0 {
            axis = scl3(&axis, -1.0);
        }
        let a2 = [
            axis[0] * rot[0] + axis[1] * rot[3] + axis[2] * rot[6],
            axis[0] * rot[1] + axis[1] * rot[4] + axis[2] * rot[7],
            axis[0] * rot[2] + axis[1] * rot[5] + axis[2] * rot[8],
        ];
        let amb1 = if axis[i1].abs() < BOXBOX_SGNEPS {
            Some(i1)
        } else if axis[i2].abs() < BOXBOX_SGNEPS {
            Some(i2)
        } else {
            None
        };
        let amb2 = if a2[j1].abs() < BOXBOX_SGNEPS {
            Some(j1)
        } else if a2[j2].abs() < BOXBOX_SGNEPS {
            Some(j2)
        } else {
            None
        };
        let d2 = [rot[j], rot[3 + j], rot[6 + j]];
        let b = d2[i];
        let denom = 1.0 - b * b;
        let (mut w1, mut w2) = ([0.0; 3], [0.0; 3]);
        let mut best_d2 = MAXVAL;
        for v1 in 0..if amb1.is_some() { 2 } else { 1 } {
            for v2 in 0..if amb2.is_some() { 2 } else { 1 } {
                let mut c1 = [0.0; 3];
                c1[i1] = if axis[i1] >= 0.0 {
                    size1[i1]
                } else {
                    -size1[i1]
                };
                c1[i2] = if axis[i2] >= 0.0 {
                    size1[i2]
                } else {
                    -size1[i2]
                };
                if let (Some(a), 1) = (amb1, v1) {
                    c1[a] = -c1[a];
                }
                let mut cc = [0.0; 3];
                cc[j1] = if a2[j1] >= 0.0 { -size2[j1] } else { size2[j1] };
                cc[j2] = if a2[j2] >= 0.0 { -size2[j2] } else { size2[j2] };
                if let (Some(a), 1) = (amb2, v2) {
                    cc[a] = -cc[a];
                }
                let c2 = add3(&mat_vec(&rot, &cc), &pos21);
                let e = sub3(&c2, &c1);
                let d1e = e[i];
                let d2e = dot3(&d2, &e);
                let mut s = if denom < math::MINVAL {
                    0.0
                } else {
                    (d1e - b * d2e) / denom
                };
                s = s.clamp(-size1[i], size1[i]);
                let t = (b * s - d2e).clamp(-size2[j], size2[j]);
                s = (d1e + b * t).clamp(-size1[i], size1[i]);
                let mut p1 = c1;
                p1[i] += s;
                let p2 = add3(&c2, &scl3(&d2, t));
                let gap = sub3(&p2, &p1);
                let gap2 = dot3(&gap, &gap);
                if gap2 < best_d2 {
                    best_d2 = gap2;
                    w1 = p1;
                    w2 = p2;
                }
            }
        }
        let dist = dot3(&sub3(&w2, &w1), &axis);
        if dist > septol {
            return;
        }
        let mid = [
            0.5 * (w1[0] + w2[0]),
            0.5 * (w1[1] + w2[1]),
            0.5 * (w1[2] + w2[2]),
        ];
        out.push(Pre {
            pos: add3(&mat_vec(mat1, &mid), pos1),
            normal: mat_vec(mat1, &axis),
            tangent: [0.0; 3],
            dist,
        });
        return;
    }

    // stage 2b: face contact
    let ref1 = code < 3;
    let a = if ref1 {
        code as usize
    } else {
        (code - 3) as usize
    };
    let (sizeref, sizeinc, posref, matref, posoi) = if ref1 {
        (size1, size2, pos1, mat1, pos21)
    } else {
        (size2, size1, pos2, mat2, pos12)
    };
    // rinc(r, c): component r of incident axis c, in the reference frame
    let rinc = if ref1 { rot } else { math::transpose(&rot) };
    let sgn = if posoi[a] >= 0.0 { 1.0 } else { -1.0 };
    let mut binc = 0usize;
    for k in 1..3 {
        if rinc[3 * a + k].abs() > rinc[3 * a + binc].abs() {
            binc = k;
        }
    }
    let tinc = if sgn * rinc[3 * a + binc] > 0.0 {
        -1.0
    } else {
        1.0
    };
    let (ax, ay) = ((a + 1) % 3, (a + 2) % 3);
    let (bu, bv) = ((binc + 1) % 3, (binc + 2) % 3);
    let (mut cx, mut du, mut dv) = ([0.0; 3], [0.0; 3], [0.0; 3]);
    for r in 0..3 {
        let c = [ax, ay, a][r];
        cx[r] = posoi[c] + tinc * sizeinc[binc] * rinc[3 * c + binc];
        du[r] = sizeinc[bu] * rinc[3 * c + bu];
        dv[r] = sizeinc[bv] * rinc[3 * c + bv];
    }
    cx[2] = sgn * cx[2] - sizeref[a];
    du[2] *= sgn;
    dv[2] *= sgn;
    let mut poly: [Poly; 2] = [[[0.0; 3]; BOXBOX_MAXVERT]; 2];
    for (k, (su, sv)) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
        .into_iter()
        .enumerate()
    {
        poly[0][k] = std::array::from_fn(|r| cx[r] + su * du[r] + sv * dv[r]);
    }
    let mut cur = 0usize;
    let mut nvert = 4;
    nvert = clip_half_plane(nvert, &mut poly, &mut cur, 0, 1.0, sizeref[ax]);
    nvert = clip_half_plane(nvert, &mut poly, &mut cur, 0, -1.0, sizeref[ax]);
    nvert = clip_half_plane(nvert, &mut poly, &mut cur, 1, 1.0, sizeref[ay]);
    nvert = clip_half_plane(nvert, &mut poly, &mut cur, 1, -1.0, sizeref[ay]);
    let nsign = if ref1 { sgn } else { -sgn };
    let normal = [
        nsign * matref[a],
        nsign * matref[3 + a],
        nsign * matref[6 + a],
    ];
    let dupe2 = BOXBOX_DUPEPS * (sizeref[ax] * sizeref[ax] + sizeref[ay] * sizeref[ay]);
    let mut accepted = [[0.0f64; 2]; BOXBOX_MAXVERT];
    let mut naccept = 0;
    for k in 0..nvert {
        let v = poly[cur][k];
        if v[2] > margin {
            continue;
        }
        // near-duplicates (clipping at the polygon's corners), in the face plane
        let dupe = accepted[..naccept].iter().any(|q| {
            let (dx, dy) = (q[0] - v[0], q[1] - v[1]);
            dx * dx + dy * dy < dupe2
        });
        if dupe {
            continue;
        }
        accepted[naccept] = [v[0], v[1]];
        naccept += 1;
        let mut posc = [0.0; 3];
        posc[ax] = v[0];
        posc[ay] = v[1];
        posc[a] = sgn * (sizeref[a] + 0.5 * v[2]);
        out.push(Pre {
            pos: add3(&mat_vec(matref, &posc), posref),
            normal,
            tangent: [0.0; 3],
            dist: v[2],
        });
    }
}

/// MuJoCo's `mju_makeFrame`: normal (row 0) normalised, row 1 from the given tangent or
/// `(0,1,0)` / `(0,0,1)`, row 2 their cross product.
fn make_frame(f: &mut [f64; 9]) {
    let mut x = [f[0], f[1], f[2]];
    math::normalize3(&mut x);
    f[..3].copy_from_slice(&x);
    let mut y = [f[3], f[4], f[5]];
    if dot3(&y, &y) < 0.25 {
        y = if x[1] < 0.5 && x[1] > -0.5 {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
    }
    let tmp = cross(&x, &y);
    let eps2 = math::MINVAL * math::MINVAL;
    if dot3(&tmp, &tmp) < eps2 {
        let mut norm2 = x[1] * x[1] + x[2] * x[2];
        let mut z = if norm2 >= eps2 {
            [0.0, x[2], -x[1]]
        } else {
            norm2 = x[0] * x[0] + x[2] * x[2];
            [-x[2], 0.0, x[0]]
        };
        let inv = 1.0 / norm2.sqrt();
        z = scl3(&z, inv);
        let y2 = cross(&z, &x);
        f[3..6].copy_from_slice(&y2);
        f[6..9].copy_from_slice(&z);
    } else {
        let mut y2 = cross(&tmp, &x);
        let inv = 1.0 / dot3(&y2, &y2).sqrt();
        y2 = scl3(&y2, inv);
        let z = cross(&x, &y2);
        f[3..6].copy_from_slice(&y2);
        f[6..9].copy_from_slice(&z);
    }
}

/// MuJoCo's parameter mixing of two geoms (no explicit pair): the higher priority wins;
/// at equal priority `condim` is the larger, friction mixed by `fricmix`, `solref`/`solimp`
/// averaged (direct-format `solref` takes the element-wise minimum).
fn mix(m: &Model, i: usize, j: usize) -> (usize, [f64; 5], [f64; 2], [f64; 5]) {
    let (a, b) = (&m.geoms[i], &m.geoms[j]);
    let fr5 = |f: &[f64; 3]| [f[0], f[0], f[1], f[2], f[2]];
    let (condim, f, sr, si) = if a.priority != b.priority {
        let g = if a.priority > b.priority { a } else { b };
        (g.condim, fr5(&g.friction), g.solref, g.solimp)
    } else {
        let f: [f64; 3] = std::array::from_fn(|k| match m.opt.fricmix {
            FRICMIX_MAX => a.friction[k].max(b.friction[k]),
            FRICMIX_MIN => a.friction[k].min(b.friction[k]),
            FRICMIX_GEOMETRIC => (a.friction[k].max(0.0) * b.friction[k].max(0.0)).sqrt(),
            _ => a.friction[k].max(b.friction[k]),
        });
        let sr = if a.solref[0] > 0.0 && b.solref[0] > 0.0 {
            [
                0.5 * (a.solref[0] + b.solref[0]),
                0.5 * (a.solref[1] + b.solref[1]),
            ]
        } else {
            [a.solref[0].min(b.solref[0]), a.solref[1].min(b.solref[1])]
        };
        let si: [f64; 5] = std::array::from_fn(|k| 0.5 * (a.solimp[k] + b.solimp[k]));
        (a.condim.max(b.condim), fr5(&f), sr, si)
    };
    let f = f.map(|x| x.max(MINMU));
    (condim, f, sr, si)
}
