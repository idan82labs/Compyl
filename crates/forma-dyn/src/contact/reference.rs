//! A minimal reference narrowphase: plane, sphere, capsule and box pairs, so that this crate's
//! contact tests run without the collision layer.
//!
//! **Test and reference implementation only — not a production collision path.** Production
//! contacts come from the collision layer (`forma-collide`), which implements
//! [`ContactSource`] with MuJoCo-identical candidate pairs and manifolds. This one follows
//! MuJoCo's conventions where it is simple to (pair filter, parameter mixing at the default
//! `solmix`/`fricmix`, geom order, plane–sphere/capsule/box, sphere–sphere and
//! sphere–capsule manifolds, `mju_makeFrame`) and is deliberately simpler elsewhere:
//! capsule–capsule gives one point (MuJoCo gives two for near-parallel axes); box–box tests
//! only the six face axes and takes the incident face's corners, clamped to the reference
//! face (exact for faces in contact, approximate for edge contacts); there are no explicit
//! pairs, no `solmix = series`, and no ellipsoid, cylinder or mesh geoms. Anything outside
//! that fails loudly ([`DynError::Unsupported`]) instead of being skipped.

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
}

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
        let mut pre: Vec<Pre> = Vec::with_capacity(4);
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
                let margin = a.margin.max(b.margin);
                let gap = a.gap.max(b.gap);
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
                    if math::norm3(&dd) > ri + rj + margin {
                        continue;
                    }
                }
                pre.clear();
                self.collide(m, i, j, margin, &mut pre)?;
                if pre.is_empty() {
                    continue;
                }
                let (condim, friction, solref, solimp) = mix(m, i, j);
                for (slot, p) in pre.iter().enumerate() {
                    if p.dist >= margin {
                        continue;
                    }
                    let mut frame = [0.0; 9];
                    frame[..3].copy_from_slice(&p.normal);
                    frame[3..6].copy_from_slice(&p.tangent);
                    make_frame(&mut frame);
                    out.push(Contact {
                        geom: [i, j],
                        pos: p.pos,
                        frame,
                        dist: p.dist,
                        includemargin: margin - gap,
                        dim: condim,
                        friction,
                        solref,
                        solreffriction: [0.0, 0.0],
                        solimp,
                        exclude: p.dist >= margin - gap,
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

/// Face-axis box–box: the least-penetrating of the six face normals, then the incident face's
/// corners clamped to the reference face (up to four points).
#[expect(clippy::too_many_arguments, reason = "poses and sizes of two boxes")]
fn box_box(
    p1: &V3,
    m1: &M3,
    s1: &[f64; 3],
    p2: &V3,
    m2: &M3,
    s2: &[f64; 3],
    margin: f64,
    out: &mut Vec<Pre>,
) {
    let col = |r: &M3, k: usize| [r[k], r[3 + k], r[6 + k]];
    let dpos = sub3(p2, p1);
    let radius = |r: &M3, s: &[f64; 3], n: &V3| {
        (0..3)
            .map(|k| s[k] * dot3(&col(r, k), n).abs())
            .sum::<f64>()
    };
    let mut best = (f64::NEG_INFINITY, 0usize, 0usize);
    for (bi, (r, _)) in [(m1, s1), (m2, s2)].iter().enumerate() {
        for k in 0..3 {
            let n = col(r, k);
            let sep = dot3(&dpos, &n).abs() - radius(m1, s1, &n) - radius(m2, s2, &n);
            if sep > best.0 + 1e-12 {
                best = (sep, bi, k);
            }
        }
    }
    if best.0 > margin {
        return;
    }
    let (_, bi, k) = best;
    // reference box (rp, rm, rs), incident box (ip, im, is); n points from reference to incident
    let (rp, rm, rs, ip, im, is) = if bi == 0 {
        (p1, m1, s1, p2, m2, s2)
    } else {
        (p2, m2, s2, p1, m1, s1)
    };
    let mut n = col(rm, k);
    if dot3(&sub3(ip, rp), &n) < 0.0 {
        n = scl3(&n, -1.0);
    }
    let face_c = add3(rp, &scl3(&n, rs[k]));
    let (u1, u2) = ((k + 1) % 3, (k + 2) % 3);
    let (e1, e2) = (col(rm, u1), col(rm, u2));
    // incident face: most anti-parallel to n
    let mut ik = 0;
    let mut best_d = 0.0;
    for kk in 0..3 {
        let dd = dot3(&col(im, kk), &n);
        if dd.abs() > best_d {
            best_d = dd.abs();
            ik = kk;
        }
    }
    let sgn = if dot3(&col(im, ik), &n) > 0.0 {
        -1.0
    } else {
        1.0
    };
    let ic = add3(ip, &scl3(&col(im, ik), sgn * is[ik]));
    let (v1, v2) = ((ik + 1) % 3, (ik + 2) % 3);
    let (f1, f2) = (scl3(&col(im, v1), is[v1]), scl3(&col(im, v2), is[v2]));
    // normal from geom[0] (box 1) to geom[1] (box 2)
    let normal = if bi == 0 { n } else { scl3(&n, -1.0) };
    for (a, b) in [(1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)] {
        let v = add3(&ic, &add3(&scl3(&f1, a), &scl3(&f2, b)));
        let rel = sub3(&v, &face_c);
        let dist = dot3(&rel, &n);
        if dist > margin {
            continue;
        }
        let x1 = dot3(&rel, &e1).clamp(-rs[u1], rs[u1]);
        let x2 = dot3(&rel, &e2).clamp(-rs[u2], rs[u2]);
        let on_ref = add3(&face_c, &add3(&scl3(&e1, x1), &scl3(&e2, x2)));
        out.push(Pre {
            pos: add3(&on_ref, &scl3(&n, dist / 2.0)),
            normal,
            tangent: [0.0; 3],
            dist,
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
