//! Height fields: a grid implementation of [`HeightField`] and its collision with convex
//! shapes, cell by cell as triangular prisms (the reference's construction).
//!
//! Grid convention (MuJoCo `hfield`): `size = [sx, sy, sz, base]`, `nrow × ncol` normalised
//! elevations, row-major; column `c` is at `x = -sx + 2 sx c / (ncol − 1)`, row `r` at
//! `y = -sy + 2 sy r / (nrow − 1)`; the surface is `z = sz · e`, the solid extends down to
//! `z = -base`. Each cell is split along its `(r, c)–(r+1, c+1)` diagonal into two triangles;
//! each triangle and its projection onto `z = -base` form a prism. A convex shape collides
//! with every prism whose cell overlaps its bounding box; each prism closer than the margin
//! gives one contact (normal from the height field to the shape; for a penetrating prism whose
//! minimal translation leaves through a side wall — internal to the solid — while the shape's
//! deepest point below the top face lies over the prism, the depth through the top face), the deepest
//! [`crate::collider::MAX_CONTACT_PAIR`] are kept, ties by cell index.
//!
//! Not verified against the reference: the dynamics core's loader rejects `hfield` geoms, so
//! no model with one reaches the pair gates; the gates here are closed forms (flat and planar
//! fields) and an independent triangle-mesh distance on random fields.

use crate::contact::PreContact;
use crate::convex::{query_cutoff, ConvexOptions, Placed};
use crate::math::{add, mul_mtm, mul_mtv, mul_mv, sub, M3, V3};
use crate::shape::{HeightField, Shape};
use crate::CollideError;

/// A height field on a regular grid.
#[derive(Clone, Debug)]
pub struct GridHeightField {
    size: [f64; 4],
    nrow: usize,
    ncol: usize,
    data: Vec<f64>,
}

impl GridHeightField {
    /// `data`: `nrow × ncol` elevations in `[0, 1]`, row-major.
    pub fn new(
        size: [f64; 4],
        nrow: usize,
        ncol: usize,
        data: Vec<f64>,
    ) -> Result<Self, CollideError> {
        if nrow < 2 || ncol < 2 || data.len() != nrow * ncol {
            return Err(CollideError::Invalid(format!(
                "height field: {nrow} x {ncol} grid with {} elevations",
                data.len()
            )));
        }
        if size.iter().any(|s| !(s.is_finite() && *s > 0.0)) {
            return Err(CollideError::Invalid(
                "height field size must be positive".into(),
            ));
        }
        if data.iter().any(|e| !(0.0..=1.0).contains(e)) {
            return Err(CollideError::Invalid(
                "height field elevations must be in [0, 1]".into(),
            ));
        }
        Ok(GridHeightField {
            size,
            nrow,
            ncol,
            data,
        })
    }

    fn x(&self, c: usize) -> f64 {
        -self.size[0] + 2.0 * self.size[0] * c as f64 / (self.ncol - 1) as f64
    }
    fn y(&self, r: usize) -> f64 {
        -self.size[1] + 2.0 * self.size[1] * r as f64 / (self.nrow - 1) as f64
    }
    fn node(&self, r: usize, c: usize) -> V3 {
        [
            self.x(c),
            self.y(r),
            self.size[2] * self.data[r * self.ncol + c],
        ]
    }

    /// Top triangles of the surface (for independent checks).
    pub fn surface_triangles(&self) -> (Vec<V3>, Vec<[u32; 3]>) {
        let mut v = Vec::with_capacity(self.nrow * self.ncol);
        for r in 0..self.nrow {
            for c in 0..self.ncol {
                v.push(self.node(r, c));
            }
        }
        let id = |r: usize, c: usize| (r * self.ncol + c) as u32;
        let mut t = Vec::new();
        for r in 0..self.nrow - 1 {
            for c in 0..self.ncol - 1 {
                t.push([id(r, c), id(r, c + 1), id(r + 1, c + 1)]);
                t.push([id(r, c), id(r + 1, c + 1), id(r + 1, c)]);
            }
        }
        (v, t)
    }

    /// Surface height at `(x, y)` (clamped to the grid).
    pub fn height(&self, x: f64, y: f64) -> f64 {
        let fc = ((x + self.size[0]) / (2.0 * self.size[0]) * (self.ncol - 1) as f64)
            .clamp(0.0, (self.ncol - 1) as f64);
        let fr = ((y + self.size[1]) / (2.0 * self.size[1]) * (self.nrow - 1) as f64)
            .clamp(0.0, (self.nrow - 1) as f64);
        let c = (fc.floor() as usize).min(self.ncol - 2);
        let r = (fr.floor() as usize).min(self.nrow - 2);
        let (u, v) = (fc - c as f64, fr - r as f64);
        let z = |r: usize, c: usize| self.size[2] * self.data[r * self.ncol + c];
        if u >= v {
            // triangle (r,c), (r,c+1), (r+1,c+1)
            z(r, c) + u * (z(r, c + 1) - z(r, c)) + v * (z(r + 1, c + 1) - z(r, c + 1))
        } else {
            // triangle (r,c), (r+1,c+1), (r+1,c)
            z(r, c) + v * (z(r + 1, c) - z(r, c)) + u * (z(r + 1, c + 1) - z(r + 1, c))
        }
    }
}

impl HeightField for GridHeightField {
    fn size(&self) -> [f64; 4] {
        self.size
    }
    fn dims(&self) -> (usize, usize) {
        (self.nrow, self.ncol)
    }
    fn elevation(&self, row: usize, col: usize) -> f64 {
        self.data[row * self.ncol + col]
    }
    fn distance(&self, p: &V3) -> f64 {
        p[2] - self.height(p[0], p[1])
    }
}

/// Contacts of a height field (geom 1) with a convex shape (geom 2), written to `con`
/// (capacity = the most kept); returns the count.
#[expect(
    clippy::too_many_arguments,
    reason = "two placed shapes, a margin and options"
)]
pub fn collide(
    con: &mut [PreContact],
    margin: f64,
    hf: &dyn HeightField,
    hpos: &V3,
    hmat: &M3,
    s: &Shape,
    spos: &V3,
    smat: &M3,
    opt: &ConvexOptions,
) -> usize {
    let Some((c, h)) = s.local_aabb() else {
        return 0;
    };
    let [sx, sy, sz, _] = hf.size();
    let (nrow, ncol) = hf.dims();
    // the shape in the height field's frame
    let lpos = mul_mtv(hmat, &sub(spos, hpos));
    let lmat = mul_mtm(hmat, smat);
    let wc = add(&mul_mv(&lmat, &c), &lpos);
    let mut wh = [0.0; 3];
    for r in 0..3 {
        wh[r] = lmat[3 * r].abs() * h[0]
            + lmat[3 * r + 1].abs() * h[1]
            + lmat[3 * r + 2].abs() * h[2]
            + margin.max(0.0);
    }
    if wc[2] - wh[2] > sz {
        return 0;
    }
    let cell = |v: f64, half: f64, n: usize| ((v + half) / (2.0 * half) * (n - 1) as f64).floor();
    let c0 = cell(wc[0] - wh[0], sx, ncol).max(0.0) as usize;
    let c1 = (cell(wc[0] + wh[0], sx, ncol).min((ncol - 2) as f64)).max(-1.0);
    let r0 = cell(wc[1] - wh[1], sy, nrow).max(0.0) as usize;
    let r1 = (cell(wc[1] + wh[1], sy, nrow).min((nrow - 2) as f64)).max(-1.0);
    if c1 < 0.0 || r1 < 0.0 {
        return 0;
    }
    let (c1, r1) = (c1 as usize, r1 as usize);
    let cap = con.len();
    let mut n = 0usize;
    let mut keys = [(f64::INFINITY, usize::MAX); 64];
    let cap = cap.min(keys.len());
    let id = crate::math::IDENTITY;
    for r in r0..=r1 {
        for cc in c0..=c1 {
            let Some(prisms) = hf.prisms(r, cc) else {
                continue;
            };
            for (k, p) in prisms.iter().enumerate() {
                let ps = Shape::Poly(*p);
                let res = query_cutoff(
                    &Placed {
                        shape: &ps,
                        pos: [0.0; 3],
                        mat: id,
                    },
                    &Placed {
                        shape: s,
                        pos: lpos,
                        mat: lmat,
                    },
                    opt,
                    margin,
                );
                if res.dist.is_nan() || res.dist >= margin {
                    continue;
                }
                let (mut dist, mut lpos_c, mut lnrm) = (
                    res.dist,
                    crate::math::scl(&add(&res.p1, &res.p2), 0.5),
                    res.normal,
                );
                if dist < 0.0 {
                    // the minimal translation out of one prism can leave through a side wall
                    // that is internal to the solid (shared with the next prism); when the
                    // shape's deepest point below the top face lies over this prism, the depth
                    // is measured through the top face instead
                    let v = p.pts();
                    let nt = crate::math::normalized(&crate::math::cross(
                        &sub(&v[1], &v[0]),
                        &sub(&v[2], &v[0]),
                    ));
                    let nt = if nt[2] < 0.0 {
                        crate::math::scl(&nt, -1.0)
                    } else {
                        nt
                    };
                    if crate::math::dot(&lnrm, &nt) < 1.0 - 1e-12 {
                        let (sp, _) = crate::shape::support_local(
                            s,
                            &mul_mtv(&lmat, &crate::math::scl(&nt, -1.0)),
                            crate::mesh::NO_HINT,
                        );
                        let sp = add(&mul_mv(&lmat, &sp), &lpos);
                        if in_triangle_xy(&sp, &v[0], &v[1], &v[2]) {
                            let d = crate::math::dot(&nt, &sub(&sp, &v[0]));
                            if d < 0.0 {
                                dist = d;
                                lnrm = nt;
                                lpos_c = crate::math::add_scl(&sp, &nt, -0.5 * d);
                            }
                        }
                    }
                }
                let key = (dist, (r * ncol + cc) * 2 + k);
                let pc = PreContact {
                    dist,
                    pos: add(&mul_mv(hmat, &lpos_c), hpos),
                    normal: mul_mv(hmat, &lnrm),
                    tangent: [0.0; 3],
                };
                let slot = if n < cap {
                    n += 1;
                    Some(n - 1)
                } else {
                    let (wi, w) = keys[..cap]
                        .iter()
                        .enumerate()
                        .max_by(|a, b| a.1 .0.total_cmp(&b.1 .0).then(a.1 .1.cmp(&b.1 .1)))
                        .map(|(i, k)| (i, *k))
                        .unwrap_or((0, (f64::NEG_INFINITY, 0)));
                    (key.0 < w.0 || (key.0 == w.0 && key.1 < w.1)).then_some(wi)
                };
                if let Some(i) = slot {
                    keys[i] = key;
                    con[i] = pc;
                }
            }
        }
    }
    // deterministic order: by prism index
    let mut idx = [0usize; 64];
    for (i, v) in idx.iter_mut().enumerate().take(n) {
        *v = i;
    }
    idx[..n].sort_by_key(|&i| keys[i].1);
    let mut tmp = [PreContact::default(); 64];
    for (k, &i) in idx[..n].iter().enumerate() {
        tmp[k] = con[i];
    }
    con[..n].copy_from_slice(&tmp[..n]);
    n
}

/// Whether the projection of `p` on the xy plane lies in the triangle `abc` (closed).
fn in_triangle_xy(p: &V3, a: &V3, b: &V3, c: &V3) -> bool {
    let cr = |o: &V3, u: &V3, w: &V3| (u[0] - o[0]) * (w[1] - o[1]) - (u[1] - o[1]) * (w[0] - o[0]);
    let (d1, d2, d3) = (cr(a, b, p), cr(b, c, p), cr(c, a, p));
    let neg = d1 < 0.0 || d2 < 0.0 || d3 < 0.0;
    let pos = d1 > 0.0 || d2 > 0.0 || d3 > 0.0;
    !(neg && pos)
}
