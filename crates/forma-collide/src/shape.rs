//! Collision shapes in their own frame (MuJoCo's geom conventions), support functions and
//! bounds; plus the interfaces for height fields and signed-distance shapes.

use crate::math::{dot, norm, sqrt, V3};
use crate::mesh::ConvexHull;
use std::sync::Arc;

/// A collision shape. Sizes follow MuJoCo's `geom_size` for the type.
#[derive(Clone, Debug)]
pub enum Shape {
    /// Infinite plane `z = 0`, normal `+z`.
    Plane,
    Sphere {
        radius: f64,
    },
    /// Along `z`: radius and half-length of the cylindrical part.
    Capsule {
        radius: f64,
        half_length: f64,
    },
    Ellipsoid {
        radii: V3,
    },
    /// Along `z`: radius and half-length.
    Cylinder {
        radius: f64,
        half_length: f64,
    },
    Box {
        half: V3,
    },
    /// Convex hull of a mesh, in the geom frame.
    Convex(Arc<ConvexHull>),
    /// A height field: collides cell by cell as triangular prisms (see `crate::hfield`).
    HeightField(Arc<dyn HeightField>),
    /// A small polytope given by its vertices (≤ [`MAX_POLY`]; a triangle, a height-field
    /// prism): the convex solver's building block for non-convex geometry. Not a geom type.
    Poly(Poly),
    /// A signed-distance shape: collides with convex shapes (see `crate::sdf`).
    Sdf(Arc<dyn SignedDistance>),
}

/// MuJoCo geom type order, used to order the two geoms of a contact.
impl Shape {
    pub fn type_rank(&self) -> u8 {
        match self {
            Shape::Plane => 0,
            Shape::HeightField(_) => 1,
            Shape::Sphere { .. } => 2,
            Shape::Capsule { .. } => 3,
            Shape::Ellipsoid { .. } => 4,
            Shape::Cylinder { .. } => 5,
            Shape::Box { .. } => 6,
            Shape::Convex(_) | Shape::Poly(_) => 7,
            Shape::Sdf(_) => 8,
        }
    }

    /// MuJoCo `geom_size` for the analytic colliders.
    pub fn size(&self) -> [f64; 3] {
        match self {
            Shape::Sphere { radius } => [*radius, 0.0, 0.0],
            Shape::Capsule {
                radius,
                half_length,
            }
            | Shape::Cylinder {
                radius,
                half_length,
            } => [*radius, *half_length, 0.0],
            Shape::Ellipsoid { radii } => *radii,
            Shape::Box { half } => *half,
            _ => [0.0; 3],
        }
    }

    /// Radius of a bounding sphere about the frame origin (0 for planes: unbounded).
    pub fn rbound(&self) -> f64 {
        match self {
            Shape::Plane | Shape::HeightField(_) | Shape::Sdf(_) => 0.0,
            Shape::Sphere { radius } => *radius,
            Shape::Capsule {
                radius,
                half_length,
            } => radius + half_length,
            Shape::Ellipsoid { radii } => radii[0].max(radii[1]).max(radii[2]),
            Shape::Cylinder {
                radius,
                half_length,
            } => sqrt(radius * radius + half_length * half_length),
            Shape::Box { half } => norm(half),
            Shape::Convex(h) => h.rbound,
            Shape::Poly(p) => p.pts().iter().map(norm).fold(0.0, f64::max),
        }
    }

    /// Axis-aligned bounds in the shape frame (centre, half-sizes); `None` when unbounded.
    pub fn local_aabb(&self) -> Option<(V3, V3)> {
        Some(match self {
            Shape::Plane | Shape::HeightField(_) | Shape::Sdf(_) => return None,
            Shape::Sphere { radius } => ([0.0; 3], [*radius; 3]),
            Shape::Capsule {
                radius,
                half_length,
            } => ([0.0; 3], [*radius, *radius, radius + half_length]),
            Shape::Ellipsoid { radii } => ([0.0; 3], *radii),
            Shape::Cylinder {
                radius,
                half_length,
            } => ([0.0; 3], [*radius, *radius, *half_length]),
            Shape::Box { half } => ([0.0; 3], *half),
            Shape::Convex(h) => h.aabb,
            Shape::Poly(p) => p.aabb(),
        })
    }

    /// Smallest half-thickness (for continuous-collision thresholds).
    pub fn min_half_size(&self) -> f64 {
        match self.local_aabb() {
            Some((_, h)) => h[0].min(h[1]).min(h[2]),
            None => f64::INFINITY,
        }
    }
}

/// Support point of a shape in its own frame: the point maximising `dir·x`, and a feature id
/// (box: corner bits; mesh: vertex index; cylinder: 0 top cap, 1 bottom cap; else 0).
/// `hint` warm-starts the mesh hill climb.
pub fn support_local(shape: &Shape, dir: &V3, hint: usize) -> (V3, usize) {
    match shape {
        Shape::Sphere { radius } => {
            let n = norm(dir);
            if n < 1e-300 {
                ([*radius, 0.0, 0.0], 0)
            } else {
                (
                    [
                        dir[0] * radius / n,
                        dir[1] * radius / n,
                        dir[2] * radius / n,
                    ],
                    0,
                )
            }
        }
        Shape::Capsule {
            radius,
            half_length,
        } => {
            let n = norm(dir);
            let z = if dir[2] >= 0.0 {
                *half_length
            } else {
                -half_length
            };
            if n < 1e-300 {
                ([0.0, 0.0, z], 0)
            } else {
                let s = radius / n;
                (
                    [dir[0] * s, dir[1] * s, z + dir[2] * s],
                    usize::from(dir[2] < 0.0),
                )
            }
        }
        Shape::Ellipsoid { radii } => {
            // x = R² d / |R d|
            let rd = [radii[0] * dir[0], radii[1] * dir[1], radii[2] * dir[2]];
            let n = norm(&rd);
            if n < 1e-300 {
                ([radii[0], 0.0, 0.0], 0)
            } else {
                (
                    [
                        radii[0] * rd[0] / n,
                        radii[1] * rd[1] / n,
                        radii[2] * rd[2] / n,
                    ],
                    0,
                )
            }
        }
        Shape::Cylinder {
            radius,
            half_length,
        } => {
            let l = sqrt(dir[0] * dir[0] + dir[1] * dir[1]);
            let z = if dir[2] >= 0.0 {
                *half_length
            } else {
                -half_length
            };
            let feat = usize::from(dir[2] < 0.0);
            if l < 1e-300 {
                ([*radius, 0.0, z], feat)
            } else {
                ([dir[0] * radius / l, dir[1] * radius / l, z], feat)
            }
        }
        Shape::Box { half } => {
            let mut p = [0.0; 3];
            let mut bits = 0;
            for k in 0..3 {
                if dir[k] >= 0.0 {
                    p[k] = half[k];
                    bits |= 1 << k;
                } else {
                    p[k] = -half[k];
                }
            }
            (p, bits)
        }
        Shape::Convex(h) => {
            let i = h.support_index(dir, hint);
            (h.verts[i], i)
        }
        Shape::Poly(p) => p.support(dir),
        Shape::Plane | Shape::HeightField(_) | Shape::Sdf(_) => ([0.0; 3], 0),
    }
}

/// Signed distance of a point (shape frame) to the shape's surface; negative inside. Exact for
/// every analytic shape except the ellipsoid (an iterative projection, see
/// [`ellipsoid_distance`]); for convex hulls exact outside and the largest face distance
/// inside (which is the exact signed distance inside a convex polytope).
pub fn point_distance(shape: &Shape, p: &V3) -> f64 {
    match shape {
        Shape::Plane => p[2],
        Shape::Sphere { radius } => norm(p) - radius,
        Shape::Capsule {
            radius,
            half_length,
        } => {
            let z = p[2].clamp(-half_length, *half_length);
            norm(&[p[0], p[1], p[2] - z]) - radius
        }
        Shape::Cylinder {
            radius,
            half_length,
        } => {
            let r = sqrt(p[0] * p[0] + p[1] * p[1]);
            let dr = r - radius;
            let dz = p[2].abs() - half_length;
            if dr <= 0.0 && dz <= 0.0 {
                dr.max(dz)
            } else {
                let a = dr.max(0.0);
                let b = dz.max(0.0);
                sqrt(a * a + b * b)
            }
        }
        Shape::Box { half } => {
            let q = [
                p[0].abs() - half[0],
                p[1].abs() - half[1],
                p[2].abs() - half[2],
            ];
            let out = [q[0].max(0.0), q[1].max(0.0), q[2].max(0.0)];
            norm(&out) + q[0].max(q[1]).max(q[2]).min(0.0)
        }
        Shape::Ellipsoid { radii } => ellipsoid_distance(radii, p),
        Shape::Convex(h) => {
            let mut inside = f64::MIN;
            for (n, d) in h.tri_normals.iter().zip(&h.tri_offsets) {
                inside = inside.max(dot(n, p) - d);
            }
            if inside <= 0.0 {
                inside
            } else {
                crate::convex::point_hull_distance(h, p)
            }
        }
        Shape::Poly(poly) => {
            // unsigned outside; inside a full-dimensional polytope the (negative) depth
            let pt = Shape::Poly(Poly::new(&[*p]));
            let id = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
            let a = crate::convex::Placed {
                shape: &pt,
                pos: [0.0; 3],
                mat: id,
            };
            let b = crate::convex::Placed {
                shape,
                pos: [0.0; 3],
                mat: id,
            };
            let _ = poly;
            crate::convex::query(&a, &b, &crate::convex::ConvexOptions::default()).dist
        }
        Shape::HeightField(hf) => hf.distance(p),
        Shape::Sdf(s) => s.distance(p),
    }
}

/// Signed distance of a point (shape frame) to an analytic shape's surface, the closest
/// surface point and the outward unit normal there, in closed form (the ellipsoid by Eberly's
/// bisection; not reliable for points deep inside it, so the convex query does not use it
/// there). `None` for planes, meshes, polytopes, height fields and SDFs.
/// At a centre of symmetry (several closest points) one of them is returned.
pub fn point_closest(shape: &Shape, p: &V3) -> Option<(f64, V3, V3)> {
    let unit = |v: &V3, fallback: V3| {
        let l = norm(v);
        if l > 0.0 {
            [v[0] / l, v[1] / l, v[2] / l]
        } else {
            fallback
        }
    };
    Some(match shape {
        Shape::Sphere { radius } => {
            let n = unit(p, [0.0, 0.0, 1.0]);
            (
                norm(p) - radius,
                [n[0] * radius, n[1] * radius, n[2] * radius],
                n,
            )
        }
        Shape::Capsule {
            radius,
            half_length,
        } => {
            let z = p[2].clamp(-half_length, *half_length);
            let d = [p[0], p[1], p[2] - z];
            let n = unit(&d, [1.0, 0.0, 0.0]);
            (
                norm(&d) - radius,
                [n[0] * radius, n[1] * radius, z + n[2] * radius],
                n,
            )
        }
        Shape::Box { half } => {
            let q = [
                p[0].clamp(-half[0], half[0]),
                p[1].clamp(-half[1], half[1]),
                p[2].clamp(-half[2], half[2]),
            ];
            if q != *p {
                let d = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
                (norm(&d), q, unit(&d, [0.0, 0.0, 1.0]))
            } else {
                // inside: the nearest face
                let k = (0..3)
                    .min_by(|&a, &b| (half[a] - p[a].abs()).total_cmp(&(half[b] - p[b].abs())))
                    .unwrap_or(0);
                let sg = if p[k] >= 0.0 { 1.0 } else { -1.0 };
                let mut q = *p;
                q[k] = sg * half[k];
                let mut n = [0.0; 3];
                n[k] = sg;
                (-(half[k] - p[k].abs()), q, n)
            }
        }
        Shape::Cylinder {
            radius,
            half_length,
        } => {
            let rho = sqrt(p[0] * p[0] + p[1] * p[1]);
            let u = if rho > 0.0 {
                [p[0] / rho, p[1] / rho]
            } else {
                [1.0, 0.0]
            };
            let (dr, dz) = (rho - radius, p[2].abs() - half_length);
            let sg = if p[2] >= 0.0 { 1.0 } else { -1.0 };
            if dr <= 0.0 && dz <= 0.0 {
                if dr >= dz {
                    (dr, [radius * u[0], radius * u[1], p[2]], [u[0], u[1], 0.0])
                } else {
                    (dz, [p[0], p[1], sg * half_length], [0.0, 0.0, sg])
                }
            } else {
                let rr = rho.min(*radius);
                let q = [rr * u[0], rr * u[1], p[2].clamp(-half_length, *half_length)];
                let d = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
                (norm(&d), q, unit(&d, [0.0, 0.0, sg]))
            }
        }
        Shape::Ellipsoid { radii } => {
            let mut idx = [0usize, 1, 2];
            idx.sort_by(|&a, &b| radii[b].total_cmp(&radii[a]));
            let e = [radii[idx[0]], radii[idx[1]], radii[idx[2]]];
            let y = [p[idx[0]].abs(), p[idx[1]].abs(), p[idx[2]].abs()];
            let inside =
                (y[0] / e[0]).powi(2) + (y[1] / e[1]).powi(2) + (y[2] / e[2]).powi(2) <= 1.0;
            let x = ellipsoid_closest(&e, &y);
            let d = norm(&[y[0] - x[0], y[1] - x[1], y[2] - x[2]]);
            let mut q = [0.0; 3];
            for k in 0..3 {
                let sg = if p[idx[k]] >= 0.0 { 1.0 } else { -1.0 };
                q[idx[k]] = sg * x[k];
            }
            let g = [
                q[0] / (radii[0] * radii[0]),
                q[1] / (radii[1] * radii[1]),
                q[2] / (radii[2] * radii[2]),
            ];
            (if inside { -d } else { d }, q, unit(&g, [0.0, 0.0, 1.0]))
        }
        _ => return None,
    })
}

/// Signed distance from a point to an ellipsoid surface by Eberly's robust bisection on the
/// closest-point parameter (exact to rounding; ~100 bisection steps).
pub fn ellipsoid_distance(r: &V3, p: &V3) -> f64 {
    // sort axes descending, work in the positive octant
    let mut idx = [0usize, 1, 2];
    idx.sort_by(|&a, &b| r[b].total_cmp(&r[a]));
    let e = [r[idx[0]], r[idx[1]], r[idx[2]]];
    let y = [p[idx[0]].abs(), p[idx[1]].abs(), p[idx[2]].abs()];
    let inside = (y[0] / e[0]).powi(2) + (y[1] / e[1]).powi(2) + (y[2] / e[2]).powi(2) <= 1.0;
    let x = ellipsoid_closest(&e, &y);
    let d = norm(&[y[0] - x[0], y[1] - x[1], y[2] - x[2]]);
    if inside {
        -d
    } else {
        d
    }
}

fn ellipsoid_closest(e: &[f64; 3], y: &[f64; 3]) -> [f64; 3] {
    // Eberly, "Distance from a point to an ellipse, an ellipsoid, or a hyperellipsoid" (2013)
    if y[2] > 0.0 {
        if y[1] > 0.0 {
            if y[0] > 0.0 {
                let z = [y[0] / e[0], y[1] / e[1], y[2] / e[2]];
                let g = z[0] * z[0] + z[1] * z[1] + z[2] * z[2] - 1.0;
                if g != 0.0 {
                    let r0 = (e[0] / e[2]).powi(2);
                    let r1 = (e[1] / e[2]).powi(2);
                    let s = root3(r0, r1, &z, g);
                    return [r0 * y[0] / (s + r0), r1 * y[1] / (s + r1), y[2] / (s + 1.0)];
                }
                return *y;
            }
            let (x1, x2) = ellipse_closest(e[1], e[2], y[1], y[2]);
            return [0.0, x1, x2];
        }
        if y[0] > 0.0 {
            let (x0, x2) = ellipse_closest(e[0], e[2], y[0], y[2]);
            return [x0, 0.0, x2];
        }
        return [0.0, 0.0, e[2]];
    }
    // y2 == 0
    let d0 = e[0] * e[0] - e[2] * e[2];
    let d1 = e[1] * e[1] - e[2] * e[2];
    let n0 = e[0] * y[0];
    let n1 = e[1] * y[1];
    let mut computed = false;
    let mut x = [0.0; 3];
    if n0 < d0 && n1 < d1 {
        let xd0 = n0 / d0;
        let xd1 = n1 / d1;
        let s = 1.0 - xd0 * xd0 - xd1 * xd1;
        if s > 0.0 {
            x = [e[0] * xd0, e[1] * xd1, e[2] * sqrt(s)];
            computed = true;
        }
    }
    if !computed {
        let (x0, x1) = ellipse_closest(e[0], e[1], y[0], y[1]);
        x = [x0, x1, 0.0];
    }
    x
}

fn ellipse_closest(e0: f64, e1: f64, y0: f64, y1: f64) -> (f64, f64) {
    if y1 > 0.0 {
        if y0 > 0.0 {
            let z0 = y0 / e0;
            let z1 = y1 / e1;
            let g = z0 * z0 + z1 * z1 - 1.0;
            if g != 0.0 {
                let r0 = (e0 / e1).powi(2);
                let s = root2(r0, z0, z1, g);
                return (r0 * y0 / (s + r0), y1 / (s + 1.0));
            }
            return (y0, y1);
        }
        return (0.0, e1);
    }
    let numer0 = e0 * y0;
    let denom0 = e0 * e0 - e1 * e1;
    if numer0 < denom0 {
        let xd0 = numer0 / denom0;
        (e0 * xd0, e1 * sqrt(1.0 - xd0 * xd0))
    } else {
        (e0, 0.0)
    }
}

fn root2(r0: f64, z0: f64, z1: f64, g: f64) -> f64 {
    let n0 = r0 * z0;
    let mut s0 = z1 - 1.0;
    let mut s1 = if g < 0.0 {
        0.0
    } else {
        sqrt(n0 * n0 + z1 * z1) - 1.0
    };
    let mut s = 0.0;
    for _ in 0..1100 {
        s = 0.5 * (s0 + s1);
        if s == s0 || s == s1 {
            break;
        }
        let ratio0 = n0 / (s + r0);
        let ratio1 = z1 / (s + 1.0);
        let gg = ratio0 * ratio0 + ratio1 * ratio1 - 1.0;
        if gg > 0.0 {
            s0 = s;
        } else if gg < 0.0 {
            s1 = s;
        } else {
            break;
        }
    }
    s
}

fn root3(r0: f64, r1: f64, z: &[f64; 3], g: f64) -> f64 {
    let n0 = r0 * z[0];
    let n1 = r1 * z[1];
    let mut s0 = z[2] - 1.0;
    let mut s1 = if g < 0.0 {
        0.0
    } else {
        sqrt(n0 * n0 + n1 * n1 + z[2] * z[2]) - 1.0
    };
    let mut s = 0.0;
    for _ in 0..1100 {
        s = 0.5 * (s0 + s1);
        if s == s0 || s == s1 {
            break;
        }
        let a = n0 / (s + r0);
        let b = n1 / (s + r1);
        let c = z[2] / (s + 1.0);
        let gg = a * a + b * b + c * c - 1.0;
        if gg > 0.0 {
            s0 = s;
        } else if gg < 0.0 {
            s1 = s;
        } else {
            break;
        }
    }
    s
}

/// Interface for height-field collision (MuJoCo `hfield`): a grid of elevations over the
/// rectangle `[-sx, sx] × [-sy, sy]`, elevation `z ∈ [0, sz]` above a base of depth `base`
/// (MuJoCo `size = [sx, sy, sz, base]`). Collision goes cell by cell through
/// [`HeightField::prisms`] (default: the two triangular prisms of the cell, split along its
/// `(r, c)–(r+1, c+1)` diagonal), see `crate::hfield`; `crate::hfield::GridHeightField` is
/// the grid implementation.
pub trait HeightField: std::fmt::Debug + Send + Sync {
    /// `[sx, sy, sz, base]`.
    fn size(&self) -> [f64; 4];
    /// Rows and columns of the elevation grid.
    fn dims(&self) -> (usize, usize);
    /// Normalised elevation in `[0, 1]` at a grid node.
    fn elevation(&self, row: usize, col: usize) -> f64;
    /// Signed vertical distance of a point above the surface (local frame).
    fn distance(&self, p: &V3) -> f64;
    /// The two prisms of cell `(row, col)` (`row < nrow − 1`, `col < ncol − 1`); `None`
    /// for a hole.
    fn prisms(&self, row: usize, col: usize) -> Option<[Poly; 2]> {
        let [sx, sy, sz, base] = self.size();
        let (nrow, ncol) = self.dims();
        let node = |r: usize, c: usize| {
            [
                -sx + 2.0 * sx * c as f64 / (ncol - 1) as f64,
                -sy + 2.0 * sy * r as f64 / (nrow - 1) as f64,
                sz * self.elevation(r, c),
            ]
        };
        let (a, b, d, e) = (
            node(row, col),
            node(row, col + 1),
            node(row + 1, col + 1),
            node(row + 1, col),
        );
        let p = |t: [V3; 3]| {
            Poly::new(&[
                t[0],
                t[1],
                t[2],
                [t[0][0], t[0][1], -base],
                [t[1][0], t[1][1], -base],
                [t[2][0], t[2][1], -base],
            ])
        };
        Some([p([a, b, d]), p([a, d, e])])
    }
}

/// Interface for signed-distance shapes (MuJoCo `sdf` plugin geoms): a field `φ(x)` that is
/// negative inside, with its gradient, and a bounding box. Collision with convex shapes is in
/// `crate::sdf` (conditional gradient on the shape's support function, stated tolerance);
/// plane–SDF and SDF–SDF fail with [`crate::CollideError::Unsupported`].
pub trait SignedDistance: std::fmt::Debug + Send + Sync {
    fn distance(&self, p: &V3) -> f64;
    fn gradient(&self, p: &V3) -> V3;
    /// Local bounds (centre, half-sizes).
    fn aabb(&self) -> (V3, V3);
}

/// Largest vertex count of a [`Shape::Poly`].
pub const MAX_POLY: usize = 8;

/// The convex hull of up to [`MAX_POLY`] points (possibly flat: a triangle), allocation-free.
#[derive(Clone, Copy, Debug)]
pub struct Poly {
    pub n: usize,
    pub v: [V3; MAX_POLY],
}

impl Poly {
    pub fn new(pts: &[V3]) -> Poly {
        assert!(
            !pts.is_empty() && pts.len() <= MAX_POLY,
            "Poly takes 1..=8 points"
        );
        let mut v = [[0.0; 3]; MAX_POLY];
        v[..pts.len()].copy_from_slice(pts);
        Poly { n: pts.len(), v }
    }

    pub fn pts(&self) -> &[V3] {
        &self.v[..self.n]
    }

    /// Bounds (centre, half-sizes).
    pub fn aabb(&self) -> (V3, V3) {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for p in self.pts() {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        (
            [
                0.5 * (lo[0] + hi[0]),
                0.5 * (lo[1] + hi[1]),
                0.5 * (lo[2] + hi[2]),
            ],
            [
                0.5 * (hi[0] - lo[0]),
                0.5 * (hi[1] - lo[1]),
                0.5 * (hi[2] - lo[2]),
            ],
        )
    }

    pub fn centroid(&self) -> V3 {
        let mut c = [0.0; 3];
        for p in self.pts() {
            for k in 0..3 {
                c[k] += p[k] / self.n as f64;
            }
        }
        c
    }

    pub fn support(&self, dir: &V3) -> (V3, usize) {
        let mut best = 0;
        let mut bd = f64::NEG_INFINITY;
        for (i, p) in self.pts().iter().enumerate() {
            let d = dot(p, dir);
            if d > bd {
                bd = d;
                best = i;
            }
        }
        (self.v[best], best)
    }
}
