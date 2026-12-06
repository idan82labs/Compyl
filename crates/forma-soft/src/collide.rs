//! Obstacles: analytic shapes and triangle meshes as signed distance fields, with surface
//! velocity for friction.
//!
//! Every query returns (φ, n, v_surf): signed distance to the surface (negative inside), the
//! outward unit normal at the closest point, and the velocity of that surface point. Analytic
//! shapes have exact closed-form distances; meshes use the closest triangle and the
//! angle-weighted pseudonormal of its closest feature for the sign (Bærentzen & Aanæs, "Signed
//! distance computation using the angle weighted pseudonormal", IEEE TVCG 2005), so a closed
//! mesh gives an exact signed distance.

use crate::real::{Quat, Real, V3};

/// Rigid placement with velocity (for moving kinematic obstacles and rigid bodies).
#[derive(Clone, Copy, Debug)]
pub struct Pose<R: Real> {
    pub p: V3<R>,
    pub q: Quat<R>,
    pub v: V3<R>,
    pub w: V3<R>,
}

impl<R: Real> Pose<R> {
    pub fn at(p: V3<R>) -> Pose<R> {
        Pose {
            p,
            q: Quat::identity(),
            v: V3::zero(),
            w: V3::zero(),
        }
    }
    #[inline]
    pub fn to_local(&self, x: V3<R>) -> V3<R> {
        self.q.conj().rotate(x - self.p)
    }
    #[inline]
    pub fn dir_to_world(&self, d: V3<R>) -> V3<R> {
        self.q.rotate(d)
    }
    #[inline]
    pub fn point_velocity(&self, x: V3<R>) -> V3<R> {
        self.v + self.w.cross(x - self.p)
    }
}

/// Shape geometry in its local frame.
#[derive(Clone, Debug)]
pub enum Geom<R: Real> {
    /// Half-space below the plane z = 0 of the local frame (normal +z).
    Plane,
    Sphere {
        r: R,
    },
    /// Box with half extents `h`, edges rounded by `round`.
    Box {
        h: V3<R>,
        round: R,
    },
    /// Capsule along local z, segment half-length `hl`.
    Capsule {
        hl: R,
        r: R,
    },
    /// Cylinder along local z, half height `hh`, edges rounded by `round`.
    Cylinder {
        r: R,
        hh: R,
        round: R,
    },
    /// Closed triangle mesh (local frame).
    Mesh(Box<TriMeshShape<R>>),
}

/// An obstacle: geometry, pose, friction.
#[derive(Clone, Debug)]
pub struct Obstacle<R: Real> {
    pub geom: Geom<R>,
    pub pose: Pose<R>,
    pub mu_s: R,
    pub mu_k: R,
    pub name: String,
}

/// Result of a distance query.
#[derive(Clone, Copy, Debug)]
pub struct Hit<R> {
    pub phi: R,
    pub n: V3<R>,
}

impl<R: Real> Geom<R> {
    /// Signed distance and outward normal at a local point.
    pub fn sdf(&self, p: V3<R>) -> Hit<R> {
        match self {
            Geom::Plane => Hit {
                phi: p.z,
                n: V3::new(R::ZERO, R::ZERO, R::ONE),
            },
            Geom::Sphere { r } => {
                let l = p.norm();
                let n = if l > R::EPS {
                    p * (R::ONE / l)
                } else {
                    V3::new(R::ZERO, R::ZERO, R::ONE)
                };
                Hit { phi: l - *r, n }
            }
            Geom::Box { h, round } => sdf_box(p, *h, *round),
            Geom::Capsule { hl, r } => {
                let z = p.z.clamp(-*hl, *hl);
                let d = p - V3::new(R::ZERO, R::ZERO, z);
                let l = d.norm();
                let n = if l > R::EPS {
                    d * (R::ONE / l)
                } else {
                    V3::new(R::ONE, R::ZERO, R::ZERO)
                };
                Hit { phi: l - *r, n }
            }
            Geom::Cylinder { r, hh, round } => {
                // rounded cylinder: core cylinder (r - round, hh - round) inflated by round
                let rc = *r - *round;
                let hc = *hh - *round;
                let rxy = (p.x * p.x + p.y * p.y).sqrt();
                let radial = if rxy > R::EPS {
                    V3::new(p.x / rxy, p.y / rxy, R::ZERO)
                } else {
                    V3::new(R::ONE, R::ZERO, R::ZERO)
                };
                let dx = rxy - rc;
                let dz = p.z.abs() - hc;
                let sz = if p.z >= R::ZERO { R::ONE } else { -R::ONE };
                let axial = V3::new(R::ZERO, R::ZERO, sz);
                if dx > R::ZERO && dz > R::ZERO {
                    let l = (dx * dx + dz * dz).sqrt();
                    Hit {
                        phi: l - *round,
                        n: (radial * dx + axial * dz) * (R::ONE / l),
                    }
                } else if dx > dz {
                    Hit {
                        phi: dx - *round,
                        n: radial,
                    }
                } else {
                    Hit {
                        phi: dz - *round,
                        n: axial,
                    }
                }
            }
            Geom::Mesh(m) => m.sdf(p),
        }
    }

    /// Radius of a sphere around the local origin that contains the shape (for culling);
    /// `None` = unbounded.
    pub fn bound(&self) -> Option<R> {
        match self {
            Geom::Plane => None,
            Geom::Sphere { r } => Some(*r),
            Geom::Box { h, .. } => Some(h.norm()),
            Geom::Capsule { hl, r } => Some(*hl + *r),
            Geom::Cylinder { r, hh, .. } => Some((*r * *r + *hh * *hh).sqrt()),
            Geom::Mesh(m) => Some(m.bound_r),
        }
    }
}

fn sdf_box<R: Real>(p: V3<R>, h: V3<R>, round: R) -> Hit<R> {
    let hc = h - V3::splat(round);
    let a = V3::new(p.x.abs(), p.y.abs(), p.z.abs());
    let s = V3::new(
        if p.x >= R::ZERO { R::ONE } else { -R::ONE },
        if p.y >= R::ZERO { R::ONE } else { -R::ONE },
        if p.z >= R::ZERO { R::ONE } else { -R::ONE },
    );
    let q = a - hc;
    let qo = V3::new(q.x.max(R::ZERO), q.y.max(R::ZERO), q.z.max(R::ZERO));
    let lo = qo.norm();
    if lo > R::ZERO {
        Hit {
            phi: lo - round,
            n: qo.mul_elem(s) * (R::ONE / lo),
        }
    } else {
        // inside the core: nearest face
        let (k, m) = if q.x >= q.y && q.x >= q.z {
            (0, q.x)
        } else if q.y >= q.z {
            (1, q.y)
        } else {
            (2, q.z)
        };
        let mut n = V3::zero();
        match k {
            0 => n.x = s.x,
            1 => n.y = s.y,
            _ => n.z = s.z,
        }
        Hit { phi: m - round, n }
    }
}

impl<R: Real> Obstacle<R> {
    pub fn new(name: &str, geom: Geom<R>, pose: Pose<R>, mu_s: f64, mu_k: f64) -> Obstacle<R> {
        Obstacle {
            geom,
            pose,
            mu_s: R::f(mu_s),
            mu_k: R::f(mu_k),
            name: name.into(),
        }
    }
    /// Signed distance, world normal and surface velocity at a world point.
    #[inline]
    pub fn query(&self, x: V3<R>) -> (Hit<R>, V3<R>) {
        let h = self.geom.sdf(self.pose.to_local(x));
        let n = self.pose.dir_to_world(h.n);
        (Hit { phi: h.phi, n }, self.pose.point_velocity(x))
    }
    /// Advance a kinematic pose by its velocity over `h`.
    pub fn advance(&mut self, h: R) {
        self.pose.p += self.pose.v * h;
        self.pose.q = self.pose.q.integrate(self.pose.w, h);
    }
}

/// A closed triangle mesh with a bounding-volume hierarchy and pseudonormals.
#[derive(Clone, Debug)]
pub struct TriMeshShape<R: Real> {
    pub pos: Vec<V3<R>>,
    pub tris: Vec<[u32; 3]>,
    /// Face normals.
    fnorm: Vec<V3<R>>,
    /// Angle-weighted vertex pseudonormals.
    vnorm: Vec<V3<R>>,
    /// Edge pseudonormals per triangle edge (k = edge from vertex k to k+1).
    enorm: Vec<[V3<R>; 3]>,
    nodes: Vec<BvhNode<R>>,
    order: Vec<u32>,
    pub bound_r: R,
}

#[derive(Clone, Copy, Debug)]
struct BvhNode<R> {
    lo: V3<R>,
    hi: V3<R>,
    /// Leaf: (start, count) into `order`; inner: children at `left` and `left + 1`.
    left: u32,
    start: u32,
    count: u32,
}

impl<R: Real> TriMeshShape<R> {
    pub fn new(pos: &[[f64; 3]], tris: &[[u32; 3]]) -> TriMeshShape<R> {
        let p: Vec<V3<R>> = pos.iter().map(|&q| V3::from_f64(q)).collect();
        let mut fnorm = Vec::with_capacity(tris.len());
        let mut vnorm = vec![V3::<f64>::zero(); pos.len()];
        let pd: Vec<V3<f64>> = pos.iter().map(|&q| V3::from_f64(q)).collect();
        let mut edge_map: std::collections::BTreeMap<(u32, u32), V3<f64>> = Default::default();
        for t in tris {
            let (a, b, c) = (pd[t[0] as usize], pd[t[1] as usize], pd[t[2] as usize]);
            let n = (b - a).cross(c - a).normalized();
            fnorm.push(n.cast());
            for k in 0..3 {
                let (i, j, l) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
                let (pi, pj, pl) = (pd[i as usize], pd[j as usize], pd[l as usize]);
                let ang = {
                    let u = (pj - pi).normalized();
                    let v = (pl - pi).normalized();
                    u.dot(v).clamp(-1.0, 1.0).acos()
                };
                vnorm[i as usize] += n * ang;
                *edge_map.entry((i.min(j), i.max(j))).or_insert(V3::zero()) += n;
            }
        }
        let enorm = tris
            .iter()
            .map(|t| {
                let mut e = [V3::<R>::zero(); 3];
                for k in 0..3 {
                    let (i, j) = (t[k], t[(k + 1) % 3]);
                    e[k] = edge_map
                        .get(&(i.min(j), i.max(j)))
                        .copied()
                        .unwrap_or_default()
                        .normalized()
                        .cast();
                }
                e
            })
            .collect();
        let vnorm = vnorm.iter().map(|n| n.normalized().cast()).collect();
        let bound_r = R::f(pd.iter().map(|q| q.norm()).fold(0.0, f64::max));
        let mut m = TriMeshShape {
            pos: p,
            tris: tris.to_vec(),
            fnorm,
            vnorm,
            enorm,
            nodes: Vec::new(),
            order: (0..tris.len() as u32).collect(),
            bound_r,
        };
        m.build_bvh();
        m
    }

    fn tri_bounds(&self, t: u32) -> (V3<R>, V3<R>) {
        let tr = self.tris[t as usize];
        let a = self.pos[tr[0] as usize];
        let b = self.pos[tr[1] as usize];
        let c = self.pos[tr[2] as usize];
        (a.cmin(b).cmin(c), a.cmax(b).cmax(c))
    }

    fn build_bvh(&mut self) {
        self.nodes.clear();
        let n = self.order.len() as u32;
        self.nodes.push(BvhNode {
            lo: V3::zero(),
            hi: V3::zero(),
            left: 0,
            start: 0,
            count: n,
        });
        let mut stack = vec![0usize];
        while let Some(ni) = stack.pop() {
            let (s, c) = (self.nodes[ni].start as usize, self.nodes[ni].count as usize);
            let mut lo = V3::splat(R::f(1e30));
            let mut hi = V3::splat(R::f(-1e30));
            for &t in &self.order[s..s + c] {
                let (a, b) = self.tri_bounds(t);
                lo = lo.cmin(a);
                hi = hi.cmax(b);
            }
            self.nodes[ni].lo = lo;
            self.nodes[ni].hi = hi;
            if c <= 4 {
                continue;
            }
            let ext = hi - lo;
            let axis = if ext.x >= ext.y && ext.x >= ext.z {
                0
            } else if ext.y >= ext.z {
                1
            } else {
                2
            };
            let cen = |t: u32| {
                let (a, b) = self.tri_bounds(t);
                (a + b).get(axis)
            };
            let mut slice: Vec<u32> = self.order[s..s + c].to_vec();
            slice.sort_by(|&a, &b| {
                cen(a)
                    .partial_cmp(&cen(b))
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then(a.cmp(&b))
            });
            self.order[s..s + c].copy_from_slice(&slice);
            let half = c / 2;
            let left = self.nodes.len();
            self.nodes.push(BvhNode {
                lo,
                hi,
                left: 0,
                start: s as u32,
                count: half as u32,
            });
            self.nodes.push(BvhNode {
                lo,
                hi,
                left: 0,
                start: (s + half) as u32,
                count: (c - half) as u32,
            });
            self.nodes[ni].left = left as u32;
            self.nodes[ni].count = 0;
            stack.push(left);
            stack.push(left + 1);
        }
    }

    /// Closest point on triangle `t` to `p`: (point, feature) where feature 0..2 = vertex k,
    /// 3..5 = edge k, 6 = face.
    pub fn closest_on_tri(&self, t: usize, p: V3<R>) -> (V3<R>, u8) {
        let tr = self.tris[t];
        closest_point_triangle(
            p,
            self.pos[tr[0] as usize],
            self.pos[tr[1] as usize],
            self.pos[tr[2] as usize],
        )
    }

    fn feature_normal(&self, t: usize, f: u8) -> V3<R> {
        match f {
            0..=2 => self.vnorm[self.tris[t][f as usize] as usize],
            3..=5 => self.enorm[t][(f - 3) as usize],
            _ => self.fnorm[t],
        }
    }

    /// Signed distance by BVH closest-triangle search.
    pub fn sdf(&self, p: V3<R>) -> Hit<R> {
        self.closest(p).0
    }

    /// Signed distance with the closest triangle and the closest point on it.
    pub fn closest(&self, p: V3<R>) -> (Hit<R>, usize, V3<R>) {
        let mut best = R::f(1e30);
        let mut best_pt = V3::zero();
        let mut best_t = 0usize;
        let mut best_n = V3::new(R::ZERO, R::ZERO, R::ONE);
        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        while sp > 0 {
            sp -= 1;
            let nd = self.nodes[stack[sp] as usize];
            let d = p.cmax(nd.lo).cmin(nd.hi) - p;
            if d.norm2() >= best {
                continue;
            }
            if nd.count > 0 || nd.left == 0 {
                for &t in &self.order[nd.start as usize..(nd.start + nd.count) as usize] {
                    let (c, f) = self.closest_on_tri(t as usize, p);
                    let d2 = (p - c).norm2();
                    if d2 < best {
                        best = d2;
                        best_pt = c;
                        best_t = t as usize;
                        best_n = self.feature_normal(t as usize, f);
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = nd.left;
                stack[sp + 1] = nd.left + 1;
                sp += 2;
            }
        }
        let d = best.sqrt();
        let s = if (p - best_pt).dot(best_n) >= R::ZERO {
            R::ONE
        } else {
            -R::ONE
        };
        let n = if d > R::EPS {
            (p - best_pt) * (s / d)
        } else {
            best_n
        };
        (Hit { phi: s * d, n }, best_t, best_pt)
    }
}

/// Anything cloth can touch inside the global solve: signed distance, outward normal and the
/// surface velocity at a world point, a bounding sphere for culling, and kinetic friction.
pub trait Collider<R: Real>: Sync {
    fn query(&self, x: V3<R>) -> (Hit<R>, V3<R>);
    /// (centre, radius) of a bounding sphere; `None` = unbounded (planes).
    fn bounds(&self) -> Option<(V3<R>, R)>;
    fn mu_k(&self) -> R;
}

impl<R: Real> Collider<R> for Obstacle<R> {
    fn query(&self, x: V3<R>) -> (Hit<R>, V3<R>) {
        Obstacle::query(self, x)
    }
    fn bounds(&self) -> Option<(V3<R>, R)> {
        self.geom.bound().map(|b| (self.pose.p, b))
    }
    fn mu_k(&self) -> R {
        self.mu_k
    }
}

/// Closest point on triangle abc (Ericson, *Real-Time Collision Detection*, §5.1.5), with the
/// feature it lies on.
pub fn closest_point_triangle<R: Real>(p: V3<R>, a: V3<R>, b: V3<R>, c: V3<R>) -> (V3<R>, u8) {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= R::ZERO && d2 <= R::ZERO {
        return (a, 0);
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= R::ZERO && d4 <= d3 {
        return (b, 1);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= R::ZERO && d1 >= R::ZERO && d3 <= R::ZERO {
        let v = d1 / (d1 - d3);
        return (a + ab * v, 3);
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= R::ZERO && d5 <= d6 {
        return (c, 2);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= R::ZERO && d2 >= R::ZERO && d6 <= R::ZERO {
        let w = d2 / (d2 - d6);
        return (a + ac * w, 5);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= R::ZERO && (d4 - d3) >= R::ZERO && (d5 - d6) >= R::ZERO {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (b + (c - b) * w, 4);
    }
    let den = R::ONE / (va + vb + vc);
    let v = vb * den;
    let w = vc * den;
    (a + ab * v + ac * w, 6)
}

/// Barycentric weights of the closest point on triangle abc to p.
pub fn closest_bary<R: Real>(p: V3<R>, a: V3<R>, b: V3<R>, c: V3<R>) -> [R; 3] {
    let (q, _) = closest_point_triangle(p, a, b, c);
    // solve q = a + v ab + w ac in least squares
    let ab = b - a;
    let ac = c - a;
    let aq = q - a;
    let d00 = ab.dot(ab);
    let d01 = ab.dot(ac);
    let d11 = ac.dot(ac);
    let d20 = aq.dot(ab);
    let d21 = aq.dot(ac);
    let den = d00 * d11 - d01 * d01;
    if den.abs() <= R::EPS * R::EPS {
        return [R::ONE, R::ZERO, R::ZERO];
    }
    let v = (d11 * d20 - d01 * d21) / den;
    let w = (d00 * d21 - d01 * d20) / den;
    [R::ONE - v - w, v, w]
}

/// Closest points between segments p1q1 and p2q2 (Ericson §5.1.9): parameters (s, t).
pub fn closest_segments<R: Real>(p1: V3<R>, q1: V3<R>, p2: V3<R>, q2: V3<R>) -> (R, R) {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.norm2();
    let e = d2.norm2();
    let f = d2.dot(r);
    let eps = R::EPS * R::EPS;
    if a <= eps && e <= eps {
        return (R::ZERO, R::ZERO);
    }
    let (mut s, mut t);
    if a <= eps {
        s = R::ZERO;
        t = (f / e).clamp(R::ZERO, R::ONE);
    } else {
        let c = d1.dot(r);
        if e <= eps {
            t = R::ZERO;
            s = (-c / a).clamp(R::ZERO, R::ONE);
        } else {
            let b = d1.dot(d2);
            let den = a * e - b * b;
            s = if den > eps {
                ((b * f - c * e) / den).clamp(R::ZERO, R::ONE)
            } else {
                R::ZERO
            };
            t = (b * s + f) / e;
            if t < R::ZERO {
                t = R::ZERO;
                s = (-c / a).clamp(R::ZERO, R::ONE);
            } else if t > R::ONE {
                t = R::ONE;
                s = ((b - c) / a).clamp(R::ZERO, R::ONE);
            }
        }
    }
    (s, t)
}

/// Segment–triangle intersection (Möller–Trumbore); returns the segment parameter in [0,1].
pub fn segment_triangle<R: Real>(p: V3<R>, q: V3<R>, a: V3<R>, b: V3<R>, c: V3<R>) -> Option<R> {
    let d = q - p;
    let e1 = b - a;
    let e2 = c - a;
    let h = d.cross(e2);
    let det = e1.dot(h);
    if det.abs() <= R::EPS * R::EPS {
        return None;
    }
    let inv = R::ONE / det;
    let s = p - a;
    let u = s.dot(h) * inv;
    if u < R::ZERO || u > R::ONE {
        return None;
    }
    let qv = s.cross(e1);
    let v = d.dot(qv) * inv;
    if v < R::ZERO || u + v > R::ONE {
        return None;
    }
    let t = e2.dot(qv) * inv;
    if (R::ZERO..=R::ONE).contains(&t) {
        Some(t)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn box_sdf() {
        let g: Geom<f64> = Geom::Box {
            h: V3::new(1.0, 2.0, 3.0),
            round: 0.0,
        };
        let h = g.sdf(V3::new(2.0, 0.0, 0.0));
        assert!((h.phi - 1.0).abs() < 1e-12 && (h.n.x - 1.0).abs() < 1e-12);
        let h = g.sdf(V3::new(0.0, 0.0, 2.5));
        assert!((h.phi + 0.5).abs() < 1e-12 && (h.n.z - 1.0).abs() < 1e-12);
        let h = g.sdf(V3::new(2.0, 3.0, 0.0));
        assert!((h.phi - 2f64.sqrt()).abs() < 1e-12);
    }

    #[test]
    fn mesh_sdf_matches_box() {
        // unit cube as a mesh
        let p = [
            [-1.0, -1.0, -1.0],
            [1.0, -1.0, -1.0],
            [1.0, 1.0, -1.0],
            [-1.0, 1.0, -1.0],
            [-1.0, -1.0, 1.0],
            [1.0, -1.0, 1.0],
            [1.0, 1.0, 1.0],
            [-1.0, 1.0, 1.0],
        ];
        let t = [
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        let m = TriMeshShape::<f64>::new(&p, &t);
        let b: Geom<f64> = Geom::Box {
            h: V3::splat(1.0),
            round: 0.0,
        };
        let mut s = 12345u64;
        for _ in 0..2000 {
            let mut r = || {
                s = s
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                ((s >> 11) as f64 / (1u64 << 53) as f64) * 6.0 - 3.0
            };
            let q = V3::new(r(), r(), r());
            let a = m.sdf(q);
            let e = b.sdf(q);
            assert!((a.phi - e.phi).abs() < 1e-9, "{q:?} {} {}", a.phi, e.phi);
        }
    }

    #[test]
    fn segments() {
        let (s, t) = closest_segments(
            V3::new(0.0, 0.0, 0.0),
            V3::new(2.0, 0.0, 0.0),
            V3::new(1.0, -1.0, 1.0),
            V3::new(1.0, 1.0, 1.0),
        );
        assert!((s - 0.5).abs() < 1e-12 && (t - 0.5).abs() < 1e-12);
    }
}
