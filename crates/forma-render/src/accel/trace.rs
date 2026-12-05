//! CPU traversal of the packed BVH (closest hit and any hit), Möller–Trumbore triangles.
//! `shaders/bvh_sw.wgsl` is the same algorithm, including the fixed 64-entry stack and the
//! primitive-id tie-break that makes closest-hit results independent of tree shape.

use super::bvh::{ray_aabb, safe_inv, Node};
use crate::math::V3;
use crate::scene::pack::{TriRec, NONE, SMOOTH_BIT};

/// Closest-hit result.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub t: f32,
    /// Index into the packed (BVH-ordered) triangle array, or `NONE`.
    pub tri: u32,
    /// Barycentric weights of vertex 1 and vertex 2.
    pub u: f32,
    pub v: f32,
}

/// Traversal stack depth (both backends).
pub const STACK: usize = 64;
/// Minimum hit distance (both backends).
pub const T_MIN: f32 = 1e-4;

/// Möller–Trumbore. Returns `(t, u, v)`; `t = f32::MAX` on a miss.
#[inline(always)]
pub fn tri_hit(tr: &TriRec, o: V3, d: V3) -> (f32, f32, f32) {
    let h = d.cross(tr.e2);
    let det = tr.e1.dot(h);
    if det.abs() < 1e-12 {
        return (f32::MAX, 0.0, 0.0);
    }
    let inv = 1.0 / det;
    let s = o - tr.v0;
    let u = s.dot(h) * inv;
    if !(0.0..=1.0).contains(&u) {
        return (f32::MAX, 0.0, 0.0);
    }
    let q = s.cross(tr.e1);
    let v = d.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return (f32::MAX, 0.0, 0.0);
    }
    let t = tr.e2.dot(q) * inv;
    if t > T_MIN {
        (t, u, v)
    } else {
        (f32::MAX, 0.0, 0.0)
    }
}

/// Packed geometry: nodes plus triangles.
#[derive(Clone, Copy)]
pub struct Geo<'a> {
    pub nodes: &'a [Node],
    pub tris: &'a [TriRec],
}

impl Geo<'_> {
    /// Closest hit with `t < tmax`, or `any` hit for shadow rays. Returns `(hit, nodes visited)`.
    #[inline(always)]
    pub fn trace(&self, o: V3, d: V3, tmax: f32, any: bool) -> Hit {
        let inv = safe_inv(d);
        let mut best = Hit {
            t: tmax,
            tri: NONE,
            u: 0.0,
            v: 0.0,
        };
        let mut best_prim = NONE;
        if self.tris.is_empty()
            || ray_aabb(o, inv, self.nodes[0].bmin, self.nodes[0].bmax, tmax) == f32::MAX
        {
            return best;
        }
        let mut stack = [0u32; STACK];
        let mut sp = 0usize;
        let mut ni = 0u32;
        loop {
            let n = &self.nodes[ni as usize];
            if n.count > 0 {
                for i in n.left_first..n.left_first + n.count {
                    let tr = &self.tris[i as usize];
                    let (t, u, v) = tri_hit(tr, o, d);
                    let prim = tr.flags & !SMOOTH_BIT;
                    if t < best.t || (t == best.t && t < tmax && prim < best_prim) {
                        best = Hit { t, tri: i, u, v };
                        best_prim = prim;
                        if any {
                            return best;
                        }
                    }
                }
                if sp == 0 {
                    break;
                }
                sp -= 1;
                ni = stack[sp];
                continue;
            }
            let (mut a, mut b) = (n.left_first, n.left_first + 1);
            let na = &self.nodes[a as usize];
            let nb = &self.nodes[b as usize];
            let mut d1 = ray_aabb(o, inv, na.bmin, na.bmax, best.t);
            let mut d2 = ray_aabb(o, inv, nb.bmin, nb.bmax, best.t);
            if d1 > d2 {
                std::mem::swap(&mut d1, &mut d2);
                std::mem::swap(&mut a, &mut b);
            }
            if d1 == f32::MAX {
                if sp == 0 {
                    break;
                }
                sp -= 1;
                ni = stack[sp];
            } else {
                ni = a;
                if d2 != f32::MAX && sp < STACK {
                    stack[sp] = b;
                    sp += 1;
                }
            }
        }
        best
    }

    /// `true` when anything blocks `(o, d)` before `tmax`.
    #[inline(always)]
    pub fn occluded(&self, o: V3, d: V3, tmax: f32) -> bool {
        self.trace(o, d, tmax, true).tri != NONE
    }
}
