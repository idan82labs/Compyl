//! CPU traversal of the packed BVH (closest hit and any hit), Möller–Trumbore triangles.
//! `shaders/bvh_sw.wgsl` is the same algorithm, including the fixed 64-entry stack and the
//! primitive-id tie-break that makes closest-hit results independent of tree shape.

use super::bvh::{ray_aabb, safe_inv, Node};
use super::tlas::TwoLevel;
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
    /// Two-level scenes: TLAS leaf slot of the hit instance (`tri` is then a slot of that
    /// instance's BLAS). Flat scenes: `NONE`.
    pub inst: u32,
}

/// Traversal stack depth (both backends).
pub const STACK: usize = 64;
/// Minimum hit distance (both backends). Zero: self-intersection is avoided by offsetting
/// secondary-ray origins ([`offset_origin`]), so occluders arbitrarily close to a surface are
/// still found at every scene scale.
pub const T_MIN: f32 = 0.0;

/// Secondary-ray origin offset relative to the coordinate magnitude (2⁻¹⁵ ≈ 3.1e-5, i.e.
/// 256 ulps of an `f32`): hit points computed as `o + t·d` carry an error proportional to the
/// larger of `|o|` and `|p|`, so a fixed offset either fails at large scale (acne) or leaks
/// at small scale.
pub const OFFSET_REL: f32 = 1.0 / 32768.0;
/// Floor of the offset (metres), far below any modelled feature.
pub const OFFSET_MIN: f32 = 1e-30;

/// Offset a hit point `p` along the geometric normal `ng` (facing the side the new ray leaves
/// from) by a scale-relative amount. `o` is the origin of the ray that found `p`.
/// `shaders/pt_common.wgsl` (`offset_origin`) is identical.
#[inline(always)]
pub fn offset_origin(p: V3, ng: V3, o: V3) -> V3 {
    let m =
        p.x.abs()
            .max(p.y.abs())
            .max(p.z.abs())
            .max(o.x.abs())
            .max(o.y.abs())
            .max(o.z.abs());
    p + ng * (OFFSET_REL * m).max(OFFSET_MIN)
}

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

/// Packed geometry: nodes plus triangles (flat), or a two-level scene.
#[derive(Clone, Copy)]
pub struct Geo<'a> {
    pub nodes: &'a [Node],
    pub tris: &'a [TriRec],
    /// When set, rays go through the two-level structure and `nodes` / `tris` are unused.
    pub two: Option<&'a TwoLevel>,
}

impl Geo<'_> {
    /// World-space triangle record of a hit (a copy; instance records are transformed).
    #[inline(always)]
    pub fn hit_tri(&self, h: &Hit) -> TriRec {
        match self.two {
            None => self.tris[h.tri as usize],
            Some(t) => t.hit_tri(h),
        }
    }

    /// World-space record of emissive triangle `i` (`LightTri::tri`).
    #[inline(always)]
    pub fn light_tri(&self, i: u32) -> TriRec {
        match self.two {
            None => self.tris[i as usize],
            Some(t) => t.light_recs[i as usize],
        }
    }

    /// Closest hit with `t < tmax`, or `any` hit for shadow rays.
    #[inline(always)]
    pub fn trace(&self, o: V3, d: V3, tmax: f32, any: bool) -> Hit {
        if let Some(t) = self.two {
            return t.trace(o, d, tmax, any);
        }
        let inv = safe_inv(d);
        let mut best = Hit {
            t: tmax,
            tri: NONE,
            u: 0.0,
            v: 0.0,
            inst: NONE,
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
                        best = Hit {
                            t,
                            tri: i,
                            u,
                            v,
                            inst: NONE,
                        };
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
            // Same culling slack as the two-level path, so both resolve exact ties alike.
            let mut d1 = ray_aabb(o, inv, na.bmin, na.bmax, super::tlas::cull(best.t));
            let mut d2 = ray_aabb(o, inv, nb.bmin, nb.bmax, super::tlas::cull(best.t));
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
