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
/// secondary-ray origins by a bound on their rounding error ([`offset_by`]), so occluders
/// arbitrarily close to a surface are still found at every scene scale and position.
pub const T_MIN: f32 = 0.0;

/// Unit roundoff of `f32` (2⁻²⁴).
pub const UNIT_ROUNDOFF: f32 = f32::EPSILON * 0.5;

/// `γ(n) = n·u / (1 − n·u)`: the bound on the relative error of `n` chained `f32` operations
/// (Higham; Pharr, Jakob, Humphreys, *Physically Based Rendering* 3rd ed., §3.9.1).
#[inline(always)]
pub fn gamma(n: i32) -> f32 {
    let nu = n as f32 * UNIT_ROUNDOFF;
    nu / (1.0 - nu)
}

#[inline(always)]
fn next_up(x: f32) -> f32 {
    if x.is_infinite() && x > 0.0 {
        return x;
    }
    let x = if x == -0.0 { 0.0 } else { x };
    let b = x.to_bits();
    f32::from_bits(if x >= 0.0 { b + 1 } else { b - 1 })
}

#[inline(always)]
fn next_down(x: f32) -> f32 {
    if x.is_infinite() && x < 0.0 {
        return x;
    }
    let x = if x == 0.0 { -0.0 } else { x };
    let b = x.to_bits();
    f32::from_bits(if x <= -0.0 { b + 1 } else { b - 1 })
}

fn abs3(v: V3) -> V3 {
    crate::math::v3(v.x.abs(), v.y.abs(), v.z.abs())
}

/// Hit point of a ray `o + t·d` on triangle record `tr`, projected onto the record's plane,
/// and a per-component bound on its distance from that plane (PBR 3rd ed. §3.9 error
/// analysis). `o + t·d` keeps the ray's tangential precision (what shading sees); its
/// distance from the plane carries the error of `t` and of `|o|`, so the point is moved onto
/// the plane: `w = p_t − v0`, `n = e1 × e2`, `k = (w·n)/(n·n)`, `p = p_t − n·k`. What is left
/// of the plane distance:
/// * the computed normal's tilt (`γ2·|w|·|N|/|n|`, `N = |e1| ⊗ |e2|`) is left to [`t_err`],
///   which rejects re-hits within a larger bound at the same distance from `v0`;
/// * the correction `n·k` itself, wrong by `γ9` of its size (`w` one rounding, the two dot
///   products three each, the division and the product one each); it is the measured plane
///   distance of `p_t`, so this term is second order (`γ9·γ2·|p_t|`, 1e-11 m at 1 km);
/// * the final subtraction, half an ulp of each coordinate (`γ1·|p|`).
///
/// Nothing depends on the camera beyond that second-order term; a degenerate record returns
/// `p_t` with the bound `γ2·(|o| + |t·d|)` of its evaluation.
#[inline(always)]
pub fn plane_point(tr: &TriRec, o: V3, d: V3, t: f32) -> (V3, V3) {
    let pt = o + d * t;
    let n = tr.e1.cross(tr.e2);
    let nn = n.dot(n);
    if nn <= 0.0 || !nn.is_finite() {
        return (pt, (abs3(o) + abs3(d * t)) * gamma(2));
    }
    let w = pt - tr.v0;
    let corr = n * (w.dot(n) / nn);
    let p = pt - corr;
    // The computed normal's tilt (γ2·|w|·|N|/|n|) is not added: it grows with the triangle's
    // size and 1/sin of its smallest angle, and a re-hit within it is rejected by `t_err`
    // (whose bound is at least as large, γ6 against γ2 at the same |s| ≈ |w|).
    let err = abs3(corr) * gamma(9) + abs3(p) * gamma(1);
    (p, err)
}

/// The whole-triangle bound of the former spawn offset: the distance from a triangle's plane
/// below which [`tri_hit`] could get the sign of `t` wrong for a ray starting anywhere on the
/// triangle (`γ6·Σ|e2|·(|s| ⊗ |e1|)/|e1 × e2|` with `|s| ≤ |e1| + |e2|`). No longer used by the
/// renderer — it grows with the triangle's size and 1/sin of its smallest angle; re-hits are
/// rejected per ray by [`t_err`] instead. Kept for the verification tools.
pub fn mt_bound(tr: &TriRec) -> f32 {
    let a1 = abs3(tr.e1);
    let a2 = abs3(tr.e2);
    let s = a1 + a2;
    let sx = crate::math::v3(
        s.y * a1.z + s.z * a1.y,
        s.z * a1.x + s.x * a1.z,
        s.x * a1.y + s.y * a1.x,
    );
    let area2 = tr.e1.cross(tr.e2).len();
    if area2 <= 0.0 {
        return 0.0;
    }
    gamma(6) * a2.dot(sx) / area2
}

/// Spawn a secondary-ray origin from hit point `p` with per-component error bound `err`:
/// offset along the geometric normal `ng` (facing the side the new ray leaves from) by
/// `8·|ng|·err`, then round every moved component away from `p` (PBR §3.9.5,
/// `OffsetRayOrigin`). Re-hits of the surface the ray leaves are rejected by the test itself ([`t_err`]). The
/// factor: 2 absorbs the second-order terms (rounding of `d` itself, `s` growing by the
/// offset), and 4 covers the GPU's arithmetic, which the same bound must hold for —
/// Vulkan/WGSL allow 2.5 ulp for division and fused multiply-adds, so its γ terms are taken at
/// 4u. With 2 the CPU and GPU decided near-corner rays differently (T-G1 Cornell 80.8 dB);
/// with 8, 105.3 dB. No term depends on the camera or on the ray's origin; components that are
/// exact (a floor at z = 0) get no offset. `shaders/pt_common.wgsl` (`offset_by`) is identical.
#[inline(always)]
pub fn offset_by(p: V3, ng: V3, err: V3) -> V3 {
    let d = 8.0 * (ng.x.abs() * err.x + ng.y.abs() * err.y + ng.z.abs() * err.z);
    let off = ng * d;
    let mut po = p + off;
    let r = |x: f32, o: f32| {
        if o > 0.0 {
            next_up(x)
        } else if o < 0.0 {
            next_down(x)
        } else {
            x
        }
    };
    po.x = r(po.x, off.x);
    po.y = r(po.y, off.y);
    po.z = r(po.z, off.z);
    po
}

/// Spawn from a point known only by its coordinates (each assumed correct to γ₇ of its own
/// magnitude). The third argument, the previous ray's origin, is no longer used — it made the
/// offset grow with camera distance — and is kept for source compatibility.
#[inline(always)]
pub fn offset_origin(p: V3, ng: V3, _o: V3) -> V3 {
    offset_by(p, ng, abs3(p) * gamma(7))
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
    if t > t_err(tr, s, inv) {
        (t, u, v)
    } else {
        (f32::MAX, 0.0, 0.0)
    }
}

/// `2·γ6`: see [`t_err`].
pub const T_ERR_K: f32 = 2.0 * 6.0 * UNIT_ROUNDOFF / (1.0 - 6.0 * UNIT_ROUNDOFF);

/// Conservative bound on the error of `t` computed by [`tri_hit`] for this ray (PBR 3rd ed.
/// §3.9.6: a hit is accepted only beyond its own error). `t·det = e2·(s × e1)` with
/// `s = o − v0`: the subtraction rounds once per component, each cross-product component twice,
/// the dot product three times, so the numerator is off by at most `γ6·Σ|e2|·(|s| ⊗ |e1|)`
/// (`(a ⊗ b)_x = a_y·b_z + a_z·b_y`); divided by `|det|` and doubled for the second-order terms.
/// Local to the ray's start (`|s|`), so a re-hit of the triangle a ray left — or of a coplanar
/// neighbour — lies within it and is rejected, while hits on other surfaces a millimetre away
/// stay (their own `|s|` is small). The same operations in the same order as `tri_hit4` and the
/// WGSL `mt_hit`, so every backend accepts and rejects alike.
#[inline(always)]
pub fn t_err(tr: &TriRec, s: V3, inv: f32) -> f32 {
    let (a, e1, e2) = (abs3(s), abs3(tr.e1), abs3(tr.e2));
    let c = crate::math::v3(
        a.y * e1.z + a.z * e1.y,
        a.z * e1.x + a.x * e1.z,
        a.x * e1.y + a.y * e1.x,
    );
    T_ERR_K * (e2.x * c.x + e2.y * c.y + e2.z * c.z) * inv.abs()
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

    /// World-space hit point and its per-component error bound (see [`hit_point`]); for
    /// transformed instances the bound adds the instance transform's rounding.
    #[inline(always)]
    pub fn hit_point(&self, h: &Hit, tr: &TriRec, o: V3, d: V3) -> (V3, V3) {
        let (p, e) = plane_point(tr, o, d, h.t);
        match self.two {
            None => (p, e),
            Some(t) => t.world_hit_point(h, p, e, tr),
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
        match self.two {
            Some(t) => t.trace(o, d, tmax, any),
            None => self.trace_flat(o, d, tmax, any),
        }
    }

    /// Flat traversal, kept out of line: inlined into the integrator's bounce loop (through
    /// `trace`) it ran 15–27 % slower; see `docs/world/dense.md` §4.
    #[inline(never)]
    fn trace_flat(&self, o: V3, d: V3, tmax: f32, any: bool) -> Hit {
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
