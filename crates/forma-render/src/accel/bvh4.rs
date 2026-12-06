//! 4-wide BVH for CPU traversal: the binary SAH tree ([`Bvh`](super::bvh::Bvh)) collapsed so
//! every node holds up to four children whose boxes are tested together with 4-lane SIMD
//! (`wide::f32x4`: SSE2 on x86-64, NEON on aarch64, both baseline, so no runtime detection and
//! no `unsafe`). Leaves keep the binary tree's primitive ranges, so the primitive order (and
//! every primitive record) is unchanged.
//!
//! Traversal visits children nearest first and culls boxes against the caller's current bound
//! (which already carries the tie slack, [`cull`](super::tlas::cull)); every box test is the
//! scalar [`ray_aabb`](super::bvh::ray_aabb) per lane (same subtraction, product, min/max order),
//! and primitives are intersected by the caller with the scalar test. A hit's `t`, `u`, `v` and
//! the tie-break among equal `t` do not depend on the visiting order, so images are
//! bit-identical to the binary traversal.

use super::bvh::Node;
use crate::math::V3;
use wide::f32x4;

/// Children per node.
pub const WIDTH: usize = 4;
/// Marks an unused child slot.
pub const EMPTY: u32 = u32::MAX;

/// A 4-wide node (128 bytes): the children's boxes structure-of-arrays, then per child either an
/// inner node index (`count == 0`), a primitive range (`first`, `count > 0`) or [`EMPTY`].
#[derive(Clone, Copy, Debug)]
#[repr(C, align(64))]
pub struct Node4 {
    pub bmin: [[f32; 4]; 3],
    pub bmax: [[f32; 4]; 3],
    pub child: [u32; 4],
    pub count: [u32; 4],
}

impl Node4 {
    // Empty lanes hold a box at +∞ on every axis: both slab distances are ±∞ with the same sign
    // (the inverse direction is finite and non-zero), so the lane always misses.
    const BLANK: Node4 = Node4 {
        bmin: [[f32::INFINITY; 4]; 3],
        bmax: [[f32::INFINITY; 4]; 3],
        child: [EMPTY; 4],
        count: [0; 4],
    };
}

fn area(n: &Node) -> f32 {
    let e = n.bmax - n.bmin;
    e.x * e.y + e.y * e.z + e.z * e.x
}

/// Collapse a binary BVH (root at 0, children of inner node `i` at `left_first`, `+1`) into
/// 4-wide nodes: each node takes the binary node's children and repeatedly opens the inner
/// child with the largest surface area until it has four (the usual SAH-preserving collapse).
pub fn collapse(nodes: &[Node]) -> Vec<Node4> {
    let mut out = Vec::with_capacity(nodes.len() / 2 + 1);
    if nodes.is_empty() {
        return out;
    }
    out.push(Node4::BLANK);
    // (binary node whose children form a 4-wide node, its slot in `out`)
    let mut work = vec![(0u32, 0u32)];
    while let Some((bi, slot)) = work.pop() {
        let b = &nodes[bi as usize];
        let mut kids: Vec<u32> = if b.count > 0 {
            vec![bi]
        } else {
            vec![b.left_first, b.left_first + 1]
        };
        while kids.len() < WIDTH {
            // Open the largest inner child.
            let pick = kids
                .iter()
                .enumerate()
                .filter(|(_, &k)| nodes[k as usize].count == 0)
                .max_by(|a, b| area(&nodes[*a.1 as usize]).total_cmp(&area(&nodes[*b.1 as usize])))
                .map(|(i, _)| i);
            let Some(i) = pick else { break };
            let k = kids.remove(i);
            let n = &nodes[k as usize];
            kids.insert(i, n.left_first + 1);
            kids.insert(i, n.left_first);
        }
        let mut node = Node4::BLANK;
        for (lane, &k) in kids.iter().enumerate() {
            let n = &nodes[k as usize];
            for a in 0..3 {
                node.bmin[a][lane] = [n.bmin.x, n.bmin.y, n.bmin.z][a];
                node.bmax[a][lane] = [n.bmax.x, n.bmax.y, n.bmax.z][a];
            }
            if n.count > 0 {
                node.child[lane] = n.left_first;
                node.count[lane] = n.count;
            } else {
                let s = out.len() as u32;
                out.push(Node4::BLANK);
                node.child[lane] = s;
                node.count[lane] = 0;
                work.push((k, s));
            }
        }
        out[slot as usize] = node;
    }
    out
}

/// Box entry distances of a node's children and the mask of lanes hit, exactly
/// [`ray_aabb`](super::bvh::ray_aabb) per lane (empty lanes never hit).
#[inline(always)]
pub fn test(n: &Node4, o: &[f32x4; 3], inv: &[f32x4; 3], tmax: f32) -> (u32, [f32; 4]) {
    let mut tn = f32x4::splat(0.0);
    // The caller's bound can be +∞ (`cull(f32::MAX)`); finite boxes never need more than
    // `f32::MAX`, and empty lanes (+∞ entry) must stay misses.
    let mut tf = f32x4::splat(tmax.min(f32::MAX));
    for a in 0..3 {
        let t1 = (f32x4::from(n.bmin[a]) - o[a]) * inv[a];
        let t2 = (f32x4::from(n.bmax[a]) - o[a]) * inv[a];
        // max/min are exact, so the association differs from the scalar chain harmlessly.
        tn = tn.fast_max(t1.fast_min(t2));
        tf = tf.fast_min(t1.fast_max(t2));
    }
    (tn.simd_le(tf).to_bitmask(), tn.to_array())
}

/// What a leaf callback tells the traversal.
pub struct Visit {
    /// New culling bound (`cull(best.t)` of the caller).
    pub bound: f32,
    /// Stop traversal (any-hit found).
    pub stop: bool,
}

/// Traversal stack depth (entries); a 4-wide tree over 2³² primitives is 16 levels deep, each
/// level pushes at most 3 siblings.
pub const STACK: usize = 64;
/// A stack entry: child, count, entry distance.
pub type Entry = (u32, u32, f32);

/// Traverse `nodes` with ray origin `o` and safe inverse direction `inv`, initial culling
/// bound `bound`; `leaf(first, count)` intersects a primitive range and returns the new bound.
/// `stack` is caller-owned scratch (not cleared: entries are written before they are read).
/// Returns whether a callback stopped the traversal, and the number of inner nodes tested.
#[inline(always)]
pub fn traverse(
    nodes: &[Node4],
    o: V3,
    inv: V3,
    mut bound: f32,
    stack: &mut [Entry; STACK],
    mut leaf: impl FnMut(u32, u32) -> Visit,
) -> (bool, u32) {
    if nodes.is_empty() {
        return (false, 0);
    }
    let mut visits = 0u32;
    let ov = [f32x4::splat(o.x), f32x4::splat(o.y), f32x4::splat(o.z)];
    let iv = [
        f32x4::splat(inv.x),
        f32x4::splat(inv.y),
        f32x4::splat(inv.z),
    ];
    let mut sp = 0usize;
    let mut node = 0u32;
    loop {
        let n = &nodes[node as usize];
        visits += 1;
        let (mut mask, t) = test(n, &ov, &iv, bound);
        // Hit lanes, pushed far to near so the nearest is popped first.
        let mut lanes = [0usize; 4];
        let mut m = 0usize;
        while mask != 0 {
            let k = mask.trailing_zeros() as usize;
            mask &= mask - 1;
            let mut j = m;
            while j > 0 && t[lanes[j - 1]] < t[k] {
                lanes[j] = lanes[j - 1];
                j -= 1;
            }
            lanes[j] = k;
            m += 1;
        }
        for &k in &lanes[..m] {
            if sp < STACK {
                stack[sp] = (n.child[k], n.count[k], t[k]);
                sp += 1;
            }
        }
        // Pop the nearest entry still inside the bound; run leaves until an inner node.
        loop {
            if sp == 0 {
                return (false, visits);
            }
            sp -= 1;
            let (c, cnt, tn) = stack[sp];
            if tn > bound {
                continue;
            }
            if cnt == 0 {
                node = c;
                break;
            }
            let v = leaf(c, cnt);
            if v.stop {
                return (true, visits);
            }
            bound = v.bound;
        }
    }
}

/// Up to four triangles of one leaf, structure-of-arrays, for [`tri_hit4`]; `slot` is each
/// triangle's index in the BLAS triangle array and `key` its primitive key (tie-break).
#[derive(Clone, Copy, Debug)]
#[repr(C, align(64))]
pub struct TriPack {
    pub v0: [[f32; 4]; 3],
    pub e1: [[f32; 4]; 3],
    pub e2: [[f32; 4]; 3],
    pub slot: [u32; 4],
    pub key: [u32; 4],
}

/// Replace every leaf child's primitive range start by the index of a [`TriPack`] holding its
/// triangles (`count` is kept). `key(i)` is triangle `i`'s tie-break key.
pub fn pack_leaves(
    nodes: &mut [Node4],
    tris: &[crate::scene::pack::TriRec],
    key: impl Fn(usize) -> u32,
) -> Vec<TriPack> {
    let mut packs = Vec::new();
    for n in nodes.iter_mut() {
        for lane in 0..WIDTH {
            if n.child[lane] == EMPTY || n.count[lane] == 0 {
                continue;
            }
            let (first, count) = (n.child[lane] as usize, n.count[lane] as usize);
            debug_assert!(count <= WIDTH);
            let mut p = TriPack {
                v0: [[0.0; 4]; 3],
                e1: [[0.0; 4]; 3],
                e2: [[0.0; 4]; 3],
                slot: [EMPTY; 4],
                key: [EMPTY; 4],
            };
            for k in 0..count {
                let t = &tris[first + k];
                for (a, (v, (e, f))) in [t.v0.x, t.v0.y, t.v0.z]
                    .into_iter()
                    .zip(
                        [t.e1.x, t.e1.y, t.e1.z]
                            .into_iter()
                            .zip([t.e2.x, t.e2.y, t.e2.z]),
                    )
                    .enumerate()
                {
                    p.v0[a][k] = v;
                    p.e1[a][k] = e;
                    p.e2[a][k] = f;
                }
                p.slot[k] = (first + k) as u32;
                p.key[k] = key(first + k);
            }
            n.child[lane] = packs.len() as u32;
            packs.push(p);
        }
    }
    packs
}

#[inline(always)]
fn v4(a: [f32; 4]) -> f32x4 {
    f32x4::from(a)
}

/// Möller–Trumbore on four triangles at once: per lane exactly the operations of
/// [`tri_hit`](super::trace::tri_hit) in the same order (IEEE products, sums and one division;
/// no fused multiply-add), so each lane's `(t, u, v)` is bit-identical to the scalar test.
/// Returns `t` (`f32::MAX` on a miss), `u`, `v`.
#[inline(always)]
pub fn tri_hit4(p: &TriPack, o: &[f32x4; 3], d: &[f32x4; 3]) -> ([f32; 4], [f32; 4], [f32; 4]) {
    let (e1x, e1y, e1z) = (v4(p.e1[0]), v4(p.e1[1]), v4(p.e1[2]));
    let (e2x, e2y, e2z) = (v4(p.e2[0]), v4(p.e2[1]), v4(p.e2[2]));
    // h = d × e2
    let hx = d[1] * e2z - d[2] * e2y;
    let hy = d[2] * e2x - d[0] * e2z;
    let hz = d[0] * e2y - d[1] * e2x;
    let det = e1x * hx + e1y * hy + e1z * hz;
    let ok_det = det.abs().simd_ge(f32x4::splat(1e-12));
    let inv = f32x4::splat(1.0) / det;
    let sx = o[0] - v4(p.v0[0]);
    let sy = o[1] - v4(p.v0[1]);
    let sz = o[2] - v4(p.v0[2]);
    let u = (sx * hx + sy * hy + sz * hz) * inv;
    let ok_u = u.simd_ge(f32x4::splat(0.0)) & u.simd_le(f32x4::splat(1.0));
    // q = s × e1
    let qx = sy * e1z - sz * e1y;
    let qy = sz * e1x - sx * e1z;
    let qz = sx * e1y - sy * e1x;
    let v = (d[0] * qx + d[1] * qy + d[2] * qz) * inv;
    // The scalar test rejects `v < 0 || u + v > 1`; NaN passes it there and fails `t > T_MIN`.
    let bad_v = v.simd_lt(f32x4::splat(0.0)) | (u + v).simd_gt(f32x4::splat(1.0));
    let t = (e2x * qx + e2y * qy + e2z * qz) * inv;
    // t_err (trace.rs), same operations and order: K·(|e2|·(|s| ⊗ |e1|))·|inv|.
    let (ax, ay, az) = (sx.abs(), sy.abs(), sz.abs());
    let (b1x, b1y, b1z) = (e1x.abs(), e1y.abs(), e1z.abs());
    let cx = ay * b1z + az * b1y;
    let cy = az * b1x + ax * b1z;
    let cz = ax * b1y + ay * b1x;
    let terr = f32x4::splat(super::trace::T_ERR_K)
        * (e2x.abs() * cx + e2y.abs() * cy + e2z.abs() * cz)
        * inv.abs();
    let ok_t = t.simd_gt(terr);
    let hit = (ok_det & ok_u & ok_t).to_bitmask() & !bad_v.to_bitmask();
    let (ta, ua, va) = (t.to_array(), u.to_array(), v.to_array());
    let mut out = [f32::MAX; 4];
    for k in 0..4 {
        if hit & (1 << k) != 0 {
            out[k] = ta[k];
        }
    }
    (out, ua, va)
}
