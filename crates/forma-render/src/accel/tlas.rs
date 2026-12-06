//! Two-level acceleration: one bottom-level BVH (BLAS) per unique mesh, built once, in local
//! space; a top-level BVH (TLAS) over instance world bounds, rebuilt whenever transforms change.
//! Rays are transformed into instance space (`o' = M⁻¹o`, `d' = L⁻¹d`, not renormalised, so the
//! hit distance `t` is the same in both spaces).
//!
//! Closest hits are made independent of tree shape (and equal to the flat BVH's choice) by a
//! total order on ties: equal `t` → lower `(instance id, local primitive id)` wins, which is the
//! flat scene's global primitive order when instances are numbered in input-mesh order.
//!
//! Memory layout (CPU and GPU share it):
//! * BLAS `k`: `nodes[k]` (32 B each, [`Node`]), `tris[k]` (64 B each, [`TriRec`], local
//!   space, `mat` = local material slot, `flags` = local primitive id | smooth bit, and for
//!   smooth triangles `n` = the three vertex indices into `normals[k]`), and `normals[k]`
//!   (12 B per vertex, local `f32` shading normals: transformed at full precision and
//!   quantised once per hit, exactly as the flat path quantises world normals).
//! * [`InstRec`] (64 B, TLAS leaf order): world→local matrix, mesh, instance id, flags.
//! * [`InstCold`] (16 B, instance-id order): object id, material binding, light map, spare.

use super::bvh::{ray_aabb, safe_inv, Aabb, Bvh, Node};
use super::bvh4::{Node4, TriPack};
use super::trace::{tri_hit, Hit, STACK};
use super::xform::Affine;
use crate::math::{oct_encode, V3};
use crate::scene::pack::{TriRec, NONE, SMOOTH_BIT};
use wide::f32x4;

/// Instance flag: the transform is exactly the identity (rays skip the transform).
pub const INST_IDENTITY: u32 = 1;
/// Instance counts above this compute bounds and inverses on rayon tasks.
const PAR_TLAS: usize = 4096;

/// Instance flag: hidden (excluded from the TLAS).
pub const INST_HIDDEN: u32 = 2;

/// Hot per-instance record, 64 bytes, stored in TLAS leaf order.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "gpu", derive(bytemuck::Pod, bytemuck::Zeroable))]
#[repr(C)]
pub struct InstRec {
    /// `local_from_world`, stored rebased: columns 0–2 are the inverse linear part `L⁻¹`,
    /// column 3 is the *forward* translation `T`, and a world point maps as `L⁻¹·(x − T)`
    /// ([`inv_point`]). Subtracting `T` first is exact for points near the instance (Sterbenz),
    /// so a ray reaches instance space with an error at the instance's own scale instead of
    /// ε·|x| — what keeps instances far from the origin consistent with one another.
    pub inv: Affine,
    /// BLAS index (a unique mesh or one of its LOD levels).
    pub blas: u32,
    /// Instance id (input order); indexes [`InstCold`] and breaks ties.
    pub id: u32,
    pub flags: u32,
    pub _pad: u32,
}

/// Cold per-instance record, 16 bytes, read only at a hit.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "gpu", derive(bytemuck::Pod, bytemuck::Zeroable))]
#[repr(C)]
pub struct InstCold {
    /// `FrameMesh::object_id` written to the ID pass.
    pub obj: u32,
    /// Offset into [`TwoLevel::bindings`] (local slot → scene material), or [`NONE`] when the
    /// mesh's slots already are scene material indices.
    pub binding: u32,
    /// Offset into [`TwoLevel::light_map`] (local triangle → emissive table index), or [`NONE`].
    pub light_map: u32,
    pub _pad: u32,
}

const _: () = assert!(std::mem::size_of::<InstRec>() == 64);
const _: () = assert!(std::mem::size_of::<InstCold>() == 16);
const _: () = assert!(std::mem::size_of::<Affine>() == 48);

/// One bottom-level structure.
#[derive(Clone, Debug, Default)]
pub struct Blas {
    pub nodes: Vec<Node>,
    /// The same tree collapsed 4-wide for CPU traversal (the GPU kernels use `nodes`); its
    /// leaves index `packs`.
    pub nodes4: Vec<Node4>,
    /// Leaf triangles, four to a pack, for the 4-lane triangle test.
    pub packs: Vec<TriPack>,
    /// Local-space triangles in BVH leaf order.
    pub tris: Vec<TriRec>,
    /// Leaf order: original local triangle per slot.
    pub prim_idx: Vec<u32>,
    /// Local per-vertex shading normals (smooth meshes; empty otherwise).
    pub normals: Vec<V3>,
    /// `oct_encode(normal.norm())` per vertex, computed once on the CPU: identity instances
    /// use it on every backend, so their shading normals are bit-identical to the flat path.
    pub enc: Vec<u32>,
    /// Local bounds.
    pub bounds: Aabb,
    /// SAH cost right after the last full build (refit-quality reference).
    pub build_sah: f32,
}

impl Default for Aabb {
    fn default() -> Self {
        Aabb::EMPTY
    }
}

/// 4-wide nodes and leaf packs of a BLAS (also after a refit).
pub fn wide_nodes(nodes: &[Node], tris: &[TriRec]) -> (Vec<Node4>, Vec<TriPack>) {
    let mut n4 = super::bvh4::collapse(nodes);
    let packs = super::bvh4::pack_leaves(&mut n4, tris, |i| tris[i].flags & !SMOOTH_BIT);
    (n4, packs)
}

impl Blas {
    pub fn from_bvh(bvh: Bvh, tris: Vec<TriRec>, normals: Vec<V3>) -> Blas {
        let enc = normals.iter().map(|n| oct_encode(n.norm())).collect();
        let bounds = Aabb {
            min: bvh.nodes[0].bmin,
            max: bvh.nodes[0].bmax,
        };
        let build_sah = bvh.sah_cost();
        let (nodes4, packs) = wide_nodes(&bvh.nodes, &tris);
        Blas {
            nodes4,
            packs,
            nodes: bvh.nodes,
            tris,
            prim_idx: bvh.prim_idx,
            normals,
            enc,
            bounds,
            build_sah,
        }
    }

    /// Bytes held by this BLAS (nodes + triangles + leaf order).
    pub fn bytes(&self) -> usize {
        std::mem::size_of_val(self.nodes.as_slice())
            + std::mem::size_of_val(self.tris.as_slice())
            + std::mem::size_of_val(self.prim_idx.as_slice())
            + std::mem::size_of_val(self.normals.as_slice())
            + std::mem::size_of_val(self.enc.as_slice())
    }

    pub fn sah_cost(&self) -> f32 {
        Bvh {
            nodes: self.nodes.clone(),
            prim_idx: Vec::new(),
        }
        .sah_cost()
    }
}

/// The two-level scene: BLASes, instances and the TLAS.
#[derive(Clone, Debug, Default)]
pub struct TwoLevel {
    pub blas: Vec<Blas>,
    /// TLAS nodes; leaves index [`TwoLevel::insts`] directly.
    pub tlas: Vec<Node>,
    /// `tlas` collapsed 4-wide for CPU traversal (empty when no instance is visible).
    pub tlas4: Vec<Node4>,
    /// Hot instance records in TLAS leaf order.
    pub insts: Vec<InstRec>,
    /// Forward transforms (`world_from_local`) by instance id.
    pub fwd: Vec<Affine>,
    /// Cold records by instance id.
    pub cold: Vec<InstCold>,
    /// Material binding tables (see [`InstCold::binding`]).
    pub bindings: Vec<u32>,
    /// Emissive-triangle index per local triangle for emissive instances.
    pub light_map: Vec<u32>,
    /// World-space records of emissive instance triangles, indexed by `LightTri::tri`.
    pub light_recs: Vec<TriRec>,
    /// Instance count in the TLAS (visible ones).
    pub visible: usize,
}

/// Per-ray traversal counters (for tests and tools).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TraceStats {
    /// 4-wide inner nodes tested (TLAS and BLAS).
    pub inner_nodes: u64,
    pub tlas_nodes: u32,
    pub blas_nodes: u32,
    pub instances: u32,
    pub tris: u32,
}

impl TwoLevel {
    /// Instanced (rendered) triangles: Σ over visible instances of their BLAS triangles.
    pub fn instanced_triangles(&self) -> u64 {
        self.insts
            .iter()
            .map(|r| self.blas[r.blas as usize].tris.len() as u64)
            .sum()
    }

    /// Unique triangles stored (all BLASes).
    pub fn unique_triangles(&self) -> u64 {
        self.blas.iter().map(|b| b.tris.len() as u64).sum()
    }

    /// Bytes of the bottom level (all BLASes).
    pub fn blas_bytes(&self) -> usize {
        self.blas.iter().map(Blas::bytes).sum()
    }

    /// Bytes of the top level and instance tables (TLAS nodes, hot and cold records, forward
    /// transforms).
    pub fn instance_bytes(&self) -> usize {
        std::mem::size_of_val(self.tlas.as_slice())
            + std::mem::size_of_val(self.insts.as_slice())
            + std::mem::size_of_val(self.cold.as_slice())
            + std::mem::size_of_val(self.fwd.as_slice())
    }

    /// (Re)build the TLAS from the forward transforms and BLAS choice per instance id.
    /// `blas_of[id]` selects the BLAS (LOD level); `hidden[id]` leaves an instance out.
    pub fn build_tlas(&mut self, blas_of: &[u32], hidden: &[bool]) {
        let n = self.fwd.len();
        let world = |id: usize| -> Option<Aabb> {
            if hidden.get(id).copied().unwrap_or(false) {
                return None;
            }
            let b = self.fwd[id].bounds(&self.blas[blas_of[id] as usize].bounds);
            (b.min.x <= b.max.x).then_some(b) // empty meshes are skipped
        };
        let rec = |id: u32| {
            let f = &self.fwd[id as usize];
            InstRec {
                inv: rebased_inverse(f),
                blas: blas_of[id as usize],
                id,
                flags: if f.is_identity() { INST_IDENTITY } else { 0 },
                _pad: 0,
            }
        };
        #[cfg(feature = "cpu")]
        let wb: Vec<Option<Aabb>> = if n > PAR_TLAS {
            use rayon::prelude::*;
            (0..n).into_par_iter().map(world).collect()
        } else {
            (0..n).map(world).collect()
        };
        #[cfg(not(feature = "cpu"))]
        let wb: Vec<Option<Aabb>> = (0..n).map(world).collect();
        let mut ids = Vec::with_capacity(n);
        let mut bounds = Vec::with_capacity(n);
        let mut cents = Vec::with_capacity(n);
        for (id, b) in wb.into_iter().enumerate() {
            if let Some(b) = b {
                ids.push(id as u32);
                cents.push((b.min + b.max) * 0.5);
                bounds.push(b);
            }
        }
        // Same split decisions as `Bvh::build`; one binning pass per node for all axes.
        let bvh = Bvh::build_par_with(&bounds, &cents, 1024);
        #[cfg(feature = "cpu")]
        {
            use rayon::prelude::*;
            self.insts = if ids.len() > PAR_TLAS {
                bvh.prim_idx
                    .par_iter()
                    .map(|&k| rec(ids[k as usize]))
                    .collect()
            } else {
                bvh.prim_idx.iter().map(|&k| rec(ids[k as usize])).collect()
            };
        }
        #[cfg(not(feature = "cpu"))]
        {
            self.insts = bvh.prim_idx.iter().map(|&k| rec(ids[k as usize])).collect();
        }
        self.visible = ids.len();
        self.tlas = if ids.is_empty() {
            vec![Node {
                bmin: Aabb::EMPTY.min,
                bmax: Aabb::EMPTY.max,
                left_first: 0,
                count: 0,
            }]
        } else {
            bvh.nodes
        };
        self.tlas4 = if ids.is_empty() {
            Vec::new()
        } else {
            super::bvh4::collapse(&self.tlas)
        };
    }

    /// Closest hit (or any hit) with `t < tmax`.
    #[inline]
    pub fn trace(&self, o: V3, d: V3, tmax: f32, any: bool) -> Hit {
        self.trace_stats(o, d, tmax, any, &mut TraceStats::default())
    }

    /// [`TwoLevel::trace`] with traversal counters.
    pub fn trace_stats(&self, o: V3, d: V3, tmax: f32, any: bool, st: &mut TraceStats) -> Hit {
        let mut best = Hit {
            t: tmax,
            tri: NONE,
            u: 0.0,
            v: 0.0,
            inst: NONE,
        };
        if self.insts.is_empty() || self.tlas4.is_empty() {
            return best;
        }
        let inv = safe_inv(d);
        let mut best_key = (NONE, NONE);
        let mut inner = 0u32;
        // Per-thread traversal stacks: no per-ray initialisation of 2 × 768 bytes.
        thread_local! {
            static STACKS: std::cell::RefCell<Box<[[super::bvh4::Entry; super::bvh4::STACK]; 2]>> =
                std::cell::RefCell::new(Box::new([[(0, 0, 0.0); super::bvh4::STACK]; 2]));
        }
        STACKS.with_borrow_mut(|stacks| {
            let [sa, sb] = &mut **stacks;
            let (_, tv) = super::bvh4::traverse(&self.tlas4, o, inv, tmax, sa, |first, count| {
                st.tlas_nodes += 1;
                for k in first..first + count {
                    let r = &self.insts[k as usize];
                    st.instances += 1;
                    let (lo, ld, linv) = if r.flags & INST_IDENTITY != 0 {
                        (o, d, inv)
                    } else {
                        let ld = r.inv.vector(d);
                        (inv_point(&r.inv, o), ld, safe_inv(ld))
                    };
                    let b = &self.blas[r.blas as usize];
                    if trace_blas4(
                        b,
                        lo,
                        ld,
                        linv,
                        tmax,
                        any,
                        (r.id, k),
                        &mut best,
                        &mut best_key,
                        st,
                        &mut inner,
                        sb,
                    ) && any
                    {
                        return super::bvh4::Visit {
                            bound: cull(best.t),
                            stop: true,
                        };
                    }
                }
                super::bvh4::Visit {
                    bound: cull(best.t),
                    stop: false,
                }
            });
            st.inner_nodes += u64::from(tv + inner);
        });
        best
    }

    /// The binary traversal (the reference the 4-wide one must reproduce bit for bit).
    pub fn trace_stats_binary(
        &self,
        o: V3,
        d: V3,
        tmax: f32,
        any: bool,
        st: &mut TraceStats,
    ) -> Hit {
        let mut best = Hit {
            t: tmax,
            tri: NONE,
            u: 0.0,
            v: 0.0,
            inst: NONE,
        };
        if self.insts.is_empty() {
            return best;
        }
        let inv = safe_inv(d);
        let root = &self.tlas[0];
        if ray_aabb(o, inv, root.bmin, root.bmax, tmax) == f32::MAX {
            return best;
        }
        let mut best_key = (NONE, NONE);
        let mut stack = [0u32; STACK];
        let mut sp = 0usize;
        let mut ni = 0u32;
        loop {
            let n = &self.tlas[ni as usize];
            st.tlas_nodes += 1;
            if n.count > 0 {
                for k in n.left_first..n.left_first + n.count {
                    let r = &self.insts[k as usize];
                    st.instances += 1;
                    let (lo, ld, linv) = if r.flags & INST_IDENTITY != 0 {
                        (o, d, inv)
                    } else {
                        let ld = r.inv.vector(d);
                        (inv_point(&r.inv, o), ld, safe_inv(ld))
                    };
                    let b = &self.blas[r.blas as usize];
                    let key = (r.id, k);
                    if trace_blas(
                        b,
                        lo,
                        ld,
                        linv,
                        tmax,
                        any,
                        key,
                        &mut best,
                        &mut best_key,
                        st,
                    ) && any
                    {
                        return best;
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
            let na = &self.tlas[a as usize];
            let nb = &self.tlas[b as usize];
            let mut d1 = ray_aabb(o, inv, na.bmin, na.bmax, cull(best.t));
            let mut d2 = ray_aabb(o, inv, nb.bmin, nb.bmax, cull(best.t));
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

    /// World-space triangle record for a hit (instance-space record transformed, ids and
    /// material resolved through the instance).
    #[inline]
    pub fn hit_tri(&self, h: &Hit) -> TriRec {
        let r = &self.insts[h.inst as usize];
        self.world_tri(r, h.tri)
    }

    /// Extra per-component error bound of a world-space hit point on a transformed instance:
    /// the forward transform of the local hit (γ₃·(|L|·|x| + |T|)), and the transform of
    /// world points back into instance space for the next rays, mapped to world by `|L|`
    /// (γ₃·|L|·(|L⁻¹|·|p| + |T⁻¹|)), doubled to cover the rounding of the stored inverse
    /// (PBR §3.9.3). Zero for identity instances.
    pub fn instance_error(&self, h: &Hit, p: V3) -> V3 {
        let r = &self.insts[h.inst as usize];
        if r.flags & INST_IDENTITY != 0 {
            return V3::ZERO;
        }
        let lt = &self.blas[r.blas as usize].tris[h.tri as usize];
        let a = |v: V3| crate::math::v3(v.x.abs(), v.y.abs(), v.z.abs());
        let xl = a(lt.v0) + a(lt.e1 * h.u) + a(lt.e2 * h.v);
        let f = &self.fwd[r.id as usize];
        let fi = &r.inv;
        let absm = |m: &Affine, v: V3| {
            crate::math::v3(
                m.m[0][0].abs() * v.x + m.m[0][1].abs() * v.y + m.m[0][2].abs() * v.z,
                m.m[1][0].abs() * v.x + m.m[1][1].abs() * v.y + m.m[1][2].abs() * v.z,
                m.m[2][0].abs() * v.x + m.m[2][1].abs() * v.y + m.m[2][2].abs() * v.z,
            )
        };
        let tr = |m: &Affine| crate::math::v3(m.m[0][3].abs(), m.m[1][3].abs(), m.m[2][3].abs());
        let g = super::trace::gamma(3);
        let fwd = (absm(f, xl) + tr(f)) * g;
        // Back into instance space: L⁻¹·(p − T); the subtraction and three products round.
        let back = absm(
            f,
            absm(
                fi,
                a(p - crate::math::v3(fi.m[0][3], fi.m[1][3], fi.m[2][3])),
            ) * super::trace::gamma(4),
        ) * 2.0;
        let _ = tr(fi);
        fwd + back
    }

    /// Error bound of a two-level hit point `p` ([`super::trace::plane_point`] on the world
    /// record `tr`, bound `e`). Identity instances: the record is the tested triangle, so add
    /// its [`super::trace::mt_bound`]. Transformed instances: the test ran in instance space on
    /// the local record, so add its `mt_bound` carried to world by `|L|` (enough for the plane
    /// distance: a world offset `δ` along the world normal is `δ/|L⁻ᵀn_l| ≥ δ/|Lᵀn_w|` locally)
    /// and [`TwoLevel::instance_error`] (the rebuilt world record against the local plane, and
    /// the inverse transform of the spawned origin).
    pub fn world_hit_point(&self, h: &Hit, p: V3, e: V3, tr: &TriRec) -> (V3, V3) {
        let r = &self.insts[h.inst as usize];
        if r.flags & INST_IDENTITY != 0 {
            let m = super::trace::mt_bound(tr);
            return (p, e + crate::math::v3(m, m, m));
        }
        let lt = &self.blas[r.blas as usize].tris[h.tri as usize];
        let m = super::trace::mt_bound(lt);
        let f = &self.fwd[r.id as usize].m;
        let row = |i: usize| (f[i][0].abs() + f[i][1].abs() + f[i][2].abs()) * m;
        let mt = crate::math::v3(row(0), row(1), row(2));
        (p, e + mt + self.instance_error(h, p))
    }

    /// World-space record of triangle slot `slot` of the BLAS of instance record `r`.
    pub fn world_tri(&self, r: &InstRec, slot: u32) -> TriRec {
        let b = &self.blas[r.blas as usize];
        let mut t = b.tris[slot as usize];
        let c = &self.cold[r.id as usize];
        let local = t.flags & !SMOOTH_BIT;
        let ident = r.flags & INST_IDENTITY != 0;
        if !ident {
            let f = &self.fwd[r.id as usize];
            t.v0 = f.point(t.v0);
            t.e1 = f.vector(t.e1);
            t.e2 = f.vector(t.e2);
        }
        if t.flags & SMOOTH_BIT != 0 {
            for n in &mut t.n {
                *n = if ident {
                    b.enc[*n as usize]
                } else {
                    let v = b.normals[*n as usize];
                    oct_encode(r.inv.transpose_vector(v).norm().norm())
                };
            }
        }
        if c.binding != NONE {
            t.mat = self.bindings[(c.binding + t.mat) as usize];
        }
        t.obj = c.obj;
        t.light = if c.light_map != NONE {
            self.light_map[(c.light_map + local) as usize]
        } else {
            NONE
        };
        t
    }
}

/// The rebased inverse stored in [`InstRec::inv`] (identity for the identity).
pub fn rebased_inverse(f: &Affine) -> Affine {
    if f.is_identity() {
        return Affine::IDENTITY;
    }
    let mut m = f.inverse().unwrap_or(Affine::IDENTITY);
    for i in 0..3 {
        m.m[i][3] = f.m[i][3];
    }
    m
}

/// World point → instance space with a rebased inverse: `L⁻¹·(x − T)`.
#[inline(always)]
pub fn inv_point(inv: &Affine, x: V3) -> V3 {
    inv.vector(x - crate::math::v3(inv.m[0][3], inv.m[1][3], inv.m[2][3]))
}

/// Box-culling distance: boxes are tested against a slightly larger `t` than the best hit, so
/// a surface lying on a box face (its entry distance rounds a few ulps past the hit) is still
/// visited and an exactly tied copy can win by the documented `(instance id, primitive id)`
/// order. Only more nodes are visited; acceptance still needs `t < best` or an exact tie.
#[inline(always)]
pub(crate) fn cull(t: f32) -> f32 {
    t * (1.0 + CULL_SLACK)
}

/// Relative slack of [`cull`] (the flat traversal and `pt_common.wgsl` use the same).
pub const CULL_SLACK: f32 = 1e-5;

/// [`trace_blas`] over the 4-wide nodes.
#[inline(always)]
#[expect(
    clippy::too_many_arguments,
    reason = "hot inner loop; a struct would add copies"
)]
fn trace_blas4(
    b: &Blas,
    o: V3,
    d: V3,
    inv: V3,
    tmax: f32,
    any: bool,
    (id, slot): (u32, u32),
    best: &mut Hit,
    best_key: &mut (u32, u32),
    st: &mut TraceStats,
    inner: &mut u32,
    stack: &mut [super::bvh4::Entry; super::bvh4::STACK],
) -> bool {
    if b.tris.is_empty() {
        return false;
    }
    let mut found = false;
    let ov = [f32x4::splat(o.x), f32x4::splat(o.y), f32x4::splat(o.z)];
    let dv = [f32x4::splat(d.x), f32x4::splat(d.y), f32x4::splat(d.z)];
    let (_, v) = super::bvh4::traverse(&b.nodes4, o, inv, cull(best.t), stack, |pack, count| {
        st.blas_nodes += 1;
        let p = &b.packs[pack as usize];
        let (ts, us, vs) = super::bvh4::tri_hit4(p, &ov, &dv);
        st.tris += count;
        // Lanes in slot order, the scalar loop's order.
        for k in 0..count as usize {
            let t = ts[k];
            let key = (id, p.key[k]);
            if t < best.t || (t == best.t && t < tmax && key < *best_key) {
                *best = Hit {
                    t,
                    tri: p.slot[k],
                    u: us[k],
                    v: vs[k],
                    inst: slot,
                };
                *best_key = key;
                found = true;
                if any {
                    return super::bvh4::Visit {
                        bound: 0.0,
                        stop: true,
                    };
                }
            }
        }
        super::bvh4::Visit {
            bound: cull(best.t),
            stop: false,
        }
    });
    *inner += v;
    found
}

/// Traverse one BLAS in instance space (instance id `id`, TLAS slot `slot`), updating `best`
/// / `best_key`. Returns `true` when this BLAS produced the current best hit. Binary nodes:
/// the reference for [`trace_blas4`].
#[expect(
    clippy::too_many_arguments,
    reason = "hot inner loop; a struct would add copies"
)]
fn trace_blas(
    b: &Blas,
    o: V3,
    d: V3,
    inv: V3,
    tmax: f32,
    any: bool,
    (id, slot): (u32, u32),
    best: &mut Hit,
    best_key: &mut (u32, u32),
    st: &mut TraceStats,
) -> bool {
    let nodes = &b.nodes;
    if b.tris.is_empty() || ray_aabb(o, inv, nodes[0].bmin, nodes[0].bmax, cull(best.t)) == f32::MAX
    {
        return false;
    }
    let mut found = false;
    let mut stack = [0u32; STACK];
    let mut sp = 0usize;
    let mut ni = 0u32;
    loop {
        let n = &nodes[ni as usize];
        st.blas_nodes += 1;
        if n.count > 0 {
            for i in n.left_first..n.left_first + n.count {
                let tr = &b.tris[i as usize];
                st.tris += 1;
                let (t, u, v) = tri_hit(tr, o, d);
                let key = (id, tr.flags & !SMOOTH_BIT);
                if t < best.t || (t == best.t && t < tmax && key < *best_key) {
                    *best = Hit {
                        t,
                        tri: i,
                        u,
                        v,
                        inst: slot,
                    };
                    *best_key = key;
                    found = true;
                    if any {
                        return true;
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
        let (mut a, mut c) = (n.left_first, n.left_first + 1);
        let na = &nodes[a as usize];
        let nc = &nodes[c as usize];
        let mut d1 = ray_aabb(o, inv, na.bmin, na.bmax, cull(best.t));
        let mut d2 = ray_aabb(o, inv, nc.bmin, nc.bmax, cull(best.t));
        if d1 > d2 {
            std::mem::swap(&mut d1, &mut d2);
            std::mem::swap(&mut a, &mut c);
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
                stack[sp] = c;
                sp += 1;
            }
        }
    }
    found
}
