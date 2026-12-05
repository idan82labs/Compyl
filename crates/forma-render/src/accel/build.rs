//! Parallel binned-SAH BVH2 build. Makes exactly the split decisions of [`Bvh::build`]
//! (16 bins on three axes, leaf when the SAH says so and the leaf holds at most 4 primitives),
//! so the trees have the same SAH cost and leaf contents; only node numbering differs.
//! Subtrees above [`PAR_MIN`] primitives are built on separate rayon tasks and binning of nodes
//! above [`PAR_BIN_MIN`] primitives is split across tasks. Min/max reductions and integer
//! counts are order independent, so the output is bit-identical for any thread count.

use super::bvh::{Aabb, Bvh, Node};
use crate::math::V3;

const BINS: usize = 16;
const MAX_LEAF: u32 = 4;
/// Subtrees with more primitives than this are built in parallel.
pub const PAR_MIN: usize = 8192;
/// Nodes with more primitives than this bin in parallel.
pub const PAR_BIN_MIN: usize = 1 << 17;

#[derive(Clone, Copy)]
struct Bins {
    bb: [[Aabb; BINS]; 3],
    bc: [[u32; BINS]; 3],
}

impl Bins {
    fn empty() -> Bins {
        Bins {
            bb: [[Aabb::EMPTY; BINS]; 3],
            bc: [[0; BINS]; 3],
        }
    }
    fn merge(mut self, o: &Bins) -> Bins {
        for a in 0..3 {
            for i in 0..BINS {
                self.bb[a][i].grow_box(&o.bb[a][i]);
                self.bc[a][i] += o.bc[a][i];
            }
        }
        self
    }
}

struct Ctx<'a> {
    bounds: &'a [Aabb],
    centroids: &'a [V3],
    par_min: usize,
}

impl Ctx<'_> {
    fn node_bounds(&self, prims: &[u32]) -> (Aabb, Aabb) {
        let f = |prims: &[u32]| {
            let mut nb = Aabb::EMPTY;
            let mut cb = Aabb::EMPTY;
            for &p in prims {
                nb.grow_box(&self.bounds[p as usize]);
                cb.grow(self.centroids[p as usize]);
            }
            (nb, cb)
        };
        #[cfg(feature = "cpu")]
        if prims.len() > PAR_BIN_MIN {
            use rayon::prelude::*;
            return prims.par_chunks(PAR_BIN_MIN / 4).map(f).reduce(
                || (Aabb::EMPTY, Aabb::EMPTY),
                |mut a, b| {
                    a.0.grow_box(&b.0);
                    a.1.grow_box(&b.1);
                    a
                },
            );
        }
        f(prims)
    }

    fn bin(&self, prims: &[u32], cb: &Aabb) -> Bins {
        let lo = cb.min;
        let ext = cb.max - cb.min;
        let scale = [
            BINS as f32 / ext.x,
            BINS as f32 / ext.y,
            BINS as f32 / ext.z,
        ];
        let f = |prims: &[u32]| {
            let mut b = Bins::empty();
            for &p in prims {
                let c = self.centroids[p as usize];
                let bx = &self.bounds[p as usize];
                for axis in 0..3 {
                    if ext[axis] < 1e-9 {
                        continue;
                    }
                    let k = (((c[axis] - lo[axis]) * scale[axis]) as usize).min(BINS - 1);
                    b.bc[axis][k] += 1;
                    b.bb[axis][k].grow_box(bx);
                }
            }
            b
        };
        #[cfg(feature = "cpu")]
        if prims.len() > PAR_BIN_MIN {
            use rayon::prelude::*;
            return prims
                .par_chunks(PAR_BIN_MIN / 4)
                .map(f)
                .reduce(Bins::empty, |a, b| a.merge(&b));
        }
        f(prims)
    }

    /// Split decision for a node, exactly as [`Bvh::build`]: `None` = leaf.
    fn split(&self, prims: &[u32], nb: &Aabb, cb: &Aabb) -> Option<(usize, f32)> {
        let count = prims.len() as u32;
        if count <= 1 {
            return None;
        }
        let bins = self.bin(prims, cb);
        let mut best = (f32::MAX, 0usize, 0f32);
        for axis in 0..3 {
            let lo = cb.min[axis];
            let hi = cb.max[axis];
            if hi - lo < 1e-9 {
                continue;
            }
            let scale = BINS as f32 / (hi - lo);
            let (bb, bc) = (&bins.bb[axis], &bins.bc[axis]);
            let mut la = [0f32; BINS - 1];
            let mut lc = [0u32; BINS - 1];
            let mut acc = Aabb::EMPTY;
            let mut c = 0;
            for i in 0..BINS - 1 {
                acc.grow_box(&bb[i]);
                c += bc[i];
                la[i] = acc.area();
                lc[i] = c;
            }
            acc = Aabb::EMPTY;
            c = 0;
            for i in (1..BINS).rev() {
                acc.grow_box(&bb[i]);
                c += bc[i];
                let cost = la[i - 1] * lc[i - 1] as f32 + acc.area() * c as f32;
                if lc[i - 1] > 0 && c > 0 && cost < best.0 {
                    best = (cost, axis, lo + i as f32 / scale);
                }
            }
        }
        let leaf_cost = nb.area() * count as f32;
        if best.0 == f32::MAX || (best.0 + nb.area() >= leaf_cost && count <= MAX_LEAF) {
            return None;
        }
        Some((best.1, best.2))
    }

    /// In-place partition, the same swap sequence as [`Bvh::build`].
    fn partition(&self, prims: &mut [u32], axis: usize, split: f32) -> usize {
        let (mut i, mut j) = (0usize, prims.len());
        while i < j {
            if self.centroids[prims[i] as usize][axis] < split {
                i += 1;
            } else {
                j -= 1;
                prims.swap(i, j);
            }
        }
        i
    }

    /// Sequential subtree over `prims` (absolute leaf slot `first`); root at index 0.
    fn seq(&self, prims: &mut [u32], first: u32) -> Vec<Node> {
        let mut nodes = Vec::with_capacity(prims.len());
        nodes.push(Node {
            left_first: 0,
            count: prims.len() as u32,
            ..Default::default()
        });
        let mut stack = vec![0usize];
        while let Some(ni) = stack.pop() {
            let (lo, count) = (nodes[ni].left_first as usize, nodes[ni].count as usize);
            let range = &mut prims[lo..lo + count];
            let (nb, cb) = self.node_bounds(range);
            nodes[ni].bmin = nb.min;
            nodes[ni].bmax = nb.max;
            nodes[ni].left_first = first + lo as u32;
            let Some((axis, split)) = self.split(range, &nb, &cb) else {
                continue;
            };
            let k = self.partition(range, axis, split);
            if k == 0 || k == count {
                continue;
            }
            let l = nodes.len();
            nodes.push(Node {
                left_first: lo as u32,
                count: k as u32,
                ..Default::default()
            });
            nodes.push(Node {
                left_first: (lo + k) as u32,
                count: (count - k) as u32,
                ..Default::default()
            });
            nodes[ni].left_first = l as u32;
            nodes[ni].count = 0;
            stack.push(l);
            stack.push(l + 1);
        }
        nodes
    }

    /// Parallel phase: split until subtrees are at most [`PAR_MIN`] primitives.
    fn sub(&self, prims: &mut [u32], first: u32) -> Sub {
        if prims.len() <= self.par_min {
            return Sub::Seq(self.seq(prims, first));
        }
        let (nb, cb) = self.node_bounds(prims);
        let count = prims.len() as u32;
        let leaf = || {
            Sub::Seq(vec![Node {
                bmin: nb.min,
                left_first: first,
                bmax: nb.max,
                count,
            }])
        };
        let Some((axis, split)) = self.split(prims, &nb, &cb) else {
            return leaf();
        };
        let k = self.partition(prims, axis, split);
        if k == 0 || k == prims.len() {
            return leaf();
        }
        let (l, r) = prims.split_at_mut(k);
        let (ls, rs) = par_join(|| self.sub(l, first), || self.sub(r, first + k as u32));
        Sub::Split(nb, Box::new(ls), Box::new(rs))
    }
}

/// Result of the parallel phase: sequential subtrees joined by the top nodes.
enum Sub {
    Seq(Vec<Node>),
    Split(Aabb, Box<Sub>, Box<Sub>),
}

/// Write `sub` with its root at `slot`; children always land after their parent.
fn flatten(sub: Sub, out: &mut Vec<Node>, slot: usize) {
    match sub {
        Sub::Seq(v) => {
            let rest = out.len() as u32;
            let root = slot as u32;
            let fix = |n: &Node| {
                let mut n = *n;
                if n.count == 0 {
                    let j = n.left_first;
                    n.left_first = if j == 0 { root } else { rest + j - 1 };
                }
                n
            };
            let mut it = v.iter().map(fix);
            if let Some(r) = it.next() {
                out[slot] = r;
            }
            out.extend(it);
        }
        Sub::Split(nb, l, r) => {
            let pair = out.len();
            out.push(Node::default());
            out.push(Node::default());
            out[slot] = Node {
                bmin: nb.min,
                left_first: pair as u32,
                bmax: nb.max,
                count: 0,
            };
            flatten(*l, out, pair);
            flatten(*r, out, pair + 1);
        }
    }
}

#[cfg(feature = "cpu")]
fn par_join<A: Send, B: Send>(
    a: impl FnOnce() -> A + Send,
    b: impl FnOnce() -> B + Send,
) -> (A, B) {
    rayon::join(a, b)
}

#[cfg(not(feature = "cpu"))]
fn par_join<A, B>(a: impl FnOnce() -> A, b: impl FnOnce() -> B) -> (A, B) {
    (a(), b())
}

impl Bvh {
    /// Parallel build with the split decisions of [`Bvh::build`] (see the module docs).
    pub fn build_par(bounds: &[Aabb], centroids: &[V3]) -> Bvh {
        Bvh::build_par_with(bounds, centroids, PAR_MIN)
    }

    /// [`Bvh::build_par`] with subtrees above `par_min` primitives on separate tasks (the TLAS
    /// uses a finer grain: its rebuild runs every frame).
    pub fn build_par_with(bounds: &[Aabb], centroids: &[V3], par_min: usize) -> Bvh {
        let n = bounds.len() as u32;
        let mut prim_idx: Vec<u32> = (0..n).collect();
        if n == 0 {
            return Bvh::build(bounds, centroids);
        }
        let ctx = Ctx {
            bounds,
            centroids,
            par_min: par_min.max(64),
        };
        let sub = ctx.sub(&mut prim_idx, 0);
        let mut nodes = Vec::with_capacity(bounds.len());
        nodes.push(Node::default());
        flatten(sub, &mut nodes, 0);
        Bvh { nodes, prim_idx }
    }
}
