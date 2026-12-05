//! Binned-SAH BVH2 with a flat 32-byte node layout that uploads unchanged to a GPU storage
//! buffer (WGSL: `struct Node { bmin: vec3f, left_first: u32, bmax: vec3f, count: u32 }`).
//! count > 0  => leaf, primitives [left_first, left_first+count) of `prim_idx`.
//! count == 0 => interior, children at left_first and left_first+1 (children are always
//! allocated after their parent, so a reverse sweep is a valid bottom-up refit order).
use crate::v3::{v3, V3};

#[derive(Clone, Copy, Debug, Default)]
#[repr(C)]
pub struct Node {
    pub bmin: V3,
    pub left_first: u32,
    pub bmax: V3,
    pub count: u32,
}

#[derive(Clone, Copy, Debug)]
pub struct Aabb {
    pub min: V3,
    pub max: V3,
}
impl Aabb {
    pub const EMPTY: Aabb = Aabb { min: v3(f32::MAX, f32::MAX, f32::MAX), max: v3(-f32::MAX, -f32::MAX, -f32::MAX) };
    #[inline(always)]
    pub fn grow(&mut self, p: V3) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }
    #[inline(always)]
    pub fn grow_box(&mut self, b: &Aabb) {
        self.min = self.min.min(b.min);
        self.max = self.max.max(b.max);
    }
    #[inline(always)]
    pub fn area(&self) -> f32 {
        let e = self.max - self.min;
        if e.x < 0.0 {
            return 0.0;
        }
        e.x * e.y + e.y * e.z + e.z * e.x
    }
}

pub struct Bvh {
    pub nodes: Vec<Node>,
    pub prim_idx: Vec<u32>,
}

const BINS: usize = 16;
const MAX_LEAF: u32 = 4;

impl Bvh {
    /// Build over primitive bounds and centroids.
    pub fn build(bounds: &[Aabb], centroids: &[V3]) -> Bvh {
        let n = bounds.len() as u32;
        let mut prim_idx: Vec<u32> = (0..n).collect();
        let mut nodes = Vec::with_capacity((2 * n as usize).max(1));
        nodes.push(Node { left_first: 0, count: n, ..Default::default() });
        let mut stack = vec![0usize];
        while let Some(ni) = stack.pop() {
            let (first, count) = (nodes[ni].left_first, nodes[ni].count);
            let mut nb = Aabb::EMPTY;
            let mut cb = Aabb::EMPTY;
            for &p in &prim_idx[first as usize..(first + count) as usize] {
                nb.grow_box(&bounds[p as usize]);
                cb.grow(centroids[p as usize]);
            }
            nodes[ni].bmin = nb.min;
            nodes[ni].bmax = nb.max;
            if count <= 1 {
                continue;
            }
            // Binned SAH over all three axes.
            let mut best = (f32::MAX, 0usize, 0f32);
            for axis in 0..3 {
                let lo = cb.min[axis];
                let hi = cb.max[axis];
                if hi - lo < 1e-9 {
                    continue;
                }
                let scale = BINS as f32 / (hi - lo);
                let mut bb = [Aabb::EMPTY; BINS];
                let mut bc = [0u32; BINS];
                for &p in &prim_idx[first as usize..(first + count) as usize] {
                    let b = (((centroids[p as usize][axis] - lo) * scale) as usize).min(BINS - 1);
                    bc[b] += 1;
                    bb[b].grow_box(&bounds[p as usize]);
                }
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
            // Traversal cost ~1 node vs 1 triangle: the usual "C_t = 1, C_i = 1" heuristic.
            if best.0 == f32::MAX || (best.0 + nb.area() >= leaf_cost && count <= MAX_LEAF) {
                continue;
            }
            let (axis, split) = (best.1, best.2);
            let (mut i, mut j) = (first as usize, (first + count) as usize);
            while i < j {
                if centroids[prim_idx[i] as usize][axis] < split {
                    i += 1;
                } else {
                    j -= 1;
                    prim_idx.swap(i, j);
                }
            }
            let left_count = i as u32 - first;
            if left_count == 0 || left_count == count {
                continue;
            }
            let l = nodes.len();
            nodes.push(Node { left_first: first, count: left_count, ..Default::default() });
            nodes.push(Node { left_first: i as u32, count: count - left_count, ..Default::default() });
            nodes[ni].left_first = l as u32;
            nodes[ni].count = 0;
            stack.push(l);
            stack.push(l + 1);
        }
        Bvh { nodes, prim_idx }
    }

    /// Bottom-up refit after vertices moved (topology unchanged). `bounds` is indexed by
    /// original primitive id.
    pub fn refit(&mut self, bounds: &[Aabb]) {
        for ni in (0..self.nodes.len()).rev() {
            let n = self.nodes[ni];
            let mut b = Aabb::EMPTY;
            if n.count > 0 {
                for &p in &self.prim_idx[n.left_first as usize..(n.left_first + n.count) as usize] {
                    b.grow_box(&bounds[p as usize]);
                }
            } else {
                let (l, r) = (self.nodes[n.left_first as usize], self.nodes[n.left_first as usize + 1]);
                b.min = l.bmin.min(r.bmin);
                b.max = l.bmax.max(r.bmax);
            }
            self.nodes[ni].bmin = b.min;
            self.nodes[ni].bmax = b.max;
        }
    }

    /// SAH cost of the tree (for comparing builders), normalised by root area.
    pub fn sah_cost(&self) -> f32 {
        let ra = Aabb { min: self.nodes[0].bmin, max: self.nodes[0].bmax }.area();
        let mut c = 0.0;
        for n in &self.nodes {
            let a = Aabb { min: n.bmin, max: n.bmax }.area() / ra;
            c += if n.count > 0 { a * n.count as f32 } else { a };
        }
        c
    }
}

#[inline(always)]
pub fn ray_aabb(o: V3, inv_d: V3, bmin: V3, bmax: V3, tmax: f32) -> f32 {
    let t1 = (bmin - o).mul(inv_d);
    let t2 = (bmax - o).mul(inv_d);
    let tmin_v = t1.min(t2);
    let tmax_v = t1.max(t2);
    let tn = tmin_v.x.max(tmin_v.y).max(tmin_v.z).max(0.0);
    let tf = tmax_v.x.min(tmax_v.y).min(tmax_v.z).min(tmax);
    if tn <= tf {
        tn
    } else {
        f32::MAX
    }
}
