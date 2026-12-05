//! A bounding-volume hierarchy over triangles: ray hit counting (inside tests) and nearest
//! point queries, so contact and penetration can be measured over whole populations.

use crate::math::V3;

#[derive(Clone, Copy, Debug)]
struct Node {
    lo: V3,
    hi: V3,
    /// Leaf: first triangle index into `order`; inner: left child index.
    start: u32,
    /// Leaf: triangle count (> 0); inner: 0 (right child = left + 1 is not used; see `right`).
    count: u32,
    right: u32,
}

/// BVH over a triangle mesh (positions copied at build time).
#[derive(Clone, Debug)]
pub struct Bvh {
    pos: Vec<V3>,
    tris: Vec<[u32; 3]>,
    order: Vec<u32>,
    nodes: Vec<Node>,
}

const LEAF: usize = 4;

fn tri_box(p: &[V3], t: [u32; 3]) -> (V3, V3) {
    let (a, b, c) = (p[t[0] as usize], p[t[1] as usize], p[t[2] as usize]);
    (a.min(b).min(c), a.max(b).max(c))
}

impl Bvh {
    pub fn new(pos: &[V3], tris: &[[u32; 3]]) -> Bvh {
        let mut b = Bvh {
            pos: pos.to_vec(),
            tris: tris.to_vec(),
            order: (0..tris.len() as u32).collect(),
            nodes: Vec::with_capacity(2 * tris.len() / LEAF + 2),
        };
        let cent: Vec<V3> = tris
            .iter()
            .map(|t| (pos[t[0] as usize] + pos[t[1] as usize] + pos[t[2] as usize]) / 3.0)
            .collect();
        if !tris.is_empty() {
            b.build(0, tris.len(), &cent);
        }
        b
    }

    fn build(&mut self, s: usize, e: usize, cent: &[V3]) -> u32 {
        let mut lo = V3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut hi = -lo;
        for &t in &self.order[s..e] {
            let (a, b) = tri_box(&self.pos, self.tris[t as usize]);
            lo = lo.min(a);
            hi = hi.max(b);
        }
        let id = self.nodes.len() as u32;
        self.nodes.push(Node {
            lo,
            hi,
            start: s as u32,
            count: (e - s) as u32,
            right: 0,
        });
        if e - s > LEAF {
            let ext = hi - lo;
            let axis = if ext.x >= ext.y && ext.x >= ext.z {
                0
            } else if ext.y >= ext.z {
                1
            } else {
                2
            };
            let m = (s + e) / 2;
            self.order[s..e].sort_by(|a, b| {
                cent[*a as usize][axis]
                    .total_cmp(&cent[*b as usize][axis])
                    .then(a.cmp(b))
            });
            let l = self.build(s, m, cent);
            let r = self.build(m, e, cent);
            let n = &mut self.nodes[id as usize];
            n.start = l;
            n.count = 0;
            n.right = r;
        }
        id
    }

    fn ray_box(o: V3, inv: V3, lo: V3, hi: V3) -> bool {
        let mut t0 = 0.0f64;
        let mut t1 = f64::INFINITY;
        for k in 0..3 {
            let a = (lo[k] - o[k]) * inv[k];
            let b = (hi[k] - o[k]) * inv[k];
            let (a, b) = if a < b { (a, b) } else { (b, a) };
            t0 = t0.max(a);
            t1 = t1.min(b);
            if t0 > t1 {
                return false;
            }
        }
        true
    }

    /// Number of triangles a ray from `o` along `d` crosses (t > 0).
    pub fn hits(&self, o: V3, d: V3) -> usize {
        if self.nodes.is_empty() {
            return 0;
        }
        let inv = V3::new(1.0 / d.x, 1.0 / d.y, 1.0 / d.z);
        let mut stack = vec![0u32];
        let mut n = 0;
        while let Some(i) = stack.pop() {
            let node = self.nodes[i as usize];
            if !Self::ray_box(o, inv, node.lo, node.hi) {
                continue;
            }
            if node.count > 0 {
                for &t in &self.order[node.start as usize..(node.start + node.count) as usize] {
                    let tr = self.tris[t as usize];
                    if crate::rig::ray_tri(
                        o,
                        d,
                        self.pos[tr[0] as usize],
                        self.pos[tr[1] as usize],
                        self.pos[tr[2] as usize],
                    )
                    .is_some()
                    {
                        n += 1;
                    }
                }
            } else {
                stack.push(node.start);
                stack.push(node.right);
            }
        }
        n
    }

    /// Distance to the first triangle a ray meets within `max`, if any.
    pub fn first_hit(&self, o: V3, d: V3, max: f64) -> Option<f64> {
        if self.nodes.is_empty() {
            return None;
        }
        let inv = V3::new(1.0 / d.x, 1.0 / d.y, 1.0 / d.z);
        let mut best: Option<f64> = None;
        let mut stack = vec![0u32];
        while let Some(i) = stack.pop() {
            let node = self.nodes[i as usize];
            if !Self::ray_box(o, inv, node.lo, node.hi) {
                continue;
            }
            // Skip boxes entirely farther than the best (or the limit).
            let lim = best.unwrap_or(max);
            let q = o.max(node.lo).min(node.hi);
            if (q - o).length() > lim {
                continue;
            }
            if node.count > 0 {
                for &t in &self.order[node.start as usize..(node.start + node.count) as usize] {
                    let tr = self.tris[t as usize];
                    if let Some(x) = crate::rig::ray_tri(
                        o,
                        d,
                        self.pos[tr[0] as usize],
                        self.pos[tr[1] as usize],
                        self.pos[tr[2] as usize],
                    ) {
                        if x <= lim && best.is_none_or(|b| x < b) {
                            best = Some(x);
                        }
                    }
                }
            } else {
                stack.push(node.start);
                stack.push(node.right);
            }
        }
        best
    }

    /// Inside test: majority of parity votes over three generic directions.
    pub fn inside(&self, p: V3) -> bool {
        let dirs = [
            V3::new(0.267_261, 0.534_522, 0.801_784),
            V3::new(-0.639_602, 0.426_401, -0.639_602),
            V3::new(0.801_784, -0.267_261, 0.534_522),
        ];
        dirs.iter().filter(|d| self.hits(p, **d) % 2 == 1).count() >= 2
    }

    /// Nearest point on the mesh to `p` among triangles accepted by `keep`: (distance,
    /// point, triangle index).
    pub fn nearest(&self, p: V3, keep: &dyn Fn(usize) -> bool) -> Option<(f64, V3, usize)> {
        if self.nodes.is_empty() {
            return None;
        }
        let mut best: Option<(f64, V3, usize)> = None;
        let mut stack = vec![0u32];
        while let Some(i) = stack.pop() {
            let node = self.nodes[i as usize];
            let q = p.max(node.lo).min(node.hi);
            let db = (q - p).length();
            if best.is_some_and(|b| db >= b.0) {
                continue;
            }
            if node.count > 0 {
                for &t in &self.order[node.start as usize..(node.start + node.count) as usize] {
                    if !keep(t as usize) {
                        continue;
                    }
                    let tr = self.tris[t as usize];
                    let (c, d) = closest(
                        p,
                        self.pos[tr[0] as usize],
                        self.pos[tr[1] as usize],
                        self.pos[tr[2] as usize],
                    );
                    if best.is_none_or(|b| d < b.0) {
                        best = Some((d, c, t as usize));
                    }
                }
            } else {
                // Visit the nearer child first.
                let (l, r) = (
                    self.nodes[node.start as usize],
                    self.nodes[node.right as usize],
                );
                let dl = (p.max(l.lo).min(l.hi) - p).length();
                let dr = (p.max(r.lo).min(r.hi) - p).length();
                if dl < dr {
                    stack.push(node.right);
                    stack.push(node.start);
                } else {
                    stack.push(node.start);
                    stack.push(node.right);
                }
            }
        }
        best
    }

    pub fn tri(&self, t: usize) -> [u32; 3] {
        self.tris[t]
    }
}

/// Closest point on triangle `abc` to `p` and its distance (Ericson §5.1.5).
pub fn closest(p: V3, a: V3, b: V3, c: V3) -> (V3, f64) {
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    let q = if d1 <= 0.0 && d2 <= 0.0 {
        a
    } else {
        let bp = p - b;
        let d3 = ab.dot(bp);
        let d4 = ac.dot(bp);
        if d3 >= 0.0 && d4 <= d3 {
            b
        } else {
            let vc = d1 * d4 - d3 * d2;
            if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
                a + ab * (d1 / (d1 - d3))
            } else {
                let cp = p - c;
                let d5 = ab.dot(cp);
                let d6 = ac.dot(cp);
                if d6 >= 0.0 && d5 <= d6 {
                    c
                } else {
                    let vb = d5 * d2 - d1 * d6;
                    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
                        a + ac * (d2 / (d2 - d6))
                    } else {
                        let va = d3 * d6 - d5 * d4;
                        if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
                            b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)))
                        } else {
                            let den = 1.0 / (va + vb + vc);
                            a + ab * (vb * den) + ac * (vc * den)
                        }
                    }
                }
            }
        }
    };
    (q, (p - q).length())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cube_inside_and_nearest() {
        let p: Vec<V3> = (0..8)
            .map(|i| V3::new((i & 1) as f64, ((i >> 1) & 1) as f64, ((i >> 2) & 1) as f64))
            .collect();
        let q = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let t: Vec<[u32; 3]> = q
            .iter()
            .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
            .collect();
        let b = Bvh::new(&p, &t);
        assert!(b.inside(V3::new(0.5, 0.5, 0.5)));
        assert!(!b.inside(V3::new(1.5, 0.5, 0.5)));
        let (d, c, _) = b.nearest(V3::new(0.5, 0.5, 0.9), &|_| true).expect("near");
        assert!((d - 0.1).abs() < 1e-12 && (c.z - 1.0).abs() < 1e-12);
    }
}
