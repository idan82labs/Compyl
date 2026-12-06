//! Triangle soups with a bounding-volume hierarchy: ray casts, closest-point distance,
//! inside tests, mass properties and plane sections, for `look` and the critics.

use forma_core::math::Vec3;
use forma_core::PolyMesh;

#[derive(Clone, Copy, Debug)]
pub struct Tri {
    pub a: Vec3,
    pub b: Vec3,
    pub c: Vec3,
}

impl Tri {
    pub fn normal(&self) -> Vec3 {
        (self.b - self.a).cross(self.c - self.a)
    }
    pub fn area(&self) -> f64 {
        self.normal().len() * 0.5
    }
    pub fn centroid(&self) -> Vec3 {
        (self.a + self.b + self.c) * (1.0 / 3.0)
    }
}

#[derive(Clone, Copy, Debug)]
struct Node {
    lo: Vec3,
    hi: Vec3,
    /// Leaf: first triangle index and count; inner: children at `left` and `left + 1`.
    left: usize,
    count: usize,
}

/// A triangulated mesh with a BVH.
pub struct Soup {
    pub tris: Vec<Tri>,
    nodes: Vec<Node>,
    pub lo: Vec3,
    pub hi: Vec3,
}

fn vmin(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x.min(b.x), a.y.min(b.y), a.z.min(b.z))
}
fn vmax(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(a.x.max(b.x), a.y.max(b.y), a.z.max(b.z))
}
fn comp(v: Vec3, k: usize) -> f64 {
    [v.x, v.y, v.z][k]
}

impl Soup {
    pub fn from_mesh(m: &PolyMesh) -> Self {
        let mut tris = Vec::with_capacity(m.faces.len() * 2);
        for f in &m.faces {
            let n = f.verts.len();
            if n < 3 {
                continue;
            }
            if n == 3 {
                tris.push(Tri {
                    a: m.verts[f.verts[0]],
                    b: m.verts[f.verts[1]],
                    c: m.verts[f.verts[2]],
                });
                continue;
            }
            // Fan from the face centroid: exact for the convex and star-shaped faces the kernel
            // produces, and never inverts a concave face's area sign the way a vertex fan can.
            let c = f.verts.iter().fold(Vec3::ZERO, |s, &v| s + m.verts[v]) * (1.0 / n as f64);
            for i in 0..n {
                tris.push(Tri {
                    a: c,
                    b: m.verts[f.verts[i]],
                    c: m.verts[f.verts[(i + 1) % n]],
                });
            }
        }
        Self::from_tris(tris)
    }

    pub fn from_tris(mut tris: Vec<Tri>) -> Self {
        let mut nodes = Vec::new();
        let n = tris.len();
        let mut s = Soup {
            tris: Vec::new(),
            nodes: Vec::new(),
            lo: Vec3::ZERO,
            hi: Vec3::ZERO,
        };
        if n > 0 {
            nodes.push(Node {
                lo: Vec3::ZERO,
                hi: Vec3::ZERO,
                left: 0,
                count: n,
            });
            build(&mut tris, &mut nodes, 0, 0, n);
            s.lo = nodes[0].lo;
            s.hi = nodes[0].hi;
        }
        s.tris = tris;
        s.nodes = nodes;
        s
    }

    pub fn is_empty(&self) -> bool {
        self.tris.is_empty()
    }

    /// All hits of the ray `o + t·d` (t > tmin), as `(t, triangle index)`, unsorted.
    pub fn ray_all(&self, o: Vec3, d: Vec3, tmin: f64) -> Vec<(f64, usize)> {
        let mut out = Vec::new();
        if self.nodes.is_empty() {
            return out;
        }
        let inv = Vec3::new(1.0 / d.x, 1.0 / d.y, 1.0 / d.z);
        let mut stack = vec![0usize];
        while let Some(ni) = stack.pop() {
            let nd = self.nodes[ni];
            if !slab(o, inv, nd.lo, nd.hi, f64::INFINITY) {
                continue;
            }
            if nd.count > 0 {
                for ti in nd.left..nd.left + nd.count {
                    if let Some(t) = ray_tri(o, d, &self.tris[ti]) {
                        if t > tmin {
                            out.push((t, ti));
                        }
                    }
                }
            } else {
                stack.push(nd.left);
                stack.push(nd.left + 1);
            }
        }
        out
    }

    /// Nearest hit with t > tmin.
    pub fn ray_first(&self, o: Vec3, d: Vec3, tmin: f64) -> Option<(f64, usize)> {
        self.ray_all(o, d, tmin)
            .into_iter()
            .min_by(|a, b| a.0.total_cmp(&b.0))
    }

    /// Whether `p` is inside the closed surface (parity of crossings along a fixed skew ray).
    pub fn inside(&self, p: Vec3) -> bool {
        if p.x < self.lo.x
            || p.y < self.lo.y
            || p.z < self.lo.z
            || p.x > self.hi.x
            || p.y > self.hi.y
            || p.z > self.hi.z
        {
            return false;
        }
        let d = Vec3::new(0.5773, 0.5774, 0.5775).normalized();
        let mut ts: Vec<f64> = self.ray_all(p, d, 1e-12).into_iter().map(|h| h.0).collect();
        ts.sort_by(f64::total_cmp);
        ts.dedup_by(|a, b| (*a - *b).abs() < 1e-10);
        ts.len() % 2 == 1
    }

    /// Distance from `p` to the surface, with the closest point.
    pub fn closest(&self, p: Vec3) -> Option<(f64, Vec3)> {
        if self.nodes.is_empty() {
            return None;
        }
        let mut best = (f64::INFINITY, p);
        let mut stack = vec![0usize];
        while let Some(ni) = stack.pop() {
            let nd = self.nodes[ni];
            let q = vmin(vmax(p, nd.lo), nd.hi);
            if (q - p).len_sq() >= best.0 * best.0 {
                continue;
            }
            if nd.count > 0 {
                for t in &self.tris[nd.left..nd.left + nd.count] {
                    let c = closest_on_tri(p, t);
                    let d = (c - p).len();
                    if d < best.0 {
                        best = (d, c);
                    }
                }
            } else {
                let (l, r) = (self.nodes[nd.left], self.nodes[nd.left + 1]);
                let dl = (vmin(vmax(p, l.lo), l.hi) - p).len_sq();
                let dr = (vmin(vmax(p, r.lo), r.hi) - p).len_sq();
                if dl < dr {
                    stack.push(nd.left + 1);
                    stack.push(nd.left);
                } else {
                    stack.push(nd.left);
                    stack.push(nd.left + 1);
                }
            }
        }
        Some(best)
    }

    /// Volume, centroid and surface area (divergence theorem; exact for closed meshes).
    pub fn mass_props(&self) -> (f64, Vec3, f64) {
        let mut v = 0.0;
        let mut c = Vec3::ZERO;
        let mut area = 0.0;
        for t in &self.tris {
            let dv = t.a.dot(t.b.cross(t.c)) / 6.0;
            v += dv;
            c += (t.a + t.b + t.c) * (dv / 4.0);
            area += t.area();
        }
        let cen = if v.abs() > 1e-300 {
            c * (1.0 / v)
        } else {
            (self.lo + self.hi) * 0.5
        };
        (v, cen, area)
    }

    /// Area-weighted surface samples `(point, unit normal)`, deterministic for a seed.
    pub fn samples(&self, n: usize, seed: u64) -> Vec<(Vec3, Vec3)> {
        let mut rng = crate::rng::Rng::new(seed);
        let mut cum = Vec::with_capacity(self.tris.len());
        let mut acc = 0.0;
        for t in &self.tris {
            acc += t.area();
            cum.push(acc);
        }
        let mut out = Vec::with_capacity(n);
        if acc <= 0.0 {
            return out;
        }
        for _ in 0..n {
            let r = rng.uniform() * acc;
            let i = cum.partition_point(|&x| x < r).min(self.tris.len() - 1);
            let t = &self.tris[i];
            let (mut u, mut v) = (rng.uniform(), rng.uniform());
            if u + v > 1.0 {
                u = 1.0 - u;
                v = 1.0 - v;
            }
            let p = t.a + (t.b - t.a) * u + (t.c - t.a) * v;
            let nn = t.normal();
            if nn.len_sq() > 0.0 {
                out.push((p, nn.normalized()));
            }
        }
        out
    }
}

fn build(tris: &mut [Tri], nodes: &mut Vec<Node>, ni: usize, start: usize, end: usize) {
    let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = -lo;
    let mut clo = lo;
    let mut chi = hi;
    for t in &tris[start..end] {
        for p in [t.a, t.b, t.c] {
            lo = vmin(lo, p);
            hi = vmax(hi, p);
        }
        let c = t.centroid();
        clo = vmin(clo, c);
        chi = vmax(chi, c);
    }
    nodes[ni].lo = lo;
    nodes[ni].hi = hi;
    let n = end - start;
    if n <= 4 {
        nodes[ni].left = start;
        nodes[ni].count = n;
        return;
    }
    let ext = chi - clo;
    let k = if ext.x >= ext.y && ext.x >= ext.z {
        0
    } else if ext.y >= ext.z {
        1
    } else {
        2
    };
    let mid = start + n / 2;
    tris[start..end].select_nth_unstable_by(n / 2, |a, b| {
        comp(a.centroid(), k).total_cmp(&comp(b.centroid(), k))
    });
    let left = nodes.len();
    nodes.push(Node {
        lo,
        hi,
        left: 0,
        count: 0,
    });
    nodes.push(Node {
        lo,
        hi,
        left: 0,
        count: 0,
    });
    nodes[ni].left = left;
    nodes[ni].count = 0;
    build(tris, nodes, left, start, mid);
    build(tris, nodes, left + 1, mid, end);
}

fn slab(o: Vec3, inv: Vec3, lo: Vec3, hi: Vec3, tmax: f64) -> bool {
    let mut t0: f64 = 0.0;
    let mut t1 = tmax;
    for k in 0..3 {
        let (oo, ii, l, h) = (comp(o, k), comp(inv, k), comp(lo, k), comp(hi, k));
        let (mut a, mut b) = ((l - oo) * ii, (h - oo) * ii);
        if a.is_nan() || b.is_nan() {
            // Ray parallel to the slab with the origin on its boundary.
            if oo < l || oo > h {
                return false;
            }
            continue;
        }
        if a > b {
            std::mem::swap(&mut a, &mut b);
        }
        t0 = t0.max(a);
        t1 = t1.min(b);
        if t0 > t1 + 1e-12 {
            return false;
        }
    }
    true
}

pub fn ray_tri(o: Vec3, d: Vec3, t: &Tri) -> Option<f64> {
    let (e1, e2) = (t.b - t.a, t.c - t.a);
    let h = d.cross(e2);
    let det = e1.dot(h);
    if det.abs() < 1e-18 {
        return None;
    }
    let inv = 1.0 / det;
    let s = o - t.a;
    let u = s.dot(h) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = d.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    Some(e2.dot(q) * inv)
}

/// Closest point on a triangle (Ericson, Real-Time Collision Detection §5.1.5).
pub fn closest_on_tri(p: Vec3, t: &Tri) -> Vec3 {
    let (a, b, c) = (t.a, t.b, t.c);
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * (d1 / (d1 - d3));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let den = 1.0 / (va + vb + vc);
    a + ab * (vb * den) + ac * (vc * den)
}

/// Segments where the plane `n·p = d` cuts the surface.
pub fn section(s: &Soup, n: Vec3, d: f64) -> Vec<(Vec3, Vec3)> {
    let mut out = Vec::new();
    for t in &s.tris {
        let ps = [t.a, t.b, t.c];
        let sd: Vec<f64> = ps.iter().map(|p| p.dot(n) - d).collect();
        let mut pts = Vec::new();
        for i in 0..3 {
            let j = (i + 1) % 3;
            if (sd[i] > 0.0) != (sd[j] > 0.0) {
                let k = sd[i] / (sd[i] - sd[j]);
                pts.push(ps[i] + (ps[j] - ps[i]) * k);
            }
        }
        if pts.len() == 2 {
            out.push((pts[0], pts[1]));
        }
    }
    out
}

/// Joins section segments into closed loops (endpoints matched within `tol`).
pub fn loops(segs: &[(Vec3, Vec3)], tol: f64) -> Vec<Vec<Vec3>> {
    let mut used = vec![false; segs.len()];
    let mut out = Vec::new();
    for i in 0..segs.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut lp = vec![segs[i].0, segs[i].1];
        loop {
            let end = *lp.last().expect("non-empty");
            let mut found = false;
            for j in 0..segs.len() {
                if used[j] {
                    continue;
                }
                let (a, b) = segs[j];
                if (a - end).len() < tol {
                    lp.push(b);
                } else if (b - end).len() < tol {
                    lp.push(a);
                } else {
                    continue;
                }
                used[j] = true;
                found = true;
                break;
            }
            if !found || (lp[0] - *lp.last().expect("non-empty")).len() < tol {
                break;
            }
        }
        if lp.len() >= 4 {
            lp.pop();
            out.push(lp);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use forma_core::primitives::make_box;

    #[test]
    fn box_queries() {
        let s = Soup::from_mesh(&make_box(2.0, 2.0, 2.0, 1));
        let (v, c, a) = s.mass_props();
        assert!((v - 8.0).abs() < 1e-12 && c.len() < 1e-12 && (a - 24.0).abs() < 1e-12);
        assert!(s.inside(Vec3::new(0.3, 0.2, 0.1)) && !s.inside(Vec3::new(1.3, 0.2, 0.1)));
        let (d, _) = s.closest(Vec3::new(3.0, 0.0, 0.0)).unwrap();
        assert!((d - 2.0).abs() < 1e-12);
        let (t, _) = s
            .ray_first(Vec3::new(-5.0, 0.1, 0.2), Vec3::X, 0.0)
            .unwrap();
        assert!((t - 4.0).abs() < 1e-12);
        let l = loops(&section(&s, Vec3::Z, 0.0), 1e-9);
        assert_eq!(l.len(), 1);
    }
}
