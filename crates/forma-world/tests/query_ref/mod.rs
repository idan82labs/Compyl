//! Brute-force references for the query families, written independently of
//! `forma_world::query` and of the physics library's geometry: triangles are built here from
//! the graph's raw parameters (geometry bounds or mesh, pose, scale), and every measure is
//! recomputed by dense sampling with its own point–triangle distance, ray–triangle test and
//! ray-parity inside test.
#![allow(dead_code, reason = "each test binary uses a different subset")]

use std::sync::Arc;

use forma_world::graph::derive::Rules;
use forma_world::graph::store::{Geom, Graph, Kind, NodeId, Params};
use forma_world::math::{Pose, Quat, V3};
use forma_world::rng::Rng;
use forma_world::types::{BodyKind, TriMeshData};

pub type Tri = [V3; 3];

// ------------------------------------------------------------------------------------
// Scene building
// ------------------------------------------------------------------------------------

pub struct Scene {
    pub g: Graph,
}

impl Default for Scene {
    fn default() -> Self {
        Self::new()
    }
}

impl Scene {
    pub fn new() -> Self {
        Self {
            g: Graph::new("test"),
        }
    }
    pub fn rules() -> Rules {
        Rules::from_gravity(V3::new(0.0, 0.0, -forma_world::math::G_EARTH))
    }
    /// A box thing with its local box centred at the origin of its frame.
    pub fn boxed(&mut self, name: &str, dims: V3, pose: Pose, dynamic: bool) -> NodeId {
        let ge = Geom::boxed(-dims * 0.5, dims * 0.5);
        self.add(name, ge, pose, dynamic, Some("wood"))
    }
    /// A box thing whose local box spans `0..dims` in z (base at its origin).
    pub fn based(&mut self, name: &str, dims: V3, at: V3, dynamic: bool) -> NodeId {
        let ge = Geom::boxed(
            V3::new(-dims.x / 2.0, -dims.y / 2.0, 0.0),
            V3::new(dims.x / 2.0, dims.y / 2.0, dims.z),
        );
        self.add(name, ge, Pose::from_translation(at), dynamic, Some("wood"))
    }
    pub fn mesh(&mut self, name: &str, m: TriMeshData, vol: (f64, V3), pose: Pose) -> NodeId {
        let ge = Geom::from_mesh(Arc::new(m), Some((vol.0, vol.1, true)));
        self.add(name, ge, pose, false, Some("steel"))
    }
    pub fn add(
        &mut self,
        name: &str,
        ge: Geom,
        pose: Pose,
        dynamic: bool,
        mat: Option<&str>,
    ) -> NodeId {
        let root = self.g.root;
        self.g
            .add(
                root,
                name,
                Kind::Part,
                Params {
                    pose,
                    geom: Some(Arc::new(ge)),
                    material: mat.map(str::to_string),
                    role: Some(if dynamic {
                        BodyKind::Dynamic
                    } else {
                        BodyKind::Static
                    }),
                    ..Default::default()
                },
            )
            .expect("unique test name")
    }
    pub fn camera(&mut self, name: &str, pose: Pose, lens_mm: f64, res: (u32, u32)) -> NodeId {
        let root = self.g.root;
        let mut p = Params {
            pose,
            ..Default::default()
        };
        p.text.insert("lens_mm".into(), format!("{lens_mm}"));
        p.text.insert("res".into(), format!("{}x{}", res.0, res.1));
        self.g.add(root, name, Kind::Camera, p).expect("camera")
    }
}

pub fn rand_rot(r: &mut Rng) -> Quat {
    // Uniform random rotation (Shoemake).
    let (u1, u2, u3) = (r.uniform(), r.uniform(), r.uniform());
    let a = (1.0 - u1).sqrt();
    let b = u1.sqrt();
    let t1 = 2.0 * std::f64::consts::PI * u2;
    let t2 = 2.0 * std::f64::consts::PI * u3;
    Quat::from_xyzw(a * t1.sin(), a * t1.cos(), b * t2.sin(), b * t2.cos()).normalize()
}

/// A closed, outward-oriented box mesh `lo..hi` (12 triangles), optionally inverted.
pub fn box_mesh_tris(lo: V3, hi: V3, inward: bool) -> (Vec<V3>, Vec<[u32; 3]>) {
    let v: Vec<V3> = (0..8)
        .map(|k| {
            V3::new(
                if k & 1 == 0 { lo.x } else { hi.x },
                if k & 2 == 0 { lo.y } else { hi.y },
                if k & 4 == 0 { lo.z } else { hi.z },
            )
        })
        .collect();
    let quads = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let mut t = Vec::new();
    for q in quads {
        let (a, b, c, d) = (q[0] as u32, q[1] as u32, q[2] as u32, q[3] as u32);
        if inward {
            t.push([a, c, b]);
            t.push([a, d, c]);
        } else {
            t.push([a, b, c]);
            t.push([a, c, d]);
        }
    }
    (v, t)
}

/// A hollow box: outer `size`, walls of thickness `w = [wx, wy, wz]` (closed, oriented, two
/// shells). Returns the mesh, its volume and centroid (analytic).
pub fn shell(size: V3, w: V3) -> (TriMeshData, f64, V3) {
    let h = size * 0.5;
    let (mut v, mut t) = box_mesh_tris(-h, h, false);
    let (v2, t2) = box_mesh_tris(-h + w, h - w, true);
    let off = v.len() as u32;
    v.extend(v2);
    t.extend(t2.into_iter().map(|x| [x[0] + off, x[1] + off, x[2] + off]));
    let inner = size - w * 2.0;
    let vol = size.x * size.y * size.z - inner.x * inner.y * inner.z;
    (
        TriMeshData {
            verts: v,
            tris: t,
            watertight: true,
        },
        vol,
        V3::ZERO,
    )
}

/// A closed n-gon prism along local z, radius r, height h, centred at the origin.
pub fn prism(n: usize, r: f64, h: f64) -> (TriMeshData, f64, V3) {
    let mut v = Vec::new();
    for k in 0..n {
        let a = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
        v.push(V3::new(r * a.cos(), r * a.sin(), -h / 2.0));
        v.push(V3::new(r * a.cos(), r * a.sin(), h / 2.0));
    }
    let cb = v.len() as u32;
    v.push(V3::new(0.0, 0.0, -h / 2.0));
    v.push(V3::new(0.0, 0.0, h / 2.0));
    let mut t = Vec::new();
    for k in 0..n as u32 {
        let j = (k + 1) % n as u32;
        let (b0, t0, b1, t1) = (2 * k, 2 * k + 1, 2 * j, 2 * j + 1);
        t.push([b0, b1, t1]);
        t.push([b0, t1, t0]);
        t.push([cb, b1, b0]);
        t.push([cb + 1, t0, t1]);
    }
    let area = 0.5 * n as f64 * r * r * (2.0 * std::f64::consts::PI / n as f64).sin();
    (
        TriMeshData {
            verts: v,
            tris: t,
            watertight: true,
        },
        area * h,
        V3::ZERO,
    )
}

// ------------------------------------------------------------------------------------
// Triangles straight from the graph's raw parameters
// ------------------------------------------------------------------------------------

/// World triangles of a thing, built from `Geom` bounds/mesh, scale and pose.
pub fn tris_of(g: &Graph, id: NodeId) -> Vec<Tri> {
    let ge = g.geom(id).expect("thing has geometry");
    let p = &g.node(id).params;
    let s = p.scale;
    let (v, t) = match &ge.mesh {
        None => box_mesh_tris(ge.lo * s, ge.hi * s, false),
        Some(m) => (m.verts.iter().map(|x| *x * s).collect(), m.tris.clone()),
    };
    t.iter()
        .map(|i| {
            [
                p.pose.transform_point(v[i[0] as usize]),
                p.pose.transform_point(v[i[1] as usize]),
                p.pose.transform_point(v[i[2] as usize]),
            ]
        })
        .collect()
}

pub fn aabb(ts: &[Tri]) -> (V3, V3) {
    let mut lo = V3::splat(f64::INFINITY);
    let mut hi = V3::splat(f64::NEG_INFINITY);
    for t in ts {
        for p in t {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
    }
    (lo, hi)
}

// ------------------------------------------------------------------------------------
// Primitive geometry (own implementations)
// ------------------------------------------------------------------------------------

/// Closest point on a triangle (Ericson, Real-Time Collision Detection §5.1.5).
pub fn closest_on_tri(p: V3, t: &Tri) -> V3 {
    let (a, b, c) = (t[0], t[1], t[2]);
    let ab = b - a;
    let ac = c - a;
    let ap = p - a;
    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return a + ab * v;
    }
    let cp = p - c;
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return a + ac * w;
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + (c - b) * w;
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    a + ab * v + ac * w
}

pub fn dist_to_tris(p: V3, ts: &[Tri]) -> f64 {
    ts.iter()
        .map(|t| (closest_on_tri(p, t) - p).length())
        .fold(f64::INFINITY, f64::min)
}

/// Möller–Trumbore; returns t > eps.
pub fn ray_tri(o: V3, d: V3, t: &Tri) -> Option<f64> {
    let e1 = t[1] - t[0];
    let e2 = t[2] - t[0];
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-15 {
        return None;
    }
    let inv = 1.0 / det;
    let s = o - t[0];
    let u = s.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = d.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let tt = e2.dot(q) * inv;
    (tt > 1e-12).then_some(tt)
}

pub fn ray_first(o: V3, d: V3, ts: &[Tri]) -> Option<f64> {
    ts.iter()
        .filter_map(|t| ray_tri(o, d, t))
        .fold(None, |m: Option<f64>, x| Some(m.map_or(x, |m| m.min(x))))
}

/// Inside test by ray parity, majority over three skewed directions.
pub fn inside(p: V3, ts: &[Tri]) -> bool {
    let dirs = [
        V3::new(0.5773, 0.5774, 0.5772).normalize(),
        V3::new(-0.6124, 0.3123, 0.7263).normalize(),
        V3::new(0.2031, -0.8711, 0.4471).normalize(),
    ];
    let mut votes = 0;
    for d in dirs {
        let n = ts.iter().filter(|t| ray_tri(p, d, t).is_some()).count();
        if n % 2 == 1 {
            votes += 1;
        }
    }
    votes >= 2
}

/// Surface samples on a regular barycentric grid with spacing ≤ h; returns the points and
/// the covering radius (every surface point is within it of a sample).
pub fn surface_samples(ts: &[Tri], h: f64) -> (Vec<V3>, f64) {
    let mut v = Vec::new();
    let mut cover: f64 = 0.0;
    for t in ts {
        let l = (t[1] - t[0])
            .length()
            .max((t[2] - t[0]).length())
            .max((t[2] - t[1]).length());
        let n = ((l / h).ceil() as usize).max(1);
        for i in 0..=n {
            for j in 0..=(n - i) {
                let (u, w) = (i as f64 / n as f64, j as f64 / n as f64);
                v.push(t[0] + (t[1] - t[0]) * u + (t[2] - t[0]) * w);
            }
        }
        cover = cover.max(l / n as f64);
    }
    (v, cover)
}

/// Reference separation of two solids: min over samples of A of the distance to B's surface
/// and vice versa (an upper bound of the true distance, within `cover`), and whether any
/// sample of one lies inside the other (overlap).
pub fn ref_distance(a: &[Tri], b: &[Tri], h: f64) -> (f64, f64, bool) {
    let (sa, ca) = surface_samples(a, h);
    let (sb, cb) = surface_samples(b, h);
    let mut d = f64::INFINITY;
    for p in &sa {
        d = d.min(dist_to_tris(*p, b));
    }
    for p in &sb {
        d = d.min(dist_to_tris(*p, a));
    }
    let overlap =
        sa.iter().step_by(7).any(|p| inside(*p, b)) || sb.iter().step_by(7).any(|p| inside(*p, a));
    (d, ca.max(cb), overlap)
}

/// Minimum translation distance of two convex point sets by brute force over directions:
/// min over unit n of the overlap of their projections.
pub fn ref_mtd(a: &[V3], b: &[V3], dirs: usize) -> f64 {
    let mut best = f64::INFINITY;
    let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
    for k in 0..dirs {
        let y = 1.0 - 2.0 * (k as f64 + 0.5) / dirs as f64;
        let r = (1.0 - y * y).sqrt();
        let th = golden * k as f64;
        let n = V3::new(r * th.cos(), y, r * th.sin());
        let (amin, amax) = proj(a, n);
        let (bmin, bmax) = proj(b, n);
        let ov = (amax - bmin).min(bmax - amin);
        best = best.min(ov);
    }
    best
}

fn proj(p: &[V3], n: V3) -> (f64, f64) {
    p.iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), q| {
            let d = q.dot(n);
            (lo.min(d), hi.max(d))
        })
}

/// Voxel integration of a solid (cell centres, own inside test): volume, centroid, inertia
/// about the centroid for density `rho`, and the cell size.
pub fn ref_mass(ts: &[Tri], rho: f64, n: usize) -> (f64, V3, [[f64; 3]; 3], f64) {
    let (lo, hi) = aabb(ts);
    let d = hi - lo;
    let h = d.max_element() / n as f64;
    let (nx, ny, nz) = (
        (d.x / h).ceil() as usize,
        (d.y / h).ceil() as usize,
        (d.z / h).ceil() as usize,
    );
    let cell = h * h * h;
    let mut pts = Vec::new();
    for i in 0..nx {
        for j in 0..ny {
            // One ray per column along z: parity intervals give inside cells exactly.
            let o = V3::new(
                lo.x + (i as f64 + 0.5) * h,
                lo.y + (j as f64 + 0.5) * h,
                lo.z - 1.0,
            );
            let dir = V3::Z;
            let mut hits: Vec<f64> = ts.iter().filter_map(|t| ray_tri(o, dir, t)).collect();
            hits.sort_by(f64::total_cmp);
            hits.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
            for k in 0..nz {
                let z = lo.z + (k as f64 + 0.5) * h;
                let t = z - o.z;
                let c = hits.iter().filter(|&&x| x < t).count();
                if c % 2 == 1 {
                    pts.push(V3::new(o.x, o.y, z));
                }
            }
        }
    }
    let vol = pts.len() as f64 * cell;
    let c = pts.iter().fold(V3::ZERO, |a, p| a + *p) / pts.len().max(1) as f64;
    let mut i = [[0.0; 3]; 3];
    let m = rho * cell;
    for p in &pts {
        let r = *p - c;
        let rr = r.dot(r);
        let ra = [r.x, r.y, r.z];
        for a in 0..3 {
            for b in 0..3 {
                i[a][b] += m * (if a == b { rr } else { 0.0 } - ra[a] * ra[b]);
            }
        }
    }
    // Each cube cell's own inertia about its centre: m h²/6 on the diagonal.
    let own = m * h * h / 6.0 * pts.len() as f64;
    for (a, row) in i.iter_mut().enumerate() {
        row[a] += own;
    }
    (vol, c, i, h)
}

/// Closest distance between segments p1q1 and p2q2 (Ericson §5.1.9).
pub fn seg_seg(p1: V3, q1: V3, p2: V3, q2: V3) -> f64 {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(d1);
    let e = d2.dot(d2);
    let f = d2.dot(r);
    let (s, t);
    if a <= 1e-30 && e <= 1e-30 {
        return (p1 - p2).length();
    }
    if a <= 1e-30 {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= 1e-30 {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s0 = if denom > 1e-30 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t0 = (b * s0 + f) / e;
            if t0 < 0.0 {
                t0 = 0.0;
                s0 = (-c / a).clamp(0.0, 1.0);
            } else if t0 > 1.0 {
                t0 = 1.0;
                s0 = ((b - c) / a).clamp(0.0, 1.0);
            }
            s = s0;
            t = t0;
        }
    }
    ((p1 + d1 * s) - (p2 + d2 * t)).length()
}

fn seg_hits_tri(p: V3, q: V3, t: &Tri) -> bool {
    let d = q - p;
    let l = d.length();
    if l < 1e-15 {
        return false;
    }
    ray_tri(p, d / l, t).is_some_and(|x| x <= l)
}

/// Exact distance between two triangles (0 when they intersect).
pub fn tri_tri(a: &Tri, b: &Tri) -> f64 {
    for i in 0..3 {
        if seg_hits_tri(a[i], a[(i + 1) % 3], b) || seg_hits_tri(b[i], b[(i + 1) % 3], a) {
            return 0.0;
        }
    }
    let mut d = f64::INFINITY;
    for i in 0..3 {
        d = d.min((closest_on_tri(a[i], b) - a[i]).length());
        d = d.min((closest_on_tri(b[i], a) - b[i]).length());
        for j in 0..3 {
            d = d.min(seg_seg(a[i], a[(i + 1) % 3], b[j], b[(j + 1) % 3]));
        }
    }
    d
}

/// Exact surface distance of two triangle sets, and whether one solid contains a vertex of
/// the other (overlap without surface contact).
pub fn ref_exact(a: &[Tri], b: &[Tri]) -> (f64, bool) {
    let mut d = f64::INFINITY;
    for ta in a {
        for tb in b {
            d = d.min(tri_tri(ta, tb));
            if d == 0.0 {
                return (0.0, true);
            }
        }
    }
    let contained = inside(a[0][0], b) || inside(b[0][0], a);
    (d, contained)
}

/// Exact minimum translation distance of two convex polytopes by the separating-axis
/// candidates (face normals and edge cross products).
pub fn ref_mtd_sat(a: &[Tri], b: &[Tri]) -> f64 {
    let pa: Vec<V3> = a.iter().flat_map(|t| t.iter().copied()).collect();
    let pb: Vec<V3> = b.iter().flat_map(|t| t.iter().copied()).collect();
    let normals = |ts: &[Tri]| -> Vec<V3> {
        ts.iter()
            .map(|t| (t[1] - t[0]).cross(t[2] - t[0]).normalize_or(V3::Z))
            .collect()
    };
    let edges = |ts: &[Tri]| -> Vec<V3> {
        ts.iter()
            .flat_map(|t| [(t[1] - t[0]), (t[2] - t[1]), (t[0] - t[2])])
            .filter(|e| e.length() > 1e-12)
            .map(|e| e.normalize())
            .collect()
    };
    let mut axes = normals(a);
    axes.extend(normals(b));
    let (ea, eb) = (edges(a), edges(b));
    for x in &ea {
        for y in &eb {
            let c = x.cross(*y);
            if c.length() > 1e-9 {
                axes.push(c.normalize());
            }
        }
    }
    let mut best = f64::INFINITY;
    for n in axes {
        let (amin, amax) = proj(&pa, n);
        let (bmin, bmax) = proj(&pb, n);
        best = best.min((amax - bmin).min(bmax - amin));
    }
    best
}
