//! Exact solids of graph things and the pair queries every measure is built on.
//!
//! A thing's solid is its part geometry, scaled and posed: an oriented box for box
//! geometry (exact) or a triangle mesh (exact surface; a closed, consistently oriented mesh
//! also answers inside/outside). Pair distances, witness points and penetration come from the
//! physics library's GJK/EPA and BVH queries (`parry`); the brute-force references in
//! `tests/query_ref/` are written independently of it.

use std::collections::HashMap;
use std::sync::Arc;

use rapier3d_f64::parry::query::{self as pq, PointQuery, Ray};
use rapier3d_f64::parry::shape::{Cuboid, Shape, TriMesh, TriMeshFlags};

use crate::graph::derive::{is_thing, Derived};
use crate::graph::store::{Graph, NodeId};
use crate::math::{Pose, V3};

/// The shape of one solid.
#[derive(Clone)]
pub enum Form {
    /// Oriented box: half extents in the solid's frame.
    Box { half: V3 },
    /// Triangle mesh in the solid's frame. `closed` when it bounds a volume.
    Mesh { mesh: Arc<TriMesh>, closed: bool },
}

/// A posed solid of one thing.
#[derive(Clone)]
pub struct Solid {
    pub id: NodeId,
    /// World from solid frame (for a box: centred on the box).
    pub pose: Pose,
    pub form: Form,
}

/// Signed separation of two solids.
#[derive(Clone, Copy, Debug)]
pub struct Sep {
    /// Separation (m); negative = penetration depth.
    pub dist: f64,
    /// Witness points on the first and the second solid (world).
    pub pa: V3,
    pub pb: V3,
    /// Unit direction from the first solid towards the second.
    pub normal: V3,
    /// True when the number is exact (boxes and separated meshes); penetration depth of a
    /// mesh pair and containment without surface contact are estimates.
    pub exact: bool,
}

/// Meshes built once per (geometry, scale), and reply names (shortest unique suffixes, which
/// cost a scan of every namesake to compute) until the next structural change.
#[derive(Default)]
pub struct ShapeCache {
    meshes: HashMap<(u64, u64), (Arc<TriMesh>, bool)>,
    pub names: std::cell::RefCell<HashMap<NodeId, String>>,
}

impl ShapeCache {
    pub fn new() -> Self {
        Self::default()
    }
    /// Forget cached names (after a node was added, removed or renamed).
    pub fn names_changed(&self) {
        self.names.borrow_mut().clear();
    }
}

impl Solid {
    pub fn shape(&self) -> Box<dyn Shape> {
        match &self.form {
            Form::Box { half } => Box::new(Cuboid::new(*half)),
            Form::Mesh { mesh, .. } => Box::new((**mesh).clone()),
        }
    }

    fn with<R>(&self, f: impl FnOnce(&dyn Shape) -> R) -> R {
        match &self.form {
            Form::Box { half } => f(&Cuboid::new(*half)),
            Form::Mesh { mesh, .. } => f(&**mesh),
        }
    }

    pub fn is_box(&self) -> bool {
        matches!(self.form, Form::Box { .. })
    }

    /// Whether the solid bounds a volume (inside/outside is defined).
    pub fn closed(&self) -> bool {
        match &self.form {
            Form::Box { .. } => true,
            Form::Mesh { closed, .. } => *closed,
        }
    }

    /// World-space triangles (boxes: 12).
    pub fn tris(&self) -> Vec<[V3; 3]> {
        match &self.form {
            Form::Box { half } => box_tris(&self.pose, *half),
            Form::Mesh { mesh, .. } => {
                let v = mesh.vertices();
                mesh.indices()
                    .iter()
                    .map(|t| {
                        [
                            self.pose.transform_point(v[t[0] as usize]),
                            self.pose.transform_point(v[t[1] as usize]),
                            self.pose.transform_point(v[t[2] as usize]),
                        ]
                    })
                    .collect()
            }
        }
    }

    /// World points spanning the solid (box corners or mesh vertices).
    pub fn points(&self) -> Vec<V3> {
        match &self.form {
            Form::Box { half } => corners(*half)
                .iter()
                .map(|c| self.pose.transform_point(*c))
                .collect(),
            Form::Mesh { mesh, .. } => mesh
                .vertices()
                .iter()
                .map(|v| self.pose.transform_point(*v))
                .collect(),
        }
    }

    /// World axis-aligned bounds.
    pub fn aabb(&self) -> (V3, V3) {
        let mut lo = V3::splat(f64::INFINITY);
        let mut hi = V3::splat(f64::NEG_INFINITY);
        for p in self.points() {
            lo = lo.min(p);
            hi = hi.max(p);
        }
        (lo, hi)
    }

    /// Inside-or-on test for closed solids (`false` for open meshes).
    pub fn contains(&self, p: V3) -> bool {
        match &self.form {
            Form::Box { half } => {
                let l = self.pose.inverse_transform_point(p);
                l.x.abs() <= half.x + 1e-9
                    && l.y.abs() <= half.y + 1e-9
                    && l.z.abs() <= half.z + 1e-9
            }
            Form::Mesh { mesh, closed } => *closed && mesh.contains_point(&self.pose, p),
        }
    }

    /// Ray hit distance (surface), up to `max`.
    pub fn ray(&self, o: V3, dir: V3, max: f64) -> Option<f64> {
        let r = Ray::new(o, dir);
        self.with(|s| cast(s, &self.pose, &r, max))
    }

    /// Closest surface point to `p` and its distance (0 inside a closed solid's surface
    /// projection is the surface itself: `solid=false`).
    pub fn project(&self, p: V3) -> V3 {
        self.with(|s| s.project_point(&self.pose, p, false).point)
    }
}

fn cast(s: &dyn Shape, pose: &Pose, r: &Ray, max: f64) -> Option<f64> {
    s.cast_ray(pose, r, max, false)
}

pub fn corners(h: V3) -> [V3; 8] {
    let mut c = [V3::ZERO; 8];
    for (k, item) in c.iter_mut().enumerate() {
        *item = V3::new(
            if k & 1 == 0 { -h.x } else { h.x },
            if k & 2 == 0 { -h.y } else { h.y },
            if k & 4 == 0 { -h.z } else { h.z },
        );
    }
    c
}

/// The 12 outward-facing triangles of a box.
pub fn box_tris(pose: &Pose, h: V3) -> Vec<[V3; 3]> {
    let c = corners(h).map(|p| pose.transform_point(p));
    // Faces as corner quads (counter-clockwise seen from outside).
    const F: [[usize; 4]; 6] = [
        [0, 2, 3, 1], // -z
        [4, 5, 7, 6], // +z
        [0, 1, 5, 4], // -y
        [2, 6, 7, 3], // +y
        [0, 4, 6, 2], // -x
        [1, 3, 7, 5], // +x
    ];
    let mut v = Vec::with_capacity(12);
    for f in F {
        v.push([c[f[0]], c[f[1]], c[f[2]]]);
        v.push([c[f[0]], c[f[2]], c[f[3]]]);
    }
    v
}

/// The solid of a thing (`None` for nodes without geometry).
pub fn solid(g: &Graph, cache: &mut ShapeCache, id: NodeId) -> Option<Solid> {
    if !is_thing(g, id) {
        return None;
    }
    let ge = g.geom(id)?;
    let p = &g.node(id).params;
    let s = p.scale;
    match &ge.mesh {
        None => {
            let c = (ge.lo + ge.hi) * 0.5 * s;
            let half = (ge.hi - ge.lo) * 0.5 * s;
            Some(Solid {
                id,
                pose: p.pose * Pose::from_translation(c),
                form: Form::Box { half: half.abs() },
            })
        }
        Some(m) => {
            let key = (ge.hash, s.to_bits());
            let (mesh, closed) = match cache.meshes.get(&key) {
                Some(x) => x.clone(),
                None => {
                    let verts: Vec<V3> = m.verts.iter().map(|v| *v * s).collect();
                    let tris = m.tris.clone();
                    let built = if m.watertight {
                        TriMesh::with_flags(verts.clone(), tris.clone(), TriMeshFlags::ORIENTED)
                            .map(|t| (t, true))
                            .ok()
                    } else {
                        None
                    };
                    let (t, closed) = match built {
                        Some(x) => x,
                        None => (TriMesh::new(verts, tris).ok()?, false),
                    };
                    let v = (Arc::new(t), closed);
                    cache.meshes.insert(key, v.clone());
                    v
                }
            };
            Some(Solid {
                id,
                pose: p.pose,
                form: Form::Mesh { mesh, closed },
            })
        }
    }
}

/// Lower bound of the distance between two axis-aligned boxes.
pub fn aabb_gap(a: (V3, V3), b: (V3, V3)) -> f64 {
    let dx = (a.0.x - b.1.x).max(b.0.x - a.1.x).max(0.0);
    let dy = (a.0.y - b.1.y).max(b.0.y - a.1.y).max(0.0);
    let dz = (a.0.z - b.1.z).max(b.0.z - a.1.z).max(0.0);
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Signed separation of two solids with witness points.
pub fn sep(a: &Solid, b: &Solid) -> Sep {
    // Two boxes: overlap and touching are decided exactly by the separating-axis test
    // (GJK can report a spurious gap for boxes touching along an edge, e.g. at a hinge).
    if let (Form::Box { half: ha }, Form::Box { half: hb }) = (&a.form, &b.form) {
        let (depth, n) = sat_boxes(&a.pose, *ha, &b.pose, *hb);
        if depth >= 0.0 {
            let (ca, cb) = (a.pose.translation, b.pose.translation);
            return Sep {
                dist: -depth,
                pa: a.project(cb),
                pb: b.project(ca),
                normal: n,
                exact: true,
            };
        }
    }
    a.with(|sa| {
        b.with(|sb| {
            let d = pq::distance(&a.pose, sa, &b.pose, sb)
                .map(|x| x.distance)
                .unwrap_or(f64::NAN);
            let mut exact = true;
            if d > 0.0 {
                // Separated surfaces; a closed solid may still contain the other.
                if !(a.is_box() && b.is_box())
                    && ((b.closed() && a.points().first().is_some_and(|p| b.contains(*p)))
                        || (a.closed() && b.points().first().is_some_and(|p| a.contains(*p))))
                {
                    let (ca, cb) = (a.pose.translation, b.pose.translation);
                    let n = (cb - ca).normalize_or(V3::Z);
                    return Sep {
                        dist: -d,
                        pa: ca,
                        pb: cb,
                        normal: n,
                        exact: false,
                    };
                }
                if let Ok(pq::ClosestPoints::WithinMargin(p1, p2)) =
                    pq::closest_points(&a.pose, sa, &b.pose, sb, d * 1.000_001 + 1e-9)
                {
                    // The gap is the witnesses' distance: the distance query alone can
                    // over-state it for turned boxes, the closest points do not (and points on
                    // the two surfaces are never nearer than the true gap).
                    let n = (p2 - p1).normalize_or(V3::Z);
                    let w = (p2 - p1).length();
                    return Sep {
                        dist: if w > 0.0 { w.min(d) } else { d },
                        pa: p1,
                        pb: p2,
                        normal: n,
                        exact,
                    };
                }
            }
            // Touching or overlapping. Two boxes: exact depth by the separating-axis test
            // (EPA is unreliable when they only touch along an edge, e.g. at a hinge).
            if let (Form::Box { half: ha }, Form::Box { half: hb }) = (&a.form, &b.form) {
                let (depth, n) = sat_boxes(&a.pose, *ha, &b.pose, *hb);
                let (ca, cb) = (a.pose.translation, b.pose.translation);
                return Sep {
                    dist: -depth.max(0.0),
                    pa: a.project(cb),
                    pb: b.project(ca),
                    normal: n,
                    exact: true,
                };
            }
            // Meshes: penetration from per-triangle contacts (an estimate).
            exact = false;
            match pq::contact(&a.pose, sa, &b.pose, sb, 1e-6) {
                Ok(Some(c)) => Sep {
                    dist: c.dist.min(0.0),
                    pa: c.point1,
                    pb: c.point2,
                    normal: c.normal1,
                    exact: exact || c.dist >= 0.0,
                },
                _ => {
                    let (ca, cb) = (a.pose.translation, b.pose.translation);
                    Sep {
                        dist: if d.is_nan() { 0.0 } else { d.min(0.0) },
                        pa: ca,
                        pb: cb,
                        normal: (cb - ca).normalize_or(V3::Z),
                        exact: false,
                    }
                }
            }
        })
    })
}

/// Overlap depth of two oriented boxes along the separating-axis candidates (3 + 3 face
/// normals, 9 edge cross products): the smallest overlap and its axis (from `a` to `b`).
/// A negative depth means separated along that axis.
pub fn sat_boxes(pa: &Pose, ha: V3, pb: &Pose, hb: V3) -> (f64, V3) {
    let ax = [
        pa.rotation * V3::X,
        pa.rotation * V3::Y,
        pa.rotation * V3::Z,
    ];
    let bx = [
        pb.rotation * V3::X,
        pb.rotation * V3::Y,
        pb.rotation * V3::Z,
    ];
    let d = pb.translation - pa.translation;
    let mut axes: Vec<V3> = ax.iter().chain(bx.iter()).copied().collect();
    for i in &ax {
        for j in &bx {
            let c = i.cross(*j);
            if c.length() > 1e-9 {
                axes.push(c.normalize());
            }
        }
    }
    let mut best = (f64::INFINITY, V3::Z);
    for n in axes {
        let ra = ha.x * ax[0].dot(n).abs() + ha.y * ax[1].dot(n).abs() + ha.z * ax[2].dot(n).abs();
        let rb = hb.x * bx[0].dot(n).abs() + hb.y * bx[1].dot(n).abs() + hb.z * bx[2].dot(n).abs();
        let dist = d.dot(n);
        let ov = ra + rb - dist.abs();
        if ov < best.0 {
            best = (ov, if dist >= 0.0 { n } else { -n });
        }
    }
    best
}

/// Live things of a node: itself when it is a thing, else its thing descendants.
pub fn things_of(g: &Graph, id: NodeId) -> Vec<NodeId> {
    if is_thing(g, id) {
        return vec![id];
    }
    g.descendants(id)
        .into_iter()
        .filter(|&x| is_thing(g, x))
        .collect()
}

/// World AABB of a thing from the memo layer (up-frame bounds mapped back).
pub fn world_bounds(d: &Derived, id: NodeId) -> Option<(V3, V3)> {
    let (lo, hi) = d.bounds(id)?;
    let (a, b) = (d.rules.from_up(lo), d.rules.from_up(hi));
    Some((a.min(b), a.max(b)))
}

/// Things whose registered bounds come within `r` of a world box (broad phase).
/// Things with a zero extent on some axis (a point, a flat sheet), with their world bounds:
/// the bounds index answers box queries only for positive overlap, so these are never among
/// its answers and are checked separately.
pub fn flat_things(g: &Graph, d: &Derived) -> Vec<(NodeId, (V3, V3))> {
    things_of(g, g.root)
        .into_iter()
        .filter_map(|i| {
            let (a, b) = d.bounds(i)?;
            let e = b - a;
            (e.x <= 0.0 || e.y <= 0.0 || e.z <= 0.0).then_some((i, (a, b)))
        })
        .collect()
}

pub fn near_box(d: &Derived, lo: V3, hi: V3, r: f64) -> Vec<NodeId> {
    let (a, b) = (d.rules.to_up(lo), d.rules.to_up(hi));
    let (ulo, uhi) = (
        a.min(b) - V3::splat(r + 1e-9),
        a.max(b) + V3::splat(r + 1e-9),
    );
    d.in_box(ulo, uhi)
}
