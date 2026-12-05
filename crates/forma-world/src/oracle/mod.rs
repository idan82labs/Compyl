//! Read-only physical and geometric questions answered without simulating.
//!
//! - [`statics`]: support graph, support polygon, stability margin, tipping and slide
//!   thresholds, floating and penetrating bodies; [`stable_static`].
//! - [`affordance`]: support surfaces, seats, tabletops, steps, floors.
//! - [`sight`]: line of sight and fit tests.
//! - [`dynamic`]: the simulated oracle `stable()` (seeded settle + perturbed ensemble).
//!
//! Direct queries ([`mass`], [`com`], [`inertia`], [`supports`]) return an [`Answer`] whose
//! provenance is the body's own.

pub mod affordance;
pub mod dynamic;
pub mod sight;
pub mod statics;

pub use statics::{stable_static, StaticAnalysis, StaticParams};

use rapier3d_f64::parry::shape::{ConvexPolyhedron, TriMesh, TriMeshFlags};
use rapier3d_f64::parry::transformation::try_convex_hull;

use crate::math::{up_of, Pose, M3, V3};
use crate::types::{Body, Provenance, World};
use crate::world::mass::{integrals, rotate_inertia};
use crate::world::{posed_triangles, posed_vertices, tri_normal_area};
use crate::{Result, WorldError};

/// A value with its provenance.
#[derive(Clone, Debug)]
pub struct Answer<T> {
    pub value: T,
    pub how: Provenance,
}

/// Index of a body by name.
pub fn body_index(world: &World, name: &str) -> Result<usize> {
    world
        .bodies
        .iter()
        .position(|b| b.name == name)
        .ok_or_else(|| WorldError::NotFound(format!("body '{name}'")))
}

/// Mass in kg.
pub fn mass(world: &World, name: &str) -> Result<Answer<f64>> {
    let b = &world.bodies[body_index(world, name)?];
    Ok(Answer {
        value: b.mass.mass,
        how: b.mass.how.clone(),
    })
}

/// Centre of mass in world coordinates at the rest pose.
pub fn com(world: &World, name: &str) -> Result<Answer<V3>> {
    let b = &world.bodies[body_index(world, name)?];
    Ok(Answer {
        value: b.rest.transform_point(b.mass.com_local),
        how: b.mass.how.clone(),
    })
}

/// Inertia tensor about the centre of mass, in world axes at the rest pose, kg·m².
pub fn inertia(world: &World, name: &str) -> Result<Answer<M3>> {
    let b = &world.bodies[body_index(world, name)?];
    Ok(Answer {
        value: rotate_inertia(b.mass.inertia_local, b.rest.rotation),
        how: b.mass.how.clone(),
    })
}

/// Names of the bodies `name` rests on (empty when unsupported or not dynamic).
pub fn supports(world: &World, name: &str) -> Result<Vec<String>> {
    let i = body_index(world, name)?;
    let a = statics::analyze(world, &StaticParams::default());
    Ok(a.body(i)
        .map(|s| {
            s.supporters
                .iter()
                .map(|&j| world.bodies[j].name.clone())
                .collect()
        })
        .unwrap_or_default())
}

/// Orthonormal frame with `up` opposite to gravity and two horizontal axes. For Z-up
/// gravity, `e1 = +X`, `e2 = +Y`.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub up: V3,
    pub e1: V3,
    pub e2: V3,
}

impl Frame {
    pub fn from_gravity(g: V3) -> Self {
        let up = up_of(g);
        let seed = if up.x.abs() < 0.9 { V3::X } else { V3::Y };
        let e1 = (seed - up * seed.dot(up)).normalize();
        let e2 = up.cross(e1);
        Self { up, e1, e2 }
    }
    pub fn of(world: &World) -> Self {
        Self::from_gravity(world.rules.gravity)
    }
    /// Coordinates in the plane perpendicular to gravity.
    pub fn to2(&self, p: V3) -> poly2::P2 {
        poly2::P2::new(p.dot(self.e1), p.dot(self.e2))
    }
    pub fn from2(&self, p: poly2::P2, h: f64) -> V3 {
        self.e1 * p.x + self.e2 * p.y + self.up * h
    }
    pub fn height(&self, p: V3) -> f64 {
        p.dot(self.up)
    }
    /// Horizontal part of a vector.
    pub fn horizontal(&self, v: V3) -> V3 {
        v - self.up * v.dot(self.up)
    }
}

/// Names a direction by the nearest world axis (`+X`, `-Z`) when within 10°, else as a
/// rounded unit vector.
pub fn dir_text(v: V3) -> String {
    let n = v.normalize_or_zero();
    for (axis, name) in [(V3::X, "X"), (V3::Y, "Y"), (V3::Z, "Z")] {
        let d = n.dot(axis);
        if d.abs() >= 10f64.to_radians().cos() {
            return format!("{}{name}", if d > 0.0 { "+" } else { "-" });
        }
    }
    format!("({:+.2}, {:+.2}, {:+.2})", n.x, n.y, n.z)
}

/// Precomputed world-space geometry of one body.
pub struct BodyGeo {
    pub verts: Vec<V3>,
    pub tris: Vec<[V3; 3]>,
    pub normals: Vec<V3>,
    pub areas: Vec<f64>,
    pub lo: V3,
    pub hi: V3,
    /// World-space triangle mesh (oriented when the body mesh is watertight).
    pub mesh: Option<TriMesh>,
    /// True when the mesh is watertight (point containment is meaningful).
    pub closed: bool,
    /// Present when the body is convex (hull volume equals mesh volume).
    pub convex: Option<ConvexPolyhedron>,
    pub pose: Pose,
}

impl BodyGeo {
    pub fn new(b: &Body, pose: Pose) -> Self {
        let verts = posed_vertices(&b.mesh, &pose);
        let tris = posed_triangles(&b.mesh, &pose);
        let (normals, areas) = tris
            .iter()
            .map(|t| tri_normal_area(t[0], t[1], t[2]))
            .unzip();
        let (lo, hi) = crate::world::aabb(&verts).unwrap_or((V3::ZERO, V3::ZERO));
        let closed = b.mesh.watertight;
        let idx: Vec<[u32; 3]> = b
            .mesh
            .tris
            .iter()
            .filter(|t| t.iter().all(|&i| (i as usize) < verts.len()))
            .copied()
            .collect();
        let mesh = if idx.is_empty() {
            None
        } else if closed {
            TriMesh::with_flags(
                verts.clone(),
                idx.clone(),
                TriMeshFlags::ORIENTED | TriMeshFlags::MERGE_DUPLICATE_VERTICES,
            )
            .ok()
            .or_else(|| TriMesh::new(verts.clone(), idx.clone()).ok())
        } else {
            TriMesh::new(verts.clone(), idx.clone()).ok()
        };
        let mut convex = None;
        if closed && verts.len() >= 4 {
            if let (Some(mi), Ok((hv, ht))) = (integrals(&verts, &idx), try_convex_hull(&verts)) {
                if let Some(hi_) = integrals(&hv, &ht) {
                    let (mv, hvv) = (mi.volume.abs(), hi_.volume.abs());
                    if mv > 0.0 && hvv <= mv * (1.0 + 1e-6) {
                        convex = ConvexPolyhedron::from_convex_hull(&hv);
                    }
                }
            }
        }
        Self {
            verts,
            tris,
            normals,
            areas,
            lo,
            hi,
            mesh,
            closed,
            convex,
            pose,
        }
    }

    pub fn aabb_overlaps(&self, o: &BodyGeo, margin: f64) -> bool {
        self.lo.x <= o.hi.x + margin
            && o.lo.x <= self.hi.x + margin
            && self.lo.y <= o.hi.y + margin
            && o.lo.y <= self.hi.y + margin
            && self.lo.z <= o.hi.z + margin
            && o.lo.z <= self.hi.z + margin
    }
}

/// World geometry cache: one [`BodyGeo`] per body, at the rest poses.
pub struct WorldGeo {
    pub frame: Frame,
    pub bodies: Vec<BodyGeo>,
}

impl WorldGeo {
    pub fn new(world: &World) -> Self {
        Self {
            frame: Frame::of(world),
            bodies: world
                .bodies
                .iter()
                .map(|b| BodyGeo::new(b, b.rest))
                .collect(),
        }
    }

    /// First hit along `origin + t·dir` (`dir` unit) for `t ∈ [0, max_t]`, skipping bodies
    /// for which `skip` is true: `(body, t, point, normal facing the ray)`.
    pub fn raycast(
        &self,
        origin: V3,
        dir: V3,
        max_t: f64,
        skip: impl Fn(usize) -> bool,
    ) -> Option<(usize, f64, V3, V3)> {
        use rapier3d_f64::parry::query::{Ray, RayCast};
        let ray = Ray::new(origin, dir);
        let mut best: Option<(usize, f64, V3, V3)> = None;
        for (i, g) in self.bodies.iter().enumerate() {
            if skip(i) {
                continue;
            }
            let Some(m) = &g.mesh else { continue };
            let limit = best.map_or(max_t, |b| b.1);
            if let Some(hit) = m.cast_ray_and_get_normal(&Pose::IDENTITY, &ray, limit, false) {
                let mut n = hit.normal;
                if n.dot(dir) > 0.0 {
                    n = -n;
                }
                best = Some((i, hit.time_of_impact, origin + dir * hit.time_of_impact, n));
            }
        }
        best
    }
}

impl WorldGeo {
    /// Whether `p` lies inside a closed body (ray parity along a slightly skewed up ray).
    /// `skip` excludes bodies.
    pub fn inside_closed(&self, p: V3, skip: impl Fn(usize) -> bool) -> bool {
        use rapier3d_f64::parry::query::{Ray, RayCast};
        let dir = (self.frame.up + self.frame.e1 * 1.234_567e-3 + self.frame.e2 * 2.345_678e-3)
            .normalize();
        for (i, g) in self.bodies.iter().enumerate() {
            if skip(i) || !g.closed {
                continue;
            }
            let Some(m) = &g.mesh else { continue };
            if p.x < g.lo.x
                || p.y < g.lo.y
                || p.z < g.lo.z
                || p.x > g.hi.x
                || p.y > g.hi.y
                || p.z > g.hi.z
            {
                continue;
            }
            let mut crossings = 0usize;
            let mut o = p;
            for _ in 0..4096 {
                match m.cast_ray(&Pose::IDENTITY, &Ray::new(o, dir), 1e4, false) {
                    Some(t) => {
                        crossings += 1;
                        o += dir * (t + 1e-9);
                    }
                    None => break,
                }
            }
            if crossings % 2 == 1 {
                return true;
            }
        }
        false
    }
}

/// Small 2D geometry kit used by the oracle and the relation solver. Polygons are
/// counter-clockwise vertex lists.
pub mod poly2 {
    pub use rapier3d_f64::parry::math::Vec2 as P2;

    fn cross(o: P2, a: P2, b: P2) -> f64 {
        (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x)
    }

    /// Convex hull (Andrew's monotone chain), counter-clockwise, without collinear points.
    /// Returns fewer than 3 points for degenerate input (a point or a segment).
    pub fn convex_hull(points: &[P2]) -> Vec<P2> {
        let scale = points
            .iter()
            .filter(|q| q.is_finite())
            .fold(0.0f64, |m, q| m.max(q.x.abs()).max(q.y.abs()))
            .max(1e-9);
        // Snap to a grid far below any physical tolerance so that copies of one point
        // (from adjacent triangles) become identical and sort next to each other.
        let grid = scale.max(1.0) * 1e-10;
        let mut p: Vec<P2> = points
            .iter()
            .filter(|q| q.is_finite())
            .map(|q| P2::new((q.x / grid).round() * grid, (q.y / grid).round() * grid))
            .collect();
        p.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
        p.dedup();
        if p.len() < 3 {
            return p;
        }
        let eps = 1e-12 * scale * scale;
        let mut lower: Vec<P2> = Vec::new();
        for &q in &p {
            while lower.len() >= 2
                && cross(lower[lower.len() - 2], lower[lower.len() - 1], q) <= eps
            {
                lower.pop();
            }
            lower.push(q);
        }
        let mut upper: Vec<P2> = Vec::new();
        for &q in p.iter().rev() {
            while upper.len() >= 2
                && cross(upper[upper.len() - 2], upper[upper.len() - 1], q) <= eps
            {
                upper.pop();
            }
            upper.push(q);
        }
        lower.pop();
        upper.pop();
        lower.extend(upper);
        lower
    }

    /// Signed area (positive for counter-clockwise).
    pub fn area(poly: &[P2]) -> f64 {
        let n = poly.len();
        if n < 3 {
            return 0.0;
        }
        0.5 * (0..n)
            .map(|i| {
                let (a, b) = (poly[i], poly[(i + 1) % n]);
                a.x * b.y - b.x * a.y
            })
            .sum::<f64>()
    }

    /// Closest point on segment `ab` to `p`.
    pub fn closest_on_segment(p: P2, a: P2, b: P2) -> P2 {
        let d = b - a;
        let l2 = d.length_squared();
        if l2 <= 0.0 {
            return a;
        }
        a + d * ((p - a).dot(d) / l2).clamp(0.0, 1.0)
    }

    /// Signed distance from `p` to the boundary of a convex CCW polygon: positive inside,
    /// negative outside. Degenerate polygons (point, segment) have no inside, so the result is
    /// minus the distance to them (0 when `p` lies on them). Returns also the closest
    /// boundary point.
    pub fn signed_distance(p: P2, poly: &[P2]) -> (f64, P2) {
        match poly.len() {
            0 => (f64::NEG_INFINITY, p),
            1 => (-(p - poly[0]).length(), poly[0]),
            2 => {
                let c = closest_on_segment(p, poly[0], poly[1]);
                (-(p - c).length(), c)
            }
            n => {
                let mut inside = true;
                let mut best = (f64::MAX, p);
                for i in 0..n {
                    let (a, b) = (poly[i], poly[(i + 1) % n]);
                    if cross(a, b, p) < 0.0 {
                        inside = false;
                    }
                    let c = closest_on_segment(p, a, b);
                    let d = (p - c).length();
                    if d < best.0 {
                        best = (d, c);
                    }
                }
                if inside {
                    best
                } else {
                    (-best.0, best.1)
                }
            }
        }
    }

    /// Intersection of two convex CCW polygons (Sutherland–Hodgman).
    pub fn clip(subject: &[P2], clipper: &[P2]) -> Vec<P2> {
        let mut out: Vec<P2> = subject.to_vec();
        let n = clipper.len();
        for i in 0..n {
            if out.is_empty() {
                break;
            }
            let (a, b) = (clipper[i], clipper[(i + 1) % n]);
            let input = std::mem::take(&mut out);
            let m = input.len();
            for j in 0..m {
                let cur = input[j];
                let prev = input[(j + m - 1) % m];
                let cin = cross(a, b, cur) >= 0.0;
                let pin = cross(a, b, prev) >= 0.0;
                if cin {
                    if !pin {
                        out.push(intersect(prev, cur, a, b));
                    }
                    out.push(cur);
                } else if pin {
                    out.push(intersect(prev, cur, a, b));
                }
            }
        }
        out
    }

    fn intersect(p: P2, q: P2, a: P2, b: P2) -> P2 {
        let d1 = cross(a, b, p);
        let d2 = cross(a, b, q);
        let t = if (d1 - d2).abs() > 0.0 {
            d1 / (d1 - d2)
        } else {
            0.0
        };
        p + (q - p) * t
    }

    /// Makes a triangle counter-clockwise.
    pub fn ccw(mut t: [P2; 3]) -> [P2; 3] {
        if cross(t[0], t[1], t[2]) < 0.0 {
            t.swap(1, 2);
        }
        t
    }

    /// Distance between two convex polygons (0 when they overlap).
    pub fn distance(a: &[P2], b: &[P2]) -> f64 {
        if a.len() >= 3 && b.len() >= 3 && area(&clip(a, b)).abs() > 0.0 {
            return 0.0;
        }
        let mut best = f64::MAX;
        for (x, y) in [(a, b), (b, a)] {
            for &p in x {
                let d = match y.len() {
                    0 => continue,
                    1 => (p - y[0]).length(),
                    _ => {
                        let (s, _) = signed_distance(p, y);
                        if y.len() >= 3 && s >= 0.0 {
                            0.0
                        } else {
                            s.abs()
                        }
                    }
                };
                best = best.min(d);
            }
        }
        best
    }
}
