//! Declarative soft objects: cloth, rope and soft props, with pins and attachments.
//!
//! The agent states *what* (a named material, a size, where it hangs); the engine chooses the
//! resolution, substeps and solver settings from the requested [`Fidelity`] and reports them
//! (`sim::soft::SolverSettings`). Specs here hold geometry in world space (metres, Z up per
//! `WorldRules::gravity`) and never solver numbers.
//!
//! - [`ClothSpec`]: an open sheet from a rectangle, a disc or any open triangle mesh.
//! - [`RopeSpec`]: a polyline with a radius; [`RopeSpec::between`] hangs a rope of a given length
//!   between two points, starting from its inextensible catenary.
//! - [`SoftPropSpec`]: a closed mesh filled with volume cells.
//! - [`Pin`]: hold a vertex where it is ([`Anchor::World`]) or attach it to a body
//!   ([`Anchor::Body`], two-way).
//!
//! [`SoftScene`] collects them; [`SoftScene::check`] validates names and materials against a
//! [`World`] and returns findings instead of failing on the first problem.

use crate::math::{up_of, Pose, V3};
use crate::types::{ColliderShape, Finding, Provenance, Severity, World};
use crate::world::soft_materials::{self, SoftClass, SoftMaterial};
use crate::{Result, WorldError};

/// Requested fidelity: sets resolution and solver effort (see `sim::soft`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Fidelity {
    /// Coarse and fast: layout checks, contact sheets.
    Proof,
    /// Default: film previews.
    #[default]
    Preview,
    /// Fine: final frames and validation.
    Final,
}

impl Fidelity {
    pub fn name(self) -> &'static str {
        match self {
            Fidelity::Proof => "proof",
            Fidelity::Preview => "preview",
            Fidelity::Final => "final",
        }
    }
    /// Target cloth edge length, metres.
    pub fn cloth_edge(self) -> f64 {
        match self {
            Fidelity::Proof => 0.04,
            Fidelity::Preview => 0.025,
            Fidelity::Final => 0.015,
        }
    }
    /// Most particles per cloth (the edge grows to stay under it).
    pub fn cloth_max_vertices(self) -> usize {
        match self {
            Fidelity::Proof => 2_500,
            Fidelity::Preview => 8_000,
            Fidelity::Final => 25_000,
        }
    }
    /// Target rope segment length, metres.
    pub fn rope_segment(self) -> f64 {
        match self {
            Fidelity::Proof => 0.05,
            Fidelity::Preview => 0.03,
            Fidelity::Final => 0.02,
        }
    }
    /// Target cell size of soft props, metres.
    pub fn cell_size(self) -> f64 {
        match self {
            Fidelity::Proof => 0.05,
            Fidelity::Preview => 0.03,
            Fidelity::Final => 0.02,
        }
    }
}

/// What a pinned vertex is held by.
#[derive(Clone, Debug, PartialEq)]
pub enum Anchor {
    /// Held in place in the world (a nail, a hook that never moves): infinite mass.
    World,
    /// Attached to a body (static, dynamic or kinematic) at the vertex's starting position:
    /// a two-way point constraint; the body feels the pull.
    Body(String),
}

/// Which vertex a pin holds.
#[derive(Clone, Debug, PartialEq)]
pub enum PinAt {
    /// Vertex index of the built mesh (rarely useful: the engine chooses the resolution).
    Vertex(u32),
    /// The vertex nearest a world point.
    Nearest(V3),
    /// Every vertex within `radius` of a world point.
    Within(V3, f64),
    /// The four corners of a rectangular cloth.
    Corners,
    /// The first rope particle.
    Start,
    /// The last rope particle.
    End,
    /// The rope particle at this fraction of its length (0..1).
    Fraction(f64),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Pin {
    pub at: PinAt,
    pub anchor: Anchor,
}

impl Pin {
    pub fn world(at: PinAt) -> Self {
        Self {
            at,
            anchor: Anchor::World,
        }
    }
    pub fn body(at: PinAt, body: &str) -> Self {
        Self {
            at,
            anchor: Anchor::Body(body.to_string()),
        }
    }
}

/// Shape of a cloth.
#[derive(Clone, Debug, PartialEq)]
pub enum ClothShape {
    /// Parallelogram `corner + s·u + t·v`, `s, t ∈ [0, 1]` (`|u|`, `|v|` are the side lengths).
    Rect { corner: V3, u: V3, v: V3 },
    /// Flat disc.
    Disc { center: V3, normal: V3, radius: f64 },
    /// Any open triangle mesh, world space; used as given (no remeshing).
    Mesh { verts: Vec<V3>, tris: Vec<[u32; 3]> },
}

#[derive(Clone, Debug, PartialEq)]
pub struct ClothSpec {
    pub name: String,
    pub shape: ClothShape,
    /// Named fabric (see [`soft_materials`]).
    pub material: String,
    /// Sheet thickness, metres (`None`: the material's).
    pub thickness: Option<f64>,
    pub pins: Vec<Pin>,
    /// Cloth-on-itself contacts (default on).
    pub self_collision: bool,
    /// Initial velocity of every particle, m/s.
    pub velocity: V3,
}

impl ClothSpec {
    pub fn new(name: &str, shape: ClothShape, material: &str) -> Self {
        Self {
            name: name.to_string(),
            shape,
            material: material.to_string(),
            thickness: None,
            pins: Vec::new(),
            self_collision: true,
            velocity: V3::ZERO,
        }
    }

    /// A level rectangle of `size = [along x, along y]` centred at `center` (`up` is the world's
    /// up; the rectangle is spanned by two horizontal axes).
    pub fn horizontal(name: &str, center: V3, size: [f64; 2], up: V3, material: &str) -> Self {
        let (a, b) = horizontal_axes(up);
        let u = a * size[0];
        let v = b * size[1];
        Self::new(
            name,
            ClothShape::Rect {
                corner: center - u * 0.5 - v * 0.5,
                u,
                v,
            },
            material,
        )
    }

    /// "A `size` `fabric` tablecloth over `table`": a level sheet centred over the top of the
    /// body's bounding box, `gap` above it. Fails if the body does not exist.
    pub fn over_body(
        world: &World,
        name: &str,
        body: &str,
        size: [f64; 2],
        gap: f64,
        material: &str,
    ) -> Result<Self> {
        let b = world
            .body(body)
            .ok_or_else(|| WorldError::NotFound(format!("body '{body}'")))?;
        let up = up_of(world.rules.gravity);
        let verts = crate::world::posed_vertices(&b.mesh, &b.rest);
        let pts: Vec<V3> = if verts.is_empty() {
            collider_points(&b.collider, &b.rest)
        } else {
            verts
        };
        let top = pts.iter().map(|p| p.dot(up)).fold(f64::MIN, f64::max);
        let c = pts.iter().fold(V3::ZERO, |s, p| s + *p) / pts.len() as f64;
        let center = c + up * (top - c.dot(up) + gap);
        Ok(Self::horizontal(name, center, size, up, material))
    }

    pub fn pin(mut self, pin: Pin) -> Self {
        self.pins.push(pin);
        self
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RopeSpec {
    pub name: String,
    /// Centre line, world space, at least two points.
    pub points: Vec<V3>,
    /// Radius, metres (`None`: half the material's diameter).
    pub radius: Option<f64>,
    /// Named rope material.
    pub material: String,
    pub pins: Vec<Pin>,
}

impl RopeSpec {
    pub fn new(name: &str, points: Vec<V3>, material: &str) -> Self {
        Self {
            name: name.to_string(),
            points,
            radius: None,
            material: material.to_string(),
            pins: Vec::new(),
        }
    }

    /// "A `length` m rope between `a` and `b`": both ends pinned in the world (or attached with
    /// [`Self::pin`] afterwards), starting as the inextensible catenary through `a` and `b` in
    /// the vertical plane (straight when `length` ≤ the distance). 64 sample points; the
    /// simulation resamples to its own resolution.
    pub fn between(name: &str, a: V3, b: V3, length: f64, up: V3, material: &str) -> Self {
        let points = catenary_points(a, b, length, up, 64);
        Self::new(name, points, material)
    }

    pub fn pin(mut self, pin: Pin) -> Self {
        self.pins.push(pin);
        self
    }

    /// Polyline length.
    pub fn length(&self) -> f64 {
        self.points.windows(2).map(|w| (w[1] - w[0]).length()).sum()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct SoftPropSpec {
    pub name: String,
    /// Closed, outward-wound triangle mesh, world space.
    pub verts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    /// Named elastomer.
    pub material: String,
    pub pins: Vec<Pin>,
}

impl SoftPropSpec {
    pub fn new(name: &str, verts: Vec<V3>, tris: Vec<[u32; 3]>, material: &str) -> Self {
        Self {
            name: name.to_string(),
            verts,
            tris,
            material: material.to_string(),
            pins: Vec::new(),
        }
    }
}

/// One soft object.
#[derive(Clone, Debug, PartialEq)]
pub enum SoftObject {
    Cloth(ClothSpec),
    Rope(RopeSpec),
    Prop(SoftPropSpec),
}

impl SoftObject {
    pub fn name(&self) -> &str {
        match self {
            SoftObject::Cloth(c) => &c.name,
            SoftObject::Rope(r) => &r.name,
            SoftObject::Prop(p) => &p.name,
        }
    }
    pub fn pins(&self) -> &[Pin] {
        match self {
            SoftObject::Cloth(c) => &c.pins,
            SoftObject::Rope(r) => &r.pins,
            SoftObject::Prop(p) => &p.pins,
        }
    }
    pub fn material_name(&self) -> &str {
        match self {
            SoftObject::Cloth(c) => &c.material,
            SoftObject::Rope(r) => &r.material,
            SoftObject::Prop(p) => &p.material,
        }
    }
    pub fn class(&self) -> SoftClass {
        match self {
            SoftObject::Cloth(_) => SoftClass::Fabric,
            SoftObject::Rope(_) => SoftClass::Rope,
            SoftObject::Prop(_) => SoftClass::Elastomer,
        }
    }
    /// Resolves the named material for this object's class.
    pub fn material(&self) -> Result<SoftMaterial> {
        let n = self.material_name();
        soft_materials::find(n, Some(self.class())).ok_or_else(|| {
            WorldError::NotFound(format!(
                "soft material '{n}' for '{}' (known: {})",
                self.name(),
                soft_materials::names().join(", ")
            ))
        })
    }
}

/// The soft objects of a world (kept beside [`World`], whose contract has no soft objects).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SoftScene {
    pub objects: Vec<SoftObject>,
}

impl SoftScene {
    pub fn new() -> Self {
        Self::default()
    }

    fn add(&mut self, o: SoftObject) -> Result<()> {
        if self.objects.iter().any(|x| x.name() == o.name()) {
            return Err(WorldError::Invalid(format!(
                "soft object '{}' already exists",
                o.name()
            )));
        }
        o.material()?;
        self.objects.push(o);
        Ok(())
    }

    /// `world.add_cloth(..)`: adds a cloth; fails on a duplicate name or unknown fabric.
    pub fn add_cloth(&mut self, spec: ClothSpec) -> Result<()> {
        self.add(SoftObject::Cloth(spec))
    }
    pub fn add_rope(&mut self, spec: RopeSpec) -> Result<()> {
        self.add(SoftObject::Rope(spec))
    }
    pub fn add_soft_prop(&mut self, spec: SoftPropSpec) -> Result<()> {
        self.add(SoftObject::Prop(spec))
    }

    pub fn get(&self, name: &str) -> Option<&SoftObject> {
        self.objects.iter().find(|o| o.name() == name)
    }

    /// Spec-level checks against `world` (exact: no simulation): unknown anchor bodies, ropes
    /// shorter than two points, objects with nothing holding them and nothing below them
    /// (`SOFT_UNSUPPORTED`, they would fall for ever).
    pub fn check(&self, world: &World) -> Vec<Finding> {
        let mut out = Vec::new();
        let up = up_of(world.rules.gravity);
        let finding =
            |code: &str, sev, subject: &str, value, limit, msg: String, fix: &str| Finding {
                code: code.to_string(),
                severity: sev,
                subject: subject.to_string(),
                frames: None,
                value,
                limit,
                unit: "",
                message: msg,
                fix: Some(fix.to_string()),
                how: Provenance::Exact,
            };
        for o in &self.objects {
            for p in o.pins() {
                if let Anchor::Body(b) = &p.anchor {
                    if world.body(b).is_none() {
                        out.push(finding(
                            "SOFT_PIN_BODY",
                            Severity::Fail,
                            o.name(),
                            0.0,
                            0.0,
                            format!("pin anchor body '{b}' does not exist"),
                            "name an existing body or use a world pin",
                        ));
                    }
                }
            }
            let pts = spec_points(o);
            if pts.len() < 2 {
                out.push(finding(
                    "SOFT_EMPTY",
                    Severity::Fail,
                    o.name(),
                    pts.len() as f64,
                    2.0,
                    "soft object has fewer than two points".into(),
                    "give a longer polyline or a mesh",
                ));
                continue;
            }
            if o.pins().is_empty() && !support_below(world, &pts, up) {
                out.push(finding(
                    "SOFT_UNSUPPORTED",
                    Severity::Fail,
                    o.name(),
                    0.0,
                    0.0,
                    "nothing holds it and nothing is below it: it falls for ever".into(),
                    "add a floor or pin it",
                ));
            }
        }
        out
    }
}

/// Geometry points of a spec (before meshing).
pub fn spec_points(o: &SoftObject) -> Vec<V3> {
    match o {
        SoftObject::Cloth(c) => match &c.shape {
            ClothShape::Rect { corner, u, v } => {
                vec![*corner, *corner + *u, *corner + *v, *corner + *u + *v]
            }
            ClothShape::Disc {
                center,
                normal,
                radius,
            } => {
                let (a, b) = horizontal_axes(normal.normalize_or(V3::Z));
                vec![
                    *center + a * *radius,
                    *center - a * *radius,
                    *center + b * *radius,
                    *center - b * *radius,
                ]
            }
            ClothShape::Mesh { verts, .. } => verts.clone(),
        },
        SoftObject::Rope(r) => r.points.clone(),
        SoftObject::Prop(p) => p.verts.clone(),
    }
}

/// Whether some world body's bounding box lies below the footprint of `pts` (along `up`).
fn support_below(world: &World, pts: &[V3], up: V3) -> bool {
    let (a, b) = horizontal_axes(up);
    let lo_a = pts.iter().map(|p| p.dot(a)).fold(f64::MAX, f64::min);
    let hi_a = pts.iter().map(|p| p.dot(a)).fold(f64::MIN, f64::max);
    let lo_b = pts.iter().map(|p| p.dot(b)).fold(f64::MAX, f64::min);
    let hi_b = pts.iter().map(|p| p.dot(b)).fold(f64::MIN, f64::max);
    let top = pts.iter().map(|p| p.dot(up)).fold(f64::MIN, f64::max);
    world.bodies.iter().any(|body| {
        let mut v = crate::world::posed_vertices(&body.mesh, &body.rest);
        if v.is_empty() {
            v.push(body.rest.translation);
        }
        let (ba0, ba1) = minmax(v.iter().map(|p| p.dot(a)));
        let (bb0, bb1) = minmax(v.iter().map(|p| p.dot(b)));
        let (bu0, _) = minmax(v.iter().map(|p| p.dot(up)));
        ba1 >= lo_a && ba0 <= hi_a && bb1 >= lo_b && bb0 <= hi_b && bu0 <= top
    })
}

fn minmax(it: impl Iterator<Item = f64>) -> (f64, f64) {
    it.fold((f64::MAX, f64::MIN), |(l, h), x| (l.min(x), h.max(x)))
}

/// Points whose hull bounds a collider shape at `pose` (box corners, sphere/capsule axis
/// extremes, hull points); the pose origin for a bare `TriMesh`.
pub fn collider_points(shape: &ColliderShape, pose: &Pose) -> Vec<V3> {
    match shape {
        ColliderShape::Box { half } => (0..8)
            .map(|c| {
                pose * V3::new(
                    if c & 1 == 0 { -half.x } else { half.x },
                    if c & 2 == 0 { -half.y } else { half.y },
                    if c & 4 == 0 { -half.z } else { half.z },
                )
            })
            .collect(),
        ColliderShape::Sphere { r } => [V3::X, V3::Y, V3::Z, -V3::X, -V3::Y, -V3::Z]
            .iter()
            .map(|d| pose.translation + *d * *r)
            .collect(),
        ColliderShape::Capsule {
            half_height,
            r,
            axis,
        } => {
            let mut out = Vec::new();
            for s in [-1.0, 1.0] {
                let c = pose * (*axis * (s * half_height));
                for d in [V3::X, V3::Y, V3::Z, -V3::X, -V3::Y, -V3::Z] {
                    out.push(c + d * *r);
                }
            }
            out
        }
        ColliderShape::Convex { points } => points.iter().map(|p| pose * *p).collect(),
        ColliderShape::TriMesh => vec![pose.translation],
        ColliderShape::Compound(parts) => parts
            .iter()
            .flat_map(|(p, sh)| collider_points(sh, &(*pose * *p)))
            .collect(),
    }
}

/// Two horizontal unit axes `(a, b)` with `a × b = up` (a fixed, deterministic choice).
pub fn horizontal_axes(up: V3) -> (V3, V3) {
    let seed = if up.x.abs() < 0.9 { V3::X } else { V3::Y };
    let a = (seed - up * seed.dot(up)).normalize();
    let b = up.cross(a);
    (a, b)
}

/// `n + 1` points of the inextensible catenary of `length` through `a` and `b` (vertical
/// plane through them, `up` against gravity). Straight segment if `length` ≤ |b − a|; a
/// vertical fold (two straight halves) when the ends are vertically aligned.
pub fn catenary_points(a: V3, b: V3, length: f64, up: V3, n: usize) -> Vec<V3> {
    let n = n.max(2);
    let d = b - a;
    let dz = d.dot(up);
    let hvec = d - up * dz;
    let span = hvec.length();
    if length <= d.length() * (1.0 + 1e-12) {
        return (0..=n).map(|i| a + d * (i as f64 / n as f64)).collect();
    }
    if span < 1e-9 {
        // Folded: down from the higher end and back up.
        let (top, bot) = if dz >= 0.0 { (b, a) } else { (a, b) };
        let drop = 0.5 * (length + (top - bot).length());
        let mut pts = Vec::with_capacity(n + 1);
        for i in 0..=n {
            let s = length * i as f64 / n as f64;
            let p = if s <= length - drop {
                bot - up * s
            } else {
                bot - up * (length - drop) + up * (s - (length - drop))
            };
            pts.push(if dz >= 0.0 { p } else { top - (p - bot) });
        }
        return pts;
    }
    let x_hat = hvec / span;
    let (a_c, x0, z0) = catenary_params(span, dz, length);
    // z(x) = z0 + a cosh((x - x0)/a); arc length s(x) = a sinh((x - x0)/a) - a sinh(-x0/a).
    let s_at = |x: f64| a_c * libm::sinh((x - x0) / a_c) - a_c * libm::sinh(-x0 / a_c);
    let mut pts = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let target = length * i as f64 / n as f64;
        // Invert s(x) by bisection on [0, span] (s is increasing).
        let (mut lo, mut hi) = (0.0, span);
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if s_at(mid) < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let x = 0.5 * (lo + hi);
        let z = z0 + a_c * libm::cosh((x - x0) / a_c) - (z0 + a_c * libm::cosh(-x0 / a_c));
        pts.push(a + x_hat * x + up * z);
    }
    pts[0] = a;
    pts[n] = b;
    pts
}

/// Catenary `z = z0 + a cosh((x − x0)/a)` through `(0, 0)` and `(span, dz)` with arc length
/// `length` (> chord). Returns `(a, x0, z0)`.
pub fn catenary_params(span: f64, dz: f64, length: f64) -> (f64, f64, f64) {
    // sqrt(L² − dz²) = 2a sinh(span / 2a): solve for a by bisection in log space.
    let target = (length * length - dz * dz).max(0.0).sqrt();
    let f = |a: f64| 2.0 * a * libm::sinh(span / (2.0 * a)) - target;
    let (mut lo, mut hi) = (span * 1e-4, span * 1e6);
    for _ in 0..300 {
        let mid = (lo * hi).sqrt();
        // f decreases with a.
        if f(mid) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let a = (lo * hi).sqrt();
    // Shift: dz = a[cosh((span - x0)/a) - cosh(-x0/a)] = 2a sinh(span/2a) sinh((span/2 - x0)/a).
    let x0 = span * 0.5 - a * libm::asinh(dz / (2.0 * a * libm::sinh(span / (2.0 * a))));
    let z0 = -a * libm::cosh(-x0 / a);
    (a, x0, z0)
}

/// `(verts, tris, (nu, nv))` of [`grid_mesh`].
pub type GridMesh = (Vec<V3>, Vec<[u32; 3]>, (usize, usize));

/// Grid of a parallelogram with about `edge`-long sides: `(verts, tris)`, alternating
/// diagonals, row-major `i * nv + j`. Also returns `(nu, nv)`.
pub fn grid_mesh(corner: V3, u: V3, v: V3, edge: f64, max_vertices: usize) -> GridMesh {
    let mut h = edge.max(1e-4);
    let (mut nu, mut nv);
    loop {
        nu = ((u.length() / h).ceil() as usize).max(1) + 1;
        nv = ((v.length() / h).ceil() as usize).max(1) + 1;
        if nu * nv <= max_vertices.max(4) {
            break;
        }
        h *= 1.05;
    }
    let mut verts = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        for j in 0..nv {
            verts
                .push(corner + u * (i as f64 / (nu - 1) as f64) + v * (j as f64 / (nv - 1) as f64));
        }
    }
    let idx = |i: usize, j: usize| (i * nv + j) as u32;
    let mut tris = Vec::with_capacity(2 * (nu - 1) * (nv - 1));
    for i in 0..nu - 1 {
        for j in 0..nv - 1 {
            if (i + j) % 2 == 0 {
                tris.push([idx(i, j), idx(i + 1, j), idx(i + 1, j + 1)]);
                tris.push([idx(i, j), idx(i + 1, j + 1), idx(i, j + 1)]);
            } else {
                tris.push([idx(i, j), idx(i + 1, j), idx(i, j + 1)]);
                tris.push([idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)]);
            }
        }
    }
    (verts, tris, (nu, nv))
}

/// Disc of concentric rings `k = 1..=nr` with `6k` vertices each, about `edge` apart.
pub fn disc_mesh(
    center: V3,
    normal: V3,
    radius: f64,
    edge: f64,
    max_vertices: usize,
) -> (Vec<V3>, Vec<[u32; 3]>) {
    let n = normal.normalize_or(V3::Z);
    let (a, b) = horizontal_axes(n);
    let mut nr = ((radius / edge.max(1e-4)).ceil() as usize).max(1);
    while 1 + 3 * nr * (nr + 1) > max_vertices.max(7) && nr > 1 {
        nr -= 1;
    }
    let mut verts = vec![center];
    let mut ring_start = vec![0usize];
    for k in 1..=nr {
        ring_start.push(verts.len());
        let r = radius * k as f64 / nr as f64;
        let m = 6 * k;
        for t in 0..m {
            let ang = std::f64::consts::TAU * t as f64 / m as f64;
            verts.push(center + (a * libm::cos(ang) + b * libm::sin(ang)) * r);
        }
    }
    let mut tris = Vec::new();
    for k in 1..=nr {
        let (m_in, m_out) = (if k == 1 { 1 } else { 6 * (k - 1) }, 6 * k);
        let (s_in, s_out) = (ring_start[k - 1], ring_start[k]);
        let (mut i, mut o) = (0usize, 0usize);
        // March around both rings by angle (counter-clockwise about `n`), advancing the ring
        // whose next vertex comes first; the centre (one vertex) is a fan.
        while o < m_out || (m_in > 1 && i < m_in) {
            let vi = (s_in + i % m_in) as u32;
            let vo = (s_out + o % m_out) as u32;
            let next_i = (i + 1) as f64 / m_in as f64;
            let next_o = (o + 1) as f64 / m_out as f64;
            if m_in == 1 || (o < m_out && (i >= m_in || next_o <= next_i)) {
                let vo2 = (s_out + (o + 1) % m_out) as u32;
                tris.push([vi, vo, vo2]);
                o += 1;
            } else {
                let vi2 = (s_in + (i + 1) % m_in) as u32;
                tris.push([vi, vo, vi2]);
                i += 1;
            }
        }
    }
    (verts, tris)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn catenary_has_requested_length_and_ends() {
        let up = V3::Z;
        let (a, b) = (V3::new(0.0, 0.0, 2.0), V3::new(2.0, 0.0, 2.3));
        let pts = catenary_points(a, b, 3.0, up, 400);
        let len: f64 = pts.windows(2).map(|w| (w[1] - w[0]).length()).sum();
        assert!((len - 3.0).abs() < 1e-4, "{len}");
        assert!((pts[0] - a).length() < 1e-12 && (pts[400] - b).length() < 1e-12);
    }

    #[test]
    fn disc_mesh_is_a_disc() {
        let (v, t) = disc_mesh(V3::ZERO, V3::Z, 0.15, 0.02, 10_000);
        let area: f64 = t
            .iter()
            .map(|t| {
                let (a, b, c) = (v[t[0] as usize], v[t[1] as usize], v[t[2] as usize]);
                0.5 * (b - a).cross(c - a).dot(V3::Z)
            })
            .sum();
        // Inscribed polygon area ≤ πr², every triangle counter-clockwise.
        let exact = std::f64::consts::PI * 0.15 * 0.15;
        assert!(area > 0.98 * exact && area <= exact, "{area} {exact}");
        assert!(t.iter().all(|t| {
            let (a, b, c) = (v[t[0] as usize], v[t[1] as usize], v[t[2] as usize]);
            (b - a).cross(c - a).dot(V3::Z) > 0.0
        }));
    }
}
