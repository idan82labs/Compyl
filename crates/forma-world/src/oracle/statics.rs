//! Static oracle: is the world, as posed, at rest? Answered from geometry and mass
//! properties alone, without simulating.
//!
//! # What is computed, per dynamic body `A`
//! - **Support contacts.** `A` rests on `B` where a downward-facing triangle of `A` and an
//!   upward-facing triangle of `B` (normal within `max_support_slope_deg` of up, up being
//!   opposite to gravity) are anti-parallel within `opposed_deg` and `A`'s triangle lies
//!   within `[-pen_window, contact_tol]` of `B`'s plane; their overlap polygon (exact
//!   convex clip in `B`'s plane) gives contact points. Vertex–face contacts (a vertex of one
//!   body within the same band of a facing triangle of the other) add point contacts, so
//!   spheres, cones and edges are found too.
//! - **Support polygon.** 2D convex hull of all contact points of `A`, projected along
//!   gravity onto the plane perpendicular to it.
//! - **Load.** The centre of mass of `A` plus everything it carries, recursively (stacked
//!   loads). A body resting on several supporters splits its load between them in
//!   proportion to contact area, which makes the result `Estimated { LOAD_SHARED_BY_AREA }`.
//! - **Stability margin.** Signed distance from the load-COM projection to the polygon
//!   boundary; positive inside. On an incline, the projection along gravity makes this the
//!   exact topple test (`tan θ > δ/h`).
//! - **Tipping angle.** `min_e atan2(δ_e, h_e)` over polygon edges, with `δ_e` the signed
//!   distance from the COM projection to the edge line and `h_e` the COM height above the
//!   edge (R4 §5.2).
//! - **Slide.** When every contact normal of `A` is parallel (within 2°) and tilted by
//!   `θ > level_deg`, `A` slides iff `tan θ > μ`, with `μ` the pair friction
//!   ([`crate::world::materials::pair_friction`]) of the least frictional supporter.
//! - **Floating.** No support contact: the vertical gap to the first surface below, by rays
//!   along gravity from `A`'s vertices and down-facing triangle centroids and up from other
//!   bodies' vertices under `A`. This is an upper bound of the true gap (edge–edge crossings
//!   are not sampled), hence `Estimated { VERTEX_RAYS }`.
//! - **Penetration.** Exact GJK/EPA depth when both bodies are convex; otherwise the deepest
//!   vertex of one body inside the other closed body (or below an open support surface),
//!   `Estimated { VERTEX_DEPTH }`, a lower bound.
//!
//! Finding codes: `PENETRATES`, `FLOATING`, `UNSUPPORTED`, `TOPPLES`, `SLIDES` (fail);
//! `NEUTRAL` (balanced on a point or line), `FRAGILE` (stable as posed but by a thin margin,
//! see below), `FRAGILE_FRICTION` (holds by friction with little to spare),
//! `STATIC_UNDETERMINED` (non-parallel tilted supports: needs a settle run) (warn).
//! Lengths in findings are centimetres.
//!
//! # Marginal answers are never a clean pass
//!
//! A rigid-body margin is exact for the posed geometry, but real (and soft-contact
//! simulated) contacts are not: compliant contacts let a loaded edge sink, and placement
//! noise of a millimetre or half a degree is ordinary. A nominally stable answer is
//! therefore reported as a `Warn` finding carrying the number and a fix hint when
//!
//! - `FRAGILE`: the stability margin is below `fragile_margin` (**5 mm**) or the tipping
//!   angle is below `fragile_tip_deg` (**2°**; the margin criterion alone misses tall
//!   bodies, where a few millimetres is a fraction of a degree). Fix: the distance to move
//!   toward the support (to reach the 5 mm margin), or lower/widen the body.
//! - `FRAGILE_FRICTION`: on a tilted support, friction use `tan θ / μ` is above
//!   `fragile_friction` (**0.9**: less than 11 % friction to spare). Fix: the friction or
//!   slope that restores the reserve.
//! - `NEUTRAL`: balanced on a line or a point (margin cannot be positive). Fix: widen the
//!   support or seat the body on a face.
//!
//! Why 5 mm: in the physics referee's 200 placements (T3b, MuJoCo ground truth), every
//! collapse with a positive static margin had a margin ≤ 2.2 mm (stack_024 2.2 mm,
//! stack_045 1.7 mm, stack_027 0.9 mm, ramp_027 2.1 mm) except one perturbation-sensitive
//! stack at 5.9 mm (stack_047); of the 12 placements with a margin between 0 and 5 mm,
//! 4 collapse and 9 change outcome under 1 mm / 0.5° perturbations. Below 5 mm the
//! static answer cannot be trusted either way, so it is a warning, not a pass (and not a
//! fail: 8 of those 12 stand in MuJoCo).

use std::collections::HashMap;

use rapier3d_f64::parry::query::{contact, PointQuery};

use super::poly2::{self, P2};
use super::{dir_text, Answer, BodyGeo, Frame, WorldGeo};
use crate::math::{Pose, V3};
use crate::types::{BodyKind, Finding, Provenance, Report, Severity, World};
use crate::world::materials::pair_friction;

#[derive(Clone, Copy, Debug)]
pub struct StaticParams {
    /// Surfaces closer than this touch, metres.
    pub contact_tol: f64,
    /// Surfaces up to this far *inside* each other still define the support plane.
    pub pen_window: f64,
    /// Penetration deeper than this is reported, metres.
    pub pen_tol: f64,
    /// Face pairs within this angle of anti-parallel are coplanar contacts, degrees.
    pub opposed_deg: f64,
    /// Steepest surface (from horizontal) that can carry weight, degrees.
    pub max_support_slope_deg: f64,
    /// Supports tilted less than this are level (no slide check), degrees.
    pub level_deg: f64,
    /// Margins below this are reported as `FRAGILE`, metres (see module docs).
    pub fragile_margin: f64,
    /// Tipping angles below this are reported as `FRAGILE`, degrees.
    pub fragile_tip_deg: f64,
    /// Friction use `tan θ / μ` above this is reported as `FRAGILE_FRICTION`.
    pub fragile_friction: f64,
}

impl Default for StaticParams {
    fn default() -> Self {
        Self {
            contact_tol: 1e-3,
            pen_window: 0.05,
            pen_tol: 1e-3,
            opposed_deg: 3.0,
            max_support_slope_deg: 60.0,
            level_deg: 0.5,
            fragile_margin: 0.005,
            fragile_tip_deg: 2.0,
            fragile_friction: 0.9,
        }
    }
}

/// Contact of a body with one supporter.
#[derive(Clone, Debug)]
pub struct Contact {
    pub other: usize,
    pub points: Vec<V3>,
    /// Support normal at each point (from the supporter towards the body).
    pub normals: Vec<V3>,
    /// Overlap area of face–face contacts, m².
    pub area: f64,
    /// Area-weighted mean support normal.
    pub normal: V3,
}

#[derive(Clone, Debug)]
pub struct Penetration {
    pub other: usize,
    /// Depth, metres.
    pub depth: f64,
    /// Direction to move the body to separate.
    pub push: V3,
    pub how: Provenance,
}

/// Static state of one dynamic body.
#[derive(Clone, Debug)]
pub struct BodyStatic {
    pub body: usize,
    pub supporters: Vec<usize>,
    pub contacts: Vec<Contact>,
    /// Support polygon vertices (contact points on the hull), CCW about up.
    pub polygon: Vec<V3>,
    pub load_mass: f64,
    pub load_com: V3,
    /// Signed stability margin, metres (positive inside). `None` when unsupported.
    pub margin: Option<f64>,
    /// Horizontal unit vector from the COM projection towards the nearest polygon point.
    pub toward_support: Option<V3>,
    /// Smallest tipping angle over the polygon edges, radians.
    pub tip_angle: Option<f64>,
    /// Tilt of the support normal from up, radians.
    pub slope: f64,
    /// Whether all support normals are parallel (slide test valid).
    pub planar_support: bool,
    /// Least pair friction with any supporter.
    pub mu: Option<f64>,
    /// Vertical gap to the surface below when not in contact.
    pub gap: Option<(f64, Option<usize>)>,
    pub penetrations: Vec<Penetration>,
    pub how: Provenance,
}

/// Static state of every dynamic body.
pub struct StaticAnalysis {
    pub frame: Frame,
    pub bodies: Vec<BodyStatic>,
}

impl StaticAnalysis {
    pub fn body(&self, i: usize) -> Option<&BodyStatic> {
        self.bodies.iter().find(|b| b.body == i)
    }
}

fn tri_aabb(t: &[V3; 3]) -> (V3, V3) {
    (t[0].min(t[1]).min(t[2]), t[0].max(t[1]).max(t[2]))
}

fn aabb_hit(a: (V3, V3), b: (V3, V3), m: f64) -> bool {
    a.0.x <= b.1.x + m
        && b.0.x <= a.1.x + m
        && a.0.y <= b.1.y + m
        && b.0.y <= a.1.y + m
        && a.0.z <= b.1.z + m
        && b.0.z <= a.1.z + m
}

/// Barycentric inside test of `p` projected on the triangle's plane.
fn inside_tri(p: V3, t: &[V3; 3], n: V3) -> bool {
    let e = 1e-12;
    for k in 0..3 {
        let a = t[k];
        let b = t[(k + 1) % 3];
        if (b - a).cross(p - a).dot(n) < -e * (b - a).length_squared() {
            return false;
        }
    }
    true
}

/// Support contacts of `a` on `b`.
pub fn contacts_between(
    ga: &BodyGeo,
    ib: usize,
    gb: &BodyGeo,
    frame: &Frame,
    p: &StaticParams,
) -> Option<Contact> {
    let band = p.pen_window.max(p.contact_tol);
    if !ga.aabb_overlaps(gb, band) {
        return None;
    }
    let cs = p.max_support_slope_deg.to_radians().cos();
    let co = p.opposed_deg.to_radians().cos();
    let down_a: Vec<usize> = (0..ga.tris.len())
        .filter(|&k| ga.areas[k] > 0.0 && ga.normals[k].dot(frame.up) < -cs)
        .collect();
    let up_b: Vec<usize> = (0..gb.tris.len())
        .filter(|&k| gb.areas[k] > 0.0 && gb.normals[k].dot(frame.up) > cs)
        .collect();
    if down_a.is_empty() && up_b.is_empty() {
        return None;
    }
    let mut c = Contact {
        other: ib,
        points: Vec::new(),
        normals: Vec::new(),
        area: 0.0,
        normal: V3::ZERO,
    };
    let mut nsum_area = V3::ZERO;
    let mut nsum_pts = V3::ZERO;
    let bbox_b = (gb.lo, gb.hi);
    let bbox_a = (ga.lo, ga.hi);
    // Face–face overlap.
    for &ka in &down_a {
        let ta = &ga.tris[ka];
        let box_a = tri_aabb(ta);
        if !aabb_hit(box_a, bbox_b, band) {
            continue;
        }
        let na = ga.normals[ka];
        for &kb in &up_b {
            let tb = &gb.tris[kb];
            if !aabb_hit(box_a, tri_aabb(tb), band) {
                continue;
            }
            let nb = gb.normals[kb];
            if na.dot(nb) > -co {
                continue;
            }
            let b0 = tb[0];
            if !ta
                .iter()
                .all(|v| (*v - b0).dot(nb) >= -p.pen_window && (*v - b0).dot(nb) <= p.contact_tol)
            {
                continue;
            }
            let u = (tb[1] - b0).normalize();
            let w = nb.cross(u);
            let to2 = |v: V3| P2::new((v - b0).dot(u), (v - b0).dot(w));
            let pa = poly2::ccw([to2(ta[0]), to2(ta[1]), to2(ta[2])]);
            let pb = poly2::ccw([to2(tb[0]), to2(tb[1]), to2(tb[2])]);
            let ov = poly2::clip(&pa, &pb);
            let ar = poly2::area(&ov).abs();
            if ov.len() >= 3 && ar > 1e-14 {
                for q in ov {
                    c.points.push(b0 + u * q.x + w * q.y);
                    c.normals.push(nb);
                }
                c.area += ar;
                nsum_area += nb * ar;
            }
        }
    }
    // Vertices of A on up-facing triangles of B.
    for &v in &ga.verts {
        if !aabb_hit((v, v), bbox_b, band) {
            continue;
        }
        for &kb in &up_b {
            let tb = &gb.tris[kb];
            let nb = gb.normals[kb];
            let d = (v - tb[0]).dot(nb);
            if d < -p.pen_window || d > p.contact_tol || !aabb_hit((v, v), tri_aabb(tb), band) {
                continue;
            }
            if inside_tri(v, tb, nb) {
                c.points.push(v - nb * d);
                c.normals.push(nb);
                nsum_pts += nb;
            }
        }
    }
    // Vertices of B under down-facing triangles of A.
    for &v in &gb.verts {
        if !aabb_hit((v, v), bbox_a, band) {
            continue;
        }
        for &ka in &down_a {
            let ta = &ga.tris[ka];
            let na = ga.normals[ka];
            let d = (v - ta[0]).dot(na);
            if d < -p.pen_window || d > p.contact_tol || !aabb_hit((v, v), tri_aabb(ta), band) {
                continue;
            }
            if inside_tri(v, ta, na) {
                c.points.push(v);
                c.normals.push(-na);
                nsum_pts += -na;
            }
        }
    }
    if c.points.is_empty() {
        return None;
    }
    let n = if nsum_area.length() > 0.0 {
        nsum_area
    } else {
        nsum_pts
    };
    c.normal = n.normalize_or_zero();
    Some(c)
}

/// Penetration of `a` into `b`, if deeper than zero.
pub fn penetration_between(
    ga: &BodyGeo,
    ib: usize,
    gb: &BodyGeo,
    frame: &Frame,
    p: &StaticParams,
) -> Option<Penetration> {
    if !ga.aabb_overlaps(gb, 0.0) {
        return None;
    }
    if let (Some(ca), Some(cb)) = (&ga.convex, &gb.convex) {
        let id = Pose::IDENTITY;
        if let Ok(Some(k)) = contact(&id, ca, &id, cb, 0.0) {
            if k.dist < 0.0 {
                return Some(Penetration {
                    other: ib,
                    depth: -k.dist,
                    push: -k.normal1,
                    how: Provenance::Exact,
                });
            }
        }
        return None;
    }
    let mut best = (0.0f64, V3::ZERO);
    let id = Pose::IDENTITY;
    let in_box = |v: V3, g: &BodyGeo| aabb_hit((v, v), (g.lo, g.hi), 0.0);
    if let (true, Some(mb)) = (gb.closed, &gb.mesh) {
        for &v in ga.verts.iter().filter(|v| in_box(**v, gb)) {
            let pr = mb.project_point(&id, v, false);
            if pr.is_inside {
                let d = (pr.point - v).length();
                if d > best.0 {
                    best = (d, (pr.point - v) / d.max(1e-300));
                }
            }
        }
    } else {
        // Open support surface: vertices of A below an up-facing triangle of B.
        let cs = p.max_support_slope_deg.to_radians().cos();
        for &v in ga.verts.iter().filter(|v| in_box(**v, gb)) {
            for (k, tb) in gb.tris.iter().enumerate() {
                let nb = gb.normals[k];
                if gb.areas[k] <= 0.0 || nb.dot(frame.up) <= cs {
                    continue;
                }
                let d = (v - tb[0]).dot(nb);
                if d < 0.0 && -d <= p.pen_window && inside_tri(v, tb, nb) && -d > best.0 {
                    best = (-d, nb);
                }
            }
        }
    }
    if let (true, Some(ma)) = (ga.closed, &ga.mesh) {
        for &v in gb.verts.iter().filter(|v| in_box(**v, ga)) {
            let pr = ma.project_point(&id, v, false);
            if pr.is_inside {
                let d = (pr.point - v).length();
                if d > best.0 {
                    best = (d, (v - pr.point) / d.max(1e-300));
                }
            }
        }
    }
    (best.0 > 0.0).then(|| Penetration {
        other: ib,
        depth: best.0,
        push: best.1,
        how: Provenance::Estimated {
            reason: "VERTEX_DEPTH".into(),
        },
    })
}

/// Vertical gap from `a` down to the first surface below: `(gap, body below)`.
pub fn gap_below(ia: usize, geo: &WorldGeo) -> Option<(f64, Option<usize>)> {
    let ga = &geo.bodies[ia];
    let down = -geo.frame.up;
    let mut best: Option<(f64, Option<usize>)> = None;
    let mut consider = |t: f64, b: Option<usize>| {
        if best.is_none_or(|x| t < x.0) {
            best = Some((t, b));
        }
    };
    let mut origins: Vec<V3> = ga.verts.clone();
    for (k, t) in ga.tris.iter().enumerate() {
        if ga.normals[k].dot(geo.frame.up) < 0.0 {
            origins.push((t[0] + t[1] + t[2]) / 3.0);
        }
    }
    for o in origins {
        if let Some((j, t, _, _)) = geo.raycast(o, down, 1e4, |j| j == ia) {
            consider(t, Some(j));
        }
    }
    // Up from other bodies' vertices under A's footprint.
    if let Some(ma) = &ga.mesh {
        use rapier3d_f64::parry::query::{Ray, RayCast};
        let fr = &geo.frame;
        let (alo, ahi) = (fr.to2(ga.lo), fr.to2(ga.hi));
        let (flo, fhi) = (alo.min(ahi), alo.max(ahi));
        for (j, g) in geo.bodies.iter().enumerate() {
            if j == ia {
                continue;
            }
            for &v in &g.verts {
                let q = fr.to2(v);
                if q.x < flo.x || q.y < flo.y || q.x > fhi.x || q.y > fhi.y {
                    continue;
                }
                if let Some(t) = ma.cast_ray(&Pose::IDENTITY, &Ray::new(v, fr.up), 1e4, false) {
                    consider(t, Some(j));
                }
            }
        }
    }
    best
}

struct Raw {
    contacts: Vec<Contact>,
    penetrations: Vec<Penetration>,
}

fn raw_for(world: &World, geo: &WorldGeo, i: usize, p: &StaticParams) -> Raw {
    let mut contacts = Vec::new();
    let mut penetrations = Vec::new();
    for j in 0..world.bodies.len() {
        if j == i {
            continue;
        }
        if let Some(c) = contacts_between(&geo.bodies[i], j, &geo.bodies[j], &geo.frame, p) {
            contacts.push(c);
        }
        if let Some(pe) = penetration_between(&geo.bodies[i], j, &geo.bodies[j], &geo.frame, p) {
            if pe.depth > p.pen_tol {
                penetrations.push(pe);
            }
        }
    }
    Raw {
        contacts,
        penetrations,
    }
}

fn mass_how(world: &World, i: usize) -> Option<String> {
    match &world.bodies[i].mass.how {
        Provenance::Exact => None,
        _ => Some(format!("MASS_ESTIMATED {}", world.bodies[i].name)),
    }
}

/// Analyses every dynamic body.
pub fn analyze(world: &World, p: &StaticParams) -> StaticAnalysis {
    let geo = WorldGeo::new(world);
    analyze_geo(world, &geo, p, None)
}

/// Analyses dynamic bodies of `world` against precomputed geometry. With `only`, the given
/// body alone is analysed and carries only its own weight.
pub fn analyze_geo(
    world: &World,
    geo: &WorldGeo,
    p: &StaticParams,
    only: Option<usize>,
) -> StaticAnalysis {
    let n = world.bodies.len();
    let subjects: Vec<usize> = match only {
        Some(i) => vec![i],
        None => (0..n)
            .filter(|&i| world.bodies[i].kind == BodyKind::Dynamic)
            .collect(),
    };
    let mut raws: HashMap<usize, Raw> = HashMap::new();
    for &i in &subjects {
        raws.insert(i, raw_for(world, geo, i, p));
    }
    // carriers[x] = [(upper, share)]
    let mut carried: HashMap<usize, Vec<(usize, f64)>> = HashMap::new();
    let mut shared = false;
    if only.is_none() {
        for (&u, r) in &raws {
            let total_area: f64 = r.contacts.iter().map(|c| c.area).sum();
            let total_pts: usize = r.contacts.iter().map(|c| c.points.len()).sum();
            for c in &r.contacts {
                let share = if r.contacts.len() == 1 {
                    1.0
                } else if total_area > 0.0 {
                    c.area / total_area
                } else {
                    c.points.len() as f64 / total_pts.max(1) as f64
                };
                carried.entry(c.other).or_default().push((u, share));
            }
        }
    }
    // Loads, memoised, cycle-guarded.
    let mut memo: HashMap<usize, (f64, V3, Option<String>)> = HashMap::new();
    fn load(
        x: usize,
        world: &World,
        carried: &HashMap<usize, Vec<(usize, f64)>>,
        memo: &mut HashMap<usize, (f64, V3, Option<String>)>,
        stack: &mut Vec<usize>,
        shared: &mut bool,
    ) -> (f64, V3, Option<String>) {
        if let Some(v) = memo.get(&x) {
            return v.clone();
        }
        let b = &world.bodies[x];
        let m = b.mass.mass;
        let mut tot_m = m;
        let mut moment = b.rest.transform_point(b.mass.com_local) * m;
        let mut why = mass_how(world, x);
        stack.push(x);
        if let Some(ups) = carried.get(&x) {
            for &(u, share) in ups {
                if stack.contains(&u) || world.bodies[u].kind != BodyKind::Dynamic {
                    continue;
                }
                let (um, uc, uw) = load(u, world, carried, memo, stack, shared);
                if share < 1.0 {
                    *shared = true;
                    if why.is_none() {
                        why = Some("LOAD_SHARED_BY_AREA".into());
                    }
                }
                if why.is_none() {
                    why = uw;
                }
                tot_m += um * share;
                moment += uc * (um * share);
            }
        }
        stack.pop();
        let com = if tot_m > 0.0 {
            moment / tot_m
        } else {
            b.rest.transform_point(b.mass.com_local)
        };
        let v = (tot_m, com, why);
        memo.insert(x, v.clone());
        v
    }

    let frame = geo.frame;
    let mut out = Vec::new();
    for &i in &subjects {
        let Some(r) = raws.remove(&i) else { continue };
        let a = &world.bodies[i];
        let (lm, lc, why) = load(i, world, &carried, &mut memo, &mut Vec::new(), &mut shared);
        let mut how = match why {
            None => Provenance::Exact,
            Some(reason) => Provenance::Estimated { reason },
        };
        let supporters: Vec<usize> = r.contacts.iter().map(|c| c.other).collect();
        let mut bs = BodyStatic {
            body: i,
            supporters: supporters.clone(),
            contacts: Vec::new(),
            polygon: Vec::new(),
            load_mass: lm,
            load_com: lc,
            margin: None,
            toward_support: None,
            tip_angle: None,
            slope: 0.0,
            planar_support: true,
            mu: None,
            gap: None,
            penetrations: r.penetrations,
            how: Provenance::Exact,
        };
        if r.contacts.is_empty() {
            bs.gap = gap_below(i, geo);
            if bs.gap.is_some() {
                how = Provenance::Estimated {
                    reason: "VERTEX_RAYS".into(),
                };
            }
            bs.how = how;
            out.push(bs);
            continue;
        }
        // Support polygon.
        let pts3: Vec<V3> = r
            .contacts
            .iter()
            .flat_map(|c| c.points.iter().copied())
            .collect();
        let pts2: Vec<P2> = pts3.iter().map(|q| frame.to2(*q)).collect();
        let hull = poly2::convex_hull(&pts2);
        let hull3: Vec<V3> = hull
            .iter()
            .map(|h| {
                let k = pts2
                    .iter()
                    .enumerate()
                    .min_by(|x, y| (*x.1 - *h).length().total_cmp(&(*y.1 - *h).length()))
                    .map_or(0, |(k, _)| k);
                pts3[k]
            })
            .collect();
        let c2 = frame.to2(lc);
        let (margin, near) = poly2::signed_distance(c2, &hull);
        bs.margin = Some(margin);
        let dir2 = near - c2;
        if dir2.length() > 0.0 {
            let d = frame.e1 * dir2.x + frame.e2 * dir2.y;
            bs.toward_support = Some(if margin >= 0.0 { -d } else { d }.normalize_or_zero());
        }
        // Tipping angle about each edge.
        let hc = frame.height(lc);
        let nh = hull3.len();
        if nh >= 2 {
            let edges = if nh == 2 { 1 } else { nh };
            let mut best = f64::MAX;
            for e in 0..edges {
                let (pa, pb) = (hull[e], hull[(e + 1) % nh]);
                let (ha, hb) = (frame.height(hull3[e]), frame.height(hull3[(e + 1) % nh]));
                let d = pb - pa;
                let len = d.length();
                if len <= 0.0 {
                    continue;
                }
                let delta = (d.x * (c2.y - pa.y) - d.y * (c2.x - pa.x)) / len;
                let delta = if nh == 2 { -delta.abs() } else { delta };
                let h = hc - 0.5 * (ha + hb);
                best = best.min(delta.atan2(h));
            }
            if best < f64::MAX {
                bs.tip_angle = Some(best);
            }
        }
        // Slope and friction.
        let (nsum, wsum) = r.contacts.iter().fold((V3::ZERO, 0.0), |acc, c| {
            let w = c.area.max(1e-12 * c.points.len() as f64);
            (acc.0 + c.normal * w, acc.1 + w)
        });
        let nbar = if wsum > 0.0 {
            nsum.normalize_or_zero()
        } else {
            frame.up
        };
        bs.slope = nbar.dot(frame.up).clamp(-1.0, 1.0).acos();
        let par = 2f64.to_radians().cos();
        bs.planar_support = r
            .contacts
            .iter()
            .all(|c| c.normals.iter().all(|n| n.dot(nbar) >= par));
        bs.mu = r
            .contacts
            .iter()
            .map(|c| pair_friction(&a.material, &world.bodies[c.other].material))
            .reduce(f64::min);
        bs.polygon = hull3;
        bs.contacts = r.contacts;
        bs.how = how;
        out.push(bs);
    }
    out.sort_by_key(|b| b.body);
    StaticAnalysis { frame, bodies: out }
}

fn cm(x: f64) -> f64 {
    x * 100.0
}

fn names(world: &World, ids: &[usize]) -> String {
    ids.iter()
        .map(|&j| world.bodies[j].name.as_str())
        .collect::<Vec<_>>()
        .join(", ")
}

/// Findings for one analysed body (empty when it is at rest with a comfortable margin).
pub fn findings_for(
    world: &World,
    s: &BodyStatic,
    frame: &Frame,
    p: &StaticParams,
) -> Vec<Finding> {
    let a = &world.bodies[s.body];
    let mut out = Vec::new();
    let f = |code: &str,
             sev: Severity,
             value: f64,
             limit: f64,
             unit: &'static str,
             msg: String,
             fix: Option<String>,
             how: &Provenance| Finding {
        code: code.into(),
        severity: sev,
        subject: a.name.clone(),
        frames: None,
        value,
        limit,
        unit,
        message: msg,
        fix,
        how: how.clone(),
    };
    for pe in &s.penetrations {
        let other = &world.bodies[pe.other].name;
        out.push(f(
            "PENETRATES",
            Severity::Fail,
            cm(pe.depth),
            cm(p.pen_tol),
            "cm",
            format!("{} penetrates {other} by {:.1} cm", a.name, cm(pe.depth)),
            Some(format!(
                "move {:.1} cm toward {}",
                cm(pe.depth),
                dir_text(pe.push)
            )),
            &pe.how,
        ));
    }
    let Some(margin) = s.margin else {
        match s.gap {
            Some((g, below)) => {
                let what = below.map_or("the ground".to_string(), |j| world.bodies[j].name.clone());
                out.push(f(
                    "FLOATING",
                    Severity::Fail,
                    cm(g),
                    cm(p.contact_tol),
                    "cm",
                    format!("{} floats {:.1} cm above {what}", a.name, cm(g)),
                    Some(format!(
                        "move {:.1} cm toward {}",
                        cm(g),
                        dir_text(-frame.up)
                    )),
                    &s.how,
                ));
            }
            None => out.push(f(
                "UNSUPPORTED",
                Severity::Fail,
                0.0,
                0.0,
                "cm",
                format!("{} has nothing below it along gravity", a.name),
                Some("place it on a support or make it static".into()),
                &s.how,
            )),
        }
        return out;
    };
    let sup = names(world, &s.supporters);
    let toward = s.toward_support.map(dir_text).unwrap_or_default();
    let degenerate = s.polygon.len() < 3;
    let tip = s.tip_angle.unwrap_or(f64::MAX);
    if degenerate && margin >= -p.contact_tol {
        out.push(f(
            "NEUTRAL",
            Severity::Warn,
            cm(margin),
            0.0,
            "cm",
            format!(
                "{} balances on a {} of {sup}; any push moves it",
                a.name,
                if s.polygon.len() == 2 {
                    "line"
                } else {
                    "point"
                }
            ),
            Some(format!(
                "seat it on a face or widen the support to ≥{:.1} cm around its centre of mass",
                cm(p.fragile_margin)
            )),
            &s.how,
        ));
    } else if margin < 0.0 {
        out.push(f(
            "TOPPLES",
            Severity::Fail,
            cm(margin),
            0.0,
            "cm",
            format!(
                "{} COM is {:.1} cm outside its support on {sup}",
                a.name,
                cm(-margin)
            ),
            Some(format!("move ≥{:.1} cm toward {toward}", cm(-margin))),
            &s.how,
        ));
    } else if margin < p.fragile_margin {
        out.push(f(
            "FRAGILE",
            Severity::Warn,
            cm(margin),
            cm(p.fragile_margin),
            "cm",
            format!(
                "{} margin {:.1} cm on {sup}, tips at {:.1}°",
                a.name,
                cm(margin),
                s.tip_angle.unwrap_or(0.0).to_degrees()
            ),
            Some(format!(
                "move {:.1} cm toward {toward}",
                cm(p.fragile_margin - margin)
            )),
            &s.how,
        ));
    } else if tip < p.fragile_tip_deg.to_radians() {
        out.push(f(
            "FRAGILE",
            Severity::Warn,
            tip.to_degrees(),
            p.fragile_tip_deg,
            "deg",
            format!(
                "{} tips at {:.1}° on {sup} (margin {:.1} cm)",
                a.name,
                tip.to_degrees(),
                cm(margin)
            ),
            Some(format!(
                "lower its centre of mass, widen its base or move it toward {toward}"
            )),
            &s.how,
        ));
    }
    if s.slope > p.level_deg.to_radians() {
        let t = s.slope.tan();
        if !s.planar_support {
            out.push(f(
                "STATIC_UNDETERMINED",
                Severity::Warn,
                s.slope.to_degrees(),
                p.level_deg,
                "deg",
                format!(
                    "{} rests on non-parallel tilted supports; run settle",
                    a.name
                ),
                None,
                &Provenance::Estimated {
                    reason: "NON_PLANAR_SUPPORT".into(),
                },
            ));
        } else if let Some(mu) = s.mu {
            if t <= mu && mu > 0.0 && t / mu > p.fragile_friction {
                out.push(f(
                    "FRAGILE_FRICTION",
                    Severity::Warn,
                    t / mu,
                    p.fragile_friction,
                    "ratio",
                    format!(
                        "{} holds on a {:.1}° slope using {:.0}% of pair μ {:.2} on {sup}",
                        a.name,
                        s.slope.to_degrees(),
                        100.0 * t / mu,
                        mu
                    ),
                    Some(format!(
                        "raise friction to ≥{:.2} or reduce slope below {:.1}°",
                        t / p.fragile_friction,
                        (mu * p.fragile_friction).atan().to_degrees()
                    )),
                    &s.how,
                ));
            }
            if t > mu {
                out.push(f(
                    "SLIDES",
                    Severity::Fail,
                    t,
                    mu,
                    "ratio",
                    format!(
                        "{} slides: slope {:.1}° needs μ ≥ {:.2}, pair μ {:.2} on {sup}",
                        a.name,
                        s.slope.to_degrees(),
                        t,
                        mu
                    ),
                    Some(format!(
                        "raise friction to ≥{:.2} or reduce slope below {:.1}°",
                        t,
                        mu.atan().to_degrees()
                    )),
                    &s.how,
                ));
            }
        }
    }
    out
}

/// All static findings for a world at rest, default thresholds. Silent when clean.
///
/// A silent [`Report`] carries no provenance; use [`stable_static_answer`] when the answer
/// needs one (it always has one, stable or not).
pub fn stable_static(world: &World) -> Report {
    stable_static_with(world, &StaticParams::default())
}

pub fn stable_static_with(world: &World, p: &StaticParams) -> Report {
    let a = analyze(world, p);
    report_from(world, &a, p)
}

/// [`stable_static`] with the provenance of the whole answer, also when it is silent
/// ("stable"): `Exact` when every analysed body's support analysis and every finding is
/// exact, otherwise `Estimated` with the sorted, de-duplicated reasons (e.g.
/// `LOAD_SHARED_BY_AREA,MASS_ESTIMATED mug`).
pub fn stable_static_answer(world: &World) -> Answer<Report> {
    stable_static_answer_with(world, &StaticParams::default())
}

pub fn stable_static_answer_with(world: &World, p: &StaticParams) -> Answer<Report> {
    let a = analyze(world, p);
    let value = report_from(world, &a, p);
    let how = combine_provenance(
        a.bodies
            .iter()
            .map(|b| &b.how)
            .chain(value.findings.iter().map(|f| &f.how)),
    );
    Answer { value, how }
}

/// Provenance of an answer built from several parts: `Simulated` if any part is simulated
/// (first one wins), else `Estimated` with every distinct reason (sorted, comma-joined) if
/// any part is estimated, else `Exact`.
pub fn combine_provenance<'a>(parts: impl IntoIterator<Item = &'a Provenance>) -> Provenance {
    let mut reasons: Vec<&str> = Vec::new();
    let mut sim = None;
    for p in parts {
        match p {
            Provenance::Exact => {}
            Provenance::Simulated { .. } => {
                if sim.is_none() {
                    sim = Some(p.clone());
                }
            }
            Provenance::Estimated { reason } => {
                for r in reason.split(',') {
                    if !reasons.contains(&r) {
                        reasons.push(r);
                    }
                }
            }
        }
    }
    if let Some(s) = sim {
        return s;
    }
    if reasons.is_empty() {
        return Provenance::Exact;
    }
    reasons.sort_unstable();
    Provenance::Estimated {
        reason: reasons.join(","),
    }
}

fn report_from(world: &World, a: &StaticAnalysis, p: &StaticParams) -> Report {
    let mut findings = Vec::new();
    for s in &a.bodies {
        // A penetration between two dynamic bodies is reported once, on the lower index.
        let mut s = s.clone();
        s.penetrations.retain(|pe| {
            !(world.bodies[pe.other].kind == BodyKind::Dynamic
                && pe.other < s.body
                && a.body(pe.other).is_some())
        });
        findings.extend(findings_for(world, &s, &a.frame, p));
    }
    Report { findings }
}

/// `(upper, lower)` name pairs: who rests on whom.
pub fn support_graph(world: &World) -> Vec<(String, String)> {
    let a = analyze(world, &StaticParams::default());
    a.bodies
        .iter()
        .flat_map(|s| {
            s.supporters
                .iter()
                .map(|&j| {
                    (
                        world.bodies[s.body].name.clone(),
                        world.bodies[j].name.clone(),
                    )
                })
                .collect::<Vec<_>>()
        })
        .collect()
}
