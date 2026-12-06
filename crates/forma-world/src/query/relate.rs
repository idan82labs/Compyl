//! Relation queries: touching, supported by (load path with the share of weight on each
//! support), on top of, inside / contents, between, in the way of (a swept door leaf, a
//! walkway corridor of stated width), reachable by an actor of stated reach from a stated
//! standing region, and the structural `what uses` / `what depends on`.

use std::collections::{BTreeMap, HashSet};

use rapier3d_f64::parry::query as pq;
use rapier3d_f64::parry::shape::{ConvexPolyhedron, Cuboid};

use super::fmt::Prov;
use super::measure::{frame, Geo};
use super::shape::{near_box, sep, things_of, world_bounds, Solid};
use crate::graph::derive::is_thing;
use crate::graph::store::{stem, Graph, Kind, NodeId};
use crate::math::{Pose, Quat, V3};
use crate::types::BodyKind;

/// Things within `tol` of `id` (exact separation), nearest first.
pub fn touching(x: &mut Geo, id: NodeId, tol: f64) -> Vec<(NodeId, f64)> {
    // A group touches what any of its things touches, other than its own things.
    let members: Vec<NodeId> = if is_thing(x.g, id) {
        vec![id]
    } else {
        things_of(x.g, id)
    };
    let own: HashSet<NodeId> = members.iter().copied().collect();
    let mut best: BTreeMap<NodeId, f64> = BTreeMap::new();
    for m in members {
        let Some(s) = x.solid(m) else {
            continue;
        };
        let (lo, hi) = s.aabb();
        for o in near_box(x.d, lo, hi, tol) {
            if own.contains(&o) {
                continue;
            }
            if let Some(so) = x.solid(o) {
                let d = sep(&s, &so).dist;
                if d <= tol {
                    let e = best.entry(o).or_insert(d);
                    *e = e.min(d);
                }
            }
        }
    }
    let mut v: Vec<(NodeId, f64)> = best.into_iter().collect();
    v.sort_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
    v
}

/// A horizontal contact patch in the up frame: rectangle `lo..hi` (x, y) at height `z`.
#[derive(Clone, Copy, Debug)]
pub struct Patch {
    pub on: NodeId,
    pub lo: [f64; 2],
    pub hi: [f64; 2],
}

impl Patch {
    fn area(&self) -> f64 {
        (self.hi[0] - self.lo[0]).max(0.0) * (self.hi[1] - self.lo[1]).max(0.0)
    }
    fn centre(&self) -> [f64; 2] {
        [
            0.5 * (self.lo[0] + self.hi[0]),
            0.5 * (self.lo[1] + self.hi[1]),
        ]
    }
}

/// The supporters of a thing that it actually touches: the memo layer's support set is found
/// from world bounds, which for a turned table reach past its top (a thing beside a corner
/// would rest on air); each is kept only within the contact tolerance by exact separation.
pub fn true_supports(x: &mut Geo, id: NodeId) -> Vec<NodeId> {
    let sup = x.d.local(x.g, id).supports.clone();
    let tol = x.d.rules.contact_tol + x.d.rules.pen_tol + 1e-6;
    let Some(a) = x.solid(id) else {
        return sup;
    };
    // A loose thing (dynamic, not declared attached) is held only by what is under it: lowered
    // 5 mm it must overlap the supporter by more than 1 mm (side contact holds nothing up).
    let loose = x.g.node(id).params.role == Some(crate::types::BodyKind::Dynamic)
        && !super::sets::attached(x.g, id);
    let mut low = a.clone();
    low.pose.translation -= x.d.rules.from_up(V3::Z) * 0.005;
    sup.into_iter()
        .filter(|&s| {
            x.solid(s)
                .is_none_or(|b| sep(&a, &b).dist <= tol && (!loose || sep(&low, &b).dist < -0.001))
        })
        .collect()
}

/// Contact patches of a thing on its supporters (from the memo layer's support set, kept where
/// they touch; the patch is the overlap of footprints, exact for axis-aligned boxes).
pub fn patches(x: &mut Geo, id: NodeId) -> Vec<Patch> {
    let sup = true_supports(x, id);
    let Some((lo, hi)) = x.d.bounds(id) else {
        return Vec::new();
    };
    let mut v = Vec::new();
    for s in sup {
        let Some((slo, shi)) = x.d.bounds(s) else {
            continue;
        };
        let p = Patch {
            on: s,
            lo: [lo.x.max(slo.x), lo.y.max(slo.y)],
            hi: [hi.x.min(shi.x), hi.y.min(shi.y)],
        };
        // Side attachments (a shelf on a wall) have a line or no footprint overlap: give
        // them a thin patch along the shared edge so they still carry load.
        let p = if p.area() <= 1e-12 {
            Patch {
                on: s,
                lo: [p.lo[0].min(p.hi[0]), p.lo[1].min(p.hi[1])],
                hi: [p.lo[0].max(p.hi[0]) + 1e-4, p.lo[1].max(p.hi[1]) + 1e-4],
            }
        } else {
            p
        };
        v.push(p);
    }
    v
}

/// Shares of a vertical load at `q` (up-frame x, y) over contact patches, by an elastic
/// foundation (pressure linear over the patches, equilibrium of force and two moments).
/// Patches that would pull are dropped and the rest re-solved. Returns `(shares, inside)`;
/// `inside` is false when the load point leaves the region the patches can carry (tips).
/// Exact only for one support: with two or more supports of finite area the split depends on
/// the stiffness model (here a uniform elastic foundation), so it is an estimate.
pub fn shares(p: &[Patch], q: [f64; 2]) -> (Vec<f64>, bool) {
    let mut active: Vec<usize> = (0..p.len()).collect();
    for _ in 0..p.len() + 1 {
        if active.is_empty() {
            return (vec![0.0; p.len()], false);
        }
        // Area moments about q.
        let (mut a, mut sx, mut sy, mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        for &k in &active {
            let r = p[k];
            let (x0, x1) = (r.lo[0] - q[0], r.hi[0] - q[0]);
            let (y0, y1) = (r.lo[1] - q[1], r.hi[1] - q[1]);
            let (w, h) = (x1 - x0, y1 - y0);
            let ar = w * h;
            a += ar;
            sx += ar * 0.5 * (x0 + x1);
            sy += ar * 0.5 * (y0 + y1);
            sxx += h * (x1.powi(3) - x0.powi(3)) / 3.0;
            syy += w * (y1.powi(3) - y0.powi(3)) / 3.0;
            sxy += 0.25 * (x1 * x1 - x0 * x0) * (y1 * y1 - y0 * y0);
        }
        let m = [[a, sx, sy], [sx, sxx, sxy], [sy, sxy, syy]];
        let Some(c) = solve3_ridge(m, [1.0, 0.0, 0.0]) else {
            return (vec![0.0; p.len()], false);
        };
        let mut f = vec![0.0; p.len()];
        let mut neg = Vec::new();
        for &k in &active {
            let r = p[k];
            let (x0, x1) = (r.lo[0] - q[0], r.hi[0] - q[0]);
            let (y0, y1) = (r.lo[1] - q[1], r.hi[1] - q[1]);
            let ar = (x1 - x0) * (y1 - y0);
            f[k] = c[0] * ar + c[1] * ar * 0.5 * (x0 + x1) + c[2] * ar * 0.5 * (y0 + y1);
            if f[k] < -1e-9 {
                neg.push(k);
            }
        }
        if neg.is_empty() {
            // Pressure may still be negative inside a patch without a net pull; accept.
            let inside = inside_hull(p, &active, q);
            return (f, inside);
        }
        active.retain(|k| !neg.contains(k));
    }
    (vec![0.0; p.len()], false)
}

/// Whether q lies in the convex hull of the patches' corners (with a hair of tolerance).
fn inside_hull(p: &[Patch], active: &[usize], q: [f64; 2]) -> bool {
    hull_margin(p, active, q) >= -1e-9
}

/// Signed distance of q to the boundary of the convex hull of the patches (positive inside).
pub fn hull_margin(p: &[Patch], active: &[usize], q: [f64; 2]) -> f64 {
    use crate::oracle::poly2;
    let pts: Vec<poly2::P2> = active
        .iter()
        .flat_map(|&k| {
            let r = p[k];
            [
                poly2::P2::new(r.lo[0], r.lo[1]),
                poly2::P2::new(r.hi[0], r.lo[1]),
                poly2::P2::new(r.hi[0], r.hi[1]),
                poly2::P2::new(r.lo[0], r.hi[1]),
            ]
        })
        .collect();
    let hull = poly2::convex_hull(&pts);
    poly2::signed_distance(poly2::P2::new(q[0], q[1]), &hull).0
}

fn solve3_ridge(m: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let tr = m[0][0] + m[1][1] + m[2][2];
    let mut mm = m;
    for (i, row) in mm.iter_mut().enumerate() {
        row[i] += tr.abs() * 1e-12 + 1e-30;
    }
    let det = |m: &[[f64; 3]; 3]| {
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    };
    let d = det(&mm);
    if d.abs() < 1e-300 {
        return None;
    }
    let mut out = [0.0; 3];
    for (k, o) in out.iter_mut().enumerate() {
        let mut c = mm;
        for i in 0..3 {
            c[i][k] = b[i];
        }
        *o = det(&c) / d;
    }
    Some(out)
}

/// One step of a load path.
#[derive(Clone, Debug)]
pub struct LoadStep {
    pub node: NodeId,
    /// Load arriving at this node from the subject, kg.
    pub kg: f64,
    pub depth: usize,
    /// Rests on the ground.
    pub ground: bool,
}

/// Load path of the subject's weight (plus an optional extra load at its top centre) down
/// to the ground: the kg of it each node carries, level by level.
pub fn load_path(x: &mut Geo, id: NodeId, extra: f64) -> (Vec<LoadStep>, Prov, bool) {
    let mut prov = Prov::Exact;
    let mut steps: Vec<LoadStep> = Vec::new();
    let mass = x.d.local(x.g, id).mass + extra;
    let com_up = {
        let c = x.d.local(x.g, id).com;
        x.d.rules.to_up(c)
    };
    // Load point of the subject: COM (and the extra load at its top centre).
    let q = match x.d.bounds(id) {
        Some((lo, hi)) if extra > 0.0 => {
            let m = x.d.local(x.g, id).mass;
            let top = [(lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5];
            [
                (com_up.x * m + top[0] * extra) / mass.max(1e-12),
                (com_up.y * m + top[1] * extra) / mass.max(1e-12),
            ]
        }
        _ => [com_up.x, com_up.y],
    };
    let mut stable = true;
    let mut frontier: Vec<(NodeId, f64, [f64; 2])> = vec![(id, mass, q)];
    let mut seen: HashSet<NodeId> = HashSet::new();
    for depth in 0..12 {
        let mut next: BTreeMap<NodeId, (f64, f64, f64)> = BTreeMap::new();
        for (n, kg, q) in frontier {
            let ground =
                x.d.bounds(n)
                    .is_some_and(|(lo, _)| lo.z <= x.d.rules.ground + x.d.rules.contact_tol);
            steps.push(LoadStep {
                node: n,
                kg,
                depth,
                ground,
            });
            if ground || !seen.insert(n) {
                continue;
            }
            let ps = patches(x, n);
            if ps.is_empty() {
                stable = false;
                continue;
            }
            if ps.len() > 1 {
                prov = prov.and(Prov::Est("elastic foundation"));
            }
            let (f, inside) = shares(&ps, q);
            if !inside {
                stable = false;
            }
            for (k, p) in ps.iter().enumerate() {
                if f[k] <= 1e-12 {
                    continue;
                }
                let c = p.centre();
                let e = next.entry(p.on).or_insert((0.0, 0.0, 0.0));
                let w = kg * f[k];
                e.0 += w;
                e.1 += w * c[0];
                e.2 += w * c[1];
            }
        }
        if next.is_empty() {
            break;
        }
        frontier = next
            .into_iter()
            .map(|(n, (w, sx, sy))| (n, w, [sx / w.max(1e-300), sy / w.max(1e-300)]))
            .collect();
    }
    (steps, prov, stable)
}

/// Stability margin of a thing under an extra load at its top: signed horizontal distance of
/// the combined load point to the edge of its support region (m; positive = stable).
pub fn stability_margin(x: &mut Geo, id: NodeId, extra: f64) -> Option<f64> {
    let ps = patches(x, id);
    if ps.is_empty() {
        let on_ground =
            x.d.bounds(id)
                .is_some_and(|(lo, _)| lo.z <= x.d.rules.ground + x.d.rules.contact_tol);
        if !on_ground {
            return Some(f64::NEG_INFINITY);
        }
        // On the ground: support region is the footprint.
        let (lo, hi) = x.d.bounds(id)?;
        let ground = Patch {
            on: id,
            lo: [lo.x, lo.y],
            hi: [hi.x, hi.y],
        };
        let q = load_point(x, id, extra)?;
        return Some(hull_margin(&[ground], &[0], q));
    }
    let q = load_point(x, id, extra)?;
    let all: Vec<usize> = (0..ps.len()).collect();
    Some(hull_margin(&ps, &all, q))
}

fn load_point(x: &mut Geo, id: NodeId, extra: f64) -> Option<[f64; 2]> {
    let (lo, hi) = x.d.bounds(id)?;
    let l = x.d.local(x.g, id).clone();
    let c = x.d.rules.to_up(l.com);
    let m = l.mass;
    let t = [(lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5];
    let w = (m + extra).max(1e-12);
    Some([(c.x * m + t[0] * extra) / w, (c.y * m + t[1] * extra) / w])
}

/// Things resting on `id` (their support set contains it, and they touch it); on a group,
/// things resting on any of its things, other than its own.
pub fn on_top(x: &mut Geo, id: NodeId) -> Vec<NodeId> {
    let members: Vec<NodeId> = if is_thing(x.g, id) {
        vec![id]
    } else {
        things_of(x.g, id)
    };
    let own: HashSet<NodeId> = members.iter().copied().collect();
    let tol = x.d.rules.contact_tol + x.d.rules.pen_tol;
    let mut v: Vec<NodeId> = Vec::new();
    for m in members {
        let Some((lo, hi)) = world_bounds(x.d, m) else {
            continue;
        };
        let near: Vec<NodeId> = near_box(x.d, lo, hi, tol)
            .into_iter()
            .filter(|&o| !own.contains(&o) && x.d.local(x.g, o).supports.contains(&m))
            .collect();
        for o in near {
            if true_supports(x, o).contains(&m) {
                v.push(o);
            }
        }
    }
    v.sort();
    v.dedup();
    v
}

/// Whether `inner` lies inside `outer`: the fraction of its corner/vertex points that are in
/// the closed solid `outer` or enclosed by it (a cavity: rays along ±x, ±y, ±z all hit it).
pub fn inside_frac(inner: &Solid, outer: &Solid) -> Option<f64> {
    if !outer.closed() {
        return None;
    }
    let pts = inner.points();
    if pts.is_empty() {
        return None;
    }
    let (lo, hi) = outer.aabb();
    let reach = (hi - lo).length() * 2.0 + 1.0;
    let dirs = [V3::X, -V3::X, V3::Y, -V3::Y, V3::Z, -V3::Z];
    // A point on the outer surface is contact, not containment (a cup resting on a block):
    // a point counts only if it is also inside 10 µm toward the inner thing's centre.
    let c = pts.iter().fold(V3::ZERO, |a, p| a + *p) / pts.len() as f64;
    let held = |p: V3| {
        outer.contains(p)
            || (!outer.is_box() && dirs.iter().all(|d| outer.ray(p, *d, reach).is_some()))
    };
    let k = pts
        .iter()
        .filter(|p| {
            let d = c - **p;
            let l = d.length();
            held(**p) && (l <= 2e-5 || held(**p + d * (1e-5 / l)))
        })
        .count();
    Some(k as f64 / pts.len() as f64)
}

/// The containers (rooms, groups with walls) whose static extent holds a thing, innermost
/// first, and the things whose solids contain it.
pub fn containers_of(x: &mut Geo, id: NodeId) -> (Vec<NodeId>, Vec<(NodeId, f64)>) {
    let mut rooms = Vec::new();
    if let Some((lo, hi)) = x.d.bounds(id) {
        for a in x.g.ancestors(id) {
            if let Some((elo, ehi)) = x.d.group_memo(x.g, a).extent {
                if lo.x >= elo.x - 1e-6
                    && lo.y >= elo.y - 1e-6
                    && hi.x <= ehi.x + 1e-6
                    && hi.y <= ehi.y + 1e-6
                {
                    rooms.push(a);
                }
            }
        }
    }
    let mut holders = Vec::new();
    if let Some(s) = x.solid(id) {
        let (lo, hi) = s.aabb();
        for o in near_box(x.d, lo, hi, 0.0) {
            if o == id {
                continue;
            }
            let Some(so) = x.solid(o) else { continue };
            if let Some(f) = inside_frac(&s, &so) {
                if f > 0.0 {
                    holders.push((o, f));
                }
            }
        }
    }
    holders.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
    (rooms, holders)
}

/// Things fully inside a closed thing.
pub fn contents(x: &mut Geo, id: NodeId) -> Vec<NodeId> {
    let Some(s) = x.solid(id) else {
        return Vec::new();
    };
    let (lo, hi) = s.aabb();
    let mut v = Vec::new();
    for o in near_box(x.d, lo, hi, 0.0) {
        if o == id {
            continue;
        }
        if let Some(so) = x.solid(o) {
            if inside_frac(&so, &s) == Some(1.0) {
                v.push(o);
            }
        }
    }
    v.sort();
    v
}

/// Things that intersect the convex hull of `a` and `b` by more than `tol` (excluding a, b
/// and anything touching either at rest, like the floor both stand on, when `skip_support`).
pub fn between(x: &mut Geo, a: &[NodeId], b: &[NodeId], tol: f64) -> Vec<(NodeId, f64)> {
    let mut pts = Vec::new();
    for &i in a.iter().chain(b) {
        if let Some(s) = x.solid(i) {
            pts.extend(s.points());
        }
    }
    let Some(hull) = ConvexPolyhedron::from_convex_hull(&pts) else {
        return Vec::new();
    };
    let (mut lo, mut hi) = (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY));
    for p in &pts {
        lo = lo.min(*p);
        hi = hi.max(*p);
    }
    let ends: HashSet<NodeId> = a.iter().chain(b).copied().collect();
    let mut v = Vec::new();
    for o in near_box(x.d, lo, hi, 0.0) {
        if ends.contains(&o) {
            continue;
        }
        let Some(so) = x.solid(o) else { continue };
        let depth = if so.is_box() {
            sat_hull(&hull, &so)
        } else {
            // A mesh: penetration from per-triangle contacts (an estimate).
            let shape = so.shape();
            match pq::contact(&Pose::IDENTITY, &hull, &so.pose, &*shape, 0.0) {
                Ok(Some(c)) => -c.dist,
                _ => 0.0,
            }
        };
        if depth > tol {
            v.push((o, depth));
        }
    }
    v.sort_by(|p, q| q.1.total_cmp(&p.1).then(p.0.cmp(&q.0)));
    v
}

/// Overlap depth of a convex hull and a box by the separating-axis test (hull face normals,
/// box axes, hull edges × box axes): exact for convex polytopes.
fn sat_hull(h: &ConvexPolyhedron, b: &Solid) -> f64 {
    let pb = b.points();
    let ax = [
        b.pose.rotation * V3::X,
        b.pose.rotation * V3::Y,
        b.pose.rotation * V3::Z,
    ];
    let mut axes: Vec<V3> = h.faces().iter().map(|f| f.normal).collect();
    axes.extend(ax);
    for e in h.edges() {
        for a in &ax {
            let c = e.dir.cross(*a);
            if c.length() > 1e-9 {
                axes.push(c.normalize());
            }
        }
    }
    let proj = |p: &[V3], n: V3| {
        p.iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), q| {
                let d = q.dot(n);
                (lo.min(d), hi.max(d))
            })
    };
    let mut best = f64::INFINITY;
    for n in axes {
        let (alo, ahi) = proj(h.points(), n);
        let (blo, bhi) = proj(&pb, n);
        best = best.min((ahi - blo).min(bhi - alo));
    }
    best
}

/// An obstruction of a swept region or corridor.
#[derive(Clone, Copy, Debug)]
pub struct Block {
    pub id: NodeId,
    /// How deep it reaches into the region (m).
    pub depth: f64,
    /// A displacement that clears it (m, world).
    pub out: V3,
}

/// One swing of a door leaf.
#[derive(Clone, Debug)]
pub struct Swing {
    /// Hinge at the leaf's `-` or `+` end of its long horizontal axis.
    pub hinge_plus: bool,
    /// Opens towards the `+` or `-` side of its thin axis.
    pub side_plus: bool,
    pub blocks: Vec<Block>,
}

/// Door leaf swing check: the leaf (the door thing's box) rotated about its vertical hinge
/// edge from 0 to `open` towards each side, sampled every `step`; things it would hit
/// (not counting those touching the closed leaf: frame, walls, floor). The chord error of
/// the sampling is `w (1 − cos(step/2))` for leaf width `w`.
pub fn door_swing(x: &mut Geo, door: NodeId, open: f64, step: f64) -> Option<(Vec<Swing>, f64)> {
    let f = frame(x.g, door)?;
    let up = x.d.rules.from_up(V3::Z);
    // Long horizontal axis and thin axis of the leaf.
    let mut horiz: Vec<(usize, f64)> = (0..3)
        .filter(|&k| f.axes[k].dot(up).abs() < 0.5)
        .map(|k| (k, f.half[k]))
        .collect();
    horiz.sort_by(|a, b| b.1.total_cmp(&a.1));
    if horiz.len() < 2 {
        return None;
    }
    let (kw, kt) = (horiz[0].0, horiz[1].0);
    let w = 2.0 * f.half[kw];
    let leaf = x.solid(door)?;
    let rest: HashSet<NodeId> = touching(x, door, x.d.rules.contact_tol.max(0.01))
        .into_iter()
        .map(|t| t.0)
        .collect();
    let n = ((open / step).ceil() as usize).max(1);
    let mut out = Vec::new();
    for hinge_plus in [false, true] {
        for side_plus in [false, true] {
            let hs = if hinge_plus { 1.0 } else { -1.0 };
            let origin = f.c + f.axes[kw] * (hs * f.half[kw]);
            // Rotation sign that moves the free end towards the chosen side.
            let free = -f.axes[kw] * hs;
            let want = f.axes[kt] * if side_plus { 1.0 } else { -1.0 };
            let sgn = if up.cross(free).dot(want) >= 0.0 {
                1.0
            } else {
                -1.0
            };
            let mut hits: BTreeMap<NodeId, Block> = BTreeMap::new();
            for k in 1..=n {
                let ang = sgn * open * k as f64 / n as f64;
                let r = Pose::from_parts(origin, Quat::from_axis_angle(up, ang))
                    * Pose::from_translation(-origin);
                let mut s = leaf.clone();
                s.pose = r * leaf.pose;
                let (lo, hi) = s.aabb();
                for o in near_box(x.d, lo, hi, 0.0) {
                    if o == door || rest.contains(&o) {
                        continue;
                    }
                    let Some(so) = x.solid(o) else { continue };
                    let sp = sep(&s, &so);
                    if sp.dist < -1e-4 {
                        let e = hits.entry(o).or_insert(Block {
                            id: o,
                            depth: 0.0,
                            out: V3::ZERO,
                        });
                        if -sp.dist > e.depth {
                            e.depth = -sp.dist;
                            e.out = sp.normal * (-sp.dist);
                        }
                    }
                }
            }
            let mut blocks: Vec<Block> = hits.into_values().collect();
            blocks.sort_by(|a, b| b.depth.total_cmp(&a.depth).then(a.id.cmp(&b.id)));
            out.push(Swing {
                hinge_plus,
                side_plus,
                blocks,
            });
        }
    }
    let chord = w * (1.0 - (step / 2.0).cos());
    Some((out, chord))
}

/// Obstructions of a walkway: a box of `width` × `height` along the polyline of `points`,
/// which lie at floor level (the corridor starts 2 cm above the lower end of each leg). Things lying below `z0 + floor_tol`
/// (floors, rugs) and the excluded ids do not obstruct.
pub fn corridor(
    x: &mut Geo,
    points: &[V3],
    width: f64,
    height: f64,
    exclude: &HashSet<NodeId>,
) -> Vec<Block> {
    let up = x.d.rules.from_up(V3::Z);
    let mut hits: BTreeMap<NodeId, Block> = BTreeMap::new();
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let z0 = x.d.rules.to_up(a).z.min(x.d.rules.to_up(b).z);
        let dir = b - a;
        let dir_h = dir - up * dir.dot(up);
        let lenh = dir_h.length();
        if lenh < 1e-9 {
            continue;
        }
        let ax = dir_h / lenh;
        let side = up.cross(ax);
        let mid = (a + b) * 0.5;
        let mid = mid - up * (mid.dot(up)) + up * (z0 + 0.5 * height + 0.02);
        let m = crate::math::M3::from_cols(ax, side, up);
        let pose = Pose::from_parts(mid, Quat::from_mat3(&m));
        let half = V3::new(lenh * 0.5, width * 0.5, 0.5 * height);
        let cub = Cuboid::new(half);
        let region = Solid {
            id: NodeId(u32::MAX),
            pose,
            form: super::shape::Form::Box { half },
        };
        let (lo, hi) = region.aabb();
        for o in near_box(x.d, lo, hi, 0.0) {
            if exclude.contains(&o) {
                continue;
            }
            let Some(so) = x.solid(o) else { continue };
            let shape = so.shape();
            if let Ok(Some(c)) = pq::contact(&pose, &cub, &so.pose, &*shape, 0.0) {
                if c.dist < -1e-4 {
                    // Push out sideways (the cheaper way to clear a walkway).
                    let rel = so.pose.translation - pose.translation;
                    let s = if rel.dot(side) >= 0.0 { 1.0 } else { -1.0 };
                    let (_, shi) = so.aabb();
                    let _ = shi;
                    // Sideways clearance needed: overlap of the thing's extent with the band.
                    let pts = so.points();
                    let inner = pts
                        .iter()
                        .map(|p| (p - pose.translation).dot(side) * s)
                        .fold(f64::INFINITY, f64::min);
                    let need = (half.y - inner).max(0.0);
                    let e = hits.entry(o).or_insert(Block {
                        id: o,
                        depth: 0.0,
                        out: V3::ZERO,
                    });
                    if -c.dist > e.depth {
                        e.depth = -c.dist;
                        e.out = side * (s * (need + 0.005));
                    }
                }
            }
        }
    }
    let mut v: Vec<Block> = hits.into_values().collect();
    v.sort_by(|a, b| b.depth.total_cmp(&a.depth).then(a.id.cmp(&b.id)));
    v
}

/// Reach: distance from an actor's shoulder region (the standing region raised to shoulder
/// height) to the nearest point of the target, compared with arm reach. Returns
/// `(margin = reach − distance, nearest target point, nearest shoulder point)`.
pub fn reach(
    x: &mut Geo,
    target: NodeId,
    stand_lo: V3,
    stand_hi: V3,
    shoulder: f64,
    arm: f64,
) -> Option<(f64, V3, V3)> {
    let s = x.solid(target)?;
    let (ulo, uhi) = (x.d.rules.to_up(stand_lo), x.d.rules.to_up(stand_hi));
    let (ulo, uhi) = (ulo.min(uhi), ulo.max(uhi));
    let c = V3::new(
        0.5 * (ulo.x + uhi.x),
        0.5 * (ulo.y + uhi.y),
        ulo.z.min(uhi.z) + shoulder,
    );
    let half = V3::new(
        0.5 * (uhi.x - ulo.x).max(1e-6),
        0.5 * (uhi.y - ulo.y).max(1e-6),
        1e-6,
    );
    let pose = Pose::from_translation(x.d.rules.from_up(c));
    let rect = Solid {
        id: NodeId(u32::MAX),
        pose,
        form: super::shape::Form::Box {
            half: {
                let h = x.d.rules.from_up(half);
                h.abs()
            },
        },
    };
    let sp = sep(&rect, &s);
    let dist = sp.dist.max(0.0);
    Some((arm - dist, sp.pb, sp.pa))
}

/// `what uses X`: uses of a part, nodes linking X (relations, cameras), things it carries.
pub fn uses(g: &Graph, id: NodeId) -> Vec<(NodeId, &'static str)> {
    let mut v = Vec::new();
    for (i, n) in g.nodes.iter().enumerate() {
        if !n.alive {
            continue;
        }
        let o = NodeId(i as u32);
        if n.params.part == Some(id) {
            v.push((o, "instance of"));
        }
        if n.params.links.contains(&id) {
            v.push((o, "links"));
        }
    }
    v
}

/// `what depends on X`: what rests on it directly ("rests on it") or through other things
/// ("carried by it": the load it carries), uses of it, and nodes linking it.
pub fn depends(x: &mut Geo, id: NodeId) -> Vec<(NodeId, &'static str)> {
    let mut v = uses(x.g, id);
    let own = things_of(x.g, id);
    let mut stack: Vec<NodeId> = own.clone();
    let mut seen: HashSet<NodeId> = stack.iter().copied().collect();
    while let Some(n) = stack.pop() {
        let direct = own.contains(&n);
        for o in on_top(x, n) {
            if seen.insert(o) {
                v.push((
                    o,
                    if direct {
                        "rests on it"
                    } else {
                        "carried by it"
                    },
                ));
                stack.push(o);
            }
            if seen.len() > 10_000 {
                break;
            }
        }
    }
    v
}

/// The actor nodes and a default standing footprint (±0.3 m around the actor's position).
pub fn actor_region(g: &Graph, d: &crate::graph::derive::Derived, id: NodeId) -> Option<(V3, V3)> {
    let n = g.node(id);
    if n.kind != Kind::Actor && !is_thing(g, id) {
        return None;
    }
    if n.kind == Kind::Actor {
        let p = n.params.pose.translation;
        let r = V3::splat(0.3);
        let up = d.rules.from_up(V3::Z);
        let r = r - up * r.dot(up);
        return Some((p - r.abs(), p + r.abs()));
    }
    world_bounds(d, id)
}

/// Dynamic things of a set (handy for clear-checks).
pub fn dynamic(g: &Graph, ids: &[NodeId]) -> Vec<NodeId> {
    ids.iter()
        .copied()
        .filter(|&i| g.node(i).params.role == Some(BodyKind::Dynamic))
        .collect()
}

/// Whether a node's name stem marks a door.
pub fn is_door(g: &Graph, id: NodeId) -> bool {
    matches!(stem(&g.node(id).name), "door" | "doorway")
}
