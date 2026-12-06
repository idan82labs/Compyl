//! Set-level questions in one call: what a baseline agent does with "raw data and a script".
//!
//! ```text
//! ask outliers [<selector>] [by ATTR,ATTR..] [budget=N]
//! ask attachments [<selector>]   fixed_to / hangs_from / mounted_on / connects: in contact?
//! ask loads [<selector>]         transitive load on things with capacity_kg / max_top_load_kg
//! ask entry [<selector>]         could it have come in through a door of its room?
//! ask agg count|sum|mean|min|max|median <attr> of <selector> [by kind|parent] [top K]
//! ask top K <selector> by <attr> [asc]
//! ```
//!
//! **Units.** Every thing, and every *object*: a group whose children are all things (a chair
//! made of base, column, seat and back). An object's orientation is its children's common
//! rotation (none when they differ).
//!
//! **Peers.** Units are grouped by **kind** — the name with digit runs replaced by `#` and a
//! side suffix (`_l`, `_r`) dropped, joined with the kind of the parent (`binder_#@level_#`).
//! Robust statistics per group (median, MAD); a value is an outlier when it is far from the
//! median both in ratio and in MAD units. Kinds with fewer than three members are compared
//! with the whole world instead (the world's typical tilt; plausible density; a reach limit).
//! The thresholds are fixed constants below, chosen before measuring on foreign worlds.
//!
//! **Notes.** A `note` text on the unit or a container above it is quoted in the line and
//! halves the confidence: the author may have meant it.

use std::collections::{BTreeMap, BTreeSet};

use super::fmt::{kg, len, pct, trim};
use super::measure::frame;
use super::{relate, shape, Cx};
use crate::graph::derive::is_thing;
use crate::graph::store::{Graph, NodeId};
use crate::math::{Quat, V3};
use crate::types::BodyKind;

/// Attributes of `ask outliers` (all by default).
pub const ATTRS: [&str; 14] = [
    "size",
    "units",
    "mass",
    "material",
    "tilt",
    "facing",
    "reach",
    "spacing",
    "room",
    "roomtype",
    "mirror",
    "duplicate",
    "density",
    "height",
];
/// The default set (`height` compares bottoms with peers and is asked for by name).
const DEFAULT: usize = 13;

/// Ratio beyond which a size is a different unit (mm or cm read as m).
const UNITS_RATIO: f64 = 30.0;
/// Plausible density of a thing's bounding solid, kg/m³.
const DENSITY: (f64, f64) = (5.0, 30_000.0);

/// The kind of a name: lower case, a side suffix dropped (`_l`, `_r`, `_left`, `_right`, `.L`,
/// `.R`, `.left`, `.right`), digit runs → `#` (`chair_3_l` → `chair_#`, `Chair.004.L` →
/// `chair.#`). Naming conventions are read, never required: a name only groups peers.
pub fn kind_key(name: &str) -> String {
    let base = side_of(name).map_or(name, |(b, _)| b).to_lowercase();
    let mut out = String::new();
    let mut digit = false;
    for c in base.chars() {
        if c.is_ascii_digit() {
            if !digit {
                out.push('#');
            }
            digit = true;
        } else {
            out.push(c);
            digit = false;
        }
    }
    out
}

/// A side suffix: (`base`, left?) for `x_l` / `x_r` / `x_left` / `x_right` / `x.L` / `x.R` /
/// `x.left` / `x.right` (any case).
pub fn side_of(name: &str) -> Option<(&str, bool)> {
    let low = name.to_lowercase();
    for (suf, left) in [
        ("_left", true),
        ("_right", false),
        (".left", true),
        (".right", false),
        ("_l", true),
        ("_r", false),
        (".l", true),
        (".r", false),
    ] {
        if low.ends_with(suf) && name.len() > suf.len() {
            return Some((&name[..name.len() - suf.len()], left));
        }
    }
    None
}

/// Peer group of a unit: its kind and its parent's kind.
pub fn group_key(g: &Graph, id: NodeId) -> String {
    let n = g.node(id);
    let p = n
        .parent
        .map(|p| kind_key(&g.node(p).name))
        .unwrap_or_default();
    format!("{}@{}", kind_key(&n.name), p)
}

fn median(v: &mut [f64]) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    let n = v.len();
    if n % 2 == 1 {
        v[n / 2]
    } else {
        0.5 * (v[n / 2 - 1] + v[n / 2])
    }
}

/// Median and MAD.
fn robust(x: &[f64]) -> (f64, f64) {
    let mut v = x.to_vec();
    let med = median(&mut v);
    let mut dev: Vec<f64> = x.iter().map(|a| (a - med).abs()).collect();
    (med, median(&mut dev))
}

/// Robust z-score (the MAD scaled to a standard deviation, floored).
fn z(xi: f64, med: f64, mad: f64, floor: f64) -> f64 {
    (xi - med).abs() / (1.4826 * mad).max(floor)
}

/// Confidence of an outlier: grows with the group size and the separation.
pub fn confidence(n: usize, zv: f64) -> f64 {
    let size = 1.0 - 1.0 / (n as f64 + 1.0);
    let sep = if zv >= 20.0 {
        0.97
    } else if zv >= 8.0 {
        0.9
    } else if zv >= 5.0 {
        0.75
    } else {
        0.5
    };
    (size * sep * 100.0).round() / 100.0
}

/// One outlier.
#[derive(Clone, Debug)]
pub struct Outlier {
    pub id: NodeId,
    pub attr: &'static str,
    pub group: String,
    pub n: usize,
    pub text: String,
    pub conf: f64,
    /// A ready `world` statement that repairs it, where the repair is determinate.
    pub fix: Option<String>,
}

/// Is `id` an object made of parts: a group whose children are all things, of at least two
/// kinds (a seat, a back and legs; a row of books is a collection, not an object)?
pub fn is_object(g: &Graph, id: NodeId) -> bool {
    if !is_cluster(g, id) {
        return false;
    }
    let n = g.node(id);
    let first = kind_key(&g.node(n.children[0]).name);
    n.children
        .iter()
        .any(|&c| kind_key(&g.node(c).name) != first)
}

/// A cluster: a group of two or more things and nothing else, none a slab of 2 m x 2 m or
/// more (a floor, a wall: a room is not a cluster), their centres within 3.5 m of each other
/// (a stack, a pile, an object). It moves as one.
pub fn is_cluster(g: &Graph, id: NodeId) -> bool {
    let n = g.node(id);
    if is_thing(g, id) || n.children.len() < 2 || !n.children.iter().all(|&c| is_thing(g, c)) {
        return false;
    }
    if n.children
        .iter()
        .any(|&c| dims(g, c).is_some_and(|d| d[1] >= 2.0))
    {
        return false;
    }
    let ps: Vec<V3> = n
        .children
        .iter()
        .map(|&c| g.node(c).params.pose.translation)
        .collect();
    let (lo, hi) = ps.iter().fold(
        (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
        |(l, h), p| (l.min(*p), h.max(*p)),
    );
    (hi - lo).max_element() <= 3.5
}

/// Rotation of a unit: a thing's own; an object's children's common rotation.
pub fn rotation(g: &Graph, id: NodeId) -> Option<Quat> {
    if is_thing(g, id) {
        return Some(g.node(id).params.pose.rotation);
    }
    let mut it = g.node(id).children.iter();
    let q0 = g.node(*it.next()?).params.pose.rotation;
    it.all(|&c| {
        let q = g.node(c).params.pose.rotation;
        q.dot(q0).abs() > 1.0 - 1e-9
    })
    .then_some(q0)
}

/// World bounds of a unit (a thing, or the union of an object's things).
pub fn unit_bounds(cx: &Cx, id: NodeId) -> Option<(V3, V3)> {
    if is_thing(cx.g, id) {
        return shape::world_bounds(cx.d, id);
    }
    let mut b: Option<(V3, V3)> = None;
    for t in shape::things_of(cx.g, id) {
        if let Some((lo, hi)) = shape::world_bounds(cx.d, t) {
            b = Some(b.map_or((lo, hi), |(a, c)| (a.min(lo), c.max(hi))));
        }
    }
    b
}

fn centre(cx: &Cx, id: NodeId) -> Option<V3> {
    unit_bounds(cx, id).map(|(lo, hi)| (lo + hi) * 0.5)
}

/// Tilt of a rotation (angle of local +z from world up) and the horizontal direction of its
/// local +y.
pub fn tilt_facing(cx: &Cx, q: Quat) -> (f64, V3) {
    let up = cx.d.rules.from_up(V3::Z);
    let t = (q * V3::Z).dot(up).clamp(-1.0, 1.0).acos();
    let f = q * V3::Y;
    let fh = f - up * f.dot(up);
    (t, fh.normalize_or(V3::ZERO))
}

fn unit_up_bounds(cx: &Cx, id: NodeId) -> Option<(V3, V3)> {
    if is_thing(cx.g, id) {
        return cx.d.bounds(id);
    }
    let mut b: Option<(V3, V3)> = None;
    for t in shape::things_of(cx.g, id) {
        if let Some((lo, hi)) = cx.d.bounds(t) {
            b = Some(b.map_or((lo, hi), |(a, c)| (a.min(lo), c.max(hi))));
        }
    }
    b
}

/// Up-frame bottom of a unit and the top of the floor beneath it: a static thing wider than
/// 4 m² and under 0.5 m tall whose top is at or below the unit's bottom; else the ground.
pub fn floor_under(cx: &Cx, id: NodeId) -> Option<(f64, f64)> {
    let (lo, hi) = unit_up_bounds(cx, id)?;
    let col = cx.d.in_box(
        V3::new(lo.x, lo.y, cx.d.rules.ground - 1.0),
        V3::new(hi.x, hi.y, lo.z + 0.05),
    );
    let mut floor = cx.d.rules.ground;
    for f in col {
        if f == id || cx.g.contains(id, f) {
            continue;
        }
        if let Some((flo, fhi)) = cx.d.bounds(f) {
            let wide = (fhi.x - flo.x) * (fhi.y - flo.y) > 4.0 && fhi.z - flo.z < 0.5;
            if wide && fhi.z <= lo.z + 0.05 && fhi.z > floor {
                floor = fhi.z;
            }
        }
    }
    Some((lo.z, floor))
}

/// The floor thing beneath a unit (see [`floor_under`]), if it is not the bare ground.
pub fn floor_thing(cx: &Cx, id: NodeId) -> Option<NodeId> {
    let (lo, hi) = unit_up_bounds(cx, id)?;
    let col = cx.d.in_box(
        V3::new(lo.x, lo.y, cx.d.rules.ground - 1.0),
        V3::new(hi.x, hi.y, lo.z + 0.05),
    );
    let mut best: Option<(f64, NodeId)> = None;
    for f in col {
        if f == id || cx.g.contains(id, f) {
            continue;
        }
        if let Some((flo, fhi)) = cx.d.bounds(f) {
            let wide = (fhi.x - flo.x) * (fhi.y - flo.y) > 4.0 && fhi.z - flo.z < 0.5;
            if wide && fhi.z <= lo.z + 0.05 && best.is_none_or(|b| fhi.z > b.0) {
                best = Some((fhi.z, f));
            }
        }
    }
    best.map(|b| b.1)
}

/// The nearest free spot on a support in the unit's room, within reach: supports are fixed
/// things (not dynamic, or rated with `capacity_kg`, with room under it for the unit's mass)
/// whose top is at or below `limit` (up frame) and wide enough for the unit's footprint; spots
/// are tried on rings around the unit's own position (projected onto the support) and one is
/// free when nothing but the support stands in the box the unit would occupy. Returns the
/// support and the world displacement that sets the unit there.
pub fn free_spot(cx: &mut Cx, id: NodeId, limit: f64, avoid: &[NodeId]) -> Option<(NodeId, V3)> {
    let (room, _) = room_of(cx, id).or_else(|| cx.g.node(id).parent.map(|p| (p, None)))?;
    let (xlo, xhi) = unit_up_bounds(cx, id)?;
    let half = (xhi - xlo) * 0.5;
    let c = (xlo + xhi) * 0.5;
    let mass = cx.d.local(cx.g, id).mass;
    let cand: Vec<NodeId> = shape::things_of(cx.g, room)
        .into_iter()
        .filter(|&y| y != id && !cx.g.contains(id, y) && !avoid.contains(&y))
        .filter(|&y| {
            cx.g.node(y).params.role != Some(BodyKind::Dynamic)
                || load_limit(cx.g, y).is_some_and(|l| l.1 == "capacity_kg")
        })
        .collect();
    let step = 2.0 * half.x.max(half.y) + 0.05;
    let mut best: Option<(f64, NodeId, V3)> = None;
    for y in cand {
        let Some((ylo, yhi)) = cx.d.bounds(y) else {
            continue;
        };
        if yhi.z > limit - 1e-6 || yhi.x - ylo.x < 2.0 * half.x || yhi.y - ylo.y < 2.0 * half.y {
            continue;
        }
        if let Some(cap) = load_limit(cx.g, y)
            .filter(|l| l.1 == "capacity_kg")
            .map(|l| l.0)
        {
            if loads(cx, &[y]).first().is_some_and(|l| l.1 + mass > cap) {
                continue;
            }
        }
        let p0 = V3::new(
            c.x.clamp(ylo.x + half.x, yhi.x - half.x),
            c.y.clamp(ylo.y + half.y, yhi.y - half.y),
            0.0,
        );
        for ring in 0..6 {
            let dirs: &[(f64, f64)] = if ring == 0 {
                &[(0.0, 0.0)]
            } else {
                &[
                    (1.0, 0.0),
                    (-1.0, 0.0),
                    (0.0, 1.0),
                    (0.0, -1.0),
                    (1.0, 1.0),
                    (-1.0, 1.0),
                    (1.0, -1.0),
                    (-1.0, -1.0),
                ]
            };
            for &(dx, dy) in dirs {
                let nx = p0.x + dx * step * ring as f64;
                let ny = p0.y + dy * step * ring as f64;
                if nx - half.x < ylo.x - 1e-9
                    || nx + half.x > yhi.x + 1e-9
                    || ny - half.y < ylo.y - 1e-9
                    || ny + half.y > yhi.y + 1e-9
                {
                    continue;
                }
                let d = (nx - c.x).hypot(ny - c.y);
                if best.as_ref().is_some_and(|b| d >= b.0) {
                    continue;
                }
                let lo = V3::new(nx - half.x, ny - half.y, yhi.z + 1e-3);
                let hi = V3::new(nx + half.x, ny + half.y, yhi.z + 2.0 * half.z);
                let blocked =
                    cx.d.in_box(lo, hi)
                        .into_iter()
                        .any(|o| o != y && !cx.g.contains(id, o));
                if !blocked {
                    let du = V3::new(nx - c.x, ny - c.y, yhi.z - xlo.z);
                    best = Some((d, y, cx.d.rules.from_up(du)));
                }
            }
        }
    }
    best.map(|b| (b.1, b.2))
}

/// A floor-like thing: static, wider than 4 m², under 0.5 m tall.
fn floor_like(cx: &Cx, id: NodeId) -> bool {
    cx.g.node(id).params.role != Some(BodyKind::Dynamic)
        && cx
            .d
            .bounds(id)
            .is_some_and(|(a, b)| (b.x - a.x) * (b.y - a.y) > 4.0 && b.z - a.z < 0.5)
}

/// The thing right below a unit's bottom (within 1 cm), highest first.
pub fn support_below(cx: &Cx, id: NodeId) -> Option<NodeId> {
    let (lo, hi) = unit_up_bounds(cx, id)?;
    cx.d.in_box(
        V3::new(lo.x, lo.y, lo.z - 0.05),
        V3::new(hi.x, hi.y, lo.z + 0.01),
    )
    .into_iter()
    .filter(|&o| o != id && !cx.g.contains(id, o))
    .filter_map(|o| cx.d.bounds(o).map(|b| (b.1.z, o)))
    .filter(|(z, _)| (lo.z - z).abs() <= 0.01)
    .max_by(|a, b| a.0.total_cmp(&b.0))
    .map(|x| x.1)
}

/// Whether a thing hangs from a ceiling: nothing holds it from below, and a static piece
/// standing on its top (a rod) reaches a floor-like slab above, or it touches one itself.
pub fn hangs_from_ceiling(cx: &Cx, id: NodeId) -> bool {
    let Some((lo, hi)) = cx.d.bounds(id) else {
        return false;
    };
    if support_below(cx, id).is_some() {
        return false;
    }
    let touches_slab = |a: V3, b: V3| {
        cx.d.in_box(V3::new(a.x, a.y, b.z - 0.01), V3::new(b.x, b.y, b.z + 0.02))
            .into_iter()
            .any(|o| {
                floorish(cx, o)
                    && cx
                        .d
                        .bounds(o)
                        .is_some_and(|ob| (ob.0.z - b.z).abs() <= 0.02)
            })
    };
    if touches_slab(lo, hi) {
        return true;
    }
    cx.d.in_box(
        V3::new(lo.x, lo.y, hi.z - 0.01),
        V3::new(hi.x, hi.y, hi.z + 0.02),
    )
    .into_iter()
    .filter(|&o| o != id && cx.g.node(o).params.role != Some(BodyKind::Dynamic))
    .filter_map(|o| cx.d.bounds(o))
    .filter(|ob| (ob.0.z - hi.z).abs() <= 0.02)
    .any(|(a, b)| touches_slab(a, b))
}

/// Whether every container above `id` is unrotated (so a world offset is a local one).
fn unrotated_above(g: &Graph, id: NodeId) -> bool {
    g.ancestors(id)
        .iter()
        .all(|&a| g.node(a).params.pose.rotation.dot(Quat::IDENTITY).abs() > 1.0 - 1e-9)
}

/// `(x,y,z)` for a statement.
pub fn vec_txt(v: V3) -> String {
    format!("({},{},{})", trim(v.x, 4), trim(v.y, 4), trim(v.z, 4))
}

/// Height of a unit's bottom above the floor beneath it.
pub fn height_above_floor(cx: &Cx, id: NodeId) -> Option<f64> {
    floor_under(cx, id).map(|(b, f)| b - f)
}

/// A floor-like thing: not dynamic, under 0.5 m tall, wider than 2 m² (up frame).
pub fn floorish(cx: &Cx, id: NodeId) -> bool {
    is_thing(cx.g, id)
        && cx.g.node(id).params.role != Some(BodyKind::Dynamic)
        && cx
            .d
            .bounds(id)
            .is_some_and(|(a, b)| (b.x - a.x) * (b.y - a.y) > 2.0 && b.z - a.z < 0.5)
}

/// A room: a container with a floor among its own children (geometry), or one that declares
/// a `room_type` (a hint).
/// A wall-like thing: not dynamic, thinner than 0.35 m in its own frame, at least 0.8 m long
/// and 1.8 m tall.
pub fn wallish(cx: &Cx, id: NodeId) -> bool {
    is_thing(cx.g, id)
        && cx.g.node(id).params.role != Some(BodyKind::Dynamic)
        && dims(cx.g, id).is_some_and(|d| d[0] < 0.35 && d[2] >= 0.8)
        && cx.d.bounds(id).is_some_and(|(a, b)| b.z - a.z >= 1.8)
}

/// A room: a group with a `room_type` hint, a floor-like child, or three wall-like children.
pub fn is_room(cx: &Cx, id: NodeId) -> bool {
    let n = cx.g.node(id);
    !is_thing(cx.g, id)
        && (n.params.text.contains_key("room_type")
            || n.children.iter().any(|&c| floorish(cx, c))
            || n.children.iter().filter(|&&c| wallish(cx, c)).count() >= 3)
}

/// The things that bound a room's footprint: its floors, else its walls.
fn room_shell(cx: &Cx, room: NodeId) -> Vec<NodeId> {
    let ch = &cx.g.node(room).children;
    let floors: Vec<NodeId> = ch.iter().copied().filter(|&c| floorish(cx, c)).collect();
    if !floors.is_empty() {
        return floors;
    }
    ch.iter().copied().filter(|&c| wallish(cx, c)).collect()
}

/// The type of a room: its `room_type` hint, else the kind of its name.
pub fn room_type(cx: &Cx, room: NodeId) -> String {
    cx.g.node(room)
        .params
        .text
        .get("room_type")
        .cloned()
        .unwrap_or_else(|| kind_key(&cx.g.node(room).name))
}

/// The room of a node: the nearest container above it that is a room ([`is_room`]), and that
/// room's floor footprint (the union of its floor-like children, up frame).
pub fn room_of(cx: &Cx, id: NodeId) -> Option<(NodeId, Option<(V3, V3)>)> {
    let room = cx.g.ancestors(id).into_iter().find(|&a| is_room(cx, a))?;
    let mut fp: Option<(V3, V3)> = None;
    for c in room_shell(cx, room) {
        if let Some((lo, hi)) = cx.d.bounds(c) {
            fp = Some(fp.map_or((lo, hi), |(a, b)| (a.min(lo), b.max(hi))));
        }
    }
    Some((room, fp))
}

/// A room's own frame: the yaw of its largest floor about up (reduced to ±45°), and its floor
/// footprint in that frame (`to_frame` coordinates). Turned buildings are judged square.
pub fn room_frame(cx: &Cx, room: NodeId) -> Option<(f64, V3, V3)> {
    let floors = room_shell(cx, room);
    let big = floors.iter().copied().max_by(|&a, &b| {
        let ar = |x: NodeId| {
            frame(cx.g, x).map_or(0.0, |f| {
                (f.half.x * f.half.y)
                    .max(f.half.x * f.half.z)
                    .max(f.half.y * f.half.z)
            })
        };
        ar(a).total_cmp(&ar(b))
    })?;
    let f = frame(cx.g, big)?;
    // A horizontal axis of the slab (a wall's may come second).
    let ax = f
        .axes
        .iter()
        .map(|&a| cx.d.rules.to_up(a))
        .min_by(|a, b| a.z.abs().total_cmp(&b.z.abs()))?;
    let mut yaw = ax.y.atan2(ax.x);
    let q = std::f64::consts::FRAC_PI_2;
    yaw -= q * (yaw / q).round();
    let mut lo = V3::splat(f64::INFINITY);
    let mut hi = V3::splat(f64::NEG_INFINITY);
    for fl in floors {
        let Some(f) = frame(cx.g, fl) else { continue };
        for k in 0..8 {
            let s = |b: usize| if k >> b & 1 == 1 { 1.0 } else { -1.0 };
            let w = f.c
                + f.axes[0] * (s(0) * f.half.x)
                + f.axes[1] * (s(1) * f.half.y)
                + f.axes[2] * (s(2) * f.half.z);
            let p = to_frame(cx.d.rules.to_up(w), yaw);
            lo = lo.min(p);
            hi = hi.max(p);
        }
    }
    Some((yaw, lo, hi))
}

/// An up-frame point in a frame turned by `yaw` about up.
pub fn to_frame(p: V3, yaw: f64) -> V3 {
    let (s, c) = yaw.sin_cos();
    V3::new(c * p.x + s * p.y, -s * p.x + c * p.y, p.z)
}

/// Back from [`to_frame`] (up frame).
pub fn from_frame(p: V3, yaw: f64) -> V3 {
    to_frame(p, -yaw)
}

/// The reach limit over a node: a `reach_m` text on a direct child of a container above it
/// (a room's access rule), else the world's rule.
pub fn reach_limit(cx: &Cx, id: NodeId) -> f64 {
    for a in cx.g.ancestors(id) {
        for &c in &cx.g.node(a).children {
            if let Some(r) = cx.g.node(c).params.text.get("reach_m") {
                if let Ok(x) = r.parse::<f64>() {
                    return x;
                }
            }
        }
    }
    cx.d.rules.reach
}

/// A `note` on the unit or the nearest container above it that has one.
pub fn note_of(g: &Graph, id: NodeId) -> Option<(NodeId, String)> {
    std::iter::once(id)
        .chain(g.ancestors(id))
        .find_map(|a| g.node(a).params.text.get("note").map(|t| (a, t.clone())))
}

/// A declared load limit: the first text key (in name order) that names a capacity or a
/// load and holds a number of kilograms (`capacity_kg`, `rated_load_kg`, `max_top_load_kg`,
/// …). A key with `top` limits what may rest on top (`max_top_load_kg`); any other limits the
/// load the thing carries (`capacity_kg`). Returns (kg, kind word, key read).
pub fn load_limit(g: &Graph, id: NodeId) -> Option<(f64, &'static str, String)> {
    let t = &g.node(id).params.text;
    let mut keys: Vec<&String> = t.keys().collect();
    keys.sort();
    for k in keys {
        let low = k.to_lowercase();
        if !(low.contains("capacity") || low.contains("load")) {
            continue;
        }
        if let Ok(x) = t[k].trim().trim_end_matches("kg").trim().parse::<f64>() {
            let which = if low.contains("top") {
                "max_top_load_kg"
            } else {
                "capacity_kg"
            };
            return Some((x, which, k.clone()));
        }
    }
    None
}

/// Things that hang or are fixed by declaration.
pub fn attached(g: &Graph, id: NodeId) -> bool {
    let t = &g.node(id).params.text;
    t.contains_key("fixed_to") || t.contains_key("hangs_from") || t.contains_key("mounted_on")
}

/// Structure (walls, floors, ceilings, lintels, columns, door leaves), from geometry: a thing
/// that is not dynamic and is thin (< 0.35 m) with a long side ≥ 1.5 m, or thin and above
/// 1.5 m (a lintel), or a column (≥ 2 m tall, under 1 m² of floor). A `category: structure`
/// text is a hint that also counts.
pub fn structure(cx: &Cx, id: NodeId) -> bool {
    let g = cx.g;
    if g.node(id).params.text.get("category").map(String::as_str) == Some("structure") {
        return true;
    }
    if !is_thing(g, id) || g.node(id).params.role == Some(BodyKind::Dynamic) {
        return false;
    }
    let Some((lo, hi)) = cx.d.bounds(id) else {
        return false;
    };
    let e = hi - lo;
    // Thinness in the thing's own frame (a turned wall's bounds are not thin).
    let Some(d) = dims(g, id) else {
        return false;
    };
    let thin = d[0] < 0.35;
    let ground = floor_under(cx, id).map_or(cx.d.rules.ground, |f| f.1);
    (thin && d[2] >= 1.5) || (thin && lo.z - ground >= 1.5) || (e.z >= 2.0 && e.x * e.y < 1.0)
}

fn dims(g: &Graph, id: NodeId) -> Option<[f64; 3]> {
    let f = frame(g, id)?.half * 2.0;
    let mut d = [f.x, f.y, f.z];
    d.sort_by(f64::total_cmp);
    Some(d)
}

fn bounding_volume(g: &Graph, id: NodeId) -> Option<f64> {
    let d = dims(g, id)?;
    Some(d[0] * d[1] * d[2])
}

struct Ctx<'c> {
    out: Vec<Outlier>,
    want: &'c [&'c str],
}

impl Ctx<'_> {
    fn want(&self, a: &str) -> bool {
        self.want.contains(&a)
    }
    fn push(
        &mut self,
        id: NodeId,
        attr: &'static str,
        group: &str,
        n: usize,
        text: String,
        conf: f64,
    ) {
        if !self.has(id, attr) {
            self.out.push(Outlier {
                id,
                attr,
                group: group.to_string(),
                n,
                text,
                conf,
                fix: None,
            });
        }
    }
    /// Attaches a repair statement to the line about `id` and `attr`.
    fn fix(&mut self, id: NodeId, attr: &str, stmt: String) {
        if let Some(o) = self.out.iter_mut().find(|o| o.id == id && o.attr == attr) {
            o.fix.get_or_insert(stmt);
        }
    }
    fn has(&self, id: NodeId, attr: &str) -> bool {
        self.out.iter().any(|o| o.id == id && o.attr == attr)
    }
}

/// Outliers among `ids` (and the objects among their containers) for the chosen attributes.
pub fn outliers(cx: &mut Cx, ids: &[NodeId], attrs: &[&str]) -> Vec<Outlier> {
    let g = cx.g;
    let mut things: Vec<NodeId> = ids
        .iter()
        .copied()
        .filter(|&i| is_thing(g, i) && !structure(cx, i))
        .collect();
    things.sort();
    things.dedup();
    let mut objects: Vec<NodeId> = things
        .iter()
        .filter_map(|&i| g.node(i).parent)
        .filter(|&p| is_object(g, p))
        .collect();
    objects.sort();
    objects.dedup();
    let mut groups: BTreeMap<String, Vec<NodeId>> = BTreeMap::new();
    for &i in &things {
        groups.entry(group_key(g, i)).or_default().push(i);
    }
    let mut ogroups: BTreeMap<String, Vec<NodeId>> = BTreeMap::new();
    for &o in &objects {
        ogroups.entry(group_key(g, o)).or_default().push(o);
    }
    let mut c = Ctx {
        out: Vec::new(),
        want: attrs,
    };
    // The world's typical tilt of dynamic things (compared with singletons).
    let world_tilt = {
        let t: Vec<f64> = things
            .iter()
            .filter(|&&i| g.node(i).params.role == Some(BodyKind::Dynamic))
            .map(|&i| tilt_facing(cx, g.node(i).params.pose.rotation).0)
            .collect();
        robust(&t).0
    };
    for (key, v) in &groups {
        let n = v.len();
        if c.want("units") || c.want("size") {
            sizes(cx, &mut c, key, v);
        }
        if c.want("mass") && n >= 3 {
            let x: Vec<f64> = v
                .iter()
                .map(|&i| cx.d.local(g, i).mass.max(1e-12).ln())
                .collect();
            let (med, mad) = robust(&x);
            for (j, &i) in v.iter().enumerate() {
                let zv = z(x[j], med, mad, 0.05);
                if (x[j] - med).abs() > 10f64.ln() && zv > 5.0 && !c.has(i, "units") {
                    let t = format!(
                        "mass {} vs peers' median {} (x{})",
                        kg(x[j].exp()),
                        kg(med.exp()),
                        trim((x[j] - med).exp(), 3)
                    );
                    // Lighter than its peers by less than 100x: plausibly empty or hollow
                    // (an empty carton), not a wrong mass; reported without a claim.
                    let empty = x[j] < med && med - x[j] < 100f64.ln();
                    let (t, cf) = if empty {
                        (format!("{t}; may be empty or hollow"), -0.4)
                    } else {
                        (t, confidence(n, zv))
                    };
                    c.push(i, "mass", key, n, t, cf);
                    let f = format!("set {} mass={}", cx.name(i), trim(med.exp(), 4));
                    c.fix(i, "mass", f);
                }
            }
        }
        if c.want("material") && n >= 4 {
            let mut cnt: BTreeMap<String, usize> = BTreeMap::new();
            for &i in v {
                *cnt.entry(g.node(i).params.material.clone().unwrap_or_default())
                    .or_insert(0) += 1;
            }
            if let Some((maj, m)) = cnt.iter().max_by(|a, b| a.1.cmp(b.1)) {
                if *m as f64 >= 0.75 * n as f64 && *m < n {
                    for &i in v {
                        let mi = g.node(i).params.material.clone().unwrap_or_default();
                        if &mi != maj && cnt[&mi] == 1 {
                            let t = format!("{mi} where {m} of {n} peers are {maj}");
                            c.push(i, "material", key, n, t, confidence(n, 8.0));
                            if !maj.contains(char::is_whitespace) && !maj.is_empty() {
                                let f = format!("set {} material={maj}", cx.name(i));
                                c.fix(i, "material", f);
                            }
                        }
                    }
                }
            }
        }
        if c.want("height") && n >= 3 {
            let h: Vec<f64> = v
                .iter()
                .map(|&i| height_above_floor(cx, i).unwrap_or(0.0))
                .collect();
            for (j, &i) in v.iter().enumerate() {
                // Peers under the same parent.
                let p = g.node(i).parent;
                let hp: Vec<f64> = v
                    .iter()
                    .zip(&h)
                    .filter(|(o, _)| g.node(**o).parent == p)
                    .map(|x| *x.1)
                    .collect();
                if hp.len() < 3 {
                    continue;
                }
                let (med, mad) = robust(&hp);
                let zv = z(h[j], med, mad, 0.02);
                if (h[j] - med).abs() > 0.25 && zv > 5.0 && !attached(g, i) {
                    let t = format!("{} above its floor (peers {})", len(h[j]), len(med));
                    c.push(i, "height", key, n, t, confidence(n, zv));
                }
            }
        }
        if c.want("density") {
            for &i in v {
                if c.has(i, "units")
                    || c.has(i, "size")
                    || c.has(i, "mass")
                    || g.node(i).params.mass.is_none()
                {
                    continue;
                }
                let Some(vol) = bounding_volume(g, i) else {
                    continue;
                };
                let m = cx.d.local(g, i).mass;
                let rho = m / vol.max(1e-12);
                if !(DENSITY.0..=DENSITY.1).contains(&rho) {
                    let t = format!(
                        "declared mass {} in {} m3: {} kg/m3 (plausible {}..{})",
                        kg(m),
                        trim(vol, 3),
                        trim(rho, 3),
                        DENSITY.0,
                        DENSITY.1
                    );
                    c.push(i, "density", key, n, t, 0.85);
                }
            }
        }
        if c.want("reach") {
            for &i in v {
                if g.node(i).params.role != Some(BodyKind::Dynamic) || attached(g, i) {
                    continue;
                }
                let Some((bottom, floor)) = floor_under(cx, i) else {
                    continue;
                };
                let r = reach_limit(cx, i);
                // Out of reach is said of a thing that rests on something; one hanging in the
                // air above its support is floating (another finding).
                let rests = unit_up_bounds(cx, i).is_some_and(|(lo, hi)| {
                    let below = cx.d.in_box(
                        V3::new(lo.x, lo.y, floor - 0.01),
                        V3::new(hi.x, hi.y, lo.z + 0.01),
                    );
                    let top = below
                        .into_iter()
                        .filter(|&o| o != i && !g.contains(i, o))
                        .filter_map(|o| cx.d.bounds(o).map(|b| b.1.z))
                        .filter(|&z| z <= lo.z + 0.01)
                        .fold(floor, f64::max);
                    lo.z - top <= 0.01 || attached(g, i)
                });
                // A thing on a ceiling mount is fixed equipment, not something put up high.
                let mounted = support_below(cx, i).is_some_and(|sup| hangs_from_ceiling(cx, sup));
                if rests && !mounted && bottom - floor > r + 1e-6 {
                    let t = format!(
                        "bottom {} above its floor, over the {} reach",
                        len(bottom - floor),
                        len(r)
                    );
                    c.push(i, "reach", key, n, t, 0.9);
                    if let Some((_, d)) = free_spot(cx, i, floor + r, &[]) {
                        let f = format!("move {} by {}", cx.name(i), vec_txt(d));
                        c.fix(i, "reach", f);
                    }
                }
            }
        }
    }
    if c.want("room") || c.want("roomtype") {
        rooms(cx, &mut c, &things);
    }
    // Units: things and objects made of parts.
    let mut all = groups.clone();
    all.extend(ogroups);
    if c.want("spacing") {
        spacing(cx, &mut c, &all);
    }
    if c.want("tilt") {
        tilts(cx, &mut c, &all, world_tilt);
    }
    if c.want("facing") {
        facing(cx, &mut c, &all);
        row_heading(cx, &mut c, &all);
    }
    if c.want("mirror") {
        // Structure is left out of the peer checks but not out of symmetry: side-named posts
        // are pairs too.
        let mut sided = all.clone();
        for &i in ids {
            if is_thing(g, i) && structure(cx, i) && side_of(&g.node(i).name).is_some() {
                sided.entry(group_key(g, i)).or_default().push(i);
            }
        }
        mirror(cx, &mut c, &sided);
    }
    if c.want("duplicate") {
        duplicates(cx, &mut c, &things);
    }
    // Confidence: the attribute's fitted rate (see [`calibrated`]); notes halve it.
    for o in &mut c.out {
        // A swap read several ways keeps its share of the confidence.
        // A negative confidence is final where it was made (a weak reading: may be empty; or
        // a fitted bin of the family).
        if o.conf < 0.0 {
            o.conf = -o.conf;
            continue;
        }
        let share = if o.attr == "swap" { o.conf / 0.5 } else { 1.0 };
        o.conf = ((calibrated(o.attr) * share) * 100.0).round() / 100.0;
    }
    for o in &mut c.out {
        if let Some((at, note)) = note_of(g, o.id) {
            o.text = format!("{}; note on {}: \"{note}\"", o.text, cx.name(at));
            o.conf = (o.conf * 0.5 * 100.0).round() / 100.0;
        }
    }
    let mut out = collapse(cx, c.out);
    // One cause: a unit too large for every way into its room explains its size against its
    // peers; the claim is made once, by `ask entry`.
    for o in &mut out {
        if matches!(o.attr, "size" | "units") {
            if let Some((false, _, door, t)) = entry(cx, o.id) {
                if !t.ends_with("conf 0.3") {
                    o.text = format!(
                        "{}; cannot pass {}: claimed by ask entry",
                        o.text,
                        cx.name(door)
                    );
                    o.conf = 0.4;
                }
            }
        }
    }
    let mut out = causes(cx, out);
    out.sort_by(|a, b| {
        b.conf
            .total_cmp(&a.conf)
            .then(a.attr.cmp(b.attr))
            .then(a.id.cmp(&b.id))
    });
    out
}

/// Confidence of a line by its attribute: the rate at which such lines named a planted defect
/// (Laplace, (right + 1)/(lines + 2)) on a fit set — this engine's six 10³ worlds with planted
/// defects and the foreign development split's seed-21 worlds — checked on held-out worlds
/// (seed 22, clean seed 29; table in `docs/world/expect.md` §11). Attributes with no fitted
/// lines get 0.5. A line is worth acting on at ≥ 0.5. `roomtype+` (a kind with ≥ 10 members,
/// ≥ 90 % in one room type) and `entry` (a single solid unit, short by ≥ 1 cm of a door or
/// a walled opening) were fitted on this engine's own worlds with room plants, seeds 1-6 at
/// 10² and 10³ (12/12 and 11/11 lines right), held out on seeds 7-10 (8/8, 6/6) and on the
/// foreign split (weak room-type lines: 0/3).
pub fn calibrated(attr: &str) -> f64 {
    match attr {
        "roomtype+" => 0.93,
        "entry" => 0.92,
        "tilt" => 0.95,
        "size" => 0.91,
        "mass" | "reach" | "units" => 0.9,
        "duplicate" => 0.89,
        "spacing" | "material" => 0.88,
        "load" => 0.8,
        "room" | "mirror" => 0.75,
        "facing" | "attachment" => 0.67,
        "roomtype" => 0.33,
        _ => 0.5,
    }
}

/// Tilt (upside down, on its side) of units: a part of an object is judged through its object
/// (the parts' common rotation). A unit is tilted when it departs by more than 30° both from
/// its peers (≥ 3; else from the world's typical tilt) and from the world's typical tilt: an
/// upright thing is never "tilted" because its peers are.
fn tilts(cx: &Cx, c: &mut Ctx, all: &BTreeMap<String, Vec<NodeId>>, world_tilt: f64) {
    let g = cx.g;
    let movable = |i: NodeId| {
        if is_thing(g, i) {
            g.node(i).params.role == Some(BodyKind::Dynamic) && !attached(g, i)
        } else {
            g.node(i)
                .children
                .iter()
                .all(|&p| g.node(p).params.role == Some(BodyKind::Dynamic) && !attached(g, p))
        }
    };
    for (key, v) in all {
        let units: Vec<(NodeId, f64)> = v
            .iter()
            .copied()
            // A part of a movable object is judged through its object; a loose part on a
            // fixed assembly (a workpiece on a machine) is a unit of its own.
            .filter(|&i| {
                !(is_thing(g, i)
                    && g.node(i)
                        .parent
                        .is_some_and(|p| is_object(g, p) && movable(p)))
            })
            .filter(|&i| movable(i))
            .filter_map(|i| rotation(g, i).map(|q| (i, tilt_facing(cx, q).0)))
            .collect();
        let n = units.len();
        if n == 0 {
            continue;
        }
        let ts: Vec<f64> = units.iter().map(|x| x.1).collect();
        let (med, peers) = if n >= 3 {
            (robust(&ts).0, n)
        } else {
            (world_tilt, 0)
        };
        let lim = 30f64.to_radians();
        for &(i, t) in &units {
            // An upright unit is never tilted, whatever its peers.
            if t <= lim || (t - med).abs() <= lim || (t - world_tilt).abs() <= lim {
                continue;
            }
            let deg = t.to_degrees();
            let how = if deg > 135.0 {
                "upside down"
            } else if deg > 45.0 {
                "on its side"
            } else {
                "tilted"
            };
            let against = if peers > 0 {
                format!("{peers} peers at {}deg", trim(med.to_degrees(), 0))
            } else {
                format!("the world's things at {}deg", trim(med.to_degrees(), 0))
            };
            // With no peers, a unit held by a fixed part of its own assembly (a cylinder in
            // its cradle) lies as designed: reported without a claim.
            let holder = (peers == 0)
                .then(|| g.node(i).parent)
                .flatten()
                .filter(|&p| is_object(g, p))
                .and_then(|p| {
                    g.node(p).children.iter().copied().find(|&o| {
                        o != i && is_thing(g, o) && g.node(o).params.role == Some(BodyKind::Static)
                    })
                });
            let mut txt = format!("{how}: {}deg from upright ({against})", trim(deg, 0));
            let mut conf = 0.0;
            if let Some(h) = holder {
                txt = format!("{txt}; held by {}: looks designed", cx.name(h));
                conf = -0.4;
            }
            c.push(i, "tilt", key, n, txt, conf);
        }
    }
}

/// One cause for many lines: three or more siblings flagged for the same absolute attribute
/// (`density`, `mass`, `units`, `tilt`, `reach`) are one finding about their set, not many.
/// When a rated thing (`capacity_kg`, `max_top_load_kg`) under the same container, or the
/// container above it, is over its limit, the overload is the explanation that accounts for
/// the most evidence (it explains the mass of every member): one `load` line names it with its
/// members. Otherwise one `set` line for the container. Lines about different attributes of one
/// thing are kept: two defects can coincide.
fn causes(cx: &mut Cx, v: Vec<Outlier>) -> Vec<Outlier> {
    let g = cx.g;
    let mut by: BTreeMap<(NodeId, &'static str, String), Vec<usize>> = BTreeMap::new();
    for (k, o) in v.iter().enumerate() {
        if matches!(o.attr, "density" | "mass" | "units" | "tilt" | "reach") {
            // Tilted units of one kind are grouped by room (chairs put up on their desks are
            // one arrangement); the others by container.
            let (at, kind) = if o.attr == "tilt" {
                (
                    room_of(cx, o.id).map(|r| r.0).or(g.node(o.id).parent),
                    kind_key(&g.node(o.id).name),
                )
            } else {
                (g.node(o.id).parent, String::new())
            };
            if let Some(p) = at {
                by.entry((p, o.attr, kind)).or_default().push(k);
            }
        }
    }
    let mut drop = BTreeSet::new();
    let mut add = Vec::new();
    for ((p, attr, kind), ks) in by {
        // Two members on an over-limit support already share one cause; otherwise three.
        if ks.len() < 2 {
            continue;
        }
        // Every unit of the kind in the room tilted alike is an arrangement (chairs put up on
        // the desks), not a fault: reported without a claim.
        let all = attr == "tilt" && {
            let thing = is_thing(g, v[ks[0]].id);
            g.descendants(p)
                .into_iter()
                .filter(|&x| is_thing(g, x) == thing && kind_key(&g.node(x).name) == kind)
                .count()
                == ks.len()
        };
        let names: Vec<String> = ks.iter().map(|&k| g.node(v[k].id).name.clone()).collect();
        let shown = if names.len() > 4 {
            format!("{}, … {} more", names[..3].join(", "), names.len() - 3)
        } else {
            names.join(", ")
        };
        let mut rated: Vec<NodeId> = shape::things_of(g, p);
        if let Some(pp) = g.node(p).parent {
            rated.extend(
                g.node(pp)
                    .children
                    .iter()
                    .copied()
                    .filter(|&x| is_thing(g, x)),
            );
        }
        rated.retain(|&x| load_limit(g, x).is_some());
        let over = if matches!(attr, "density" | "mass") {
            loads(cx, &rated).into_iter().find(|l| l.1 > l.2)
        } else {
            None
        };
        if over.is_none() && ks.len() < 3 {
            continue;
        }
        let conf = if over.is_some() {
            calibrated("load")
        } else if all {
            0.4
        } else {
            ks.iter().map(|&k| v[k].conf).fold(0.0, f64::max)
        };
        match over {
            Some((t, load, lim, which, _)) => add.push(Outlier {
                id: t,
                attr: which,
                group: v[ks[0]].group.clone(),
                n: ks.len(),
                text: format!(
                    "{} of {} ({}) OVER, carried by {} members flagged for {attr}: {shown}",
                    kg(load),
                    kg(lim),
                    pct(load / lim.max(1e-9)),
                    ks.len()
                ),
                conf,
                fix: None,
            }),
            None => add.push(Outlier {
                id: p,
                attr: "set",
                group: v[ks[0]].group.clone(),
                n: ks.len(),
                text: format!(
                    "{} members share {attr}: {} ({shown}){}",
                    ks.len(),
                    v[ks[0]].text,
                    if all {
                        "; all of their kind here: looks deliberate"
                    } else {
                        ""
                    }
                ),
                conf,
                fix: None,
            }),
        }
        drop.extend(ks);
    }
    v.into_iter()
        .enumerate()
        .filter(|(k, _)| !drop.contains(k))
        .map(|x| x.1)
        .chain(add)
        .collect()
}

/// All things of an object flagged for the same attribute → the object, once.
fn collapse(cx: &Cx, v: Vec<Outlier>) -> Vec<Outlier> {
    let g = cx.g;
    let mut by: BTreeMap<(NodeId, &'static str), Vec<usize>> = BTreeMap::new();
    for (k, o) in v.iter().enumerate() {
        // Objects for every attribute; a stack or pile only for its move out of a room (its
        // members' masses stay theirs: an overload above them explains them).
        let unit = |p: NodeId| is_object(g, p) || (o.attr == "room" && is_cluster(g, p));
        if let Some(p) = g.node(o.id).parent.filter(|&p| unit(p)) {
            by.entry((p, o.attr)).or_default().push(k);
        }
    }
    let mut drop = BTreeSet::new();
    let mut add = Vec::new();
    for ((p, attr), ks) in by {
        if ks.len() == g.node(p).children.len() && !v.iter().any(|o| o.id == p && o.attr == attr) {
            let first = &v[ks[0]];
            add.push(Outlier {
                id: p,
                attr,
                group: first.group.clone(),
                n: first.n,
                text: format!("{} (all {} parts)", first.text, ks.len()),
                conf: ks.iter().map(|&k| v[k].conf).fold(0.0, f64::max),
                // The same move for every part is the object's move.
                fix: {
                    let by: Vec<Option<&str>> = ks
                        .iter()
                        .map(|&k| {
                            v[k].fix
                                .as_deref()
                                .filter(|f| f.starts_with("move ") && !f.contains(';'))
                                .and_then(|f| f.split_once(" by ").map(|x| x.1))
                        })
                        .collect();
                    match by.first() {
                        Some(Some(d)) if by.iter().all(|b| b == &Some(*d)) => {
                            Some(format!("move {} by {d}", cx.name(p)))
                        }
                        _ => None,
                    }
                },
            });
            drop.extend(ks);
        }
    }
    v.into_iter()
        .enumerate()
        .filter(|(k, _)| !drop.contains(k))
        .map(|x| x.1)
        .chain(add)
        .collect()
}

/// Sizes against peers (ratio and MAD) and absolute: under 1 cm in every dimension is a
/// unit error.
fn sizes(cx: &Cx, c: &mut Ctx, key: &str, v: &[NodeId]) {
    let g = cx.g;
    let n = v.len();
    let d: Vec<[f64; 3]> = v.iter().map(|&i| dims(g, i).unwrap_or([1e-9; 3])).collect();
    let vol: Vec<f64> = d
        .iter()
        .map(|x| (x[0].max(1e-9) * x[1].max(1e-9) * x[2].max(1e-9)).ln() / 3.0)
        .collect();
    let (med, mad) = robust(&vol);
    for (j, &i) in v.iter().enumerate() {
        let r = (vol[j] - med).exp();
        let peers = n >= 3;
        // Alone: under 1 cm in every dimension, or a movable thing over 30 m.
        let tiny =
            d[j][2] < 0.01 || (d[j][2] > 30.0 && g.node(i).params.role == Some(BodyKind::Dynamic));
        if (peers && !(1.0 / UNITS_RATIO..=UNITS_RATIO).contains(&r)) || (!peers && tiny) {
            if c.want("units") {
                let t = if peers {
                    format!("size x{} of its {n} peers: a length-unit error", trim(r, 3))
                } else {
                    format!("largest dimension {}: a length-unit error", len(d[j][2]))
                };
                let conf = if peers { confidence(n, 20.0) } else { 0.7 };
                c.push(i, "units", key, n, t, conf);
                // The unit factor that undoes it: the nearest of mm, cm, dm, inch (or their
                // inverses) to the peers' ratio; alone, the smallest power of ten that makes it
                // at least 0.1 m.
                let f = if peers {
                    let want = 1.0 / r;
                    [1000.0, 100.0, 10.0, 25.4, 0.1, 0.01, 0.001, 1.0 / 25.4]
                        .into_iter()
                        .min_by(|a: &f64, b: &f64| {
                            (a.ln() - want.ln())
                                .abs()
                                .total_cmp(&(b.ln() - want.ln()).abs())
                        })
                        .unwrap_or(1.0)
                } else {
                    if d[j][2] > 30.0 {
                        [0.1, 0.01, 0.001]
                            .into_iter()
                            .find(|f| d[j][2] * f <= 3.0)
                            .unwrap_or(0.001)
                    } else {
                        [10.0, 100.0, 1000.0]
                            .into_iter()
                            .find(|f| d[j][2] * f >= 0.1)
                            .unwrap_or(1000.0)
                    }
                };
                let sc = match same_part_scale(g, v, i) {
                    Some(x) if peers => x,
                    _ => g.node(i).params.scale * f,
                };
                c.fix(
                    i,
                    "units",
                    format!("set {} scale={}{}", cx.name(i), trim(sc, 4), reseat(cx, i)),
                );
            }
            continue;
        }
        if peers && c.want("size") {
            let zv = z(vol[j], med, mad, 0.01);
            if (vol[j] - med).abs() > 1.15f64.ln() && zv > 5.0 {
                let t = format!("size x{} of its {n} peers", trim(r, 3));
                c.push(i, "size", key, n, t, confidence(n, zv));
                let sc = same_part_scale(g, v, i).unwrap_or(g.node(i).params.scale / r);
                c.fix(
                    i,
                    "size",
                    format!("set {} scale={}{}", cx.name(i), trim(sc, 4), reseat(cx, i)),
                );
            }
        }
    }
}

/// `; put X on S` when X rests on S (a thing right below its bottom): a rescale pivots about
/// the part origin, and this keeps it seated.
fn reseat(cx: &Cx, i: NodeId) -> String {
    let g = cx.g;
    let Some((lo, hi)) = unit_up_bounds(cx, i) else {
        return String::new();
    };
    let below = cx.d.in_box(
        V3::new(lo.x, lo.y, lo.z - 0.05),
        V3::new(hi.x, hi.y, lo.z + 0.01),
    );
    below
        .into_iter()
        .filter(|&o| o != i && !g.contains(i, o))
        .filter_map(|o| cx.d.bounds(o).map(|b| (b.1.z, o)))
        .filter(|(z, _)| *z <= lo.z + 0.01)
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .map_or(String::new(), |(_, s)| {
            format!("; put {} on {}", cx.name(i), cx.name(s))
        })
}

/// The median scale of the peers made from the same part as `i` (two or more of them).
fn same_part_scale(g: &Graph, v: &[NodeId], i: NodeId) -> Option<f64> {
    let part = g.node(i).params.part?;
    let mut s: Vec<f64> = v
        .iter()
        .filter(|&&o| o != i && g.node(o).params.part == Some(part))
        .map(|&o| g.node(o).params.scale)
        .collect();
    (s.len() >= 2).then(|| median(&mut s))
}

/// Facing: the angle of a unit's local +y to the centre of the rest of its parent, against
/// its peers' (≥ 3 with an orientation); differing by more than 90° is an outlier.
/// Facing in a row: units of one kind under one parent (≥ 4, upright) of which all but one
/// share a heading (within 10°); the one turned more than 60° from it faces away.
fn row_heading(cx: &Cx, c: &mut Ctx, groups: &BTreeMap<String, Vec<NodeId>>) {
    let g = cx.g;
    for (key, v) in groups {
        let mut rows: BTreeMap<NodeId, Vec<(NodeId, f64)>> = BTreeMap::new();
        for &i in v {
            let (Some(p), Some(q)) = (g.node(i).parent, rotation(g, i)) else {
                continue;
            };
            let (t, f) = tilt_facing(cx, q);
            if t > 30f64.to_radians() || c.has(i, "room") {
                continue;
            }
            let u = cx.d.rules.to_up(f);
            rows.entry(p).or_default().push((i, u.y.atan2(u.x)));
        }
        for row in rows.values().filter(|r| r.len() >= 4) {
            // A row: the members' centres lie along one line (chairs around a table are not
            // a row).
            let cs: Vec<V3> = row
                .iter()
                .filter_map(|&(i, _)| centre(cx, i).map(|c| cx.d.rules.to_up(c)))
                .collect();
            let (lo, hi) = cs.iter().fold(
                (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
                |(l, h), c| (l.min(*c), h.max(*c)),
            );
            let along = (hi.x - lo.x).max(hi.y - lo.y);
            let across = {
                // Perpendicular spread about the line through the extreme members.
                let d = if hi.x - lo.x >= hi.y - lo.y {
                    V3::X
                } else {
                    V3::Y
                };
                let a = cs
                    .iter()
                    .min_by(|p, q| p.dot(d).total_cmp(&q.dot(d)))
                    .copied()
                    .unwrap_or(V3::ZERO);
                let b = cs
                    .iter()
                    .max_by(|p, q| p.dot(d).total_cmp(&q.dot(d)))
                    .copied()
                    .unwrap_or(V3::ZERO);
                let dir = V3::new(b.x - a.x, b.y - a.y, 0.0).normalize_or(d);
                let n = V3::new(-dir.y, dir.x, 0.0);
                cs.iter()
                    .map(|p| V3::new(p.x - a.x, p.y - a.y, 0.0).dot(n).abs())
                    .fold(0.0, f64::max)
            };
            if cs.len() != row.len() || across > 0.15 * along.max(1e-9) {
                continue;
            }
            let diff = |a: f64, b: f64| {
                let d = (a - b).rem_euclid(std::f64::consts::TAU);
                d.min(std::f64::consts::TAU - d)
            };
            for (k, &(i, y)) in row.iter().enumerate() {
                let rest: Vec<f64> = row
                    .iter()
                    .enumerate()
                    .filter(|(j, _)| *j != k)
                    .map(|(_, x)| x.1)
                    .collect();
                let common = rest[0];
                if rest.iter().any(|&r| diff(r, common) > 10f64.to_radians()) {
                    continue;
                }
                let d = diff(y, common);
                if d > 60f64.to_radians() && !c.has(i, "facing") {
                    let mut ang = (common - y).to_degrees();
                    if ang > 180.0 {
                        ang -= 360.0;
                    } else if ang < -180.0 {
                        ang += 360.0;
                    }
                    let t = format!(
                        "turned {}deg from the heading its {} row-mates share (turn it by \
                         {}deg about up; no turn statement yet)",
                        trim(d.to_degrees(), 0),
                        rest.len(),
                        trim(ang, 0)
                    );
                    c.push(i, "facing", key, row.len(), t, confidence(rest.len(), 20.0));
                }
            }
        }
    }
}

fn facing(cx: &Cx, c: &mut Ctx, groups: &BTreeMap<String, Vec<NodeId>>) {
    let g = cx.g;
    let up = cx.d.rules.from_up(V3::Z);
    // Things of each parent, widest first (computed once per parent).
    let mut wide: BTreeMap<NodeId, Vec<(f64, NodeId)>> = BTreeMap::new();
    for (key, v) in groups {
        if v.len() < 3 {
            continue;
        }
        let ang: Vec<Option<(f64, f64)>> = v
            .iter()
            .map(|&i| {
                let q = rotation(g, i)?;
                let (t, f) = tilt_facing(cx, q);
                if t > 30f64.to_radians() {
                    return None;
                }
                // The partner: the widest other thing of the parent arrangement (a desk's
                // top).
                let p = g.node(i).parent?;
                if c.has(i, "room") || g.node(i).children.iter().any(|&x| c.has(x, "room")) {
                    return None;
                }
                // A room is not an arrangement: units directly in a room have no partner.
                if is_room(cx, p) {
                    return None;
                }
                let partner = {
                    let widest = wide.entry(p).or_insert_with(|| {
                        let mut w: Vec<(f64, NodeId)> = shape::things_of(g, p)
                            .into_iter()
                            .filter_map(|o| {
                                let (a, b) = cx.d.bounds(o)?;
                                Some(((b.x - a.x) * (b.y - a.y), o))
                            })
                            .collect();
                        w.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
                        w
                    });
                    widest
                        .iter()
                        .find(|(_, o)| *o != i && !g.contains(i, *o))?
                        .1
                };
                // A unit faces only a partner larger than itself (a chair its desk, not a
                // table its chair).
                let area =
                    |o: NodeId| unit_up_bounds(cx, o).map(|(a, b)| (b.x - a.x) * (b.y - a.y));
                if area(partner)? <= area(i)? {
                    return None;
                }
                let to = centre(cx, partner)? - centre(cx, i)?;
                let toh = to - up * to.dot(up);
                // Only a unit standing clearly off that centre has a direction to face.
                let (lo, hi) = unit_up_bounds(cx, i)?;
                let half = 0.5 * ((hi.x - lo.x).powi(2) + (hi.y - lo.y).powi(2)).sqrt();
                if toh.length() < half.max(0.3) {
                    return None;
                }
                let dist = toh.length();
                let toh = toh.normalize_or(V3::ZERO);
                (f.length() > 0.5 && toh.length() > 0.5)
                    .then(|| (f.dot(toh).clamp(-1.0, 1.0).acos(), dist))
            })
            .collect();
        // Facing is judged only where a unit stands at its usual distance from its partner: a
        // unit moved away is displaced, and its angle to the partner says nothing about turning.
        let d: Vec<f64> = ang.iter().flatten().map(|x| x.1).collect();
        let (dmed, dmad) = robust(&d);
        let ang: Vec<Option<f64>> = ang
            .iter()
            .map(|x| {
                x.filter(|x| (x.1 - dmed).abs() <= 0.5f64.max(3.0 * 1.4826 * dmad))
                    .map(|x| x.0)
            })
            .collect();
        let known: Vec<f64> = ang.iter().flatten().copied().collect();
        if known.len() < 3 {
            continue;
        }
        let (med, mad) = robust(&known);
        // Peers that do not agree on a direction have none to depart from.
        if 1.4826 * mad > 20f64.to_radians() {
            continue;
        }
        // Distinct yaws (5° bins) of the group: a kind all authored at one yaw has no facing
        // (its angle to the partner is its position, not its orientation).
        let yaws: Vec<i64> = v
            .iter()
            .map(|&i| {
                rotation(g, i).map_or(i64::MIN, |q| {
                    let (_, f) = tilt_facing(cx, q);
                    let u = cx.d.rules.to_up(f);
                    (u.y.atan2(u.x).to_degrees() / 5.0).round() as i64
                })
            })
            .collect();
        let mut bins: BTreeMap<i64, usize> = BTreeMap::new();
        for y in &yaws {
            *bins.entry(*y).or_insert(0) += 1;
        }
        for (j, &i) in v.iter().enumerate() {
            // Distinct yaws among the others.
            let others = bins.len() - usize::from(bins[&yaws[j]] == 1);
            if others < 2 {
                continue;
            }
            if let Some(a) = ang[j] {
                if (a - med).abs() > 90f64.to_radians() {
                    let t = format!(
                        "faces {}deg from the centre of its {} ({} peers {}deg)",
                        trim(a.to_degrees(), 0),
                        g.node(i).parent.map_or(String::new(), |p| cx.name(p)),
                        known.len(),
                        trim(med.to_degrees(), 0)
                    );
                    c.push(i, "facing", key, v.len(), t, confidence(known.len(), 20.0));
                }
            }
        }
    }
}

/// Rows of one kind under one parent: a gap of about two pitches that nothing else fills (a
/// column-sized thing at the gap's middle fills it).
fn spacing(cx: &Cx, c: &mut Ctx, groups: &BTreeMap<String, Vec<NodeId>>) {
    let g = cx.g;
    for (key, v) in groups {
        let mut by_parent: BTreeMap<NodeId, Vec<NodeId>> = BTreeMap::new();
        for &i in v {
            if let Some(p) = g.node(i).parent {
                by_parent.entry(p).or_default().push(i);
            }
        }
        for row in by_parent.values().filter(|r| r.len() >= 4) {
            let cs: Vec<(NodeId, V3)> = row
                .iter()
                .filter_map(|&i| centre(cx, i).map(|c| (i, c)))
                .collect();
            let (lo, hi) = cs.iter().fold(
                (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
                |(l, h), c| (l.min(c.1), h.max(c.1)),
            );
            let span = hi - lo;
            let k = (0..3)
                .max_by(|&a, &b| span[a].total_cmp(&span[b]))
                .unwrap_or(0);
            let mut s = cs.clone();
            s.sort_by(|a, b| a.1[k].total_cmp(&b.1[k]));
            let gaps: Vec<f64> = s.windows(2).map(|w| w[1].1[k] - w[0].1[k]).collect();
            let pitch = median(&mut gaps.clone());
            if pitch <= 1e-4 || (0..3).any(|j| j != k && span[j] > 0.5 * pitch) {
                continue;
            }
            for (j, gp) in gaps.iter().enumerate() {
                // One to three members missing: a gap of about 2, 3 or 4 pitches.
                let r = gp / pitch;
                if !(1.6..4.4).contains(&r) || (r - r.round()).abs() > 0.4 {
                    continue;
                }
                // Only a regular row misses members: its other gaps within 10 % of the pitch,
                // or within four robust deviations where the row is laid by hand.
                let rel: Vec<f64> = gaps
                    .iter()
                    .enumerate()
                    .filter(|(o, _)| *o != j)
                    .map(|(_, x)| x / pitch)
                    .collect();
                let tol = 0.1f64.max(4.0 * 1.4826 * robust(&rel).1);
                let regular = rel.iter().all(|x| (x - 1.0).abs() <= tol) && r - 1.0 > 2.0 * tol;
                if !regular {
                    continue;
                }
                // Something else standing in the gap (a column) fills it.
                let m = cx.d.rules.to_up((s[j].1 + s[j + 1].1) * 0.5);
                let h = V3::splat(0.25 * pitch);
                // A filler is column-sized: wider than half a pitch, narrower than three.
                let filled = cx.d.in_box(m - h, m + h).into_iter().any(|x| {
                    !row.iter().any(|&m| m == x || g.contains(m, x))
                        && cx.d.bounds(x).is_some_and(|(a, b)| {
                            let w = (b.x - a.x).max(b.y - a.y);
                            w > 0.25 * pitch && w < 3.0 * pitch
                        })
                });
                if filled {
                    continue;
                }
                let t = format!(
                    "gap of {} pitches after it in a row of {} (pitch {})",
                    trim(r, 2),
                    row.len(),
                    len(pitch)
                );
                let sep = if (r - r.round()).abs() < 0.15 {
                    20.0
                } else {
                    8.0
                };
                c.push(
                    s[j].0,
                    "spacing",
                    key,
                    row.len(),
                    t,
                    confidence(row.len(), sep),
                );
                // The missing member: a copy of its neighbour at the gap's middle, named by
                // the number between its neighbours where that is free.
                let q = s[j].0;
                let p = g.node(q).parent.unwrap_or(g.root);
                if r.round() == 2.0 && unrotated_above(g, q) {
                    let num = |id: NodeId| -> Option<u64> {
                        let nm = &g.node(id).name;
                        let d: String = nm.chars().rev().take_while(char::is_ascii_digit).collect();
                        d.chars().rev().collect::<String>().parse().ok()
                    };
                    let base = &g.node(q).name;
                    let stem = base.trim_end_matches(|ch: char| ch.is_ascii_digit());
                    let name = match (num(q), num(s[j + 1].0)) {
                        (Some(a), Some(b))
                            if b == a + 2 && g.child(p, &format!("{stem}{}", a + 1)).is_none() =>
                        {
                            format!("{stem}{}", a + 1)
                        }
                        _ => g.free_name(p, base),
                    };
                    let mid = (s[j].1 + s[j + 1].1) * 0.5;
                    let at = g.node(q).params.pose.translation + (mid - s[j].1);
                    c.fix(
                        q,
                        "spacing",
                        format!("make {name} like {} at {}", cx.name(q), vec_txt(at)),
                    );
                }
            }
        }
    }
}

/// Room containment and room type of each top-level kind.
fn rooms(cx: &Cx, c: &mut Ctx, things: &[NodeId]) {
    let g = cx.g;
    let mut kind_types: BTreeMap<String, BTreeMap<NodeId, String>> = BTreeMap::new();
    for &i in things {
        let Some((r, floor)) = room_of(cx, i) else {
            continue;
        };
        let t = room_type(cx, r);
        // The top-level unit inside the room votes, once per unit.
        let top = g
            .ancestors(i)
            .into_iter()
            .take_while(|&a| a != r)
            .last()
            .unwrap_or(i);
        kind_types
            .entry(kind_key(&g.node(top).name))
            .or_default()
            .insert(top, t);
        if c.want("room") {
            let _ = floor;
            // Judged in the room's own frame (a turned wing is square there).
            if let (Some((yaw, flo, fhi)), Some(ce)) = (room_frame(cx, r), centre(cx, i)) {
                let u = to_frame(cx.d.rules.to_up(ce), yaw);
                let dx = (flo.x - u.x).max(u.x - fhi.x).max(0.0);
                let dy = (flo.y - u.y).max(u.y - fhi.y).max(0.0);
                let d = (dx * dx + dy * dy).sqrt();
                if d > 0.05 {
                    let t = format!("{} outside the floor of its room {}", len(d), cx.name(r));
                    let conf = if d > 0.3 { 0.95 } else { 0.75 };
                    c.push(i, "room", &kind_key(&g.node(r).name), 1, t, conf);
                    // Back inside the floor, its half size plus a margin from the edge (the
                    // whole object when it is a part of one, so its parts move together).
                    // (a stack or pile moves as one too).
                    let unit = g.node(i).parent.filter(|&p| is_cluster(g, p)).unwrap_or(i);
                    if let Some((lo, hi)) = unit_up_bounds(cx, unit) {
                        let uc = (lo + hi) * 0.5;
                        let u = to_frame(uc, yaw);
                        let half = (hi - lo) * 0.5;
                        let cl = |x: f64, a: f64, b: f64, m: f64| {
                            if b - a > 2.0 * m {
                                x.clamp(a + m, b - m)
                            } else {
                                0.5 * (a + b)
                            }
                        };
                        // The nearest free spot: growing margins from the floor's edge; free =
                        // nothing in the box but the floor and the unit itself.
                        let free = |to: V3| {
                            let d = from_frame(to, yaw) - uc;
                            cx.d.in_box(lo + d + V3::splat(0.002), hi + d - V3::splat(0.002))
                                .into_iter()
                                .all(|o| g.contains(unit, o) || floor_like(cx, o))
                        };
                        let r_ = half.x.max(half.y);
                        let spot = [0.05, 0.2, 0.4, 0.7, 1.0, 1.5].into_iter().find_map(|m| {
                            let to = V3::new(
                                cl(u.x, flo.x, fhi.x, r_ + m),
                                cl(u.y, flo.y, fhi.y, r_ + m),
                                u.z,
                            );
                            free(to).then_some(from_frame(to, yaw))
                        });
                        let u = uc;
                        if let Some(to) = spot {
                            let dw = cx.d.rules.from_up(to - u);
                            c.fix(i, "room", format!("move {} by {}", cx.name(i), vec_txt(dw)));
                        }
                    }
                }
            }
        }
    }
    if !c.want("roomtype") {
        return;
    }
    swaps(cx, c, things);
    for (kind, objs) in kind_types {
        let n = objs.len();
        if n < 3 {
            continue;
        }
        let mut cnt: BTreeMap<&str, usize> = BTreeMap::new();
        for t in objs.values() {
            *cnt.entry(t.as_str()).or_insert(0) += 1;
        }
        let Some((maj, m)) = cnt
            .iter()
            .max_by(|a, b| a.1.cmp(b.1))
            .map(|(a, b)| (a.to_string(), *b))
        else {
            continue;
        };
        if m < 2 || m == n || 2 * m < n {
            continue;
        }
        // A rare type for the kind (one, or at most 5 % of the kind) where most stand in one
        // type.
        let rare = |k: usize| k == 1 || (k as f64) <= 0.05 * n as f64;
        for (o, t) in &objs {
            if t != &maj && rare(cnt[t.as_str()]) {
                // Strong evidence (≥ 10 of the kind, ≥ 90 % in one type) has its own fitted
                // rate; a negative confidence is final.
                let strong = n >= 10 && m as f64 >= 0.9 * n as f64;
                let conf = -calibrated(if strong { "roomtype+" } else { "roomtype" });
                let txt = format!("a {kind} in a {t}; {m} of {n} are in a {maj}");
                c.push(*o, "roomtype", &kind, n, txt, conf);
            }
        }
    }
}

/// Two kinds and two room types, each pair sorted.
type SwapKey = (String, String, String, String);

/// Two fixtures swapped between rooms of different types: kind K1 stands in room R1 (type T1)
/// and in no other room of T1, but in another room of type T2; kind K2 stands in R2 (type T2)
/// and in no other room of T2, but in another room of T1. Both halves must hold (each type
/// needs another room to compare with).
fn swaps(cx: &Cx, c: &mut Ctx, things: &[NodeId]) {
    let g = cx.g;
    // Room → (type, top-level unit per kind).
    let mut rooms: BTreeMap<NodeId, (String, BTreeMap<String, NodeId>)> = BTreeMap::new();
    for &i in things {
        let Some((r, _)) = room_of(cx, i) else {
            continue;
        };
        let top = g
            .ancestors(i)
            .into_iter()
            .take_while(|&a| a != r)
            .last()
            .unwrap_or(i);
        if structure(cx, top) || g.node(top).params.role == Some(BodyKind::Static) {
            continue;
        }
        let t = room_type(cx, r);
        rooms
            .entry(r)
            .or_insert_with(|| (t, BTreeMap::new()))
            .1
            .entry(kind_key(&g.node(top).name))
            .or_insert(top);
    }
    // K stands in R and in no other room of R's type, and in some room of type `other`.
    let odd = |r: NodeId, k: &str, other: &str| {
        let (t, _) = &rooms[&r];
        let peers: Vec<&NodeId> = rooms
            .keys()
            .filter(|&&x| x != r && rooms[&x].0 == *t)
            .collect();
        !peers.is_empty()
            && peers.iter().all(|x| !rooms[*x].1.contains_key(k))
            && rooms
                .iter()
                .any(|(&x, (tt, ks))| x != r && tt == other && ks.contains_key(k))
    };
    let ids: Vec<NodeId> = rooms.keys().copied().collect();
    // Readings of one swap (the same two kinds and room types) share its confidence: with two
    // rooms per type, "these two were swapped" and "the other two were" fit equally well.
    let mut found: BTreeMap<SwapKey, Vec<(NodeId, NodeId)>> = BTreeMap::new();
    for (a, &r1) in ids.iter().enumerate() {
        for &r2 in &ids[a + 1..] {
            let (t1, k1s) = &rooms[&r1];
            let (t2, k2s) = &rooms[&r2];
            if t1 == t2 {
                continue;
            }
            for (k1, &u1) in k1s {
                if !odd(r1, k1, t2) {
                    continue;
                }
                for (k2, &u2) in k2s {
                    if k2 != k1 && odd(r2, k2, t1) {
                        // The same two kinds between the same two types, either way round.
                        let mut ks = [k1.clone(), k2.clone()];
                        ks.sort();
                        let mut ts = [t1.clone(), t2.clone()];
                        ts.sort();
                        let [a1, a2] = ks;
                        let [b1, b2] = ts;
                        found.entry((a1, b1, a2, b2)).or_default().push((u1, u2));
                    }
                }
            }
        }
    }
    for ((k1, t1, k2, t2), readings) in found {
        let conf = 0.5 / readings.len() as f64;
        for (u1, u2) in &readings {
            let t = format!(
                "swapped: {k1} and {k2} between a {t1} and a {t2} (other rooms of each type hold the other){}",
                if readings.len() > 1 {
                    format!("; one of {} equally fitting readings", readings.len())
                } else {
                    String::new()
                }
            );
            c.push(*u1, "swap", &k1, 2, t.clone(), conf);
            c.push(*u2, "swap", &k2, 2, t, conf);
        }
    }
}

/// Mirrored pairs (`x_l` / `x_r` under one parent): the pairs' common mirror plane is the
/// median of their midpoints along the horizontal axis they differ most on; a pair off that
/// plane, unequal along it, at unequal heights, or not mirrored in yaw, is an outlier.
fn mirror(cx: &Cx, c: &mut Ctx, groups: &BTreeMap<String, Vec<NodeId>>) {
    let g = cx.g;
    let mut pairs: BTreeMap<(NodeId, String), (Option<NodeId>, Option<NodeId>)> = BTreeMap::new();
    for v in groups.values() {
        for &i in v {
            let name = &g.node(i).name;
            let Some(p) = g.node(i).parent else { continue };
            match side_of(name) {
                Some((b, true)) => pairs.entry((p, b.to_lowercase())).or_default().0 = Some(i),
                Some((b, false)) => pairs.entry((p, b.to_lowercase())).or_default().1 = Some(i),
                None => {}
            }
        }
    }
    // Coordinates in the frame of the pair's room (a turned wing is square there).
    let mut by_parent: BTreeMap<NodeId, Vec<(NodeId, NodeId, V3, V3)>> = BTreeMap::new();
    let mut frame_yaw: BTreeMap<NodeId, f64> = BTreeMap::new();
    for ((p, _), (a, b)) in &pairs {
        let (Some(a), Some(b)) = (*a, *b) else {
            continue;
        };
        let (Some(ca), Some(cb)) = (centre(cx, a), centre(cx, b)) else {
            continue;
        };
        let fy = *frame_yaw.entry(*p).or_insert_with(|| {
            // The frame: the members' common heading (mod 90°) where all paired members of
            // the parent agree within 5° (furniture turned with its building on an unturned
            // floor); else the room's frame.
            let q90 = std::f64::consts::FRAC_PI_2;
            let heads: Vec<f64> = pairs
                .iter()
                .filter(|((pp, _), _)| pp == p)
                .flat_map(|(_, (x, y))| [*x, *y])
                .flatten()
                .filter_map(|m| rotation(g, m))
                .map(|q| {
                    let u = cx.d.rules.to_up(tilt_facing(cx, q).1);
                    (u.y.atan2(u.x) + q90 / 2.0).rem_euclid(q90) - q90 / 2.0
                })
                .collect();
            let agree = heads.len() >= 2
                && heads.iter().all(|h| {
                    let d = (h - heads[0]).abs();
                    d.min(q90 - d) < 5f64.to_radians()
                });
            if agree {
                heads[0]
            } else {
                room_of(cx, a)
                    .and_then(|(r, _)| room_frame(cx, r))
                    .map_or(0.0, |f| f.0)
            }
        });
        by_parent.entry(*p).or_default().push((
            a,
            b,
            to_frame(cx.d.rules.to_up(ca), fy),
            to_frame(cx.d.rules.to_up(cb), fy),
        ));
    }
    let yaw = |id: NodeId, fy: f64| {
        let q = rotation(g, id).unwrap_or(g.node(id).params.pose.rotation);
        let (_, fh) = tilt_facing(cx, q);
        let u = cx.d.rules.to_up(fh);
        u.y.atan2(u.x) - fy
    };
    // One pair alone defines its own plane: only its offset along the plane, its heights and
    // its yaw can be judged.
    for (par, full) in &by_parent {
        if full.is_empty() {
            continue;
        }
        let fy = frame_yaw.get(par).copied().unwrap_or(0.0);
        let spread = |p: usize| {
            median(
                &mut full
                    .iter()
                    .map(|f| (f.2[p] - f.3[p]).abs())
                    .collect::<Vec<_>>(),
            )
        };
        let ax = if spread(0) >= spread(1) { 0 } else { 1 };
        let other = 1 - ax;
        // The plane: the median of the pairs' midpoints and of the centres of the unpaired
        // things between them (a bed between its night stands); with two pairs the midpoints
        // alone cannot tell which pair strays.
        let paired: BTreeSet<NodeId> = full.iter().flat_map(|f| [f.0, f.1]).collect();
        let (lo_ax, hi_ax) = full.iter().fold((f64::MAX, f64::MIN), |a, f| {
            (a.0.min(f.2[ax].min(f.3[ax])), a.1.max(f.2[ax].max(f.3[ax])))
        });
        let mut mids: Vec<f64> = full.iter().map(|f| 0.5 * (f.2[ax] + f.3[ax])).collect();
        for &o in &g.node(*par).children {
            if paired.contains(&o) || side_of(&g.node(o).name).is_some() {
                continue;
            }
            if let Some(co) = centre(cx, o) {
                let x = to_frame(cx.d.rules.to_up(co), fy)[ax];
                if x > lo_ax && x < hi_ax {
                    mids.push(x);
                }
            }
        }
        let plane = median(&mut mids);
        let dev: Vec<f64> = full
            .iter()
            .map(|f| {
                let off = (0.5 * (f.2[ax] + f.3[ax]) - plane).abs();
                let along = (f.2[other] - f.3[other]).abs();
                let height = (f.2.z - f.3.z).abs();
                off.max(along).max(height)
            })
            .collect();
        for (k, f) in full.iter().enumerate() {
            // Tolerance from the other pairs only (leave one out: with two or three pairs the
            // outlier would widen its own band).
            let rest: Vec<f64> = dev
                .iter()
                .enumerate()
                .filter(|(j, _)| *j != k)
                .map(|x| *x.1)
                .collect();
            let mad = if rest.is_empty() {
                0.0
            } else {
                robust(&rest).1
            };
            let spread = if rest.is_empty() {
                0.0
            } else {
                rest.iter().copied().fold(0.0, f64::max)
            };
            let tol = 0.04f64.max(4.0 * 1.4826 * mad).max(spread);
            let ya = yaw(f.0, fy);
            // Reflection across a plane normal to axis `ax` maps a direction angle θ to
            // π − θ (normal x) or −θ (normal y); a half turn is the same box.
            let want = if ax == 0 {
                std::f64::consts::PI - ya
            } else {
                -ya
            };
            let d = (yaw(f.1, fy) - want).rem_euclid(std::f64::consts::PI);
            let dyaw = d.min(std::f64::consts::PI - d);
            // A member turned or moved by its own defect explains the broken pair; a member
            // with a size or unit error keeps its base, so only its height is not compared.
            let has = |a: &str| [f.0, f.1].iter().any(|&m| c.has(m, a));
            let explained = has("tilt") || has("room") || has("reach");
            let dev_k = if has("size") || has("units") {
                let off = (0.5 * (f.2[ax] + f.3[ax]) - plane).abs();
                off.max((f.2[other] - f.3[other]).abs())
            } else {
                dev[k]
            };
            if !explained && (dev_k > tol || dyaw > 10f64.to_radians()) {
                let t = format!(
                    "pair {} / {} is off the mirror of {} other pairs by {} and {}deg in yaw",
                    cx.name(f.0),
                    cx.name(f.1),
                    full.len() - 1,
                    len(dev_k),
                    trim(dyaw.to_degrees(), 0)
                );
                let conf = confidence(full.len(), 8.0);
                c.push(f.1, "mirror", &group_key(g, f.1), full.len(), t, conf);
                // With other pairs to set the plane, move the member that strays from their
                // half-span onto the mirror image of its partner.
                if full.len() >= 2 && dev_k > tol {
                    let mut half: Vec<f64> = full
                        .iter()
                        .enumerate()
                        .filter(|(j, _)| *j != k)
                        .flat_map(|(_, o)| [(o.2[ax] - plane).abs(), (o.3[ax] - plane).abs()])
                        .collect();
                    let m = median(&mut half);
                    let (mv, _, cm, ck) = if ((f.2[ax] - plane).abs() - m).abs()
                        > ((f.3[ax] - plane).abs() - m).abs()
                    {
                        (f.0, f.1, f.2, f.3)
                    } else {
                        (f.1, f.0, f.3, f.2)
                    };
                    let mut to = ck;
                    to[ax] = 2.0 * plane - ck[ax];
                    let dw = cx.d.rules.from_up(from_frame(to, fy) - from_frame(cm, fy));
                    c.fix(
                        f.1,
                        "mirror",
                        format!("move {} by {}", cx.name(mv), vec_txt(dw)),
                    );
                }
            }
        }
    }
}

/// A copy named after its original: `jar_2_copy`, `jar_2 copy`, `Copy of jar_2`.
fn copy_name(a: &str, b: &str) -> bool {
    let (a, b) = (a.to_lowercase(), b.to_lowercase());
    let (short, long) = if a.len() <= b.len() { (a, b) } else { (b, a) };
    long != short && long.contains(&short) && long.contains("copy")
}

/// Two things of one kind with the same extents (within 2 mm) whose centres lie within 5 mm
/// of each other (a copy left in place, perhaps nudged); things under 5 mm are not compared.
fn duplicates(cx: &Cx, c: &mut Ctx, things: &[NodeId]) {
    let g = cx.g;
    const CELL: f64 = 0.01;
    let mut grid: BTreeMap<[i64; 3], Vec<(NodeId, V3, V3)>> = BTreeMap::new();
    for &i in things {
        let Some((lo, hi)) = shape::world_bounds(cx.d, i) else {
            continue;
        };
        let ext = hi - lo;
        if ext.min_element() < 0.005 {
            continue;
        }
        let ctr = (lo + hi) * 0.5;
        let cell = |v: V3| {
            [
                (v.x / CELL).floor() as i64,
                (v.y / CELL).floor() as i64,
                (v.z / CELL).floor() as i64,
            ]
        };
        let k = cell(ctr);
        // The name's stem: `Chair.004.001` (a copy's name) is a chair like `Chair.004`.
        let stem = |o: NodeId| {
            let k = kind_key(&g.node(o).name);
            k.trim_end_matches(['#', '.', '_', ' ']).to_string()
        };
        let kind = stem(i);
        let mut first = None;
        'near: for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    for &(o, oc, oe) in grid
                        .get(&[k[0] + dx, k[1] + dy, k[2] + dz])
                        .into_iter()
                        .flatten()
                    {
                        if (oc - ctr).length() <= 0.005
                            && (oe - ext).abs().max_element() <= 0.002
                            && (stem(o) == kind || copy_name(&g.node(o).name, &g.node(i).name))
                            && !g.contains(o, i)
                            && !g.contains(i, o)
                        {
                            first = Some(o);
                            break 'near;
                        }
                    }
                }
            }
        }
        if let Some(first) = first {
            let t = format!("same shape and place as {}", cx.name(first));
            c.push(
                i,
                "duplicate",
                &group_key(g, i),
                2,
                t,
                calibrated("duplicate"),
            );
            c.fix(i, "duplicate", format!("drop {}", cx.name(i)));
        } else {
            grid.entry(k).or_default().push((i, ctr, ext));
        }
    }
}

/// Reply lines for `ask outliers`.
pub fn outlier_lines(cx: &Cx, v: &[Outlier], groups: usize, things: usize) -> Vec<String> {
    let mut l = vec![format!(
        "outliers: {} in {things} things ({groups} peer groups); highest confidence first",
        v.len()
    )];
    for o in v {
        let fix = o
            .fix
            .as_ref()
            .map_or(String::new(), |f| format!(" -> world {f}"));
        l.push(format!(
            "{} {}: {} [{} n={}]{fix} conf {}",
            cx.name(o.id),
            o.attr,
            o.text,
            o.group,
            o.n,
            trim(o.conf, 2)
        ));
    }
    l
}

pub fn parse_attrs(s: Option<&str>) -> Vec<&'static str> {
    match s {
        None => ATTRS[..DEFAULT].to_vec(),
        Some("all") => ATTRS.to_vec(),
        Some(list) => ATTRS
            .iter()
            .copied()
            .filter(|a| list.split(',').any(|x| x == *a))
            .collect(),
    }
}

/// Targets named by a text value: one path, or a JSON list of paths.
fn targets(g: &Graph, t: &str) -> Vec<NodeId> {
    let list: Vec<String> =
        serde_json::from_str::<Vec<String>>(t).unwrap_or_else(|_| vec![t.to_string()]);
    list.iter().filter_map(|p| g.resolve(p).ok()).collect()
}

/// Attachments declared in texts (`fixed_to`, `hangs_from`, `mounted_on`, `connects`): the
/// exact gap from the thing to each target.
pub fn attachments(cx: &mut Cx, ids: &[NodeId]) -> Vec<(NodeId, &'static str, NodeId, f64)> {
    let mut v = Vec::new();
    for &i in ids {
        for key in ["fixed_to", "hangs_from", "mounted_on", "connects"] {
            let Some(t) = cx.g.node(i).params.text.get(key).cloned() else {
                continue;
            };
            for tid in targets(cx.g, &t) {
                let mut d = f64::INFINITY;
                for tt in shape::things_of(cx.g, tid) {
                    let mut geo = cx.geo();
                    if let (Some(a), Some(b)) = (geo.solid(i), geo.solid(tt)) {
                        d = d.min(shape::sep(&a, &b).dist);
                    }
                }
                if d.is_finite() {
                    v.push((i, key, tid, d));
                }
            }
        }
    }
    v
}

/// A rated thing: the load on it, its limit, which limit, and the largest single contributor.
pub type Load = (NodeId, f64, f64, &'static str, Option<(NodeId, f64)>);

/// Transitive load resting on each thing with a declared limit ([`load_limit`]):
/// for every dynamic thing above it, the share of its weight its load path delivers there.
/// The largest single contributor comes with it.
pub fn loads(cx: &mut Cx, ids: &[NodeId]) -> Vec<Load> {
    let mut v = Vec::new();
    for &t in ids {
        let Some((limit, which, _)) = load_limit(cx.g, t) else {
            continue;
        };
        let Some((lo, hi)) = cx.d.bounds(t) else {
            continue;
        };
        let above = cx.d.in_box(lo, V3::new(hi.x, hi.y, hi.z + 3.0));
        let mut load = 0.0;
        let mut top: Option<(NodeId, f64)> = None;
        for x in above {
            if x == t || cx.g.node(x).params.role != Some(BodyKind::Dynamic) {
                continue;
            }
            let mut geo = cx.geo();
            let (steps, _, _) = relate::load_path(&mut geo, x, 0.0);
            let k = steps
                .iter()
                .filter(|s| s.node == t && s.depth > 0)
                .map(|s| s.kg)
                .sum::<f64>();
            load += k;
            if k > 0.0 && top.is_none_or(|b| k > b.1) {
                top = Some((x, k));
            }
        }
        v.push((t, load, limit, which, top));
    }
    v
}

/// A way into a room: passable width and height, the thing that bounds it (a leaf or a wall
/// beside the gap), and how it was found.
#[derive(Clone, Debug)]
pub struct Opening {
    pub width: f64,
    pub height: f64,
    pub at: NodeId,
    pub how: &'static str,
}

/// Openings of a room found from geometry alone: wall slabs (static, ≥ 1.5 m tall, < 0.35 m
/// thick) near the room's floor, grouped by the line they stand on; a gap ≥ 0.4 m between two
/// collinear walls is an opening. A thinner slab standing in the gap and lower than the walls
/// is a leaf: the passable width is its length. A slab above the gap (a lintel) sets the
/// height; else the leaf's or the walls' height. Names play no part.
pub fn openings(cx: &Cx, room: NodeId) -> Vec<Opening> {
    let g = cx.g;
    let (_, floor) = match room_of_node(cx, room) {
        Some(x) => x,
        None => return Vec::new(),
    };
    let Some((flo, fhi)) = floor else {
        return Vec::new();
    };
    let pad = V3::new(0.4, 0.4, 0.0);
    let near = cx.d.in_box(
        V3::new(flo.x, flo.y, fhi.z) - pad,
        V3::new(fhi.x, fhi.y, fhi.z + 3.0) + pad,
    );
    // (thin axis, line coordinate, lo, hi along the line, bottom, top, id)
    let mut slabs: Vec<(usize, f64, f64, f64, f64, f64, NodeId)> = Vec::new();
    for x in near {
        if g.node(x).params.role == Some(BodyKind::Dynamic) {
            continue;
        }
        let Some((lo, hi)) = cx.d.bounds(x) else {
            continue;
        };
        let e = hi - lo;
        let a = if e.x <= e.y { 0 } else { 1 };
        let l = 1 - a;
        if e[a] < 0.35 && e[l] > 0.1 && e[l] > 2.0 * e[a] {
            slabs.push((
                a,
                0.5 * (lo[a] + hi[a]),
                lo[l],
                hi[l],
                lo.z - fhi.z,
                hi.z - fhi.z,
                x,
            ));
        }
    }
    slabs.sort_by(|p, q| p.0.cmp(&q.0).then(p.1.total_cmp(&q.1)));
    let mut out = Vec::new();
    let mut k = 0;
    while k < slabs.len() {
        // One line: same thin axis, coordinates within 0.15 m.
        let mut j = k + 1;
        while j < slabs.len() && slabs[j].0 == slabs[k].0 && slabs[j].1 - slabs[j - 1].1 < 0.15 {
            j += 1;
        }
        let line = &slabs[k..j];
        k = j;
        let top = line.iter().map(|s| s.5).fold(0.0, f64::max);
        let walls: Vec<_> = line
            .iter()
            .filter(|s| s.4 < 0.3 && s.5 > top - 0.3 && s.5 > 1.5)
            .collect();
        let leaves: Vec<_> = line
            .iter()
            .filter(|s| s.4 < 0.3 && s.5 <= top - 0.3 && s.5 > 1.5)
            .collect();
        let lintels: Vec<_> = line.iter().filter(|s| s.4 >= 1.5).collect();
        let mut iv: Vec<(f64, f64, NodeId)> = walls.iter().map(|s| (s.2, s.3, s.6)).collect();
        iv.sort_by(|p, q| p.0.total_cmp(&q.0));
        let mut merged: Vec<(f64, f64, NodeId)> = Vec::new();
        for w in iv {
            match merged.last_mut() {
                Some(m) if w.0 <= m.1 + 0.01 => m.1 = m.1.max(w.1),
                _ => merged.push(w),
            }
        }
        for pair in merged.windows(2) {
            let (g0, g1) = (pair[0].1, pair[1].0);
            if g1 - g0 < 0.4 {
                continue;
            }
            let inside = |a: f64, b: f64| a >= g0 - 0.05 && b <= g1 + 0.05;
            let leaf = leaves
                .iter()
                .filter(|s| inside(s.2, s.3))
                .max_by(|p, q| (p.3 - p.2).total_cmp(&(q.3 - q.2)));
            let lintel = lintels
                .iter()
                .filter(|s| s.2 < g1 && s.3 > g0)
                .map(|s| s.4)
                .fold(f64::INFINITY, f64::min);
            let (width, at, h0) = match leaf {
                Some(s) => ((s.3 - s.2).min(g1 - g0), s.6, s.5),
                None => (g1 - g0, pair[0].2, top),
            };
            out.push(Opening {
                width,
                height: lintel.min(h0),
                at,
                how: if leaf.is_some() {
                    "leaf in a wall gap"
                } else {
                    "wall gap"
                },
            });
        }
    }
    out
}

fn room_of_node(cx: &Cx, room: NodeId) -> Option<(NodeId, Option<(V3, V3)>)> {
    // `room_of` looks above a node; a room itself is its own room.
    let c = cx.g.node(room).children.first().copied()?;
    room_of(cx, c).filter(|r| r.0 == room)
}

/// Could the unit have come in through a way into its room: its two smallest dimensions
/// against each opening (width × height) — openings from geometry ([`openings`]) and things
/// named like a door (a leaf: its two largest dimensions). `None` when its room has neither or
/// the unit is not movable (static, structure).
pub fn entry(cx: &Cx, id: NodeId) -> Option<(bool, f64, NodeId, String)> {
    if cx.g.node(id).params.role != Some(BodyKind::Dynamic) && !is_object(cx.g, id) {
        return None;
    }
    let (room, _) = room_of(cx, id)?;
    let mut ways: Vec<Opening> = openings(cx, room);
    for d in cx.g.descendants(room) {
        if is_thing(cx.g, d) && kind_key(&cx.g.node(d).name).starts_with("door") {
            let mut w = dims(cx.g, d)?;
            w.reverse();
            ways.push(Opening {
                width: w[1],
                height: w[0],
                at: d,
                how: "door by name",
            });
        }
    }
    // A doorway is at least 0.6 m wide and 1.8 m tall; narrower gaps between slabs are not
    // ways in.
    ways.retain(|o| o.width >= 0.6 && o.height >= 1.8);
    let a = dims(cx.g, id)?;
    let mut best: Option<(f64, &Opening)> = None;
    for o in &ways {
        let m = pass_margin(a[0], a[1], o.width, o.height);
        if best.as_ref().is_none_or(|b| m > b.0) {
            best = Some((m, o));
        }
    }
    let (m, o) = best?;
    let t = format!(
        "{} x {} through {} x {} ({}{})",
        len(a[0]),
        len(a[1]),
        len(o.width),
        len(o.height),
        o.how,
        if m < 0.0 { ", turned every way" } else { "" }
    );
    // Confidence: an assembly may have come in as parts; a borderline shortfall or a way found
    // only as a bare wall gap is weak.
    let assembly = is_object(cx.g, id) || cx.g.node(id).parent.is_some_and(|p| is_object(cx.g, p));
    let conf = if assembly || m > -0.01 {
        0.3
    } else if o.how == "wall gap" {
        0.35
    } else {
        calibrated("entry")
    };
    Some((m >= 0.0, m, o.at, format!("{t}; conf {}", trim(conf, 2))))
}

/// The best margin with which a cross-section `p` × `q` (p ≤ q) passes an opening `w` × `h`,
/// turned in the opening's plane (a tilt about the long axis), 0.5° steps; negative: the
/// shortfall in the best orientation.
pub fn pass_margin(p: f64, q: f64, w: f64, h: f64) -> f64 {
    let mut best = f64::NEG_INFINITY;
    for k in 0..=180 {
        let t = (k as f64 * 0.5).to_radians();
        let (bw, bh) = (p * t.cos() + q * t.sin(), p * t.sin() + q * t.cos());
        best = best.max((w - bw).min(h - bh)).max((h - bw).min(w - bh));
    }
    best
}

/// A numeric attribute of a unit (for `agg` and `top`).
pub fn attr(cx: &mut Cx, id: NodeId, a: &str) -> Option<f64> {
    Some(match a {
        "mass" => cx.d.local(cx.g, id).mass,
        "volume" => bounding_volume(cx.g, id)?,
        "density" => cx.d.local(cx.g, id).mass / bounding_volume(cx.g, id)?.max(1e-12),
        "height" => height_above_floor(cx, id)?,
        "top" => {
            let (lo, hi) = unit_up_bounds(cx, id)?;
            height_above_floor(cx, id)? + hi.z - lo.z
        }
        "size" => dims(cx.g, id)?[2],
        "tilt" => tilt_facing(cx, rotation(cx.g, id)?).0.to_degrees(),
        "x" | "y" | "z" => {
            let c = centre(cx, id)?;
            match a {
                "x" => c.x,
                "y" => c.y,
                _ => c.z,
            }
        }
        _ => return None,
    })
}

pub const ATTR_NAMES: &str = "mass volume density height top size tilt x y z";

/// `agg` over things, optionally grouped.
pub fn agg(
    cx: &mut Cx,
    ids: &[NodeId],
    f: &str,
    a: &str,
    by: Option<&str>,
) -> Result<Vec<(String, usize, f64)>, String> {
    if !ATTR_NAMES.split(' ').any(|x| x == a) {
        return Err(format!(
            "unknown attribute '{a}' (attributes: {ATTR_NAMES})"
        ));
    }
    let mut groups: BTreeMap<String, Vec<f64>> = BTreeMap::new();
    for &i in ids {
        if !is_thing(cx.g, i) {
            continue;
        }
        let Some(x) = attr(cx, i, a) else { continue };
        let k = match by {
            Some("kind") => group_key(cx.g, i),
            Some("parent") => cx.g.node(i).parent.map_or(String::new(), |p| cx.name(p)),
            Some(o) => return Err(format!("group by kind or parent, not '{o}'")),
            None => "all".into(),
        };
        groups.entry(k).or_default().push(x);
    }
    let mut out = Vec::new();
    for (k, mut v) in groups {
        let n = v.len();
        let val = match f {
            "count" => n as f64,
            "sum" => v.iter().sum(),
            "mean" => v.iter().sum::<f64>() / n as f64,
            "min" => v.iter().copied().fold(f64::INFINITY, f64::min),
            "max" => v.iter().copied().fold(f64::NEG_INFINITY, f64::max),
            "median" => median(&mut v),
            o => {
                return Err(format!(
                    "unknown function '{o}' (count sum mean min max median)"
                ))
            }
        };
        out.push((k, n, val));
    }
    Ok(out)
}

/// Distinct peer groups of a set (for the outlier header).
pub fn n_groups(g: &Graph, ids: &[NodeId]) -> usize {
    ids.iter()
        .filter(|&&i| is_thing(g, i))
        .map(|&i| group_key(g, i))
        .collect::<BTreeSet<_>>()
        .len()
}

/// Percent formatting for tables.
pub fn share(x: f64) -> String {
    pct(x)
}
