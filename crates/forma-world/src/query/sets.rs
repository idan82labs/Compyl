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

/// Name with digit runs → `#`, a side suffix dropped (`chair_3_l` → `chair_#`).
pub fn kind_key(name: &str) -> String {
    let mut out = String::new();
    let mut digit = false;
    for c in name.chars() {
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
    for suf in ["_left", "_right", "_l", "_r"] {
        if let Some(s) = out.strip_suffix(suf) {
            return s.to_string();
        }
    }
    out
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

/// Is `id` a group whose children are all things (an object made of parts)?
pub fn is_object(g: &Graph, id: NodeId) -> bool {
    let n = g.node(id);
    !is_thing(g, id) && n.children.len() >= 2 && n.children.iter().all(|&c| is_thing(g, c))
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
                || cx.g.node(y).params.text.contains_key("capacity_kg")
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
        if let Some(cap) =
            cx.g.node(y)
                .params
                .text
                .get("capacity_kg")
                .and_then(|t| t.parse::<f64>().ok())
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

/// The room of a node: the nearest ancestor with a `room_type` text, and that room's floor
/// footprint (its largest floor-like static thing, up frame).
pub fn room_of(cx: &Cx, id: NodeId) -> Option<(NodeId, Option<(V3, V3)>)> {
    let room =
        cx.g.ancestors(id)
            .into_iter()
            .find(|&a| cx.g.node(a).params.text.contains_key("room_type"))?;
    let mut best: Option<(f64, (V3, V3))> = None;
    for c in cx.g.node(room).children.iter().copied() {
        if !is_thing(cx.g, c) || cx.g.node(c).params.role == Some(BodyKind::Dynamic) {
            continue;
        }
        if let Some((lo, hi)) = cx.d.bounds(c) {
            let a = (hi.x - lo.x) * (hi.y - lo.y);
            if a > 4.0 && hi.z - lo.z < 0.5 && best.is_none_or(|b| a > b.0) {
                best = Some((a, (lo, hi)));
            }
        }
    }
    Some((room, best.map(|b| b.1)))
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

/// Things that hang or are fixed by declaration.
pub fn attached(g: &Graph, id: NodeId) -> bool {
    let t = &g.node(id).params.text;
    t.contains_key("fixed_to") || t.contains_key("hangs_from") || t.contains_key("mounted_on")
}

fn structure(g: &Graph, id: NodeId) -> bool {
    g.node(id).params.text.get("category").map(String::as_str) == Some("structure")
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
        .filter(|&i| is_thing(g, i) && !structure(g, i))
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
                    c.push(i, "mass", key, n, t, confidence(n, zv));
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
        if c.want("tilt") {
            let t: Vec<f64> = v
                .iter()
                .map(|&i| tilt_facing(cx, g.node(i).params.pose.rotation).0)
                .collect();
            let (med, peers) = if n >= 3 {
                (robust(&t).0, n)
            } else {
                (world_tilt, 0)
            };
            for (j, &i) in v.iter().enumerate() {
                if g.node(i).params.role != Some(BodyKind::Dynamic) || attached(g, i) {
                    continue;
                }
                if (t[j] - med).abs() > 30f64.to_radians() {
                    let deg = t[j].to_degrees();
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
                    let conf = if peers > 0 { confidence(n, 20.0) } else { 0.8 };
                    let txt = format!("{how}: {}deg from upright ({against})", trim(deg, 0));
                    c.push(i, "tilt", key, n, txt, conf);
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
                if rests && bottom - floor > r + 1e-6 {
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
    if c.want("spacing") {
        spacing(cx, &mut c, &groups);
    }
    if c.want("room") || c.want("roomtype") {
        rooms(cx, &mut c, &things);
    }
    if c.want("facing") {
        let mut all = groups.clone();
        all.extend(ogroups);
        facing(cx, &mut c, &all);
    }
    if c.want("mirror") {
        mirror(cx, &mut c, &groups);
    }
    if c.want("duplicate") {
        duplicates(cx, &mut c, &things);
    }
    // Confidence: the attribute's fitted rate (see [`calibrated`]); notes halve it.
    for o in &mut c.out {
        // A swap read several ways keeps its share of the confidence.
        let share = if o.attr == "swap" { o.conf / 0.5 } else { 1.0 };
        o.conf = ((calibrated(o.attr) * share) * 100.0).round() / 100.0;
    }
    for o in &mut c.out {
        if let Some((at, note)) = note_of(g, o.id) {
            o.text = format!("{}; note on {}: \"{note}\"", o.text, cx.name(at));
            o.conf = (o.conf * 0.5 * 100.0).round() / 100.0;
        }
    }
    let out = collapse(cx, c.out);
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
/// lines get 0.5. A line is worth acting on at ≥ 0.5.
pub fn calibrated(attr: &str) -> f64 {
    match attr {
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

/// One cause for many lines: three or more siblings flagged for the same absolute attribute
/// (`density`, `mass`, `units`, `tilt`, `reach`) are one finding about their set, not many.
/// When a rated thing (`capacity_kg`, `max_top_load_kg`) under the same container, or the
/// container above it, is over its limit, the overload is the explanation that accounts for
/// the most evidence (it explains the mass of every member): one `load` line names it with its
/// members. Otherwise one `set` line for the container. Lines about different attributes of one
/// thing are kept: two defects can coincide.
fn causes(cx: &mut Cx, v: Vec<Outlier>) -> Vec<Outlier> {
    let g = cx.g;
    let mut by: BTreeMap<(NodeId, &'static str), Vec<usize>> = BTreeMap::new();
    for (k, o) in v.iter().enumerate() {
        if matches!(o.attr, "density" | "mass" | "units" | "tilt" | "reach") {
            if let Some(p) = g.node(o.id).parent {
                by.entry((p, o.attr)).or_default().push(k);
            }
        }
    }
    let mut drop = BTreeSet::new();
    let mut add = Vec::new();
    for ((p, attr), ks) in by {
        if ks.len() < 3 {
            continue;
        }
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
        rated.retain(|&x| {
            let t = &g.node(x).params.text;
            t.contains_key("capacity_kg") || t.contains_key("max_top_load_kg")
        });
        let over = if matches!(attr, "density" | "mass") {
            loads(cx, &rated).into_iter().find(|l| l.1 > l.2)
        } else {
            None
        };
        let conf = if over.is_some() {
            calibrated("load")
        } else {
            ks.iter().map(|&k| v[k].conf).fold(0.0, f64::max)
        };
        match over {
            Some((t, load, lim, which, _)) => add.push(Outlier {
                id: t,
                attr: "load",
                group: v[ks[0]].group.clone(),
                n: ks.len(),
                text: format!(
                    "{which} {} of {} ({}), carried by {} members flagged for {attr}: {shown}",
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
                    "{} members share {attr}: {} ({shown})",
                    ks.len(),
                    v[ks[0]].text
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
        if let Some(p) = g.node(o.id).parent.filter(|&p| is_object(g, p)) {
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
                // top); directly in a room, the nearest larger thing within 2 m (a table).
                let p = g.node(i).parent?;
                if c.has(i, "room") || g.node(i).children.iter().any(|&x| c.has(x, "room")) {
                    return None;
                }
                let partner = if g.node(p).params.text.contains_key("room_type") {
                    let (ulo, uhi) = unit_up_bounds(cx, i)?;
                    let ua = (uhi.x - ulo.x) * (uhi.y - ulo.y);
                    let uc = (ulo + uhi) * 0.5;
                    let near =
                        cx.d.in_box(uc - V3::new(2.0, 2.0, 1.0), uc + V3::new(2.0, 2.0, 1.0));
                    near.into_iter()
                        .filter(|&o| {
                            o != i && !g.contains(i, o) && !structure(g, o) && g.contains(p, o)
                        })
                        .filter_map(|o| {
                            let (a, b) = cx.d.bounds(o)?;
                            let area = (b.x - a.x) * (b.y - a.y);
                            let oc = (a + b) * 0.5;
                            let d = (oc.x - uc.x).hypot(oc.y - uc.y);
                            (area >= 1.5 * ua && area < 20.0 && d <= 2.0).then_some((d, o))
                        })
                        .min_by(|a, b| a.0.total_cmp(&b.0))?
                        .1
                } else {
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
                let r = gp / pitch;
                if !(1.6..2.6).contains(&r) {
                    continue;
                }
                // Something else standing in the gap (a column) fills it.
                let m = cx.d.rules.to_up((s[j].1 + s[j + 1].1) * 0.5);
                let h = V3::splat(0.25 * pitch);
                // A filler is column-sized: wider than half a pitch, narrower than three.
                let filled = cx.d.in_box(m - h, m + h).into_iter().any(|x| {
                    !row.contains(&x)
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
                let sep = if (r - 2.0).abs() < 0.15 { 20.0 } else { 8.0 };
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
                if unrotated_above(g, q) {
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
        let t = g
            .node(r)
            .params
            .text
            .get("room_type")
            .cloned()
            .unwrap_or_default();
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
            if let (Some((flo, fhi)), Some(ce)) = (floor, centre(cx, i)) {
                let u = cx.d.rules.to_up(ce);
                let dx = (flo.x - u.x).max(u.x - fhi.x).max(0.0);
                let dy = (flo.y - u.y).max(u.y - fhi.y).max(0.0);
                let d = (dx * dx + dy * dy).sqrt();
                if d > 0.05 {
                    let t = format!("{} outside the floor of its room {}", len(d), cx.name(r));
                    let conf = if d > 0.3 { 0.95 } else { 0.75 };
                    c.push(i, "room", &kind_key(&g.node(r).name), 1, t, conf);
                    // Back inside the floor, its half size plus 5 cm from the edge (the whole
                    // object when it is a part of one, so its parts move together).
                    let unit = g.node(i).parent.filter(|&p| is_object(g, p)).unwrap_or(i);
                    if let Some((lo, hi)) = unit_up_bounds(cx, unit) {
                        let u = (lo + hi) * 0.5;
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
                            let d = to - u;
                            cx.d.in_box(lo + d + V3::splat(0.002), hi + d - V3::splat(0.002))
                                .into_iter()
                                .all(|o| g.contains(unit, o) || floor_like(cx, o))
                        };
                        let spot = [0.05, 0.2, 0.4, 0.7, 1.0, 1.5].into_iter().find_map(|m| {
                            let to = V3::new(
                                cl(u.x, flo.x, fhi.x, half.x + m),
                                cl(u.y, flo.y, fhi.y, half.y + m),
                                u.z,
                            );
                            free(to).then_some(to)
                        });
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
        for (o, t) in &objs {
            if t != &maj && cnt[t.as_str()] == 1 {
                let conf = if m as f64 >= 0.75 * n as f64 {
                    confidence(n, 8.0)
                } else {
                    0.5
                };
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
        let Some(r) = g
            .ancestors(i)
            .into_iter()
            .find(|&a| g.node(a).params.text.contains_key("room_type"))
        else {
            continue;
        };
        let top = g
            .ancestors(i)
            .into_iter()
            .take_while(|&a| a != r)
            .last()
            .unwrap_or(i);
        if structure(g, top) || g.node(top).params.role == Some(BodyKind::Static) {
            continue;
        }
        let t = g.node(r).params.text["room_type"].clone();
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
            if let Some(b) = name
                .strip_suffix("_l")
                .or_else(|| name.strip_suffix("_left"))
            {
                pairs.entry((p, b.to_string())).or_default().0 = Some(i);
            } else if let Some(b) = name
                .strip_suffix("_r")
                .or_else(|| name.strip_suffix("_right"))
            {
                pairs.entry((p, b.to_string())).or_default().1 = Some(i);
            }
        }
    }
    let mut by_parent: BTreeMap<NodeId, Vec<(NodeId, NodeId, V3, V3)>> = BTreeMap::new();
    for ((p, _), (a, b)) in &pairs {
        let (Some(a), Some(b)) = (*a, *b) else {
            continue;
        };
        let (Some(ca), Some(cb)) = (centre(cx, a), centre(cx, b)) else {
            continue;
        };
        by_parent
            .entry(*p)
            .or_default()
            .push((a, b, cx.d.rules.to_up(ca), cx.d.rules.to_up(cb)));
    }
    let yaw = |id: NodeId| {
        let (_, fh) = tilt_facing(cx, g.node(id).params.pose.rotation);
        let u = cx.d.rules.to_up(fh);
        u.y.atan2(u.x)
    };
    // One pair alone defines its own plane: only its offset along the plane, its heights and
    // its yaw can be judged.
    for full in by_parent.values() {
        if full.is_empty() {
            continue;
        }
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
        let plane = median(
            &mut full
                .iter()
                .map(|f| 0.5 * (f.2[ax] + f.3[ax]))
                .collect::<Vec<_>>(),
        );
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
            let ya = yaw(f.0);
            // Reflection across a plane normal to axis `ax` maps a direction angle θ to
            // π − θ (normal x) or −θ (normal y); a half turn is the same box.
            let want = if ax == 0 {
                std::f64::consts::PI - ya
            } else {
                -ya
            };
            let d = (yaw(f.1) - want).rem_euclid(std::f64::consts::PI);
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
                    let dw = cx.d.rules.from_up(to - cm);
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

/// Two things with the same bounds (within 1 mm).
fn duplicates(cx: &Cx, c: &mut Ctx, things: &[NodeId]) {
    let g = cx.g;
    let mut seen: BTreeMap<[i64; 6], NodeId> = BTreeMap::new();
    for &i in things {
        let Some((lo, hi)) = shape::world_bounds(cx.d, i) else {
            continue;
        };
        let k = |x: f64| (x * 1000.0).round() as i64;
        let key = [k(lo.x), k(lo.y), k(lo.z), k(hi.x), k(hi.y), k(hi.z)];
        if let Some(&first) = seen.get(&key) {
            let t = format!("same shape and place as {}", cx.name(first));
            c.push(i, "duplicate", &group_key(g, i), 2, t, 0.9);
            c.fix(i, "duplicate", format!("drop {}", cx.name(i)));
        } else {
            seen.insert(key, i);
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

/// Transitive load resting on each thing with a `capacity_kg` or `max_top_load_kg` limit:
/// for every dynamic thing above it, the share of its weight its load path delivers there.
/// The largest single contributor comes with it.
pub fn loads(cx: &mut Cx, ids: &[NodeId]) -> Vec<Load> {
    let mut v = Vec::new();
    for &t in ids {
        let (limit, which) = {
            let tx = &cx.g.node(t).params.text;
            match (tx.get("capacity_kg"), tx.get("max_top_load_kg")) {
                (Some(c), _) => (c.parse::<f64>().ok(), "capacity_kg"),
                (_, Some(c)) => (c.parse::<f64>().ok(), "max_top_load_kg"),
                _ => (None, ""),
            }
        };
        let Some(limit) = limit else { continue };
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
    let conf = if assembly || m > -0.05 {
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
