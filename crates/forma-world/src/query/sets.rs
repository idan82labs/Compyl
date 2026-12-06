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
            });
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
                if bottom - floor > r + 1e-6 {
                    let t = format!(
                        "bottom {} above its floor, over the {} reach",
                        len(bottom - floor),
                        len(r)
                    );
                    c.push(i, "reach", key, n, t, 0.9);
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
    // Notes halve the confidence and are quoted.
    for o in &mut c.out {
        if let Some((at, note)) = note_of(g, o.id) {
            o.text = format!("{}; note on {}: \"{note}\"", o.text, cx.name(at));
            o.conf = (o.conf * 0.5 * 100.0).round() / 100.0;
        }
    }
    let mut out = collapse(g, c.out);
    out.sort_by(|a, b| {
        b.conf
            .total_cmp(&a.conf)
            .then(a.attr.cmp(b.attr))
            .then(a.id.cmp(&b.id))
    });
    out
}

/// All things of an object flagged for the same attribute → the object, once.
fn collapse(g: &Graph, v: Vec<Outlier>) -> Vec<Outlier> {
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
        let tiny = d[j][2] < 0.01;
        if (peers && !(1.0 / UNITS_RATIO..=UNITS_RATIO).contains(&r)) || (!peers && tiny) {
            if c.want("units") {
                let t = if peers {
                    format!("size x{} of its {n} peers: a length-unit error", trim(r, 3))
                } else {
                    format!("largest dimension {}: a length-unit error", len(d[j][2]))
                };
                let conf = if peers { confidence(n, 20.0) } else { 0.7 };
                c.push(i, "units", key, n, t, conf);
            }
            continue;
        }
        if peers && c.want("size") {
            let zv = z(vol[j], med, mad, 0.01);
            if (vol[j] - med).abs() > 1.25f64.ln() && zv > 5.0 {
                let t = format!("size x{} of its {n} peers", trim(r, 3));
                c.push(i, "size", key, n, t, confidence(n, zv));
            }
        }
    }
}

/// Facing: the angle of a unit's local +y to the centre of the rest of its parent, against
/// its peers' (≥ 3 with an orientation); differing by more than 90° is an outlier.
fn facing(cx: &Cx, c: &mut Ctx, groups: &BTreeMap<String, Vec<NodeId>>) {
    let g = cx.g;
    let up = cx.d.rules.from_up(V3::Z);
    for (key, v) in groups {
        if v.len() < 3 {
            continue;
        }
        let ang: Vec<Option<f64>> = v
            .iter()
            .map(|&i| {
                let q = rotation(g, i)?;
                let (t, f) = tilt_facing(cx, q);
                if t > 30f64.to_radians() {
                    return None;
                }
                // The partner: the widest other thing of the parent arrangement (a desk's
                // top, a table); a room is not an arrangement.
                let p = g.node(i).parent?;
                if g.node(p).params.text.contains_key("room_type") || c.has(i, "room") {
                    return None;
                }
                let partner = shape::things_of(g, p)
                    .into_iter()
                    .filter(|&o| o != i && !g.contains(i, o))
                    .filter_map(|o| {
                        let (a, b) = cx.d.bounds(o)?;
                        Some(((b.x - a.x) * (b.y - a.y), o))
                    })
                    .max_by(|a, b| a.0.total_cmp(&b.0))?
                    .1;
                if g.node(i).children.iter().any(|&x| c.has(x, "room")) {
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
                let toh = toh.normalize_or(V3::ZERO);
                (f.length() > 0.5 && toh.length() > 0.5).then(|| f.dot(toh).clamp(-1.0, 1.0).acos())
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
        for (j, &i) in v.iter().enumerate() {
            let others: BTreeSet<i64> = yaws
                .iter()
                .enumerate()
                .filter(|(k, _)| *k != j)
                .map(|x| *x.1)
                .collect();
            if others.len() < 2 {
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
                }
            }
        }
    }
    if !c.want("roomtype") {
        return;
    }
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
    for full in by_parent.values() {
        if full.len() < 2 {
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
        let (_, mad) = robust(&dev);
        let tol = 0.04f64.max(4.0 * 1.4826 * mad);
        for (k, f) in full.iter().enumerate() {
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
            if dev[k] > tol || dyaw > 10f64.to_radians() {
                let t = format!(
                    "pair {} / {} is off the mirror of {} other pairs by {} and {}deg in yaw",
                    cx.name(f.0),
                    cx.name(f.1),
                    full.len() - 1,
                    len(dev[k]),
                    trim(dyaw.to_degrees(), 0)
                );
                let conf = confidence(full.len(), 8.0);
                c.push(f.1, "mirror", &group_key(g, f.1), full.len(), t, conf);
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
        l.push(format!(
            "{} {}: {} [{} n={}] conf {}",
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

/// Could the unit have come in through a door of its room: its two smallest dimensions
/// against the largest door leaf (width × height). `None` when its room has no doors or the
/// unit is not movable (static, structure).
pub fn entry(cx: &Cx, id: NodeId) -> Option<(bool, f64, NodeId, String)> {
    let (room, _) = room_of(cx, id)?;
    let doors: Vec<NodeId> =
        cx.g.descendants(room)
            .into_iter()
            .filter(|&d| is_thing(cx.g, d) && kind_key(&cx.g.node(d).name).starts_with("door"))
            .collect();
    if cx.g.node(id).params.role != Some(BodyKind::Dynamic) && !is_object(cx.g, id) {
        return None;
    }
    let a = dims(cx.g, id)?;
    let mut best: Option<(f64, NodeId, String)> = None;
    for d in doors {
        let mut w = dims(cx.g, d)?;
        w.reverse();
        let m = (w[1] - a[0]).min(w[0] - a[1]);
        if best.as_ref().is_none_or(|b| m > b.0) {
            let t = format!(
                "{} x {} through {} x {}",
                len(a[0]),
                len(a[1]),
                len(w[1]),
                len(w[0])
            );
            best = Some((m, d, t));
        }
    }
    best.map(|(m, d, t)| (m >= 0.0, m, d, t))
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
