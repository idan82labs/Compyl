//! Evaluation of claims: each expectation expands into units (one per member of a selector
//! subject, or one for a set claim); a unit evaluates to an [`Outcome`] — truth, measured value,
//! signed margin, a concrete repair statement — and the [`Deps`] that decide when it must be
//! re-checked (nodes, up-frame regions, containers whose structure matters).

use std::collections::{BTreeMap, HashSet};

use super::claim::{Claim, Op, SizeKey};
use crate::graph::store::{stem, Graph, NodeId};
use crate::math::{Pose, V3};
use crate::query::fmt::{by, deg, kg, len, pct, pt, trim, Prov};
use crate::query::measure::{align, clearance, frame, mass_props};
use crate::query::shape::{near_box, sep, things_of, world_bounds};
use crate::query::{motion, relate, view, Cx};

/// The result of one unit (or of an expectation: its worst unit).
#[derive(Clone, Debug, PartialEq)]
pub struct Outcome {
    /// `None`: cannot be evaluated (a missing fact, named in `why`).
    pub holds: Option<bool>,
    pub value: f64,
    pub limit: f64,
    /// `m`, `kg`, `%` (fractions), `deg` (radians), `n` (counts), `x` (ratio).
    pub unit: &'static str,
    /// Signed margin in the value's unit (positive = holds by that much).
    pub margin: f64,
    /// Scale for ranking margins across units (margin / scale).
    pub scale: f64,
    pub subject: Option<NodeId>,
    pub repair: Option<String>,
    pub why: String,
    pub prov: Prov,
}

impl Outcome {
    pub fn missing(why: impl Into<String>) -> Self {
        Self {
            holds: None,
            value: f64::NAN,
            limit: f64::NAN,
            unit: "",
            margin: f64::NAN,
            scale: 1.0,
            subject: None,
            repair: None,
            why: why.into(),
            prov: Prov::Exact,
        }
    }
    /// Margin relative to its scale (for "at risk" ranking; failing < 0).
    pub fn rel(&self) -> f64 {
        if self.margin.is_nan() {
            f64::INFINITY
        } else {
            self.margin / self.scale.abs().max(1e-9)
        }
    }
    /// The value with its unit (`0.62 mm`, `12 kg`, `31%`).
    pub fn value_txt(&self) -> String {
        fmt_val(self.value, self.unit)
    }
}

pub fn fmt_val(v: f64, unit: &str) -> String {
    if !v.is_finite() {
        return if v > 0.0 {
            "none near".into()
        } else {
            "-".into()
        };
    }
    match unit {
        "m" => len(v),
        "kg" => kg(v),
        "%" => pct(v),
        "deg" => deg(v),
        "n" => trim(v, 0),
        "x" => trim(v, 4),
        _ => trim(v, 4),
    }
}

/// What a unit depends on.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Deps {
    pub nodes: Vec<NodeId>,
    /// Up-frame boxes: any thing whose old or new bounds meet one re-checks the unit.
    pub boxes: Vec<(V3, V3)>,
    /// Containers whose structure (children added, removed, renamed below) matters.
    pub containers: Vec<NodeId>,
    /// Depends on everything (a world-wide selector).
    pub global: bool,
}

/// Values remembered when the expectation was stated.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Frozen {
    /// Path → (own hash, pose translation, rotation xyzw, scale, material, mass).
    pub nodes: BTreeMap<String, FrozenNode>,
    /// Symmetry plane: axis index and offset.
    pub plane: Option<(usize, f64)>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FrozenNode {
    pub hash: u64,
    pub pos: V3,
    pub rot: [f64; 4],
    pub scale: f64,
    pub material: Option<String>,
    pub mass: Option<f64>,
    pub like: Option<String>,
}

/// A unit: which members it covers.
#[derive(Clone, Debug, PartialEq)]
pub struct UnitSpec {
    pub members: Vec<NodeId>,
}

/// Containers whose structure decides a subject's membership (None: global selector).
pub fn scope(g: &Graph, text: &str) -> Option<Vec<NodeId>> {
    let t = text.trim();
    if t.contains(' ') || t.starts_with("@q") || crate::graph::select::FLAGS.contains(&t) {
        return None;
    }
    if t.contains('*') || t.contains('?') || t.contains("//") {
        // The longest prefix without a glob.
        let mut cur = g.root;
        for seg in t.split('/') {
            if seg.is_empty() || seg.contains('*') || seg.contains('?') {
                break;
            }
            match g.child_or_member(cur, seg) {
                Some(c) => cur = c,
                None => break,
            }
        }
        // A bare glob without '/' matches at any depth: global.
        if !t.contains('/') {
            return None;
        }
        return Some(vec![cur]);
    }
    match g.resolve(t) {
        Ok(id) => Some(vec![id]),
        Err(_) => Some(vec![g.root]),
    }
}

fn up_box(cx: &Cx, id: NodeId, pad: f64) -> Option<(V3, V3)> {
    cx.d.bounds(id)
        .map(|(lo, hi)| (lo - V3::splat(pad), hi + V3::splat(pad)))
}

/// Expands a claim into units (members are things, containers or other nodes as the claim
/// needs). An error is a missing fact.
pub fn expand(cx: &mut Cx, c: &Claim) -> Result<Vec<UnitSpec>, String> {
    let things = |cx: &mut Cx, t: &str| cx.things(t).map_err(|e| e.1);
    let nodes = |cx: &mut Cx, t: &str| cx.nodes(t).map_err(|e| e.1);
    let per = |v: Vec<NodeId>| {
        v.into_iter()
            .map(|m| UnitSpec { members: vec![m] })
            .collect()
    };
    let one = |v: Vec<NodeId>| vec![UnitSpec { members: v }];
    Ok(match c {
        Claim::Clear { s, over: None, .. } => per(things(cx, s)?),
        Claim::Clear { s, .. } => one(things(cx, s)?),
        Claim::Gap { a, .. }
        | Claim::Travel { a, .. }
        | Claim::Ratio { a, .. }
        | Claim::Mass { a, .. }
        | Claim::Size { a, .. } => one(things(cx, a)?),
        Claim::Stable { a, .. }
        | Claim::Fits { a, .. }
        | Claim::Coaxial { a, .. }
        | Claim::Aligned { a, .. }
        | Claim::Same { a, .. }
        | Claim::Inside { a, .. } => per(things(cx, a)?),
        Claim::On { b, .. } => per(things(cx, b)?),
        Claim::Reach { x, .. } => per(things(cx, x)?),
        Claim::Sees { x, .. } => one(things(cx, x)?),
        Claim::Count { c: cn, .. } => per(nodes(cx, cn)?),
        Claim::Symmetric { a, .. } => per(nodes(cx, a)?),
        Claim::Unchanged { a } => one(nodes(cx, a)?),
        Claim::Spaced { s, .. } => one(things(cx, s)?),
        Claim::DoorClear { s } => per(things(cx, s)?),
        Claim::Top { s, .. } => per(things(cx, s)?),
        Claim::Uniform { c: cn, .. } => per(nodes(cx, cn)?),
    })
}

/// Freezes what a claim remembers from the moment it is stated.
pub fn freeze(cx: &mut Cx, c: &Claim, units: &[UnitSpec]) -> Frozen {
    let mut f = Frozen::default();
    let snap = |g: &Graph, id: NodeId, like: Option<String>| {
        let p = &g.node(id).params;
        let q = p.pose.rotation;
        FrozenNode {
            hash: g.node(id).own_hash,
            pos: p.pose.translation,
            rot: [q.x, q.y, q.z, q.w],
            scale: p.scale,
            material: p.material.clone(),
            mass: p.mass,
            like,
        }
    };
    match c {
        Claim::Unchanged { .. } => {
            for u in units {
                for &m in &u.members {
                    for x in std::iter::once(m).chain(cx.g.descendants(m)) {
                        f.nodes.insert(cx.g.path(x), snap(cx.g, x, None));
                    }
                }
            }
        }
        Claim::Count { stem: st, .. } => {
            for u in units {
                for &m in &u.members {
                    let ms: Vec<NodeId> = things_of(cx.g, m)
                        .into_iter()
                        .filter(|&t| stem(&cx.g.node(t).name) == st.as_str())
                        .collect();
                    let first = ms.first().map(|&t| cx.g.path(t));
                    for t in ms {
                        f.nodes.insert(cx.g.path(t), snap(cx.g, t, first.clone()));
                    }
                }
            }
        }
        Claim::Symmetric { axis, .. } => {
            if let Some(u) = units.first() {
                if let Some(&m) = u.members.first() {
                    let ts = things_of(cx.g, m);
                    let (lo, hi) = bounds_of(cx, &ts);
                    let c = (lo + hi) * 0.5;
                    let pick = match axis {
                        Some(k) => *k,
                        None => (0..2)
                            .min_by(|&a, &b| {
                                sym_err(cx, &ts, a, c[a])
                                    .0
                                    .total_cmp(&sym_err(cx, &ts, b, c[b]).0)
                            })
                            .unwrap_or(0),
                    };
                    f.plane = Some((pick, c[pick]));
                }
            }
        }
        _ => {}
    }
    f
}

fn bounds_of(cx: &Cx, ts: &[NodeId]) -> (V3, V3) {
    let mut lo = V3::splat(f64::INFINITY);
    let mut hi = V3::splat(f64::NEG_INFINITY);
    for &t in ts {
        if let Some((a, b)) = world_bounds(cx.d, t) {
            lo = lo.min(a);
            hi = hi.max(b);
        }
    }
    (lo, hi)
}

/// Mirror mismatch of a set of things about the plane `x_axis = off`: the largest distance
/// between a thing's mirrored centre and the nearest centre of a thing with the same shape,
/// with the worst thing and the displacement that would fix it.
pub fn sym_err(cx: &Cx, ts: &[NodeId], axis: usize, off: f64) -> (f64, Option<(NodeId, V3)>) {
    let centre = |id: NodeId| world_bounds(cx.d, id).map(|(a, b)| (a + b) * 0.5);
    let mut worst = (0.0, None);
    for &t in ts {
        let Some(c) = centre(t) else { continue };
        let mut m = c;
        m[axis] = 2.0 * off - c[axis];
        let h = cx.g.geom(t).map(|g| g.hash);
        let mut best: Option<(f64, NodeId, V3)> = None;
        for &o in ts {
            if cx.g.geom(o).map(|g| g.hash) != h {
                continue;
            }
            if let Some(co) = centre(o) {
                let d = (co - m).length();
                if best.is_none_or(|b| d < b.0) {
                    best = Some((d, o, co));
                }
            }
        }
        if let Some((d, o, co)) = best {
            if d > worst.0 {
                // Move `o` onto the mirror image of `t`.
                worst = (d, Some((o, m - co)));
            }
        } else {
            worst = (f64::INFINITY, Some((t, V3::ZERO)));
        }
    }
    worst
}

fn margin_out(op: Op, value: f64, limit: f64, unit: &'static str, scale: f64) -> Outcome {
    let margin = op.margin(value, limit);
    Outcome {
        holds: Some(op.holds(value, limit)),
        value,
        limit,
        unit,
        margin,
        scale,
        subject: None,
        repair: None,
        why: String::new(),
        prov: Prov::Exact,
    }
}

/// Evaluates one unit.
pub fn eval_unit(cx: &mut Cx, c: &Claim, u: &UnitSpec, fz: &Frozen) -> (Outcome, Deps) {
    let mut deps = Deps {
        nodes: u.members.clone(),
        ..Default::default()
    };
    let out = match eval_inner(cx, c, u, fz, &mut deps) {
        Ok(o) => o,
        Err(e) => Outcome::missing(e),
    };
    deps.nodes.sort();
    deps.nodes.dedup();
    (out, deps)
}

fn name(cx: &Cx, id: NodeId) -> String {
    cx.name(id)
}

fn eval_inner(
    cx: &mut Cx,
    c: &Claim,
    u: &UnitSpec,
    fz: &Frozen,
    deps: &mut Deps,
) -> Result<Outcome, String> {
    let m0 = *u.members.first().ok_or("no members")?;
    match c {
        Claim::Clear {
            of,
            tol,
            over: None,
            ..
        } => {
            let pad = tol + 0.01;
            let filter: Option<HashSet<NodeId>> = match of {
                Some(t) => Some(cx.things(t).map_err(|e| e.1)?.into_iter().collect()),
                None => None,
            };
            let mut geo = cx.geo();
            let s = geo.solid(m0).ok_or("no geometry")?;
            let (lo, hi) = s.aabb();
            let mut best: Option<(f64, NodeId, crate::query::shape::Sep)> = None;
            for o in near_box(geo.d, lo, hi, pad) {
                if o == m0 || filter.as_ref().is_some_and(|f| !f.contains(&o)) {
                    continue;
                }
                let Some(so) = geo.solid(o) else { continue };
                let sp = sep(&s, &so);
                if best.is_none_or(|b| sp.dist < b.0) {
                    best = Some((sp.dist, o, sp));
                }
            }
            if let Some(b) = up_box(cx, m0, pad) {
                deps.boxes.push(b);
            }
            let (value, other, sp) = match best {
                Some((d, o, s)) => (d.min(0.01), Some(o), Some(s)),
                None => (0.01, None, None),
            };
            let mut o = margin_out(Op::Ge, value, -tol, "m", 0.01);
            o.subject = Some(m0);
            if let (Some(false), Some(ob), Some(sp)) = (o.holds, other, sp) {
                let depth = -sp.dist + tol * 0.5;
                // Move the smaller of the two (the lamp, not the nightstand it went into);
                // a static thing is moved only when the other one is static too.
                let vol = |g: &Graph, id: NodeId| {
                    g.geom(id)
                        .map_or(0.0, |x| x.volume * g.node(id).params.scale.powi(3))
                };
                let dynamic = |g: &Graph, id: NodeId| {
                    g.node(id).params.role == Some(crate::types::BodyKind::Dynamic)
                };
                let move_b = match (dynamic(cx.g, m0), dynamic(cx.g, ob)) {
                    (true, false) => false,
                    (false, true) => true,
                    _ => vol(cx.g, ob) < vol(cx.g, m0),
                };
                o.repair = Some(if move_b {
                    format!("move {} by {}", name(cx, ob), by(sp.normal * depth))
                } else {
                    format!("move {} by {}", name(cx, m0), by(-sp.normal * depth))
                });
                o.why = format!("{} into {}", len(-sp.dist), name(cx, ob));
                if !sp.exact {
                    o.prov = Prov::Est("mesh penetration");
                }
            }
            Ok(o)
        }
        Claim::Clear {
            of,
            tol,
            over: Some(mv),
            ..
        } => {
            let owned = match crate::query::builtin_motion(cx, mv) {
                Some(r) => Some(r.map_err(|e| e.1)?),
                None => None,
            };
            let motions = cx.motions;
            let m: &dyn motion::Motion = match &owned {
                Some(b) => &**b,
                None => motions.get(mv).ok_or_else(|| {
                    format!("needs motion '{mv}' (motions come from mates and drives)")
                })?,
            };
            deps.nodes.extend(m.moved());
            // The swept region: every moved thing's bounds grown by how far it can travel.
            let mut region: Vec<(V3, V3)> = Vec::new();
            for id in m.moved().into_iter().chain(u.members.iter().copied()) {
                if let Some((lo, hi)) = world_bounds(cx.d, id) {
                    let r = m.speed_bound(cx.g, cx.d, id) * (m.range().1 - m.range().0).abs();
                    region.push((lo - V3::splat(r + tol), hi + V3::splat(r + tol)));
                }
            }
            for &(lo, hi) in &region {
                let (a, b) = (cx.d.rules.to_up(lo), cx.d.rules.to_up(hi));
                deps.boxes.push((a.min(b), a.max(b)));
            }
            let a_set: HashSet<NodeId> = u.members.iter().copied().collect();
            let b: Vec<NodeId> = match of {
                Some(t) => {
                    let v = cx.things(t).map_err(|e| e.1)?;
                    deps.nodes.extend(v.iter().copied());
                    v
                }
                None => {
                    let mut v = Vec::new();
                    for &(lo, hi) in &region {
                        v.extend(near_box(cx.d, lo, hi, 0.0));
                    }
                    v.retain(|i| !a_set.contains(i));
                    v.sort();
                    v.dedup();
                    v
                }
            };
            let mut geo = cx.geo();
            let s =
                motion::sweep(&mut geo, m, &u.members, &b, 64, *tol).ok_or("nothing to sweep")?;
            // Truth on the sampled minimum (golden-refined); the proven Lipschitz bound is the
            // stated error. A permanent contact (a hinge) makes the bound negative while the
            // parts never interpenetrate, so the bound cannot be the truth.
            let mut o = margin_out(Op::Ge, s.min.dist, -tol, "m", 0.01);
            o.subject = Some(s.a);
            o.prov = Prov::Sampled {
                err: (s.min.dist - s.lower).max(0.0),
                unit: "m",
            };
            if o.holds == Some(true) && !s.proven {
                o.why = format!("not proven over the whole range ({} samples)", s.samples);
            }
            if o.holds == Some(false) {
                let tv = |t: f64| if m.unit() == "deg" { deg(t) } else { len(t) };
                o.why = format!("{} meets {} at {}", name(cx, s.a), name(cx, s.b), tv(s.t));
                // Moving the obstacle out along the contact normal at the deepest pose is the
                // first repair (it may need a second look); limiting the motion is the other.
                let mover = if u.members.contains(&s.b) { s.a } else { s.b };
                let sign = if mover == s.b { 1.0 } else { -1.0 };
                // Along the floor: the horizontal part of the contact normal, lengthened so
                // it still clears the depth.
                let up = cx.d.rules.from_up(V3::Z);
                let n = s.min.normal * sign;
                let nh = n - up * n.dot(up);
                let need = -s.min.dist + tol + 0.002;
                let mv = if nh.length() > 0.2 {
                    nh.normalize() * (need / nh.length())
                } else {
                    n * need
                };
                o.repair = Some(match s.first_contact {
                    Some(t) if (t - m.range().0).abs() > 1e-9 => format!(
                        "move {} by {} or limit {} <= {}",
                        name(cx, mover),
                        by(mv),
                        m.label(),
                        tv(t)
                    ),
                    _ => format!("move {} by {}", name(cx, mover), by(mv)),
                });
            }
            Ok(o)
        }
        Claim::Gap { b, op, limit, .. } => {
            let a = &u.members;
            let bs = match b {
                Some(t) => {
                    let v = cx.things(t).map_err(|e| e.1)?;
                    deps.nodes.extend(v.iter().copied());
                    Some(v)
                }
                None => None,
            };
            let mut geo = cx.geo();
            let cl = clearance(&mut geo, a, bs.as_deref(), &HashSet::new())
                .ok_or("nothing to measure against")?;
            let value = cl.sep.dist;
            if bs.is_none() {
                for &m in a {
                    if let Some(bx) = up_box(cx, m, value.max(0.0) + limit.abs() + 0.01) {
                        deps.boxes.push(bx);
                    }
                }
            }
            let mut o = margin_out(*op, value, *limit, "m", limit.abs().max(1e-3));
            o.subject = Some(cl.a);
            o.why = format!("{} to {}", name(cx, cl.a), name(cx, cl.b));
            if !cl.sep.exact {
                o.prov = Prov::Est("mesh penetration");
            }
            if o.holds == Some(false) {
                let target = match op {
                    Op::Le | Op::Lt => *limit - 1e-5,
                    Op::Ge | Op::Gt => *limit + 1e-5,
                    Op::Eq(_) => *limit,
                };
                let mv = cl.sep.normal * (target - value);
                o.repair = Some(format!("move {} by {}", name(cx, cl.b), by(mv)));
            }
            Ok(o)
        }
        Claim::Travel {
            op, limit, over, ..
        } => {
            let (tr, err) = travel(cx, &u.members, over, deps)?;
            let mut o = margin_out(*op, tr, *limit, "m", limit.abs().max(1e-3));
            o.prov = Prov::Sampled { err, unit: "m" };
            o.subject = Some(m0);
            Ok(o)
        }
        Claim::Ratio {
            b, p, q, tol, over, ..
        } => {
            let bs = cx.things(b).map_err(|e| e.1)?;
            deps.nodes.extend(bs.iter().copied());
            let (ta, _) = travel(cx, &u.members, over, deps)?;
            let (tb, _) = travel(cx, &bs, over, deps)?;
            if tb.abs() < 1e-12 {
                return Err(format!("{b} does not move over {over}"));
            }
            let want = p / q;
            let r = ta / tb;
            let mut o = margin_out(Op::Eq(tol * want.abs()), r, want, "x", want.abs());
            o.subject = Some(m0);
            o.prov = Prov::Sampled {
                err: 1e-3 * want.abs(),
                unit: "x",
            };
            Ok(o)
        }
        Claim::Stable { load, .. } => {
            if let Some(b) = up_box(cx, m0, 0.02) {
                deps.boxes.push(b);
            }
            let mut geo = cx.geo();
            let mg = relate::stability_margin(&mut geo, m0, *load).ok_or("no geometry")?;
            let mut o = margin_out(Op::Ge, mg, 0.0, "m", 0.05);
            o.subject = Some(m0);
            if !mg.is_finite() {
                o.value = f64::NEG_INFINITY;
                o.margin = -1.0;
                o.why = "rests on nothing".into();
                let below = thing_below(cx, m0);
                o.repair = Some(match below {
                    Some(b) => format!("put {} on {}", name(cx, m0), name(cx, b)),
                    None => {
                        let lo = cx.d.bounds(m0).map_or(0.0, |b| b.0.z);
                        let dz = cx.d.rules.ground - lo;
                        format!(
                            "move {} by {}",
                            name(cx, m0),
                            by(cx.d.rules.from_up(V3::new(0.0, 0.0, dz)))
                        )
                    }
                });
            } else if o.holds == Some(false) {
                let mut geo = cx.geo();
                let m00 = relate::stability_margin(&mut geo, m0, 0.0).unwrap_or(-1.0);
                if *load > 0.0 && m00 >= 0.0 {
                    // Largest load that keeps it within its supports.
                    let (mut lo, mut hi) = (0.0, *load);
                    for _ in 0..50 {
                        let mid = 0.5 * (lo + hi);
                        if relate::stability_margin(&mut geo, m0, mid).unwrap_or(-1.0) >= 0.0 {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    o.repair = Some(format!(
                        "load <= {} on {} or widen its support",
                        kg(lo),
                        name(cx, m0)
                    ));
                } else {
                    o.repair = Some(format!(
                        "move {} by {} (over its support)",
                        name(cx, m0),
                        by(over_support(cx, m0))
                    ));
                }
                o.why = format!("load point {} outside its support", len(-mg));
            }
            Ok(o)
        }
        Claim::On { a, .. } => {
            let a_ids = cx.things(a).map_err(|e| e.1)?;
            deps.nodes.extend(a_ids.iter().copied());
            if let Some(b) = up_box(cx, m0, 0.02) {
                deps.boxes.push(b);
            }
            let sup = crate::query::relate::true_supports(&mut cx.geo(), m0);
            let ok = sup.iter().any(|s| a_ids.contains(s));
            let mut o = margin_out(Op::Ge, if ok { 1.0 } else { 0.0 }, 1.0, "n", 1.0);
            o.subject = Some(m0);
            if !ok {
                // Vertical gap to the nearest of a below/above.
                let (lo, _) = cx.d.bounds(m0).ok_or("no geometry")?;
                let gap = a_ids
                    .iter()
                    .filter_map(|&x| cx.d.bounds(x).map(|(_, h)| lo.z - h.z))
                    .fold(f64::INFINITY, |m, g| if g.abs() < m.abs() { g } else { m });
                o.margin = -gap.abs().min(10.0) - 1e-3;
                o.value = if gap.is_finite() {
                    gap.abs()
                } else {
                    f64::INFINITY
                };
                o.why = if gap.is_finite() {
                    format!(
                        "{} {} its support",
                        len(gap.abs()),
                        if gap > 0.0 { "above" } else { "below" }
                    )
                } else {
                    "not on it".into()
                };
                o.repair = Some(format!("put {} on {}", name(cx, m0), name(cx, a_ids[0])));
                o.unit = "m";
                o.scale = 0.05;
            } else {
                o.margin = 0.0;
                o.unit = "";
                o.value = 0.0;
                o.scale = 0.05;
                o.limit = 0.0;
            }
            Ok(o)
        }
        Claim::Reach {
            who, arm, shoulder, ..
        } => {
            let w = cx.one(who).map_err(|e| e.1)?;
            deps.nodes.push(w);
            let (lo, hi) = relate::actor_region(cx.g, cx.d, w)
                .ok_or_else(|| format!("{who} has no position"))?;
            let mut geo = cx.geo();
            let (mg, pt_t, pt_s) =
                relate::reach(&mut geo, m0, lo, hi, *shoulder, *arm).ok_or("no geometry")?;
            let mut o = margin_out(Op::Ge, *arm - mg, 0.0, "m", 0.1);
            o.value = *arm - mg; // distance
            o.limit = *arm;
            o.margin = mg;
            o.holds = Some(mg >= 0.0);
            o.subject = Some(m0);
            if mg < 0.0 {
                let d = (pt_s - pt_t).normalize_or(V3::Z) * (-mg + 0.005);
                o.repair = Some(format!("move {} by {}", name(cx, m0), by(d)));
            }
            Ok(o)
        }
        Claim::Sees { cam, op, frac, .. } => {
            let cid = cx.one(cam).map_err(|e| e.1)?;
            deps.nodes.push(cid);
            let fc = view::camera(cx.g, cid, 160)?;
            // Occluders lie between the eye and the subject.
            let (lo, hi) = bounds_of(cx, &u.members);
            let eye = cx.d.rules.to_up(fc.world_from_camera.translation);
            let (ulo, uhi) = (cx.d.rules.to_up(lo), cx.d.rules.to_up(hi));
            let (ulo, uhi) = (ulo.min(uhi), ulo.max(uhi));
            deps.boxes.push((
                ulo.min(eye) - V3::splat(0.05),
                uhi.max(eye) + V3::splat(0.05),
            ));
            let subject = group_or_single(cx, &u.members);
            let mut geo = cx.geo();
            let vis = match subject {
                Some(s) => view::visibility(&mut geo, &fc, s),
                None => return Err("sees: name one thing or one group".into()),
            };
            let mut o = margin_out(*op, vis.share, *frac, "%", frac.max(0.01));
            o.prov = Prov::Sampled {
                err: vis.err,
                unit: "%",
            };
            o.subject = Some(m0);
            if o.holds == Some(false) {
                let lens =
                    cx.g.node(cid)
                        .params
                        .text
                        .get("lens_mm")
                        .and_then(|v| v.parse::<f64>().ok())
                        .unwrap_or(50.0);
                o.repair = Some(
                    if vis.in_frame >= 0.999 && vis.visible > 0.9 && matches!(op, Op::Ge | Op::Gt) {
                        // Share grows with the square of the focal length while in frame.
                        let mut l = lens * (frac / vis.share.max(1e-6)).sqrt() * 1.02;
                        let mut fc2 = fc.clone();
                        for _ in 0..6 {
                            fc2.lens_mm = l;
                            let mut geo = cx.geo();
                            let v2 = view::visibility(&mut geo, &fc2, subject.unwrap_or(m0));
                            if v2.share >= *frac {
                                break;
                            }
                            l *= 1.05;
                        }
                        format!("set {} lens_mm={}", name(cx, cid), trim(l, 1))
                    } else if let Some((h, f)) = vis.hidden_by.first() {
                        format!(
                            "move {} out of view (hides {} of it)",
                            name(cx, *h),
                            pct(*f)
                        )
                    } else {
                        format!(
                            "aim {} at {} (in frame {})",
                            name(cx, cid),
                            name(cx, m0),
                            pct(vis.in_frame)
                        )
                    },
                );
            }
            Ok(o)
        }
        Claim::Fits { opening, .. } => {
            let oid = cx.one(opening).map_err(|e| e.1)?;
            deps.nodes.push(oid);
            let fa = frame(cx.g, m0).ok_or("no geometry")?;
            let fo = frame(cx.g, oid).ok_or_else(|| format!("{opening} has no geometry"))?;
            let mut a = [fa.half.x * 2.0, fa.half.y * 2.0, fa.half.z * 2.0];
            let mut w = [fo.half.x * 2.0, fo.half.y * 2.0, fo.half.z * 2.0];
            a.sort_by(f64::total_cmp);
            w.sort_by(|x, y| y.total_cmp(x));
            let (wl, ws) = (w[0], w[1]);
            let mg = (ws - a[0]).min(wl - a[1]);
            let mut o = margin_out(Op::Ge, mg, 0.0, "m", 0.05);
            o.value = mg;
            o.subject = Some(m0);
            if mg < 0.0 {
                let k = (ws / a[0]).min(wl / a[1]) * 0.995;
                let s0 = cx.g.node(m0).params.scale;
                o.repair = Some(format!(
                    "set {} scale={} (or a wider opening)",
                    name(cx, m0),
                    trim(s0 * k, 4)
                ));
                o.why = format!(
                    "smallest section {}x{} vs opening {}x{}",
                    len(a[0]),
                    len(a[1]),
                    len(ws),
                    len(wl)
                );
            }
            Ok(o)
        }
        Claim::Mass { op, kg: limit, .. } => {
            let mut geo = cx.geo();
            let mp = mass_props(&mut geo, &u.members);
            let mut o = margin_out(*op, mp.mass, *limit, "kg", limit.abs().max(0.1));
            o.prov = mp.prov;
            o.subject = Some(m0);
            if o.holds == Some(false) {
                let masses: Vec<(NodeId, f64)> = u
                    .members
                    .iter()
                    .map(|&x| (x, cx.d.local(cx.g, x).mass))
                    .collect();
                let heavy = masses
                    .iter()
                    .max_by(|x, y| x.1.total_cmp(&y.1))
                    .map_or(m0, |x| x.0);
                let mh = cx.d.local(cx.g, heavy).mass;
                let need = mh + (*limit - mp.mass);
                o.repair = Some(if need > 0.0 {
                    format!("set {} mass={}kg", name(cx, heavy), trim(need, 3))
                } else {
                    format!("remove {} from {}", kg(-need + mh), name(cx, m0))
                });
            }
            Ok(o)
        }
        Claim::Size { key, op, v, .. } => {
            let (lo, hi) = bounds_of(cx, &u.members);
            let d = hi - lo;
            let up = cx.d.rules.up_axis;
            let (val, lim) = match key {
                SizeKey::Height => (d[up], v.x),
                SizeKey::Width => (d.x, v.x),
                SizeKey::Depth => (d.y, v.x),
                SizeKey::All => {
                    // The tightest axis decides.
                    let ms = (0..3)
                        .map(|k| (op.margin(d[k], v[k]), k))
                        .min_by(|a, b| a.0.total_cmp(&b.0));
                    let k = ms.map_or(0, |x| x.1);
                    (d[k], v[k])
                }
            };
            let mut o = margin_out(*op, val, lim, "m", lim.abs().max(1e-3));
            o.subject = Some(m0);
            if o.holds == Some(false) && u.members.len() == 1 && val > 0.0 {
                let s0 = cx.g.node(m0).params.scale;
                let target = match op {
                    Op::Le | Op::Lt => lim * 0.999,
                    Op::Ge | Op::Gt => lim * 1.001,
                    Op::Eq(_) => lim,
                };
                o.repair = Some(format!(
                    "set {} scale={}",
                    name(cx, m0),
                    trim(s0 * target / val, 4)
                ));
            }
            Ok(o)
        }
        Claim::Count { n, stem: st, .. } => {
            deps.containers.push(m0);
            let ms: Vec<NodeId> = things_of(cx.g, m0)
                .into_iter()
                .filter(|&t| stem(&cx.g.node(t).name) == st.as_str())
                .collect();
            deps.nodes.clear();
            deps.nodes.push(m0);
            let k = ms.len();
            let mut o = margin_out(Op::Eq(0.0), k as f64, *n as f64, "n", (*n as f64).max(1.0));
            o.margin = -((k as f64 - *n as f64).abs());
            o.holds = Some(k == *n);
            o.subject = Some(m0);
            if k < *n {
                let here: HashSet<String> = ms.iter().map(|&t| cx.g.path(t)).collect();
                let base = cx.g.path(m0);
                let gone: Vec<(&String, &FrozenNode)> = fz
                    .nodes
                    .iter()
                    .filter(|(p, _)| p.starts_with(&base) && !here.contains(*p))
                    .collect();
                let like = ms.first().map(|&t| name(cx, t));
                o.repair = Some(match (gone.first(), like) {
                    (Some((p, f)), Some(l)) => format!(
                        "make {} like {} at {}{}",
                        short_path(cx.g, p),
                        l,
                        pt(f.pos),
                        if *n - k > 1 {
                            format!(" (+{} more)", n - k - 1)
                        } else {
                            String::new()
                        }
                    ),
                    (_, Some(l)) => {
                        // A free name, and a place: the gap of a row (a progression with one
                        // missing step), else a free spot found by `put ... in`.
                        let path = cx.g.path(m0);
                        let free = (1..)
                            .map(|i| format!("{st}_{i}"))
                            .find(|nm| cx.g.child(m0, nm).is_none())
                            .unwrap_or_else(|| format!("{st}_new"));
                        match row_gap(cx, &ms) {
                            Some(p) => format!("make {path}/{free} like {l} at {}", pt(p)),
                            None => {
                                let p0 = cx.g.node(ms[0]).params.pose.translation;
                                format!("make {path}/{free} like {l} at {}; put {path}/{free} in {path}", pt(p0))
                            }
                        }
                    }
                    _ => format!("add {} {} to {}", n - k, st, name(cx, m0)),
                });
            } else if k > *n {
                let last = *ms.last().ok_or("members")?;
                o.repair = Some(format!(
                    "drop {}{}",
                    name(cx, last),
                    if k - n > 1 {
                        format!(" (+{} more)", k - n - 1)
                    } else {
                        String::new()
                    }
                ));
            }
            Ok(o)
        }
        Claim::Symmetric { tol, .. } => {
            deps.containers.push(m0);
            let ts = things_of(cx.g, m0);
            deps.nodes.extend(ts.iter().copied());
            let (axis, off) = fz.plane.ok_or("no symmetry plane stored")?;
            let (e, fix) = sym_err(cx, &ts, axis, off);
            let mut o = margin_out(Op::Le, e, *tol, "m", tol.max(1e-3));
            o.subject = fix.map(|f| f.0).or(Some(m0));
            o.why = format!("about {}={}", ["x", "y", "z"][axis], trim(off, 4));
            if o.holds == Some(false) {
                if let Some((t, v)) = fix {
                    o.repair = Some(format!("move {} by {}", name(cx, t), by(v)));
                }
            }
            Ok(o)
        }
        Claim::Coaxial { b, tol, .. } | Claim::Aligned { b, tol, .. } => {
            let bid = cx.one(b).map_err(|e| e.1)?;
            deps.nodes.push(bid);
            let fa = frame(cx.g, m0).ok_or("no geometry")?;
            let fb = frame(cx.g, bid).ok_or_else(|| format!("{b} has no geometry"))?;
            let al = align(&fa, &fb);
            let coax = matches!(c, Claim::Coaxial { .. });
            let mut o = if coax {
                let mut o = margin_out(Op::Le, al.axis_offset, *tol, "m", tol.max(1e-4));
                if al.par_dev > 0.5f64.to_radians() {
                    o.holds = Some(false);
                    o.margin = o.margin.min(-1e-6);
                    o.why = format!("axes {} apart", deg(al.par_dev));
                }
                o
            } else {
                margin_out(Op::Le, al.par_dev, *tol, "deg", tol.max(1e-3))
            };
            o.subject = Some(m0);
            if o.holds == Some(false) {
                o.repair = Some(if coax && al.par_dev <= 0.5f64.to_radians() {
                    format!("move {} by {}", name(cx, bid), by(-al.coax_fix))
                } else {
                    format!(
                        "turn {} by {} to parallel (no turn statement yet)",
                        name(cx, bid),
                        deg(al.par_dev)
                    )
                });
            }
            Ok(o)
        }
        Claim::Same { b, .. } => {
            let bid = cx.one(b).map_err(|e| e.1)?;
            deps.nodes.push(bid);
            let fa = crate::query::compare::facts(cx.g, cx.d, m0);
            let fb = crate::query::compare::facts(cx.g, cx.d, bid);
            let diff = crate::query::compare::diff(&fb, &fa, false);
            let n = diff.len();
            let mut o = margin_out(Op::Eq(0.0), n as f64, 0.0, "n", 1.0);
            o.holds = Some(n == 0);
            o.margin = -(n as f64);
            o.subject = Some(m0);
            if n > 0 {
                o.why = diff.join("; ");
                let mut fixes = Vec::new();
                if fa.material != fb.material {
                    fixes.push(format!(
                        "set {} material={}",
                        name(cx, m0),
                        fb.material.clone().unwrap_or_else(|| "auto".into())
                    ));
                }
                if let (Some(da), Some(db)) = (fa.dims, fb.dims) {
                    let k = db.x / da.x.max(1e-12);
                    if (da * k - db).abs().max_element() < 1e-6 && (k - 1.0).abs() > 1e-9 {
                        fixes.push(format!(
                            "set {} scale={}",
                            name(cx, m0),
                            trim(cx.g.node(m0).params.scale * k, 5)
                        ));
                    }
                }
                if (fa.mass - fb.mass).abs() > 1e-9
                    && fa.material == fb.material
                    && fa.dims == fb.dims
                {
                    fixes.push(format!("set {} mass={}kg", name(cx, m0), trim(fb.mass, 4)));
                }
                o.repair = (!fixes.is_empty()).then(|| fixes.join(" ; "));
            }
            Ok(o)
        }
        Claim::Inside { b, .. } => {
            let bid = cx.one(b).map_err(|e| e.1)?;
            deps.nodes.push(bid);
            let mut geo = cx.geo();
            let si = geo.solid(m0).ok_or("no geometry")?;
            let so = geo
                .solid(bid)
                .ok_or_else(|| format!("{b} has no geometry"))?;
            let f = relate::inside_frac(&si, &so).ok_or_else(|| format!("{b} is not closed"))?;
            // Protrusion: the largest move of a point outside back to the surface.
            let mut worst = V3::ZERO;
            if f < 1.0 {
                for p in si.points() {
                    if !so.contains(p) {
                        let q = so.project(p);
                        if (q - p).length() > worst.length() {
                            worst = q - p;
                        }
                    }
                }
            }
            let mut o = margin_out(Op::Ge, f, 1.0, "%", 1.0);
            o.margin = if f >= 1.0 {
                0.0
            } else {
                -worst.length().max(1e-6)
            };
            o.unit = "%";
            o.subject = Some(m0);
            if f < 1.0 {
                o.why = format!(
                    "{} of it outside by up to {}",
                    pct(1.0 - f),
                    len(worst.length())
                );
                o.repair = Some(format!(
                    "move {} by {}",
                    name(cx, m0),
                    by(worst * 1.0 + worst.normalize_or(V3::ZERO) * 1e-3)
                ));
            }
            Ok(o)
        }
        Claim::Unchanged { .. } => {
            deps.containers.push(m0);
            let mut changed: Vec<String> = Vec::new();
            let mut first_fix = None;
            let mut now: HashSet<String> = HashSet::new();
            for x in std::iter::once(m0).chain(cx.g.descendants(m0)) {
                deps.nodes.push(x);
                let p = cx.g.path(x);
                let n = cx.g.node(x);
                match fz.nodes.get(&p) {
                    Some(f) if f.hash == n.own_hash => {}
                    Some(f) => {
                        if first_fix.is_none() {
                            let pp = &n.params;
                            first_fix = Some(if (pp.pose.translation - f.pos).length() > 1e-9 {
                                format!("set {} pos={}", name(cx, x), pt(f.pos))
                            } else if pp.material != f.material {
                                format!(
                                    "set {} material={}",
                                    name(cx, x),
                                    f.material.clone().unwrap_or_else(|| "auto".into())
                                )
                            } else if (pp.scale - f.scale).abs() > 1e-12 {
                                format!("set {} scale={}", name(cx, x), trim(f.scale, 6))
                            } else if pp.mass != f.mass {
                                format!(
                                    "set {} mass={}",
                                    name(cx, x),
                                    f.mass
                                        .map_or("auto".into(), |m| format!("{}kg", trim(m, 6)))
                                )
                            } else {
                                format!("revert {} (tx)", name(cx, x))
                            });
                        }
                        changed.push(p.clone());
                    }
                    None => changed.push(format!("+{p}")),
                }
                now.insert(p);
            }
            for p in fz.nodes.keys() {
                if !now.contains(p) {
                    changed.push(format!("-{p}"));
                    if first_fix.is_none() {
                        first_fix = Some(format!("restore {p} (tx revert)"));
                    }
                }
            }
            let n = changed.len();
            let mut o = margin_out(Op::Eq(0.0), n as f64, 0.0, "n", 1.0);
            o.holds = Some(n == 0);
            o.margin = -(n as f64);
            o.subject = Some(m0);
            if n > 0 {
                o.why = format!(
                    "{n} node(s) changed: {}",
                    changed
                        .iter()
                        .take(3)
                        .map(|p| short_path(cx.g, p.trim_start_matches(['+', '-'])))
                        .collect::<Vec<_>>()
                        .join(", ")
                );
                o.repair = first_fix;
            }
            Ok(o)
        }
        Claim::DoorClear { .. } => {
            let tol = cx.d.rules.contact_tol.max(0.01);
            let depth_zone = cx.d.rules.door_clear;
            let f = frame(cx.g, m0).ok_or("no geometry")?;
            let up = cx.d.rules.from_up(V3::Z);
            let mut horiz: Vec<(usize, f64)> = (0..3)
                .filter(|&k| f.axes[k].dot(up).abs() < 0.5)
                .map(|k| (k, f.half[k]))
                .collect();
            horiz.sort_by(|a, b| b.1.total_cmp(&a.1));
            if horiz.len() < 2 {
                return Err("not a door leaf (no horizontal width)".into());
            }
            let (kw, kt) = (horiz[0].0, horiz[1].0);
            let kz = 3 - kw - kt;
            // Zone: the leaf's width, door_clear deep on each side, from 2 cm above its foot.
            let mut half = V3::ZERO;
            half[kw] = f.half[kw];
            half[kt] = f.half[kt] + depth_zone;
            half[kz] = f.half[kz] - 0.01;
            let zone = crate::query::shape::Solid {
                id: NodeId(u32::MAX),
                pose: crate::query::measure::frame_pose(&crate::query::measure::Frame3 {
                    c: f.c + f.axes[kz] * 0.01 * f.axes[kz].dot(up).signum(),
                    axes: f.axes,
                    half,
                }),
                form: crate::query::shape::Form::Box { half },
            };
            let (zlo, zhi) = zone.aabb();
            let (ulo, uhi) = (cx.d.rules.to_up(zlo), cx.d.rules.to_up(zhi));
            deps.boxes.push((ulo.min(uhi), ulo.max(uhi)));
            let mut geo = cx.geo();
            let rest: HashSet<NodeId> = relate::touching(&mut geo, m0, tol)
                .into_iter()
                .map(|t| t.0)
                .collect();
            let mut worst: Option<(f64, NodeId, V3)> = None;
            for o in near_box(geo.d, zlo, zhi, 0.0) {
                if o == m0 || rest.contains(&o) {
                    continue;
                }
                let Some(so) = geo.solid(o) else { continue };
                let sp = sep(&zone, &so);
                if sp.dist < -1e-4 && worst.is_none_or(|w| -sp.dist > w.0) {
                    worst = Some((-sp.dist, o, sp.normal * (-sp.dist + 0.005)));
                }
            }
            let depth = worst.map_or(0.0, |w| w.0);
            let mut o = margin_out(Op::Le, depth, 0.0, "m", 0.05);
            o.subject = Some(m0);
            if let Some((d, b, v)) = worst {
                o.why = format!("{} {} into the clear zone", name(cx, b), len(d));
                o.repair = Some(format!("move {} by {}", name(cx, b), by(v)));
            }
            Ok(o)
        }
        Claim::Top { op, limit, .. } => {
            let (lo, hi) = cx.d.bounds(m0).ok_or("no geometry")?;
            // The floor beneath: the highest floor-like thing under the footprint.
            let col = cx.d.in_box(
                V3::new(lo.x, lo.y, cx.d.rules.ground - 1.0),
                V3::new(hi.x, hi.y, lo.z + 1e-6),
            );
            let mut floor = cx.d.rules.ground;
            for f in col {
                if f == m0 {
                    continue;
                }
                if let Some((flo, fhi)) = cx.d.bounds(f) {
                    let floorlike = (fhi.x - flo.x) * (fhi.y - flo.y) > 4.0 && fhi.z - flo.z < 0.5;
                    if floorlike && fhi.z <= lo.z + 1e-6 && fhi.z > floor {
                        floor = fhi.z;
                    }
                }
            }
            deps.boxes.push((
                V3::new(lo.x, lo.y, cx.d.rules.ground - 1.0),
                hi + V3::splat(1e-3),
            ));
            let v = hi.z - floor;
            let mut o = margin_out(*op, v, *limit, "m", limit.abs().max(0.1));
            o.subject = Some(m0);
            if o.holds == Some(false) {
                let dz = *limit - v
                    + if matches!(op, Op::Le | Op::Lt) {
                        -0.005
                    } else {
                        0.005
                    };
                let below = thing_below(cx, m0);
                let mv = cx.d.rules.from_up(V3::new(0.0, 0.0, dz));
                o.repair = Some(match below {
                    Some(b)
                        if dz < 0.0
                            && cx
                                .d
                                .bounds(b)
                                .is_some_and(|(_, bh)| bh.z - floor + (hi.z - lo.z) <= *limit) =>
                    {
                        format!("put {} on {}", name(cx, m0), name(cx, b))
                    }
                    _ => format!("move {} by {}", name(cx, m0), by(mv)),
                });
            }
            Ok(o)
        }
        Claim::Uniform { .. } => {
            deps.containers.push(m0);
            let ks: Vec<NodeId> =
                cx.g.node(m0)
                    .children
                    .iter()
                    .copied()
                    .filter(|&x| crate::graph::derive::is_thing(cx.g, x))
                    .collect();
            deps.nodes.extend(ks.iter().copied());
            let mut by_stem: BTreeMap<String, Vec<NodeId>> = BTreeMap::new();
            for &k in &ks {
                by_stem
                    .entry(stem(&cx.g.node(k).name).to_string())
                    .or_default()
                    .push(k);
            }
            let mut odd: Vec<(NodeId, String)> = Vec::new();
            for v in by_stem.values().filter(|v| v.len() >= 2) {
                let mut cnt: BTreeMap<String, usize> = BTreeMap::new();
                for &k in v {
                    *cnt.entry(cx.g.node(k).params.material.clone().unwrap_or_default())
                        .or_insert(0) += 1;
                }
                let maj = cnt
                    .iter()
                    .max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(a.0)))
                    .map(|x| x.0.clone())
                    .unwrap_or_default();
                for &k in v {
                    if cx.g.node(k).params.material.clone().unwrap_or_default() != maj {
                        odd.push((k, maj.clone()));
                    }
                }
            }
            let n = odd.len();
            let mut o = margin_out(Op::Eq(0.0), n as f64, 0.0, "n", 1.0);
            o.holds = Some(n == 0);
            o.margin = -(n as f64);
            o.subject = odd.first().map(|x| x.0).or(Some(m0));
            if let Some((k, m)) = odd.first() {
                o.why = format!(
                    "{} is {}, its kind is {m}",
                    name(cx, *k),
                    cx.g.node(*k)
                        .params
                        .material
                        .clone()
                        .unwrap_or_else(|| "-".into())
                );
                o.repair = Some(format!(
                    "set {} material={}",
                    name(cx, *k),
                    if m.is_empty() { "auto" } else { m }
                ));
            }
            Ok(o)
        }
        Claim::Spaced { pitch, tol, .. } => {
            let ts = &u.members;
            if ts.len() < 2 {
                return Err("spaced needs two or more members".into());
            }
            let cs: Vec<(NodeId, V3)> = ts
                .iter()
                .filter_map(|&t| world_bounds(cx.d, t).map(|(a, b)| (t, (a + b) * 0.5)))
                .collect();
            let (lo, hi) = cs.iter().fold(
                (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
                |(l, h), c| (l.min(c.1), h.max(c.1)),
            );
            let span = hi - lo;
            let k = (0..3)
                .max_by(|&a, &b| span[a].total_cmp(&span[b]))
                .unwrap_or(0);
            let mut sorted = cs;
            sorted.sort_by(|a, b| a.1[k].total_cmp(&b.1[k]));
            let mut worst = (0.0f64, None);
            for w in sorted.windows(2) {
                let s = w[1].1[k] - w[0].1[k];
                let e = s - pitch;
                if e.abs() > worst.0.abs() {
                    worst = (e, Some(w[1].0));
                }
            }
            let mut o = margin_out(Op::Le, worst.0.abs(), *tol, "m", tol.max(1e-3));
            // The member to move: the one farthest from the best-fitting progression of the
            // stated pitch (offset = median of position − index × pitch).
            let mut offs: Vec<f64> = sorted
                .iter()
                .enumerate()
                .map(|(i, c)| c.1[k] - i as f64 * pitch)
                .collect();
            offs.sort_by(f64::total_cmp);
            let off = offs[offs.len() / 2];
            let dev: Option<(NodeId, f64)> = sorted
                .iter()
                .enumerate()
                .map(|(i, c)| (c.0, c.1[k] - i as f64 * pitch - off))
                .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()));
            o.subject = dev.map(|d| d.0).or(worst.1);
            if o.holds == Some(false) {
                if let Some((t, d)) = dev {
                    let mut v = V3::ZERO;
                    v[k] = -d;
                    o.repair = Some(format!("move {} by {}", name(cx, t), by(v)));
                }
            }
            Ok(o)
        }
    }
}

/// The missing position of a row: members collinear (within 1 mm) whose sorted spacing has
/// one gap of twice the common pitch.
fn row_gap(cx: &Cx, ms: &[NodeId]) -> Option<V3> {
    if ms.len() < 2 {
        return None;
    }
    let mut ps: Vec<V3> = ms
        .iter()
        .map(|&m| cx.g.node(m).params.pose.translation)
        .collect();
    let (lo, hi) = ps.iter().fold(
        (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
        |(l, h), p| (l.min(*p), h.max(*p)),
    );
    let span = hi - lo;
    let k = (0..3).max_by(|&a, &b| span[a].total_cmp(&span[b]))?;
    if (0..3).any(|j| j != k && span[j] > 1e-3) {
        return None;
    }
    ps.sort_by(|a, b| a[k].total_cmp(&b[k]));
    let gaps: Vec<f64> = ps.windows(2).map(|w| w[1][k] - w[0][k]).collect();
    let mut sorted = gaps.clone();
    sorted.sort_by(f64::total_cmp);
    let pitch = sorted[sorted.len() / 2];
    let i = gaps.iter().position(|g| (g - 2.0 * pitch).abs() <= 1e-3)?;
    if gaps
        .iter()
        .enumerate()
        .any(|(j, g)| j != i && (g - pitch).abs() > 1e-3)
    {
        return None;
    }
    let mut p = ps[i];
    p[k] += pitch;
    Some(p)
}

fn short_path(g: &Graph, p: &str) -> String {
    match g.resolve(p) {
        Ok(id) => crate::graph::project::short(g, id),
        Err(_) => p.to_string(),
    }
}

/// A single node standing for a set: the one member, or their common parent when the set is
/// exactly that container's things.
fn group_or_single(cx: &Cx, ms: &[NodeId]) -> Option<NodeId> {
    if ms.len() == 1 {
        return Some(ms[0]);
    }
    let p = cx.g.node(ms[0]).parent?;
    let all = things_of(cx.g, p);
    (all.len() == ms.len()).then_some(p)
}

fn thing_below(cx: &mut Cx, id: NodeId) -> Option<NodeId> {
    let (lo, hi) = cx.d.bounds(id)?;
    let mid = 0.5 * (lo.z + hi.z);
    let mut best: Option<(f64, NodeId)> = None;
    let cand =
        cx.d.in_box(V3::new(lo.x, lo.y, lo.z - 50.0), V3::new(hi.x, hi.y, mid));
    for o in cand {
        if o == id {
            continue;
        }
        if let Some((_, ohi)) = cx.d.bounds(o) {
            // Its top is below the thing's middle (the thing may have sunk into it).
            if ohi.z <= mid && best.is_none_or(|b| ohi.z > b.0) {
                best = Some((ohi.z, o));
            }
        }
    }
    best.map(|b| b.1)
}

/// Horizontal move bringing a thing's centre of mass over the centroid of its supports.
fn over_support(cx: &mut Cx, id: NodeId) -> V3 {
    let mut geo = cx.geo();
    let ps = relate::patches(&mut geo, id);
    let l = cx.d.local(cx.g, id).clone();
    let c = cx.d.rules.to_up(l.com);
    let (mut sx, mut sy, mut sa) = (0.0, 0.0, 0.0);
    for p in &ps {
        let a = ((p.hi[0] - p.lo[0]) * (p.hi[1] - p.lo[1])).max(1e-9);
        sx += a * 0.5 * (p.lo[0] + p.hi[0]);
        sy += a * 0.5 * (p.lo[1] + p.hi[1]);
        sa += a;
    }
    if sa <= 0.0 {
        return V3::ZERO;
    }
    cx.d.rules
        .from_up(V3::new(sx / sa - c.x, sy / sa - c.y, 0.0))
}

/// Travel of a set's centre over a motion: the largest distance from its start position,
/// sampled with golden refinement, and the error bound.
fn travel(cx: &mut Cx, ms: &[NodeId], over: &str, deps: &mut Deps) -> Result<(f64, f64), String> {
    let motions = cx.motions;
    let m = motions
        .get(over)
        .ok_or_else(|| format!("needs motion '{over}' (motions come from mates and drives)"))?;
    deps.nodes.extend(m.moved());
    let centre = |cx: &Cx, t: f64| -> V3 {
        let mut c = V3::ZERO;
        let mut n: f64 = 0.0;
        for &id in ms {
            if let Some(f) = frame(cx.g, id) {
                let p0 = cx.g.node(id).params.pose;
                let p = m.pose_at(cx.g, id, t).unwrap_or(p0);
                let local = p0.inverse_transform_point(f.c);
                c += p.transform_point(local);
                n += 1.0;
            }
        }
        c / n.max(1.0)
    };
    let (t0, t1) = m.range();
    let n = 256;
    let start = centre(cx, t0);
    let mut best = 0.0f64;
    for k in 0..=n {
        let t = t0 + (t1 - t0) * k as f64 / n as f64;
        best = best.max((centre(cx, t) - start).length());
    }
    let v: f64 = ms
        .iter()
        .map(|&i| m.speed_bound(cx.g, cx.d, i))
        .fold(0.0, f64::max);
    let _ = Pose::IDENTITY;
    Ok((best, v * (t1 - t0).abs() / n as f64 / 2.0))
}
