//! Inference of candidate expectations: what the engine can measure about the world as it is,
//! proposed for the agent to accept or drop in one statement (`expect accept 1-6,9`).
//!
//! Families (each with an exact acceptance test, so near-misses are not proposed):
//!
//! | family | proposed when | claim |
//! |---|---|---|
//! | symmetry | every thing of a group has a same-shape mirror partner about the group's centre plane within 1 mm, ≥ 2 pairs | `G symmetric about x` |
//! | pattern | ≥ 3 same-shape siblings with one stem, centres on a line within 1 mm, equal pitch within 1 mm | `G/stem_* spaced 0.42m` |
//! | coaxial | two things in contact (≤ 1 mm) with unique, parallel principal axes (< 0.05°), lines within 0.1 mm | `A coaxial B` |
//! | support | a dynamic thing (or a same-stem row) resting on one supporter that is not a floor (> 4 m², < 0.5 m tall) | `G/book_* on shelf` |
//! | clearance | a non-touching pair 1–10 cm apart | `gap A to B >= half of it` |
//! | count | a group with ≥ 2 things of one stem | `G has 3 stools` |
//! | containment | a thing fully inside a closed solid | `A inside B` |
//! | framing | a camera's largest non-static subject | `cam sees X >= 80 % of its share` |
//!
//! Ranking: how much a claim constrains (members it ties × family weight); claims already
//! stated and duplicates are removed.

use std::collections::{BTreeMap, HashSet};

use super::eval::sym_err;
use super::session::Candidate;
use super::Expectations;
use crate::graph::derive::is_thing;
use crate::graph::store::{stem, Graph, Kind, NodeId};
use crate::math::V3;
use crate::query::fmt::{len_stmt, pct, trim};
use crate::query::measure::{align, frame, principal_axis};
use crate::query::shape::{aabb_gap, world_bounds};
use crate::query::{relate, view, Cx};
use crate::types::BodyKind;

/// Tolerances of the acceptance tests.
pub const SYM_TOL: f64 = 1e-3;
pub const PITCH_TOL: f64 = 1e-3;
pub const LINE_TOL: f64 = 1e-3;
pub const COAX_TOL: f64 = 1e-4;

fn dynamic(g: &Graph, id: NodeId) -> bool {
    g.node(id).params.role == Some(BodyKind::Dynamic)
}

/// Containers to look at: `scope` and every group below it.
fn groups(g: &Graph, scope: NodeId) -> Vec<NodeId> {
    std::iter::once(scope)
        .chain(g.descendants(scope))
        .filter(|&x| g.node(x).alive && g.node(x).kind.is_container() && !g.node(x).library)
        .collect()
}

/// Direct thing children of a container.
fn kids(g: &Graph, c: NodeId) -> Vec<NodeId> {
    g.node(c)
        .children
        .iter()
        .copied()
        .filter(|&x| is_thing(g, x))
        .collect()
}

fn centre(cx: &Cx, id: NodeId) -> Option<V3> {
    world_bounds(cx.d, id).map(|(a, b)| (a + b) * 0.5)
}

/// All candidates in `scope` (unranked, unfiltered).
pub fn all(cx: &mut Cx, scope: NodeId) -> Vec<Candidate> {
    let g = cx.g;
    let mut out = Vec::new();
    let gs = groups(g, scope);
    for &c in &gs {
        let ks = kids(g, c);
        if ks.is_empty() {
            continue;
        }
        let cname = cx.name(c);
        // Same-stem runs.
        let mut by_stem: BTreeMap<String, Vec<NodeId>> = BTreeMap::new();
        for &k in &ks {
            by_stem
                .entry(stem(&g.node(k).name).to_string())
                .or_default()
                .push(k);
        }
        // Counts.
        for (st, v) in &by_stem {
            if v.len() >= 2 {
                out.push(Candidate {
                    claim: format!(
                        "{} has {} {}",
                        g.path(c),
                        v.len(),
                        super::claim::plural(st, v.len())
                    ),
                    why: format!("{} {st} in {cname} now", v.len()),
                    score: v.len() as f64 * 1.0,
                    kind: "count".into(),
                    conf: 0.0,
                });
            }
        }
        // Patterns: same stem, same shape, collinear, equal pitch.
        for (st, v) in &by_stem {
            if v.len() < 3 {
                continue;
            }
            let h0 = g.geom(v[0]).map(|x| x.hash);
            if !v.iter().all(|&k| {
                g.geom(k).map(|x| x.hash) == h0
                    && (g.node(k).params.scale - g.node(v[0]).params.scale).abs() < 1e-9
            }) {
                continue;
            }
            let cs: Vec<(NodeId, V3)> = v
                .iter()
                .filter_map(|&k| centre(cx, k).map(|p| (k, p)))
                .collect();
            if cs.len() != v.len() {
                continue;
            }
            let (lo, hi) = cs.iter().fold(
                (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
                |(l, h), c| (l.min(c.1), h.max(c.1)),
            );
            let span = hi - lo;
            let ax = (0..3)
                .max_by(|&a, &b| span[a].total_cmp(&span[b]))
                .unwrap_or(0);
            let others: Vec<usize> = (0..3).filter(|&k| k != ax).collect();
            if others.iter().any(|&k| span[k] > LINE_TOL) {
                continue;
            }
            let mut s = cs.clone();
            s.sort_by(|a, b| a.1[ax].total_cmp(&b.1[ax]));
            let gaps: Vec<f64> = s.windows(2).map(|w| w[1].1[ax] - w[0].1[ax]).collect();
            let pitch = gaps.iter().sum::<f64>() / gaps.len() as f64;
            if pitch < 1e-4 || gaps.iter().any(|x| (x - pitch).abs() > PITCH_TOL) {
                continue;
            }
            // The glob must select exactly this run.
            let glob = format!("{}/{st}_*", g.path(c));
            let sel: HashSet<NodeId> = g
                .glob(&glob)
                .into_iter()
                .filter(|&x| is_thing(g, x))
                .collect();
            if sel != v.iter().copied().collect::<HashSet<_>>() {
                continue;
            }
            out.push(Candidate {
                claim: format!("{glob} spaced {}mm", trim(pitch * 1000.0, 1)),
                why: format!("{} {} in a row", v.len(), super::claim::plural(st, v.len())),
                score: v.len() as f64 * 3.0,
                kind: "pattern".into(),
                conf: 0.0,
            });
            // A row resting on one supporter.
            let sups: Vec<Vec<NodeId>> = v
                .iter()
                .map(|&k| cx.d.local(g, k).supports.clone())
                .collect();
            if let Some(first) = sups.first().and_then(|s| s.first()).copied() {
                if v.iter().all(|&k| dynamic(g, k))
                    && sups.iter().all(|s| s.len() == 1 && s[0] == first)
                    && !on_ground(cx, first)
                {
                    out.push(Candidate {
                        claim: format!("{glob} on {}", g.path(first)),
                        why: format!(
                            "{} {} rest on it",
                            v.len(),
                            super::claim::plural(st, v.len())
                        ),
                        score: v.len() as f64 * 2.0,
                        kind: "support".into(),
                        conf: 0.0,
                    });
                }
            }
        }
        // Symmetry of the group's things about its centre planes (x, y).
        if ks.len() >= 4 {
            let all_things: Vec<NodeId> = ks.clone();
            let (lo, hi) = all_things
                .iter()
                .filter_map(|&k| world_bounds(cx.d, k))
                .fold(
                    (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
                    |(l, h), (a, b)| (l.min(a), h.max(b)),
                );
            let mid = (lo + hi) * 0.5;
            for ax in 0..2 {
                let (e, _) = sym_err(cx, &all_things, ax, mid[ax]);
                if e <= SYM_TOL {
                    // Count genuine pairs (things not on the plane).
                    let pairs = all_things
                        .iter()
                        .filter(|&&k| {
                            centre(cx, k).is_some_and(|p| (p[ax] - mid[ax]).abs() > SYM_TOL)
                        })
                        .count()
                        / 2;
                    if pairs >= 2 {
                        out.push(Candidate {
                            claim: format!("{} symmetric about {}", g.path(c), ["x", "y", "z"][ax]),
                            why: format!(
                                "{pairs} mirror pairs about {}={}",
                                ["x", "y"][ax],
                                trim(mid[ax], 3)
                            ),
                            score: pairs as f64 * 4.0,
                            kind: "symmetry".into(),
                            conf: 0.0,
                        });
                    }
                }
            }
        }
    }
    // Things: supports, coaxial pairs, clearances, containment.
    let ts: Vec<NodeId> = std::iter::once(scope)
        .chain(g.descendants(scope))
        .filter(|&x| is_thing(g, x))
        .collect();
    let tset: HashSet<NodeId> = ts.iter().copied().collect();
    let mut seen_pairs: HashSet<(NodeId, NodeId)> = HashSet::new();
    for &t in &ts {
        // Single supports (rows are proposed above as patterns).
        if dynamic(g, t) {
            let sup = cx.d.local(g, t).supports.clone();
            if sup.len() == 1 && !on_ground(cx, sup[0]) {
                out.push(Candidate {
                    claim: format!("{} on {}", g.path(t), g.path(sup[0])),
                    why: format!("rests on {}", cx.name(sup[0])),
                    score: 1.5,
                    kind: "support".into(),
                    conf: 0.0,
                });
            }
        }
        let Some(bt) = world_bounds(cx.d, t) else {
            continue;
        };
        let near = crate::query::shape::near_box(cx.d, bt.0, bt.1, 0.1);
        for o in near {
            if o <= t || !tset.contains(&o) || !seen_pairs.insert((t, o)) {
                continue;
            }
            let Some(bo) = world_bounds(cx.d, o) else {
                continue;
            };
            // Coaxial.
            if let (Some(fa), Some(fb)) = (frame(g, t), frame(g, o)) {
                let (_, ua) = principal_axis(&fa);
                let (_, ub) = principal_axis(&fb);
                if ua && ub && aabb_gap(bt, bo) <= 0.05 && touching_pair(cx, t, o) {
                    let al = align(&fa, &fb);
                    if al.par_dev < 0.05f64.to_radians() && al.axis_offset <= COAX_TOL {
                        out.push(Candidate {
                            claim: format!("{} coaxial {}", g.path(t), g.path(o)),
                            why: format!("axes {} apart", len_stmt(al.axis_offset)),
                            score: 2.0,
                            kind: "coaxial".into(),
                            conf: 0.0,
                        });
                    }
                }
            }
            // Clearance kept with margin.
            let gp = aabb_gap(bt, bo);
            if (0.01..=0.1).contains(&gp) && (dynamic(g, t) || dynamic(g, o)) {
                let mut geo = cx.geo();
                let (Some(sa), Some(sb)) = (geo.solid(t), geo.solid(o)) else {
                    continue;
                };
                let d = crate::query::shape::sep(&sa, &sb).dist;
                if (0.01..=0.1).contains(&d) {
                    out.push(Candidate {
                        claim: format!(
                            "gap {} to {} >= {}",
                            g.path(t),
                            g.path(o),
                            len_stmt(round_len(d * 0.5))
                        ),
                        why: format!("{} apart now", len_stmt(d)),
                        score: 0.5,
                        kind: "clearance".into(),
                        conf: 0.0,
                    });
                }
            }
            // Containment.
            let mut geo = cx.geo();
            if let (Some(sa), Some(sb)) = (geo.solid(t), geo.solid(o)) {
                for (inner, outer) in [(&sa, &sb), (&sb, &sa)] {
                    if !outer.is_box() && relate::inside_frac(inner, outer) == Some(1.0) {
                        out.push(Candidate {
                            claim: format!("{} inside {}", g.path(inner.id), g.path(outer.id)),
                            why: "fully inside now".into(),
                            score: 2.0,
                            kind: "containment".into(),
                            conf: 0.0,
                        });
                    }
                }
            }
        }
    }
    // Cameras: the largest dynamic subject in view.
    let cams: Vec<NodeId> = std::iter::once(scope)
        .chain(g.descendants(scope))
        .filter(|&x| g.node(x).alive && g.node(x).kind == Kind::Camera)
        .collect();
    for c in cams {
        let Ok(fc) = view::camera(g, c, 96) else {
            continue;
        };
        let mut geo = cx.geo();
        let seen = view::sees(&mut geo, &fc);
        if let Some((s, sh)) = seen.shares.iter().find(|(i, _)| dynamic(g, *i)) {
            let want = (sh * 0.8 * 100.0).floor() / 100.0;
            if want >= 0.01 {
                out.push(Candidate {
                    claim: format!(
                        "{} sees {} >= {}%",
                        g.path(c),
                        g.path(*s),
                        trim(want * 100.0, 0)
                    ),
                    why: format!("{} of frame now", pct(*sh)),
                    score: 1.0,
                    kind: "framing".into(),
                    conf: 0.0,
                });
            }
        }
    }
    out
}

/// Whether two things are in contact (exact separation ≤ 1 mm): coaxial intent comes with a
/// fit (a wheel on its axle), not with a coincidence across a gap.
fn touching_pair(cx: &mut Cx, a: NodeId, b: NodeId) -> bool {
    let mut geo = cx.geo();
    match (geo.solid(a), geo.solid(b)) {
        (Some(x), Some(y)) => crate::query::shape::sep(&x, &y).dist <= 1e-3,
        _ => false,
    }
}

/// Floors and slabs: supports not worth a claim (footprint > 4 m², under 0.5 m tall).
fn on_ground(cx: &Cx, id: NodeId) -> bool {
    cx.d.bounds(id)
        .is_some_and(|(lo, hi)| (hi.x - lo.x) * (hi.y - lo.y) > 4.0 && hi.z - lo.z < 0.5)
}

/// Rounds a length to 1 mm below 1 m, else to 1 cm, without exceeding it.
fn round_len(x: f64) -> f64 {
    if x < 1.0 {
        (x * 1000.0).floor() / 1000.0
    } else {
        (x * 100.0).floor() / 100.0
    }
}

/// The top `n` candidates in the world, ranked and de-duplicated, without claims already
/// stated (and verified to hold now).
pub fn propose(cx: &mut Cx, ex: &Expectations, n: usize) -> Vec<Candidate> {
    propose_in(cx, ex, cx.g.root, n).0
}

/// Stated confidence that a candidate is the author's intent: the rate at which proposals of
/// its family held in the author's clean world, fitted (Laplace, (held + 1)/(n + 2)) on a fit
/// set — this engine's six 10³ worlds with planted defects and the foreign development split's
/// seed-21 worlds — and checked on held-out worlds (seed 22, clean seed 29); the table is in
/// `docs/world/expect.md` §11. The evidence count did not change the rate, so it is not used.
pub fn confidence(c: &Candidate) -> f64 {
    match c.kind.as_str() {
        "pattern" => 0.998,
        "symmetry" => 0.997,
        "support" => 0.995,
        "coaxial" => 0.994,
        "count" => 0.991,
        "clearance" => 0.985,
        // Families with no fitted data (containment, framing): the lowest fitted rate.
        _ => 0.985,
    }
}

/// Things a candidate names (whole paths of the claim text).
fn named(g: &Graph, claim: &str) -> Vec<NodeId> {
    claim
        .split_whitespace()
        .flat_map(|w| {
            // A glob names its members (`G/book_*`).
            if w.contains('*') {
                return g.glob(w).into_iter().filter(|&x| is_thing(g, x)).collect();
            }
            g.resolve(w)
                .ok()
                .filter(|&id| g.path(id) == w)
                .into_iter()
                .collect::<Vec<_>>()
        })
        .collect()
}

/// Proposals with the majority and without what is flagged: candidates are dropped, and
/// listed as flags, when (1) they name a thing `ask outliers` claims (conf ≥ 0.6), its object
/// or its parent's count; (2) they count a kind in a group differently from most peer groups
/// (≥ 3 groups, ≥ 75 % agree); (3) they keep a gap under a loose thing (loose things rest:
/// such a gap is a defect, not intent). Ranked by information: claims only about structure or
/// fixed things count a tenth; a symmetry of one row of identical things (implied by its
/// pattern) or of one object's own parts counts a fifth.
pub fn propose_in(
    cx: &mut Cx,
    ex: &Expectations,
    scope: NodeId,
    n: usize,
) -> (Vec<Candidate>, Vec<String>) {
    let mut v = all(cx, scope);
    let g = cx.g;
    let mut flags: Vec<String> = Vec::new();
    // (1) Things the set questions claim.
    let ids = crate::query::shape::things_of(g, scope);
    let attrs = crate::query::sets::parse_attrs(None);
    let found = crate::query::sets::outliers(cx, &ids, &attrs);
    let mut bad: HashSet<NodeId> = HashSet::new();
    for o in found.iter().filter(|o| o.conf >= 0.6) {
        bad.insert(o.id);
        bad.extend(g.descendants(o.id));
        if let Some(p) = g.node(o.id).parent {
            if crate::query::sets::is_cluster(g, p) || crate::query::sets::is_object(g, p) {
                bad.insert(p);
                bad.extend(g.descendants(p));
            }
        }
    }
    let parents: HashSet<NodeId> = bad.iter().filter_map(|&b| g.node(b).parent).collect();
    // (2) Count majorities over peer groups (same name stem and parent kind).
    let mut counts: BTreeMap<(String, String), Vec<(NodeId, usize)>> = BTreeMap::new();
    for c in &v {
        if c.kind != "count" {
            continue;
        }
        let w: Vec<&str> = c.claim.split_whitespace().collect();
        if let (Some(gp), Some(k), Some(st)) = (w.first(), w.get(2), w.get(3)) {
            if let (Ok(id), Ok(k)) = (g.resolve(gp), k.parse::<usize>()) {
                counts
                    .entry((crate::query::sets::group_key(g, id), st.to_string()))
                    .or_default()
                    .push((id, k));
            }
        }
    }
    let mut minority: BTreeMap<NodeId, String> = BTreeMap::new();
    for ((_, st), gs) in &counts {
        if gs.len() < 3 {
            continue;
        }
        let mut by: BTreeMap<usize, usize> = BTreeMap::new();
        for (_, k) in gs {
            *by.entry(*k).or_insert(0) += 1;
        }
        let (maj, m) = by
            .iter()
            .max_by_key(|x| *x.1)
            .map(|(a, b)| (*a, *b))
            .unwrap_or((0, 0));
        if m as f64 >= 0.75 * gs.len() as f64 {
            for (id, k) in gs {
                if *k != maj {
                    minority.insert(
                        *id,
                        format!("{k} {st} where {m} of {} peer groups have {maj}", gs.len()),
                    );
                }
            }
        }
    }
    v.retain(|c| {
        let ns = named(g, &c.claim);
        let first = ns.first().copied();
        let why = if ns.iter().any(|x| bad.contains(x)) {
            Some("names a thing claimed by ask outliers".to_string())
        } else if c.kind == "count" && first.is_some_and(|f| parents.contains(&f)) {
            Some("counts a group holding a thing claimed by ask outliers".to_string())
        } else if c.kind == "count" {
            first.and_then(|f| minority.get(&f).cloned())
        } else if c.kind == "clearance" && ns.len() == 2 && gap_under_loose(cx, ns[0], ns[1]) {
            Some("a gap under a loose thing (it should rest)".to_string())
        } else {
            None
        };
        match why {
            Some(w) => {
                flags.push(format!("{} -- {w}", super::display(g, &c.claim)));
                false
            }
            None => true,
        }
    });
    // Information: structure and fixed things say little; a row's symmetry is its pattern; an
    // object's own symmetry is its model's.
    let patterned: HashSet<String> = v
        .iter()
        .filter(|c| c.kind == "pattern")
        .filter_map(|c| {
            let glob = c.claim.split_whitespace().next()?;
            glob.rsplit_once('/').map(|x| x.0.to_string())
        })
        .collect();
    for c in &mut v {
        let ns = named(g, &c.claim);
        // A count is about its counted things; other claims about everything they name.
        let counted: Option<Vec<NodeId>> = (c.kind == "count")
            .then(|| {
                let st = c.claim.split_whitespace().nth(3)?;
                let grp = *ns.first()?;
                Some(
                    kids(g, grp)
                        .into_iter()
                        .filter(|&k| super::claim::plural(stem(&g.node(k).name), 2) == st)
                        .collect(),
                )
            })
            .flatten();
        let things: Vec<NodeId> = counted.unwrap_or_else(|| {
            ns.iter()
                .flat_map(|&x| {
                    if is_thing(g, x) {
                        vec![x]
                    } else {
                        crate::query::shape::things_of(g, x)
                    }
                })
                .collect()
        });
        let fixed = !things.is_empty()
            && things
                .iter()
                .all(|&t| !dynamic(g, t) || crate::query::sets::structure(cx, t));
        if fixed {
            c.score *= 0.1;
        }
        if c.kind == "symmetry" {
            if let Some(&grp) = ns.first() {
                let one_stem = {
                    let st: HashSet<&str> = kids(g, grp)
                        .iter()
                        .map(|&k| stem(&g.node(k).name))
                        .collect();
                    st.len() == 1
                };
                if (one_stem && patterned.contains(&g.path(grp)))
                    || crate::query::sets::is_object(g, grp)
                {
                    c.score *= 0.2;
                }
            }
        }
    }
    let stated: HashSet<String> = ex.live().map(|e| e.text.clone()).collect();
    let mut seen: HashSet<String> = HashSet::new();
    v.retain(|c| {
        let canon = super::claim::parse(&c.claim)
            .map(|x| super::claim::print(&x))
            .unwrap_or_default();
        !canon.is_empty() && !stated.contains(&canon) && seen.insert(canon)
    });
    // Members of accepted patterns need no single support claims.
    let rows: Vec<String> = v
        .iter()
        .filter(|c| c.kind == "support" && c.claim.contains("_* on "))
        .map(|c| c.claim.split("_* on ").next().unwrap_or("").to_string())
        .collect();
    v.retain(|c| {
        !(c.kind == "support"
            && !c.claim.contains("_* on ")
            && rows.iter().any(|r| c.claim.starts_with(&format!("{r}_"))))
    });
    // Repetition says less each time: the k-th claim of one shape (its first path replaced by
    // the path's peer-group key) counts 1/(1+k).
    v.sort_by(|a, b| b.score.total_cmp(&a.score).then(a.claim.cmp(&b.claim)));
    let mut shapes: BTreeMap<String, usize> = BTreeMap::new();
    for c in &mut v {
        let mut w = c.claim.split_whitespace();
        let head = w.next().unwrap_or("");
        let key = g
            .resolve(head)
            .ok()
            .map_or(head.to_string(), |id| crate::query::sets::group_key(g, id));
        let shape = format!("{key} {}", w.collect::<Vec<_>>().join(" "));
        let k = shapes.entry(shape).or_insert(0);
        c.score /= 1.0 + *k as f64;
        *k += 1;
    }
    v.sort_by(|a, b| b.score.total_cmp(&a.score).then(a.claim.cmp(&b.claim)));
    // A proposal must hold where it is made: each is checked by the claim's own evaluation
    // (a family's acceptance test can be looser than the claim it writes).
    let mut kept = Vec::new();
    for c in v {
        if kept.len() >= n {
            break;
        }
        let Ok(claim) = super::claim::parse(&c.claim) else {
            continue;
        };
        let mut scratch = super::Expectations::new();
        scratch.add(cx, claim, None, 0);
        if scratch.live().all(|e| e.outcome.holds == Some(true)) {
            kept.push(c);
        }
    }
    let mut v = kept;
    for c in &mut v {
        c.conf = confidence(c);
    }
    // Short paths in the proposal text (they still resolve).
    for c in &mut v {
        c.claim = super::display(cx.g, &c.claim);
    }
    flags.sort();
    flags.dedup();
    (v, flags)
}

/// A gap under a loose thing: one of the two is dynamic and lies above the other with
/// overlapping footprints.
fn gap_under_loose(cx: &Cx, a: NodeId, b: NodeId) -> bool {
    let (Some(ba), Some(bb)) = (world_bounds(cx.d, a), world_bounds(cx.d, b)) else {
        return false;
    };
    let (ua, la) = (cx.d.rules.to_up(ba.0), cx.d.rules.to_up(ba.1));
    let (ub, lb) = (cx.d.rules.to_up(bb.0), cx.d.rules.to_up(bb.1));
    let (alo, ahi) = (ua.min(la), ua.max(la));
    let (blo, bhi) = (ub.min(lb), ub.max(lb));
    let over = alo.x < bhi.x && blo.x < ahi.x && alo.y < bhi.y && blo.y < ahi.y;
    over && ((alo.z >= bhi.z && dynamic(cx.g, a)) || (blo.z >= ahi.z && dynamic(cx.g, b)))
}
