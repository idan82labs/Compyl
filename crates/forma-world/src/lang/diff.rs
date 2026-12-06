//! The consequence diff: the reply to a patch says what followed, not what was asked.
//!
//! ```text
//! r42 table height 75->90cm · 23 nodes 0.4ms
//! +FAIL TOPPLE vase: … -> world put vase on table
//! WARN expect clear: … (from the expect track)
//! -WARN OVERLAP chair_2
//! vase rests on floor (was table) · living mass 120->138kg (+15%)
//! defaults island: oak 180x90x90cm, static, on floor
//! holds: 2 FAIL 5 WARN elsewhere · 14 expects
//! ```
//!
//! Order (salience): the header (changed parameters old -> new, recomputed nodes, time);
//! findings that appeared (FAIL, then expectation lines of the expect track, then WARN);
//! findings that cleared; derived quantities that moved beyond the threshold (support
//! changes of touched things, mass and size of their containers); defaults said once; and
//! the count of what holds. Everything is fitted to the agent's budget; with nothing notable
//! the reply is the header and the holds line (≤ 40 tokens).

use std::collections::{BTreeMap, BTreeSet};

use super::registry::ExpectLines;
use super::units;
use crate::graph::derive::{is_thing, Derived, GFinding};
use crate::graph::project::{finding_line, short};
use crate::graph::store::{Graph, NodeId};
use crate::graph::tokens::estimate;
use crate::math::V3;
use crate::types::Severity;

/// One parameter change (for the header).
#[derive(Clone, Debug, PartialEq)]
pub struct Change {
    pub subject: String,
    pub key: String,
    pub old: String,
    pub new: String,
}

/// Derived values of a node before the patch.
#[derive(Clone, Debug)]
pub struct Snap {
    pub mass: f64,
    pub dims: Option<V3>,
    pub supports: Vec<NodeId>,
    pub thing: bool,
    pub path: String,
}

/// Snapshots taken before the first op touching a node or its ancestors.
#[derive(Default)]
pub struct Before {
    pub nodes: BTreeMap<NodeId, Snap>,
}

impl Before {
    /// Snapshots `id` and its ancestors (once each; the first snapshot is pre-patch).
    pub fn snap(&mut self, g: &Graph, d: &mut Derived, id: NodeId) {
        // The thing and its two nearest containers (room, flat): the quantities a local
        // edit can move beyond a threshold. Wider containers are not snapshotted, so a local
        // edit never touches the aggregates of the whole world.
        let mut chain = vec![id];
        chain.extend(g.ancestors(id).into_iter().filter(|&a| a != g.root).take(2));
        for x in chain {
            if self.nodes.contains_key(&x) || !g.node(x).alive {
                continue;
            }
            let thing = is_thing(g, x);
            let (mass, supports) = if thing {
                let l = d.local(g, x);
                (l.mass, l.supports.clone())
            } else {
                (d.agg(g, x).mass, Vec::new())
            };
            let dims = d.agg(g, x).bounds.map(|(lo, hi)| hi - lo);
            self.nodes.insert(
                x,
                Snap {
                    mass,
                    dims,
                    supports,
                    thing,
                    path: g.path(x),
                },
            );
        }
    }
}

type FKey = (&'static str, NodeId, Option<NodeId>);

fn key(f: &GFinding) -> FKey {
    (f.code, f.subject, f.other)
}

/// Findings of the stale nodes before the patch (memo values not yet recomputed).
pub fn findings_before(g: &Graph, d: &Derived, stale: &[NodeId]) -> Vec<GFinding> {
    stale.iter().flat_map(|&x| d.peek_findings(g, x)).collect()
}

/// Findings of the stale nodes after the patch.
pub fn findings_after(g: &Graph, d: &mut Derived, stale: &[NodeId]) -> Vec<GFinding> {
    stale
        .iter()
        .filter(|&&x| g.node(x).alive)
        .flat_map(|&x| d.findings_of(g, x))
        .collect()
}

/// Everything a reply is made of.
pub struct Diff<'a> {
    pub rev: u64,
    pub dry: bool,
    pub changes: &'a [Change],
    pub made: &'a [String],
    pub dropped: &'a [(String, usize)],
    pub notes: &'a [(u32, String)],
    pub nodes: u64,
    pub ms: f64,
    pub before: &'a Before,
    pub fb: &'a [GFinding],
    pub fa: &'a [GFinding],
    pub ex: &'a ExpectLines,
    pub threshold: f64,
}

fn sev(f: &GFinding) -> &'static str {
    if f.sev == Severity::Fail {
        "FAIL"
    } else {
        "WARN"
    }
}

/// The parameter part of the header: `table height 75->90cm`, `412 things material -> oak
/// (was pine 400, walnut 12)`, `+kitchen/island`, `-chair_3 (+2 below)`.
fn header_items(g: &Graph, d: &Diff) -> Vec<String> {
    let mut items = Vec::new();
    let mut by: BTreeMap<(&str, &str), Vec<&Change>> = BTreeMap::new();
    let mut order: Vec<(&str, &str)> = Vec::new();
    for c in d.changes {
        let k = (c.key.as_str(), c.new.as_str());
        if !by.contains_key(&k) {
            order.push(k);
        }
        by.entry(k).or_default().push(c);
    }
    // One subject and nothing made or dropped: the agent named it; its leaf name suffices.
    let one = d.made.is_empty()
        && d.dropped.is_empty()
        && d.changes.windows(2).all(|w| w[0].subject == w[1].subject);
    for k in order {
        let v = &by[&k];
        let (key, new) = k;
        if v.len() == 1 {
            let mut c = v[0].clone();
            if one {
                c.subject = c
                    .subject
                    .rsplit('/')
                    .next()
                    .unwrap_or(&c.subject)
                    .to_string();
            }
            let c = &c;
            let item = if c.old.is_empty() {
                format!("{} {key} {new}", c.subject)
            } else if c.old == "-" {
                format!("{} {key}={new}", c.subject)
            } else if c.old == c.new {
                format!("{} {key} {new} (unchanged)", c.subject)
            } else {
                format!("{} {key} {}->{new}", c.subject, compact_old(&c.old, new))
            };
            items.push(item);
        } else {
            let mut olds: BTreeMap<&str, usize> = BTreeMap::new();
            for c in v {
                *olds.entry(c.old.as_str()).or_default() += 1;
            }
            let mut ol: Vec<(&str, usize)> = olds.into_iter().collect();
            ol.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(b.0)));
            let was: Vec<String> = ol
                .iter()
                .take(3)
                .map(|(o, n)| {
                    if ol.len() == 1 {
                        (*o).to_string()
                    } else {
                        format!("{o} {n}")
                    }
                })
                .collect();
            let more = if ol.len() > 3 {
                format!(" +{}", ol.len() - 3)
            } else {
                String::new()
            };
            if ol.iter().all(|x| x.0.is_empty()) {
                items.push(format!("{} things {key} {new}", v.len()));
            } else if ol.iter().all(|x| x.0 == "-") {
                items.push(format!("{} things {key}={new}", v.len()));
            } else if ol.len() == 1 && ol[0].0 == new {
                items.push(format!("{} things {key} {new} (unchanged)", v.len()));
            } else {
                items.push(format!(
                    "{} things {key} -> {new} (was {}{more})",
                    v.len(),
                    was.join(", ")
                ));
            }
        }
    }
    for m in d.made {
        let (p, tail) = m.split_once(' ').map_or((m.as_str(), ""), |x| (x.0, x.1));
        let p = g.resolve(p).map_or_else(|_| p.to_string(), |i| short(g, i));
        items.push(if tail.is_empty() {
            format!("+{p}")
        } else {
            format!("+{p} {tail}")
        });
    }
    for (p, below) in d.dropped {
        if *below > 0 {
            items.push(format!("-{p} (+{below} below)"));
        } else {
            items.push(format!("-{p}"));
        }
    }
    items
}

/// `75cm` -> `90cm` prints as `75->90cm` when both carry the same unit.
fn compact_old(old: &str, new: &str) -> String {
    let unit = |s: &str| -> String {
        s.trim_start_matches(|c: char| c.is_ascii_digit() || c == '.' || c == '-')
            .to_string()
    };
    let (uo, un) = (unit(old), unit(new));
    if !uo.is_empty() && uo == un && old.len() > uo.len() {
        old[..old.len() - uo.len()].to_string()
    } else {
        old.to_string()
    }
}

/// Renders the reply lines (fitted to `budget`) and the appeared/cleared finding keys for
/// the journal.
pub fn render(
    g: &Graph,
    dv: &mut Derived,
    d: &Diff,
    budget: usize,
) -> (Vec<String>, Vec<String>, Vec<String>) {
    let bk: BTreeSet<FKey> = d.fb.iter().map(key).collect();
    let ak: BTreeSet<FKey> = d.fa.iter().map(key).collect();
    let mut appeared: Vec<&GFinding> = d.fa.iter().filter(|f| !bk.contains(&key(f))).collect();
    let mut cleared: Vec<&GFinding> = d.fb.iter().filter(|f| !ak.contains(&key(f))).collect();
    let mut seen = BTreeSet::new();
    appeared.retain(|f| seen.insert(key(f)));
    let mut seen = BTreeSet::new();
    cleared.retain(|f| seen.insert(key(f)));
    // A finding that continues on the same subject with another reference or measure (a
    // pendant still unsupported, now above another thing) neither appeared nor cleared.
    let a_sc: BTreeSet<(&str, NodeId)> = appeared.iter().map(|f| (f.code, f.subject)).collect();
    let c_sc: BTreeSet<(&str, NodeId)> = cleared.iter().map(|f| (f.code, f.subject)).collect();
    appeared.retain(|f| !c_sc.contains(&(f.code, f.subject)));
    cleared.retain(|f| !a_sc.contains(&(f.code, f.subject)));
    appeared.sort_by_key(|f| (f.sev != Severity::Fail, f.subject));
    let name_of = |id: NodeId| -> String {
        if g.node(id).alive {
            short(g, id)
        } else {
            g.node(id).name.clone()
        }
    };
    // Header.
    let items = header_items(g, d);
    let mut head = format!("{}r{}", if d.dry { "DRY " } else { "" }, d.rev);
    let mut shown = 0;
    for it in &items {
        if estimate(&head) + estimate(it) > 26 && shown > 0 {
            break;
        }
        head.push(' ');
        if shown > 0 {
            head.push_str("· ");
        }
        head.push_str(it);
        shown += 1;
    }
    if shown < items.len() {
        head.push_str(&format!(" +{} more", items.len() - shown));
    }
    head.push_str(&format!(
        " · {} nodes {}ms",
        d.nodes,
        units::num((d.ms * 100.0).round() / 100.0)
    ));
    // Body lines with salience.
    let mut body: Vec<(u32, String)> = Vec::new();
    for f in &appeared {
        let s = if f.sev == Severity::Fail { 100 } else { 80 };
        body.push((s, format!("+{}", finding_line(g, f))));
    }
    for l in &d.ex.lines {
        body.push((l.salience, l.text.clone()));
    }
    for f in &cleared {
        body.push((60, format!("-{} {} {}", sev(f), f.code, name_of(f.subject))));
    }
    // Derived quantities beyond the threshold.
    let mut derived: Vec<String> = Vec::new();
    for (&id, s) in &d.before.nodes {
        if !g.node(id).alive || id == g.root {
            continue;
        }
        if s.thing {
            let now = dv.local(g, id).supports.clone();
            let (a, b): (BTreeSet<NodeId>, BTreeSet<NodeId>) = (
                s.supports.iter().copied().collect(),
                now.iter().copied().collect(),
            );
            if a != b {
                let names = |v: &BTreeSet<NodeId>| -> String {
                    if v.is_empty() {
                        "nothing".into()
                    } else {
                        v.iter()
                            .take(2)
                            .map(|&x| name_of(x))
                            .collect::<Vec<_>>()
                            .join("+")
                    }
                };
                derived.push(format!(
                    "{} rests on {} (was {})",
                    short(g, id),
                    names(&b),
                    names(&a)
                ));
            }
        } else {
            let ag = dv.agg(g, id).clone();
            let rel = |a: f64, b: f64| {
                if a.abs() < 1e-12 {
                    b.abs() > 1e-12
                } else {
                    ((b - a) / a).abs() > d.threshold
                }
            };
            if rel(s.mass, ag.mass) {
                let pct = if s.mass > 0.0 {
                    format!(" ({:+.0}%)", (ag.mass - s.mass) / s.mass * 100.0)
                } else {
                    String::new()
                };
                derived.push(format!(
                    "{} mass {}->{}kg{pct}",
                    short(g, id),
                    kg(s.mass),
                    kg(ag.mass)
                ));
            }
            if let (Some(a), Some((lo, hi))) = (s.dims, ag.bounds) {
                let b = hi - lo;
                if rel(a.x, b.x) || rel(a.y, b.y) || rel(a.z, b.z) {
                    derived.push(format!(
                        "{} size {}->{}",
                        short(g, id),
                        dims_m(a),
                        dims_m(b)
                    ));
                }
            }
        }
    }
    for (k, l) in derived.into_iter().enumerate() {
        body.push((40u32.saturating_sub(k as u32 / 4), l));
    }
    for (s, n) in d.notes {
        body.push((*s, n.clone()));
    }
    body.sort_by_key(|b| std::cmp::Reverse(b.0));
    // Holds: the mandatory line. Counts of appeared and cleared findings by kind, the world's
    // totals and a handle; a budget may drop body lines, never this line. "no findings" only
    // when the world has none.
    let root = dv.agg(g, g.root).clone();
    let by_kind = |v: &[&GFinding], sign: char| -> Vec<String> {
        // Count by kind, with the first subject's name: `+1 WARN ASYMMETRY (lamp_r)`.
        let mut m: BTreeMap<(bool, &str), (usize, NodeId)> = BTreeMap::new();
        for f in v {
            m.entry((f.sev != Severity::Fail, f.code))
                .or_insert((0, f.subject))
                .0 += 1;
        }
        m.into_iter()
            .map(|((w, c), (n, first))| {
                let nm = &g.node(first).name;
                let who = if n == 1 {
                    format!(" ({nm})")
                } else {
                    format!(" ({nm} +{})", n - 1)
                };
                format!("{sign}{n} {} {c}{who}", if w { "WARN" } else { "FAIL" })
            })
            .collect()
    };
    let mut kinds = by_kind(&appeared, '+');
    kinds.extend(by_kind(&cleared, '-'));
    if kinds.len() > 4 {
        let n = kinds.len() - 3;
        kinds.truncate(3);
        kinds.push(format!("+{n} kinds"));
    }
    let now = if root.fails == 0 && root.warns == 0 {
        "no findings".to_string()
    } else {
        format!("{} FAIL {} WARN", root.fails, root.warns)
    };
    let holds_with = |handle: bool| -> String {
        let mut h = if kinds.is_empty() {
            format!("holds: {now}")
        } else {
            format!("findings: {}; now {now}", kinds.join(", "))
        };
        if d.ex.holding > 0 || d.ex.rechecked > 0 {
            h.push_str(&format!(" · {} expects", d.ex.holding));
        }
        if handle {
            h.push_str(" · ask changed");
        }
        h
    };
    let body_lines: Vec<String> = body.into_iter().map(|x| x.1).collect();
    let n_body = body_lines.len();
    // Tiny budgets: shorten the header; the holds line stays whole.
    let cost = |v: &[String]| -> usize { v.iter().map(|l| estimate(l) + 1).sum() };
    let holds = holds_with(!appeared.is_empty() || !cleared.is_empty());
    let fixed = |h: &str| estimate(h) + 1 + estimate(&holds) + 1;
    if fixed(&head) > budget {
        if let Some(i) = head.rfind(" · ") {
            head.truncate(i);
        }
    }
    while fixed(&head) > budget && head.contains(' ') {
        let i = head.rfind(' ').unwrap_or(0);
        head.truncate(i);
    }
    let rest = budget.saturating_sub(fixed(&head));
    let mut lines = vec![head];
    let mut body_fit = if rest >= 8 {
        crate::graph::project::fit(body_lines.clone(), rest, "ask changed budget=1000")
    } else {
        Vec::new()
    };
    // The most salient appeared finding is shown at any budget (with its literal fix).
    if let Some(top) = body_lines.first().filter(|l| l.starts_with('+')) {
        if !body_fit.contains(top) {
            body_fit.insert(0, top.clone());
        }
    }
    let all_shown = body_fit.len() == n_body;
    lines.extend(body_fit);
    // When every appeared line is shown, the handle is not needed.
    lines.push(if all_shown { holds_with(false) } else { holds });
    let _ = cost;
    let app = appeared
        .iter()
        .map(|f| format!("{} {} {}", sev(f), f.code, name_of(f.subject)))
        .collect();
    let clr = cleared
        .iter()
        .map(|f| format!("{} {} {}", sev(f), f.code, name_of(f.subject)))
        .collect();
    (lines, app, clr)
}

/// Mass in kg with three significant figures (`12800`, `138`, `1.62`).
pub fn kg(m: f64) -> String {
    if m >= 100.0 {
        format!("{}", m.round())
    } else if m >= 1.0 {
        units::num((m * 10.0).round() / 10.0)
    } else {
        units::num((m * 1000.0).round() / 1000.0)
    }
}

fn dims_m(v: V3) -> String {
    let r = |x: f64| units::num((x * 100.0).round() / 100.0);
    format!("{}x{}x{}m", r(v.x), r(v.y), r(v.z))
}
