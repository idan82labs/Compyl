//! Expectations: claims stated once, kept forever, re-checked incrementally, reported only
//! when their truth changes (`docs/world/LANGUAGE.md` §6; `docs/world/expect.md` §3–§5).
//!
//! * [`claim`]: the grammar (`expect door_fl gap <= 0.8mm`, `expect kitchen has 4 chairs`).
//! * [`eval`]: evaluation of a claim's units — value, margin, a computed repair, dependencies.
//! * [`Expectations`]: the store and its dependency index (nodes, up-frame regions,
//!   containers). After a patch, [`Expectations::after_patch`] re-checks only the units whose
//!   dependencies the change touched; [`ExpectCounters`] proves it.
//! * [`ExpectReport`]: the trait a patch reply calls to get expectation lines (the `lang`
//!   track's consequence diff plugs this in; this module defines it because `lang` had not
//!   published its trait on this revision).
//! * [`session::ExpectSession`]: a graph session with expectations, queries, proposals,
//!   requirements from prose and `ask brief`.

pub mod bench;
pub mod claim;
pub mod eval;
pub mod propose;
pub mod prose;
pub mod session;
pub mod t30;

use std::collections::{BTreeSet, HashMap, HashSet};

use self::claim::Claim;
use self::eval::{Deps, Frozen, Outcome, UnitSpec};
use crate::graph::store::{Graph, NodeId};
use crate::math::V3;
use crate::query::Cx;
use crate::types::Severity;

/// One line an expectation contributes to a patch reply.
#[derive(Clone, Debug, PartialEq)]
pub struct ReportLine {
    pub sev: Severity,
    pub text: String,
    /// Higher first (failing 8, cleared 4, unknown 2).
    pub salience: u32,
}

/// What a patch changed, as the expectation engine needs it.
#[derive(Clone, Debug, Default)]
pub struct Change {
    pub rev: u64,
    /// Nodes whose own parameters changed, were added or removed.
    pub nodes: Vec<NodeId>,
    /// Up-frame bounds of changed things before the patch (`None`: had none).
    pub old_bounds: Vec<(NodeId, Option<(V3, V3)>)>,
    /// Containers whose children were added, removed or renamed.
    pub containers: Vec<NodeId>,
    /// Renames: (old path, new path). Claims follow them (their text is rewritten).
    pub renames: Vec<(String, String)>,
}

/// The interface a patch reply uses to ask the expectation engine what changed. `lang`
/// calls it after applying a patch (with the bounds it read before applying); the reply
/// prints the lines in salience order and the `holding` count.
pub trait ExpectReport {
    /// Re-checks what the change can affect; returns lines only for truth changes.
    fn after_patch(&mut self, cx: &mut Cx, change: &Change) -> Vec<ReportLine>;
    /// Expectations that hold now.
    fn holding(&self) -> usize;
}

/// Recomputation counters (cumulative; diff them around an edit).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ExpectCounters {
    /// Units evaluated (an expectation over a selector has one unit per member).
    pub units: u64,
    /// Expectations whose units were (partly) re-evaluated.
    pub exps: u64,
    /// Re-expansions of a subject (membership may have changed).
    pub expansions: u64,
    /// Patches seen.
    pub patches: u64,
}

impl ExpectCounters {
    pub fn since(&self, b: &ExpectCounters) -> ExpectCounters {
        ExpectCounters {
            units: self.units - b.units,
            exps: self.exps - b.exps,
            expansions: self.expansions - b.expansions,
            patches: self.patches - b.patches,
        }
    }
}

/// State of one unit.
#[derive(Clone, Debug)]
pub struct Unit {
    pub spec: UnitSpec,
    pub out: Outcome,
    pub deps: Deps,
    gen: u32,
}

/// One stored expectation.
#[derive(Clone, Debug)]
pub struct Exp {
    /// `e<id>`.
    pub id: u32,
    pub text: String,
    pub claim: Claim,
    /// Where it came from (`proposal 3`, `goal 2`), if not typed directly.
    pub from: Option<String>,
    pub rev: u64,
    pub frozen: Frozen,
    pub units: Vec<Unit>,
    pub outcome: Outcome,
    pub alive: bool,
    /// Structural scope (None = global selector).
    scope: Option<Vec<NodeId>>,
    gen: u32,
    /// Why the subject could not be expanded (a missing name), if so.
    expand_err: Option<String>,
}

impl Exp {
    fn aggregate(&self) -> Outcome {
        match &self.expand_err {
            Some(w) => Outcome::missing(w.clone()),
            None => aggregate(&self.units),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
struct URef {
    e: u32,
    u: u32,
    gen: u32,
}

/// A grid cell of the region index (up-frame x, y).
type Cell = (i64, i64);

const CELL: f64 = 1.0;
const BIG: i64 = 4096;

/// The expectation store with its dependency index.
#[derive(Default)]
pub struct Expectations {
    pub list: Vec<Exp>,
    pub counters: ExpectCounters,
    by_node: HashMap<NodeId, Vec<URef>>,
    by_cell: HashMap<Cell, Vec<(URef, V3, V3)>>,
    big: Vec<(URef, V3, V3)>,
    /// Containers → units (structure-dependent units) and expectations (re-expansion).
    by_cont_unit: HashMap<NodeId, Vec<URef>>,
    by_cont_exp: HashMap<NodeId, Vec<(u32, u32)>>,
    global: Vec<(u32, u32)>,
    stale_entries: usize,
}

fn cells(lo: V3, hi: V3) -> Option<(i64, i64, i64, i64)> {
    let f = |x: f64| (x / CELL).floor() as i64;
    let s = (f(lo.x), f(hi.x), f(lo.y), f(hi.y));
    ((s.1 - s.0 + 1) * (s.3 - s.2 + 1) <= BIG).then_some(s)
}

fn meets(a: (V3, V3), b: (V3, V3)) -> bool {
    a.0.x <= b.1.x
        && b.0.x <= a.1.x
        && a.0.y <= b.1.y
        && b.0.y <= a.1.y
        && a.0.z <= b.1.z
        && b.0.z <= a.1.z
}

/// Aggregate of units: failing first, then unknown, then the smallest relative margin.
pub fn aggregate(units: &[Unit]) -> Outcome {
    let mut best: Option<&Outcome> = None;
    let rank = |o: &Outcome| match o.holds {
        Some(false) => 0,
        None => 1,
        Some(true) => 2,
    };
    for u in units {
        let o = &u.out;
        best = Some(match best {
            None => o,
            Some(b) => {
                if rank(o) < rank(b) || (rank(o) == rank(b) && o.rel() < b.rel()) {
                    o
                } else {
                    b
                }
            }
        });
    }
    best.cloned().unwrap_or_else(|| {
        let mut o = Outcome::missing("no members");
        o.holds = Some(true);
        o.margin = f64::INFINITY;
        o
    })
}

impl Expectations {
    pub fn new() -> Self {
        Self::default()
    }

    /// Live expectations.
    pub fn live(&self) -> impl Iterator<Item = &Exp> {
        self.list.iter().filter(|e| e.alive)
    }

    pub fn len_live(&self) -> usize {
        self.live().count()
    }

    fn index_unit(&mut self, r: URef, d: &Deps) {
        for &n in &d.nodes {
            self.by_node.entry(n).or_default().push(r);
        }
        for &(lo, hi) in &d.boxes {
            match cells(lo, hi) {
                Some((x0, x1, y0, y1)) => {
                    for x in x0..=x1 {
                        for y in y0..=y1 {
                            self.by_cell.entry((x, y)).or_default().push((r, lo, hi));
                        }
                    }
                }
                None => self.big.push((r, lo, hi)),
            }
        }
        for &c in &d.containers {
            self.by_cont_unit.entry(c).or_default().push(r);
        }
    }

    fn index_exp(&mut self, e: u32) {
        let ex = &self.list[e as usize];
        let gen = ex.gen;
        match &ex.scope {
            Some(v) => {
                for &c in v.clone().iter() {
                    self.by_cont_exp.entry(c).or_default().push((e, gen));
                }
            }
            None => self.global.push((e, gen)),
        }
    }

    fn valid(&self, r: URef) -> bool {
        self.list
            .get(r.e as usize)
            .and_then(|e| e.alive.then_some(e))
            .and_then(|e| e.units.get(r.u as usize))
            .is_some_and(|u| u.gen == r.gen)
    }

    /// Drops stale index entries when they outnumber live ones.
    fn compact(&mut self) {
        if self.stale_entries < 4096 {
            return;
        }
        self.stale_entries = 0;
        let list = &self.list;
        let ok = |r: &URef| {
            list.get(r.e as usize)
                .filter(|e| e.alive)
                .and_then(|e| e.units.get(r.u as usize))
                .is_some_and(|u| u.gen == r.gen)
        };
        self.by_node.retain(|_, v| {
            v.retain(ok);
            !v.is_empty()
        });
        self.by_cell.retain(|_, v| {
            v.retain(|x| ok(&x.0));
            !v.is_empty()
        });
        self.big.retain(|x| ok(&x.0));
        self.by_cont_unit.retain(|_, v| {
            v.retain(ok);
            !v.is_empty()
        });
        let eok = |x: &(u32, u32)| {
            list.get(x.0 as usize)
                .is_some_and(|e| e.alive && e.gen == x.1)
        };
        self.by_cont_exp.retain(|_, v| {
            v.retain(eok);
            !v.is_empty()
        });
        self.global.retain(eok);
    }

    fn eval_unit(&mut self, cx: &mut Cx, e: u32, u: u32) {
        self.counters.units += 1;
        let ex = &self.list[e as usize];
        let (out, deps) = eval::eval_unit(cx, &ex.claim, &ex.units[u as usize].spec, &ex.frozen);
        let unit = &mut self.list[e as usize].units[u as usize];
        unit.out = out;
        unit.deps = deps.clone();
        unit.gen += 1;
        self.stale_entries += 1;
        let r = URef {
            e,
            u,
            gen: unit.gen,
        };
        self.index_unit(r, &deps);
    }

    /// (Re)expands an expectation's subject; new members are evaluated, kept members keep
    /// their state, gone members are dropped. Returns whether membership changed.
    fn expand(&mut self, cx: &mut Cx, e: u32, all: bool) -> Vec<u32> {
        self.counters.expansions += 1;
        let claim = self.list[e as usize].claim.clone();
        // The scope follows the graph: a thing made again at a claim's path is a new node, and
        // a path that does not resolve scopes to the root until it does.
        self.list[e as usize].scope = scope_of(cx.g, &claim);
        let specs = match eval::expand(cx, &claim) {
            Ok(s) => s,
            Err(why) => {
                let ex = &mut self.list[e as usize];
                ex.units.clear();
                ex.expand_err = Some(why.clone());
                ex.outcome = Outcome::missing(why);
                ex.gen += 1;
                // A missing name may appear later: depend on the scope (or globally).
                self.index_exp(e);
                return Vec::new();
            }
        };
        self.list[e as usize].expand_err = None;
        let old: Vec<Unit> = std::mem::take(&mut self.list[e as usize].units);
        let mut units = Vec::with_capacity(specs.len());
        let mut fresh = Vec::new();
        for s in specs {
            match old.iter().find(|u| u.spec == s) {
                Some(u) if !all => units.push(Unit {
                    gen: u.gen + 1,
                    ..u.clone()
                }),
                _ => {
                    fresh.push(units.len() as u32);
                    units.push(Unit {
                        spec: s,
                        out: Outcome::missing("not evaluated"),
                        deps: Deps::default(),
                        gen: 0,
                    });
                }
            }
        }
        {
            let ex = &mut self.list[e as usize];
            ex.units = units;
            ex.gen += 1;
        }
        // Re-index kept units (their positions in the vector may have moved).
        let n = self.list[e as usize].units.len() as u32;
        for u in 0..n {
            if fresh.contains(&u) {
                self.eval_unit(cx, e, u);
            } else {
                let (gen, deps) = {
                    let x = &self.list[e as usize].units[u as usize];
                    (x.gen, x.deps.clone())
                };
                self.index_unit(URef { e, u, gen }, &deps);
            }
        }
        self.stale_entries += old.len();
        self.index_exp(e);
        let agg = self.list[e as usize].aggregate();
        self.list[e as usize].outcome = agg;
        fresh
    }

    /// Adds an expectation; evaluates it. Returns its index.
    pub fn add(&mut self, cx: &mut Cx, claim: Claim, from: Option<String>, rev: u64) -> usize {
        let text = claim::print(&claim);
        let id = self.list.len() as u32 + 1;
        let scope = scope_of(cx.g, &claim);
        let e = self.list.len() as u32;
        self.list.push(Exp {
            id,
            text,
            claim: claim.clone(),
            from,
            rev,
            frozen: Frozen::default(),
            units: Vec::new(),
            outcome: Outcome::missing("not evaluated"),
            alive: true,
            scope,
            gen: 0,
            expand_err: None,
        });
        // Freeze before evaluating (unchanged, counts and symmetry remember the present).
        if let Ok(specs) = eval::expand(cx, &claim) {
            self.list[e as usize].frozen = eval::freeze(cx, &claim, &specs);
        }
        self.counters.exps += 1;
        self.expand(cx, e, true);
        e as usize
    }

    /// Drops an expectation by number.
    pub fn drop_id(&mut self, id: u32) -> bool {
        match self.list.iter_mut().find(|e| e.id == id && e.alive) {
            Some(e) => {
                e.alive = false;
                self.stale_entries += e.units.len() + 1;
                true
            }
            None => false,
        }
    }

    /// The units a change can affect, and the expectations to re-expand.
    fn affected(
        &self,
        g: &Graph,
        ch: &Change,
        now: &dyn Fn(NodeId) -> Option<(V3, V3)>,
    ) -> (BTreeSet<URef>, BTreeSet<u32>) {
        let mut units: BTreeSet<URef> = BTreeSet::new();
        let mut exps: BTreeSet<u32> = BTreeSet::new();
        for &n in &ch.nodes {
            if let Some(v) = self.by_node.get(&n) {
                units.extend(v.iter().copied().filter(|r| self.valid(*r)));
            }
        }
        let mut probe = |b: (V3, V3)| {
            if let Some((x0, x1, y0, y1)) = cells(b.0, b.1) {
                for x in x0..=x1 {
                    for y in y0..=y1 {
                        if let Some(v) = self.by_cell.get(&(x, y)) {
                            for (r, lo, hi) in v {
                                if meets(b, (*lo, *hi)) && self.valid(*r) {
                                    units.insert(*r);
                                }
                            }
                        }
                    }
                }
            } else {
                for v in self.by_cell.values() {
                    for (r, lo, hi) in v {
                        if meets(b, (*lo, *hi)) && self.valid(*r) {
                            units.insert(*r);
                        }
                    }
                }
            }
            for (r, lo, hi) in &self.big {
                if meets(b, (*lo, *hi)) && self.valid(*r) {
                    units.insert(*r);
                }
            }
        };
        for &(n, old) in &ch.old_bounds {
            if let Some(b) = old {
                probe(b);
            }
            if let Some(b) = now(n) {
                probe(b);
            }
        }
        let mut conts: HashSet<NodeId> = HashSet::new();
        // A scope node itself changed (dropped, renamed): its expectations re-expand.
        for &n in &ch.nodes {
            if !g.node(n).alive || ch.containers.contains(&n) {
                conts.insert(n);
            }
        }
        for &c in &ch.containers {
            conts.insert(c);
            for a in g.ancestors(c) {
                conts.insert(a);
            }
        }
        for c in &conts {
            if let Some(v) = self.by_cont_unit.get(c) {
                units.extend(v.iter().copied().filter(|r| self.valid(*r)));
            }
            if let Some(v) = self.by_cont_exp.get(c) {
                for &(e, gen) in v {
                    if self.list[e as usize].alive && self.list[e as usize].gen == gen {
                        exps.insert(e);
                    }
                }
            }
        }
        if !ch.containers.is_empty() {
            for &(e, gen) in &self.global {
                if self.list[e as usize].alive && self.list[e as usize].gen == gen {
                    exps.insert(e);
                }
            }
        }
        // A selector's members depend on attributes (material, role, mass, …): any edit of a
        // node inside its `in` container (anywhere, without one) re-expands it.
        if !ch.nodes.is_empty() {
            for &(e, gen) in &self.global {
                let ex = &self.list[e as usize];
                if !ex.alive || ex.gen != gen || !ex.text.contains(" where ") {
                    continue;
                }
                let within = selector_in(g, &ex.text);
                if within.is_none_or(|c| ch.nodes.iter().any(|&n| g.contains(c, n))) {
                    exps.insert(e);
                }
            }
        }
        (units, exps)
    }

    /// Re-checks after a change; returns `(expectation index, old outcome)` for every
    /// expectation that was re-evaluated.
    pub fn recheck(&mut self, cx: &mut Cx, ch: &Change) -> Vec<(usize, Outcome)> {
        self.counters.patches += 1;
        // Claims follow renames: their text is rewritten and their subjects re-expanded.
        let renamed = self.follow_renames(cx.g, &ch.renames);
        let d = &*cx.d;
        let now = |n: NodeId| d.bounds(n);
        let (units, mut exps) = self.affected(cx.g, ch, &now);
        // Expectations whose own scope node was dropped or renamed (or that follow a rename)
        // re-evaluate every unit: a name they read may be gone.
        let hit: HashSet<NodeId> = ch
            .nodes
            .iter()
            .copied()
            .filter(|&n| !cx.g.node(n).alive || ch.containers.contains(&n))
            .collect();
        let mut whole: HashSet<u32> = renamed.iter().copied().collect();
        for &e in &exps {
            let ex = &self.list[e as usize];
            // An unknown claim (a name it reads was missing) re-reads every name.
            if ex.outcome.holds.is_none()
                || ex
                    .scope
                    .as_ref()
                    .is_some_and(|sc| sc.iter().any(|n| hit.contains(n)))
            {
                whole.insert(e);
            }
        }
        exps.extend(renamed);
        let mut touched: BTreeSet<u32> = BTreeSet::new();
        let mut old: HashMap<u32, Outcome> = HashMap::new();
        // Members to re-evaluate, by spec (positions can move when a subject re-expands).
        let mut want: Vec<(u32, UnitSpec)> = Vec::new();
        for r in units {
            if self.valid(r) {
                let spec = self.list[r.e as usize].units[r.u as usize].spec.clone();
                // A member removed with its subtree: the subject must be re-expanded.
                if spec.members.iter().any(|&m| !cx.g.node(m).alive) {
                    exps.insert(r.e);
                }
                want.push((r.e, spec));
            }
        }
        let mut fresh: HashSet<(u32, u32)> = HashSet::new();
        for &e in &exps {
            if !self.list[e as usize].alive {
                continue;
            }
            old.entry(e)
                .or_insert_with(|| self.list[e as usize].outcome.clone());
            for u in self.expand(cx, e, whole.contains(&e)) {
                fresh.insert((e, u));
            }
            touched.insert(e);
        }
        for (e, spec) in want {
            let Some(u) = self.list[e as usize]
                .units
                .iter()
                .position(|x| x.spec == spec)
            else {
                continue;
            };
            if fresh.contains(&(e, u as u32)) {
                continue;
            }
            old.entry(e)
                .or_insert_with(|| self.list[e as usize].outcome.clone());
            self.eval_unit(cx, e, u as u32);
            fresh.insert((e, u as u32));
            touched.insert(e);
        }
        self.counters.exps += touched.len() as u64;
        let mut out = Vec::new();
        for e in old.keys().copied().collect::<BTreeSet<u32>>() {
            let agg = self.list[e as usize].aggregate();
            self.list[e as usize].outcome = agg;
            out.push((e as usize, old[&e].clone()));
        }
        self.compact();
        out
    }

    /// Rewrites the text (and claim, and scope) of every live expectation that names a renamed
    /// path; returns them.
    fn follow_renames(&mut self, g: &Graph, renames: &[(String, String)]) -> Vec<u32> {
        let mut out = Vec::new();
        if renames.is_empty() {
            return out;
        }
        for e in 0..self.list.len() {
            if !self.list[e].alive {
                continue;
            }
            let mut text = self.list[e].text.clone();
            for (old, new) in renames {
                text = replace_path(&text, old, new);
            }
            if text != self.list[e].text {
                if let Ok(c) = claim::parse(&text) {
                    let scope = scope_of(g, &c);
                    let ex = &mut self.list[e];
                    ex.text = claim::print(&c);
                    ex.claim = c;
                    ex.scope = scope;
                    out.push(e as u32);
                }
            }
        }
        out
    }

    /// Re-evaluates everything from scratch (the reference for the incremental check).
    pub fn full(&self, cx: &mut Cx) -> Vec<Outcome> {
        self.list
            .iter()
            .map(|ex| {
                if !ex.alive {
                    return Outcome::missing("dropped");
                }
                match eval::expand(cx, &ex.claim) {
                    Ok(specs) => {
                        let units: Vec<Unit> = specs
                            .into_iter()
                            .map(|s| {
                                let (o, d) = eval::eval_unit(cx, &ex.claim, &s, &ex.frozen);
                                Unit {
                                    spec: s,
                                    out: o,
                                    deps: d,
                                    gen: 0,
                                }
                            })
                            .collect();
                        aggregate(&units)
                    }
                    Err(w) => Outcome::missing(w),
                }
            })
            .collect()
    }

    /// One line describing an expectation's state (`e3 door_fl gap <= 0.8mm: 0.62 mm, margin 0.18 mm`).
    pub fn line(&self, cx: &Cx, e: usize) -> String {
        let ex = &self.list[e];
        let o = &ex.outcome;
        let state = match o.holds {
            Some(true) => "holds".to_string(),
            Some(false) => "FAIL".to_string(),
            None => "unknown".to_string(),
        };
        let mut s = format!("e{} {}: {state}", ex.id, display(cx.g, &ex.text));
        if o.holds.is_some()
            && o.value.is_finite()
            && !o.unit.is_empty()
            && !(o.unit == "n" && o.holds == Some(true) && o.margin == 0.0 && o.limit == 0.0)
        {
            s += &format!(
                " {}{}, margin {}",
                o.value_txt(),
                match &o.subject {
                    Some(id) if ex.units.len() > 1 => format!(" ({})", cx.name(*id)),
                    _ => String::new(),
                },
                eval::fmt_val(o.margin, o.unit)
            );
            if !o.prov.is_exact() {
                s += &format!(" {}", o.prov.tag());
            }
        }
        if !o.why.is_empty() && o.holds != Some(true) {
            s += &format!(" ({})", o.why);
        }
        if o.holds == Some(false) {
            if let Some(r) = &o.repair {
                s += &format!(" -> {r}");
            }
        }
        s
    }

    /// Lines for truth changes after a re-check.
    pub fn report(&self, cx: &Cx, changed: &[(usize, Outcome)]) -> Vec<ReportLine> {
        let mut v = Vec::new();
        for (e, old) in changed {
            let ex = &self.list[*e];
            let o = &ex.outcome;
            if old.holds == o.holds {
                continue;
            }
            let was = if old.value.is_finite() && old.holds.is_some() && !old.unit.is_empty() {
                format!(" (was {})", old.value_txt())
            } else {
                String::new()
            };
            let (sev, sal, tag) = match o.holds {
                Some(false) => (Severity::Fail, 8, "FAIL"),
                Some(true) => (Severity::Pass, 4, "ok"),
                None => (Severity::Warn, 2, "?"),
            };
            let l = self.line(cx, *e);
            // `e3 <claim>: FAIL <value>...` → `FAIL e3 <claim>: <value>...`
            let body = match l.split_once(": ") {
                Some((head, rest)) => {
                    let rest = rest
                        .strip_prefix("FAIL")
                        .or_else(|| rest.strip_prefix("holds"))
                        .or_else(|| rest.strip_prefix("unknown"))
                        .unwrap_or(rest)
                        .trim_start();
                    format!("{head}: {rest}")
                }
                None => l.clone(),
            };
            v.push(ReportLine {
                sev,
                text: format!("{tag} {body}{was}"),
                salience: sal,
            });
        }
        v.sort_by(|a, b| b.salience.cmp(&a.salience).then(a.text.cmp(&b.text)));
        v
    }
}

impl ExpectReport for Expectations {
    fn after_patch(&mut self, cx: &mut Cx, change: &Change) -> Vec<ReportLine> {
        let ch = self.recheck(cx, change);
        self.report(cx, &ch)
    }
    fn holding(&self) -> usize {
        self.live()
            .filter(|e| e.outcome.holds == Some(true))
            .count()
    }
}

/// A claim for display: every exact path is printed as its shortest unique suffix (which
/// still resolves); globs stay whole.
pub fn display(g: &Graph, text: &str) -> String {
    text.split(' ')
        .map(|w| {
            if !w.contains('/') {
                return w.to_string();
            }
            if let Ok(id) = g.resolve(w) {
                return crate::graph::project::short(g, id);
            }
            // Globs stay whole: a glob resolves from the root only.
            w.to_string()
        })
        .collect::<Vec<_>>()
        .join(" ")
}

/// Structural scope of a claim's subject(s).
/// The container of a selector subject `things in K where …` (`None`: world-wide or unknown).
fn selector_in(g: &Graph, text: &str) -> Option<NodeId> {
    let w: Vec<&str> = text.split_whitespace().collect();
    let k = w.iter().position(|x| *x == "in")?;
    if w.get(k + 2) != Some(&"where") && !w[..k].contains(&"things") {
        return None;
    }
    g.resolve(w.get(k + 1)?).ok()
}

/// `text` with the path `old` replaced by `new` where it is a whole path prefix (at a word
/// start, followed by `/`, a space, `)`, `,`, `;` or the end).
pub fn replace_path(text: &str, old: &str, new: &str) -> String {
    if old.is_empty() {
        return text.to_string();
    }
    let mut out = String::with_capacity(text.len());
    let mut last = 0;
    for (k, _) in text.match_indices(old) {
        if k < last {
            continue;
        }
        let before_ok = k == 0 || text[..k].ends_with([' ', '(', ',']);
        let after = &text[k + old.len()..];
        let after_ok = after.is_empty() || after.starts_with(['/', ' ', ')', ',', ';']);
        if before_ok && after_ok {
            out.push_str(&text[last..k]);
            out.push_str(new);
            last = k + old.len();
        }
    }
    out.push_str(&text[last..]);
    out
}

fn scope_of(g: &Graph, c: &Claim) -> Option<Vec<NodeId>> {
    use Claim::*;
    let subj: Vec<&String> = match c {
        Clear { s, of, .. } => std::iter::once(s).chain(of.iter()).collect(),
        Gap { a, b, .. } => std::iter::once(a).chain(b.iter()).collect(),
        Travel { a, .. }
        | Mass { a, .. }
        | Size { a, .. }
        | Stable { a, .. }
        | Fits { a, .. }
        | Unchanged { a } => vec![a],
        Ratio { a, b, .. }
        | Coaxial { a, b, .. }
        | Aligned { a, b, .. }
        | Same { a, b }
        | Inside { a, b } => vec![a, b],
        On { b, a } => vec![b, a],
        Reach { who, x, .. } => vec![who, x],
        Sees { cam, x, .. } => vec![cam, x],
        Count { c, .. } => vec![c],
        Symmetric { a, .. } => vec![a],
        Spaced { s, .. } | DoorClear { s } | Top { s, .. } => vec![s],
        Uniform { c, .. } => vec![c],
    };
    let mut v = Vec::new();
    for s in subj {
        v.extend(eval::scope(g, s)?);
    }
    v.sort();
    v.dedup();
    Some(v)
}
