//! A graph session with expectations and queries: the `world` and `ask` texts of
//! `docs/world/expect.md` §6.
//!
//! ```text
//! world expect <claim>                 store a claim; reply: holds/FAIL, value, margin, repair
//! world expect accept 1-6,9 | all      accept candidates (from `ask propose` or a goal)
//! world expect drop e3                 forget one
//! world goal <prose>                   keep the goal verbatim; reply lists candidate claims
//! world <patch>                        the graph patch; the reply adds only expectation truth changes
//! ask expects [failing|risk|about <path>] [budget=N]
//! ask propose [in <path>] [n=12]       candidates the engine can measure, ranked
//! ask requirements <prose>             candidates from prose without storing a goal
//! ask brief                            goals, expectations at risk, open findings, recent changes (≤ 500)
//! ask goals                            the goals verbatim
//! ask <query>                          the families of `query` (distance, clearance, sees, ...)
//! ```

use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};

use super::claim;
use super::{Change, ExpectCounters, Expectations, ReportLine};
use crate::graph::derive::{is_thing, Derived, Rules};
use crate::graph::journal::{self, Op};
use crate::graph::project::{finding_line, fit, sort_findings};
use crate::graph::session::{Entry, GReply, GraphSession};
use crate::graph::store::{Graph, NodeId};
use crate::graph::tokens::estimate;
use crate::math::V3;
use crate::query::motion::Motions;
use crate::query::shape::ShapeCache;
use crate::query::{self, Cx};
use crate::types::Severity;

/// A candidate expectation (from inference or prose).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Candidate {
    /// Claim text (after `expect`).
    pub claim: String,
    /// Why it is proposed (what was measured).
    pub why: String,
    /// How much it would constrain (higher first).
    pub score: f64,
    /// Inference family (`symmetry`, `pattern`, `support`, ...).
    pub kind: String,
    /// Stated confidence that it is the author's intent (0..1; prose candidates 1).
    #[serde(default)]
    pub conf: f64,
}

/// One expectation statement, journalled with the revision it was made at.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LogEntry {
    pub rev: u64,
    /// `expect <claim>` (accepted candidates are logged as their claims) or `drop e3`.
    pub text: String,
    pub from: Option<String>,
}

/// What survives a context reset and a process restart.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Saved {
    pub goals: Vec<String>,
    pub log: Vec<LogEntry>,
    pub journal: Vec<Entry>,
}

/// Default budget of `ask expects`.
pub const BUDGET_EXPECTS: usize = 300;
/// Goals in `brief` are kept verbatim up to this many tokens; the rest is cut with a pointer.
pub const BUDGET_GOALS: usize = 160;

pub struct ExpectSession {
    pub gs: GraphSession,
    pub ex: Expectations,
    pub cache: ShapeCache,
    pub motions: Motions,
    pub candidates: Vec<Candidate>,
    pub log: Vec<LogEntry>,
    /// The world before the first patch (rebuilds earlier revisions for `compare A@rN`).
    pub base: Option<Graph>,
    /// Counters of the last patch.
    pub last: ExpectCounters,
    /// Wall time of the last re-check (change set, re-evaluation, report), ms.
    pub last_ms: f64,
    mirror: Vec<Option<(V3, V3)>>,
}

fn err_line(code: &str, msg: impl AsRef<str>) -> String {
    format!("ERR {code} {}", msg.as_ref())
}

impl ExpectSession {
    /// Wraps a graph session. `base` (a clone of the world before any patch) enables
    /// `compare A@rN with ...`.
    pub fn new(gs: GraphSession, base: Option<Graph>) -> Self {
        let mut s = Self {
            gs,
            ex: Expectations::new(),
            cache: ShapeCache::new(),
            motions: Motions::default(),
            candidates: Vec::new(),
            log: Vec::new(),
            base,
            last: ExpectCounters::default(),
            last_ms: 0.0,
            mirror: Vec::new(),
        };
        s.refresh_mirror_all();
        s
    }

    fn refresh_mirror_all(&mut self) {
        let n = self.gs.g.nodes.len();
        self.mirror = (0..n).map(|i| self.gs.d.bounds(NodeId(i as u32))).collect();
    }

    /// Runs `f` with a query context and the expectation store.
    pub fn with<R>(
        &mut self,
        f: impl FnOnce(&mut Cx, &mut Expectations, &mut Vec<Candidate>) -> R,
    ) -> R {
        let hs: Vec<Vec<NodeId>> = self.gs.handles.iter().map(|h| h.ids.clone()).collect();
        let hf = move |h: u32| h.checked_sub(1).and_then(|k| hs.get(k as usize).cloned());
        let base = &self.base;
        let journal = &self.gs.journal;
        let rules = self.gs.d.rules.clone();
        let at = move |r: u64| -> Option<Graph> {
            let mut g = base.as_ref()?.clone();
            let mut d = Derived::new(&g, rules.clone());
            for e in journal.iter().filter(|e| e.rev <= r) {
                for op in &e.ops {
                    journal::apply(&mut g, &mut d, op).ok()?;
                }
            }
            (r <= journal.last().map_or(0, |e| e.rev)).then_some(g)
        };
        let mut cx = Cx {
            g: &self.gs.g,
            d: &mut self.gs.d,
            cache: &mut self.cache,
            motions: &self.motions,
            handles: &hf,
            at_rev: Some(&at),
        };
        f(&mut cx, &mut self.ex, &mut self.candidates)
    }

    /// Runs one tool text (`ask` or `world`), several statements separated by `;` or lines.
    pub fn call(&mut self, tool: &str, text: &str) -> GReply {
        let stmts = crate::surface::parse::statements(text);
        let mut out: Vec<String> = Vec::new();
        let mut ok = true;
        let mut header: Option<String> = None;
        let mut first_budget: Option<usize> = None;
        // A batch of questions shares one budget: the largest stated (or 500 per question, at
        // most 4,000), split evenly over the questions that state none; each answer is
        // labelled with its question.
        let batch = tool == "ask" && stmts.len() > 1;
        let stated: Vec<Option<usize>> = stmts
            .iter()
            .map(|(_, st)| query::words(st).budget)
            .collect();
        let total = stated
            .iter()
            .flatten()
            .copied()
            .max()
            .unwrap_or(500 * stmts.len())
            .clamp(24, 4000);
        let free = stated.iter().filter(|b| b.is_none()).count().max(1);
        let share = (total.saturating_sub(
            stated
                .iter()
                .flatten()
                .filter(|&&b| b < total)
                .sum::<usize>(),
        ) / free)
            .max(24);
        for ((_, st), own) in stmts.iter().zip(&stated) {
            if first_budget.is_none() {
                first_budget = *own;
            }
            let text = match (batch, own) {
                (true, None) => format!("{st} budget={share}"),
                _ => st.clone(),
            };
            let (h, lines, good) = self.one(tool, &text);
            ok &= good;
            if header.is_none() {
                header = Some(h);
            }
            if batch {
                let mut q: String = st.trim().chars().take(48).collect();
                if st.trim().chars().count() > 48 {
                    q.push('…');
                }
                out.push(format!("> {q}"));
            }
            out.extend(lines);
        }
        if batch {
            first_budget = Some(total);
        }
        if stmts.is_empty() {
            ok = false;
            out.push(err_line("EMPTY", "say what to ask, e.g. `ask brief`"));
        }
        let head =
            header.unwrap_or_else(|| format!("{} r{}", tool.to_ascii_uppercase(), self.gs.rev()));
        let budget = first_budget
            .unwrap_or(if tool == "ask" { 500 } else { 300 })
            .clamp(24, 4000);
        let more = if tool == "world" {
            "ask changed budget=1000"
        } else {
            "ask expects budget=1000"
        };
        let body = fit(out, budget.saturating_sub(estimate(&head) + 1), more);
        let mut text = head;
        text.push('\n');
        for l in body {
            text.push(' ');
            text.push_str(&l);
            text.push('\n');
        }
        let tokens = estimate(&text);
        GReply { text, ok, tokens }
    }

    /// One statement: (header, lines, ok).
    fn one(&mut self, tool: &str, st: &str) -> (String, Vec<String>, bool) {
        let t = st.trim();
        let first = t.split_whitespace().next().unwrap_or("");
        let head = |s: &Self, tag: &str| format!("{tag} r{}", s.gs.rev());
        match tool {
            "world" => match first {
                "expect" => {
                    let (l, ok) = self.expect_statement(t["expect".len()..].trim());
                    (head(self, "WORLD"), l, ok)
                }
                "goal" => {
                    let r = self.gs.call("world", t);
                    let (h, mut l) = split_reply(&r.text);
                    if r.ok {
                        let prose = t["goal".len()..].trim().to_string();
                        l.extend(self.prose_candidates(&prose, Some(self.gs.goals.len())));
                    }
                    (h, l, r.ok)
                }
                _ => self.patch(t),
            },
            "ask" => {
                let ws = query::words(t);
                let verb = ws.w.first().map(String::as_str).unwrap_or("");
                match verb {
                    "help" => (
                        head(self, "ASK"),
                        query::CARD.lines().map(str::to_string).collect(),
                        true,
                    ),
                    "brief" => {
                        let b = ws.budget.unwrap_or(500).clamp(24, 4000);
                        (head(self, "ASK"), self.brief(b.saturating_sub(4)), true)
                    }
                    "expects" => {
                        let b = ws.budget.unwrap_or(BUDGET_EXPECTS).clamp(24, 4000);
                        let filt = ws.w[1..].join(" ");
                        (head(self, "ASK"), self.expects(&filt, b), true)
                    }
                    "goals" => {
                        let mut l: Vec<String> = self
                            .gs
                            .goals
                            .iter()
                            .enumerate()
                            .map(|(k, g)| format!("goal {} {g}", k + 1))
                            .collect();
                        if l.is_empty() {
                            l.push("no goals (world goal <text>)".into());
                        }
                        (head(self, "ASK"), l, true)
                    }
                    "propose" => {
                        let n = ws.opt("n").and_then(|x| x.parse().ok()).unwrap_or(12usize);
                        let scope = match ws.w.iter().position(|x| x == "in") {
                            Some(k) => match ws.w.get(k + 1).map(|p| self.gs.g.resolve(p)) {
                                Some(Ok(id)) => Some(id),
                                Some(Err(m)) => {
                                    return (
                                        head(self, "ASK"),
                                        vec![err_line("UNKNOWN_NAME", m.text())],
                                        false,
                                    );
                                }
                                None => None,
                            },
                            None => None,
                        };
                        (head(self, "ASK"), self.propose(n, scope), true)
                    }
                    "requirements" => {
                        let prose = t["requirements".len()..].trim().to_string();
                        (head(self, "ASK"), self.prose_candidates(&prose, None), true)
                    }
                    _ if query::is_query(t) => {
                        let r = self.with(|cx, _, _| query::answer(cx, t));
                        match r {
                            Ok(l) => (head(self, "ASK"), l, true),
                            Err(e) => (head(self, "ASK"), vec![err_line(e.0, e.1)], false),
                        }
                    }
                    _ => {
                        let r = self.gs.call("ask", t);
                        let (h, l) = split_reply(&r.text);
                        (h, l, r.ok)
                    }
                }
            }
            other => (
                format!("ERR r{}", self.gs.rev()),
                vec![err_line("UNKNOWN_TOOL", format!("'{other}': ask or world"))],
                false,
            ),
        }
    }

    /// A graph patch, then the incremental re-check.
    fn patch(&mut self, t: &str) -> (String, Vec<String>, bool) {
        let before = self.gs.rev();
        let nodes0 = self.gs.g.nodes.len();
        let r = self.gs.call("world", t);
        let (h, mut l) = split_reply(&r.text);
        if self.gs.rev() > before {
            let lines = self.after_patch(nodes0);
            if !lines.is_empty() {
                let hold = self
                    .ex
                    .live()
                    .filter(|e| e.outcome.holds == Some(true))
                    .count();
                let n_ok = lines.iter().filter(|x| x.text.starts_with("ok ")).count();
                // Truth changes in full while they fit in 60 % of the budget; the rest by id
                // in one line, so no truth change is ever dropped by the budget.
                let budget = query::words(t).budget.unwrap_or(300).clamp(24, 4000);
                let cap = budget * 3 / 5;
                let mut v: Vec<String> = Vec::new();
                let mut used = estimate(&h) + 1;
                let mut rest: Vec<String> = Vec::new();
                for x in &lines {
                    let c = estimate(&x.text) + 1;
                    if rest.is_empty() && used + c <= cap {
                        used += c;
                        v.push(x.text.clone());
                    } else {
                        let id = x.text.split_whitespace().nth(1).unwrap_or("");
                        let tag = x.text.split_whitespace().next().unwrap_or("");
                        rest.push(format!("{tag} {id}"));
                    }
                }
                if !rest.is_empty() {
                    v.push(format!("also {} -> ask expects failing", rest.join(", ")));
                }
                if hold > n_ok {
                    v.push(format!("{} other expects hold", hold - n_ok));
                }
                v.extend(l);
                l = v;
            }
        }
        (h, l, r.ok)
    }

    /// Builds the change of the last journal entry and re-checks.
    fn after_patch(&mut self, nodes0: usize) -> Vec<ReportLine> {
        let Some(entry) = self.gs.journal.last().cloned() else {
            return Vec::new();
        };
        let t0 = std::time::Instant::now();
        let ch = self.change_of(&entry, nodes0);
        if !ch.containers.is_empty() || self.gs.g.nodes.len() != nodes0 {
            self.cache.names_changed();
        }
        let c0 = self.ex.counters;
        let lines = self.with(|cx, ex, _| {
            let changed = ex.recheck(cx, &ch);
            ex.report(cx, &changed)
        });
        self.last = self.ex.counters.since(&c0);
        let n = self.gs.g.nodes.len();
        self.mirror.resize(n, None);
        for &id in &ch.nodes {
            self.mirror[id.ix()] = self.gs.d.bounds(id);
        }
        self.last_ms = t0.elapsed().as_secs_f64() * 1000.0;
        lines
    }

    /// What a journal entry changed (nodes, old bounds from the mirror, containers).
    pub fn change_of(&mut self, e: &Entry, nodes0: usize) -> Change {
        let g = &self.gs.g;
        let mut nodes: Vec<NodeId> = Vec::new();
        let mut conts: Vec<NodeId> = Vec::new();
        let mut removed = false;
        for op in &e.ops {
            match op {
                Op::Remove { .. } => removed = true,
                Op::Copy { path, .. } | Op::Group { path, .. } => {
                    if let Ok(id) = g.resolve(path) {
                        nodes.push(id);
                        conts.extend(g.node(id).parent);
                    }
                }
                Op::Rename { path, .. } => {
                    if let Ok(id) = g.resolve(path) {
                        nodes.push(id);
                        conts.extend(g.node(id).parent);
                    }
                }
                o => {
                    if let Ok(id) = g.resolve(o.path()) {
                        nodes.push(id);
                    }
                }
            }
        }
        // New nodes (copies) and removed subtrees.
        for i in nodes0..g.nodes.len() {
            nodes.push(NodeId(i as u32));
        }
        if removed {
            let r = e.rev;
            for (i, n) in g.nodes.iter().enumerate() {
                if !n.alive && self.gs.mem.mtime.get(i).copied() == Some(r) {
                    let id = NodeId(i as u32);
                    nodes.push(id);
                    nodes.extend(g.descendants(id));
                    conts.extend(n.parent);
                }
            }
        }
        // A library part's change reaches its uses.
        let libs: Vec<NodeId> = nodes
            .iter()
            .copied()
            .filter(|&n| g.node(n).library && g.node(n).params.geom.is_some())
            .collect();
        if !libs.is_empty() {
            for (i, n) in g.nodes.iter().enumerate() {
                if n.alive && n.params.part.is_some_and(|p| libs.contains(&p)) {
                    nodes.push(NodeId(i as u32));
                }
            }
        }
        nodes.sort();
        nodes.dedup();
        conts.sort();
        conts.dedup();
        let old_bounds = nodes
            .iter()
            .map(|&n| (n, self.mirror.get(n.ix()).copied().flatten()))
            .collect();
        Change {
            rev: e.rev,
            nodes,
            old_bounds,
            containers: conts,
        }
    }

    /// The `expect` statement head (the lang track routes `expect ...` here): reply lines and
    /// whether the statement was accepted.
    pub fn expect_statement(&mut self, rest: &str) -> (Vec<String>, bool) {
        let w: Vec<&str> = rest.split_whitespace().collect();
        match w.first().copied() {
            Some("accept") => {
                let sel = w[1..].join("");
                let picks = match parse_picks(&sel, self.candidates.len()) {
                    Ok(p) => p,
                    Err(e) => return (vec![err_line("BAD_ARG", e)], false),
                };
                if self.candidates.is_empty() {
                    return (
                        vec![err_line(
                            "NOTHING",
                            "no candidates; ask propose or state a goal first",
                        )],
                        false,
                    );
                }
                let mut lines = Vec::new();
                let mut ok = true;
                for k in picks {
                    let c = self.candidates[k - 1].clone();
                    let (l, good) = self.add_claim(&c.claim, Some(format!("{} {k}", c.kind)));
                    ok &= good;
                    lines.extend(l);
                }
                (lines, ok)
            }
            Some("drop") => {
                let mut lines = Vec::new();
                let mut ok = true;
                for t in &w[1..] {
                    let id: Option<u32> =
                        t.trim_start_matches('e').trim_end_matches(',').parse().ok();
                    match id {
                        Some(i) if self.ex.drop_id(i) => {
                            self.log.push(LogEntry {
                                rev: self.gs.rev(),
                                text: format!("drop e{i}"),
                                from: None,
                            });
                            lines.push(format!("e{i} dropped"));
                        }
                        _ => {
                            ok = false;
                            lines.push(err_line(
                                "UNKNOWN_NAME",
                                format!("no expectation '{t}' (ask expects)"),
                            ));
                        }
                    }
                }
                (lines, ok)
            }
            _ => self.add_claim(rest, None),
        }
    }

    fn add_claim(&mut self, text: &str, from: Option<String>) -> (Vec<String>, bool) {
        let c = match claim::parse(text) {
            Ok(c) => c,
            Err(e) => return (vec![err_line("BAD_CLAIM", e)], false),
        };
        let rev = self.gs.rev();
        let canon = claim::print(&c);
        if let Some(dup) = self.ex.live().find(|e| e.text == canon) {
            return (vec![format!("e{} already states {canon}", dup.id)], true);
        }
        let line = self.with(|cx, ex, _| {
            let e = ex.add(cx, c, from.clone(), rev);
            ex.line(cx, e)
        });
        self.log.push(LogEntry {
            rev,
            text: format!("expect {canon}"),
            from,
        });
        let ok = !line.contains(": unknown");
        (vec![line], ok)
    }

    fn expects(&mut self, filt: &str, budget: usize) -> Vec<String> {
        let f = filt.trim();
        let about = f.strip_prefix("about ").map(str::trim).map(str::to_string);
        let about_ids: Option<BTreeSet<NodeId>> = about.as_ref().and_then(|p| {
            self.gs.g.resolve(p).ok().map(|id| {
                std::iter::once(id)
                    .chain(self.gs.g.descendants(id))
                    .collect()
            })
        });
        let mut idx: Vec<usize> = (0..self.ex.list.len())
            .filter(|&e| self.ex.list[e].alive)
            .filter(|&e| {
                let o = &self.ex.list[e].outcome;
                match f {
                    "failing" => o.holds == Some(false),
                    "unknown" => o.holds.is_none(),
                    _ => true,
                }
            })
            .filter(|&e| match &about_ids {
                Some(ids) => self.ex.list[e]
                    .units
                    .iter()
                    .any(|u| u.deps.nodes.iter().any(|n| ids.contains(n))),
                None => true,
            })
            .collect();
        idx.sort_by(|&a, &b| {
            let (oa, ob) = (&self.ex.list[a].outcome, &self.ex.list[b].outcome);
            let r = |o: &super::eval::Outcome| match o.holds {
                Some(false) => 0,
                None => 1,
                Some(true) => 2,
            };
            r(oa)
                .cmp(&r(ob))
                .then(oa.rel().total_cmp(&ob.rel()))
                .then(a.cmp(&b))
        });
        let n = self.ex.len_live();
        let fails = self
            .ex
            .live()
            .filter(|e| e.outcome.holds == Some(false))
            .count();
        let unk = self.ex.live().filter(|e| e.outcome.holds.is_none()).count();
        let mut v = vec![format!(
            "{n} expects: {} hold, {fails} FAIL, {unk} unknown; smallest margins first",
            n - fails - unk
        )];
        let lines: Vec<String> =
            self.with(|cx, ex, _| idx.iter().map(|&e| ex.line(cx, e)).collect());
        v.extend(lines);
        fit(v, budget, "ask expects budget=1000")
    }

    fn propose(&mut self, n: usize, scope: Option<NodeId>) -> Vec<String> {
        let cands = self.with(|cx, ex, _| {
            let sc = scope.unwrap_or(cx.g.root);
            super::propose::propose_in(cx, ex, sc, n)
        });
        self.candidates = cands;
        let mut v = vec![format!(
            "{} candidates (accept: world expect accept 1-{} | 2,5):",
            self.candidates.len(),
            self.candidates.len().max(1)
        )];
        for (k, c) in self.candidates.iter().enumerate() {
            v.push(format!(
                "{} expect {}  ({}; conf {})",
                k + 1,
                c.claim,
                c.why,
                crate::query::fmt::trim(c.conf, 2)
            ));
        }
        v
    }

    fn prose_candidates(&mut self, prose: &str, goal: Option<usize>) -> Vec<String> {
        let (cands, missed) = self.with(|cx, _, _| super::prose::from_prose(cx, prose));
        let mut v = Vec::new();
        if cands.is_empty() {
            v.push(format!(
                "no measurable claim found{}",
                if missed.is_empty() {
                    String::new()
                } else {
                    format!(" in: {}", missed.join("; "))
                }
            ));
        } else {
            let tag = goal.map_or("candidates".to_string(), |g| format!("goal {g} as claims"));
            v.push(format!(
                "{tag} (accept: world expect accept 1-{}):",
                cands.len()
            ));
            for (k, c) in cands.iter().enumerate() {
                v.push(format!(
                    "{} expect {}  ({}; conf {})",
                    k + 1,
                    c.claim,
                    c.why,
                    crate::query::fmt::trim(c.conf, 2)
                ));
            }
            if !missed.is_empty() {
                v.push(format!("not a claim: {}", missed.join("; ")));
            }
        }
        self.candidates = cands
            .into_iter()
            .map(|mut c| {
                if let Some(g) = goal {
                    c.kind = format!("goal {g} candidate");
                }
                c
            })
            .collect();
        v
    }

    /// `ask brief`: goals (verbatim), expectations at risk (failing, then smallest margins),
    /// open findings, recent changes. ≤ `budget` tokens.
    pub fn brief(&mut self, budget: usize) -> Vec<String> {
        let root = self.gs.g.root;
        let a = self.gs.d.agg(&self.gs.g, root).clone();
        let mut v = vec![format!(
            "{} r{}: {} obj{}, FAIL {} WARN {}",
            self.gs.g.title,
            self.gs.rev(),
            a.things,
            crate::graph::derive::stems_txt(&a.stems, 3),
            a.fails,
            a.warns
        )];
        // Goals verbatim within their share.
        let mut gl = Vec::new();
        let mut used = 0;
        let gb = BUDGET_GOALS.min(budget / 3);
        for (k, g) in self.gs.goals.iter().enumerate() {
            let l = format!("goal {} {g}", k + 1);
            let c = estimate(&l) + 1;
            if used + c > gb {
                gl.push(format!(
                    "...goals {}-{} -> ask goals",
                    k + 1,
                    self.gs.goals.len()
                ));
                break;
            }
            used += c;
            gl.push(l);
        }
        if gl.is_empty() {
            gl.push("goals: none (world goal <text>)".into());
        }
        v.extend(gl);
        v.push(query::CARD_LINE.to_string());
        // Expectations: failing, unknown, then smallest margins.
        let n = self.ex.len_live();
        if n > 0 {
            let fails = self
                .ex
                .live()
                .filter(|e| e.outcome.holds == Some(false))
                .count();
            let unk = self.ex.live().filter(|e| e.outcome.holds.is_none()).count();
            v.push(format!(
                "expects {n}: {} hold, {fails} FAIL, {unk} unknown; at risk first:",
                n - fails - unk
            ));
            let mut idx: Vec<usize> = (0..self.ex.list.len())
                .filter(|&e| self.ex.list[e].alive)
                .collect();
            idx.sort_by(|&x, &y| {
                let (ox, oy) = (&self.ex.list[x].outcome, &self.ex.list[y].outcome);
                let r = |o: &super::eval::Outcome| match o.holds {
                    Some(false) => 0,
                    None => 1,
                    Some(true) => 2,
                };
                r(ox)
                    .cmp(&r(oy))
                    .then(ox.rel().total_cmp(&oy.rel()))
                    .then(x.cmp(&y))
            });
            let cap = budget * 3 / 5;
            let mut used: usize = v.iter().map(|l| estimate(l) + 1).sum();
            let lines: Vec<String> =
                self.with(|cx, ex, _| idx.iter().take(12).map(|&e| ex.line(cx, e)).collect());
            let mut shown = 0;
            for l in lines {
                let c = estimate(&l) + 1;
                if used + c > cap {
                    break;
                }
                used += c;
                v.push(l);
                shown += 1;
            }
            if shown < n {
                v.push(format!("...{} more -> ask expects", n - shown));
            }
        } else {
            v.push("expects: none (world expect <claim> | ask propose)".into());
        }
        if !a.codes.is_empty() {
            let c: Vec<String> = a.codes.iter().map(|(k, n)| format!("{k} {n}")).collect();
            v.push(format!("open: {}", c.join(", ")));
            let mut fs = Vec::new();
            self.gs.d.findings_under(&self.gs.g, root, &mut fs);
            sort_findings(&self.gs.g, &self.gs.mem, &mut fs);
            for f in fs.iter().filter(|f| f.sev == Severity::Fail).take(2) {
                v.push(finding_line(&self.gs.g, f));
            }
        }
        let recent: Vec<String> = self
            .gs
            .journal
            .iter()
            .rev()
            .take(4)
            .map(|e| format!("r{} {}", e.rev, e.text))
            .collect();
        if !recent.is_empty() {
            v.push(format!("recent: {}", recent.join("; ")));
        }
        v.push("next: ask expects | ask changed since rN | ask propose".into());
        fit(v, budget, "ask brief budget=1000")
    }

    /// Everything that must survive a reset, as JSON.
    pub fn save(&self) -> String {
        let s = Saved {
            goals: self.gs.goals.clone(),
            log: self.log.clone(),
            journal: self.gs.journal.clone(),
        };
        serde_json::to_string(&s).unwrap_or_default()
    }

    /// Rebuilds a session from the base world and a [`Saved`] state: the journal's ops are
    /// replayed and each expectation statement is re-applied at the revision it was made.
    pub fn restore(base: Graph, rules: Rules, saved: &str) -> Result<Self, String> {
        let s: Saved = serde_json::from_str(saved).map_err(|e| e.to_string())?;
        let gs = GraphSession::new(base.clone(), rules);
        let mut es = ExpectSession::new(gs, Some(base));
        let mut li = 0;
        let apply_log = |es: &mut ExpectSession, li: &mut usize, upto: u64| {
            while *li < s.log.len() && s.log[*li].rev <= upto {
                let e = &s.log[*li];
                if let Some(c) = e.text.strip_prefix("expect ") {
                    let _ = es.add_claim(c, e.from.clone());
                } else if let Some(d) = e.text.strip_prefix("drop e") {
                    if let Ok(i) = d.parse::<u32>() {
                        es.ex.drop_id(i);
                        es.log.push(e.clone());
                    }
                }
                *li += 1;
            }
        };
        for e in &s.journal {
            apply_log(&mut es, &mut li, e.rev - 1);
            let nodes0 = es.gs.g.nodes.len();
            for op in &e.ops {
                journal::apply(&mut es.gs.g, &mut es.gs.d, op)?;
            }
            es.gs.d.refresh(&es.gs.g, es.gs.g.root);
            let _ = es.gs.d.take_stale();
            es.gs.mem.rev = e.rev;
            es.gs.mem.grow(es.gs.g.nodes.len());
            for op in &e.ops {
                if let Ok(id) = es.gs.g.resolve(op.path()) {
                    es.gs.mem.mtime[id.ix()] = e.rev;
                    es.gs.mem.sub_mtime[id.ix()] = e.rev;
                }
            }
            es.gs.journal.push(e.clone());
            let _ = es.after_patch(nodes0);
        }
        apply_log(&mut es, &mut li, u64::MAX);
        es.gs.goals = s.goals;
        Ok(es)
    }

    /// Things of the world (for benchmarks).
    pub fn things(&self) -> Vec<NodeId> {
        (0..self.gs.g.nodes.len() as u32)
            .map(NodeId)
            .filter(|&i| is_thing(&self.gs.g, i))
            .collect()
    }
}

/// `1-6,9` → [1..6, 9]; `all` → every candidate.
pub fn parse_picks(s: &str, n: usize) -> Result<Vec<usize>, String> {
    if s == "all" {
        return Ok((1..=n).collect());
    }
    let mut v = Vec::new();
    for part in s.split(',').filter(|p| !p.is_empty()) {
        match part.split_once('-') {
            Some((a, b)) => {
                let (a, b): (usize, usize) = (
                    a.parse()
                        .map_err(|_| format!("'{part}' is not a range like 1-6"))?,
                    b.parse()
                        .map_err(|_| format!("'{part}' is not a range like 1-6"))?,
                );
                v.extend(a..=b);
            }
            None => v.push(
                part.parse()
                    .map_err(|_| format!("'{part}' is not a number"))?,
            ),
        }
    }
    if let Some(bad) = v.iter().find(|&&k| k == 0 || k > n) {
        return Err(format!("no candidate {bad} (1-{n})"));
    }
    v.sort_unstable();
    v.dedup();
    Ok(v)
}

/// Splits a graph reply into its header and body lines.
fn split_reply(text: &str) -> (String, Vec<String>) {
    let mut it = text.lines();
    let h = it.next().unwrap_or_default().to_string();
    let l = it
        .map(|x| x.strip_prefix(' ').unwrap_or(x).to_string())
        .collect();
    (h, l)
}
