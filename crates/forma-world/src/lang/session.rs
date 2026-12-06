//! The lang session: patches in, consequences out.
//!
//! [`LangSession`] wraps a [`GraphSession`] (revisions, memo layer, handles, `ask`) and
//! adds the statement language: a patch is parsed, ordered by dependency, lowered statement
//! by statement to [`LOp`]s on the live graph, and either committed as one revision or
//! rolled back whole. The reply is the consequence diff ([`super::diff`]).

use std::collections::{BTreeMap, BTreeSet};
use std::time::Instant;

use serde::{Deserialize, Serialize};

use super::arch;
use super::ast::{Assign, Cond, PatMode, Sel, Statement, Stmt, Target, Value};
use super::diff::{self, Before, Change};
use super::errors::LangError;
use super::keys::{self, Takes};
use super::ops::{self, LOp, LUndo, Spec};
use super::parse::{self, with_fix};
use super::place;
use super::registry::{HeadCx, PatchView, Registry};
use super::units::{self, Dim};
use crate::graph::derive::{is_thing, Derived, Rules};
use crate::graph::journal::{pose_arr, Op};
use crate::graph::project::short;
use crate::graph::select;
use crate::graph::session::{Entry, GReply, GraphSession, BUDGET_MAX, BUDGET_MIN};
use crate::graph::store::{stem, Graph, Kind, NodeId};
use crate::graph::tokens::estimate;
use crate::math::{Quat, V3};

/// One journal entry of the lang session: the patch text and its lowered ops.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LEntry {
    pub rev: u64,
    pub text: String,
    pub ops: Vec<LOp>,
}

/// A lowered statement: ops, parameter changes for the diff, and lines said once.
#[derive(Default)]
pub struct Lowered {
    pub ops: Vec<LOp>,
    pub changes: Vec<Change>,
    /// `(salience, line)`: defaults said once, notes of pass-through heads.
    pub notes: Vec<(u32, String)>,
    /// Paths created.
    pub made: Vec<String>,
    /// Paths removed (with the number of nodes below).
    pub dropped: Vec<(String, usize)>,
}

impl Lowered {
    fn extend(&mut self, o: Lowered) {
        self.ops.extend(o.ops);
        self.changes.extend(o.changes);
        self.notes.extend(o.notes);
        self.made.extend(o.made);
        self.dropped.extend(o.dropped);
    }
}

/// The session.
pub struct LangSession {
    pub gs: GraphSession,
    /// Every committed patch, lowered: with the base world this rebuilds the world.
    pub journal: Vec<LEntry>,
    pub reg: Registry,
    /// Relative change above which a derived quantity is reported (default 5 %).
    pub threshold: f64,
    /// Test hook: fail the patch after the statement at this index was applied.
    pub inject_fail: Option<usize>,
    /// Paths a `put` of the current patch places: their `make` needs no free spot.
    deferred: BTreeSet<String>,
    /// `drop P; make P : …` in one patch: the written P resolved before the drop (its prefix
    /// alone may be ambiguous once P is gone).
    replaced: BTreeMap<String, String>,
    /// Their base centres (world): a replacement made without `at=` takes that place.
    replaced_at: BTreeMap<String, V3>,
    /// Wall time of the last patch by phase, ms: lower+apply, refresh+findings, reply.
    pub phase_ms: [f64; 3],
    /// Notes raised while reading values (a plain angle that looks like radians).
    pending: std::cell::RefCell<Vec<(u32, String)>>,
    /// Nodes the current patch reads without changing (the support of a `put`): the
    /// revision guard covers them too.
    reads: std::cell::RefCell<Vec<NodeId>>,
    /// `carry=no` in the current `set`: moves and resizes leave what rests on it in place.
    no_carry: bool,
    /// Why the current patch is destructive (a selector drop, a bulk set over
    /// [`CONFIRM_ABOVE`] things or over library parts or containers): it needs its dry-run
    /// reply first.
    destructive: std::cell::RefCell<Vec<String>>,
    /// The destructive patch whose dry run was shown, at its revision: sending it again
    /// unchanged at that revision applies it.
    confirmed: Option<(String, u64)>,
    /// The text of the destructive patch whose dry run was shown (for `confirm`).
    confirm_text: Option<String>,
    /// The text of the patch being run.
    cur_text: String,
    /// The memo layer before a patch that changes rules: a rollback restores it exactly
    /// (rebuilding it from scratch could find what the incremental state had not).
    snapshot: Option<Box<Derived>>,
    /// The ops of the last dry run (for a caller that applies them elsewhere).
    pub last_dry_ops: Vec<LOp>,
}

/// Default reply budget (estimated tokens): the header, the most salient lines and the
/// mandatory findings line; `budget=N` asks for more, `ask changed` gives the details.
pub const BUDGET_LANG: usize = 100;

/// A bulk `set` over more things than this needs its dry run first.
pub const CONFIRM_ABOVE: usize = 20;

type LR<T> = Result<T, LangError>;

/// Assembly texts being written in a patch: path → (lines, source statement of each line,
/// made in this patch).
type Pend = BTreeMap<String, (Vec<String>, Vec<usize>, bool)>;
/// A mechanism statement's error and the statement it comes from.
type AsmFail = Box<(LangError, usize)>;

fn err(code: &'static str, construct: &str, msg: impl Into<String>) -> LangError {
    LangError::new(code, construct, msg)
}

/// Dimensions text for replies: `180x90x90cm` (cm when every side is a whole cm).
pub fn dims_text(d: V3) -> String {
    let cm = [d.x * 100.0, d.y * 100.0, d.z * 100.0];
    if cm.iter().all(|v| (v - v.round()).abs() < 1e-6) {
        format!("{}x{}x{}cm", cm[0].round(), cm[1].round(), cm[2].round())
    } else {
        format!(
            "{}x{}x{}m",
            units::num((d.x * 1000.0).round() / 1000.0),
            units::num((d.y * 1000.0).round() / 1000.0),
            units::num((d.z * 1000.0).round() / 1000.0)
        )
    }
}

fn split_path(p: &str) -> (&str, &str) {
    match p.rfind('/') {
        Some(i) => (&p[..i], &p[i + 1..]),
        None => ("", p),
    }
}

fn join(dir: &str, name: &str) -> String {
    if dir.is_empty() {
        name.to_string()
    } else {
        format!("{dir}/{name}")
    }
}

/// The value printed for an assignment in a diff (`75cm`, `oak`).
fn vtext(v: &Value) -> String {
    v.print()
}

impl LangSession {
    pub fn new(g: Graph, rules: Rules) -> Self {
        Self::from_graph_session(GraphSession::new(g, rules))
    }

    pub fn from_graph_session(gs: GraphSession) -> Self {
        Self {
            gs,
            journal: Vec::new(),
            reg: Registry::default(),
            threshold: 0.05,
            inject_fail: None,
            deferred: BTreeSet::new(),
            replaced: BTreeMap::new(),
            replaced_at: BTreeMap::new(),
            pending: Default::default(),
            reads: Default::default(),
            no_carry: false,
            destructive: Default::default(),
            confirmed: None,
            confirm_text: None,
            cur_text: String::new(),
            snapshot: None,
            last_dry_ops: Vec::new(),
            phase_ms: [0.0; 3],
        }
    }

    pub fn rev(&self) -> u64 {
        self.gs.rev()
    }

    /// All lowered ops in journal order.
    pub fn ops(&self) -> Vec<LOp> {
        self.journal.iter().flat_map(|e| e.ops.clone()).collect()
    }

    /// The journal as JSON lines.
    pub fn journal_jsonl(&self) -> String {
        self.journal
            .iter()
            .filter_map(|e| serde_json::to_string(e).ok())
            .map(|s| format!("{s}\n"))
            .collect()
    }

    /// Rebuilds a world from its base and a journal; returns the content hash.
    pub fn replay(base: Graph, rules: Rules, journal: &[LEntry]) -> Result<u64, String> {
        let mut g = base;
        let mut d = Derived::new(&g, rules);
        d.refresh(&g, g.root);
        for e in journal {
            for op in &e.ops {
                ops::apply(&mut g, &mut d, op)?;
            }
            d.refresh(&g, g.root);
        }
        Ok(g.content_hash())
    }

    /// Runs one tool text: `world` (a patch), `world?` (dry run), `ask` (graph queries plus
    /// `ask defaults <path>`), anything else to the graph session.
    pub fn call(&mut self, tool: &str, text: &str) -> GReply {
        match tool {
            "world" => {
                let t = text.trim_start();
                // `ask …` sent to the world tool is a question, not a patch.
                if let Some(q) = t.strip_prefix("ask ") {
                    return self.call("ask", q);
                }
                match t.strip_prefix('?') {
                    Some(rest) => self.patch(rest, true),
                    None => self.patch(text, false),
                }
            }
            "world?" => self.patch(text, true),
            "ask" => {
                let t = text.trim();
                if let Some(rest) = t.strip_prefix("defaults") {
                    if rest.is_empty() || rest.starts_with(' ') {
                        self.gs.mem.calls += 1;
                        return self.ask_defaults(rest.trim());
                    }
                }
                // `ask assembly [NAME] QUESTION`: the mech track's answers on a lang-made
                // assembly (the most recently changed one unless named).
                if let Some(q) = t.strip_prefix("assembly") {
                    if q.is_empty() || q.starts_with(' ') {
                        self.gs.mem.calls += 1;
                        return self.ask_assembly(q.trim());
                    }
                }
                if t == "resume" || t.starts_with("resume ") {
                    self.gs.mem.calls += 1;
                    let b = t[6..]
                        .trim()
                        .strip_prefix("budget=")
                        .and_then(|x| x.parse().ok());
                    return self.ask_resume(b.unwrap_or(500));
                }
                self.gs.call("ask", text)
            }
            other => self.gs.call(other, text),
        }
    }

    fn reply(&self, lines: Vec<String>, ok: bool) -> GReply {
        let text: String = lines.iter().map(|l| format!("{l}\n")).collect();
        let tokens = estimate(&text);
        GReply { text, ok, tokens }
    }

    /// `ask resume`: what an agent that lost its context needs to continue, within `budget`
    /// tokens (default 500): the revision to guard with, the goals stated, what the world
    /// holds (things by kind in each top container), the open findings, and the last patches
    /// as written (newest last), cut to fit oldest first.
    fn ask_resume(&mut self, budget: usize) -> GReply {
        let g = &self.gs.g;
        let root = self.gs.d.agg(g, g.root).clone();
        let mut codes: Vec<(String, u64)> = root
            .codes
            .iter()
            .map(|(c, n)| (c.to_string(), *n))
            .collect();
        codes.sort_by_key(|x| std::cmp::Reverse(x.1));
        let codes_txt = if codes.is_empty() {
            String::new()
        } else {
            format!(
                " ({})",
                codes
                    .iter()
                    .take(3)
                    .map(|(c, n)| format!("{c} {n}"))
                    .collect::<Vec<_>>()
                    .join(", ")
            )
        };
        let title = match g.node(g.root).name.as_str() {
            "" => "world",
            t => t,
        };
        let mut head = vec![format!(
            "RESUME r{} {title}: {} things, {} FAIL {} WARN{codes_txt}; guard with @r{}",
            self.rev(),
            root.things,
            root.fails,
            root.warns,
            self.rev()
        )];
        if self.gs.goals.is_empty() {
            head.push("goals: none stated".into());
        } else {
            head.push(format!("goals: {}", self.gs.goals.join(" | ")));
        }
        // Things by kind under each top container, most recently changed first.
        let mut tops: Vec<NodeId> = g.node(g.root).children.clone();
        let sm = |i: NodeId| self.gs.mem.sub_mtime.get(i.ix()).copied().unwrap_or(0);
        tops.sort_by_key(|&t| std::cmp::Reverse(sm(t)));
        let mut kinds_lines = Vec::new();
        for t in tops {
            if !g.node(t).alive || g.node(t).library {
                continue;
            }
            let mut m: BTreeMap<String, usize> = BTreeMap::new();
            for k in g.descendants(t).into_iter().chain(std::iter::once(t)) {
                if g.node(k).alive && is_thing(g, k) {
                    *m.entry(stem(&g.node(k).name).to_string()).or_default() += 1;
                }
            }
            let n: usize = m.values().sum();
            if n == 0 {
                continue;
            }
            let mut v: Vec<(String, usize)> = m.into_iter().collect();
            v.sort_by_key(|x| std::cmp::Reverse(x.1));
            let top: Vec<String> = v.iter().take(4).map(|(k, c)| format!("{k} {c}")).collect();
            kinds_lines.push(format!(
                "{}: {n} things ({}{})",
                g.node(t).name,
                top.join(", "),
                if v.len() > 4 {
                    format!(", +{} kinds", v.len() - 4)
                } else {
                    String::new()
                }
            ));
        }
        let groups = kinds_lines.len();
        if groups > 6 {
            let n = groups - 5;
            kinds_lines.truncate(5);
            kinds_lines.push(format!("+{n} more top containers (ask outline)"));
        }
        head.extend(kinds_lines);
        let journal: Vec<String> = self
            .journal
            .iter()
            .map(|e| format!("r{}: {}", e.rev, e.text.replace('\n', "; ")))
            .collect();
        // The newest patches that fit; each cut to one short line.
        let used: usize = head.iter().map(|l| estimate(l) + 1).sum::<usize>() + 12;
        let mut tail: Vec<String> = Vec::new();
        let mut cost = used;
        for l in journal.iter().rev() {
            let l = if l.chars().count() > 160 {
                format!("{}…", l.chars().take(160).collect::<String>())
            } else {
                l.clone()
            };
            let c = estimate(&l) + 1;
            if cost + c > budget {
                break;
            }
            cost += c;
            tail.push(l);
        }
        tail.reverse();
        let omitted = journal.len() - tail.len();
        let mut lines = head;
        lines.push(format!(
            "last {} of {} patches{}:",
            tail.len(),
            journal.len(),
            if omitted > 0 {
                " (older: ask changed)"
            } else {
                ""
            }
        ));
        lines.extend(tail);
        self.reply(lines, true)
    }

    fn ask_assembly(&mut self, q: &str) -> GReply {
        let all = self.assemblies();
        let first = q.split_whitespace().next().unwrap_or("");
        let (a, q) = match all
            .iter()
            .find(|p| *p == first || p.ends_with(&format!("/{first}")))
        {
            Some(p) => (p.clone(), q[first.len()..].trim()),
            None => match all.first() {
                Some(p) => (p.clone(), q),
                None => {
                    return self.reply(
                        vec!["ERR EMPTY L1 ask: no assembly; make NAME : assembly".into()],
                        false,
                    )
                }
            },
        };
        let text = self.asm_text(&a).unwrap_or_default();
        let opts = crate::assembly::answer::BuildOpts {
            sweep: q.starts_with("sweep") || q.starts_with("clear"),
            ..Default::default()
        };
        let b = match crate::assembly::answer::build(&text, &opts) {
            Ok(b) => b,
            Err(es) => {
                return self.reply(
                    vec![format!("ERR ASSEMBLY L1 ask: {}", es[0].message)],
                    false,
                )
            }
        };
        let q2 = if q.is_empty() { "findings" } else { q };
        let lines = match crate::assembly::answer::ask(&b, q2) {
            Ok(l) => l,
            Err(e) => return self.reply(vec![format!("ERR VALUE L1 ask: {e}")], false),
        };
        let mut out = vec![format!("ASK r{} assembly {a}", self.rev())];
        out.extend(lines);
        self.reply(out, true)
    }

    /// The ops a patch would apply, without applying it: for a caller that lowers them onto
    /// another world (a Blender-backed session, through the graph builder's
    /// `lower_to_session`). Errors as the reply lines.
    pub fn dry_ops(&mut self, text: &str) -> Result<Vec<LOp>, Vec<String>> {
        self.last_dry_ops.clear();
        let r = self.call("world?", text);
        if r.ok {
            Ok(std::mem::take(&mut self.last_dry_ops))
        } else {
            Err(r.text.lines().map(str::to_string).collect())
        }
    }

    fn ask_defaults(&mut self, path: &str) -> GReply {
        let id = match self.gs.g.resolve(path) {
            Ok(i) => i,
            Err(m) => {
                return self.reply(
                    vec![format!("ERR UNKNOWN_NAME L1 ask: {}", m.text())],
                    false,
                )
            }
        };
        let n = self.gs.g.node(id);
        let t = n.params.text.get("defaults").cloned();
        let line = match t {
            Some(t) => format!("defaults {}: {t}", short(&self.gs.g, id)),
            None => format!(
                "{}: no defaults (everything was stated or it predates lang)",
                short(&self.gs.g, id)
            ),
        };
        self.reply(vec![format!("ASK r{}", self.rev()), line], true)
    }

    /// Whether a text is an old graph-world form handled by the graph session unchanged.
    fn legacy(text: &str) -> bool {
        let (t, _, _) = parse::strip_patch_args(text);
        let w: Vec<&str> = t.split_whitespace().collect();
        match w.first() {
            Some(&"move") if w.get(2).is_some_and(|r| parse::is_relation(r)) => false,
            Some(v) if parse::LEGACY.contains(v) => true,
            Some(&"make") => w.get(2) == Some(&"like"),
            _ => false,
        }
    }

    /// Applies (or dry-runs) a patch and returns the consequence diff.
    pub fn patch(&mut self, text: &str, dry: bool) -> GReply {
        self.gs.mem.calls += 1;
        if Self::legacy(text) {
            self.gs.mem.calls -= 1;
            let n0 = self.gs.journal.len();
            let r = self.gs.call("world", text);
            for e in self.gs.journal[n0..].iter().cloned() {
                self.journal.push(LEntry {
                    rev: e.rev,
                    text: e.text.clone(),
                    ops: e.ops.iter().map(|o| LOp::G { op: o.clone() }).collect(),
                });
            }
            return r;
        }
        // `confirm`: apply the destructive patch whose dry run was just shown, if nothing
        // changed since.
        if text.trim() == "confirm" {
            return match (self.confirm_text.clone(), &self.confirmed) {
                (Some(t), Some((_, r))) if *r == self.rev() => self.patch(&t, dry),
                _ => self.reply(
                    vec!["ERR CONFIRM L1 confirm: no dry run to confirm at this revision; nothing applied".into()],
                    false,
                ),
            };
        }
        self.cur_text = text.to_string();
        let (mut p, errs) = parse::parse_patch(text);
        p.dry = dry;
        let budget = p
            .budget
            .unwrap_or(BUDGET_LANG)
            .clamp(BUDGET_MIN, BUDGET_MAX);
        if !errs.is_empty() {
            let mut errs = errs;
            for e in errs.iter_mut() {
                if e.fix.is_none() && e.code == "VALUE" {
                    if let Some(st) = self.suggest_missing(text) {
                        *e = e.clone().suggest(st);
                    }
                }
            }
            let mut lines: Vec<String> = errs.iter().map(LangError::render).collect();
            lines.push("nothing applied".into());
            return self.reply(fit(lines, budget), false);
        }
        if p.stmts.is_empty() {
            return self.reply(
                vec!["ERR PARSE L1 patch: empty patch; e.g. set table height=75cm".into()],
                false,
            );
        }
        match self.run(&p.stmts, p.guard, dry, budget) {
            Ok(lines) => self.reply(lines, true),
            Err(lines) => self.reply(lines, false),
        }
    }

    // ---------------------------------------------------------------------------------
    // the patch pipeline
    // ---------------------------------------------------------------------------------

    fn order(&self, stmts: &[Statement]) -> Vec<usize> {
        let key = |s: &Stmt| -> (u8, usize) {
            match s {
                // `make each/x … for each <selector>` iterates over what the patch's own
                // makes and patterns created: after them.
                Stmt::Make { each: Some(_), .. } => (4, 1),
                Stmt::Make { path, .. } => (0, path.matches('/').count()),
                Stmt::Rule { .. } => (2, 0),
                Stmt::Set { .. } => (3, 0),
                Stmt::Pattern { .. } => (4, 0),
                Stmt::Fasten { .. } => (5, 0),
                Stmt::Put { .. } => (6, 0),
                Stmt::Head { .. } => (7, 0),
                Stmt::Drop { .. } => (8, 0),
            }
        };
        // `drop P; make P : …` in one patch is a replacement: that drop goes first.
        let made: Vec<&str> = stmts
            .iter()
            .filter_map(|s| match &s.stmt {
                Stmt::Make { path, .. } => Some(path.as_str()),
                _ => None,
            })
            .collect();
        let key2 = |s: &Stmt| -> (u8, usize) {
            match s {
                Stmt::Drop { target } if target.path().is_some_and(|p| made.contains(&p)) => (0, 0),
                o => {
                    let (a, b) = key(o);
                    (a + 1, b)
                }
            }
        };
        let mut idx: Vec<usize> = (0..stmts.len()).collect();
        idx.sort_by_key(|&i| (key2(&stmts[i].stmt), i));
        // `put a on b` after any `put b …` in the same patch.
        let puts: Vec<usize> = idx
            .iter()
            .copied()
            .filter(|&i| matches!(stmts[i].stmt, Stmt::Put { .. }))
            .collect();
        if puts.len() > 1 {
            let mut done: Vec<usize> = Vec::new();
            let mut left = puts.clone();
            let mut guard = 0;
            while !left.is_empty() && guard < 1000 {
                guard += 1;
                let pick = left
                    .iter()
                    .position(|&i| {
                        let Stmt::Put { other, .. } = &stmts[i].stmt else {
                            return true;
                        };
                        !left.iter().any(|&j| {
                            j != i
                                && matches!(&stmts[j].stmt, Stmt::Put { target, .. } if target.path() == Some(other.as_str()))
                        })
                    })
                    .unwrap_or(0);
                done.push(left.remove(pick));
            }
            let start = idx.iter().position(|i| puts.contains(i)).unwrap_or(0);
            let mut k = 0;
            for slot in idx.iter_mut().skip(start) {
                if puts.contains(slot) {
                    *slot = done[k];
                    k += 1;
                }
            }
        }
        idx
    }

    fn run(
        &mut self,
        stmts: &[Statement],
        guard: Option<u64>,
        dry: bool,
        budget: usize,
    ) -> Result<Vec<String>, Vec<String>> {
        let t0 = Instant::now();
        if let Some(r0) = guard {
            if r0 > self.rev() {
                return Err(vec![format!(
                    "ERR STALE L1 patch: @r{r0} is a future revision (now r{}); nothing applied; resend with @r{}",
                    self.rev(),
                    self.rev()
                )]);
            }
        }
        self.reads.borrow_mut().clear();
        self.destructive.borrow_mut().clear();
        // Mechanism statements: translated to the assembly text and built first.
        let (asm_done, asm_low) = match self.asm_pass(stmts) {
            Ok(x) => x,
            Err(b) => {
                let (e, i) = *b;
                return Err(self.abort(Vec::new(), e, &stmts[i]));
            }
        };
        let has_rule = stmts.iter().any(|s| matches!(s.stmt, Stmt::Rule { .. }));
        self.snapshot = has_rule.then(|| Box::new(self.gs.d.clone()));
        let mut rule_pre = has_rule.then(|| {
            self.gs.d.refresh(&self.gs.g, self.gs.g.root);
            all_findings(&self.gs.g, &mut self.gs.d)
        });
        let c0 = self.gs.d.counters;
        let _ = self.gs.d.take_stale();
        let mut undos: Vec<LUndo> = Vec::new();
        let mut touched: Vec<NodeId> = Vec::new();
        let mut all = Lowered::default();
        let mut before = Before::default();
        let order = self.order(stmts);
        self.deferred = stmts
            .iter()
            .filter_map(|s| match &s.stmt {
                Stmt::Put {
                    target: Target::Path { path, .. },
                    ..
                } => Some(path.clone()),
                _ => None,
            })
            .collect();
        let made_paths: BTreeSet<&str> = stmts
            .iter()
            .filter_map(|s| match &s.stmt {
                Stmt::Make { path, .. } => Some(path.as_str()),
                _ => None,
            })
            .collect();
        self.replaced = stmts
            .iter()
            .filter_map(|s| match &s.stmt {
                Stmt::Drop {
                    target: Target::Path { path, .. },
                } if made_paths.contains(path.as_str()) => self
                    .gs
                    .g
                    .resolve(path)
                    .ok()
                    .map(|id| (path.clone(), self.gs.g.path(id))),
                _ => None,
            })
            .collect();
        self.replaced_at.clear();
        for full in self.replaced.values() {
            if let Ok(id) = self.gs.g.resolve(full) {
                if let Some((lo, hi)) = place::bounds(&self.gs.g, &mut self.gs.d, id) {
                    let b = self.gs.d.rules.from_up(V3::new(
                        (lo.x + hi.x) * 0.5,
                        (lo.y + hi.y) * 0.5,
                        lo.z,
                    ));
                    self.replaced_at.insert(full.clone(), b);
                }
            }
        }
        let n_nodes0 = self.gs.g.nodes.len();
        if !asm_low.ops.is_empty() {
            for op in &asm_low.ops {
                if let Ok(id) = self.gs.g.resolve(op.path()) {
                    before.snap(&self.gs.g, &mut self.gs.d, id);
                }
                match ops::apply(&mut self.gs.g, &mut self.gs.d, op) {
                    Ok((u, id)) => {
                        undos.push(u);
                        touched.push(id);
                    }
                    Err(m) => {
                        let e = err("REFUSED", "make", m);
                        return Err(self.abort(undos, e, &stmts[0]));
                    }
                }
            }
            all.extend(asm_low);
        }
        // Drops are resolved before any is applied (`drop table; drop things on table`).
        let drop_ix: Vec<usize> = order
            .iter()
            .copied()
            .filter(|&i| matches!(stmts[i].stmt, Stmt::Drop { .. }) && !asm_done.contains(&i))
            .collect();
        let mut drop_low: Vec<(usize, Lowered)> = Vec::new();
        for (k, &i) in order.iter().enumerate() {
            if asm_done.contains(&i) {
                continue;
            }
            let st = &stmts[i];
            let low = if let Stmt::Drop { .. } = st.stmt {
                if drop_low.is_empty() {
                    for &j in &drop_ix {
                        match self.lower(&stmts[j]) {
                            Ok(l) => drop_low.push((j, l)),
                            Err(e) => {
                                return Err(self.abort(undos, e, &stmts[j]));
                            }
                        }
                    }
                    // Every drop's nodes, as they are before any drop applies (a jar is not
                    // "floating" because its counter went first in the same patch).
                    for (_, l) in &drop_low {
                        for op in &l.ops {
                            if let Ok(id) = self.gs.g.resolve(op.path()) {
                                if id.ix() < n_nodes0 {
                                    before.snap(&self.gs.g, &mut self.gs.d, id);
                                }
                            }
                        }
                    }
                }
                match drop_low.iter().position(|x| x.0 == i) {
                    Some(p) => std::mem::take(&mut drop_low[p].1),
                    None => Lowered::default(),
                }
            } else {
                match self.lower(st) {
                    Ok(l) => l,
                    Err(e) => return Err(self.abort(undos, e, st)),
                }
            };
            // Snapshots of everything the statement touches, before any of its ops applies
            // (a later op's node must not be read in the half-applied state).
            for op in &low.ops {
                if let Ok(id) = self.gs.g.resolve(op.path()) {
                    if id.ix() < n_nodes0 {
                        before.snap(&self.gs.g, &mut self.gs.d, id);
                    }
                }
                if let LOp::Add { path, .. } = op {
                    if let Ok(pid) = self.gs.g.resolve(split_path(path).0) {
                        if pid.ix() < n_nodes0 {
                            before.snap(&self.gs.g, &mut self.gs.d, pid);
                        }
                    }
                }
                if let LOp::G {
                    op: Op::Copy { path, .. },
                } = op
                {
                    if let Ok(pid) = self.gs.g.resolve(split_path(path).0) {
                        if pid.ix() < n_nodes0 {
                            before.snap(&self.gs.g, &mut self.gs.d, pid);
                        }
                    }
                }
            }
            for op in &low.ops {
                match ops::apply(&mut self.gs.g, &mut self.gs.d, op) {
                    Ok((u, id)) => {
                        undos.push(u);
                        touched.push(id);
                    }
                    Err(m) => {
                        let e = err("REFUSED", st.stmt.head(), m);
                        return Err(self.abort(undos, e, st));
                    }
                }
            }
            all.extend(low);
            if self.inject_fail == Some(k) {
                let e = err("REFUSED", st.stmt.head(), "injected failure (test)");
                return Err(self.abort(undos, e, st));
            }
        }
        // A part that uses still instantiate is not dropped from under them.
        if !all.dropped.is_empty() {
            let g = &self.gs.g;
            let dangling: Vec<NodeId> = (0..g.nodes.len() as u32)
                .map(NodeId)
                .filter(|&i| g.node(i).alive)
                .filter(|&i| g.node(i).params.part.is_some_and(|p| !g.node(p).alive))
                .collect();
            if let Some(&u0) = dangling.first() {
                let part = g
                    .node(u0)
                    .params
                    .part
                    .map(|p| g.path(p))
                    .unwrap_or_default();
                let n = dangling.len();
                let e = err(
                    "USED",
                    "drop",
                    format!(
                        "{part} is used by {n} thing{} ({}{}); drop them in the same patch, or keep it",
                        if n == 1 { "" } else { "s" },
                        short(g, u0),
                        if n > 1 { format!(" +{}", n - 1) } else { String::new() }
                    ),
                );
                let st = stmts
                    .iter()
                    .find(|s| matches!(s.stmt, Stmt::Drop { .. }))
                    .unwrap_or(&stmts[0]);
                return Err(self.abort(undos, e, st));
            }
        }
        let key = stmts
            .iter()
            .map(|s| s.stmt.print())
            .collect::<Vec<_>>()
            .join("; ");
        let why: Vec<String> = self.destructive.borrow().clone();
        let need_confirm =
            !dry && !why.is_empty() && self.confirmed.as_ref() != Some(&(key.clone(), self.rev()));
        let user_dry = dry;
        let dry = dry || need_confirm;
        // A confirmed destructive patch: its details were in the dry run.
        let confirmed_now = !dry && !why.is_empty();
        if !why.is_empty() {
            self.confirmed = (user_dry || need_confirm).then(|| (key.clone(), self.rev()));
            self.confirm_text = self.confirmed.as_ref().map(|_| self.cur_text.clone());
        }
        if all.ops.is_empty() {
            self.rollback(undos);
            return Err(vec![
                "ERR NOTHING L1 patch: the patch changes nothing; nothing applied".into(),
            ]);
        }
        // Revision guard: refuse if a node the patch touches changed after r0.
        if let Some(r0) = guard {
            let reads: Vec<NodeId> = self.reads.borrow().clone();
            let moved: Vec<NodeId> = touched
                .iter()
                .chain(reads.iter())
                .copied()
                .filter(|t| t.ix() < n_nodes0)
                .filter(|t| self.gs.mem.mtime.get(t.ix()).copied().unwrap_or(0) > r0)
                .collect::<BTreeSet<_>>()
                .into_iter()
                .collect();
            if !moved.is_empty() {
                self.rollback(undos);
                return Err(self.stale(r0, &moved, budget));
            }
        }
        let t_apply = t0.elapsed().as_secs_f64() * 1000.0;
        let stale = self.gs.d.take_stale();
        // Peers: the things beside a changed thing (a symmetric pair, a row) can gain or lose
        // findings although they did not change; they are compared too.
        let scope = peer_scope(&self.gs.g, &stale);
        let (fb, fa) = match rule_pre.take() {
            // A rule changes what every thing is judged by: all things are compared.
            Some(pre) => {
                self.gs.d.refresh(&self.gs.g, self.gs.g.root);
                (pre, all_findings(&self.gs.g, &mut self.gs.d))
            }
            None => {
                let fb = diff::findings_before(&self.gs.g, &self.gs.d, &scope);
                self.gs.d.refresh(&self.gs.g, self.gs.g.root);
                (fb, diff::findings_after(&self.gs.g, &mut self.gs.d, &scope))
            }
        };
        let dc = self.gs.d.counters.since(&c0);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        let rev_next = if dry { self.rev() } else { self.rev() + 1 };
        let changed: Vec<NodeId> = touched
            .iter()
            .copied()
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        let ex = {
            let mut v = PatchView {
                g: &self.gs.g,
                d: &mut self.gs.d,
                changed: &changed,
                stale: &stale,
                rev: rev_next,
                dry,
            };
            self.reg.expectations(&mut v)
        };
        let d = diff::Diff {
            rev: rev_next,
            dry,
            changes: &all.changes,
            made: &all.made,
            dropped: &all.dropped,
            notes: &all.notes,
            nodes: dc.total(),
            ms,
            before: &before,
            fb: &fb,
            fa: &fa,
            ex: &ex,
            threshold: self.threshold,
        };
        let t_ref = t0.elapsed().as_secs_f64() * 1000.0;
        let (mut lines, app, clr) = diff::render(&self.gs.g, &mut self.gs.d, &d, budget);
        // An assembly's counts are part of the mandatory last line.
        let asm_counts: Vec<String> = all
            .notes
            .iter()
            .filter(|n| n.0 == 99 && n.1.starts_with("assembly "))
            .map(|n| n.1.clone())
            .collect();
        if !asm_counts.is_empty() {
            lines.retain(|l| !asm_counts.contains(l));
            if let Some(last) = lines.last_mut() {
                for c in &asm_counts {
                    last.push_str(&format!(" · {c}"));
                }
            }
        }
        if confirmed_now && lines.len() >= 2 {
            // The details were in the dry run: what was applied, and the findings line.
            let last = lines.pop().unwrap_or_default();
            let h = lines[0].clone();
            let tail = h.rfind(" · ").map_or("", |i| &h[i..]).to_string();
            lines = vec![format!("r{rev_next} applied as in the dry run{tail}"), last];
        }
        self.phase_ms = [
            t_apply,
            t_ref - t_apply,
            t0.elapsed().as_secs_f64() * 1000.0 - t_ref,
        ];
        if dry {
            self.last_dry_ops = all.ops.clone();
            self.rollback(undos);
            if need_confirm {
                let mut l = vec![format!(
                    "ERR CONFIRM L1 patch: {}, not applied; send confirm",
                    why.join(", ")
                )];
                l.extend(lines);
                return Err(l);
            }
            return Ok(lines);
        }
        // Commit.
        self.gs.mem.rev += 1;
        let r = self.gs.mem.rev;
        self.gs.mem.grow(self.gs.g.nodes.len());
        let calls = self.gs.mem.calls;
        for &id in &changed {
            self.gs.mem.mtime[id.ix()] = r;
            self.gs.mem.sub_mtime[id.ix()] = r;
            self.gs.mem.touched_at[id.ix()] = calls;
            for a in self.gs.g.ancestors(id) {
                self.gs.mem.sub_mtime[a.ix()] = r;
            }
        }
        let text = stmts
            .iter()
            .map(|s| s.stmt.print())
            .collect::<Vec<_>>()
            .join("; ");
        self.gs.journal.push(Entry {
            rev: r,
            text: text.clone(),
            ops: all
                .ops
                .iter()
                .filter_map(|o| match o {
                    LOp::G { op } => Some(op.clone()),
                    _ => None,
                })
                .collect(),
            appeared: app,
            cleared: clr,
        });
        self.journal.push(LEntry {
            rev: r,
            text,
            ops: all.ops,
        });
        self.gs.last_edit = Some((dc, ms));
        Ok(lines)
    }

    fn rollback(&mut self, undos: Vec<LUndo>) {
        let snap = self.snapshot.take();
        for u in undos.into_iter().rev() {
            if snap.is_some() {
                ops::undo_graph(&mut self.gs.g, &mut self.gs.d, u);
            } else {
                ops::undo(&mut self.gs.g, &mut self.gs.d, u);
            }
        }
        if let Some(d) = snap {
            let counters = self.gs.d.counters;
            self.gs.d = *d;
            self.gs.d.counters = counters;
        } else {
            self.gs.d.refresh(&self.gs.g, self.gs.g.root);
        }
        let _ = self.gs.d.take_stale();
    }

    /// Rolls back, then attaches a corrected statement to the error.
    fn abort(&mut self, undos: Vec<LUndo>, e: LangError, st: &Statement) -> Vec<String> {
        self.rollback(undos);
        let mut e = e;
        e.line = st.line;
        if e.construct.is_empty() {
            e.construct = st.stmt.head().into();
        }
        let src = st.src.clone();
        let line = st.line;
        let e = with_fix(e, &src, line, |t| self.check(t));
        vec![e.render(), "nothing applied".into()]
    }

    /// Whether a statement text parses and lowers against the current world.
    fn check(&mut self, t: &str) -> Result<(), LangError> {
        for r in super::lex::split(t) {
            let s = parse::parse_raw(&r.text, 1)?;
            let st = Statement {
                stmt: s,
                line: 1,
                src: r.text.clone(),
            };
            // A mechanism statement checks against its assembly's builder.
            let one = std::slice::from_ref(&st);
            match self.asm_pass(one) {
                Ok((done, _)) if done.contains(&0) => continue,
                Ok(_) => {}
                Err(b) => return Err(b.0),
            }
            self.lower(&st)?;
        }
        Ok(())
    }

    fn stale(&mut self, r0: u64, moved: &[NodeId], budget: usize) -> Vec<String> {
        let names: Vec<String> = moved
            .iter()
            .take(4)
            .map(|&t| short(&self.gs.g, t))
            .collect();
        let mut l = vec![format!(
            "ERR STALE L1 patch: {}{} changed since r{r0}; nothing applied; re-read, then resend with @r{}",
            names.join(", "),
            if moved.len() > 4 {
                format!(" +{}", moved.len() - 4)
            } else {
                String::new()
            },
            self.rev()
        )];
        // The difference: patches after r0 that touched these nodes.
        let paths: BTreeSet<String> = moved.iter().map(|&t| self.gs.g.path(t)).collect();
        for e in self.journal.iter().rev().filter(|e| e.rev > r0) {
            if e.ops.iter().any(|o| paths.contains(o.path())) {
                l.push(format!("r{}: {}", e.rev, e.text));
            }
        }
        fit(l, budget)
    }

    // ---------------------------------------------------------------------------------
    // resolution
    // ---------------------------------------------------------------------------------

    /// Resolves one path written at `span` in the statement; a miss carries a repair.
    /// Whether a node is a library definition (or below one): reachable by its explicit
    /// path, never by a short name or a suggestion.
    pub fn is_lib(&self, id: NodeId) -> bool {
        let g = &self.gs.g;
        g.node(id).library || g.ancestors(id).iter().any(|a| g.node(*a).library)
    }

    /// Alive nodes whose path ends with the segments of `path` (segment-aligned).
    fn suffix_candidates(&self, path: &str) -> Vec<NodeId> {
        let g = &self.gs.g;
        let segs: Vec<&str> = path.trim_matches('/').split('/').collect();
        let Some(last) = segs.last() else {
            return Vec::new();
        };
        g.named(last)
            .iter()
            .copied()
            .filter(|&i| {
                let mut cur = Some(i);
                for s in segs.iter().rev() {
                    match cur {
                        Some(c) if c != g.root && g.node(c).name == *s => cur = g.node(c).parent,
                        _ => return false,
                    }
                }
                g.node(i).alive
            })
            .collect()
    }

    /// A path whose prefix resolves (also through a rename) and whose rest is a child walk.
    fn walk_from_prefix(&self, path: &str) -> Option<NodeId> {
        let g = &self.gs.g;
        let segs: Vec<&str> = path.trim_matches('/').split('/').collect();
        for i in (1..segs.len()).rev() {
            if let Ok(mut cur) = g.resolve(&segs[..i].join("/")) {
                let mut ok = true;
                for s in &segs[i..] {
                    match g.child_or_member(cur, s) {
                        Some(c) => cur = c,
                        None => {
                            ok = false;
                            break;
                        }
                    }
                }
                if ok {
                    return Some(cur);
                }
            }
        }
        None
    }

    /// Resolves one path written at `span`. Library definitions never shadow world things
    /// (`table` is the table in the room, not `lib/table`). A miss offers a corrected path
    /// only when the correction passes the confidence test of [`confident_fix`]; otherwise
    /// it lists the nearest names and asks.
    fn resolve(&self, path: &str, span: super::lex::Span, head: &str) -> LR<NodeId> {
        if let Ok(i) = self.gs.g.resolve(path) {
            // A short name that happens to be unique only because… it is a library part:
            // fine when written as a library path, else look for a world thing first.
            if !self.is_lib(i) || path.contains('/') && self.is_lib_path(path) {
                return Ok(i);
            }
            let world: Vec<NodeId> = self
                .suffix_candidates(path)
                .into_iter()
                .filter(|&c| !self.is_lib(c))
                .collect();
            if world.len() == 1 {
                return Ok(world[0]);
            }
            return Ok(i);
        }
        let cands = self.suffix_candidates(path);
        let world: Vec<NodeId> = cands.iter().copied().filter(|&c| !self.is_lib(c)).collect();
        if world.len() == 1 && cands.len() > 1 {
            return Ok(world[0]);
        }
        if let Some(i) = self.walk_from_prefix(path) {
            return Ok(i);
        }
        let a = span.col.saturating_sub(1) as usize;
        let b = a + span.len as usize;
        // `kitchen.chair_1`: dots for slashes.
        if path.contains('.') && !path.contains('/') {
            let alt = path.replace('.', "/");
            if self.gs.g.resolve(&alt).is_ok() {
                return Err(err("SEPARATOR", head, "paths use '/', not '.'").repair(a, b, alt));
            }
        }
        if world.len() > 1 {
            let mut near: Vec<NodeId> = world;
            near.sort_by_key(|&i| (self.gs.g.depth(i), self.gs.g.order_key(i)));
            let n = near.len();
            return Err(err(
                "AMBIGUOUS",
                head,
                format!("{n} nodes match '{path}'; name one"),
            )
            .near(near.iter().take(4).map(|&i| self.gs.g.path(i)).collect()));
        }
        let lib_ok = self.is_lib_path(path);
        let near: Vec<String> = suggest_path(&self.gs.g, path)
            .into_iter()
            .filter(|p| lib_ok || self.gs.g.resolve(p).map_or(true, |i| !self.is_lib(i)))
            .collect();
        let mut e = err("UNKNOWN_NAME", head, format!("no node '{path}'"))
            .near(near.iter().map(|n| self.short_path(n)).collect());
        if span.len > 0 {
            if let Some(fix) = confident_fix(path, &near) {
                e = e.repair(a, b, fix);
            }
        }
        Err(e)
    }

    /// Materials already used in the world (foreign worlds bring their own names).
    fn world_materials(&self) -> std::collections::BTreeSet<String> {
        let g = &self.gs.g;
        (0..g.nodes.len())
            .filter_map(|i| {
                let n = &g.nodes[i];
                n.alive.then(|| n.params.material.clone()).flatten()
            })
            .collect()
    }

    /// A material word is known when it is a material already used in the world, or one of
    /// its tokens is a material name or alias exactly (`brushed_steel`, not `ssteel`).
    fn known_material(&self, w: &str) -> bool {
        let toks = crate::world::materials::tokens(w);
        let lw = toks.join("_");
        MATERIAL_WORDS.contains(&lw.as_str())
            || toks.iter().any(|t| {
                MATERIAL_WORDS.contains(&t.as_str())
                    || t.len() > 3
                        && t.ends_with('s')
                        && MATERIAL_WORDS.contains(&&t[..t.len() - 1])
            })
            || self.world_materials().contains(w)
    }

    /// For a `set` with a value left out (`key=`, in the assignments or in a `where`): the
    /// same statement with the value most of the peers have (same stem as the target, not
    /// library parts) — for `pos`, the thing's own position — checked to parse and resolve,
    /// never applied. The agent chooses.
    fn suggest_missing(&mut self, text: &str) -> Option<String> {
        let (t, _, _) = parse::strip_patch_args(text);
        for r in super::lex::split(&t) {
            let w: Vec<&str> = r.text.split_whitespace().collect();
            if w.first() != Some(&"set") || w.len() < 3 {
                continue;
            }
            let Some(k) = w.iter().position(|x| x.ends_with('=') && x.len() > 1) else {
                continue;
            };
            let key = w[k].trim_end_matches('=');
            let id = self.gs.g.resolve(w[1]).ok();
            let stem_w: String = match id {
                Some(i) => crate::graph::store::stem(&self.gs.g.node(i).name).to_string(),
                None => {
                    let last = w[1].rsplit('/').next().unwrap_or(w[1]);
                    let last = last.trim_end_matches('*').trim_end_matches(['_', '-']);
                    match super::arch::singular(last) {
                        Some(a) => a.name.to_string(),
                        None => crate::graph::store::stem(last.trim_end_matches('s')).to_string(),
                    }
                }
            };
            let mut cands = self.likely_values(&stem_w, id, key);
            if key == "pos" {
                cands = id
                    .map(|i| {
                        let p = self.gs.g.node(i).params.pose.translation;
                        let r3 = |x: f64| units::num((x * 1000.0).round() / 1000.0);
                        vec![format!("({},{},{})m", r3(p.x), r3(p.y), r3(p.z))]
                    })
                    .unwrap_or_default();
            }
            for v in cands.into_iter().take(6) {
                let mut w2: Vec<String> = w.iter().map(|x| x.to_string()).collect();
                w2[k] = format!("{key}={v}");
                let st = w2.join(" ");
                if self.check(&st).is_ok() {
                    return Some(st);
                }
            }
        }
        None
    }

    /// Values of `key` among things of stem `st` (not library parts), most common first;
    /// with a single target `id`, values it already has come last.
    fn likely_values(&mut self, st: &str, id: Option<NodeId>, key: &str) -> Vec<String> {
        let g = &self.gs.g;
        let peers: Vec<NodeId> = (0..g.nodes.len() as u32)
            .map(NodeId)
            .filter(|&i| {
                let n = g.node(i);
                n.alive && crate::graph::store::stem(&n.name) == st && Some(i) != id
            })
            .filter(|&i| !self.is_lib(i))
            .collect();
        let val = |i: NodeId, d: &mut crate::graph::derive::Derived| -> Option<String> {
            let n = g.node(i);
            let dims = g.geom(i).map(|ge| ge.dims() * n.params.scale);
            let cm = |x: f64| format!("{}cm", units::num((x * 100.0).round()));
            match key {
                "height" => dims.map(|v| cm(v.z)),
                "width" => dims.map(|v| cm(v.x)),
                "depth" => dims.map(|v| cm(v.y)),
                "material" => n.params.material.clone(),
                "mass" => Some(format!(
                    "{}kg",
                    units::num(d.local(g, i).mass.round().max(1.0))
                )),
                "role" => n.params.role.map(|r| format!("{r:?}").to_ascii_lowercase()),
                k => n.params.text.get(k).cloned(),
            }
        };
        let mut count: BTreeMap<String, usize> = BTreeMap::new();
        for &p in &peers {
            if let Some(v) = val(p, &mut self.gs.d) {
                *count.entry(v).or_default() += 1;
            }
        }
        let own = id.and_then(|i| val(i, &mut self.gs.d));
        let mut v: Vec<(String, usize)> = count.into_iter().collect();
        v.sort_by_key(|x| (Some(&x.0) == own.as_ref(), std::cmp::Reverse(x.1)));
        let mut out: Vec<String> = v.into_iter().map(|x| x.0).collect();
        if out.is_empty() {
            out.extend(own);
        }
        out
    }

    /// A target that names one node by its path (no glob, no plural, no selector): the only
    /// kind a destructive statement may use without its dry run first.
    fn exact(&self, target: &Target) -> bool {
        match target {
            Target::Path { path, .. } => {
                !path.contains(['*', '?', '[']) && self.gs.g.resolve(path).is_ok()
            }
            Target::Sel(_) => false,
        }
    }

    /// The assembly text stored on `path`, when it is an assembly node.
    fn asm_text(&self, path: &str) -> Option<String> {
        let id = self.gs.g.resolve(path).ok()?;
        let n = self.gs.g.node(id);
        (n.alive && n.params.text.get("kind").map(String::as_str) == Some("assembly"))
            .then(|| n.params.text.get("asm").cloned().unwrap_or_default())
    }

    /// Every assembly in the world (full paths), most recently changed first.
    pub fn assemblies(&self) -> Vec<String> {
        let g = &self.gs.g;
        let mut v: Vec<(u64, String)> = (0..g.nodes.len() as u32)
            .map(NodeId)
            .filter(|&i| {
                let n = g.node(i);
                n.alive && n.params.text.get("kind").map(String::as_str) == Some("assembly")
            })
            .map(|i| {
                (
                    self.gs.mem.mtime.get(i.ix()).copied().unwrap_or(0),
                    g.path(i),
                )
            })
            .collect();
        v.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
        v.into_iter().map(|x| x.1).collect()
    }

    /// Mechanism statements of a patch, in written order: translated into the assembly text
    /// of their assembly (made in the patch, named by a path prefix, or the only/current
    /// one), then built by the mech track's builder. Returns the statements consumed and the
    /// ops that store the new texts; an error names the statement it comes from.
    fn asm_pass(&mut self, stmts: &[Statement]) -> Result<(BTreeSet<usize>, Lowered), AsmFail> {
        use super::asm;
        let mut done = BTreeSet::new();
        let mut low = Lowered::default();
        if !stmts.iter().any(|s| asm::candidate(&s.stmt)) {
            return Ok((done, low));
        }
        // The world's assemblies are scanned only when a statement may need "the only one"
        // (a part, a mechanism head, a fasten without a prefix): a plain `set` stays O(1).
        let needs_current = stmts.iter().any(|s| match &s.stmt {
            Stmt::Make { arch, .. } => asm::is_generator(arch),
            Stmt::Head { .. } | Stmt::Fasten { .. } => true,
            _ => false,
        });
        let existing = if needs_current {
            self.assemblies()
        } else {
            Vec::new()
        };
        // path -> (lines, source statement of each line, new?)
        let mut pend: Pend = BTreeMap::new();
        let mut cur: Option<String> = None;
        let is_asm = |p: &str, pend: &Pend| -> Option<String> {
            if pend.contains_key(p) {
                return Some(p.to_string());
            }
            self.asm_text(p).map(|_| {
                self.gs
                    .g
                    .resolve(p)
                    .map(|i| self.gs.g.path(i))
                    .unwrap_or_else(|_| p.to_string())
            })
        };
        // The assembly a path lies in: its longest prefix that is an assembly.
        let owner = |p: &str, pend: &Pend| -> Option<(String, String)> {
            let segs: Vec<&str> = p.split('/').collect();
            for k in (1..segs.len()).rev() {
                let pre = segs[..k].join("/");
                if let Some(a) = is_asm(&pre, pend) {
                    return Some((a, segs[k..].join("/")));
                }
            }
            None
        };
        let load = |a: &str, pend: &mut Pend| {
            if !pend.contains_key(a) {
                let t = self.asm_text(a).unwrap_or_default();
                let lines: Vec<String> = t.lines().map(str::to_string).collect();
                let src = vec![usize::MAX; lines.len()];
                pend.insert(a.to_string(), (lines, src, false));
            }
        };
        let current = |cur: &Option<String>| -> Option<String> {
            cur.clone()
                .or_else(|| (existing.len() == 1).then(|| existing[0].clone()))
        };
        for (i, st) in stmts.iter().enumerate() {
            let e = |m: LangError| Box::new((m, i));
            match &st.stmt {
                Stmt::Make {
                    path,
                    arch,
                    args,
                    words,
                    size,
                    ..
                } if arch == "assembly" => {
                    if self.gs.g.resolve(path).is_ok() || pend.contains_key(path) {
                        return Err(e(err("EXISTS", "make", format!("{path} exists"))));
                    }
                    if !size.is_empty() {
                        return Err(e(err(
                            "VALUE",
                            "make",
                            "an assembly has no size; its parts do",
                        )));
                    }
                    let _ = words;
                    let name = path.rsplit('/').next().unwrap_or(path);
                    let lines = asm::assembly_lines(name, args).map_err(e)?;
                    let n = lines.len();
                    pend.insert(path.clone(), (lines, vec![i; n], true));
                    cur = Some(path.clone());
                    done.insert(i);
                }
                Stmt::Make {
                    path,
                    arch,
                    args,
                    words,
                    size,
                    ..
                } => {
                    let (a, inst) = match owner(path, &pend) {
                        Some(x) => x,
                        None if !path.contains('/') && asm::is_generator(arch) => {
                            match current(&cur) {
                                Some(a) => (a, path.clone()),
                                None => continue,
                            }
                        }
                        None => continue,
                    };
                    if !size.is_empty() {
                        return Err(e(err(
                            "VALUE",
                            "make",
                            format!(
                                "a part's size is its parameters, e.g. make {inst} : {arch} r=43mm"
                            ),
                        )));
                    }
                    load(&a, &mut pend);
                    let ent = pend.get_mut(&a).expect("loaded");
                    if ent
                        .0
                        .iter()
                        .any(|l| l.starts_with(&format!("part {inst} =")))
                    {
                        return Err(e(err("EXISTS", "make", format!("{a} has a part {inst}"))));
                    }
                    let l = asm::part_line(&inst, arch, args, words, "make").map_err(e)?;
                    ent.0.push(l);
                    ent.1.push(i);
                    done.insert(i);
                }
                Stmt::Set {
                    target: Target::Path { path, .. },
                    assigns,
                } => {
                    if let Some(a) = is_asm(path, &pend) {
                        load(&a, &mut pend);
                        let (header, params) = asm::set_lines(assigns).map_err(e)?;
                        let ent = pend.get_mut(&a).expect("loaded");
                        for h in header {
                            let w0 = h.split_whitespace().next().unwrap_or("").to_string();
                            ent.0.retain(|l| !l.starts_with(&format!("{w0} ")));
                            ent.0.insert(1.min(ent.0.len()), h);
                            ent.1.insert(1.min(ent.1.len()), i);
                        }
                        if !params.is_empty() {
                            ent.0.push(format!("param {}", params.join(" ")));
                            ent.1.push(i);
                        }
                        done.insert(i);
                    } else if let Some((a, inst)) = owner(path, &pend) {
                        load(&a, &mut pend);
                        let ent = pend.get_mut(&a).expect("loaded");
                        let Some(k) = ent
                            .0
                            .iter()
                            .position(|l| l.starts_with(&format!("part {inst} =")))
                        else {
                            return Err(e(err(
                                "UNKNOWN_NAME",
                                "set",
                                format!("{a} has no part {inst}"),
                            )));
                        };
                        // The part's line, re-made with the new values (later values win).
                        let gen = ent.0[k].split_whitespace().nth(3).unwrap_or("").to_string();
                        let extra = asm::part_line(&inst, &gen, assigns, &[], "set").map_err(e)?;
                        let add = extra
                            .split_once(&format!("= {gen}"))
                            .map(|x| x.1.to_string())
                            .unwrap_or_default();
                        ent.0[k].push_str(&add);
                        ent.1[k] = i;
                        done.insert(i);
                    }
                }
                Stmt::Drop {
                    target: Target::Path { path, .. },
                } => {
                    if let Some((a, inst)) = owner(path, &pend) {
                        load(&a, &mut pend);
                        let ent = pend.get_mut(&a).expect("loaded");
                        let mentions = |l: &str| {
                            l.split(|c: char| c.is_whitespace() || c == ',')
                                .any(|t| t == inst || t.starts_with(&format!("{inst}.")))
                        };
                        let n0 = ent.0.len();
                        let keep: Vec<bool> = ent.0.iter().map(|l| !mentions(l)).collect();
                        if keep.iter().all(|k| *k) {
                            return Err(e(err(
                                "UNKNOWN_NAME",
                                "drop",
                                format!("{a} has no part {inst}"),
                            )));
                        }
                        let mut k = 0;
                        ent.0.retain(|_| {
                            k += 1;
                            keep[k - 1]
                        });
                        let mut k = 0;
                        ent.1.retain(|_| {
                            k += 1;
                            keep[k - 1]
                        });
                        let gone = n0 - ent.0.len();
                        if gone > 1 {
                            self.destructive.borrow_mut().push(format!(
                                "drop of {inst} and {} statements naming it",
                                gone - 1
                            ));
                        }
                        done.insert(i);
                    }
                }
                Stmt::Fasten {
                    a, b, n, part, on, ..
                } => {
                    let (asm_p, la) = match owner(a, &pend) {
                        Some(x) => x,
                        None => match current(&cur) {
                            Some(c) if !a.contains('/') => (c, a.clone()),
                            _ => continue,
                        },
                    };
                    let lb = b
                        .strip_prefix(&format!("{asm_p}/"))
                        .unwrap_or(b)
                        .to_string();
                    load(&asm_p, &mut pend);
                    let l = asm::fasten_line(&la, &lb, *n, part, on.as_deref()).map_err(e)?;
                    let ent = pend.get_mut(&asm_p).expect("loaded");
                    ent.0.push(l);
                    ent.1.push(i);
                    done.insert(i);
                }
                Stmt::Head { head, rest } if asm::ASM_HEADS.contains(&head.as_str()) => {
                    let first = rest.split_whitespace().next().unwrap_or("");
                    let named = owner(first.split('.').next().unwrap_or(first), &pend).map(|x| x.0);
                    let Some(a) = named.or_else(|| current(&cur)) else {
                        if head == "expect" {
                            continue;
                        }
                        return Err(e(err(
                            "QUESTION",
                            head,
                            format!("which assembly? make NAME : assembly first, or name it: {head} NAME/part…"),
                        )));
                    };
                    load(&a, &mut pend);
                    let l = asm::head_line(head, rest, &a).map_err(e)?;
                    let ent = pend.get_mut(&a).expect("loaded");
                    ent.0.push(l);
                    ent.1.push(i);
                    done.insert(i);
                }
                _ => {}
            }
        }
        // Build every assembly that changed, with the mech track's builder.
        for (a, (lines, src, new)) in pend {
            let text = format!("{}\n", lines.join("\n"));
            let first = src.iter().copied().find(|&x| x != usize::MAX).unwrap_or(0);
            // Solve, mobility, members and expectations on every patch; the range-of-motion
            // sweep is a question (`ask assembly sweep`): on a full engine it takes minutes.
            let built = crate::assembly::answer::build(
                &text,
                &crate::assembly::answer::BuildOpts {
                    sweep: false,
                    ..Default::default()
                },
            );
            let b = match built {
                Ok(b) => b,
                Err(es) => {
                    let e0 = &es[0];
                    // `line N (construct): …` names a line of the text: back to its statement.
                    let (ix, msg) = match e0.message.strip_prefix("line ") {
                        Some(r) => {
                            let n: usize = r
                                .chars()
                                .take_while(char::is_ascii_digit)
                                .collect::<String>()
                                .parse()
                                .unwrap_or(0);
                            let m = r.split_once("): ").map_or(r, |x| x.1).to_string();
                            (
                                src.get(n.wrapping_sub(1))
                                    .copied()
                                    .filter(|&x| x != usize::MAX)
                                    .unwrap_or(first),
                                m,
                            )
                        }
                        None => (first, e0.message.clone()),
                    };
                    let head = stmts[ix].stmt.head().to_string();
                    let more = if es.len() > 1 {
                        format!(" (+{} more)", es.len() - 1)
                    } else {
                        String::new()
                    };
                    return Err(Box::new((
                        err("ASSEMBLY", &head, format!("{msg}; {}{more}", e0.fix)),
                        ix,
                    )));
                }
            };
            let rep = crate::assembly::answer::report(&b);
            let fails = b
                .findings
                .iter()
                .filter(|f| f.severity == crate::types::Severity::Fail)
                .count();
            let warns = b
                .findings
                .iter()
                .filter(|f| f.severity == crate::types::Severity::Warn)
                .count();
            let summary = format!(
                "{} parts {} mates dof {}",
                b.asm.instances.len(),
                b.asm.mates.len(),
                b.mobility.dof
            );
            if new {
                let mut spec = Spec::default();
                spec.text.insert("kind".into(), "assembly".into());
                spec.text.insert("asm".into(), text.clone());
                low.ops.push(LOp::Add {
                    path: a.clone(),
                    kind: "group".into(),
                    spec: Box::new(spec),
                });
                low.made.push(a.clone());
            } else {
                low.ops.push(LOp::G {
                    op: Op::SetText {
                        path: a.clone(),
                        key: "asm".into(),
                        value: Some(text.clone()),
                    },
                });
            }
            low.changes.push(Change {
                subject: a.clone(),
                key: "assembly".into(),
                old: String::new(),
                new: summary,
            });
            if let Some(r0) = rep.first() {
                low.notes.push((95, r0.clone()));
            }
            for l in rep.iter().skip(1) {
                let s = if l.starts_with("FAIL") { 100 } else { 80 };
                low.notes.push((s, format!("+{l}")));
            }
            low.notes
                .push((99, format!("assembly {a}: {fails} FAIL {warns} WARN")));
        }
        Ok((done, low))
    }

    /// Whether a written path starts in a library container.
    fn is_lib_path(&self, path: &str) -> bool {
        let first = path.trim_matches('/').split('/').next().unwrap_or("");
        self.gs
            .g
            .child(self.gs.g.root, first)
            .is_some_and(|c| self.gs.g.node(c).library)
    }

    fn short_path(&self, full: &str) -> String {
        self.gs
            .g
            .resolve(full)
            .map_or_else(|_| full.to_string(), |i| short(&self.gs.g, i))
    }

    /// Nodes of a target.
    fn targets(&mut self, t: &Target, head: &str) -> LR<Vec<NodeId>> {
        match t {
            Target::Path { path, span } => match self.resolve(path, *span, head) {
                Ok(i) => Ok(vec![i]),
                // `chairs`: a plural naming no node means things of that stem.
                Err(e) if path.ends_with('s') && !path.contains(['/', '.']) => {
                    let sel = Sel {
                        source: path.clone(),
                        on: None,
                        above: false,
                        scope: None,
                        conds: Vec::new(),
                        span: *span,
                    };
                    match self.eval_sel(&sel, head) {
                        Ok(v) if !v.is_empty() => Ok(v),
                        _ => Err(e),
                    }
                }
                Err(e) => Err(e),
            },
            Target::Sel(s) => {
                let v = self.eval_sel(s, head)?;
                if v.is_empty() {
                    return Err(err(
                        "EMPTY",
                        head,
                        format!("nothing matches '{}'", s.print()),
                    ));
                }
                Ok(v)
            }
        }
    }

    /// Evaluates a selector: the graph's selector for its keys, lang keys (`area`, `width`,
    /// `depth`, `kind=<word>`) and the `rooms` source on top.
    pub fn eval_sel(&mut self, s: &Sel, head: &str) -> LR<Vec<NodeId>> {
        let mut gconds = Vec::new();
        let mut lconds: Vec<&Cond> = Vec::new();
        for c in &s.conds {
            match c {
                Cond::Cmp { key, val, .. }
                    if matches!(
                        key.as_str(),
                        "area" | "width" | "depth" | "height" | "elevation"
                    ) || (key == "kind"
                        && val.word().is_some_and(|w| Kind::parse(w).is_none())) =>
                {
                    lconds.push(c)
                }
                Cond::Cmp { key, op, val } => {
                    let v = match val.si() {
                        Some((x, _)) => units::num(x),
                        None => val.print(),
                    };
                    gconds.push(format!("{key}{op}{v}"));
                }
                Cond::Flag(f) => gconds.push(f.clone()),
            }
        }
        let rooms = s.source == "rooms";
        let mut source = s.source.clone();
        // `apt_1/living/chair_*`: a glob under a suffix path resolves the prefix first.
        if source.contains(['*', '?'])
            && source.contains('/')
            && !source.contains("//")
            && !source.starts_with('/')
        {
            let segs: Vec<&str> = source.split('/').collect();
            let k = segs
                .iter()
                .position(|x| x.contains(['*', '?']))
                .unwrap_or(0);
            if k > 0 {
                let prefix = segs[..k].join("/");
                match self.gs.g.resolve(&prefix) {
                    Ok(id) => {
                        let full = self.gs.g.path(id);
                        source = format!("{full}/{}", segs[k..].join("/"));
                    }
                    Err(m) => {
                        let ambiguous = m.why.contains("match");
                        let near = if ambiguous {
                            m.nearest.clone()
                        } else {
                            suggest_path(&self.gs.g, &prefix)
                        };
                        let mut e = err(
                            if ambiguous {
                                "AMBIGUOUS"
                            } else {
                                "UNKNOWN_NAME"
                            },
                            head,
                            if ambiguous {
                                format!("{} '{prefix}'", m.why)
                            } else {
                                format!("no node '{prefix}'")
                            },
                        )
                        .near(near.clone());
                        if let (Some(n0), false) = (near.first(), ambiguous) {
                            e = e.subst(format!("{prefix}/"), format!("{n0}/"));
                        }
                        return Err(e);
                    }
                }
            }
        }
        // `chairs where …`: a plural that names no node and no kind means things of that stem.
        let plain = !source.contains(['/', '*', '?', '@', '[']);
        if plain
            && !rooms
            && !matches!(source.as_str(), "all" | "things" | "nodes")
            && Kind::parse(&source).is_none()
            && !select::FLAGS.contains(&source.as_str())
            && source.ends_with('s')
            && self.gs.g.resolve(&source).is_err()
        {
            let sing = source
                .strip_suffix("ies")
                .map(|b| format!("{b}y"))
                .or_else(|| {
                    source
                        .strip_suffix("es")
                        .filter(|b| b.ends_with('s') || b.ends_with('x') || b.ends_with("ch"))
                        .map(str::to_string)
                })
                .unwrap_or_else(|| source[..source.len() - 1].to_string());
            gconds.insert(0, format!("stem={sing}"));
            source = "things".into();
        }
        // `on X` is direct support (what rests on X itself); `above X` also takes what rests
        // on those, at any depth. `things on X` is the graph's own form; other sources are
        // filtered here.
        let graph_on = s.on.is_some() && !s.above && source == "things" && !rooms;
        let mut text = if rooms { "groups".to_string() } else { source };
        if let (Some(o), true) = (&s.on, graph_on) {
            text.push_str(&format!(" on {o}"));
        }
        if let Some(sc) = &s.scope {
            text.push_str(&format!(" in {sc}"));
        }
        if !gconds.is_empty() {
            text.push_str(" where ");
            text.push_str(&gconds.join(" and "));
        }
        // Paths inside the selector resolve with suggestions in the agent's written form.
        for p in s.scope.iter().chain(s.on.iter()) {
            if self.gs.g.resolve(p).is_err() {
                let near = suggest_path(&self.gs.g, p);
                let mut e = err("UNKNOWN_NAME", head, format!("no node '{p}'")).near(near.clone());
                if let Some(n0) = near.first() {
                    e = e.subst(p.clone(), n0.clone());
                }
                return Err(e);
            }
        }
        let gsel = select::parse(&text).map_err(|m| err("SELECTOR", head, m))?;
        // Handles: re-evaluate at this revision first.
        let mut hs: Vec<(u32, Vec<NodeId>)> = Vec::new();
        if let select::Source::Handle(h) = gsel.source {
            let k = h.saturating_sub(1) as usize;
            if k >= self.gs.handles.len() {
                return Err(err(
                    "UNKNOWN_NAME",
                    head,
                    format!(
                        "no handle @q{h} (handles: @q1..@q{})",
                        self.gs.handles.len()
                    ),
                ));
            }
            if self.gs.handles[k].rev != self.gs.mem.rev {
                self.gs.reeval_handle(k);
            }
            hs.push((h, self.gs.handles[k].ids.clone()));
        }
        let lookup = move |h: u32| hs.iter().find(|x| x.0 == h).map(|x| x.1.clone());
        let mut ids = {
            let gs = &mut self.gs;
            let mut cx = select::Ctx {
                g: &gs.g,
                d: &mut gs.d,
                s: &gs.mem,
                handle: &lookup,
            };
            select::eval(&mut cx, &gsel).map_err(|m| {
                let mut e = err("UNKNOWN_NAME", head, m.clone());
                if let Some(i) = m.find("did you mean ") {
                    let rest = &m[i + 13..];
                    let first = rest.split([',', '?']).next().unwrap_or("").trim();
                    if !first.is_empty() && s.span.len > 0 {
                        let a = s.span.col as usize - 1;
                        e = e.repair(a, a + s.source.chars().count(), first.to_string());
                    }
                }
                e
            })?
        };
        if let (Some(o), false) = (&s.on, graph_on) {
            if let Ok(x) = self.gs.g.resolve(o) {
                let keep: BTreeSet<NodeId> = if s.above {
                    place::carried(&self.gs.g, &mut self.gs.d, x)
                        .into_iter()
                        .filter(|&c| c != x)
                        .collect()
                } else {
                    let g = &self.gs.g;
                    ids.iter()
                        .copied()
                        .filter(|&i| is_thing(g, i) && self.gs.d.local(g, i).supports.contains(&x))
                        .collect()
                };
                ids.retain(|i| keep.contains(i));
            }
        }
        if rooms {
            let g = &self.gs.g;
            ids.retain(|&i| is_room(g, i));
        }
        for c in lconds {
            let Cond::Cmp { key, op, val } = c else {
                continue;
            };
            let g = &self.gs.g;
            let d = &mut self.gs.d;
            match key.as_str() {
                "kind" => {
                    let w = val.word().unwrap_or("");
                    ids.retain(|&i| {
                        let n = g.node(i);
                        let k = n
                            .params
                            .text
                            .get("kind")
                            .map(String::as_str)
                            .unwrap_or(stem(&n.name));
                        let m = crate::graph::store::glob_match(w, k) || k.eq_ignore_ascii_case(w);
                        if op == "!=" {
                            !m
                        } else {
                            m
                        }
                    });
                }
                _ => {
                    let Some((want, dim)) = val.si() else {
                        return Err(err(
                            "SELECTOR",
                            head,
                            format!("{key} compares with a number, e.g. {key}>=12m2"),
                        ));
                    };
                    let need = if key == "area" {
                        Dim::AREA
                    } else {
                        Dim::LENGTH
                    };
                    if dim != need {
                        return Err(err(
                            "DIM",
                            head,
                            format!("{key} is {}, not {}", need.word(), dim.word()),
                        ));
                    }
                    let mut keep = Vec::new();
                    for &i in &ids {
                        let b = if g.node(i).kind.is_container() {
                            d.group_memo(g, i).extent.or(d.agg(g, i).bounds)
                        } else {
                            d.agg(g, i).bounds
                        };
                        let Some((lo, hi)) = b else {
                            continue;
                        };
                        let e = hi - lo;
                        // One meaning per key: `height` is the size, as in `set`; the
                        // bottom's level is `elevation`.
                        let x = match key.as_str() {
                            "area" => e.x * e.y,
                            "width" => e.x,
                            "height" => e.z,
                            "elevation" => lo.z,
                            _ => e.y,
                        };
                        let ok = match op.as_str() {
                            "=" => (x - want).abs() <= 1e-6 * want.abs().max(1.0),
                            "!=" => (x - want).abs() > 1e-6 * want.abs().max(1.0),
                            ">" => x > want,
                            "<" => x < want,
                            ">=" => x >= want - 1e-9,
                            "<=" => x <= want + 1e-9,
                            _ => false,
                        };
                        if ok {
                            keep.push(i);
                        }
                    }
                    ids = keep;
                }
            }
        }
        Ok(ids)
    }

    // ---------------------------------------------------------------------------------
    // lowering
    // ---------------------------------------------------------------------------------

    /// Lowers one statement against the current world (read-only).
    pub fn lower(&mut self, st: &Statement) -> LR<Lowered> {
        let head = st.stmt.head().to_string();
        let r = match &st.stmt {
            Stmt::Set { target, assigns } => self.lower_set(target, assigns, &head),
            Stmt::Make { .. } => self.lower_make(&st.stmt),
            Stmt::Put {
                target,
                rel,
                other,
                other_span,
                args,
            } => self.lower_put(target, rel, other, *other_span, args),
            Stmt::Drop { target } => self.lower_drop(target),
            Stmt::Pattern {
                path,
                path_span,
                mode,
                args,
            } => self.lower_pattern(path, *path_span, mode, args),
            Stmt::Fasten {
                a,
                b,
                n,
                part,
                on,
                args,
            } => self.lower_fasten(a, b, *n, part, on.as_deref(), args),
            Stmt::Rule { assigns } => self.lower_rule(assigns),
            Stmt::Head { head, rest } => {
                let rev = self.rev() + 1;
                let mut cx = HeadCx {
                    g: &self.gs.g,
                    d: &mut self.gs.d,
                    subject: None,
                    rev,
                };
                let (ops, note) = self.reg.lower(head, rest, &mut cx)?;
                Ok(Lowered {
                    ops,
                    notes: note.map(|n| vec![(35, n)]).unwrap_or_default(),
                    ..Default::default()
                })
            }
        };
        let pend: Vec<(u32, String)> = self.pending.borrow_mut().drain(..).collect();
        let r = r.map(|mut l| {
            l.notes.extend(pend);
            l
        });
        r.map_err(|mut e| {
            e.line = st.line;
            if e.construct.is_empty() {
                e.construct = head.into();
            }
            e
        })
    }

    /// Checks a scalar assignment's dimension; a missing unit is repaired with the unit
    /// that keeps the value nearest `typical`.
    fn scalar(&self, a: &Assign, want: Dim, typical: f64, head: &str) -> LR<f64> {
        let x = self.scalar_raw(a, want, typical, head)?;
        bound(&a.key, x, head)?;
        Ok(x)
    }

    fn scalar_raw(&self, a: &Assign, want: Dim, typical: f64, head: &str) -> LR<f64> {
        let at = a.span.col as usize - 1 + a.key.chars().count() + 1;
        let end = (a.span.col as usize - 1 + a.span.len as usize).max(at);
        match &a.val {
            Value::Num(x) if want == Dim::NONE => Ok(*x),
            // One documented unit for plain angles: degrees. A small fractional number looks
            // like radians: the statement is refused and asks (`yaw=1.57`); the radian reading
            // is offered only when the value is a multiple of π/4 to 3 decimals.
            Value::Num(x) if want == Dim::ANGLE => {
                if x.fract() != 0.0 && x.abs() <= std::f64::consts::TAU {
                    let q = x / std::f64::consts::FRAC_PI_4;
                    let mut e = err(
                        "UNIT",
                        head,
                        format!(
                            "plain {k} is degrees, but {v} looks like radians; write {v}rad, or whole degrees with deg",
                            k = a.key,
                            v = units::num(*x)
                        ),
                    );
                    if (q - q.round()).abs() * std::f64::consts::FRAC_PI_4 < 0.005
                        && q.round() != 0.0
                    {
                        e = e.repair(end, end, "rad");
                    }
                    return Err(e);
                }
                Ok(x.to_radians())
            }
            // `hour` is the hour of the day: a plain number is hours, 0–24.
            Value::Num(x) if a.key == "hour" => {
                if (0.0..=24.0).contains(x) {
                    Ok(x * 3600.0)
                } else {
                    Err(err(
                        "RANGE",
                        head,
                        format!("hour={} is not an hour of the day (0–24)", units::num(*x)),
                    ))
                }
            }
            Value::Num(x) => {
                let u = units::guess_unit(*x, want, Some(typical)).unwrap_or("m");
                Err(err(
                    "UNIT",
                    head,
                    format!(
                        "{} needs a {} unit ({})",
                        a.key,
                        want.word(),
                        want.examples().join(" ")
                    ),
                )
                .repair(end, end, u))
            }
            Value::Qty { n, unit } => {
                let u = units::parse(unit)
                    .ok_or_else(|| err("UNIT", head, format!("unknown unit '{unit}'")))?;
                if u.dim != want {
                    let mut e = err(
                        "DIM",
                        head,
                        format!(
                            "{} takes {}, not {} ({unit})",
                            a.key,
                            units::article(&want.word()),
                            units::article(&u.dim.word())
                        ),
                    );
                    // A unit of another dimension says nothing about the intended one: the
                    // reply gives examples and offers no fix.
                    e.msg = format!("{} ({})", e.msg, want.examples().join(" "));
                    let _ = typical;
                    return Err(e);
                }
                Ok(u.si(*n))
            }
            Value::Dist { .. } => Err(err(
                "VALUE",
                head,
                format!(
                    "{} takes one value; write {}~{} to store a distribution",
                    a.key,
                    a.key,
                    a.val.print()
                ),
            )),
            v => Err(err(
                "VALUE",
                head,
                format!(
                    "{} takes a {}, e.g. {}={}",
                    a.key,
                    want.word(),
                    a.key,
                    keys::example(&a.key)
                ),
            )
            .near(v.word().map(|w| vec![w.to_string()]).unwrap_or_default())),
        }
    }

    fn vector(&self, a: &Assign, want: Dim, head: &str) -> LR<V3> {
        let v = self.vector_raw(a, want, head)?;
        for x in [v.x, v.y, v.z] {
            bound(&a.key, x, head)?;
        }
        if a.key == "gravity" && v.length() > 1000.0 {
            return Err(err("RANGE", head, "gravity is at most 1000 m/s2"));
        }
        Ok(v)
    }

    fn vector_raw(&self, a: &Assign, want: Dim, head: &str) -> LR<V3> {
        let Some((v, d)) = a.val.si_vec() else {
            return Err(err(
                "VALUE",
                head,
                format!(
                    "{} takes (x,y,z) with units, e.g. {}={}",
                    a.key,
                    a.key,
                    keys::example(&a.key)
                ),
            ));
        };
        if v.len() != 3 {
            return Err(err(
                "VALUE",
                head,
                format!("{} takes three values (x,y,z)", a.key),
            ));
        }
        if d != want && !(d == Dim::NONE && v.iter().all(|x| *x == 0.0)) {
            if d == Dim::NONE {
                let end = a.span.col as usize - 1 + a.span.len as usize;
                return Err(err(
                    "UNIT",
                    head,
                    format!("{} needs a {} unit, e.g. (1,2,0)m", a.key, want.word()),
                )
                .repair(end, end, "m"));
            }
            return Err(err(
                "DIM",
                head,
                format!("{} takes a {}, not {}", a.key, want.word(), d.word()),
            ));
        }
        Ok(V3::new(v[0], v[1], v[2]))
    }

    /// Representative value of a distribution (stored as a distribution on the node; the
    /// geometry uses the mean / midpoint / first choice until it is sampled).
    fn dist_value(&self, a: &Assign, want: Takes, head: &str) -> LR<Value> {
        let Value::Dist { kind, args } = &a.val else {
            return Err(err("VALUE", head, "expected a distribution"));
        };
        if kind == "choice" {
            return Ok(args[0].clone());
        }
        let dim = match want {
            Takes::Scalar(d) => d,
            _ => {
                return Err(err(
                    "VALUE",
                    head,
                    format!("{} takes a word; use {}~choice(a, b)", a.key, a.key),
                ))
            }
        };
        let mut xs = Vec::new();
        for v in args {
            let (x, d) = v
                .si()
                .ok_or_else(|| err("VALUE", head, format!("{kind}(…) takes numbers")))?;
            if d != dim {
                if d == Dim::NONE && dim != Dim::NONE {
                    return Err(err(
                        "UNIT",
                        head,
                        format!(
                            "{kind}(…) values need a {} unit, e.g. {}",
                            dim.word(),
                            keys::example(&a.key)
                        ),
                    ));
                }
                return Err(err(
                    "DIM",
                    head,
                    format!("{} takes a {}, not {}", a.key, dim.word(), d.word()),
                ));
            }
            xs.push(x);
        }
        let rep = match kind.as_str() {
            "normal" => xs[0],
            "lognormal" => xs[0],
            _ => 0.5 * (xs[0] + xs[1]),
        };
        if dim == Dim::NONE {
            Ok(Value::Num(rep))
        } else {
            Ok(Value::Qty {
                n: rep,
                unit: "SI".into(),
            })
        }
    }

    fn lower_set(&mut self, target: &Target, assigns: &[Assign], head: &str) -> LR<Lowered> {
        let ids = self.targets(target, head)?;
        self.no_carry = assigns
            .iter()
            .any(|a| a.key == "carry" && a.val.word() == Some("no"));
        if !self.exact(target) {
            let g = &self.gs.g;
            let lib = ids.iter().filter(|&&i| self.is_lib(i)).count();
            let cont = ids
                .iter()
                .filter(|&&i| g.node(i).kind.is_container())
                .count();
            let mut d = self.destructive.borrow_mut();
            if ids.len() > CONFIRM_ABOVE {
                d.push(format!("set of {} things", ids.len()));
            }
            if lib > 0 {
                d.push(format!("set of {lib} library parts"));
            }
            if cont > 0 {
                d.push(format!("set of {cont} containers"));
            }
        }
        let mut low = Lowered::default();
        for a in assigns {
            let Some(k) = keys::get(&a.key).filter(|k| k.on == "set") else {
                let names = keys::names("set");
                let near = super::errors::nearest(&a.key, names.iter().copied());
                let at = a.span.col as usize - 1;
                let mut e = err("UNKNOWN_KEY", head, format!("no parameter '{}'", a.key))
                    .near(near.clone());
                if let Some(n0) = near.first() {
                    e = e.repair(at, at + a.key.chars().count(), n0.clone());
                } else if keys::get(&a.key).is_some_and(|k| k.on == "rule") {
                    e.msg = format!("'{}' is a world rule: rule {}", a.key, a.print());
                    // `set t mass=30kg gravity=1.62m/s2`: the rule becomes its own statement.
                    let src = a.print();
                    if assigns.len() > 1 {
                        e = e.move_to_end(format!(" {src}"), format!("; rule {src}"));
                    }
                }
                return Err(e);
            };
            // A distribution: store it, apply its representative value.
            let (val_assign, dist_txt) = if a.dist {
                let v = self.dist_value(a, k.takes, head)?;
                let mut a2 = a.clone();
                a2.val = v;
                a2.dist = false;
                (a2, Some(a.val.print()))
            } else {
                (a.clone(), None)
            };
            for &id in &ids {
                // Physical keys on a container apply to the things below it.
                let subjects: Vec<NodeId> = if self.gs.g.node(id).kind.is_container()
                    && matches!(
                        a.key.as_str(),
                        "material"
                            | "mass"
                            | "role"
                            | "density"
                            | "friction"
                            | "restitution"
                            | "color"
                            | "finish"
                    ) {
                    self.gs
                        .g
                        .descendants(id)
                        .into_iter()
                        .filter(|&x| is_thing(&self.gs.g, x))
                        .collect()
                } else {
                    vec![id]
                };
                for sid in subjects {
                    let (ops, ch) = self.set_one(sid, &val_assign, k, head)?;
                    low.ops.extend(ops);
                    low.changes.extend(ch);
                    if let Some(dt) = &dist_txt {
                        low.ops.push(LOp::G {
                            op: Op::SetText {
                                path: self.gs.g.path(sid),
                                key: format!("dist.{}", a.key),
                                value: Some(dt.clone()),
                            },
                        });
                    }
                }
            }
        }
        Ok(low)
    }

    /// Ops and diff entries of one `key=value` on one node.
    fn set_one(
        &mut self,
        id: NodeId,
        a: &Assign,
        k: &keys::Key,
        head: &str,
    ) -> LR<(Vec<LOp>, Vec<Change>)> {
        let g = &self.gs.g;
        let path = g.path(id);
        let subj = short(g, id);
        let n = g.node(id);
        let thing = is_thing(g, id);
        let ch = |key: &str, old: String, new: String| Change {
            subject: subj.clone(),
            key: key.to_string(),
            old,
            new,
        };
        let need_thing = |what: &str| -> LR<()> {
            if thing {
                Ok(())
            } else {
                Err(err(
                    "VALUE",
                    head,
                    format!(
                        "{subj} is a {}; {what} applies to things (set its things: set {subj}/* …)",
                        n.kind.word()
                    ),
                ))
            }
        };
        let rep_si = |v: &Value| -> Option<f64> {
            match v {
                Value::Qty { n, unit } if unit == "SI" => Some(*n),
                _ => None,
            }
        };
        let geom_dims = || -> Option<V3> { g.geom(id).map(|ge| ge.dims() * n.params.scale) };
        let mut out = Vec::new();
        let mut chs = Vec::new();
        if a.rel && !matches!(a.key.as_str(), "pos" | "x" | "y" | "z" | "yaw") {
            return Err(err(
                "VALUE",
                head,
                format!(
                    "'+=' works with pos x y z yaw; write {}={}",
                    a.key,
                    a.val.print()
                ),
            ));
        }
        match a.key.as_str() {
            "carry" => {
                if !matches!(a.val.word(), Some("yes" | "no")) {
                    return Err(err("VALUE", head, "carry takes yes or no"));
                }
            }
            // A replacement in place: the use now instantiates another part (a library part
            // by path or name, or an archetype), with the same name, bottom centre, yaw and
            // role; material and mass are the new part's.
            "part" => {
                need_thing("part")?;
                let w = a
                    .val
                    .word()
                    .ok_or_else(|| err("VALUE", head, "part takes a part, e.g. part=chair"))?
                    .to_string();
                let old_part = n.params.part;
                let role = n.params.role;
                let yaw_rot = n.params.pose.rotation;
                let mut tmp = Lowered::default();
                let lib_hit = self
                    .gs
                    .g
                    .resolve(&w)
                    .ok()
                    .filter(|&q| self.is_lib(q) && self.gs.g.node(q).params.geom.is_some());
                let (pp, material, mass) = if let Some(q) = lib_hit {
                    let m = self.gs.g.node(q).params.material.clone();
                    let mass = arch::get(stem(&self.gs.g.node(q).name)).and_then(|a| {
                        let ge = self.gs.g.node(q).params.geom.as_ref()?;
                        let d = ge.dims();
                        let v0 = a.size[0] * a.size[1] * a.size[2];
                        arch::typical_mass(a.name).map(|m0| {
                            if v0 > 0.0 {
                                m0 * d.x * d.y * d.z / v0
                            } else {
                                m0
                            }
                        })
                    });
                    (self.gs.g.path(q), m, mass)
                } else if let Some(ar) = arch::get(&w).filter(|ar| ar.size.iter().all(|x| *x > 0.0))
                {
                    let size = V3::new(ar.size[0], ar.size[1], ar.size[2]);
                    let pp = self.lib_part(&mut tmp, ar.name, size, ar.material);
                    (
                        pp,
                        Some(ar.material.to_string()),
                        arch::typical_mass(ar.name),
                    )
                } else {
                    let near = super::errors::nearest(&w, arch::words().iter().copied());
                    return Err(err(
                        "UNKNOWN_NAME",
                        head,
                        format!("no part '{w}' (a library part or an archetype with a size)"),
                    )
                    .near(near));
                };
                if old_part.is_some_and(|op| self.gs.g.path(op) == pp) {
                    return Err(err("NOTHING", head, format!("{subj} is already a {w}")));
                }
                let (lo, hi) = place::bounds(&self.gs.g, &mut self.gs.d, id)
                    .ok_or_else(|| err("VALUE", head, format!("{subj} has no geometry")))?;
                let base = self.gs.d.rules.from_up(V3::new(
                    (lo.x + hi.x) * 0.5,
                    (lo.y + hi.y) * 0.5,
                    lo.z,
                ));
                let mut pose = crate::math::Pose::from_translation(base);
                pose.rotation = yaw_rot;
                if let Some(ge) = self
                    .gs
                    .g
                    .resolve(&pp)
                    .ok()
                    .and_then(|q| self.gs.g.node(q).params.geom.clone())
                {
                    let off = V3::new(
                        (ge.lo.x + ge.hi.x) * 0.5,
                        (ge.lo.y + ge.hi.y) * 0.5,
                        ge.lo.z,
                    );
                    pose.translation = base - pose.rotation * off;
                }
                let old_txt = old_part.map_or_else(|| "-".to_string(), |q| self.gs.g.path(q));
                chs.push(ch("part", old_txt, pp.clone()));
                out.extend(tmp.ops);
                out.push(LOp::G {
                    op: Op::Remove { path: path.clone() },
                });
                out.push(LOp::Add {
                    path,
                    kind: "use".into(),
                    spec: Box::new(Spec {
                        pose: pose_arr(&pose),
                        part: Some(pp),
                        material,
                        mass: mass.map(|m| (m * 100.0).round().max(1.0) / 100.0),
                        role: role.map(|r| format!("{r:?}").to_ascii_lowercase()),
                        ..Spec::default()
                    }),
                });
            }
            "material" => {
                let w = a.val.word().ok_or_else(|| {
                    err("VALUE", head, "material takes a word, e.g. material=oak")
                })?;
                if w != "auto" && !self.known_material(w) {
                    let mut vocab: Vec<String> =
                        MATERIAL_WORDS.iter().map(|s| s.to_string()).collect();
                    vocab.extend(self.world_materials());
                    let near = super::errors::nearest(w, vocab.iter().map(String::as_str));
                    let at = a.span.col as usize - 1 + a.key.len() + 1;
                    let mut e =
                        err("UNKNOWN_MATERIAL", head, format!("no material '{w}'")).near(near);
                    if let Some(fix) = confident_word(w, &vocab) {
                        e = e.repair(at, at + w.chars().count(), fix);
                    }
                    return Err(e);
                }
                let new = (w != "auto").then(|| w.to_string());
                chs.push(ch(
                    "material",
                    n.params.material.clone().unwrap_or_else(|| "-".into()),
                    w.to_string(),
                ));
                out.push(LOp::G {
                    op: Op::SetMaterial {
                        path,
                        material: new,
                    },
                });
            }
            "mass" => {
                need_thing("mass")?;
                let old = self.gs.d.local(&self.gs.g, id).mass;
                let new = if a.val.word() == Some("auto") {
                    None
                } else {
                    Some(match rep_si(&a.val) {
                        Some(x) => x,
                        None => self.scalar(a, Dim::MASS, old.max(1e-3), head)?,
                    })
                };
                chs.push(ch(
                    "mass",
                    units::print_si(old, Dim::MASS),
                    new.map_or("auto".into(), |x| units::print_si(x, Dim::MASS)),
                ));
                out.push(LOp::G {
                    op: Op::SetMass { path, mass: new },
                });
            }
            "role" => {
                let w = a.val.word().unwrap_or("");
                if !keys::ROLES.contains(&w) {
                    let near = super::errors::nearest(w, keys::ROLES.iter().copied());
                    let at = a.span.col as usize - 1 + a.key.len() + 1;
                    let mut e = err("VALUE", head, "role is static, dynamic or kinematic")
                        .near(near.clone());
                    if let Some(n0) = near.first() {
                        e = e.repair(at, at + w.chars().count(), n0.clone());
                    }
                    return Err(e);
                }
                chs.push(ch(
                    "role",
                    n.params
                        .role
                        .map_or("-".into(), |r| crate::surface::session::kind_text(r).into()),
                    w.into(),
                ));
                out.push(LOp::G {
                    op: Op::SetRole {
                        path,
                        role: Some(w.to_string()),
                    },
                });
            }
            "scale" => {
                let x = match &a.val {
                    Value::Num(x) if *x > 0.0 && *x <= MAX_SCALE => *x,
                    _ => {
                        return Err(err(
                            "VALUE",
                            head,
                            "scale is a number in (0, 1000], e.g. scale=1.2",
                        ))
                    }
                };
                chs.push(ch("scale", units::num(n.params.scale), units::num(x)));
                out.push(LOp::G {
                    op: Op::SetScale { path, scale: x },
                });
            }
            "width" | "depth" | "height" | "size" => {
                need_thing(&a.key)?;
                let ge = self
                    .gs
                    .g
                    .geom(id)
                    .cloned()
                    .ok_or_else(|| err("VALUE", head, format!("{subj} has no geometry")))?;
                let s = n.params.scale;
                let cur = ge.dims() * s;
                let new = match a.key.as_str() {
                    "size" => self.vector(a, Dim::LENGTH, head)?,
                    key => {
                        let ix = match key {
                            "width" => 0,
                            "depth" => 1,
                            _ => 2,
                        };
                        let x = match rep_si(&a.val) {
                            Some(x) => x,
                            None => self.scalar(a, Dim::LENGTH, cur[ix].max(1e-3), head)?,
                        };
                        if x <= 0.0 {
                            return Err(err("VALUE", head, format!("{key} must be positive")));
                        }
                        let mut v = cur;
                        v[ix] = x;
                        v
                    }
                };
                let (lo, hi) = (ge.lo, ge.hi);
                let cx = (lo.x + hi.x) * 0.5;
                let cy = (lo.y + hi.y) * 0.5;
                let nl = V3::new(cx - new.x / s / 2.0, cy - new.y / s / 2.0, lo.z);
                let nh = V3::new(cx + new.x / s / 2.0, cy + new.y / s / 2.0, lo.z + new.z / s);
                let key = a.key.as_str();
                let (o, nw) = match key {
                    "width" => (
                        units::print_si(cur.x, Dim::LENGTH),
                        units::print_si(new.x, Dim::LENGTH),
                    ),
                    "depth" => (
                        units::print_si(cur.y, Dim::LENGTH),
                        units::print_si(new.y, Dim::LENGTH),
                    ),
                    "height" => (
                        units::print_si(cur.z, Dim::LENGTH),
                        units::print_si(new.z, Dim::LENGTH),
                    ),
                    _ => (dims_text(cur), dims_text(new)),
                };
                chs.push(ch(key, o, nw));
                out.push(LOp::SetBox {
                    path,
                    lo: [nl.x, nl.y, nl.z],
                    hi: [nh.x, nh.y, nh.z],
                });
                // What rests on its top moves with the top (a lamp on a desk made taller).
                let dz = new.z - cur.z;
                if dz.abs() > 1e-9 && !self.no_carry {
                    let on_top: Vec<NodeId> = place::carried(&self.gs.g, &mut self.gs.d, id)
                        .into_iter()
                        .filter(|&c| c != id)
                        .collect();
                    if !on_top.is_empty() {
                        let up = self.gs.d.rules.from_up(V3::new(0.0, 0.0, dz));
                        for o in place::move_ops(&self.gs.g, &mut self.gs.d, &on_top, up) {
                            out.push(LOp::G { op: o });
                        }
                    }
                }
                let _ = geom_dims;
            }
            "pos" | "x" | "y" | "z" => {
                let mut pose = n.params.pose;
                let old = pose.translation;
                let newp = if a.key == "pos" {
                    self.vector(a, Dim::LENGTH, head)?
                } else {
                    let ix = match a.key.as_str() {
                        "x" => 0,
                        "y" => 1,
                        _ => 2,
                    };
                    let typ = if old[ix].abs() > 1e-6 {
                        old[ix].abs()
                    } else {
                        k.typical
                    };
                    let x = match rep_si(&a.val) {
                        Some(x) => x,
                        None => self.scalar(a, Dim::LENGTH, typ, head)?,
                    };
                    let mut v = if a.rel { V3::ZERO } else { old };
                    v[ix] = x;
                    v
                };
                // `pos+=(dx,dy,dz)m`, `x+=…`: relative to where it is.
                let delta = a.rel.then_some(newp);
                let newp = match delta {
                    Some(dv) => old + dv,
                    None => newp,
                };
                if thing && self.no_carry {
                    // `carry=no`: the thing alone (the old `set pos`).
                    chs.push(ch(&a.key, vec_text(old), vec_text(newp)));
                    pose.translation = newp;
                    out.push(LOp::G {
                        op: Op::SetPose {
                            path,
                            pose: pose_arr(&pose),
                        },
                    });
                } else if thing {
                    // What rests on it moves along (a table keeps its cups).
                    chs.push(ch(&a.key, vec_text(old), vec_text(newp)));
                    let _ = (&mut pose, &path);
                    for o in place::move_ops(&self.gs.g, &mut self.gs.d, &[id], newp - old) {
                        out.push(LOp::G { op: o });
                    }
                } else {
                    // A container moves its things by the change of its base centre.
                    let (lo, hi) =
                        place::bounds(&self.gs.g, &mut self.gs.d, id).ok_or_else(|| {
                            err("VALUE", head, format!("{subj} has no things to move"))
                        })?;
                    let base = self.gs.d.rules.from_up(V3::new(
                        (lo.x + hi.x) * 0.5,
                        (lo.y + hi.y) * 0.5,
                        lo.z,
                    ));
                    let target = if let Some(dv) = delta {
                        base + dv
                    } else if a.key == "pos" {
                        newp
                    } else {
                        let ix = match a.key.as_str() {
                            "x" => 0,
                            "y" => 1,
                            _ => 2,
                        };
                        let mut v = base;
                        v[ix] = newp[ix];
                        v
                    };
                    chs.push(ch(&a.key, vec_text(base), vec_text(target)));
                    for o in place::move_ops(&self.gs.g, &mut self.gs.d, &[id], target - base) {
                        out.push(LOp::G { op: o });
                    }
                }
            }
            "yaw" => {
                need_thing("yaw")?;
                let ang = match rep_si(&a.val) {
                    Some(x) => x,
                    None => self.scalar(a, Dim::ANGLE, k.typical, head)?,
                };
                let mut pose = n.params.pose;
                let (axis, old) = pose.rotation.to_axis_angle();
                let old_yaw = if axis.z < 0.0 { -old } else { old };
                let ang = if a.rel { old_yaw + ang } else { ang };
                // Rotate about the base centre.
                let ge = self.gs.g.geom(id).cloned();
                let c = ge.map_or(V3::ZERO, |ge| {
                    V3::new(
                        (ge.lo.x + ge.hi.x) * 0.5,
                        (ge.lo.y + ge.hi.y) * 0.5,
                        ge.lo.z,
                    ) * n.params.scale
                });
                let wc = pose.transform_point(c);
                pose.rotation = Quat::from_rotation_z(ang);
                pose.translation = wc - pose.rotation * c;
                chs.push(ch(
                    "yaw",
                    format!(
                        "{}deg",
                        units::num((old_yaw.to_degrees() * 10.0).round() / 10.0)
                    ),
                    units::print_si(ang, Dim::ANGLE),
                ));
                out.push(LOp::G {
                    op: Op::SetPose {
                        path,
                        pose: pose_arr(&pose),
                    },
                });
            }
            "name" => {
                let w = a
                    .val
                    .word()
                    .ok_or_else(|| err("VALUE", head, "name takes a word"))?;
                if w.contains('/') || w.contains('*') {
                    return Err(err(
                        "VALUE",
                        head,
                        "a name is one word without '/' or '*'; to move a thing, put it in a container",
                    ));
                }
                chs.push(ch("name", n.name.clone(), w.to_string()));
                out.push(LOp::G {
                    op: Op::Rename {
                        path,
                        name: w.to_string(),
                    },
                });
            }
            key => {
                // Text parameters: checked against their dimension when they have one.
                let value = match k.takes {
                    Takes::Scalar(dim) => {
                        let x = match rep_si(&a.val) {
                            Some(x) => x,
                            None => self.scalar(a, dim, k.typical, head)?,
                        };
                        if dim == Dim::NONE {
                            units::num(x)
                        } else if dim == Dim::TIME && key == "hour" {
                            format!("{}h", units::num(x / 3600.0))
                        } else {
                            match &a.val {
                                Value::Qty { unit, .. } if unit != "SI" => vtext(&a.val),
                                _ => units::print_si(x, dim),
                            }
                        }
                    }
                    _ => a
                        .val
                        .word()
                        .map(str::to_string)
                        .unwrap_or_else(|| vtext(&a.val)),
                };
                chs.push(ch(
                    key,
                    n.params
                        .text
                        .get(key)
                        .cloned()
                        .unwrap_or_else(|| "-".into()),
                    value.clone(),
                ));
                out.push(LOp::G {
                    op: Op::SetText {
                        path,
                        key: key.to_string(),
                        value: Some(value),
                    },
                });
            }
        }
        Ok((out, chs))
    }

    fn lower_rule(&mut self, assigns: &[Assign]) -> LR<Lowered> {
        let mut low = Lowered::default();
        if self.gs.g.child(self.gs.g.root, "rules").is_none() {
            low.ops.push(LOp::Add {
                path: "rules".into(),
                kind: "rule".into(),
                spec: Box::default(),
            });
        }
        for a in assigns {
            let Some(k) = keys::get(&a.key).filter(|k| k.on == "rule") else {
                let names = keys::names("rule");
                let near = super::errors::nearest(&a.key, names.iter().copied());
                let at = a.span.col as usize - 1;
                let mut e =
                    err("UNKNOWN_KEY", "rule", format!("no rule '{}'", a.key)).near(near.clone());
                if let Some(n0) = near.first() {
                    e = e.repair(at, at + a.key.chars().count(), n0.clone());
                }
                return Err(e);
            };
            let old = self
                .gs
                .g
                .child(self.gs.g.root, "rules")
                .and_then(|r| self.gs.g.node(r).params.text.get(&a.key).cloned())
                .unwrap_or_else(|| "-".into());
            let value = match k.takes {
                Takes::Count => match a.val {
                    Value::Num(x) if x >= 0.0 && x.fract() == 0.0 => units::num(x),
                    _ => {
                        return Err(err(
                            "VALUE",
                            "rule",
                            format!("{} is a whole number, e.g. {}", a.key, k.example),
                        ))
                    }
                },
                Takes::Scalar(dim) => {
                    if let (Value::Vec { .. }, true) = (&a.val, dim == Dim::ACCEL) {
                        let v = self.vector(a, Dim::ACCEL, "rule")?;
                        format!(
                            "({},{},{})",
                            units::num(v.x),
                            units::num(v.y),
                            units::num(v.z)
                        )
                    } else {
                        units::num(self.scalar(a, dim, k.typical, "rule")?)
                    }
                }
                _ => vtext(&a.val),
            };
            low.changes.push(Change {
                subject: "rule".into(),
                key: a.key.clone(),
                old,
                new: vtext(&a.val),
            });
            low.ops.push(LOp::Rule {
                key: a.key.clone(),
                value,
            });
        }
        Ok(low)
    }

    fn lower_drop(&mut self, target: &Target) -> LR<Lowered> {
        let t = self.targets(target, "drop")?;
        if !self.exact(target) {
            self.destructive
                .borrow_mut()
                .push(format!("drop of {} selected things", t.len()));
        }
        let mut keep: Vec<NodeId> = Vec::new();
        for &x in &t {
            if x == self.gs.g.root {
                return Err(err("VALUE", "drop", "the world itself cannot be dropped"));
            }
            if !t.iter().any(|&y| y != x && self.gs.g.contains(y, x)) {
                keep.push(x);
            }
        }
        let mut low = Lowered::default();
        for x in keep {
            let below = self.gs.g.descendants(x).len();
            low.dropped.push((short(&self.gs.g, x), below));
            low.ops.push(LOp::G {
                op: Op::Remove {
                    path: self.gs.g.path(x),
                },
            });
        }
        Ok(low)
    }

    fn lower_put(
        &mut self,
        target: &Target,
        rel: &str,
        other: &str,
        other_span: super::lex::Span,
        args: &[Assign],
    ) -> LR<Lowered> {
        let xs = self.targets(target, "put")?;
        let y = self.resolve(other, other_span, "put")?;
        self.reads.borrow_mut().push(y);
        let mut gap = 0.0;
        for a in args {
            match a.key.as_str() {
                "gap" => gap = self.scalar(a, Dim::LENGTH, 0.05, "put")?,
                k => {
                    return Err(
                        err("UNKNOWN_KEY", "put", format!("put takes gap=, not '{k}'"))
                            .near(vec!["gap".into()]),
                    )
                }
            }
        }
        let mut low = Lowered::default();
        let g = &self.gs.g;
        let ylabel = short(g, y);
        for &x in &xs {
            if x == y || self.gs.g.contains(x, y) {
                return Err(err(
                    "VALUE",
                    "put",
                    format!("{} cannot be put {rel} itself", short(&self.gs.g, x)),
                ));
            }
            let (xlo, xhi) = place::bounds(&self.gs.g, &mut self.gs.d, x).ok_or_else(|| {
                err(
                    "VALUE",
                    "put",
                    format!("{} has no geometry", short(&self.gs.g, x)),
                )
            })?;
            let delta = match rel {
                "on" => {
                    if self.gs.g.node(y).kind.is_container() {
                        return Err(err(
                            "VALUE",
                            "put",
                            format!("{ylabel} is a container; put … in {ylabel}"),
                        )
                        .repair(0, 0, ""));
                    }
                    let (ylo, yhi) = place::bounds(&self.gs.g, &mut self.gs.d, y)
                        .ok_or_else(|| err("VALUE", "put", format!("{ylabel} has no geometry")))?;
                    let mut dlt = place::on_delta(&self.gs.d, xlo, xhi, ylo, yhi);
                    // Touching nothing else: if that spot is taken, the nearest free spot on
                    // the top; none → refused.
                    let mine = place::carried(&self.gs.g, &mut self.gs.d, x);
                    let du = self.gs.d.rules.to_up(dlt);
                    let e = V3::splat(1e-3);
                    let taken = self
                        .gs
                        .d
                        .in_box(xlo + du + e, xhi + du - e)
                        .into_iter()
                        .any(|k| k != y && !mine.contains(&k));
                    if taken && xs.len() == 1 {
                        let half = (xhi - xlo) * 0.5;
                        let p =
                            place::spot_on_top_ignoring(&self.gs.g, &mut self.gs.d, y, half, &mine)
                                .ok_or_else(|| {
                                    err(
                                        "NO_ROOM",
                                        "put",
                                        format!(
                                            "no free spot for {} on {ylabel}",
                                            short(&self.gs.g, x)
                                        ),
                                    )
                                })?;
                        let c = (xlo + xhi) * 0.5;
                        dlt = self
                            .gs
                            .d
                            .rules
                            .from_up(V3::new(p.x - c.x, p.y - c.y, p.z - xlo.z));
                    }
                    if xs.len() > 1 {
                        // Several things on one support: each to a free spot on its top.
                        let half = (xhi - xlo) * 0.5;
                        if let Some(p) = place::spot_on_top(&self.gs.g, &mut self.gs.d, y, half) {
                            let c = (xlo + xhi) * 0.5;
                            dlt =
                                self.gs
                                    .d
                                    .rules
                                    .from_up(V3::new(p.x - c.x, p.y - c.y, p.z - xlo.z));
                        }
                    }
                    dlt
                }
                "in" => {
                    if !self.gs.g.node(y).kind.is_container() {
                        return Err(err(
                            "VALUE",
                            "put",
                            format!("{ylabel} is a thing; put … on {ylabel}"),
                        )
                        .subst(format!(" in {other}"), format!(" on {other}")));
                    }
                    let name = self.gs.g.node(x).name.clone();
                    place::free_spot(&self.gs.g, &mut self.gs.d, Some(x), &name, y, xlo, xhi)
                        .map_err(|m| err("NO_ROOM", "put", m))?
                }
                "against" | "beside" | "near" => {
                    let (ylo, yhi) = place::bounds(&self.gs.g, &mut self.gs.d, y)
                        .ok_or_else(|| err("VALUE", "put", format!("{ylabel} has no geometry")))?;
                    let gp = if rel == "near" && args.is_empty() {
                        0.2
                    } else {
                        gap
                    };
                    let xc = (xlo + xhi) * 0.5;
                    let yc = (ylo + yhi) * 0.5;
                    let hx = (xhi.x - xlo.x) * 0.5;
                    let hy = (xhi.y - xlo.y) * 0.5;
                    // The side of y facing x (against), or the side with the most room.
                    let dx = xc.x - yc.x;
                    let dy = xc.y - yc.y;
                    let sx = (yhi.x - ylo.x) * 0.5;
                    let sy = (yhi.y - ylo.y) * 0.5;
                    let along_x = (dx.abs() - sx) >= (dy.abs() - sy);
                    let (nx, ny) = if along_x {
                        let s = if dx >= 0.0 { 1.0 } else { -1.0 };
                        (
                            yc.x + s * (sx + hx + gp),
                            if rel == "against" { xc.y } else { yc.y },
                        )
                    } else {
                        let s = if dy >= 0.0 { 1.0 } else { -1.0 };
                        (
                            if rel == "against" { xc.x } else { yc.x },
                            yc.y + s * (sy + hy + gp),
                        )
                    };
                    let nz = if rel == "against" { xlo.z } else { ylo.z };
                    self.gs
                        .d
                        .rules
                        .from_up(V3::new(nx - xc.x, ny - xc.y, nz - xlo.z))
                }
                "under" => {
                    let (ylo, yhi) = place::bounds(&self.gs.g, &mut self.gs.d, y)
                        .ok_or_else(|| err("VALUE", "put", format!("{ylabel} has no geometry")))?;
                    let xc = (xlo + xhi) * 0.5;
                    let yc = (ylo + yhi) * 0.5;
                    self.gs
                        .d
                        .rules
                        .from_up(V3::new(yc.x - xc.x, yc.y - xc.y, ylo.z - xlo.z))
                }
                "centred" => {
                    let b = if self.gs.g.node(y).kind.is_container() {
                        self.gs.d.group_memo(&self.gs.g, y).extent.or(self
                            .gs
                            .d
                            .agg(&self.gs.g, y)
                            .bounds)
                    } else {
                        self.gs.d.agg(&self.gs.g, y).bounds
                    };
                    let (ylo, yhi) =
                        b.ok_or_else(|| err("VALUE", "put", format!("{ylabel} has no extent")))?;
                    let xc = (xlo + xhi) * 0.5;
                    let yc = (ylo + yhi) * 0.5;
                    self.gs
                        .d
                        .rules
                        .from_up(V3::new(yc.x - xc.x, yc.y - xc.y, 0.0))
                }
                "facing" => {
                    // Turn x about its base centre so its front (-y) looks at y.
                    if !is_thing(&self.gs.g, x) {
                        return Err(err("VALUE", "put", "facing turns one thing"));
                    }
                    let (ylo, yhi) = place::bounds(&self.gs.g, &mut self.gs.d, y)
                        .ok_or_else(|| err("VALUE", "put", format!("{ylabel} has no geometry")))?;
                    let xc = (xlo + xhi) * 0.5;
                    let yc = (ylo + yhi) * 0.5;
                    let ang = (yc.y - xc.y).atan2(yc.x - xc.x) + std::f64::consts::FRAC_PI_2;
                    let n = self.gs.g.node(x);
                    let mut pose = n.params.pose;
                    let ge = self.gs.g.geom(x).cloned();
                    let c = ge.map_or(V3::ZERO, |ge| {
                        V3::new(
                            (ge.lo.x + ge.hi.x) * 0.5,
                            (ge.lo.y + ge.hi.y) * 0.5,
                            ge.lo.z,
                        ) * n.params.scale
                    });
                    let wc = pose.transform_point(c);
                    pose.rotation = Quat::from_rotation_z(ang);
                    pose.translation = wc - pose.rotation * c;
                    low.changes.push(Change {
                        subject: short(&self.gs.g, x),
                        key: "facing".into(),
                        old: String::new(),
                        new: ylabel.clone(),
                    });
                    low.ops.push(LOp::G {
                        op: Op::SetPose {
                            path: self.gs.g.path(x),
                            pose: pose_arr(&pose),
                        },
                    });
                    continue;
                }
                r => return Err(err("PARSE", "put", format!("no relation '{r}'"))),
            };
            low.changes.push(Change {
                subject: short(&self.gs.g, x),
                key: rel.to_string(),
                old: String::new(),
                new: ylabel.clone(),
            });
            for o in place::move_ops(&self.gs.g, &mut self.gs.d, &[x], delta) {
                low.ops.push(LOp::G { op: o });
            }
        }
        Ok(low)
    }

    /// The library group (created on first need).
    fn lib(&self, low: &mut Lowered) -> String {
        if self.gs.g.child(self.gs.g.root, "lib").is_none()
            && !low
                .ops
                .iter()
                .any(|o| matches!(o, LOp::Add { path, .. } if path == "lib"))
        {
            low.ops.push(LOp::Add {
                path: "lib".into(),
                kind: "group".into(),
                spec: Box::new(Spec {
                    library: true,
                    ..Spec::default()
                }),
            });
        }
        "lib".into()
    }

    /// A library part for an archetype at a size (created once, then used).
    fn lib_part(&self, low: &mut Lowered, base: &str, size: V3, material: &str) -> String {
        // An existing library part of that name and size is reused.
        let lib = self.lib(low);
        let name = {
            let plain = join(&lib, base);
            let fits = |p: &str| -> Option<bool> {
                let id = self.gs.g.resolve(p).ok()?;
                let ge = self.gs.g.node(id).params.geom.as_ref()?;
                Some((ge.dims() - size).abs().max_element() < 1e-9)
            };
            match fits(&plain) {
                Some(true) => return plain,
                None if !low.ops.iter().any(|o| o.path() == plain) => plain,
                _ => {
                    let v = format!(
                        "{base}_{}x{}x{}",
                        (size.x * 1000.0).round(),
                        (size.y * 1000.0).round(),
                        (size.z * 1000.0).round()
                    );
                    let p = join(&lib, &v);
                    if self.gs.g.resolve(&p).is_ok() || low.ops.iter().any(|o| o.path() == p) {
                        return p;
                    }
                    p
                }
            }
        };
        if low.ops.iter().any(|o| o.path() == name) {
            return name;
        }
        low.ops.push(LOp::Add {
            path: name.clone(),
            kind: "part".into(),
            spec: Box::new(Spec {
                lohi: Some([
                    -size.x / 2.0,
                    -size.y / 2.0,
                    0.0,
                    size.x / 2.0,
                    size.y / 2.0,
                    size.z,
                ]),
                material: Some(material.to_string()),
                library: true,
                ..Spec::default()
            }),
        });
        name
    }

    fn lower_make(&mut self, stmt: &Stmt) -> LR<Lowered> {
        let Stmt::Make {
            path,
            path_span,
            arch: a0,
            size,
            words,
            args,
            each,
            children,
        } = stmt
        else {
            return Err(err("PARSE", "make", "not a make"));
        };
        if let Some(sel) = each {
            let Some(rest) = path.strip_prefix("each/") else {
                let at = path_span.col as usize - 1;
                let (_, name) = split_path(path);
                return Err(
                    err("VALUE", "make", "a 'for each' path starts with each/").repair(
                        at,
                        at + path.chars().count(),
                        format!("each/{name}"),
                    ),
                );
            };
            let ids = self.eval_sel(sel, "make")?;
            if ids.is_empty() {
                return Err(err(
                    "EMPTY",
                    "make",
                    format!("nothing matches '{}'", sel.print()),
                ));
            }
            let mut low = Lowered::default();
            let mut defaults_said = false;
            for id in ids {
                let p = join(&self.gs.g.path(id), rest);
                let mut one =
                    self.make_one(&p, *path_span, a0, size, words, args, children, false)?;
                if defaults_said {
                    one.notes.retain(|n| !n.1.starts_with("defaults"));
                } else {
                    defaults_said = true;
                }
                // Later makes in the same statement see the earlier ones' library parts.
                let ops = std::mem::take(&mut one.ops);
                low.extend(one);
                for op in ops {
                    if !low
                        .ops
                        .iter()
                        .any(|o| o == &op && matches!(o, LOp::Add { spec, .. } if spec.library))
                    {
                        low.ops.push(op);
                    }
                }
            }
            let n = low.made.len();
            if n > 1 {
                low.notes
                    .push((31, format!("made {n} × {rest} (one per match)")));
            }
            return Ok(low);
        }
        self.make_one(path, *path_span, a0, size, words, args, children, true)
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "the fields of one make statement"
    )]
    fn make_one(
        &mut self,
        path: &str,
        path_span: super::lex::Span,
        a0: &str,
        size: &[Value],
        words: &[String],
        args: &[Assign],
        children: &[String],
        say_defaults: bool,
    ) -> LR<Lowered> {
        let head = "make";
        let full_written = self.replaced.get(path).cloned();
        let path = full_written.as_deref().unwrap_or(path);
        let (dir, name) = split_path(path);
        if name.is_empty() {
            return Err(err(
                "VALUE",
                head,
                "the new thing needs a name, e.g. make kitchen/table : table",
            ));
        }
        let parent = if dir.is_empty() {
            self.gs.g.root
        } else {
            let sp = super::lex::Span {
                line: path_span.line,
                col: path_span.col,
                len: dir.chars().count() as u32,
            };
            self.resolve(dir, sp, head)?
        };
        if parent == self.gs.g.root && name == self.gs.g.title {
            // Paths starting with the world's title name the world itself.
            return Err(err(
                "EXISTS",
                head,
                format!("'{name}' is the world's own name; choose another, e.g. {name}_1"),
            ));
        }
        if self.gs.g.child(parent, name).is_some() {
            let free = self.gs.g.free_name(parent, name);
            let at = path_span.col as usize - 1;
            return Err(err(
                "EXISTS",
                head,
                format!("{} already exists", join(dir, name)),
            )
            .repair(at, at + path.chars().count(), join(dir, &free)));
        }
        // Words: material, role, flags.
        let mut material: Option<String> = None;
        let mut role: Option<&str> = None;
        let mut varied = false;
        let mut like: Option<String> = None;
        let mut rest_words = words.iter();
        if a0 == "like" {
            like = rest_words.next().cloned();
            if like.is_none() {
                return Err(err(
                    "VALUE",
                    head,
                    format!("like what? e.g. make {path} : like chair_1"),
                ));
            }
        }
        for w in rest_words {
            match w.as_str() {
                "static" | "dynamic" | "kinematic" => {
                    role = Some(match w.as_str() {
                        "static" => "static",
                        "dynamic" => "dynamic",
                        _ => "kinematic",
                    })
                }
                "varied" => varied = true,
                m if crate::world::materials::find_with_hints(m).is_some() => {
                    material = Some(m.to_string())
                }
                other => {
                    let mut c: Vec<&str> = crate::world::materials::names();
                    c.extend(["static", "dynamic", "varied"]);
                    let near = super::errors::nearest(other, c.iter().copied());
                    return Err(err(
                        "VALUE",
                        head,
                        format!("'{other}' is not a material or flag"),
                    )
                    .near(near));
                }
            }
        }
        // Arguments.
        let mut at: Option<V3> = None;
        let mut count: Option<u32> = None;
        let mut seed: u64 = 0;
        let mut mass: Option<f64> = None;
        let mut yaw: Option<f64> = None;
        for a in args {
            match a.key.as_str() {
                "at" => at = Some(self.vector(a, Dim::LENGTH, head)?),
                "count" => match a.val {
                    Value::Num(x) if x >= 1.0 && x.fract() == 0.0 && x <= MAX_EXPAND as f64 => {
                        count = Some(x as u32)
                    }
                    _ => {
                        return Err(err(
                            "RANGE",
                            head,
                            format!("count is a whole number in 1..={MAX_EXPAND}, e.g. count=40"),
                        ))
                    }
                },
                "seed" => match a.val {
                    Value::Num(x) if x >= 0.0 && x.fract() == 0.0 => seed = x as u64,
                    _ => return Err(err("VALUE", head, "seed is a whole number, e.g. seed=7")),
                },
                "material" => {
                    let w = a.val.word().unwrap_or("");
                    if crate::world::materials::find_with_hints(w).is_none() {
                        let names = crate::world::materials::names();
                        return Err(err("VALUE", head, format!("no material '{w}'"))
                            .near(super::errors::nearest(w, names.iter().copied())));
                    }
                    material = Some(w.to_string());
                }
                "mass" => mass = Some(self.scalar(a, Dim::MASS, 5.0, head)?),
                "role" => {
                    let w = a.val.word().unwrap_or("");
                    role = keys::ROLES.iter().find(|r| **r == w).copied();
                    if role.is_none() {
                        return Err(err("VALUE", head, "role is static, dynamic or kinematic"));
                    }
                }
                "yaw" => yaw = Some(self.scalar(a, Dim::ANGLE, 1.57, head)?),
                "varied" => varied = true,
                k => {
                    let names = ["at", "count", "seed", "material", "mass", "role", "yaw"];
                    let near = super::errors::nearest(k, names.iter().copied());
                    let c = a.span.col as usize - 1;
                    let mut e = err(
                        "UNKNOWN_KEY",
                        head,
                        format!("make takes {}, not '{k}'", names.join(" ")),
                    )
                    .near(near.clone());
                    if let Some(n0) = near.first() {
                        e = e.repair(c, c + k.chars().count(), n0.clone());
                    }
                    return Err(e);
                }
            }
        }
        // Size: 1–3 lengths.
        let mut dims: Vec<f64> = Vec::new();
        for v in size {
            match v.si() {
                Some((x, d)) if d == Dim::LENGTH && x > 0.0 => dims.push(x),
                Some((x, Dim::NONE)) => {
                    let typical = arch::get(a0)
                        .or(arch::singular(a0))
                        .map_or(1.0, |a| a.size.iter().copied().fold(0.0, f64::max).max(0.1));
                    let u = units::guess_unit(x, Dim::LENGTH, Some(typical)).unwrap_or("cm");
                    return Err(err("UNIT", head, "sizes need a length unit (mm cm m)")
                        .near(vec![format!("{}{u}", units::num(x))]));
                }
                _ => {
                    return Err(err(
                        "DIM",
                        head,
                        format!("a size is a length, not {}", v.print()),
                    ))
                }
            }
        }
        if dims.len() > 3 {
            return Err(err("VALUE", head, "a size is width x depth x height"));
        }
        let mut low = Lowered::default();
        let mut said: Vec<String> = Vec::new();
        let full = join(&self.gs.g.path(parent), name);
        // Containers.
        if arch::CONTAINERS.contains(&a0) {
            let kind = if a0 == "place" { "place" } else { "group" };
            let mut spec = Spec::default();
            if a0 == "room" || a0 == "zone" || a0 == "building" {
                spec.text.insert("kind".into(), a0.to_string());
            }
            low.ops.push(LOp::Add {
                path: full.clone(),
                kind: kind.into(),
                spec: Box::new(spec),
            });
            low.made.push(full.clone());
            if a0 == "room" && dims.len() >= 2 {
                self.room_walls(
                    &mut low,
                    &full,
                    parent,
                    dims[0],
                    dims[1],
                    dims.get(2).copied().unwrap_or(2.75),
                    at,
                    &mut said,
                )?;
            } else if a0 == "room" {
                said.push("no walls (give a size: room 4m x 3m)".into());
            }
            if say_defaults && !said.is_empty() {
                low.notes
                    .push((30, format!("defaults {name}: {}", said.join(", "))));
            }
            return Ok(low);
        }
        // Resolve what the thing is: a copy, a library part, a built-in, a fastener, or a question.
        let mut part_path: Option<String> = None;
        let mut copy_from: Option<NodeId> = None;
        let mut size_v: V3;
        let mut dynamic = true;
        let plural = arch::singular(a0).filter(|_| arch::get(a0).is_none());
        let word = plural.map_or(a0, |a| a.name);
        if let Some(src) = &like {
            let id = self.resolve(src, super::lex::Span::default(), head)?;
            if !is_thing(&self.gs.g, id) {
                return Err(err("VALUE", head, format!("{src} is not a thing")));
            }
            copy_from = Some(id);
            let (lo, hi) =
                place::bounds(&self.gs.g, &mut self.gs.d, id).unwrap_or((V3::ZERO, V3::ZERO));
            size_v = hi - lo;
        } else if let Some(lp) = self.find_lib_part(word).or_else(|| {
            // A library part named by its path (`library/products/cup`).
            word.contains('/')
                .then(|| self.gs.g.resolve(word).ok())
                .flatten()
                .filter(|&i| self.gs.g.node(i).library && self.gs.g.node(i).params.geom.is_some())
        }) {
            let ge = self.gs.g.node(lp).params.geom.clone();
            size_v = ge.map_or(V3::ZERO, |g| g.dims());
            if material.is_none() {
                material = self.gs.g.node(lp).params.material.clone();
            }
            if dims.is_empty() {
                part_path = Some(self.gs.g.path(lp));
                said.push(format!(
                    "as {} {}",
                    short(&self.gs.g, lp),
                    dims_text(size_v)
                ));
            } else {
                size_v = sized(size_v, &dims, "width");
                let m = material.clone().unwrap_or_else(|| "wood".into());
                part_path = Some(self.lib_part(&mut low, word, size_v, &m));
            }
            if let Some(a) = arch::get(word) {
                dynamic = a.dynamic;
                if mass.is_none() {
                    if let Some(m0) = arch::typical_mass(a.name) {
                        let v0 = a.size[0] * a.size[1] * a.size[2];
                        let v1 = size_v.x * size_v.y * size_v.z;
                        let m1 = if v0 > 0.0 { m0 * v1 / v0 } else { m0 };
                        let m1 = (m1 * 100.0).round().max(1.0) / 100.0;
                        mass = Some(m1);
                        said.push(format!("{}kg", diff::kg(m1)));
                    }
                }
            }
        } else if let Some(a) = arch::get(word) {
            dynamic = a.dynamic;
            let need = a.size.iter().filter(|x| **x == 0.0).count();
            if dims.len() < need {
                let ex = match need {
                    3 => format!("make {path} : {a0} 40cm x 30cm x 20cm"),
                    2 => format!("make {path} : {a0} 4m x 3m"),
                    _ => format!("make {path} : {a0} 4m"),
                };
                return Err(err(
                    "QUESTION",
                    head,
                    format!("how big is {name}? a {a0} has no default size; e.g. {ex}"),
                ));
            }
            size_v = sized(V3::new(a.size[0], a.size[1], a.size[2]), &dims, a.one);
            if dims.is_empty() {
                said.push(dims_text(size_v));
            }
            if material.is_none() {
                material = Some(a.material.to_string());
                said.push(a.material.to_string());
            }
            if mass.is_none() {
                if let Some(m0) = arch::typical_mass(a.name) {
                    let v0 = a.size[0] * a.size[1] * a.size[2];
                    let v1 = size_v.x * size_v.y * size_v.z;
                    let m1 = if v0 > 0.0 { m0 * v1 / v0 } else { m0 };
                    let m1 = (m1 * 100.0).round().max(1.0) / 100.0;
                    mass = Some(m1);
                    said.push(format!("{}kg", diff::kg(m1)));
                }
            }
            let m = material.clone().unwrap_or_default();
            part_path = Some(self.lib_part(&mut low, a.name, size_v, &m));
        } else if let Some(f) = arch::fastener(word) {
            size_v = V3::new(f[0], f[1], f[2]);
            if material.is_none() {
                material = Some("steel".into());
                said.push("steel".into());
            }
            let m = material.clone().unwrap_or_default();
            part_path = Some(self.lib_part(&mut low, word, size_v, &m));
        } else {
            // Unknown: size and material change its physics; ask.
            if dims.len() < 3 {
                let near = super::errors::nearest(word, arch::words().iter().copied());
                return Err(err(
                    "QUESTION",
                    head,
                    format!("what is a '{a0}'? give its size and material: make {path} : {a0} 40cm x 30cm x 20cm oak"),
                )
                .near(near));
            }
            if material.is_none() && mass.is_none() {
                return Err(err(
                    "QUESTION",
                    head,
                    format!("what is {name} made of? its mass depends on it: add a material (oak, steel, …) or mass=…"),
                ));
            }
            size_v = V3::new(dims[0], dims[1], dims[2]);
            let m = material.clone().unwrap_or_else(|| "wood".into());
            part_path = Some(self.lib_part(&mut low, word, size_v, &m));
        }
        if role.is_none() {
            said.push(if dynamic {
                "dynamic".into()
            } else {
                "static".into()
            });
        }
        let role = role.unwrap_or(if dynamic { "dynamic" } else { "static" });
        // Procedural: many uses in a group.
        let n_items = if plural.is_some() || count.is_some() && copy_from.is_none() {
            Some(count)
        } else {
            None
        };
        if let Some(count) = n_items {
            return self.make_many(
                low,
                &full,
                parent,
                name,
                word,
                part_path,
                size_v,
                material,
                role,
                count,
                varied,
                seed,
                said,
                say_defaults,
            );
        }
        // Placement.
        let half = size_v * 0.5;
        let placed_by_put = self.deferred.contains(path) || self.deferred.contains(&full);
        let base = match at {
            Some(p) => p,
            // `drop X; make X : chair`: the replacement stands where X stood.
            None if self.replaced_at.contains_key(&full) => {
                said.push("in place of the dropped one".into());
                self.replaced_at[&full]
            }
            // A `put` in the same patch places it: start at the parent's centre, no search.
            None if placed_by_put => {
                said.push("placed by put".into());
                let b = place::bounds(&self.gs.g, &mut self.gs.d, parent);
                match b {
                    Some((lo, hi)) => self.gs.d.rules.from_up(V3::new(
                        (lo.x + hi.x) * 0.5,
                        (lo.y + hi.y) * 0.5,
                        if is_thing(&self.gs.g, parent) {
                            hi.z
                        } else {
                            lo.z
                        },
                    )),
                    None => V3::new(0.0, 0.0, self.gs.d.rules.ground),
                }
            }
            None => {
                let pnode = self.gs.g.node(parent);
                if is_thing(&self.gs.g, parent) {
                    let p = place::spot_on_top(&self.gs.g, &mut self.gs.d, parent, half)
                        .ok_or_else(|| {
                            err(
                                "NO_ROOM",
                                head,
                                format!(
                                    "no free spot for {name} on {}; say where: at=(x,y,z)",
                                    short(&self.gs.g, parent)
                                ),
                            )
                        })?;
                    said.push(format!("on {}", short(&self.gs.g, parent)));
                    self.gs.d.rules.from_up(p)
                } else if pnode.kind.is_container() {
                    let b = self.gs.d.group_memo(&self.gs.g, parent).extent.or(self
                        .gs
                        .d
                        .agg(&self.gs.g, parent)
                        .bounds);
                    let Some((lo, hi)) = b else {
                        return Err(err(
                            "QUESTION",
                            head,
                            format!(
                                "where in {}? it is empty: add at=(x,y,z) in metres",
                                self.gs.g.label(parent)
                            ),
                        ));
                    };
                    let c = (lo + hi) * 0.5;
                    let xlo = V3::new(c.x - half.x, c.y - half.y, lo.z);
                    let xhi = V3::new(c.x + half.x, c.y + half.y, lo.z + size_v.z);
                    let mv =
                        place::free_spot(&self.gs.g, &mut self.gs.d, None, name, parent, xlo, xhi)
                            .map_err(|m| {
                                err("NO_ROOM", head, format!("{m}; say where: at=(x,y,z)"))
                            })?;
                    said.push("on floor".into());
                    self.gs.d.rules.from_up(V3::new(c.x, c.y, lo.z)) + mv
                } else {
                    return Err(err(
                        "VALUE",
                        head,
                        format!("{} cannot hold things", short(&self.gs.g, parent)),
                    ));
                }
            }
        };
        let mut pose = crate::math::Pose::from_translation(base);
        if let Some(yw) = yaw {
            pose.rotation = Quat::from_rotation_z(yw);
        }
        // `at` and free spots are base centres: a library part whose local origin is not
        // its base centre (a corner, its middle) is offset accordingly.
        if let Some(pid) = part_path.as_deref().and_then(|p| self.gs.g.resolve(p).ok()) {
            if let Some(ge) = self.gs.g.node(pid).params.geom.as_ref() {
                let off = V3::new(
                    (ge.lo.x + ge.hi.x) * 0.5,
                    (ge.lo.y + ge.hi.y) * 0.5,
                    ge.lo.z,
                );
                pose.translation = base - pose.rotation * off;
            }
        }
        let spec_pose = pose_arr(&pose);
        if let Some(src) = copy_from {
            // A copy of a thing: a new use of its part when it is a use.
            let sp = self.gs.g.node(src).params.clone();
            let ge = self.gs.g.geom(src).cloned();
            let off = ge.map_or(V3::ZERO, |g| {
                V3::new((g.lo.x + g.hi.x) * 0.5, (g.lo.y + g.hi.y) * 0.5, g.lo.z) * sp.scale
            });
            let mut p2 = sp.pose;
            p2.translation = base - p2.rotation * off;
            if let Some(yw) = yaw {
                p2.rotation = Quat::from_rotation_z(yw);
                p2.translation = base - p2.rotation * off;
            }
            low.ops.push(LOp::G {
                op: Op::Copy {
                    from: self.gs.g.path(src),
                    path: full.clone(),
                    pose: pose_arr(&p2),
                },
            });
        } else {
            let mut spec = Spec {
                pose: spec_pose,
                part: part_path,
                material,
                mass,
                role: Some(role.to_string()),
                ..Spec::default()
            };
            if say_defaults || !said.is_empty() {
                spec.text.insert("defaults".into(), said.join(", "));
            }
            if said.is_empty() {
                spec.text.remove("defaults");
            }
            low.ops.push(LOp::Add {
                path: full.clone(),
                kind: "use".into(),
                spec: Box::new(spec),
            });
        }
        low.made.push(full);
        if say_defaults && !said.is_empty() {
            low.notes
                .push((30, format!("defaults {name}: {}", said.join(", "))));
        }
        let full_c = low.made.last().cloned().unwrap_or_default();
        for c in children {
            let (h, rest) = c.split_once(' ').unwrap_or((c.as_str(), ""));
            let rev = self.rev() + 1;
            let mut cx = HeadCx {
                g: &self.gs.g,
                d: &mut self.gs.d,
                subject: Some(full_c.clone()),
                rev,
            };
            let (ops, note) = self.reg.lower(h, rest, &mut cx)?;
            low.ops.extend(ops);
            if let Some(n) = note {
                low.notes.push((35, n));
            }
        }
        Ok(low)
    }

    fn find_lib_part(&self, word: &str) -> Option<NodeId> {
        self.gs.g.named(word).iter().copied().find(|&i| {
            let n = self.gs.g.node(i);
            n.alive && n.library && n.kind == Kind::Part && n.params.geom.is_some()
        })
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "the parts of one procedural make"
    )]
    fn make_many(
        &mut self,
        mut low: Lowered,
        full: &str,
        parent: NodeId,
        name: &str,
        word: &str,
        part_path: Option<String>,
        size_v: V3,
        material: Option<String>,
        role: &str,
        count: Option<u32>,
        varied: bool,
        seed: u64,
        mut said: Vec<String>,
        say_defaults: bool,
    ) -> LR<Lowered> {
        let head = "make";
        let part_path =
            part_path.ok_or_else(|| err("VALUE", head, "a procedural make needs a part"))?;
        // Variants: three sizes around the base, chosen per item by the seed.
        let mut parts = vec![(part_path, size_v)];
        if varied {
            for (k, f) in [(1, 0.85), (2, 1.15)] {
                let s = V3::new(size_v.x, size_v.y * f, size_v.z * f);
                let m = material.clone().unwrap_or_else(|| "wood".into());
                let p = self.lib_part(&mut low, &format!("{word}_v{k}"), s, &m);
                parts.push((p, s));
            }
        }
        // Where: in a row on the parent thing's top, or on the floor of the container.
        let on_thing = is_thing(&self.gs.g, parent);
        let (region, fz) = if on_thing {
            let (lo, hi) = place::bounds(&self.gs.g, &mut self.gs.d, parent)
                .ok_or_else(|| err("VALUE", head, "the support has no geometry"))?;
            ((lo, hi), hi.z)
        } else {
            let b = self.gs.d.group_memo(&self.gs.g, parent).extent.or(self
                .gs
                .d
                .agg(&self.gs.g, parent)
                .bounds);
            let (lo, hi) = b.ok_or_else(|| {
                err(
                    "QUESTION",
                    head,
                    format!(
                        "where in {}? it is empty: make the items one by one with at=(x,y,z)",
                        self.gs.g.label(parent)
                    ),
                )
            })?;
            // The floor: the top of a slab-like thing at the bottom of the container (low,
            // covering at least a quarter of its plan), else the bottom of its extent.
            let area = (hi.x - lo.x) * (hi.y - lo.y);
            let kids: Vec<NodeId> = self.gs.g.node(parent).children.clone();
            let mut fz = lo.z;
            for c in kids {
                if !self.gs.g.node(c).alive || !is_thing(&self.gs.g, c) {
                    continue;
                }
                if let Some((clo, chi)) = place::bounds(&self.gs.g, &mut self.gs.d, c) {
                    let a = (chi.x - clo.x) * (chi.y - clo.y);
                    if clo.z <= lo.z + 1e-6 && chi.z - clo.z <= 0.6 && a >= 0.25 * area {
                        fz = fz.max(chi.z);
                    }
                }
            }
            ((lo, hi), fz)
        };
        let (lo, hi) = region;
        let along_x = hi.x - lo.x >= hi.y - lo.y;
        let len = if along_x { hi.x - lo.x } else { hi.y - lo.y };
        let pitch = (if along_x { size_v.y } else { size_v.x }).min(if along_x {
            size_v.x
        } else {
            size_v.y
        }) * 1.05;
        let pitch = pitch.max(0.005);
        let fit = ((len - 0.02) / pitch).floor().max(1.0) as u32;
        let n = match count {
            Some(c) => c,
            None => {
                said.push(format!(
                    "count={fit} (fills {})",
                    units::print_si(len, Dim::LENGTH)
                ));
                fit
            }
        };
        let rows = n.div_ceil(fit);
        let deep = if along_x { hi.y - lo.y } else { hi.x - lo.x };
        let row_pitch = (if along_x { size_v.y } else { size_v.x }).max(if along_x {
            size_v.x
        } else {
            size_v.y
        }) * 1.1;
        if on_thing && rows > 1 && f64::from(rows) * row_pitch > deep + 1e-9 {
            return Err(err(
                "NO_ROOM",
                head,
                format!("{n} {word}s do not fit on {} (room for {fit} per row); use count≤{fit} or a longer support", short(&self.gs.g, parent)),
            ));
        }
        let grp = full.to_string();
        let mut spec = Spec::default();
        spec.text.insert("kind".into(), format!("{word}s"));
        if varied {
            spec.text.insert("varied".into(), format!("seed {seed}"));
        }
        if !said.is_empty() {
            spec.text.insert("defaults".into(), said.join(", "));
        }
        // The group lives under the container (or under the support thing's container when
        // the support is a thing: a thing does not hold children in the graph).
        let grp_ix = low.ops.len();
        low.ops.push(LOp::Add {
            path: grp.clone(),
            kind: "group".into(),
            spec: Box::new(spec),
        });
        let mut placed_n = 0u32;
        let mut rng = crate::rng::Rng::stream(seed, 0x1a_6b00c5);
        let across0 = if along_x {
            (lo.y + hi.y) * 0.5
        } else {
            (lo.x + hi.x) * 0.5
        };
        let end = if along_x { hi.x } else { hi.y } - 0.01;
        let row_n = if on_thing {
            1
        } else {
            ((deep - 0.1) / row_pitch).floor().max(1.0) as u32
        };
        let mut placed: Vec<(V3, V3)> = Vec::new();
        let mut cursor = if along_x { lo.x } else { lo.y } + 0.01;
        let mut row = 0u32;
        let inc = (pitch * 0.25).max(0.005);
        'items: for k in 0..n {
            let (pp, ps) = if varied {
                let r = rng.uniform();
                let ix = if r < 0.34 {
                    0
                } else if r < 0.67 {
                    1
                } else {
                    2
                };
                parts[ix].clone()
            } else {
                parts[0].clone()
            };
            // Footprint along the row: the item's thin side (books stand side by side).
            let (fa, fb) = (ps.y.min(ps.x), ps.x.max(ps.y));
            let turn = (along_x && ps.x > ps.y) || (!along_x && ps.y > ps.x);
            let spot = loop {
                if cursor + fa > end + 1e-9 {
                    row += 1;
                    if row >= row_n {
                        // A stated count that does not fit is refused; a defaulted count
                        // stops where the free space ends.
                        if count.is_some() || k == 0 {
                            return Err(err(
                                "NO_ROOM",
                                head,
                                format!(
                                    "only {k} {word}s fit on {}; use count<={k}",
                                    self.gs.g.label(parent)
                                ),
                            ));
                        }
                        break 'items;
                    }
                    cursor = if along_x { lo.x } else { lo.y } + 0.01;
                }
                let a = cursor + fa * 0.5;
                let b = across0
                    + (f64::from(row) - f64::from(row_n.saturating_sub(1)) * 0.5) * row_pitch;
                let c = if along_x {
                    V3::new(a, b, fz)
                } else {
                    V3::new(b, a, fz)
                };
                let h = if along_x {
                    V3::new(fa * 0.5, fb * 0.5, 0.0)
                } else {
                    V3::new(fb * 0.5, fa * 0.5, 0.0)
                };
                let blo = V3::new(c.x - h.x, c.y - h.y, fz + 0.001);
                let bhi = V3::new(c.x + h.x, c.y + h.y, fz + ps.z);
                let w = self.gs.d.rules.door_clear;
                let door = !on_thing
                    && self
                        .gs
                        .d
                        .in_box(blo - V3::new(w, w, 0.0), bhi + V3::new(w, w, 0.0))
                        .iter()
                        .any(|&k| matches!(stem(&self.gs.g.node(k).name), "door" | "doorway"));
                let hit = door
                    || !self.gs.d.in_box(blo, bhi).is_empty()
                    || placed
                        .iter()
                        .any(|(l, u)| l.x < bhi.x && u.x > blo.x && l.y < bhi.y && u.y > blo.y);
                if hit {
                    cursor += inc;
                    continue;
                }
                placed.push((blo, bhi));
                cursor += fa + pitch * 0.05;
                break c;
            };
            let mut pose = crate::math::Pose::from_translation(self.gs.d.rules.from_up(spot));
            if turn {
                pose.rotation = Quat::from_rotation_z(std::f64::consts::FRAC_PI_2);
            }
            if let Ok(pid) = self.gs.g.resolve(&pp) {
                if let Some(ge) = self.gs.g.node(pid).params.geom.as_ref() {
                    let off = V3::new(
                        (ge.lo.x + ge.hi.x) * 0.5,
                        (ge.lo.y + ge.hi.y) * 0.5,
                        ge.lo.z,
                    );
                    pose.translation -= pose.rotation * off;
                }
            }
            low.ops.push(LOp::Add {
                path: format!("{grp}/{word}_{}", k + 1),
                kind: "use".into(),
                spec: Box::new(Spec {
                    pose: pose_arr(&pose),
                    part: Some(pp),
                    material: material.clone(),
                    mass: arch::get(word).and_then(|a| {
                        let m0 = arch::typical_mass(a.name)?;
                        let v0 = a.size[0] * a.size[1] * a.size[2];
                        let m = if v0 > 0.0 {
                            m0 * ps.x * ps.y * ps.z / v0
                        } else {
                            m0
                        };
                        Some((m * 100.0).round().max(1.0) / 100.0)
                    }),
                    role: Some(role.to_string()),
                    ..Spec::default()
                }),
            });
            placed_n += 1;
        }
        if count.is_none() {
            if let Some(d) = said.iter_mut().find(|x| x.starts_with("count=")) {
                *d = format!(
                    "count={placed_n} (fills the free {})",
                    units::print_si(len, Dim::LENGTH)
                );
            }
            if let LOp::Add { spec, .. } = &mut low.ops[grp_ix] {
                spec.text.insert("defaults".into(), said.join(", "));
            }
        }
        let n = placed_n;
        let rows = row + 1;
        if !on_thing && rows > 1 {
            said.push(format!("{rows} rows"));
        }
        if on_thing {
            said.push(format!("on {}", short(&self.gs.g, parent)));
        } else {
            said.push("on floor".into());
        }
        low.made.push(format!("{grp} ({n} {word}s)"));
        if say_defaults {
            low.notes
                .push((30, format!("defaults {name}: {}", said.join(", "))));
        }
        Ok(low)
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "a room is described by its plain parameters"
    )]
    fn room_walls(
        &mut self,
        low: &mut Lowered,
        room: &str,
        parent: NodeId,
        sx: f64,
        sy: f64,
        h: f64,
        at: Option<V3>,
        said: &mut Vec<String>,
    ) -> LR<()> {
        // Origin: at=(x,y,z) (south-west corner), else east of the parent's extent.
        let o = match at {
            Some(p) => p,
            None => {
                let b = self.gs.d.agg(&self.gs.g, parent).bounds;
                match b {
                    Some((lo, hi)) => V3::new(hi.x + 0.5, lo.y, lo.z),
                    None => V3::new(0.0, 0.0, self.gs.d.rules.ground),
                }
            }
        };
        if at.is_none() {
            said.push(format!("corner at {}", vec_text(o)));
        }
        let t = 0.1;
        let wall = |low: &mut Lowered, s: &Self, len: f64, along_x: bool| -> String {
            let size = if along_x {
                V3::new(len, t, h)
            } else {
                V3::new(t, len, h)
            };
            s.lib_part(
                low,
                &format!("wall_{}", if along_x { "x" } else { "y" }),
                size,
                "brick",
            )
        };
        let half = (sx - 1.0).max(0.0) / 2.0;
        let pieces: Vec<(&str, f64, bool, V3)> = vec![
            (
                "wall_n",
                sx,
                true,
                V3::new(o.x + sx / 2.0, o.y + sy - t / 2.0, o.z),
            ),
            // Side walls run between the north and south walls (no shared corners).
            (
                "wall_e",
                sy - 2.0 * t,
                false,
                V3::new(o.x + sx - t / 2.0, o.y + sy / 2.0, o.z),
            ),
            (
                "wall_w",
                sy - 2.0 * t,
                false,
                V3::new(o.x + t / 2.0, o.y + sy / 2.0, o.z),
            ),
            (
                "wall_s_a",
                half,
                true,
                V3::new(o.x + half / 2.0, o.y + t / 2.0, o.z),
            ),
            (
                "wall_s_b",
                half,
                true,
                V3::new(o.x + sx - half / 2.0, o.y + t / 2.0, o.z),
            ),
        ];
        for (n, len, ax, p) in pieces {
            if len <= 0.0 {
                continue;
            }
            let part = wall(low, self, len, ax);
            low.ops.push(LOp::Add {
                path: format!("{room}/{n}"),
                kind: "use".into(),
                spec: Box::new(Spec {
                    pose: pose_arr(&crate::math::Pose::from_translation(p)),
                    part: Some(part),
                    material: Some("brick".into()),
                    role: Some("static".into()),
                    ..Spec::default()
                }),
            });
        }
        let door = self.lib_part(low, "door", V3::new(1.0, 0.05, 2.1), "wood");
        low.ops.push(LOp::Add {
            path: format!("{room}/door"),
            kind: "use".into(),
            spec: Box::new(Spec {
                pose: pose_arr(&crate::math::Pose::from_translation(V3::new(
                    o.x + sx / 2.0,
                    o.y + t / 2.0,
                    o.z,
                ))),
                part: Some(door),
                material: Some("wood".into()),
                role: Some("static".into()),
                ..Spec::default()
            }),
        });
        let slab = self.lib_part(low, "floor_slab", V3::new(sx, sy, 0.2), "concrete");
        low.ops.push(LOp::Add {
            path: format!("{room}/floor"),
            kind: "use".into(),
            spec: Box::new(Spec {
                pose: pose_arr(&crate::math::Pose::from_translation(V3::new(
                    o.x + sx / 2.0,
                    o.y + sy / 2.0,
                    o.z - 0.2,
                ))),
                part: Some(slab),
                material: Some("concrete".into()),
                role: Some("static".into()),
                ..Spec::default()
            }),
        });
        said.push(format!(
            "walls 10cm brick {}m high, door south, slab",
            units::num(h)
        ));
        Ok(())
    }

    fn lower_pattern(
        &mut self,
        path: &str,
        span: super::lex::Span,
        mode: &PatMode,
        args: &[Assign],
    ) -> LR<Lowered> {
        let head = "pattern";
        let src = self.resolve(path, span, head)?;
        if !is_thing(&self.gs.g, src) {
            return Err(err(
                "VALUE",
                head,
                format!("{path} is not a thing; pattern repeats one thing"),
            ));
        }
        let mut count: Option<u32> = None;
        let mut r: Option<f64> = None;
        let mut step: Option<f64> = None;
        for a in args {
            match a.key.as_str() {
                "count" => match a.val {
                    Value::Num(x) if x >= 1.0 && x.fract() == 0.0 && x <= 100_000.0 => {
                        count = Some(x as u32)
                    }
                    _ => return Err(err("VALUE", head, "count is a whole number ≥ 1")),
                },
                "r" => r = Some(self.scalar(a, Dim::LENGTH, 0.9, head)?),
                "step" => step = Some(self.scalar(a, Dim::LENGTH, 0.5, head)?),
                k => {
                    let near = super::errors::nearest(k, ["count", "r", "step"]);
                    let c = a.span.col as usize - 1;
                    let mut e = err(
                        "UNKNOWN_KEY",
                        head,
                        format!("pattern takes count= r= step=, not '{k}'"),
                    )
                    .near(near.clone());
                    if let Some(n0) = near.first() {
                        e = e.repair(c, c + k.chars().count(), n0.clone());
                    }
                    return Err(e);
                }
            }
        }
        // Cost before expansion: members this statement would make.
        let members: u64 = match mode {
            PatMode::Grid(v) => v.iter().map(|&k| u64::from(k)).product(),
            _ => u64::from(count.unwrap_or(1)),
        };
        if members > MAX_EXPAND as u64 {
            return Err(err(
                "RANGE",
                head,
                format!("{members} members; one statement makes at most {MAX_EXPAND}"),
            ));
        }
        let (slo, shi) = place::bounds(&self.gs.g, &mut self.gs.d, src)
            .ok_or_else(|| err("VALUE", head, format!("{path} has no geometry")))?;
        let sc = (slo + shi) * 0.5;
        let sdim = shi - slo;
        let n0 = self.gs.g.node(src);
        let pose0 = n0.params.pose;
        let parent = n0.parent.unwrap_or(self.gs.g.root);
        let st = stem(&n0.name).to_string();
        let is_use = n0.kind == Kind::Use;
        // Member positions (up frame base-centre offsets from the source), source first.
        let mut offs: Vec<(V3, f64)> = Vec::new();
        match mode {
            PatMode::Around(c) => {
                let cid = self.resolve(c, super::lex::Span::default(), head)?;
                let (clo, chi) = place::bounds(&self.gs.g, &mut self.gs.d, cid)
                    .ok_or_else(|| err("VALUE", head, format!("{c} has no geometry")))?;
                let cc = (clo + chi) * 0.5;
                let n = count.ok_or_else(|| {
                    err(
                        "VALUE",
                        head,
                        format!("how many? e.g. pattern {path} around {c} count=6"),
                    )
                })?;
                let rr = r.unwrap_or(
                    ((chi - clo).x.max((chi - clo).y)) * 0.5 + sdim.x.max(sdim.y) * 0.5 + 0.05,
                );
                let a0 = (sc.y - cc.y).atan2(sc.x - cc.x);
                for k in 0..n {
                    let a = a0 + std::f64::consts::TAU * f64::from(k) / f64::from(n);
                    let p = V3::new(cc.x + rr * a.cos(), cc.y + rr * a.sin(), slo.z);
                    offs.push((p - V3::new(sc.x, sc.y, slo.z), a - a0));
                }
            }
            PatMode::Along(c) => {
                let cid = self.resolve(c, super::lex::Span::default(), head)?;
                let (clo, chi) = place::bounds(&self.gs.g, &mut self.gs.d, cid)
                    .ok_or_else(|| err("VALUE", head, format!("{c} has no geometry")))?;
                let ax = chi.x - clo.x >= chi.y - clo.y;
                let (l0, l1) = if ax { (clo.x, chi.x) } else { (clo.y, chi.y) };
                let w = if ax { sdim.x } else { sdim.y };
                let n = match count {
                    Some(n) => n,
                    None => match step {
                        Some(s) if s > 0.0 => (((l1 - l0 - w) / s).floor() as u32 + 1).max(1),
                        _ => {
                            return Err(err(
                                "VALUE",
                                head,
                                format!("how many? e.g. pattern {path} along {c} count=5"),
                            ))
                        }
                    },
                };
                let s = step.unwrap_or(if n > 1 {
                    (l1 - l0 - w) / f64::from(n - 1)
                } else {
                    0.0
                });
                for k in 0..n {
                    let v = l0 + w * 0.5 + s * f64::from(k);
                    let p = if ax {
                        V3::new(v, sc.y, slo.z)
                    } else {
                        V3::new(sc.x, v, slo.z)
                    };
                    offs.push((p - V3::new(sc.x, sc.y, slo.z), 0.0));
                }
            }
            PatMode::Grid(v) => {
                let s = step.unwrap_or(sdim.x.max(sdim.y) * 1.25);
                let (a, b, c) = (
                    v[0],
                    v.get(1).copied().unwrap_or(1),
                    v.get(2).copied().unwrap_or(1),
                );
                for k in 0..c {
                    for j in 0..b {
                        for i in 0..a {
                            offs.push((
                                V3::new(s * f64::from(i), s * f64::from(j), sdim.z * f64::from(k)),
                                0.0,
                            ));
                        }
                    }
                }
            }
        }
        let mut low = Lowered::default();
        // The source becomes member 1 (re-posed); the others are uses of its part.
        let src_path = self.gs.g.path(src);
        let ppath = self.gs.g.path(parent);
        let part_of = if is_use {
            self.gs.g.node(src).params.part.map(|p| self.gs.g.path(p))
        } else {
            Some(src_path.clone())
        };
        let ge = self.gs.g.geom(src).cloned();
        let off_local = ge.map_or(V3::ZERO, |g| {
            V3::new((g.lo.x + g.hi.x) * 0.5, (g.lo.y + g.hi.y) * 0.5, g.lo.z) * n0.params.scale
        });
        let mut taken: BTreeSet<String> = BTreeSet::new();
        let mut next = 1u32;
        for (k, (off, turn)) in offs.iter().enumerate() {
            let mut pose = pose0;
            let wc = pose0.transform_point(off_local) + self.gs.d.rules.from_up(*off);
            pose.rotation = Quat::from_rotation_z(*turn) * pose0.rotation;
            pose.translation = wc - pose.rotation * off_local;
            if k == 0 {
                if off.length() > 1e-9 || turn.abs() > 1e-12 {
                    low.ops.push(LOp::G {
                        op: Op::SetPose {
                            path: src_path.clone(),
                            pose: pose_arr(&pose),
                        },
                    });
                }
                continue;
            }
            let name = loop {
                let cand = format!("{st}_{next}");
                next += 1;
                if self.gs.g.child(parent, &cand).is_none() && !taken.contains(&cand) {
                    break cand;
                }
            };
            taken.insert(name.clone());
            let p = join(&ppath, &name);
            if is_use {
                low.ops.push(LOp::G {
                    op: Op::Copy {
                        from: src_path.clone(),
                        path: p,
                        pose: pose_arr(&pose),
                    },
                });
            } else {
                let sp = &self.gs.g.node(src).params;
                low.ops.push(LOp::Add {
                    path: p,
                    kind: "use".into(),
                    spec: Box::new(Spec {
                        pose: pose_arr(&pose),
                        part: part_of.clone(),
                        material: sp.material.clone(),
                        mass: sp.mass,
                        role: sp
                            .role
                            .map(|r| crate::surface::session::kind_text(r).to_string()),
                        scale: sp.scale,
                        ..Spec::default()
                    }),
                });
            }
        }
        let n = offs.len();
        low.made.push(format!(
            "{} uses of {} ({} total)",
            n - 1,
            part_of
                .as_deref()
                .map_or(path.to_string(), |p| self.short_path(p)),
            n
        ));
        Ok(low)
    }

    fn lower_fasten(
        &mut self,
        a: &str,
        b: &str,
        n: u32,
        part: &str,
        on: Option<&str>,
        args: &[Assign],
    ) -> LR<Lowered> {
        let head = "fasten";
        let ia = self.resolve(a, super::lex::Span::default(), head)?;
        let ib = self.resolve(b, super::lex::Span::default(), head)?;
        if ia == ib {
            return Err(err(
                "VALUE",
                head,
                format!("{a} cannot be fastened to itself"),
            ));
        }
        if !args.is_empty() {
            return Err(err("UNKNOWN_KEY", head, "fasten takes no key=value yet"));
        }
        let size = match arch::fastener(part) {
            Some(f) => V3::new(f[0], f[1], f[2]),
            None => match self.find_lib_part(part) {
                Some(p) => self
                    .gs
                    .g
                    .node(p)
                    .params
                    .geom
                    .as_ref()
                    .map_or(V3::splat(0.01), |g| g.dims()),
                None => {
                    return Err(err(
                        "VALUE",
                        head,
                        format!("no fastener '{part}' (M3…M24 or a library part)"),
                    ))
                }
            },
        };
        let (lo, hi) = place::bounds(&self.gs.g, &mut self.gs.d, ia)
            .ok_or_else(|| err("VALUE", head, format!("{a} has no geometry")))?;
        let mut low = Lowered::default();
        let pp = match self.find_lib_part(part) {
            Some(p) => self.gs.g.path(p),
            None => self.lib_part(&mut low, part, size, "steel"),
        };
        // Positions on a's top face: corners (inset), or evenly on its perimeter.
        let ins = size.x.max(size.y) * 2.0;
        let corners = [
            V3::new(lo.x + ins, lo.y + ins, hi.z),
            V3::new(hi.x - ins, lo.y + ins, hi.z),
            V3::new(hi.x - ins, hi.y - ins, hi.z),
            V3::new(lo.x + ins, hi.y - ins, hi.z),
        ];
        let mut pts = Vec::new();
        match on.unwrap_or("corners") {
            "corners" if n <= 4 => pts.extend(corners.iter().take(n as usize).copied()),
            "corners" | "edge" | "perimeter" => {
                let per: f64 = (0..4)
                    .map(|k| (corners[(k + 1) % 4] - corners[k]).length())
                    .sum();
                for k in 0..n {
                    let mut s = per * f64::from(k) / f64::from(n);
                    let mut e = 0;
                    while e < 4 {
                        let seg = (corners[(e + 1) % 4] - corners[e]).length();
                        if s <= seg {
                            break;
                        }
                        s -= seg;
                        e += 1;
                    }
                    let e = e.min(3);
                    let dir = (corners[(e + 1) % 4] - corners[e]).normalize_or_zero();
                    pts.push(corners[e] + dir * s);
                }
            }
            "line" | "centre" | "center" => {
                for k in 0..n {
                    let t = (f64::from(k) + 0.5) / f64::from(n);
                    pts.push(V3::new(lo.x + (hi.x - lo.x) * t, (lo.y + hi.y) * 0.5, hi.z));
                }
            }
            other => {
                return Err(err(
                    "VALUE",
                    head,
                    format!("on '{other}'? fasteners go on corners, edge or line"),
                )
                .near(super::errors::nearest(other, ["corners", "edge", "line"])))
            }
        }
        let grp = join(
            &self
                .gs
                .g
                .path(self.gs.g.node(ia).parent.unwrap_or(self.gs.g.root)),
            &format!(
                "fasten_{}_{}",
                self.gs.g.node(ia).name,
                self.gs.g.node(ib).name
            ),
        );
        if self.gs.g.resolve(&grp).is_ok() {
            return Err(err(
                "EXISTS",
                head,
                format!("{} is already fastened to {}", a, b),
            ));
        }
        let mut spec = Spec {
            links: vec![self.gs.g.path(ia), self.gs.g.path(ib)],
            ..Spec::default()
        };
        spec.text.insert("kind".into(), "fasten".into());
        spec.text.insert("fastener".into(), format!("{n} x {part}"));
        low.ops.push(LOp::Add {
            path: grp.clone(),
            kind: "group".into(),
            spec: Box::new(spec),
        });
        // Fasteners stand on a's top: heads above, shanks through a (the stand-in box sits
        // with its top at the head height so it does not interpenetrate a's neighbours).
        for (k, p) in pts.iter().enumerate() {
            let base = self.gs.d.rules.from_up(*p);
            low.ops.push(LOp::Add {
                path: format!("{grp}/{}_{}", part.to_ascii_lowercase(), k + 1),
                kind: "use".into(),
                spec: Box::new(Spec {
                    pose: pose_arr(&crate::math::Pose::from_translation(base)),
                    part: Some(pp.clone()),
                    material: Some("steel".into()),
                    role: Some("static".into()),
                    ..Spec::default()
                }),
            });
        }
        low.made.push(format!("{grp} ({n} x {part})"));
        Ok(low)
    }
}

/// A size from 1–3 stated lengths over an archetype's default: one number sets the
/// archetype's main dimension (`one`), two set width × depth, three set all.
fn sized(def: V3, dims: &[f64], one: &str) -> V3 {
    match dims.len() {
        0 => def,
        1 => {
            let mut v = def;
            match one {
                "height" => v.z = dims[0],
                _ => v.x = dims[0],
            }
            v
        }
        2 => V3::new(dims[0], dims[1], def.z),
        _ => V3::new(dims[0], dims[1], dims[2]),
    }
}

fn vec_text(v: V3) -> String {
    let r = |x: f64| units::num((x * 1000.0).round() / 1000.0);
    format!("({},{},{})m", r(v.x), r(v.y), r(v.z))
}

/// A room: a container with walls among its direct things (or tagged kind=room).
pub fn is_room(g: &Graph, id: NodeId) -> bool {
    let n = g.node(id);
    if !n.kind.is_container() {
        return false;
    }
    if n.params.text.get("kind").is_some_and(|k| k == "room") {
        return true;
    }
    n.children
        .iter()
        .any(|&c| g.node(c).kind.is_thing() && g.node(c).name.starts_with("wall"))
}

/// Fits lines to a budget (the graph projection's rule).
pub fn fit(lines: Vec<String>, budget: usize) -> Vec<String> {
    crate::graph::project::fit(lines, budget, "ask changed budget=1000")
}

/// Map of changes by key (`material` → [(subject, old, new)]).
pub fn group_changes(ch: &[Change]) -> BTreeMap<String, Vec<&Change>> {
    let mut m: BTreeMap<String, Vec<&Change>> = BTreeMap::new();
    for c in ch {
        m.entry(c.key.clone()).or_default().push(c);
    }
    m
}

/// Nearest valid paths to a missed one, in the agent's own written form: the deepest
/// prefix that resolves is kept as written and only the misspelt segments change
/// (`apt_2/living/tabel` → `apt_2/living/table`, not some other flat's table).
pub fn suggest_path(g: &Graph, path: &str) -> Vec<String> {
    fn go(g: &Graph, path: &str, depth: usize) -> Vec<(String, NodeId)> {
        if let Ok(id) = g.resolve(path) {
            return vec![(path.to_string(), id)];
        }
        if depth > 6 {
            return Vec::new();
        }
        let (dir, name) = split_path(path);
        let dirs: Vec<(String, NodeId)> = if dir.is_empty() {
            vec![(String::new(), g.root)]
        } else {
            go(g, dir, depth + 1)
        };
        let mut out = Vec::new();
        for (dtxt, did) in dirs.iter().take(3) {
            let kids: Vec<&str> = g
                .node(*did)
                .children
                .iter()
                .map(|&c| g.node(c).name.as_str())
                .collect();
            for n in crate::surface::names::suggest(name, kids.iter().copied()) {
                if let Some(c) = g.child(*did, &n) {
                    out.push((join(dtxt, &n), c));
                }
            }
        }
        if out.is_empty() && dir.is_empty() {
            // A bare name: nearest unique names anywhere.
            let mut names: Vec<&str> = g
                .nodes
                .iter()
                .filter(|n| n.alive && n.parent.is_some())
                .map(|n| n.name.as_str())
                .collect();
            names.sort_unstable();
            names.dedup();
            for n in crate::surface::names::suggest(name, names.iter().copied()) {
                if let Ok(id) = g.resolve(&n) {
                    out.push((n, id));
                }
            }
        }
        out
    }
    let v = go(g, path, 0);
    if v.len() == 1 && v[0].0 == path {
        return Vec::new();
    }
    v.into_iter().map(|x| x.0).take(3).collect()
}

/// The confidence test for a name repair: exactly one candidate is nearest, it differs from
/// the written path in one segment only (the scope the agent wrote is otherwise kept), by at
/// most 2 edits, strictly nearer than every other candidate, and that segment is not a
/// different member of a numbered family or the stem of suffixed variants (`chair_9` →
/// `chair_1`, `apt_1` → `apt_2`, `lamp` → `lamp_l`): those are other objects, so the error
/// lists them instead.
pub fn confident_fix(written: &str, near: &[String]) -> Option<String> {
    let ws: Vec<&str> = written.trim_matches('/').split('/').collect();
    let mut scored: Vec<(usize, &String, usize)> = Vec::new();
    for c in near {
        let cs: Vec<&str> = c.trim_matches('/').split('/').collect();
        // A one-segment name is compared with the candidate's last segment.
        let cs = if ws.len() == 1 { vec![*cs.last()?] } else { cs };
        if cs.len() != ws.len() {
            continue;
        }
        let diff: Vec<usize> = (0..ws.len()).filter(|&i| ws[i] != cs[i]).collect();
        if diff.len() != 1 {
            continue;
        }
        let k = diff[0];
        scored.push((super::errors::osa(ws[k], cs[k]), c, k));
    }
    let best = scored.iter().map(|x| x.0).min()?;
    let tops: Vec<&(usize, &String, usize)> = scored.iter().filter(|x| x.0 == best).collect();
    if best > 2 || tops.len() != 1 {
        return None;
    }
    let (_, c, k) = *tops[0];
    let cs: Vec<&str> = c.trim_matches('/').split('/').collect();
    let (wname, cname) = (ws[k], if ws.len() == 1 { *cs.last()? } else { cs[k] });
    let digits = |s: &str| -> String { s.chars().filter(char::is_ascii_digit).collect() };
    // Numbers must agree: a different number names another object.
    if digits(wname) != digits(cname) {
        return None;
    }
    // The written name is the stem of a suffixed variant (`lamp` → `lamp_l`).
    if cname
        .to_ascii_lowercase()
        .starts_with(&format!("{}_", wname.to_ascii_lowercase()))
    {
        return None;
    }
    Some(c.clone())
}

/// The material vocabulary: every canonical name and alias of the physical-material table.
const MATERIAL_WORDS: &[&str] = &[
    "stainless_steel",
    "stainless",
    "inox",
    "steel",
    "iron",
    "metal",
    "chrome",
    "chromed",
    "aluminium",
    "aluminum",
    "alu",
    "alloy",
    "brass",
    "bronze",
    "copper",
    "gold",
    "lead",
    "oak",
    "pine",
    "fir",
    "spruce",
    "walnut",
    "maple",
    "beech",
    "cherry",
    "mahogany",
    "teak",
    "birch",
    "plywood",
    "mdf",
    "chipboard",
    "particleboard",
    "wood",
    "wooden",
    "timber",
    "lumber",
    "bamboo",
    "glass",
    "crystal",
    "window",
    "pane",
    "ceramic",
    "porcelain",
    "china",
    "pottery",
    "stoneware",
    "earthenware",
    "tile",
    "terracotta",
    "concrete",
    "cement",
    "asphalt",
    "tarmac",
    "pavement",
    "marble",
    "granite",
    "stone",
    "rock",
    "slate",
    "basalt",
    "cobble",
    "pebble",
    "brick",
    "masonry",
    "abs",
    "lego",
    "rubber",
    "tyre",
    "tire",
    "silicone",
    "latex",
    "foam",
    "sponge",
    "styrofoam",
    "polystyrene",
    "cushion",
    "pillow",
    "mattress",
    "plastic",
    "polyethylene",
    "polypropylene",
    "pvc",
    "nylon",
    "acrylic",
    "vinyl",
    "pla",
    "cardboard",
    "carton",
    "corrugated",
    "paperboard",
    "paper",
    "book",
    "notebook",
    "magazine",
    "newspaper",
    "leather",
    "suede",
    "fabric",
    "cloth",
    "cotton",
    "textile",
    "wool",
    "linen",
    "denim",
    "velvet",
    "felt",
    "carpet",
    "rug",
    "skin",
    "flesh",
    "human",
    "ice",
    "frozen",
    "snow",
    "water",
    "liquid",
    "sea",
    "ocean",
    "lake",
];

/// A word repair passes the confidence test when exactly one vocabulary word is nearest (edit
/// distance at most 2 and strictly nearer than every other).
pub fn confident_word(w: &str, vocab: &[String]) -> Option<String> {
    let lw = w.to_ascii_lowercase();
    let uniq: std::collections::BTreeSet<&String> = vocab.iter().collect();
    let d: Vec<(usize, &String)> = {
        let mut d: Vec<_> = uniq
            .into_iter()
            .map(|v| (super::errors::osa(&lw, v), v))
            .collect();
        d.sort();
        d
    };
    match d.as_slice() {
        [(a, v), (b, _), ..] if *a > 0 && *a <= 2 && a < b => Some((*v).clone()),
        [(a, v)] if *a > 0 && *a <= 2 => Some((*v).clone()),
        _ => None,
    }
}

/// Every finding of every alive thing.
fn all_findings(g: &Graph, d: &mut Derived) -> Vec<crate::graph::GFinding> {
    let ids: Vec<NodeId> = (0..g.nodes.len() as u32)
        .map(NodeId)
        .filter(|&i| g.node(i).alive && g.node(i).kind.is_thing())
        .collect();
    ids.into_iter().flat_map(|i| d.findings_of(g, i)).collect()
}

/// The stale nodes and the things beside them (children of their containers), at most 2,000.
fn peer_scope(g: &Graph, stale: &[NodeId]) -> Vec<NodeId> {
    let mut out: BTreeSet<NodeId> = stale.iter().copied().collect();
    let parents: BTreeSet<NodeId> = stale.iter().filter_map(|&x| g.node(x).parent).collect();
    for p in parents {
        if !g.node(p).alive || p == g.root {
            continue;
        }
        for &c in &g.node(p).children {
            if out.len() >= 2_000 {
                break;
            }
            if g.node(c).alive && g.node(c).kind.is_thing() {
                out.insert(c);
            }
        }
    }
    out.into_iter().collect()
}

/// The most members one statement may make (`pattern … grid`, `count=`): the cost is
/// checked before anything is expanded; above it the statement is refused.
pub const MAX_EXPAND: usize = 2_000;

/// The largest `scale`.
pub const MAX_SCALE: f64 = 1000.0;

/// Bounds of physical values, SI: every value is finite; sizes in (0, 1 km], positions within
/// 100 km of the origin, masses in (0, 10,000 t], angles within ±10 turns, rule lengths in
/// (0, 100 m]. Outside them the statement is refused (nothing applied, no fix offered).
pub fn bound(key: &str, x: f64, head: &str) -> LR<()> {
    let (lo, lo_open, hi, what) = match key {
        "mass" => (0.0, true, 1e7, "(0, 10000t]"),
        "height" | "width" | "depth" | "size" | "length" | "radius" | "thickness" => {
            (0.0, true, 1000.0, "(0, 1km]")
        }
        "gap" | "spacing" | "step" | "clearance" => (0.0, false, 1000.0, "[0, 1km]"),
        "x" | "y" | "z" | "pos" | "elevation" | "at" | "by" => (-1e5, false, 1e5, "±100km"),
        "yaw" | "angle" => (
            -20.0 * std::f64::consts::PI,
            false,
            20.0 * std::f64::consts::PI,
            "±3600deg",
        ),
        "reach" | "door_clear" => (0.0, true, 100.0, "(0, 100m]"),
        _ => (-1e9, false, 1e9, "±1e9"),
    };
    let ok = x.is_finite() && (if lo_open { x > lo } else { x >= lo }) && x <= hi;
    if ok {
        Ok(())
    } else {
        Err(err(
            "RANGE",
            head,
            format!("{key}={} is outside {what}", units::num(x)),
        ))
    }
}
