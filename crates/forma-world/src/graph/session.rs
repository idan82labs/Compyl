//! A graph session: the graph, its memo layer, revisions, the journal (replayable), handles,
//! goals and the agent's look memory — and the `ask` / `world` texts that drive it.
//!
//! ```text
//! ask outline [path] [depth=2] [budget=400] [dims]     collapsed tree, findings first
//! ask tree [path] [depth=3] [budget=400]               names, kinds, counts only
//! ask where is <path|selector> [budget=200]
//! ask find <selector> [budget=300]   (or the bare selector: ask unsupported)
//! ask @q7 [where ...]                                  narrow or re-read a handle
//! ask changed [since rN] [budget=400]                  consequence-level difference
//! ask brief [budget=500]                               resume point after a reset
//! ask journal [budget=300]                             the patches, newest first
//! ask dry <world statement>                            what a patch would do
//! world [@rN] set <sel> material=steel mass=2kg|auto scale=1 role=static pos=(x,y,z)
//! world [@rN] move <sel> to (x,y,z) | by (dx,dy,dz)    things resting on it move along
//! world [@rN] put <path> on <path> | in <container>    rest on top / free spot inside
//! world [@rN] make <path> like <path> at (x,y,z)       a copy (a new use of its part)
//! world [@rN] drop <sel>  ·  rename <path> <name>  ·  goal <text>  ·  dry <statement>
//! ```
//!
//! `@rN` guards a patch: if a node it touches changed after rN, nothing is applied and the
//! difference is returned. Handles (`@qN`) are tied to the revision they were made at; read
//! at a later revision they are re-evaluated and the reply says so (`@q3 r4->r7: 5 -> 3`).

use std::collections::{BTreeMap, BTreeSet};
use std::time::Instant;

use serde::{Deserialize, Serialize};

use super::derive::{f2, is_thing, num, vtxt, Counters, Derived, GFinding, Rules};
use super::journal::{self, pose_arr, Op, Undo};
use super::project::{self, finding_line, short, Opts, Salience};
use super::select::{self, Selector};
use super::store::{Graph, NodeId};
use super::tokens::estimate;
use crate::math::V3;
use crate::types::Severity;

/// What a call returns.
#[derive(Clone, Debug, PartialEq)]
pub struct GReply {
    pub text: String,
    pub ok: bool,
    /// [`estimate`] of `text`.
    pub tokens: usize,
}

/// One journal entry: a patch and its consequences.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Entry {
    pub rev: u64,
    /// The statement as the agent wrote it.
    pub text: String,
    pub ops: Vec<Op>,
    /// Findings that appeared / cleared: `CODE subject`.
    pub appeared: Vec<String>,
    pub cleared: Vec<String>,
}

/// A handle: a selector tied to the revision it was evaluated at.
#[derive(Clone, Debug)]
pub struct Handle {
    pub sel: Selector,
    pub rev: u64,
    pub ids: Vec<NodeId>,
}

/// The agent's attention: revisions of change, what it saw and touched.
#[derive(Clone, Debug, Default)]
pub struct Memory {
    pub rev: u64,
    /// Revision of the last own change of each node, and of anything below it.
    pub mtime: Vec<u64>,
    pub sub_mtime: Vec<u64>,
    /// Revision at which the agent last saw each node in a reply.
    pub seen: Vec<u64>,
    pub first_look: Option<u64>,
    /// Call number at which the agent last named each node.
    pub touched_at: Vec<u64>,
    pub calls: u64,
}

impl Memory {
    /// Sizes the per-node vectors for `n` nodes.
    pub fn grow(&mut self, n: usize) {
        self.mtime.resize(n, 0);
        self.sub_mtime.resize(n, 0);
        self.seen.resize(n, 0);
        self.touched_at.resize(n, 0);
    }
}

impl Salience for Memory {
    fn changed(&self, id: NodeId) -> Option<u64> {
        let first = self.first_look?;
        let sm = *self.sub_mtime.get(id.ix())?;
        let base = self.seen.get(id.ix()).copied().unwrap_or(0).max(first);
        (sm > base).then_some(sm)
    }
    fn touched(&self, id: NodeId) -> bool {
        let t = self.touched_at.get(id.ix()).copied().unwrap_or(0);
        t > 0 && t + 5 >= self.calls
    }
}

/// The graph session.
pub struct GraphSession {
    pub g: Graph,
    pub d: Derived,
    pub mem: Memory,
    pub journal: Vec<Entry>,
    pub handles: Vec<Handle>,
    pub goals: Vec<String>,
    /// Counters and wall time of the last patch (T29).
    pub last_edit: Option<(Counters, f64)>,
}

/// Default budgets per verb.
pub const BUDGET_OUTLINE: usize = 400;
pub const BUDGET_WHERE: usize = 200;
pub const BUDGET_FIND: usize = 300;
pub const BUDGET_CHANGED: usize = 400;
pub const BUDGET_BRIEF: usize = 500;
pub const BUDGET_WORLD: usize = 300;
/// Smallest budget a reply can honour (header and one cut line).
pub const BUDGET_MIN: usize = 24;
/// Hard cap (R19 recommendation: about 4k).
pub const BUDGET_MAX: usize = 4000;

struct Args {
    words: Vec<String>,
    budget: Option<usize>,
    depth: Option<usize>,
    dims: bool,
}

fn args(stmt: &str) -> Args {
    let mut a = Args {
        words: Vec::new(),
        budget: None,
        depth: None,
        dims: false,
    };
    for w in stmt.split_whitespace() {
        if let Some(v) = w.strip_prefix("budget=") {
            a.budget = v.parse().ok();
        } else if let Some(v) = w.strip_prefix("depth=") {
            a.depth = v.parse().ok();
        } else if w == "dims" {
            a.dims = true;
        } else {
            a.words.push(w.to_string());
        }
    }
    a
}

/// `(1, 2cm, 3)` → metres.
pub fn parse_vec(s: &str) -> Option<V3> {
    let t = s.trim().strip_prefix('(')?.strip_suffix(')')?;
    let v: Vec<f64> = t
        .split(',')
        .map(|x| select::num_unit(x.trim()))
        .collect::<Option<Vec<f64>>>()?;
    (v.len() == 3).then(|| V3::new(v[0], v[1], v[2]))
}

/// A handle's ids now, and `(revision, count)` before a re-evaluation when there was one.
type HandleIds = (Vec<NodeId>, Option<(u64, usize)>);

struct Err1(String, String);

type R<T> = std::result::Result<T, Err1>;

fn err(code: &str, msg: impl Into<String>) -> Err1 {
    Err1(code.into(), msg.into())
}

impl GraphSession {
    /// A session over a graph (computes every memo once: the load cost).
    pub fn new(g: Graph, rules: Rules) -> Self {
        let mut d = Derived::new(&g, rules);
        d.refresh(&g, g.root);
        let _ = d.take_stale();
        let mut mem = Memory::default();
        mem.grow(g.nodes.len());
        Self {
            g,
            d,
            mem,
            journal: Vec::new(),
            handles: Vec::new(),
            goals: Vec::new(),
            last_edit: None,
        }
    }

    pub fn rev(&self) -> u64 {
        self.mem.rev
    }

    /// All ops in journal order (with the base, this rebuilds the world).
    pub fn ops(&self) -> Vec<Op> {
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

    /// Runs one tool text (`ask`, `world`).
    pub fn call(&mut self, tool: &str, text: &str) -> GReply {
        self.mem.calls += 1;
        let mut lines: Vec<String> = Vec::new();
        let mut ok = true;
        let head = match tool {
            "ask" => "ASK",
            "world" => "WORLD",
            _ => "ERR",
        };
        let stmts = crate::surface::parse::statements(text);
        let mut first_budget = None;
        let mut header_extra = String::new();
        for (_, st) in &stmts {
            let a = args(st);
            if first_budget.is_none() {
                first_budget = a.budget;
            }
            let r = match tool {
                "ask" => self.ask(st),
                "world" => self.world(st, false).map(|(h, l)| {
                    header_extra = h;
                    l
                }),
                t => Err(err(
                    "UNKNOWN_TOOL",
                    format!("graph worlds answer ask and world, not '{t}'"),
                )),
            };
            match r {
                Ok(l) => {
                    // A refusal with context (ERR STALE + the difference) is not a success.
                    if l.first().is_some_and(|x| x.starts_with("ERR ")) {
                        ok = false;
                    }
                    lines.extend(l)
                }
                Err(Err1(code, msg)) => {
                    ok = false;
                    lines.push(format!("ERR {code} {msg}"));
                }
            }
        }
        if stmts.is_empty() {
            ok = false;
            lines.push("ERR EMPTY say what to ask, e.g. `ask outline` or `ask brief`".into());
        }
        let budget = first_budget.map(|b| b.clamp(BUDGET_MIN, BUDGET_MAX));
        let mut header = format!("{head} r{}{header_extra}", self.mem.rev);
        if let Some(b) = budget {
            // Tiny budgets: drop the counters, then everything after the revision.
            if estimate(&header) + 1 > b / 2 {
                if let Some(i) = header.find(" recomputed") {
                    header.truncate(i);
                }
            }
            if estimate(&header) + 1 > b / 2 {
                header = format!("{head} r{}", self.mem.rev);
            }
        }
        let mut text = header.clone();
        text.push('\n');
        let mut used = estimate(&text);
        for l in lines {
            let piece = format!(" {l}\n");
            let c = estimate(&piece);
            if let Some(b) = budget {
                if used + c > b {
                    // Statement replies are fitted already; this only guards multi-statement
                    // texts. Say what was cut if that fits.
                    let cut = " ...cut to budget\n";
                    if used + estimate(cut) <= b {
                        text.push_str(cut);
                    }
                    break;
                }
            }
            used += c;
            text.push_str(&piece);
        }
        let tokens = estimate(&text);
        GReply { text, ok, tokens }
    }

    fn look(&mut self, shown: &[NodeId]) {
        let r = self.mem.rev;
        self.mem.grow(self.g.nodes.len());
        if self.mem.first_look.is_none() {
            self.mem.first_look = Some(r);
        }
        for &s in shown {
            self.mem.seen[s.ix()] = r;
        }
    }

    fn touch(&mut self, ids: &[NodeId]) {
        self.mem.grow(self.g.nodes.len());
        for &i in ids {
            self.mem.touched_at[i.ix()] = self.mem.calls;
        }
    }

    fn resolve(&self, p: &str) -> R<NodeId> {
        self.g.resolve(p).map_err(|m| err("UNKNOWN_NAME", m.text()))
    }

    fn handle_ids(&mut self, h: u32) -> Option<HandleIds> {
        let k = h.checked_sub(1)? as usize;
        let hd = self.handles.get(k)?.clone();
        if hd.rev == self.mem.rev {
            return Some((hd.ids, None));
        }
        let ids = self.eval_sel(&hd.sel).ok()?;
        let old = (hd.rev, hd.ids.len());
        self.handles[k] = Handle {
            sel: hd.sel,
            rev: self.mem.rev,
            ids: ids.clone(),
        };
        Some((ids, Some(old)))
    }

    fn eval_sel(&mut self, sel: &Selector) -> std::result::Result<Vec<NodeId>, String> {
        // Handles inside a selector are resolved at their current revision first.
        let hs: Vec<(u32, Vec<NodeId>)> = match sel.source {
            select::Source::Handle(h) => match self.handle_ids(h) {
                Some((ids, _)) => vec![(h, ids)],
                None => {
                    return Err(format!(
                        "no handle @q{h} (handles: @q1..@q{})",
                        self.handles.len()
                    ))
                }
            },
            _ => Vec::new(),
        };
        let lookup = move |h: u32| hs.iter().find(|x| x.0 == h).map(|x| x.1.clone());
        let mut cx = select::Ctx {
            g: &self.g,
            d: &mut self.d,
            s: &self.mem,
            handle: &lookup,
        };
        select::eval(&mut cx, sel)
    }

    /// Re-evaluates handle `k` (0-based) at the current revision; false when it is gone or
    /// no longer evaluates.
    pub fn reeval_handle(&mut self, k: usize) -> bool {
        let Some(sel) = self.handles.get(k).map(|h| h.sel.clone()) else {
            return false;
        };
        match self.eval_sel(&sel) {
            Ok(ids) => {
                self.handles[k] = Handle {
                    sel,
                    rev: self.mem.rev,
                    ids,
                };
                true
            }
            Err(_) => false,
        }
    }

    /// Targets of a statement: a selector or one path.
    fn targets(&mut self, s: &str) -> R<Vec<NodeId>> {
        if select::is_selector_start(s) || s.contains(' ') {
            let sel = select::parse(s).map_err(|e| err("BAD_SELECTOR", e))?;
            let v = self.eval_sel(&sel).map_err(|e| err("UNKNOWN_NAME", e))?;
            if v.is_empty() {
                return Err(err("EMPTY", format!("nothing matches '{s}'")));
            }
            Ok(v)
        } else {
            Ok(vec![self.resolve(s)?])
        }
    }

    // ----------------------------------------------------------------------------------
    // ask
    // ----------------------------------------------------------------------------------

    fn ask(&mut self, st: &str) -> R<Vec<String>> {
        let a = args(st);
        let w: Vec<&str> = a.words.iter().map(String::as_str).collect();
        let Some(&verb) = w.first() else {
            return Err(err("EMPTY", "empty question"));
        };
        let budget = |d: usize| a.budget.unwrap_or(d).clamp(BUDGET_MIN, BUDGET_MAX);
        // The reply header ("ASK r12") is part of the budget.
        let head = 4 + estimate(&format!("ASK r{}", self.mem.rev));
        match verb {
            "outline" | "tree" => {
                let compact = verb == "tree";
                let id = match w.get(1) {
                    Some(p) => self.resolve(p)?,
                    None => self.g.root,
                };
                self.touch(&[id]);
                let b = budget(BUDGET_OUTLINE);
                let o = Opts {
                    depth: a.depth.unwrap_or(if compact { 3 } else { 2 }),
                    budget: b.saturating_sub(head),
                    dims: a.dims,
                    compact,
                };
                let h = project::header(&self.g, &mut self.d, id);
                let hc = estimate(&h) + 2;
                let mut out = Vec::new();
                let o2 = Opts {
                    budget: o.budget.saturating_sub(hc),
                    ..o
                };
                if hc <= o.budget {
                    out.push(h);
                }
                let (lines, shown) = project::outline(&self.g, &mut self.d, &self.mem, id, &o2);
                out.extend(lines);
                self.look(&shown);
                Ok(out)
            }
            "where" => {
                let rest = if w.get(1) == Some(&"is") { &w[2..] } else { &w[1..] };
                if rest.is_empty() {
                    return Err(err("BAD_ARG", "where is <path or selector>, e.g. `ask where is box_7`"));
                }
                let b = budget(BUDGET_WHERE).saturating_sub(head);
                let text = rest.join(" ");
                let ids = self.targets(&text)?;
                self.touch(&ids);
                if ids.len() == 1 {
                    let v = project::where_is(&self.g, &mut self.d, &self.mem, ids[0], b);
                    self.look(&ids);
                    return Ok(v);
                }
                self.find_reply(&text, b)
            }
            "find" => {
                let text = w[1..].join(" ");
                let b = budget(BUDGET_FIND).saturating_sub(head);
                self.find_reply(&text, b)
            }
            "changed" => {
                let since = match (w.get(1), w.get(2)) {
                    (Some(&"since"), Some(r)) => r
                        .trim_start_matches('r')
                        .parse::<u64>()
                        .map_err(|_| err("BAD_ARG", "changed since r<N>, e.g. `ask changed since r3`"))?,
                    (None, _) => self.mem.first_look.unwrap_or(0),
                    _ => return Err(err("BAD_ARG", "changed since r<N>, e.g. `ask changed since r3`")),
                };
                let b = budget(BUDGET_CHANGED).saturating_sub(head);
                Ok(self.changed_since(since, b))
            }
            "brief" => {
                let b = budget(BUDGET_BRIEF).saturating_sub(head);
                Ok(self.brief(b))
            }
            "journal" => {
                let b = budget(BUDGET_FIND).saturating_sub(head);
                let v: Vec<String> = self
                    .journal
                    .iter()
                    .rev()
                    .map(|e| format!("r{} {}", e.rev, e.text))
                    .collect();
                Ok(project::fit(v, b, "ask journal budget=1000"))
            }
            "dry" => {
                let stmt = st.trim_start().strip_prefix("dry").unwrap_or("").trim();
                let (h, mut l) = self.world(stmt, true)?;
                l.insert(0, format!("DRY{h} (nothing applied)"));
                Ok(l)
            }
            _ if select::is_selector_start(verb) => {
                let text = a.words.join(" ");
                let b = budget(BUDGET_FIND).saturating_sub(head);
                self.find_reply(&text, b)
            }
            other => Err(err(
                "UNKNOWN_QUERY",
                format!(
                    "'{other}'{}; graph queries: outline tree where find changed brief journal dry, or a selector (things where ..., unsupported, @q1)",
                    crate::surface::names::hint(
                        other,
                        ["outline", "tree", "where", "find", "changed", "brief", "journal", "dry"]
                    )
                ),
            )),
        }
    }

    /// `@q3 = things where ...: 7 things, 14kg; in rack_3 4, rack_9 3` + first rows + cut.
    fn find_reply(&mut self, text: &str, budget: usize) -> R<Vec<String>> {
        let sel = select::parse(text).map_err(|e| err("BAD_SELECTOR", e))?;
        let mut note = String::new();
        if let select::Source::Handle(h) = sel.source {
            if let Some((_, Some((r0, n0)))) = self.handle_ids(h) {
                let n1 = self.handles[(h - 1) as usize].ids.len();
                note = format!(" (@q{h} r{r0}->r{}: {n0} -> {n1})", self.mem.rev);
            }
        }
        let ids = self.eval_sel(&sel).map_err(|e| err("UNKNOWN_NAME", e))?;
        self.handles.push(Handle {
            sel: sel.clone(),
            rev: self.mem.rev,
            ids: ids.clone(),
        });
        let hn = self.handles.len();
        // Aggregate: count, mass, where (top containers).
        let mut mass = 0.0;
        let mut est = false;
        let mut by: BTreeMap<String, usize> = BTreeMap::new();
        for &x in &ids {
            let a = self.d.agg(&self.g, x);
            mass += a.mass;
            est |= a.mass_est;
            let anc = self.g.ancestors(x);
            let top = if anc.len() >= 2 {
                anc[anc.len() - 2]
            } else {
                x
            };
            *by.entry(short(&self.g, top)).or_default() += 1;
        }
        let mut byv: Vec<(String, usize)> = by.into_iter().collect();
        byv.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
        let mut wh: Vec<String> = byv
            .iter()
            .take(3)
            .map(|(k, v)| format!("{k} {v}"))
            .collect();
        if byv.len() > 3 {
            wh.push(format!("+{} more", byv.len() - 3));
        }
        let mut lines = vec![format!(
            "@q{hn} = {}{note}: {} match, {}kg{}",
            sel.text,
            ids.len(),
            super::derive::mass_txt(mass, est),
            if wh.is_empty() {
                String::new()
            } else {
                format!("; in {}", wh.join(", "))
            }
        )];
        // Rows, most salient first.
        let mut rows: Vec<(u32, usize, NodeId)> = ids
            .iter()
            .enumerate()
            .map(|(k, &x)| (project::score(&self.g, &mut self.d, &self.mem, x), k, x))
            .collect();
        rows.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
        let more = format!("ask @q{hn} where <cond> | ask @q{hn} budget={}", budget * 3);
        let mut body = Vec::new();
        let mut shown = Vec::new();
        // Render only as many rows as can fit (the cut line states the rest): at 10^5
        // matches, rendering every row was the cost of the whole query.
        let room = budget.saturating_sub(estimate(&lines[0]) + 1);
        let n_all = rows.len();
        let mut used = 0usize;
        for (_, _, x) in rows {
            if used > room {
                break;
            }
            let fs = self.d.findings_of(&self.g, x);
            let line = match fs.first() {
                Some(f)
                    if sel.conds.iter().any(|c| {
                        matches!(c, select::Cond::Flag(_))
                            || matches!(c, select::Cond::Cmp { key, .. } if key == "finding")
                    }) =>
                {
                    let want: Vec<&GFinding> = fs.iter().filter(|f| sel_wants(&sel, f)).collect();
                    finding_line(&self.g, want.first().copied().unwrap_or(f))
                }
                _ => format!(
                    "{} {}",
                    short(&self.g, x),
                    self.d.line(&self.g, x).split_once(' ').map_or("", |s| s.1)
                ),
            };
            used += estimate(&line) + 1;
            body.push(line);
            shown.push(x);
        }
        let n_rows = body.len();
        let fitted = project::fit_total(body, n_all, room, &more);
        let k = fitted
            .iter()
            .filter(|l| !l.starts_with("..."))
            .count()
            .min(n_rows);
        lines.extend(fitted);
        self.look(&shown[..k]);
        self.touch(&shown[..k.min(3)]);
        Ok(lines)
    }

    fn changed_since(&mut self, since: u64, budget: usize) -> Vec<String> {
        let es: Vec<&Entry> = self.journal.iter().filter(|e| e.rev > since).collect();
        if es.is_empty() {
            return vec![format!("no change since r{since} (now r{})", self.mem.rev)];
        }
        // Net findings: appeared then cleared cancel.
        let mut net: BTreeMap<String, i32> = BTreeMap::new();
        let mut nodes: BTreeSet<String> = BTreeSet::new();
        for e in &es {
            for a in &e.appeared {
                *net.entry(a.clone()).or_default() += 1;
            }
            for c in &e.cleared {
                *net.entry(c.clone()).or_default() -= 1;
            }
            for o in &e.ops {
                nodes.insert(o.path().to_string());
            }
        }
        // Patches name their paths; edits made outside the graph only mark revisions.
        let marked = self
            .mem
            .mtime
            .iter()
            .enumerate()
            .filter(|&(i, &m)| m > since && self.g.nodes.get(i).is_some_and(|n| n.alive))
            .count();
        let n_changed = nodes.len().max(marked);
        let up: Vec<String> = net
            .iter()
            .filter(|x| *x.1 > 0)
            .map(|x| x.0.clone())
            .collect();
        let down: Vec<String> = net
            .iter()
            .filter(|x| *x.1 < 0)
            .map(|x| x.0.clone())
            .collect();
        let mut v = vec![format!(
            "since r{since} (now r{}): {} patches, {} nodes changed, findings +{} -{}",
            self.mem.rev,
            es.len(),
            n_changed,
            up.len(),
            down.len()
        )];
        for u in &up {
            v.push(format!("+{u}"));
        }
        for d in &down {
            v.push(format!("-{d}"));
        }
        for e in es.iter().rev() {
            v.push(format!("r{} {}", e.rev, e.text));
        }
        project::fit(
            v,
            budget,
            &format!("ask changed since r{since} budget={}", budget * 3),
        )
    }

    fn brief(&mut self, budget: usize) -> Vec<String> {
        let root = self.g.root;
        let a = self.d.agg(&self.g, root).clone();
        let mut v = vec![format!(
            "{} r{}: {} obj{}, {} uses of {} parts, FAIL {} WARN {}",
            self.g.title,
            self.mem.rev,
            a.things,
            super::derive::stems_txt(&a.stems, 4),
            a.uses,
            a.parts,
            a.fails,
            a.warns
        )];
        if self.goals.is_empty() {
            v.push("goals: none stated (world goal <text>)".into());
        } else {
            v.push(format!("goals: {}", self.goals.join("; ")));
        }
        if !a.codes.is_empty() {
            let c: Vec<String> = a.codes.iter().map(|(k, n)| format!("{k} {n}")).collect();
            v.push(format!("open: {}", c.join(", ")));
        }
        let mut fs = Vec::new();
        self.d.findings_under(&self.g, root, &mut fs);
        project::sort_findings(&self.g, &self.mem, &mut fs);
        let nf = fs.len();
        let cap = budget * 2 / 5;
        let mut used = v.iter().map(|l| estimate(l) + 1).sum::<usize>();
        let mut shown = Vec::new();
        for f in &fs {
            let l = finding_line(&self.g, f);
            let c = estimate(&l) + 1;
            if used + c > cap {
                break;
            }
            used += c;
            v.push(l);
            shown.push(f.subject);
        }
        if shown.len() < nf {
            v.push(format!(
                "...{} more findings -> ask find all where finding",
                nf - shown.len()
            ));
        }
        let recent: Vec<String> = self
            .journal
            .iter()
            .rev()
            .take(5)
            .map(|e| format!("r{} {}", e.rev, e.text))
            .collect();
        if !recent.is_empty() {
            v.push(format!("recent: {}", recent.join("; ")));
        }
        // Unusual: containers with the most warnings (anomalies), top 3.
        let mut un: Vec<(u64, String)> = Vec::new();
        for &c in &self.g.node(root).children.clone() {
            let ca = self.d.agg(&self.g, c).clone();
            if ca.warns > 0 {
                un.push((ca.warns, short(&self.g, c)));
            }
        }
        un.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
        if !un.is_empty() {
            let u: Vec<String> = un
                .iter()
                .take(3)
                .map(|(n, p)| format!("{p} WARN {n}"))
                .collect();
            v.push(format!("unusual: {}", u.join(", ")));
        }
        if !self.handles.is_empty() {
            let h: Vec<String> = self
                .handles
                .iter()
                .enumerate()
                .rev()
                .take(3)
                .map(|(k, h)| format!("@q{} {} ({} r{})", k + 1, h.sel.text, h.ids.len(), h.rev))
                .collect();
            v.push(format!("handles: {}", h.join("; ")));
        }
        v.push("next: ask outline | ask find <selector> | ask where is <path>".into());
        self.look(&shown);
        self.look(&[root]);
        project::fit(v, budget, "ask brief budget=1000")
    }

    // ----------------------------------------------------------------------------------
    // world
    // ----------------------------------------------------------------------------------

    /// Compiles and applies (or dry-runs) one statement. Returns header extra and lines.
    fn world(&mut self, st: &str, dry: bool) -> R<(String, Vec<String>)> {
        let a = args(st);
        let mut w: Vec<String> = a.words.clone();
        let budget = a
            .budget
            .unwrap_or(BUDGET_WORLD)
            .clamp(BUDGET_MIN, BUDGET_MAX);
        let mut guard = None;
        if let Some(g0) = w.first().and_then(|x| x.strip_prefix("@r")) {
            guard = Some(
                g0.parse::<u64>()
                    .map_err(|_| err("BAD_ARG", "a guard looks like @r12"))?,
            );
            w.remove(0);
        }
        let Some(verb) = w.first().cloned() else {
            return Err(err(
                "EMPTY",
                "empty patch; verbs: set move put make drop rename goal dry",
            ));
        };
        if verb == "dry" {
            let rest = w[1..].join(" ");
            let (h, mut l) = self.world(&rest, true)?;
            l.insert(0, format!("DRY{h} (nothing applied)"));
            return Ok((String::new(), l));
        }
        if verb == "goal" {
            let g = w[1..].join(" ");
            if g.is_empty() {
                return Err(err(
                    "BAD_ARG",
                    "goal <text>, e.g. `world goal every door clear`",
                ));
            }
            self.goals.push(g);
            return Ok((
                String::new(),
                vec![format!("goal {} stored", self.goals.len())],
            ));
        }
        let ops = self.compile(&verb, &w[1..])?;
        if ops.is_empty() {
            return Err(err(
                "NOTHING",
                format!(
                    "`{}` changes nothing (no thing below the target)",
                    w.join(" ")
                ),
            ));
        }
        let touched: Vec<NodeId> = ops
            .iter()
            .filter_map(|o| match o {
                Op::Copy { from, .. } => self.g.resolve(from).ok(),
                o => self.g.resolve(o.path()).ok(),
            })
            .collect();
        self.touch(&touched);
        if let Some(r0) = guard {
            let moved: Vec<String> = touched
                .iter()
                .filter(|&&t| self.mem.mtime.get(t.ix()).copied().unwrap_or(0) > r0)
                .map(|&t| short(&self.g, t))
                .collect();
            if !moved.is_empty() {
                let mut l = vec![format!(
                    "ERR STALE {} changed since r{r0}; nothing applied. Re-read, then resend with @r{}",
                    moved.join(", "),
                    self.mem.rev
                )];
                l.extend(self.changed_since(r0, budget / 2));
                return Ok((String::new(), l));
            }
        }
        let t0 = Instant::now();
        let c0 = self.d.counters;
        let _ = self.d.take_stale();
        let mut undos: Vec<Undo> = Vec::new();
        let mut ids = Vec::new();
        for op in &ops {
            match journal::apply(&mut self.g, &mut self.d, op) {
                Ok((u, id)) => {
                    undos.push(u);
                    ids.push(id);
                }
                Err(e) => {
                    for u in undos.into_iter().rev() {
                        journal::undo(&mut self.g, &mut self.d, u);
                    }
                    self.d.refresh(&self.g, self.g.root);
                    let _ = self.d.take_stale();
                    return Err(err("REFUSED", format!("{e}; nothing applied")));
                }
            }
        }
        let stale = self.d.take_stale();
        let before: Vec<GFinding> = stale
            .iter()
            .flat_map(|&x| self.d.peek_findings(&self.g, x))
            .collect();
        self.d.refresh(&self.g, self.g.root);
        let after: Vec<GFinding> = stale
            .iter()
            .filter(|&&x| self.g.node(x).alive)
            .flat_map(|&x| self.d.findings_of(&self.g, x))
            .collect();
        let dc = self.d.counters.since(&c0);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        let key = |f: &GFinding| (f.code, f.subject, f.other);
        let bk: BTreeSet<_> = before.iter().map(key).collect();
        let ak: BTreeSet<_> = after.iter().map(key).collect();
        let mut appeared: Vec<&GFinding> = after.iter().filter(|f| !bk.contains(&key(f))).collect();
        let mut cleared: Vec<&GFinding> = before.iter().filter(|f| !ak.contains(&key(f))).collect();
        appeared.dedup_by_key(|f| key(f));
        cleared.dedup_by_key(|f| key(f));
        let sev = |f: &GFinding| {
            if f.sev == Severity::Fail {
                "FAIL"
            } else {
                "WARN"
            }
        };
        let mut lines = Vec::new();
        for f in &appeared {
            lines.push(format!("+{}", finding_line(&self.g, f)));
        }
        for f in &cleared {
            let subj = if self.g.node(f.subject).alive {
                short(&self.g, f.subject)
            } else {
                self.g.node(f.subject).name.clone()
            };
            lines.push(format!("-{} {} {subj}", sev(f), f.code));
        }
        let what = summarize(&verb, &ops);
        let header = format!(
            " {what} recomputed {} nodes ({} local, {} group, {} agg) in {} ms",
            dc.total(),
            dc.local,
            dc.group,
            dc.agg,
            f2(ms)
        );
        let app: Vec<String> = appeared
            .iter()
            .map(|f| format!("{} {} {}", sev(f), f.code, short(&self.g, f.subject)))
            .collect();
        let clr: Vec<String> = cleared
            .iter()
            .map(|f| {
                let subj = if self.g.node(f.subject).alive {
                    short(&self.g, f.subject)
                } else {
                    self.g.node(f.subject).name.clone()
                };
                format!("{} {} {subj}", sev(f), f.code)
            })
            .collect();
        if dry {
            for u in undos.into_iter().rev() {
                journal::undo(&mut self.g, &mut self.d, u);
            }
            self.d.refresh(&self.g, self.g.root);
            let _ = self.d.take_stale();
            if lines.is_empty() {
                lines.push("no finding would change".into());
            }
            let l = project::fit(lines, budget, "ask dry <statement> budget=1000");
            return Ok((header, l));
        }
        self.mem.rev += 1;
        let r = self.mem.rev;
        self.mem.grow(self.g.nodes.len());
        for &id in &ids {
            self.mem.mtime[id.ix()] = r;
            self.mem.sub_mtime[id.ix()] = r;
            for a2 in self.g.ancestors(id) {
                self.mem.sub_mtime[a2.ix()] = r;
            }
        }
        self.journal.push(Entry {
            rev: r,
            text: w.join(" "),
            ops,
            appeared: app,
            cleared: clr,
        });
        self.last_edit = Some((dc, ms));
        if lines.is_empty() {
            lines.push("ok, no finding changed".into());
        }
        let root_a = self.d.agg(&self.g, self.g.root).clone();
        lines.push(format!("world FAIL {} WARN {}", root_a.fails, root_a.warns));
        Ok((
            header,
            project::fit(lines, budget, "ask changed budget=1000"),
        ))
    }

    /// Things moved along with `id` (resting on it, transitively).
    fn carried(&mut self, id: NodeId) -> Vec<NodeId> {
        let mut out = vec![id];
        let mut k = 0;
        while k < out.len() {
            let x = out[k];
            k += 1;
            if out.len() > 10_000 {
                break;
            }
            for c in self.d.local(&self.g, x).carried.clone() {
                if !out.contains(&c) {
                    out.push(c);
                }
            }
        }
        out
    }

    fn move_ops(&mut self, targets: &[NodeId], delta: V3) -> Vec<Op> {
        let mut set: Vec<NodeId> = Vec::new();
        for &t in targets {
            if is_thing(&self.g, t) {
                for c in self.carried(t) {
                    if !set.contains(&c) {
                        set.push(c);
                    }
                }
            } else {
                for c in self.g.descendants(t) {
                    if is_thing(&self.g, c) && !set.contains(&c) {
                        set.push(c);
                    }
                }
            }
        }
        set.into_iter()
            .map(|x| {
                let mut p = self.g.node(x).params.pose;
                p.translation += delta;
                Op::SetPose {
                    path: self.g.path(x),
                    pose: pose_arr(&p),
                }
            })
            .collect()
    }

    fn up_bounds(&mut self, id: NodeId) -> R<(V3, V3)> {
        self.d.agg(&self.g, id).bounds.ok_or_else(|| {
            err(
                "NO_GEOMETRY",
                format!("{} has no geometry", short(&self.g, id)),
            )
        })
    }

    fn compile(&mut self, verb: &str, w: &[String]) -> R<Vec<Op>> {
        let rest = w.join(" ");
        match verb {
            "set" => {
                // Assignments are the trailing key=value words not preceded by where/and.
                let mut n_sel = w.len();
                while n_sel > 0
                    && w[n_sel - 1].contains('=')
                    && !(n_sel >= 2 && (w[n_sel - 2] == "where" || w[n_sel - 2] == "and"))
                {
                    n_sel -= 1;
                }
                let sel_txt = w[..n_sel].join(" ");
                if n_sel == w.len() || sel_txt.is_empty() {
                    return Err(err(
                        "BAD_ARG",
                        "set <path|selector> key=value, e.g. `world set box_7 material=steel`",
                    ));
                }
                let targets = self.targets(&sel_txt)?;
                let mut ops = Vec::new();
                for kv in &w[n_sel..] {
                    let (k, v) = kv
                        .split_once('=')
                        .ok_or_else(|| err("BAD_ARG", format!("'{kv}' is not key=value")))?;
                    for &t in &targets {
                        let path = self.g.path(t);
                        ops.push(match k {
                            "material" => Op::SetMaterial {
                                path,
                                material: (v != "auto").then(|| v.to_string()),
                            },
                            "mass" => Op::SetMass {
                                path,
                                mass: if v == "auto" {
                                    None
                                } else {
                                    Some(select::num_unit(v).ok_or_else(|| {
                                        err("BAD_ARG", format!("mass '{v}' is not a number"))
                                    })?)
                                },
                            },
                            "scale" => Op::SetScale {
                                path,
                                scale: v.parse().ok().filter(|s: &f64| *s > 0.0).ok_or_else(
                                    || {
                                        err(
                                            "BAD_ARG",
                                            format!("scale '{v}' must be a positive number"),
                                        )
                                    },
                                )?,
                            },
                            "role" => {
                                if crate::surface::session::kind_from(v).is_none() {
                                    return Err(err(
                                        "BAD_ARG",
                                        "role is static, dynamic or kinematic",
                                    ));
                                }
                                Op::SetRole {
                                    path,
                                    role: Some(v.to_string()),
                                }
                            }
                            "pos" => {
                                let p =
                                    parse_vec(v).ok_or_else(|| err("BAD_ARG", "pos=(x,y,z)"))?;
                                let mut pose = self.g.node(t).params.pose;
                                pose.translation = p;
                                Op::SetPose {
                                    path,
                                    pose: pose_arr(&pose),
                                }
                            }
                            other => Op::SetText {
                                path,
                                key: other.to_string(),
                                value: Some(v.to_string()),
                            },
                        });
                    }
                }
                Ok(ops)
            }
            "move" => {
                let i = w
                    .iter()
                    .position(|x| x == "to" || x == "by")
                    .ok_or_else(|| err("BAD_ARG", "move <sel> to (x,y,z) | by (dx,dy,dz)"))?;
                let targets = self.targets(&w[..i].join(" "))?;
                let v = parse_vec(&w[i + 1..].join(""))
                    .ok_or_else(|| err("BAD_ARG", "a vector like (1, 0, 0.5) in metres"))?;
                let delta = if w[i] == "by" {
                    v
                } else {
                    if targets.len() != 1 {
                        return Err(err(
                            "BAD_ARG",
                            "move ... to (x,y,z) takes one thing; use `by` for many",
                        ));
                    }
                    let t = targets[0];
                    if is_thing(&self.g, t) {
                        v - self.g.node(t).params.pose.translation
                    } else {
                        let (lo, hi) = self.up_bounds(t)?;
                        v - self.d.rules.from_up((lo + hi) * 0.5)
                    }
                };
                Ok(self.move_ops(&targets, delta))
            }
            "put" => {
                if w.len() != 3 || !(w[1] == "on" || w[1] == "in") {
                    return Err(err(
                        "BAD_ARG",
                        "put <path> on <path> | put <path> in <container>",
                    ));
                }
                let x = self.resolve(&w[0])?;
                let y = self.resolve(&w[2])?;
                let (xlo, xhi) = self.up_bounds(x)?;
                if w[1] == "on" {
                    let (ylo, yhi) = self.up_bounds(y)?;
                    let half = (xhi - xlo) * 0.5;
                    let c = (xlo + xhi) * 0.5;
                    let clamp = |v: f64, lo: f64, hi: f64, h: f64| {
                        if hi - lo <= 2.0 * h {
                            (lo + hi) * 0.5
                        } else {
                            v.clamp(lo + h, hi - h)
                        }
                    };
                    let over = xlo.x < yhi.x && xhi.x > ylo.x && xlo.y < yhi.y && xhi.y > ylo.y;
                    let (nx, ny) = if over {
                        (c.x, c.y)
                    } else {
                        (
                            clamp(c.x, ylo.x, yhi.x, half.x),
                            clamp(c.y, ylo.y, yhi.y, half.y),
                        )
                    };
                    let du = V3::new(nx - c.x, ny - c.y, yhi.z - xlo.z);
                    let _ = ylo;
                    let delta = self.d.rules.from_up(du);
                    Ok(self.move_ops(&[x], delta))
                } else {
                    let delta = self.free_spot(x, y, xlo, xhi)?;
                    Ok(self.move_ops(&[x], delta))
                }
            }
            "make" => {
                if w.len() < 5 || w[1] != "like" || w[3] != "at" {
                    return Err(err("BAD_ARG", "make <path> like <path> at (x,y,z)"));
                }
                let src = self.resolve(&w[2])?;
                let p = parse_vec(&w[4..].join(""))
                    .ok_or_else(|| err("BAD_ARG", "at (x,y,z) in metres"))?;
                let mut pose = self.g.node(src).params.pose;
                pose.translation = p;
                let (dir, name) = match w[0].rfind('/') {
                    Some(i) => (w[0][..i].to_string(), w[0][i + 1..].to_string()),
                    None => (
                        self.g
                            .node(src)
                            .parent
                            .map(|p| self.g.path(p))
                            .unwrap_or_default(),
                        w[0].clone(),
                    ),
                };
                let parent = self.resolve(&dir)?;
                if self.g.child(parent, &name).is_some() {
                    return Err(err(
                        "EXISTS",
                        format!(
                            "{} already has '{name}' (free: {})",
                            short(&self.g, parent),
                            self.g.free_name(parent, &name)
                        ),
                    ));
                }
                let pp = self.g.path(parent);
                Ok(vec![Op::Copy {
                    from: self.g.path(src),
                    path: if pp.is_empty() {
                        name
                    } else {
                        format!("{pp}/{name}")
                    },
                    pose: pose_arr(&pose),
                }])
            }
            "drop" => {
                let t = self.targets(&rest)?;
                // Drop subtrees once.
                let mut keep: Vec<NodeId> = Vec::new();
                for &x in &t {
                    if !t.iter().any(|&y| y != x && self.g.contains(y, x)) {
                        keep.push(x);
                    }
                }
                Ok(keep
                    .into_iter()
                    .map(|x| Op::Remove {
                        path: self.g.path(x),
                    })
                    .collect())
            }
            "rename" => {
                if w.len() != 2 {
                    return Err(err("BAD_ARG", "rename <path> <new name>"));
                }
                let x = self.resolve(&w[0])?;
                Ok(vec![Op::Rename {
                    path: self.g.path(x),
                    name: w[1].clone(),
                }])
            }
            other => Err(err(
                "UNKNOWN_VERB",
                format!(
                    "'{other}'{}; verbs: set move put make drop rename goal dry",
                    crate::surface::names::hint(
                        other,
                        ["set", "move", "put", "make", "drop", "rename", "goal", "dry"]
                    )
                ),
            )),
        }
    }

    /// A free spot for `x` on the floor of container `room`, nearest its current place:
    /// on the static thing whose top is lowest-but-supporting, inside the room's extent,
    /// touching nothing, outside door zones. Returns the world move.
    fn free_spot(&mut self, x: NodeId, room: NodeId, xlo: V3, xhi: V3) -> R<V3> {
        let ext = self
            .d
            .group_memo(&self.g, room)
            .extent
            .or(self.d.agg(&self.g, room).bounds)
            .ok_or_else(|| {
                err(
                    "NO_GEOMETRY",
                    format!("{} has no extent", short(&self.g, room)),
                )
            })?;
        let half = (xhi - xlo) * 0.5;
        let c = (xlo + xhi) * 0.5;
        let step = 0.25;
        let (x0, x1) = (ext.0.x + half.x + 0.05, ext.1.x - half.x - 0.05);
        let (y0, y1) = (ext.0.y + half.y + 0.05, ext.1.y - half.y - 0.05);
        if x1 < x0 || y1 < y0 {
            return Err(err(
                "NO_ROOM",
                format!(
                    "{} does not fit in {}",
                    short(&self.g, x),
                    short(&self.g, room)
                ),
            ));
        }
        let tx = c.x.clamp(x0, x1);
        let ty = c.y.clamp(y0, y1);
        // Candidates on a grid through the target, plus the extent's edges.
        let axis = |t: f64, lo: f64, hi: f64| -> Vec<f64> {
            let mut v = vec![t, lo, hi];
            for k in 1..=200 {
                let a = t - step * k as f64;
                let b = t + step * k as f64;
                if a >= lo {
                    v.push(a);
                }
                if b <= hi {
                    v.push(b);
                }
                if a < lo && b > hi {
                    break;
                }
            }
            v
        };
        let mut cands = Vec::new();
        for (i, px) in axis(tx, x0, x1).into_iter().enumerate() {
            for (j, py) in axis(ty, y0, y1).into_iter().enumerate() {
                cands.push(((px - tx).powi(2) + (py - ty).powi(2), i, j, px, py));
            }
        }
        cands.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)).then(a.2.cmp(&b.2)));
        let carried = self.carried(x);
        let w = self.d.rules.door_clear;
        // Surfaces its peers (same stem, same container) rest on; else floor level.
        let st = super::store::stem(&self.g.node(x).name).to_string();
        let mut surfaces: BTreeSet<NodeId> = BTreeSet::new();
        for k in self.g.descendants(room) {
            if k != x
                && is_thing(&self.g, k)
                && super::store::stem(&self.g.node(k).name) == st
                && !carried.contains(&k)
            {
                for sp in self.d.local(&self.g, k).supports.clone() {
                    if !carried.contains(&sp) && sp != x {
                        surfaces.insert(sp);
                    }
                }
            }
        }
        for (_, _, _, px, py) in cands.into_iter().take(4000) {
            // Support: the highest top at floor level under the footprint.
            let top = if surfaces.is_empty() {
                ext.0.z + 0.5
            } else {
                ext.1.z
            };
            let flo = V3::new(px - half.x + 0.01, py - half.y + 0.01, ext.0.z - 0.5);
            let fhi = V3::new(px + half.x - 0.01, py + half.y - 0.01, top);
            let mut best: Option<(V3, V3)> = None;
            for k in self.d.in_box(flo, fhi) {
                if carried.contains(&k) || (!surfaces.is_empty() && !surfaces.contains(&k)) {
                    continue;
                }
                if let Some((klo, khi)) = self.d.bounds(k) {
                    if khi.z <= top && best.is_none_or(|b| khi.z > b.1.z) {
                        best = Some((klo, khi));
                    }
                }
            }
            // The whole footprint must stand on that surface (no overhang).
            let Some((klo, khi)) = best else {
                continue;
            };
            if px - half.x < klo.x - 1e-6
                || px + half.x > khi.x + 1e-6
                || py - half.y < klo.y - 1e-6
                || py + half.y > khi.y + 1e-6
            {
                continue;
            }
            let fz = khi.z;
            let lo = V3::new(px - half.x, py - half.y, fz + 0.001);
            let hi = V3::new(px + half.x, py + half.y, fz + 2.0 * half.z);
            if self.d.in_box(lo, hi).iter().any(|h| !carried.contains(h)) {
                continue;
            }
            let near = self
                .d
                .in_box(lo - V3::new(w, w, 0.0), hi + V3::new(w, w, 0.0));
            let blocked = near
                .iter()
                .any(|&k| matches!(super::store::stem(&self.g.node(k).name), "door" | "doorway"));
            if blocked {
                continue;
            }
            let du = V3::new(px - c.x, py - c.y, fz - xlo.z);
            return Ok(self.d.rules.from_up(du));
        }
        Err(err(
            "NO_ROOM",
            format!(
                "no free spot for {} in {}",
                short(&self.g, x),
                short(&self.g, room)
            ),
        ))
    }
}

fn sel_wants(sel: &Selector, f: &GFinding) -> bool {
    sel.conds.iter().any(|c| match c {
        select::Cond::Cmp { key, val, .. } if key == "finding" => f.code.eq_ignore_ascii_case(val),
        select::Cond::Flag(fl) => match fl.as_str() {
            "unsupported" => f.code == "FLOATING" || f.code == "UNSUPPORTED",
            "floating" => f.code == "FLOATING",
            "failing" => f.sev == Severity::Fail,
            "warning" => f.sev == Severity::Warn,
            _ => true,
        },
        _ => false,
    })
}

fn summarize(verb: &str, ops: &[Op]) -> String {
    let first = ops
        .first()
        .map(|o| o.path().rsplit('/').next().unwrap_or("").to_string())
        .unwrap_or_default();
    if ops.len() == 1 {
        format!("{verb} {first}")
    } else {
        format!("{verb} {first} +{} ops", ops.len().saturating_sub(1))
    }
}

/// Replays `ops` on `base` and returns `(content hash, error)`.
pub fn replay_hash(base: Graph, rules: Rules, ops: &[Op]) -> std::result::Result<u64, String> {
    let mut g = base;
    let mut d = Derived::new(&g, rules);
    journal::replay(&mut g, &mut d, ops)
}

/// Formats a number for statements (≤ 3 decimals).
pub fn n3(x: f64) -> String {
    num(x)
}

/// Formats a vector for statements.
pub fn v3s(v: V3) -> String {
    vtxt(v)
}
