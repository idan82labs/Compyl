//! Text is a projection: `outline`, `tree`, `where is`, finding lines — every view has a
//! depth and a token budget it never exceeds, ordered by salience, with every cut stated
//! and the literal statement that expands it.
//!
//! **Salience** of a node (higher first; ties keep the graph's original order):
//!
//! | flag | weight | definition |
//! |---|---|---|
//! | changed | 8 | something in its subtree changed after the agent last saw this node (or, never seen, after the agent's first look) — [`Salience::changed`] |
//! | violated | 4 | its subtree has an open FAIL finding |
//! | anomalous | 2 | its subtree has an open WARN finding (outliers: scale, material, pattern gap, symmetry, place) |
//! | touched | 1 | the agent named it in one of its last 5 calls — [`Salience::touched`] |
//!
//! Uniform things (same stem, same geometry, same material, no flags) in one container
//! collapse into one run line with a count and ranges.

use std::collections::{BTreeMap, HashMap};

use super::derive::{f2, is_thing, mass_txt, Derived, GFinding};
use super::store::{Graph, NodeId};
use super::tokens::estimate;
use crate::math::V3;
use crate::types::Severity;

/// What the projection needs to know about the agent's attention.
pub trait Salience {
    /// Revision of the latest change below `id` that the agent has not seen.
    fn changed(&self, id: NodeId) -> Option<u64>;
    /// Named by the agent recently.
    fn touched(&self, id: NodeId) -> bool;
}

/// No memory: nothing is changed or touched.
pub struct NoSalience;

impl Salience for NoSalience {
    fn changed(&self, _: NodeId) -> Option<u64> {
        None
    }
    fn touched(&self, _: NodeId) -> bool {
        false
    }
}

/// Options of `outline` / `tree`.
#[derive(Clone, Copy, Debug)]
pub struct Opts {
    pub depth: usize,
    /// Tokens for everything this view prints (the caller's header excluded).
    pub budget: usize,
    /// Print dimensions on every line (otherwise only on salient things).
    pub dims: bool,
    /// `tree`: name, kind and count only; no finding section.
    pub compact: bool,
}

/// The salience score of a node.
pub fn score(g: &Graph, d: &mut Derived, s: &dyn Salience, id: NodeId) -> u32 {
    let a = d.agg(g, id);
    let mut k = 0;
    if a.fails > 0 {
        k += 4;
    }
    if a.warns > 0 {
        k += 2;
    }
    if s.changed(id).is_some() {
        k += 8;
    }
    if s.touched(id) {
        k += 1;
    }
    k
}

/// Shortest unique path suffix of a node (`bay_3/box_7`), which resolves back to it.
pub fn short(g: &Graph, id: NodeId) -> String {
    if id == g.root {
        return g.title.clone();
    }
    let node = g.node(id);
    let same = g.named(&node.name);
    if same.len() <= 1 {
        return node.name.clone();
    }
    // Walk up one level at a time, keeping only the namesakes whose ancestors so far carry
    // the same names (their paths end with the same suffix). No path strings are built, so
    // the cost is (namesakes × levels), not (namesakes × path length × levels).
    let mut rivals: Vec<NodeId> = same
        .iter()
        .copied()
        .filter(|&x| x != id && g.node(x).alive)
        .collect();
    let mut segs: Vec<&str> = vec![&node.name];
    let mut me = id;
    while !rivals.is_empty() {
        let Some(p) = g.node(me).parent.filter(|&p| p != g.root) else {
            return g.path(id);
        };
        let pname = g.node(p).name.as_str();
        segs.push(pname);
        rivals = rivals
            .into_iter()
            .filter_map(|x| {
                g.node(x)
                    .parent
                    .filter(|&q| q != g.root && g.node(q).name == pname)
            })
            .collect();
        me = p;
    }
    segs.reverse();
    segs.join("/")
}

/// Replaces full paths in a text with short ones.
pub fn shorten(g: &Graph, text: &str, ids: &[NodeId]) -> String {
    let mut t = text.to_string();
    let mut v: Vec<(String, String)> = ids
        .iter()
        .map(|&i| (g.path(i), short(g, i)))
        .filter(|(f, s)| !f.is_empty() && f != s)
        .collect();
    v.sort_by_key(|x| std::cmp::Reverse(x.0.len()));
    for (f, s) in v {
        t = t.replace(&f, &s);
    }
    t
}

/// One finding line: `FAIL FLOATING box_7: 0.15 m above deck_2 -> world put box_7 on deck_2`.
/// A `~` after the message marks an estimate.
pub fn finding_line(g: &Graph, f: &GFinding) -> String {
    let sev = match f.sev {
        Severity::Fail => "FAIL",
        Severity::Warn => "WARN",
        Severity::Pass => "PASS",
    };
    let mut ids = vec![f.subject];
    ids.extend(f.other);
    ids.extend(g.ancestors(f.subject));
    let msg = shorten(g, &f.msg, &ids);
    let est = if f.estimated { " ~" } else { "" };
    let mut s = format!("{sev} {} {}: {msg}{est}", f.code, short(g, f.subject));
    if let Some(fx) = &f.fix {
        s.push_str(&format!(" -> world {}", shorten(g, fx, &ids)));
    }
    s
}

pub fn dims_txt(lo: V3, hi: V3) -> String {
    let d = hi - lo;
    format!("{}x{}x{}m", f2(d.x), f2(d.y), f2(d.z))
}

/// Header of a view: `label kind N obj, U uses of P parts, T tris, M kg, WxDxH m, FAIL a WARN b`.
pub fn header(g: &Graph, d: &mut Derived, id: NodeId) -> String {
    let a = d.agg(g, id).clone();
    let n = g.node(id);
    let mut s = format!("{} {}", short(g, id), n.kind.word());
    if a.things > 0 {
        s.push_str(&format!(
            " {} obj, {} uses of {} parts, {} tris, {}kg",
            a.things,
            a.uses,
            a.parts,
            a.tris,
            mass_txt(a.mass, a.mass_est)
        ));
    }
    if let Some((lo, hi)) = a.bounds {
        s.push_str(&format!(", {}", dims_txt(lo, hi)));
    }
    s.push_str(&format!(", FAIL {} WARN {}", a.fails, a.warns));
    s
}

#[derive(Clone, Debug)]
struct Entry {
    /// Node, or the first node of a run.
    id: NodeId,
    run: Vec<NodeId>,
    depth: usize,
    parent: Option<usize>,
    score: u32,
    text: String,
    cost: usize,
    /// Container whose children are listed below this entry.
    expandable: bool,
}

type RunKey = (String, u64, String);

fn run_key(g: &Graph, d: &mut Derived, id: NodeId) -> Option<RunKey> {
    if !is_thing(g, id) {
        return None;
    }
    let n = g.node(id);
    let a = d.agg(g, id);
    if a.fails + a.warns > 0 {
        return None;
    }
    Some((
        super::store::stem(&n.name).to_string(),
        g.geom(id).map_or(0, |x| x.hash) ^ n.params.scale.to_bits(),
        n.params.material.clone().unwrap_or_default(),
    ))
}

fn run_text(g: &Graph, d: &mut Derived, run: &[NodeId]) -> String {
    let first = &g.node(run[0]).name;
    let last = &g.node(run[run.len() - 1]).name;
    let n = g.node(run[0]);
    let what = match n.params.part {
        Some(p) => format!("use of {}", g.node(p).name),
        None => n.kind.word().to_string(),
    };
    let m = d.agg(g, run[0]).clone();
    let mut lo = V3::splat(f64::INFINITY);
    let mut hi = V3::splat(f64::NEG_INFINITY);
    for &x in run {
        let p = d.rules.to_up(g.node(x).params.pose.translation);
        lo = lo.min(p);
        hi = hi.max(p);
    }
    let mut span = Vec::new();
    for (ax, nm) in [(0, "x"), (1, "y"), (2, "z")] {
        if hi[ax] - lo[ax] > 1e-3 {
            span.push(format!("{nm} {}..{}", f2(lo[ax]), f2(hi[ax])));
        }
    }
    format!(
        "{first}..{last} {} x {what}{} {}kg each{}",
        run.len(),
        n.params
            .material
            .as_ref()
            .map(|m| format!(" {m}"))
            .unwrap_or_default(),
        mass_txt(m.mass, m.mass_est),
        if span.is_empty() {
            String::new()
        } else {
            format!(" {}", span.join(" "))
        }
    )
}

/// Children of a container as display groups (singletons and uniform runs of ≥ 3), most
/// salient first, then original order.
fn groups(g: &Graph, d: &mut Derived, s: &dyn Salience, id: NodeId) -> Vec<(u32, Vec<NodeId>)> {
    let kids: Vec<NodeId> = g
        .node(id)
        .children
        .iter()
        .copied()
        .filter(|&c| !g.node(c).library)
        .collect();
    let mut out: Vec<(u32, usize, Vec<NodeId>)> = Vec::new();
    let mut runs: HashMap<RunKey, usize> = HashMap::new();
    for (k, c) in kids.into_iter().enumerate() {
        let sc = score(g, d, s, c);
        let key = if sc == 0 { run_key(g, d, c) } else { None };
        match key {
            Some(key) => {
                if let Some(&i) = runs.get(&key) {
                    out[i].2.push(c);
                } else {
                    runs.insert(key, out.len());
                    out.push((0, k, vec![c]));
                }
            }
            None => out.push((sc, k, vec![c])),
        }
    }
    let mut flat: Vec<(u32, usize, Vec<NodeId>)> = Vec::new();
    for (sc, k, v) in out {
        if v.len() == 2 {
            for x in v {
                flat.push((sc, k, vec![x]));
            }
        } else {
            flat.push((sc, k, v));
        }
    }
    flat.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
    flat.into_iter().map(|(s, _, v)| (s, v)).collect()
}

fn mark(s: &dyn Salience, id: NodeId) -> String {
    match s.changed(id) {
        Some(r) => format!(" [changed r{r}]"),
        None => String::new(),
    }
}

fn node_text(g: &Graph, d: &mut Derived, s: &dyn Salience, id: NodeId, o: &Opts) -> String {
    let mut t = if o.compact {
        let a = d.agg(g, id).clone();
        let n = g.node(id);
        let mut t = format!("{} {}", n.name, n.kind.word());
        if !is_thing(g, id) && a.things > 0 {
            t.push_str(&format!(" {} obj", a.things));
        }
        if a.fails + a.warns > 0 {
            t.push_str(&format!(" FAIL {} WARN {}", a.fails, a.warns));
        }
        t
    } else {
        d.line(g, id)
    };
    let salient = s.changed(id).is_some() || d.agg(g, id).fails > 0;
    if o.dims || (salient && is_thing(g, id)) {
        if let Some((lo, hi)) = d.agg(g, id).bounds {
            t.push_str(&format!(" {}", dims_txt(lo, hi)));
            if is_thing(g, id) {
                let c = d.rules.from_up((lo + hi) * 0.5);
                t.push_str(&format!(" at {}", super::derive::vtxt(c)));
            }
        }
    }
    t.push_str(&mark(s, id));
    t
}

/// The cut line of a container: `...12 more (beam 8, box 4) -> ask outline rack_3 depth=1 budget=400`.
fn cut_line(
    g: &Graph,
    d: &mut Derived,
    parent: NodeId,
    hidden: &[NodeId],
    indent: usize,
    hint: usize,
) -> String {
    let mut st: BTreeMap<String, u64> = BTreeMap::new();
    for &h in hidden {
        if is_thing(g, h) {
            *st.entry(super::store::stem(&g.node(h).name).to_string())
                .or_default() += 1;
        } else {
            let a = d.agg(g, h).things;
            *st.entry(super::store::stem(&g.node(h).name).to_string())
                .or_default() += a.max(1);
        }
    }
    format!(
        "{}...{} more{} -> ask outline {} depth=1 budget={hint}",
        "  ".repeat(indent),
        hidden.len(),
        super::derive::stems_txt(&st, 3),
        short(g, parent),
    )
}

/// The outline of `id`: finding section (unless compact) and the collapsed tree, within
/// `o.budget` tokens. Returns the lines and the nodes shown (for the agent's look memory).
pub fn outline(
    g: &Graph,
    d: &mut Derived,
    s: &dyn Salience,
    id: NodeId,
    o: &Opts,
) -> (Vec<String>, Vec<NodeId>) {
    let mut lines: Vec<String> = Vec::new();
    let mut shown = vec![id];
    let mut used = 0usize;
    let cost = |l: &str| estimate(l) + 1;
    // 1. Findings (≤ 40 % of the budget): FAIL first, then changed, then graph order.
    if !o.compact {
        let mut fs = Vec::new();
        d.findings_under(g, id, &mut fs);
        sort_findings(g, s, &mut fs);
        let cap = o.budget * 2 / 5;
        let total = fs.len();
        let more = |k: usize| {
            format!(
                "...{} more findings -> ask find {} where finding",
                total - k,
                if id == g.root {
                    "all".to_string()
                } else {
                    format!("{}//*", short(g, id))
                }
            )
        };
        let mut k = 0;
        for f in &fs {
            let l = finding_line(g, f);
            let c = cost(&l);
            let reserve = if k + 1 < total { cost(&more(k + 1)) } else { 0 };
            if used + c + reserve > cap {
                break;
            }
            used += c;
            lines.push(l);
            shown.push(f.subject);
            k += 1;
        }
        if k < total {
            let l = more(k);
            let c = cost(&l);
            if used + c <= o.budget {
                used += c;
                lines.push(l);
            }
        }
    }
    // 2. Collapsed tree.
    let mut entries: Vec<Entry> = Vec::new();
    let mut frontier: Vec<(NodeId, Option<usize>, usize)> = vec![(id, None, 0)];
    let mut fi = 0;
    while fi < frontier.len() {
        let (pid, pe, depth) = frontier[fi];
        fi += 1;
        if depth >= o.depth || is_thing(g, pid) {
            continue;
        }
        for (sc, run) in groups(g, d, s, pid) {
            let text = if run.len() > 1 {
                run_text(g, d, &run)
            } else {
                node_text(g, d, s, run[0], o)
            };
            let text = format!("{}{}", "  ".repeat(depth), text);
            let c = cost(&text);
            let expandable = run.len() == 1 && !g.node(run[0]).children.is_empty();
            entries.push(Entry {
                id: run[0],
                run: run.clone(),
                depth: depth + 1,
                parent: pe,
                score: sc,
                text,
                cost: c,
                expandable,
            });
            if expandable {
                frontier.push((run[0], Some(entries.len() - 1), depth + 1));
            }
        }
    }
    // Selection: breadth first by depth, then salience, then order.
    let mut order: Vec<usize> = (0..entries.len()).collect();
    order.sort_by(|&a, &b| {
        entries[a]
            .depth
            .cmp(&entries[b].depth)
            .then(entries[b].score.cmp(&entries[a].score))
            .then(a.cmp(&b))
    });
    let tree_budget = o.budget.saturating_sub(used);
    const CUT_RESERVE: usize = 30;
    let mut sel = vec![false; entries.len()];
    let mut spent = 0usize;
    let mut cuts = 1usize;
    for &i in &order {
        if let Some(p) = entries[i].parent {
            if !sel[p] {
                continue;
            }
        }
        let new_cut = usize::from(entries[i].expandable && entries[i].depth < o.depth);
        if spent + entries[i].cost + (cuts + new_cut) * CUT_RESERVE <= tree_budget {
            sel[i] = true;
            spent += entries[i].cost;
            cuts += new_cut;
        }
    }
    // Render and verify; drop the lowest-priority leaf entries until it fits.
    loop {
        let (tl, sh) = render_tree(g, d, id, &entries, &sel, o);
        let c: usize = tl.iter().map(|l| cost(l)).sum();
        if c + used <= o.budget {
            lines.extend(tl);
            shown.extend(sh);
            break;
        }
        let victim = order.iter().rev().copied().find(|&i| {
            sel[i]
                && !entries
                    .iter()
                    .enumerate()
                    .any(|(j, e)| sel[j] && e.parent == Some(i))
        });
        match victim {
            Some(v) => sel[v] = false,
            None => {
                // Even the bare cut line does not fit: say only what was cut, if it fits.
                let l = format!("...{} entries cut", entries.len());
                if used + cost(&l) <= o.budget {
                    lines.push(l);
                }
                break;
            }
        }
    }
    (lines, shown)
}

struct Walk<'a> {
    entries: &'a [Entry],
    sel: &'a [bool],
    kids: HashMap<Option<usize>, Vec<usize>>,
    out: Vec<String>,
    shown: Vec<NodeId>,
    hint: usize,
}

impl Walk<'_> {
    fn walk(&mut self, g: &Graph, d: &mut Derived, at: Option<usize>, node: NodeId, indent: usize) {
        let Some(ch) = self.kids.get(&at).cloned() else {
            return;
        };
        let mut hidden = Vec::new();
        for i in ch {
            if self.sel[i] {
                self.out.push(self.entries[i].text.clone());
                self.shown.extend(self.entries[i].run.iter().copied());
                self.walk(g, d, Some(i), self.entries[i].id, indent + 1);
            } else {
                hidden.extend(self.entries[i].run.iter().copied());
            }
        }
        if !hidden.is_empty() {
            let l = cut_line(g, d, node, &hidden, indent, self.hint);
            self.out.push(l);
        }
    }
}

fn render_tree(
    g: &Graph,
    d: &mut Derived,
    id: NodeId,
    entries: &[Entry],
    sel: &[bool],
    o: &Opts,
) -> (Vec<String>, Vec<NodeId>) {
    let mut kids: HashMap<Option<usize>, Vec<usize>> = HashMap::new();
    for (i, e) in entries.iter().enumerate() {
        kids.entry(e.parent).or_default().push(i);
    }
    let mut w = Walk {
        entries,
        sel,
        kids,
        out: Vec::new(),
        shown: Vec::new(),
        hint: o.budget.max(400),
    };
    w.walk(g, d, None, id, 0);
    (w.out, w.shown)
}

/// FAIL before WARN, changed first, then graph order.
pub fn sort_findings(g: &Graph, s: &dyn Salience, fs: &mut [GFinding]) {
    fs.sort_by_cached_key(|f| {
        (
            std::cmp::Reverse(f.sev),
            s.changed(f.subject).is_none(),
            g.order_key(f.subject),
            f.code,
        )
    });
}

/// `where is X`: path, summary, position, size, container, supports, findings.
pub fn where_is(
    g: &Graph,
    d: &mut Derived,
    s: &dyn Salience,
    id: NodeId,
    budget: usize,
) -> Vec<String> {
    let mut v = vec![format!("{} = {}", short(g, id), g.label(id))];
    v.push(format!("{}{}", d.line(g, id), mark(s, id)));
    if let Some((lo, hi)) = d.agg(g, id).bounds {
        let c = d.rules.from_up((lo + hi) * 0.5);
        let bot = d
            .rules
            .from_up(V3::new((lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5, lo.z));
        v.push(format!(
            "at {} base {} size {}",
            super::derive::vtxt(c),
            super::derive::vtxt(bot),
            dims_txt(lo, hi)
        ));
    }
    if let Some(p) = g.node(id).parent {
        v.push(format!("in {} ({})", short(g, p), g.node(p).kind.word()));
    }
    if is_thing(g, id) {
        let l = d.local(g, id).clone();
        if !l.supports.is_empty() {
            let names: Vec<String> = l.supports.iter().take(4).map(|&x| short(g, x)).collect();
            v.push(format!("on {}", names.join(", ")));
        }
        if !l.carried.is_empty() {
            let names: Vec<String> = l.carried.iter().take(4).map(|&x| short(g, x)).collect();
            v.push(format!(
                "carries {}{}",
                names.join(", "),
                if l.carried.len() > 4 {
                    format!(" +{}", l.carried.len() - 4)
                } else {
                    String::new()
                }
            ));
        }
    }
    let mut fs = d.findings_of(g, id);
    sort_findings(g, s, &mut fs);
    for f in fs {
        v.push(finding_line(g, &f));
    }
    fit(
        v,
        budget,
        &format!("ask where is {} budget={}", short(g, id), budget * 2),
    )
}

/// Keeps leading lines within `budget` tokens; a cut ends with the stated remainder and the
/// statement that shows it.
pub fn fit(lines: Vec<String>, budget: usize, more: &str) -> Vec<String> {
    let total = lines.len();
    fit_total(lines, total, budget, more)
}

/// [`fit`] for the first rows of `total` (the rest were not rendered).
pub fn fit_total(lines: Vec<String>, total: usize, budget: usize, more: &str) -> Vec<String> {
    let given = lines.len();
    let mut out = Vec::new();
    let mut used = 0;
    for (k, l) in lines.into_iter().enumerate() {
        let c = estimate(&l) + 1;
        let tail = if k + 1 < total { 8 + estimate(more) } else { 0 };
        if used + c + tail > budget {
            let rest = format!("...{} more lines -> {more}", total - k);
            if used + estimate(&rest) < budget {
                out.push(rest);
            }
            return out;
        }
        used += c;
        out.push(l);
    }
    if given < total {
        let rest = format!("...{} more lines -> {more}", total - given);
        while !out.is_empty() && used + estimate(&rest) + 1 > budget {
            if let Some(l) = out.pop() {
                used -= estimate(&l) + 1;
            }
        }
        let rest = format!("...{} more lines -> {more}", total - out.len());
        if used + estimate(&rest) < budget {
            out.push(rest);
        }
    }
    out
}
