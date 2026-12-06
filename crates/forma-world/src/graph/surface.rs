//! The graph surface on real sessions: routes graph statements of the `ask` tool
//! (`outline`, `tree`, `where is`, `find`, selectors, `@qN`, `changed`, `brief`, `journal`,
//! `dry`) to a [`GraphSession`] mirrored from the session's ingested world.
//!
//! * Routing: a text whose first word is a graph verb or a selector source and is **not**
//!   followed by `(` is a graph statement; everything else (`where(mug)`, `mass(cup)`) stays
//!   with the existing queries, whose replies are unchanged.
//! * The mirror is rebuilt when the session revision changes (edits by `world`/`act`). The
//!   rebuild diffs own hashes by path, so nodes an edit changed get `[changed rN]`, and one
//!   journal entry records the findings that appeared and cleared (`ask changed since rN`
//!   works across edits made by other tools).
//! * Light memory persists in `<session>/graph.json`: handles (selector text + revision),
//!   goals, the journal, looks and change revisions by path, own hashes by path, findings.
//! * Graph edits (`world set @q3 ...`, `world @r41 ...`) apply to generated worlds through
//!   [`GraphSession::call`]; on real sessions only `ask dry <statement>` runs them, on the
//!   mirror (the `world` tool lowers to engine overrides elsewhere; see the slice doc).

use std::collections::{BTreeMap, BTreeSet};
use std::sync::{Mutex, OnceLock};

use serde::{Deserialize, Serialize};

use super::derive::GFinding;
use super::select;
use super::session::{Entry, GraphSession, Handle};
use super::store::NodeId;
use crate::surface::reply::{Answer, Out};
use crate::surface::session::Session;

/// Words that start a graph statement on the `ask` tool.
pub const VERBS: [&str; 8] = [
    "outline", "tree", "where", "find", "changed", "brief", "journal", "dry",
];

/// True when `text` is a graph statement rather than a `query(args)` call.
pub fn is_graph_text(text: &str) -> bool {
    let t = text.trim_start();
    let end = t
        .find(|c: char| c.is_whitespace() || c == '(' || c == ';')
        .unwrap_or(t.len());
    let (w, rest) = t.split_at(end);
    if w.is_empty() || rest.starts_with('(') {
        return false;
    }
    VERBS.contains(&w) || select::is_selector_start(w)
}

/// What `<session>/graph.json` keeps between processes.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Persist {
    pub rev: u64,
    pub first_look: Option<u64>,
    pub calls: u64,
    /// `(selector text, revision, count at that revision)`.
    pub handles: Vec<(String, u64, usize)>,
    pub goals: Vec<String>,
    pub journal: Vec<Entry>,
    /// Path → revision last seen / last changed (non-zero only).
    pub seen: BTreeMap<String, u64>,
    pub mtime: BTreeMap<String, u64>,
    /// Path → own hash at `rev`.
    pub hashes: BTreeMap<String, u64>,
    /// `CODE path` of every open finding at `rev`.
    pub findings: Vec<String>,
}

struct Live {
    dir: String,
    gs: GraphSession,
}

fn live() -> &'static Mutex<Option<Live>> {
    static L: OnceLock<Mutex<Option<Live>>> = OnceLock::new();
    L.get_or_init(|| Mutex::new(None))
}

fn findings(gs: &mut GraphSession) -> Vec<String> {
    let mut v: Vec<GFinding> = Vec::new();
    let root = gs.g.root;
    gs.d.findings_under(&gs.g, root, &mut v);
    let set: BTreeSet<String> = v
        .iter()
        .map(|f| format!("{} {}", f.code, gs.g.path(f.subject)))
        .collect();
    set.into_iter().collect()
}

/// The persistable memory of a mirror.
pub fn persist(gs: &mut GraphSession) -> Persist {
    let mut p = Persist {
        rev: gs.mem.rev,
        first_look: gs.mem.first_look,
        calls: gs.mem.calls,
        handles: gs
            .handles
            .iter()
            .map(|h| (h.sel.text.clone(), h.rev, h.ids.len()))
            .collect(),
        goals: gs.goals.clone(),
        journal: gs.journal.clone(),
        findings: findings(gs),
        ..Default::default()
    };
    for (i, n) in gs.g.nodes.iter().enumerate() {
        if !n.alive {
            continue;
        }
        let id = NodeId(i as u32);
        let path = gs.g.path(id);
        p.hashes.insert(path.clone(), n.own_hash);
        if let Some(&s) = gs.mem.seen.get(i).filter(|&&s| s > 0) {
            p.seen.insert(path.clone(), s);
        }
        if let Some(&m) = gs.mem.mtime.get(i).filter(|&&m| m > 0) {
            p.mtime.insert(path, m);
        }
    }
    p
}

/// Restores memory onto a freshly built mirror at revision `rev`: nodes whose own hash
/// differs from the remembered one (or that are new) are marked changed at `rev`, and a
/// journal entry records the findings that appeared and cleared since `old.rev`.
pub fn restore(gs: &mut GraphSession, old: Persist, rev: u64) {
    let n = gs.g.nodes.len();
    gs.mem.grow(n);
    gs.mem.rev = rev;
    gs.mem.first_look = old.first_look;
    gs.mem.calls = old.calls;
    gs.goals = old.goals;
    gs.journal = old.journal;
    let known = !old.hashes.is_empty();
    let mut changed = Vec::new();
    for i in 0..n {
        let id = NodeId(i as u32);
        if !gs.g.node(id).alive {
            continue;
        }
        let path = gs.g.path(id);
        gs.mem.seen[i] = old.seen.get(&path).copied().unwrap_or(0);
        let same = old.hashes.get(&path) == Some(&gs.g.node(id).own_hash);
        gs.mem.mtime[i] = if known && !same {
            changed.push(id);
            rev
        } else {
            old.mtime.get(&path).copied().unwrap_or(0)
        };
    }
    for i in 0..n {
        let m = gs.mem.mtime[i];
        if m == 0 {
            continue;
        }
        let mut x = Some(NodeId(i as u32));
        while let Some(y) = x {
            if gs.mem.sub_mtime[y.ix()] >= m {
                break;
            }
            gs.mem.sub_mtime[y.ix()] = m;
            x = gs.g.node(y).parent;
        }
    }
    // Handles: same revision → evaluate now; older → stale until used (then re-evaluated
    // and reported as `@qN rA->rB: a -> b`). Stale handles keep their old count only.
    for (text, hrev, count) in old.handles {
        let Ok(sel) = select::parse(&text) else {
            continue;
        };
        gs.handles.push(Handle {
            sel,
            rev: hrev,
            ids: vec![NodeId(u32::MAX); count],
        });
    }
    for k in 0..gs.handles.len() {
        if gs.handles[k].rev == rev {
            gs.reeval_handle(k);
        }
    }
    if known && rev != old.rev {
        let now: BTreeSet<String> = findings(gs).into_iter().collect();
        let was: BTreeSet<String> = old.findings.into_iter().collect();
        let removed = old
            .hashes
            .keys()
            .filter(|p| gs.g.resolve(p).is_err())
            .count();
        gs.journal.push(Entry {
            rev,
            text: format!(
                "(edit outside the graph: r{} -> r{rev}, {} nodes changed{})",
                old.rev,
                changed.len(),
                if removed > 0 {
                    format!(", {removed} removed")
                } else {
                    String::new()
                }
            ),
            ops: Vec::new(),
            appeared: now.difference(&was).cloned().collect(),
            cleared: was.difference(&now).cloned().collect(),
        });
    }
}

fn path_of(s: &Session) -> std::path::PathBuf {
    s.dir.join("graph.json")
}

/// Answers a graph statement on a real session.
pub fn ask(s: &mut Session, text: &str) -> Out {
    let mut out = Out::new("ask");
    let rev = s.state.revision;
    let dir = s.dir.to_string_lossy().to_string();
    let mut slot = live()
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    let gs = match slot.take() {
        Some(l) if l.dir == dir && l.gs.mem.rev == rev => Some(l.gs),
        // Same session at a new revision: carry the live memory over.
        Some(mut l) if l.dir == dir => {
            let p = persist(&mut l.gs);
            rebuild(s, Some(p), rev, &mut out)
        }
        _ => {
            let old = std::fs::read(path_of(s))
                .ok()
                .and_then(|b| serde_json::from_slice::<Persist>(&b).ok());
            rebuild(s, old, rev, &mut out)
        }
    };
    if let Some(gs) = gs {
        finish(s, gs, text, &mut out, &mut slot, &dir);
    }
    out
}

fn rebuild(s: &mut Session, old: Option<Persist>, rev: u64, out: &mut Out) -> Option<GraphSession> {
    let ing = match s.ingested() {
        Ok(i) => i,
        Err(e) => {
            out.fail("NO_WORLD", vec![e.to_string()], serde_json::Value::Null);
            return None;
        }
    };
    let scene = if ing.info.source_kind == "script" {
        None
    } else {
        s.loaded_scene().ok()
    };
    let placements: Vec<(String, Vec<String>)> = s
        .state
        .placements
        .iter()
        .map(|p| (p.body.clone(), p.relations.clone()))
        .collect();
    let (g, rules) = super::from_world::from_ingested(&ing, scene.as_deref(), &placements);
    let mut gs = GraphSession::new(g, rules);
    gs.mem.rev = rev;
    if let Some(p) = old {
        restore(&mut gs, p, rev);
    }
    Some(gs)
}

fn finish(
    s: &mut Session,
    mut gs: GraphSession,
    text: &str,
    out: &mut Out,
    slot: &mut Option<Live>,
    dir: &str,
) {
    let r = gs.call("ask", text);
    let mut lines = r.text.lines();
    out.header = lines.next().unwrap_or_default().to_string();
    out.header_json =
        serde_json::json!({"revision": gs.mem.rev, "seed": s.seed(), "tokens": r.tokens});
    let body: Vec<String> = lines
        .map(|l| l.strip_prefix(' ').unwrap_or(l).to_string())
        .collect();
    if !body.is_empty() {
        out.answer(Answer {
            json: serde_json::json!({"graph": body}),
            lines: body,
            more: None,
        });
    }
    out.failed = !r.ok;
    if let Ok(b) = serde_json::to_vec(&persist(&mut gs)) {
        // Memory is best effort: a read-only session directory still answers.
        let _ = std::fs::write(path_of(s), b);
    }
    *slot = Some(Live {
        dir: dir.to_string(),
        gs,
    });
}
