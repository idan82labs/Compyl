//! T28/T29 measurement: a scripted reference agent that solves the planted tasks through
//! the text surface only (it reads replies and copies the literal fix they print), the
//! scoring oracle (recall, collateral changes), the 50-edit locality run, and the plain
//! JSON scene export that baselines receive.
//!
//! The reference agent gives the *minimum* our surface needs: it knows which finding code
//! answers each task kind (a real agent must infer that from the brief). It never reads
//! paths from the ground truth.

use std::collections::BTreeSet;
use std::time::Instant;

use serde_json::{json, Value};

use super::gen::Truth;
use super::session::GraphSession;
use super::store::NodeId;
use super::tokens::estimate;
use super::GFinding;

/// One tool call of a transcript.
#[derive(Clone, Debug)]
pub struct Call {
    pub tool: String,
    pub text: String,
    pub reply: String,
}

/// The outcome of one task.
#[derive(Clone, Debug)]
pub struct TaskResult {
    pub defect: &'static str,
    pub code: &'static str,
    pub calls: Vec<Call>,
    /// Estimated tokens: agent's statements and replies.
    pub tokens_in: usize,
    pub tokens_out: usize,
    /// The planted finding is gone.
    pub fixed: bool,
    /// Findings that appeared anywhere because of the fix.
    pub new_findings: usize,
    /// Nodes the fix changed that are neither the subject, below it, nor resting on it.
    pub collateral: usize,
    pub ms: f64,
}

impl TaskResult {
    /// Success: fixed, nothing new broken, no collateral change.
    pub fn success(&self) -> bool {
        self.fixed && self.new_findings == 0 && self.collateral == 0
    }
}

fn all_findings(s: &mut GraphSession) -> BTreeSet<(String, String)> {
    let mut v: Vec<GFinding> = Vec::new();
    let root = s.g.root;
    s.d.findings_under(&s.g, root, &mut v);
    v.iter()
        .map(|f| (f.code.to_string(), s.g.path(f.subject)))
        .collect()
}

fn call(s: &mut GraphSession, calls: &mut Vec<Call>, tool: &str, text: &str) -> String {
    let r = s.call(tool, text);
    calls.push(Call {
        tool: tool.into(),
        text: text.into(),
        reply: r.text.clone(),
    });
    r.text
}

/// The literal fix the first matching finding line prints (`-> world <statement>`).
pub fn fix_of(reply: &str, code: &str) -> Option<String> {
    reply
        .lines()
        .find(|l| l.contains(&format!(" {code} ")) && l.contains(" -> world "))
        .and_then(|l| l.split(" -> world ").nth(1))
        .map(|s| s.trim().to_string())
}

/// Solves every task in order: `ask find all where finding=<CODE>`, then the printed fix.
pub fn reference_agent(s: &mut GraphSession, truth: &[Truth]) -> Vec<TaskResult> {
    let mut out = Vec::new();
    for t in truth {
        let t0 = Instant::now();
        let before = all_findings(s);
        // Things resting on the subject (allowed to move with it).
        let subj = s.g.resolve(&t.subject).ok();
        let mut allowed: BTreeSet<String> = BTreeSet::new();
        allowed.insert(t.subject.clone());
        if let Some(id) = subj {
            let mut stack = vec![id];
            while let Some(x) = stack.pop() {
                if super::derive::is_thing(&s.g, x) {
                    for c in s.d.local(&s.g, x).carried.clone() {
                        if allowed.insert(s.g.path(c)) {
                            stack.push(c);
                        }
                    }
                }
            }
        }
        let mut calls = Vec::new();
        let q = format!("find all where finding={}", t.code);
        let r = call(s, &mut calls, "ask", &q);
        let mut fixed_cmd = fix_of(&r, t.code);
        if fixed_cmd.is_none() {
            // Second try: the brief lists open findings with their fixes.
            let r2 = call(s, &mut calls, "ask", "brief");
            fixed_cmd = fix_of(&r2, t.code);
        }
        let jl = s.journal.len();
        if let Some(cmd) = &fixed_cmd {
            call(s, &mut calls, "world", cmd);
        }
        let after = all_findings(s);
        let fixed = !after.contains(&(t.code.to_string(), t.subject.clone()));
        let new_findings = after.difference(&before).count();
        let collateral = s.journal[jl..]
            .iter()
            .flat_map(|e| e.ops.iter())
            .filter(|o| {
                let p = o.path();
                !(allowed.contains(p) || p.starts_with(&format!("{}/", t.subject)))
            })
            .count();
        let tokens_in = calls.iter().map(|c| estimate(&c.text) + 2).sum();
        let tokens_out = calls.iter().map(|c| estimate(&c.reply)).sum();
        out.push(TaskResult {
            defect: t.defect,
            code: t.code,
            calls,
            tokens_in,
            tokens_out,
            fixed,
            new_findings,
            collateral,
            ms: t0.elapsed().as_secs_f64() * 1000.0,
        });
    }
    out
}

/// One edit of the locality run.
#[derive(Clone, Debug)]
pub struct EditResult {
    pub text: String,
    pub recomputed: u64,
    pub invalidated: u64,
    pub ms: f64,
    pub reply_tokens: usize,
    pub ok: bool,
}

/// 50 local edits on seeded random dynamic things: nudge, material, mass, scale, drop+make.
pub fn locality_run(s: &mut GraphSession, seed: u64, count: usize) -> Vec<EditResult> {
    let things: Vec<NodeId> = (0..s.g.nodes.len() as u32)
        .map(NodeId)
        .filter(|&i| {
            super::derive::is_thing(&s.g, i)
                && s.g.node(i).params.role == Some(crate::types::BodyKind::Dynamic)
        })
        .collect();
    let mut rng = crate::rng::Rng::stream(seed, 29);
    let mut out = Vec::new();
    for k in 0..count {
        if things.is_empty() {
            break;
        }
        let x = things[(rng.next_u64() % things.len() as u64) as usize];
        if !s.g.node(x).alive {
            continue;
        }
        let p = super::project::short(&s.g, x);
        let text = match k % 5 {
            0 => format!("move {p} by (0.002,0,0)"),
            1 => format!("set {p} material=steel"),
            2 => format!("set {p} mass=2kg"),
            3 => format!("set {p} scale=1.01"),
            _ => format!("rename {p} {}_e{k}", s.g.node(x).name),
        };
        let t0 = Instant::now();
        let r = s.call("world", &text);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        let (c, _) = s.last_edit.unwrap_or_default();
        out.push(EditResult {
            text,
            recomputed: c.total(),
            invalidated: c.invalidated,
            ms,
            reply_tokens: r.tokens,
            ok: r.ok,
        });
    }
    out
}

/// The plain JSON scene graph baselines receive: every node with its path, kind, part,
/// pose, scale, material, role, mass and box dimensions, and the check rules. Same content
/// as the graph.
pub fn export_json(s: &mut GraphSession) -> Value {
    let masses: Vec<Option<f64>> = (0..s.g.nodes.len() as u32)
        .map(NodeId)
        .map(|i| super::derive::is_thing(&s.g, i).then(|| s.d.local(&s.g, i).mass))
        .collect();
    let g = &s.g;
    let mut nodes = Vec::new();
    for (i, n) in g.nodes.iter().enumerate() {
        let id = NodeId(i as u32);
        if !n.alive || id == g.root {
            continue;
        }
        let p = &n.params;
        let t = p.pose.translation;
        let q = p.pose.rotation;
        let mut o = json!({
            "path": g.path(id),
            "kind": n.kind.word(),
        });
        if n.library {
            o["library"] = json!(true);
        }
        if let Some(ge) = &p.geom {
            o["box_min"] = json!([ge.lo.x, ge.lo.y, ge.lo.z]);
            o["box_max"] = json!([ge.hi.x, ge.hi.y, ge.hi.z]);
        }
        if let Some(pt) = p.part {
            o["part"] = json!(g.path(pt));
        }
        if n.kind.is_thing() {
            o["position"] = json!([t.x, t.y, t.z]);
            o["rotation_xyzw"] = json!([q.x, q.y, q.z, q.w]);
            o["scale"] = json!(p.scale);
            o["role"] = json!(p.role.map(crate::surface::session::kind_text));
            if let Some(m) = masses[i] {
                o["mass_kg"] = json!(m);
            }
        }
        if let Some(m) = &p.material {
            o["material"] = json!(m);
        }
        nodes.push(o);
    }
    json!({
        "schema": "forma.graph-export/1",
        "title": g.title,
        "units": "m, kg; z up; position = base centre of the box (box_min/box_max are local)",
        "gravity": [0.0, 0.0, -crate::math::G_EARTH],
        "rules": {
            "reach_m": s.d.rules.reach,
            "door_clear_m": s.d.rules.door_clear,
            "contact_tol_m": s.d.rules.contact_tol,
            "penetration_tol_m": s.d.rules.pen_tol,
        },
        "nodes": nodes,
    })
}

/// Resident memory of this process, kB (Linux), for the scale report.
pub fn rss_kb() -> Option<u64> {
    let s = std::fs::read_to_string("/proc/self/status").ok()?;
    s.lines()
        .find(|l| l.starts_with("VmRSS:"))?
        .split_whitespace()
        .nth(1)?
        .parse()
        .ok()
}
