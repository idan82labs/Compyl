//! Independent verification harness for the lang track (verifier's file, not the builder's).
//!
//! Reads job files (JSON lines) from `bench/world/lang/verify/jobs/` (or the single file named
//! by `LANG_VERIFY_JOBS`) and writes one result line per job to `LANG_VERIFY_OUT` (default
//! `target/lang_verify/<jobfile>.out.jsonl`). The analysis (real tokenizer, classification)
//! is done by the Python scripts beside the jobs. This test only fails if the harness itself
//! cannot run; the verdicts are computed from its output.
//!
//! A job: `{"id": "...", "world": "apt150" | "empty" | "agent", "pre": ["stmt", ...],
//! "text": "...", "tool": "world", "intended": "..." (optional)}`.
//! For each job the harness builds a fresh world, applies `pre` (must succeed), then sends
//! `text`. If the reply is an error carrying `try:`, it applies the suggestion verbatim to
//! another fresh world (as the agent would resend it), and, when `intended` is given, also
//! applies the intended statement to a fresh world, so that content hashes can be compared.

use std::path::{Path, PathBuf};

use forma_world::graph::derive::Rules;
use forma_world::graph::gen;
use forma_world::graph::store::Graph;
use forma_world::lang::LangSession;
use forma_world::math::V3;
use serde_json::{json, Value};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn agent_setup() -> Vec<String> {
    let p = root().join("bench/world/lang/verify/agent200_setup.txt");
    std::fs::read_to_string(p)
        .expect("setup file")
        .lines()
        .filter(|l| !l.trim().is_empty() && !l.trim_start().starts_with('#'))
        .map(str::to_string)
        .collect()
}

fn fresh(world: &str) -> LangSession {
    match world {
        "apt150" | "apt1000" | "apt10000" => {
            let n: usize = world[3..].parse().expect("n");
            let w = gen::generate("apartments", n, 4, false).expect("gen");
            LangSession::new(w.graph, w.rules)
        }
        "empty" | "agent" => {
            let mut s = LangSession::new(
                Graph::new("world"),
                Rules::from_gravity(V3::new(0.0, 0.0, -9.81)),
            );
            if world == "agent" {
                // The setup lines are part of the card-only corpus: a failing one is recorded
                // (see `setup_log`) and the world continues without it.
                for l in agent_setup() {
                    let _ = s.call("world", &l);
                }
            }
            s
        }
        // `apt<N>@<seed>`: the edit suite's worlds (apartments_150_21, _1000_22, _10000_23).
        other if other.starts_with("apt") && other.contains('@') => {
            let (n, seed) = other[3..].split_once('@').expect("apt<N>@<seed>");
            let w = gen::generate(
                "apartments",
                n.parse().expect("n"),
                seed.parse().expect("seed"),
                false,
            )
            .expect("gen");
            LangSession::new(w.graph, w.rules)
        }
        // `wh<N>@<seed>` / `fac<N>@<seed>`: warehouse / factory worlds (round 2).
        other if (other.starts_with("wh") || other.starts_with("fac")) && other.contains('@') => {
            let (theme, rest) = if let Some(r) = other.strip_prefix("wh") {
                ("warehouse", r)
            } else {
                ("factory", &other[3..])
            };
            let (n, seed) = rest.split_once('@').expect("<N>@<seed>");
            let w = gen::generate(
                theme,
                n.parse().expect("n"),
                seed.parse().expect("seed"),
                false,
            )
            .expect("gen");
            LangSession::new(w.graph, w.rules)
        }
        other => panic!("unknown world {other}"),
    }
}

/// Sends a text the way an agent would: `ask …` to the ask tool, anything else to `world`.
fn send(s: &mut LangSession, text: &str) -> (bool, String) {
    let t = text.trim();
    let r = if let Some(rest) = t.strip_prefix("ask ") {
        s.call("ask", rest)
    } else {
        s.call("world", text)
    };
    (r.ok, r.text)
}

/// The `try:` suggestion of the first error line, if any.
pub fn try_of(reply: &str) -> Option<String> {
    let line = reply.lines().find(|l| l.starts_with("ERR "))?;
    let i = line.find("; try: ")?;
    let rest = &line[i + 7..];
    let end = rest.find(" (near: ").unwrap_or(rest.len());
    Some(rest[..end].trim_end_matches('…').to_string())
}

/// Round 2: sends, and when the reply is a CONFIRM dry run sends `confirm` once.
/// Returns (ok, reply, confirms sent, reply of the first call).
fn send_c(s: &mut LangSession, text: &str) -> (bool, String, u32, String) {
    let (ok, t) = send(s, text);
    if !ok && t.starts_with("ERR CONFIRM") {
        let (ok2, t2) = send(s, "confirm");
        return (ok2, t2, 1, t);
    }
    (ok, t.clone(), 0, t)
}

/// Round-2 job (`"r2": true`): the broken text is sent once (a CONFIRM dry run counts as
/// stalled and is then confirmed into `confirmed_hash`); the intended statement and the
/// resent `try:` are confirmed when asked, counting the extra calls.
fn run_job_r2(j: &Value) -> Value {
    let world = j["world"].as_str().unwrap_or("apt150");
    let text = j["text"].as_str().expect("text");
    let pre: Vec<String> = j["pre"]
        .as_array()
        .map(|a| {
            a.iter()
                .filter_map(|x| x.as_str().map(str::to_string))
                .collect()
        })
        .unwrap_or_default();
    let mk = || {
        let mut s = fresh(world);
        for p in &pre {
            let (ok, t, _, _) = send_c(&mut s, p);
            assert!(ok, "pre failed: {p}\n{t}");
        }
        s
    };
    let mut s = mk();
    let h0 = s.gs.g.content_hash();
    let (ok, reply) = send(&mut s, text);
    let h1 = s.gs.g.content_hash();
    let mut out = json!({"id": j["id"], "text": text, "ok": ok, "reply": reply,
        "changed": h1 != h0, "hash": format!("{h1:016x}"), "base_hash": format!("{h0:016x}"),
        "stalled": !ok && reply.starts_with("ERR CONFIRM")});
    if !ok && reply.starts_with("ERR CONFIRM") {
        let (cok, crep) = send(&mut s, "confirm");
        out["confirmed_ok"] = json!(cok);
        out["confirmed_reply"] = json!(crep);
        out["confirmed_hash"] = json!(format!("{:016x}", s.gs.g.content_hash()));
    }
    if let Some(intended) = j["intended"].as_str() {
        let mut si = mk();
        let (iok, irep, ic, _) = send_c(&mut si, intended);
        out["intended_ok"] = json!(iok);
        out["intended_reply"] = json!(irep);
        out["intended_confirms"] = json!(ic);
        out["intended_hash"] = json!(format!("{:016x}", si.gs.g.content_hash()));
    }
    if !ok {
        if let Some(t) = try_of(&reply) {
            let mut s2 = mk();
            let (tok, trep, tc, _) = send_c(&mut s2, &t);
            out["try"] = json!(t);
            out["try_ok"] = json!(tok);
            out["try_reply"] = json!(trep);
            out["try_confirms"] = json!(tc);
            out["try_hash"] = json!(format!("{:016x}", s2.gs.g.content_hash()));
        }
        if let Some(i) = reply.find("suggest: ") {
            out["suggest"] = json!(reply[i + 9..].lines().next().unwrap_or(""));
        }
    }
    out
}

fn run_job(j: &Value) -> Value {
    if j["r2"].as_bool() == Some(true) {
        return run_job_r2(j);
    }
    let world = j["world"].as_str().unwrap_or("apt150");
    let text = j["text"].as_str().expect("text");
    let pre: Vec<String> = j["pre"]
        .as_array()
        .map(|a| {
            a.iter()
                .filter_map(|x| x.as_str().map(str::to_string))
                .collect()
        })
        .unwrap_or_default();
    let mk = || {
        let mut s = fresh(world);
        for p in &pre {
            let (ok, t) = send(&mut s, p);
            assert!(ok, "pre failed: {p}\n{t}");
        }
        s
    };
    let mut s = mk();
    let h0 = s.gs.g.content_hash();
    let rev0 = s.rev();
    let (ok, reply) = send(&mut s, text);
    let h1 = s.gs.g.content_hash();
    let mut out = json!({
        "id": j["id"], "text": text, "ok": ok, "reply": reply,
        "changed": h1 != h0, "rev_changed": s.rev() != rev0, "hash": format!("{h1:016x}"),
    });
    if let Some(intended) = j["intended"].as_str() {
        let mut si = mk();
        let (iok, irep) = send(&mut si, intended);
        out["intended_ok"] = json!(iok);
        out["intended_reply"] = json!(irep);
        out["intended_hash"] = json!(format!("{:016x}", si.gs.g.content_hash()));
    }
    if !ok {
        if let Some(t) = try_of(&reply) {
            // Multi-statement patch on one line: the agent replaces the statement the fix
            // corrects (the one sharing most words with it) unless the fix is the whole patch.
            let resend = if text.contains(';') && !t.contains(';') {
                let parts: Vec<&str> = text.split(';').collect();
                let tw: Vec<&str> = t.split_whitespace().collect();
                let best = parts
                    .iter()
                    .enumerate()
                    .max_by_key(|(_, p)| p.split_whitespace().filter(|w| tw.contains(w)).count())
                    .map(|(k, _)| k)
                    .unwrap_or(0);
                parts
                    .iter()
                    .enumerate()
                    .map(|(k, p)| {
                        if k == best {
                            t.clone()
                        } else {
                            p.trim().to_string()
                        }
                    })
                    .collect::<Vec<_>>()
                    .join("; ")
            } else {
                t.clone()
            };
            let mut s2 = mk();
            let (tok, trep) = send(&mut s2, &resend);
            out["try"] = json!(t);
            out["resend"] = json!(resend);
            out["try_ok"] = json!(tok);
            out["try_reply"] = json!(trep);
            out["try_hash"] = json!(format!("{:016x}", s2.gs.g.content_hash()));
        }
    }
    out
}

/// Applies the card-only setup in one session and records each reply.
fn setup_log(out_dir: &Path) {
    let mut s = fresh("empty");
    let mut lines = String::new();
    for l in agent_setup() {
        let (ok, t) = send(&mut s, &l);
        let mut o = json!({"id": "setup", "text": l, "ok": ok, "reply": t});
        if !ok {
            if let Some(f) = try_of(&t) {
                // Continue the setup as the agent would: resend the suggestion once.
                let (tok, trep) = send(&mut s, &f);
                o["try"] = json!(f);
                o["try_ok"] = json!(tok);
                o["try_reply"] = json!(trep);
            }
        }
        lines.push_str(&o.to_string());
        lines.push('\n');
    }
    std::fs::write(out_dir.join("setup.out.jsonl"), lines).expect("write");
}

#[test]
fn run_verify_jobs() {
    let dir = root().join("bench/world/lang/verify/jobs");
    let files: Vec<PathBuf> = match std::env::var("LANG_VERIFY_JOBS") {
        Ok(f) => vec![PathBuf::from(f)],
        Err(_) => {
            let mut v: Vec<PathBuf> = std::fs::read_dir(&dir)
                .map(|r| r.filter_map(|e| e.ok().map(|e| e.path())).collect())
                .unwrap_or_default();
            v.retain(|p| p.extension().is_some_and(|e| e == "jsonl"));
            v.sort();
            v
        }
    };
    let out_dir = std::env::var("LANG_VERIFY_OUT")
        .map(PathBuf::from)
        .unwrap_or_else(|_| root().join("target/lang_verify"));
    std::fs::create_dir_all(&out_dir).expect("out dir");
    setup_log(&out_dir);
    for f in files {
        let src = std::fs::read_to_string(&f).expect("jobs");
        let mut lines = String::new();
        let mut n = 0;
        for l in src.lines().filter(|l| !l.trim().is_empty()) {
            let j: Value = serde_json::from_str(l).expect("job json");
            let r = run_job(&j);
            lines.push_str(&r.to_string());
            lines.push('\n');
            n += 1;
        }
        let name = f.file_stem().expect("stem").to_string_lossy().to_string();
        let o = out_dir.join(format!("{name}.out.jsonl"));
        std::fs::write(&o, lines).expect("write");
        eprintln!("{n} jobs -> {}", o.display());
    }
}

/// The card-only corpus as one agent session: setup, then the 215 lines in order. Each line
/// is sent once; on an error with `try:` the suggestion is resent once (and kept if it
/// applies), as an agent following the reply would. Also records whether the text parses.
#[test]
fn agent_session_sequence() {
    let out_dir = std::env::var("LANG_VERIFY_OUT")
        .map(PathBuf::from)
        .unwrap_or_else(|_| root().join("target/lang_verify"));
    std::fs::create_dir_all(&out_dir).expect("out dir");
    let mut lines: Vec<(bool, String)> = agent_setup().into_iter().map(|l| (true, l)).collect();
    let p = root().join("bench/world/lang/verify/agent200.txt");
    for l in std::fs::read_to_string(p).expect("corpus").lines() {
        if !l.trim().is_empty() {
            lines.push((false, l.to_string()));
        }
    }
    let mut s = fresh("empty");
    let mut out = String::new();
    for (setup, l) in lines {
        let parses =
            l.trim().starts_with("ask ") || forma_world::lang::parse::parse_patch(&l).1.is_empty();
        let h0 = s.gs.g.content_hash();
        let (ok, t) = send(&mut s, &l);
        let mut o = json!({"setup": setup, "text": l, "parses": parses, "ok": ok, "reply": t,
                           "changed": s.gs.g.content_hash() != h0});
        if !ok {
            if let Some(f) = try_of(&t) {
                let (tok, trep) = send(&mut s, &f);
                o["try"] = json!(f);
                o["try_ok"] = json!(tok);
                o["try_reply"] = json!(trep);
            }
        }
        out.push_str(&o.to_string());
        out.push('\n');
    }
    std::fs::write(out_dir.join("agent_seq.out.jsonl"), out).expect("write");
}

/// Paths, kinds and key facts of the 150-thing apartments world (input to the corpus
/// generator `bench/world/lang/verify/make_corpus.py`).
#[test]
fn dump_apt150() {
    let w = std::env::var("LANG_VERIFY_DUMP").unwrap_or_else(|_| "apt150".into());
    let s = fresh(&w);
    let g = &s.gs.g;
    let mut out = String::new();
    for i in 0..g.nodes.len() as u32 {
        let id = forma_world::graph::NodeId(i);
        let n = g.node(id);
        if !n.alive {
            continue;
        }
        out.push_str(&format!(
            "{}\t{}\t{}\t{}\n",
            g.path(id),
            n.kind.word(),
            n.params.material.clone().unwrap_or_default(),
            n.library
        ));
    }
    let out_dir = root().join("target/lang_verify");
    std::fs::create_dir_all(&out_dir).expect("dir");
    std::fs::write(
        out_dir.join(format!("{}_paths.tsv", w.replace('@', "_"))),
        out,
    )
    .expect("write");
}
