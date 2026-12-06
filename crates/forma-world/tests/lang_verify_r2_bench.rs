//! Round 2, fresh edit benchmark (verifier's tasks and verifier's statements written from the
//! card; nothing from the builder's task generator).
//!
//! Step 1 (`r2_export_worlds`): exports the three fresh worlds (warehouse 400 seed 71,
//! factory 1000 seed 72, apartments 3000 seed 73) to target/lang_verify/r2bench/worlds/.
//! Step 2: `bench/world/lang/verify/r2_tasks.py` writes tasks.json from those exports.
//! Step 3 (`r2_run_ours`): for each task, a fresh world, the card statements of the task's
//! class sent as an agent would — a CONFIRM dry run is followed by `confirm`, an error with
//! `try:` by the fix, once — every call recorded (text sent, reply), and the world exported
//! after the task for truth.py. Output: r2bench/ours/<id>.json and r2bench/ours_calls.json.

use std::path::PathBuf;

use forma_world::graph::bench::export_json;
use forma_world::graph::gen;
use forma_world::lang::LangSession;
use serde_json::{json, Value};

fn dir() -> PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/lang_verify/r2bench")
}

const WORLDS: [(&str, usize, u64); 3] = [
    ("warehouse", 400, 71),
    ("factory", 1000, 72),
    ("apartments", 3000, 73),
];

fn world(name: &str) -> LangSession {
    let (t, n, s) = WORLDS
        .iter()
        .find(|w| format!("{}_{}_{}", w.0, w.1, w.2) == name)
        .copied()
        .expect("world");
    let w = gen::generate(t, n, s, false).expect("gen");
    LangSession::new(w.graph, w.rules)
}

#[test]
fn r2_export_worlds() {
    let d = dir().join("worlds");
    std::fs::create_dir_all(&d).expect("dir");
    for (t, n, s) in WORLDS {
        let name = format!("{t}_{n}_{s}");
        let mut w = world(&name);
        std::fs::write(
            d.join(format!("{name}.json")),
            export_json(&mut w.gs).to_string(),
        )
        .expect("w");
    }
}

fn try_of(reply: &str) -> Option<String> {
    let line = reply.lines().find(|l| l.starts_with("ERR "))?;
    let i = line.find("; try: ")?;
    let rest = &line[i + 7..];
    let end = rest.find(" (near: ").unwrap_or(rest.len());
    Some(rest[..end].trim_end_matches('…').to_string())
}

#[test]
fn r2_run_ours() {
    let p = dir().join("tasks.json");
    let Ok(src) = std::fs::read_to_string(&p) else {
        eprintln!("no tasks.json yet (run r2_tasks.py)");
        return;
    };
    let tasks: Vec<Value> = serde_json::from_str(&src).expect("json");
    let od = dir().join("ours");
    std::fs::create_dir_all(&od).expect("dir");
    let mut all = Vec::new();
    for t in &tasks {
        let mut s = world(t["world"].as_str().expect("world"));
        let mut calls: Vec<Value> = Vec::new();
        let mut ok = true;
        for stmt in t["ours"].as_array().expect("ours") {
            let text = stmt.as_str().expect("s").to_string();
            let (tool, body) = match text.strip_prefix("ask ") {
                Some(r) => ("ask", r.to_string()),
                None => ("world", text.clone()),
            };
            let r = s.call(tool, &body);
            calls.push(json!({"sent": text, "reply": r.text, "ok": r.ok}));
            if r.ok {
                continue;
            }
            if r.text.starts_with("ERR CONFIRM") {
                let c = s.call("world", "confirm");
                calls.push(json!({"sent": "confirm", "reply": c.text, "ok": c.ok}));
                ok &= c.ok;
            } else if let Some(f) = try_of(&r.text) {
                let c = s.call("world", &f);
                calls.push(json!({"sent": f, "reply": c.text, "ok": c.ok}));
                ok &= c.ok;
            } else {
                ok = false;
            }
        }
        std::fs::write(
            od.join(format!("{}.json", t["id"].as_str().expect("id"))),
            export_json(&mut s.gs).to_string(),
        )
        .expect("w");
        all.push(json!({"id": t["id"], "ok": ok, "calls": calls}));
    }
    std::fs::write(
        dir().join("ours_calls.json"),
        serde_json::to_string(&all).expect("j"),
    )
    .expect("w");
}
