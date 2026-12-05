//! `act` and `tx` on a hand-written pull directory (no Blender needed): parsing, name
//! resolution with suggestions, the lint gate, determinism, the session log, checkpoints.
//!
//! Lint outcomes depend on planner quality and are REPORTING ONLY here: assertions branch on
//! whether the clip passes.

mod surface_common;

use std::path::{Path, PathBuf};

use forma_world::surface::{self, Session};
use serde_json::Value;
use surface_common::*;

fn room(name: &str) -> (PathBuf, Session) {
    let root = tmp(name);
    let (objs, rigs) = room14();
    let pull = write_pull(&root.join("scene"), &objs, &rigs, G, 24.0);
    let mut s = Session::load(&root.join("session")).expect("session");
    let r = surface::call(&mut s, "world", &format!("open {}", pull.display()));
    assert!(r.ok, "{}", r.text);
    (root, s)
}

fn first(t: &str) -> &str {
    t.lines().next().unwrap_or("")
}

fn log(dir: &Path) -> Vec<Value> {
    std::fs::read_to_string(dir.join("log.jsonl"))
        .expect("log")
        .lines()
        .map(|l| serde_json::from_str(l).expect("json"))
        .collect()
}

#[test]
fn act_plans_lints_and_gates() {
    let (_root, mut s) = room("act_gate");
    let r = surface::call(&mut s, "act", "hero: walk(to=chair) n=1");
    println!("{}", r.text);
    let h = first(&r.text);
    assert!(h.starts_with("ACT hero r1 "), "{h}");
    assert!(h.contains(" seed=0 cand 1/1  LINT "), "{h}");
    if r.json["summary"]["lint"]["fails"].as_u64() == Some(0) {
        // REPORTING ONLY: a clean clip is still not written (a manifest has no file).
        assert!(
            r.text.contains("not written: manifest sources"),
            "{}",
            r.text
        );
    } else {
        assert!(!r.ok);
        assert!(r.text.contains(" ERR LINT_FAIL "), "{}", r.text);
        assert!(
            r.text
                .contains("write it anyway: act hero: walk(to=chair) n=1 force"),
            "{}",
            r.text
        );
        assert!(r
            .text
            .contains("more candidates: act hero: walk(to=chair) n=8"));
        // Every FAIL/WARN line names a frame range.
        for l in r.text.lines().filter(|l| l.starts_with(" FAIL ")) {
            assert!(l.contains(": f"), "{l}");
        }
    }
    let f = surface::call(&mut s, "act", "hero: walk(to=chair) n=1 force");
    assert!(f.ok, "{}", f.text);
    assert!(f
        .text
        .contains("not written: manifest sources have no file to write"));
    let d = surface::call(&mut s, "act", "hero: walk(to=chair) n=1 dry");
    assert!(d.ok);
    assert!(d.text.contains("dry: nothing written"), "{}", d.text);

    // Full report of the last call.
    let rep = surface::call(&mut s, "act", "report");
    assert!(rep.ok);
    assert!(rep.text.contains("CANDIDATES"), "{}", rep.text);
    assert!(rep.text.contains("PLANNER"));

    // Log: one line per call with codes and push ids.
    let entries = log(&s.dir);
    let acts: Vec<&Value> = entries.iter().filter(|e| e["tool"] == "act").collect();
    assert_eq!(acts.len(), 4);
    assert!(acts.iter().all(|e| e["push_ids"].is_array()));
}

#[test]
fn act_names_and_parse_errors() {
    let (_root, mut s) = room("act_names");
    let cases = [
        ("hero: walk(to=chiar)", "UNKNOWN_NAME", "did you mean chair"),
        ("heor: walk(to=chair)", "UNKNOWN_NAME", "did you mean hero"),
        ("zz: walk(to=chair)", "UNKNOWN_NAME", "characters: hero"),
        (
            "mug: walk(to=chair)",
            "UNKNOWN_NAME",
            "rigid body, not a character",
        ),
        ("hero: walk(to=hero)", "UNKNOWN_NAME", "is a character"),
        ("hero walk(to=chair)", "PARSE", "example: act hero:"),
        ("hero: fly(to=chair)", "PARSE", "example: act hero:"),
        ("hero: walk(to=chair) n=99", "BAD_ARG", "1..32"),
        ("hero: walk(to=chair) variation=2", "BAD_ARG", "0..1"),
        ("hero:", "PARSE", "no actions"),
        ("props: explode()", "PARSE", "simulate(t=SECONDS)"),
    ];
    for (text, code, needle) in cases {
        let r = surface::call(&mut s, "act", text);
        assert!(!r.ok, "{text}: {}", r.text);
        assert!(
            r.text.contains(&format!("ERR {code} ")),
            "{text}: {}",
            r.text
        );
        assert!(r.text.contains(needle), "{text}: {}", r.text);
    }
    let r = surface::call(&mut s, "act", "report");
    assert!(r.text.contains("NO_REPORT"), "{}", r.text);
}

#[test]
fn act_replies_identical_across_sessions() {
    let mut texts = Vec::new();
    for k in 0..2 {
        let (_root, mut s) = room(&format!("act_det_{k}"));
        let r = surface::call(&mut s, "act", "hero: walk(to=chair) n=2 seed=5 dry");
        texts.push(r.text);
    }
    assert_eq!(texts[0], texts[1]);
    assert!(!texts[0].contains("ms"), "no wall-clock time in replies");
}

#[test]
fn act_props_simulates() {
    let (_root, mut s) = room("act_props");
    let r = surface::call(&mut s, "act", "props: simulate(t=1) dry");
    println!("{}", r.text);
    assert!(first(&r.text).starts_with("ACT props r1 1s 25f f1-f25 seed=0 moved "));
}

#[test]
fn tx_on_a_manifest_session() {
    let (_root, mut s) = room("tx_manifest");
    let l = surface::call(&mut s, "tx", "list");
    assert!(l.ok, "{}", l.text);
    assert!(first(&l.text).contains("0 changes"), "{}", l.text);
    assert!(first(&l.text).contains("file logs not read"));
    let r = surface::call(&mut s, "tx", "revert last");
    assert!(r.text.contains("ERR NOTHING_TO_REVERT"), "{}", r.text);

    let c = surface::call(&mut s, "tx", "checkpoint base");
    assert!(c.ok, "{}", c.text);
    let g0 = s.state.gravity;
    let w = surface::call(&mut s, "world", "set gravity=1.62");
    assert!(w.ok, "{}", w.text);
    assert_ne!(s.state.gravity, g0);
    let rs = surface::call(&mut s, "tx", "restore base");
    assert!(rs.ok, "{}", rs.text);
    assert_eq!(s.state.gravity, g0);
    let l = surface::call(&mut s, "tx", "list");
    assert!(l.text.contains("checkpoints: base (r1)"), "{}", l.text);
    let bad = surface::call(&mut s, "tx", "restore bsae");
    assert!(bad.text.contains("did you mean base"), "{}", bad.text);
    let bad = surface::call(&mut s, "tx", "checkpoint a/b");
    assert!(bad.text.contains("ERR BAD_ARG"), "{}", bad.text);
    let bad = surface::call(&mut s, "tx", "rvert last");
    assert!(bad.text.contains("did you mean revert"), "{}", bad.text);
}

#[test]
fn shot_without_a_blend() {
    let (_root, mut s) = room("shot_manifest");
    let st = surface::call(&mut s, "shot", "status");
    assert!(st.text.contains("ERR UNKNOWN_JOB "), "{}", st.text);
    let p = surface::call(&mut s, "shot", "preflight");
    assert!(p.text.contains("ERR NOT_AVAILABLE "), "{}", p.text);
    let e = surface::call(&mut s, "shot", "render(proof) renderer=engine");
    assert!(e.text.contains("ERR NOT_AVAILABLE "), "{}", e.text);
    let bad = surface::call(&mut s, "shot", "statsu");
    assert!(bad.text.contains("did you mean status"), "{}", bad.text);
}
