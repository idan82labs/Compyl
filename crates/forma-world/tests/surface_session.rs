//! Session and reply behaviour on a hand-written pull directory (no Blender needed).

mod surface_common;

use std::path::{Path, PathBuf};

use forma_world::bridge::sha256::sha256_hex;
use forma_world::surface::{self, approx_tokens, Session};
use serde_json::Value;
use surface_common::*;

fn table_pull(name: &str) -> (PathBuf, PathBuf) {
    let root = tmp(name);
    let (objs, rigs) = table_scene();
    let pull = write_pull(&root.join("scene"), &objs, &rigs, G, 24.0);
    (pull, root.join("session"))
}

fn session(dir: &Path) -> Session {
    Session::load(dir).expect("session")
}

fn open(s: &mut Session, pull: &Path) -> surface::Reply {
    surface::call(s, "world", &format!("open {}", pull.display()))
}

fn lines(t: &str) -> Vec<&str> {
    t.lines().collect()
}

#[test]
fn open_reports_header_and_findings() {
    let (pull, dir) = table_pull("open");
    let mut s = session(&dir);
    let r = open(&mut s, &pull);
    let l = lines(&r.text);
    assert!(r.ok, "{}", r.text);
    assert!(l[0].starts_with("WORLD r1 scene "), "{}", l[0]);
    for part in [
        "fps=24",
        "g=(0,0,-9.81)",
        "bodies=6 (static 2, dynamic 4, guessed 1)",
        "chars=1",
    ] {
        assert!(l[0].contains(part), "header lacks {part}: {}", l[0]);
    }
    assert!(l[1].starts_with(" Armature rig=mixamo"), "{}", l[1]);
    // FAIL lines come before WARN lines; every finding line carries a fix command.
    let first_warn = l.iter().position(|x| x.starts_with(" WARN")).expect("WARN");
    let last_fail = l
        .iter()
        .rposition(|x| x.starts_with(" FAIL"))
        .expect("FAIL");
    assert!(last_fail < first_warn);
    for x in l
        .iter()
        .filter(|x| x.starts_with(" FAIL") || x.starts_with(" WARN"))
    {
        assert!(x.contains(" -> "), "no fix: {x}");
    }
    assert!(r.text.contains(" WARN MASS_EST crate: open mesh: "));
    assert!(r.text.contains("-> world set crate.mass="));
    assert!(r.text.contains(" WARN ROLE_GUESSED Cube.001: "));
    // JSON carries the same content.
    let j = &r.json;
    assert_eq!(j["ok"], Value::Bool(true));
    assert_eq!(j["summary"]["revision"], 1);
    assert_eq!(j["summary"]["bodies"]["total"], 6);
    assert!(j["warns"].as_array().is_some_and(|w| w.len() == 3), "{j}");
}

#[test]
fn failing_stable_then_place_then_check_clean() {
    let (pull, dir) = table_pull("stable");
    let mut s = session(&dir);
    open(&mut s, &pull);
    let r = surface::call(&mut s, "ask", "stable()");
    let fail = r
        .text
        .lines()
        .find(|x| x.starts_with(" FAIL TOPPLES book:"))
        .unwrap_or_else(|| panic!("no TOPPLES line:\n{}", r.text));
    // 60 % of a 0.3 m book past the edge: its COM is 3 cm outside the table.
    assert!(
        fail.contains("3.0 cm outside its support on table"),
        "{fail}"
    );
    assert!(fail.contains("(move ≥3.0 cm toward -X)"), "{fail}");
    assert!(fail.ends_with("-> world place book on(table)"), "{fail}");

    let r = surface::call(&mut s, "world", "place book on(table)");
    assert!(r.ok, "{}", r.text);
    assert!(r.text.starts_with("WORLD r2\n"), "{}", r.text);
    assert!(r.text.contains(" placed book com "), "{}", r.text);
    assert!(
        r.text.contains("1/1 relations hold: on(table)"),
        "{}",
        r.text
    );

    let r = surface::call(&mut s, "world", "check");
    assert!(
        !r.text.contains(" FAIL") && !r.text.contains(" WARN"),
        "{}",
        r.text
    );
    assert!(r.text.contains("check clean"), "{}", r.text);

    // Clean static check: header plus one answer line, no findings.
    let r = surface::call(&mut s, "ask", "stable()");
    assert_eq!(r.text.lines().count(), 2, "{}", r.text);

    // The placement persists across processes.
    drop(s);
    let mut s = session(&dir);
    assert_eq!(s.state.revision, 2);
    assert_eq!(s.state.placements.len(), 1);
    let r = surface::call(&mut s, "ask", "supports(book); where(book)");
    assert!(
        r.text.contains("supports(book) rests on table"),
        "{}",
        r.text
    );
    assert!(
        r.text.contains("where(book) com (0, 0, 0.77) m"),
        "{}",
        r.text
    );
}

#[test]
fn refused_place_changes_nothing() {
    let (pull, dir) = table_pull("refused");
    let mut s = session(&dir);
    open(&mut s, &pull);
    let r = surface::call(&mut s, "world", "place crate in(mug)");
    assert!(!r.ok);
    assert!(r.text.starts_with("WORLD r1\n"), "{}", r.text);
    assert!(
        r.text
            .contains(" ERR PLACE_REFUSED crate in(mug): no pose met the hard rules"),
        "{}",
        r.text
    );
    assert!(r.text.contains("-> ask fits(crate, mug)"), "{}", r.text);
    assert_eq!(s.state.revision, 1);
    assert!(s.state.placements.is_empty());
}

#[test]
fn parse_errors_and_suggestions() {
    let (pull, dir) = table_pull("errors");
    let mut s = session(&dir);
    open(&mut s, &pull);
    let r = surface::call(&mut s, "world", "place mug on(table near(lamp)");
    assert!(!r.ok);
    let l = lines(&r.text);
    assert!(l[1].starts_with(" ERR PARSE col 20: "), "{}", r.text);
    // The caret sits under the offending token of the echoed command.
    let echo = l[2].find("world ").expect("echo") + "world ".len();
    assert_eq!(l[3].find('^'), Some(echo + 19), "{}", r.text);
    assert!(l[4].contains("example: world place "), "{}", r.text);

    let r = surface::call(&mut s, "ask", "mass(mugg)");
    assert!(
        r.text.contains("no body named 'mugg' (did you mean mug?)"),
        "{}",
        r.text
    );
    let r = surface::call(&mut s, "ask", "stabel(book)");
    assert!(r.text.contains("(did you mean stable?)"), "{}", r.text);
    let r = surface::call(&mut s, "world", "set mug.mas=2");
    assert!(r.text.contains("(did you mean mass?)"), "{}", r.text);
    let r = surface::call(&mut s, "shot", "render");
    assert!(r.text.contains("ERR NOT_AVAILABLE"), "{}", r.text);
    // None of those changed the world.
    assert_eq!(s.state.revision, 1);
}

#[test]
fn set_records_overrides_and_bumps_revision() {
    let (pull, dir) = table_pull("set");
    let mut s = session(&dir);
    open(&mut s, &pull);
    let r = surface::call(&mut s, "world", "set crate.mass=12 gravity=1.62");
    assert!(r.ok, "{}", r.text);
    assert!(r.text.starts_with("WORLD r2\n"), "{}", r.text);
    assert!(r.text.contains("set crate.mass=12 kg (was "), "{}", r.text);
    let r = surface::call(&mut s, "ask", "mass(crate); findings()");
    assert!(r.text.contains("mass(crate) 12 kg\n"), "{}", r.text);
    assert!(!r.text.contains("MASS_EST crate"), "{}", r.text);
    let r = surface::call(&mut s, "world", "set crate.mass=auto");
    assert!(r.ok, "{}", r.text);
    let r = surface::call(&mut s, "ask", "mass(crate)");
    assert!(r.text.contains("kg [estimated]"), "{}", r.text);
}

#[test]
fn deterministic_across_sessions() {
    let script = [
        ("world", "open PULL"),
        ("ask", "stable(); settle(seeds=8); drop(mug, z=1.5)"),
        ("world", "place book on(table) near(mug, 0.3)"),
        ("ask", "stable(sim, seeds=8); predict(mug, v=(1,0,0), t=1)"),
        ("world", "check"),
    ];
    let mut runs = Vec::new();
    for k in 0..2 {
        let (pull, dir) = table_pull(&format!("det{k}"));
        let mut s = session(&dir);
        let mut out = String::new();
        for (tool, text) in script {
            let text = text.replace("PULL", &pull.display().to_string());
            let r = surface::call(&mut s, tool, &text);
            out.push_str(&r.text);
            out.push_str(&r.json.to_string());
        }
        runs.push(out);
    }
    assert_eq!(runs[0], runs[1]);
}

#[test]
fn log_and_original_untouched() {
    let (pull, dir) = table_pull("log");
    let manifest = pull.join("scene.json");
    let before = sha256_hex(&std::fs::read(&manifest).expect("read"));
    let mut s = session(&dir);
    open(&mut s, &pull);
    surface::call(&mut s, "world", "place book on(table)");
    surface::call(&mut s, "ask", "nonsense(");
    assert_eq!(before, sha256_hex(&std::fs::read(&manifest).expect("read")));
    let log = std::fs::read_to_string(dir.join("log.jsonl")).expect("log");
    let rows: Vec<Value> = log
        .lines()
        .map(|l| serde_json::from_str(l).expect("json line"))
        .collect();
    assert_eq!(rows.len(), 3);
    assert_eq!(rows[1]["tool"], "world");
    assert_eq!(rows[1]["revision"], 2);
    assert_eq!(rows[2]["ok"], false);
    assert_eq!(rows[2]["codes"][0], "PARSE");
    assert!(rows[0]["duration_ms"].as_f64().is_some());
    assert!(dir.join("session.json").is_file());
}

#[test]
fn open_cost_on_fourteen_bodies() {
    let root = tmp("tokens");
    let (objs, rigs) = room14();
    let pull = write_pull(&root.join("room"), &objs, &rigs, G, 24.0);
    let mut s = session(&root.join("session"));
    let r = open(&mut s, &pull);
    let tokens = approx_tokens(&r.text);
    println!("world open, 14 bodies: {tokens} tokens\n{}", r.text);
    assert!(r.text.contains("bodies=14 "), "{}", r.text);
    assert!(
        tokens <= 350,
        "world open costs {tokens} tokens:\n{}",
        r.text
    );
}
