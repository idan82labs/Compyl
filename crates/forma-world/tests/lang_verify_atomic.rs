//! Verifier's atomicity property test (independent of the builder's six fixed patches).
//!
//! Random worlds (apartments, several sizes and seeds), random patches of 2–7 statements over
//! real paths (single, bulk, procedural, rename, rule, fasten, pattern), and a failure at a
//! random place: an injected failure after statement k, an unresolvable statement inserted
//! at a random index, or a statement refused at lowering. After the failure the test
//! compares FULL observable state, not only the content hash: the exported world (with
//! derived masses), revision, both journals, finding tallies per container, node-level
//! revision stamps. Then it applies the same valid follow-up patch to the failed session and
//! to a fresh session that only received a parse error, and requires identical results
//! (hash, export, reply modulo timing) — hidden state left by the failure would show here.

use std::panic::{catch_unwind, AssertUnwindSafe};

use forma_world::graph::bench::export_json;
use forma_world::graph::gen;
use forma_world::lang::LangSession;
use forma_world::rng::Rng;

fn world(n: usize, seed: u64) -> LangSession {
    let w = gen::generate("apartments", n, seed, false).expect("gen");
    LangSession::new(w.graph, w.rules)
}

#[derive(Debug, PartialEq)]
struct Snap {
    hash: u64,
    rev: u64,
    ljournal: usize,
    gjournal: usize,
    export: String,
    tallies: Vec<(String, u64, u64, u64)>,
    mtime: Vec<u64>,
    sub_mtime: Vec<u64>,
}

fn snap(s: &mut LangSession) -> Snap {
    let export = export_json(&mut s.gs).to_string();
    let mut tallies = Vec::new();
    let n = s.gs.g.nodes.len();
    for i in 0..n as u32 {
        let id = forma_world::graph::NodeId(i);
        if !s.gs.g.node(id).alive || s.gs.g.node(id).kind.is_thing() {
            continue;
        }
        let a = s.gs.d.agg(&s.gs.g, id).clone();
        tallies.push((s.gs.g.path(id), a.fails, a.warns, a.things));
    }
    let k = s.gs.mem.mtime.len().min(n);
    Snap {
        hash: s.gs.g.content_hash(),
        rev: s.rev(),
        ljournal: s.journal.len(),
        gjournal: s.gs.journal.len(),
        export,
        tallies,
        mtime: s.gs.mem.mtime[..k].to_vec(),
        sub_mtime: s.gs.mem.sub_mtime[..k.min(s.gs.mem.sub_mtime.len())].to_vec(),
    }
}

fn pick<'a>(r: &mut Rng, v: &'a [String]) -> &'a str {
    &v[(r.next_u64() % v.len() as u64) as usize]
}

struct Paths {
    things: Vec<String>,
    rooms: Vec<String>,
}

fn paths(s: &LangSession) -> Paths {
    let g = &s.gs.g;
    let mut things = Vec::new();
    let mut rooms = Vec::new();
    for i in 0..g.nodes.len() as u32 {
        let id = forma_world::graph::NodeId(i);
        let n = g.node(id);
        if !n.alive || n.library {
            continue;
        }
        let p = g.path(id);
        if !p.contains("apt_") {
            continue;
        }
        let short = p[p.find("apt_").expect("apt")..].to_string();
        if n.kind.is_thing() && !n.name.starts_with("wall") && !n.name.starts_with("door") {
            things.push(short);
        } else if short.matches('/').count() == 1 {
            rooms.push(short);
        }
    }
    Paths { things, rooms }
}

fn stmt(r: &mut Rng, p: &Paths, k: usize) -> String {
    let s = pick(r, &p.things).to_string();
    let t = pick(r, &p.things).to_string();
    let room = pick(r, &p.rooms).to_string();
    match r.next_u64() % 16 {
        0 => format!(
            "set {s} material={}",
            ["oak", "steel", "glass", "pine"][k % 4]
        ),
        1 => format!("set {s} height={}cm", 30 + (r.next_u64() % 150)),
        2 => format!("set {s} mass={}kg", 1 + (r.next_u64() % 90)),
        3 => format!("set {s} pos=({},{},0)m", r.next_u64() % 5, r.next_u64() % 5),
        4 => format!("set {s} scale=1.{}", r.next_u64() % 9),
        5 => format!("set {s} name=renamed_{k}"),
        6 => format!("put {s} beside {t}"),
        7 => format!("drop {s}"),
        8 => format!("drop things on {t}"),
        9 => format!(
            "make {room}/new_{k} : {}",
            ["table", "chair", "lamp", "crate"][k % 4]
        ),
        10 => format!("make {room}/stack_{k} : books count=3"),
        11 => format!("set things in {room} where stem=chair material=oak"),
        12 => format!("rule reach={}cm", 180 + r.next_u64() % 60),
        13 => format!("pattern {s} around {t} count=3"),
        14 => format!("put {s} on {t}"),
        _ => format!("set {s} yaw={}deg", r.next_u64() % 360),
    }
}

/// Removes wall-clock and recompute counters from a reply (they legitimately differ).
fn strip(t: &str) -> String {
    t.lines()
        .map(|l| match l.find(" · ") {
            Some(i) if l.ends_with("ms") => l[..i].to_string(),
            _ => l.to_string(),
        })
        .collect::<Vec<_>>()
        .join("\n")
}

#[test]
fn atomic_property_random_patches() {
    let mut r = Rng::new(0xa70_31c);
    let (mut trials, mut refused, mut state_diff, mut follow_diff) = (0, 0, 0, 0);
    let mut panics = 0;
    let mut notes: Vec<String> = Vec::new();
    for trial in 0..300 {
        let (n, seed) = ([150, 300][trial % 2], 1 + (trial as u64 % 7));
        let mut s = world(n, seed);
        let p = paths(&s);
        // A few valid patches first, so the journal and revisions are not empty.
        for k in 0..(trial % 3) {
            let _ = s.call("world", &stmt(&mut r, &p, 100 + k));
        }
        let pre: Vec<String> = s.journal.iter().map(|e| e.text.clone()).collect();
        let m = 2 + (r.next_u64() % 6) as usize;
        let mut st: Vec<String> = (0..m).map(|k| stmt(&mut r, &p, k)).collect();
        let mode = r.next_u64() % 3;
        match mode {
            0 => s.inject_fail = Some((r.next_u64() % m as u64) as usize),
            1 => {
                let at = (r.next_u64() % (m as u64 + 1)) as usize;
                st.insert(
                    at,
                    format!("set {}/zz_missing material=oak", pick(&mut r, &p.rooms)),
                );
            }
            _ => {
                let at = (r.next_u64() % (m as u64 + 1)) as usize;
                // EXISTS: making a node that is already there.
                st.insert(at, format!("make {} : table", pick(&mut r, &p.things)));
            }
        }
        let text = st.join("; ");
        let inject_k = s.inject_fail;
        let before = snap(&mut s);
        let res = catch_unwind(AssertUnwindSafe(|| s.call("world", &text)));
        let Ok(rep) = res else {
            panics += 1;
            notes.push(format!("PANIC on: {text}"));
            continue;
        };
        s.inject_fail = None;
        trials += 1;
        if rep.ok {
            // Mode 0 with k beyond the lowered ops, or a statement that resolved after all:
            // not a failure case.
            continue;
        }
        refused += 1;
        let after = snap(&mut s);
        if after != before {
            state_diff += 1;
            if notes.len() < 20 {
                let what = [
                    ("hash", before.hash != after.hash),
                    ("rev", before.rev != after.rev),
                    (
                        "journals",
                        before.ljournal != after.ljournal || before.gjournal != after.gjournal,
                    ),
                    ("export", before.export != after.export),
                    ("tallies", before.tallies != after.tallies),
                    (
                        "mtime",
                        before.mtime != after.mtime || before.sub_mtime != after.sub_mtime,
                    ),
                ];
                notes.push(format!(
                    "STATE DIFF {:?} (apartments n={n} seed={seed}, pre={pre:?}, inject={:?}) after refused: {text}\n   {}",
                    what.iter().filter(|w| w.1).map(|w| w.0).collect::<Vec<_>>(),
                    inject_k,
                    rep.text.lines().next().unwrap_or("")
                ));
            }
        }
        // Follow-up: the same valid patch on the failed session and on a fresh one.
        let follow = (0..2)
            .map(|k| stmt(&mut r, &p, 50 + k))
            .collect::<Vec<_>>()
            .join("; ");
        let mut f = world(n, seed);
        for t in &pre {
            assert!(f.call("world", t).ok, "replay of pre failed: {t}");
        }
        let _ = f.call("world", "set"); // a refused call, so call counters match
        let a = s.call("world", &follow);
        let b = f.call("world", &follow);
        let (sa, sb) = (snap(&mut s), snap(&mut f));
        if a.ok != b.ok
            || strip(&a.text) != strip(&b.text)
            || sa.hash != sb.hash
            || sa.export != sb.export
        {
            follow_diff += 1;
            if notes.len() < 40 {
                notes.push(format!(
                    "FOLLOW-UP DIFFERS after refused: {text}\n   follow: {follow}\n   failed-session: {}\n   fresh-session:  {}",
                    a.text.replace('\n', " | "),
                    b.text.replace('\n', " | ")
                ));
            }
        }
    }
    for n in &notes {
        println!("{n}");
    }
    println!(
        "atomic property: {trials} trials, {refused} refused patches, {state_diff} with a state difference, {follow_diff} follow-ups that differ from a fresh session, {panics} panics"
    );
    assert_eq!((state_diff, follow_diff, panics), (0, 0, 0));
}

/// Replay of the lang journal reproduces the hash for random accepted patches (independent
/// generator, includes renames and rules).
#[test]
fn replay_property_random_patches() {
    let mut r = Rng::new(0xbeef_0001);
    let mut bad = Vec::new();
    for trial in 0..40 {
        let seed = 1 + trial as u64 % 5;
        let mut s = world(150, seed);
        let p = paths(&s);
        for k in 0..25 {
            let m = 1 + (r.next_u64() % 3) as usize;
            let text = (0..m)
                .map(|j| stmt(&mut r, &p, k * 10 + j))
                .collect::<Vec<_>>()
                .join("; ");
            let _ = s.call("world", &text);
        }
        let w = gen::generate("apartments", 150, seed, false).expect("gen");
        let h = LangSession::replay(w.graph, w.rules, &s.journal);
        if h != Ok(s.gs.g.content_hash()) {
            bad.push(format!(
                "trial {trial}: replay {h:?} vs live {:x}",
                s.gs.g.content_hash()
            ));
        }
    }
    println!("replay mismatches: {} {:?}", bad.len(), bad);
    assert!(bad.is_empty());
}

/// Statements with extreme values must be refused or applied, never panic.
#[test]
fn extreme_statements_do_not_panic() {
    let texts = [
        // `scale=1e308` aborts the process (lang_verify_oom.rs) and `grid 1000 x 1000` does
        // not finish (lang_verify_bounds.rs): both kept out of this list.
        "set apt_1/living/table pos=(1e308,0,0)m",
        "set apt_1/living/table height=1e308m",
        "set apt_1/living/table height=-1m",
        "set apt_1/living/table height=0m",
        "set apt_1/living/table mass=-5kg",
        "set apt_1/living/table yaw=1e300deg",
        "make apt_1/living/b : books count=4294967295",
        "make apt_1/living/b : books count=0",
        "pattern apt_1/living/chair_1 around apt_1/living/table count=0",
        "make apt_1/living/x : box 0cm x 0cm x 0cm",
        "make apt_1/living/x : box 1e300m x 1m x 1m",
        "rule gravity=(0,0,0)m/s2",
        "rule reach=-1m",
        "fasten apt_1/living/table to apt_1/living/table with 4 x M4",
        "fasten apt_1/living/table to apt_1/living/sofa with 0 x M4",
        "put apt_1/living/table on apt_1/living/table",
        "put apt_1/living table on apt_1/living/table",
        "set apt_1/living/table width=1e-300m",
        "drop apt_1",
        "set apt_1/living/table name=",
        "set apt_1/living/table name=apt_1/kitchen/fridge",
        "set apt_1/living/table name=sofa",
    ];
    let mut panics = Vec::new();
    for t in texts {
        let mut s = world(150, 4);
        let res = catch_unwind(AssertUnwindSafe(|| s.call("world", t)));
        match res {
            Ok(r) => println!(
                "{} | {t}\n    {}",
                if r.ok { "ok " } else { "ERR" },
                r.text.lines().take(3).collect::<Vec<_>>().join(" | ")
            ),
            Err(_) => {
                println!("PANIC | {t}");
                panics.push(t);
            }
        }
    }
    assert!(panics.is_empty(), "{panics:?}");
}
