//! Verifier, round 2: does any reply hide a FAILING finding behind its budget without saying
//! how many remain and giving a statement that shows them? Fresh worlds (the museum of
//! `expect_verify_r2_incremental.rs`, 30 halls, not the round-1 fixtures). Every pointer a
//! reply gives (`-> ask …`, `lines: ask …`) is followed, recursively, and what it reveals is
//! counted against the truth (the session's own expectation list / the reply's own header
//! count). Replies are dumped to `$VERIFY_OUT/budget_replies.jsonl` (if set) for tiktoken.

use std::collections::BTreeSet;

use forma_world::expect::session::ExpectSession;
use forma_world::graph::session::GraphSession;
use forma_world::graph::tokens::estimate;
use forma_world::rng::Rng;
use serde_json::{json, Value};

// The museum world and claim templates of `expect_verify_r2_incremental.rs` (copied: a test
// file cannot share code without also running the other file's tests).
#[expect(
    dead_code,
    reason = "shared with the incremental test; not every item is used here"
)]
mod museum {
    use super::*;
    fn part(path: &str, half: [f64; 3], pos: [f64; 3], mat: &str, role: &str, mass: f64) -> Value {
        json!({"path": path, "kind": "part", "box_min": [-half[0], -half[1], 0.0],
               "box_max": [half[0], half[1], 2.0 * half[2]], "position": pos,
               "material": mat, "role": role, "mass_kg": mass})
    }

    /// A museum: `halls` halls in a row, each a room with a floor, three walls and a door leaf;
    /// a row of plinths with exhibits; a vitrine (group) with a shelf and items; a mirrored pair
    /// of benches; a crate; a vase in `Display` resting on a bracket that lives in `Fixtures`.
    pub fn museum(halls: usize, seed: u64) -> Value {
        let mut r = Rng::new(seed);
        let mut n = vec![json!({"path": "Museum", "kind": "place"})];
        for h in 0..halls {
            let hp = format!("Museum/Hall-{}", h + 1);
            let x0 = h as f64 * 14.0;
            n.push(json!({"path": hp, "kind": "place"}));
            n.push(
                json!({"path": format!("{hp}/Floor"), "kind": "part", "box_min": [0.0, 0.0, -0.2],
                "box_max": [12.0, 9.0, 0.0], "position": [x0, 0.0, 0.0], "material": "stone",
                "role": "static", "mass_kg": 40000.0}),
            );
            n.push(part(
                &format!("{hp}/Wall-N"),
                [6.0, 0.06, 1.5],
                [x0 + 6.0, 9.0, 0.0],
                "plaster",
                "static",
                2000.0,
            ));
            n.push(part(
                &format!("{hp}/Wall-W"),
                [0.06, 4.5, 1.5],
                [x0, 4.5, 0.0],
                "plaster",
                "static",
                1500.0,
            ));
            n.push(part(
                &format!("{hp}/Wall-E"),
                [0.06, 4.5, 1.5],
                [x0 + 12.0, 4.5, 0.0],
                "plaster",
                "static",
                1500.0,
            ));
            n.push(part(
                &format!("{hp}/Door-1"),
                [0.45, 0.02, 1.05],
                [x0 + 6.0, 0.0, 0.0],
                "oak",
                "static",
                30.0,
            ));
            for k in 0..4 {
                let x = x0 + 2.0 + 2.5 * k as f64;
                n.push(part(
                    &format!("{hp}/Plinth-{}", k + 1),
                    [0.3, 0.3, 0.45],
                    [x, 6.0, 0.0],
                    "stone",
                    "static",
                    300.0,
                ));
                let m = 5.0 + 10.0 * r.uniform();
                n.push(part(
                    &format!("{hp}/Exhibit-{}", k + 1),
                    [0.15, 0.15, 0.2],
                    [x, 6.0, 0.9],
                    "bronze",
                    "dynamic",
                    m,
                ));
            }
            let v = format!("{hp}/Vitrine");
            n.push(json!({"path": v, "kind": "group"}));
            n.push(part(
                &format!("{v}/Base"),
                [1.0, 0.3, 0.45],
                [x0 + 6.0, 2.5, 0.0],
                "oak",
                "static",
                80.0,
            ));
            n.push(part(
                &format!("{v}/Shelf"),
                [1.0, 0.3, 0.015],
                [x0 + 6.0, 2.5, 0.9],
                "glass",
                "static",
                20.0,
            ));
            for k in 0..5 {
                n.push(part(
                    &format!("{v}/Item-{}", k + 1),
                    [0.06, 0.06, 0.1],
                    [x0 + 5.4 + 0.3 * k as f64, 2.5, 0.93],
                    "glass",
                    "dynamic",
                    0.4,
                ));
            }
            n.push(part(
                &format!("{hp}/Bench-A"),
                [0.8, 0.2, 0.22],
                [x0 + 3.0, 4.0, 0.0],
                "oak",
                "dynamic",
                25.0,
            ));
            n.push(part(
                &format!("{hp}/Bench-B"),
                [0.8, 0.2, 0.22],
                [x0 + 9.0, 4.0, 0.0],
                "oak",
                "dynamic",
                25.0,
            ));
            n.push(part(
                &format!("{hp}/Crate"),
                [0.4, 0.3, 0.3],
                [x0 + 10.5, 1.5, 0.0],
                "pine",
                "dynamic",
                20.0,
            ));
            n.push(json!({"path": format!("{hp}/Fixtures"), "kind": "group"}));
            n.push(part(
                &format!("{hp}/Fixtures/Bracket"),
                [0.2, 0.15, 0.015],
                [x0 + 1.0, 8.7, 1.4],
                "steel",
                "static",
                3.0,
            ));
            n.push(json!({"path": format!("{hp}/Display"), "kind": "group"}));
            n.push(part(
                &format!("{hp}/Display/Vase"),
                [0.08, 0.08, 0.15],
                [x0 + 1.0, 8.7, 1.43],
                "porcelain",
                "dynamic",
                1.5,
            ));
            n.push(part(
                &format!("{hp}/Display/Relic-{}", h + 1),
                [0.05, 0.05, 0.05],
                [x0 + 1.2, 8.7, 1.43],
                "gold",
                "dynamic",
                2.0,
            ));
        }
        json!({"schema": "forma.graph-export/1", "title": "museum", "units": "m, kg",
               "gravity": [0, 0, -9.80665],
               "rules": {"reach_m": 2.0, "door_clear_m": 0.9, "contact_tol_m": 0.002, "penetration_tol_m": 0.001},
               "nodes": n})
    }

    /// Claim templates; {H} = a hall path, {R} = that hall's relic short name.
    pub const TEMPLATES: [&str; 24] = [
        "{H}/Vitrine/Item-* on {H}/Vitrine/Shelf",
        "{H}/Vitrine/Shelf supports {H}/Vitrine/Item-2",
        "{H}/Exhibit-* clear",
        "{H}/Exhibit-1 clear of {H}/Plinth-2",
        "gap {H}/Bench-A to {H}/Bench-B >= 1m",
        "{H}/Crate mass <= 50kg",
        "{H}/Exhibit-* mass <= 30kg",
        "{H}/Vitrine unchanged",
        "{H}/Vitrine/Item-* spaced 0.3m",
        "{H}/Crate fits through {H}/Door-1",
        "{H}/Bench-A same as {H}/Bench-B",
        "{H}/Exhibit-1 stable under 2kg",
        "{H}/Crate size <= (1,1,1)",
        "{H}/Display/Vase on {H}/Fixtures/Bracket",
        "{H}/Vitrine/Item-* top <= 1.5m",
        "{H}/Vitrine uniform material",
        "{H}/Door-1 doorway clear",
        "{H}/Vitrine has 5 Items",
        "{R} mass <= 5kg",
        // Selector subjects.
        "things in {H}/Display where floating clear",
        "things in {H} where material=glass mass <= 1kg",
        "things in {H}/Vitrine where z > 1m top <= 1.6m",
        "things in {H} where mass > 100kg clear",
        "things where mass > 1000kg clear",
    ];

    fn frozen(claim: &str) -> bool {
        claim.contains(" unchanged") || claim.contains(" symmetric")
    }

    pub struct Rig {
        pub s: ExpectSession,
        pub w: Value,
        pub halls: usize,
    }

    pub fn rig(halls: usize, seed: u64, k: usize) -> Rig {
        let w = museum(halls, seed);
        let (g, rules) = forma_world::query::import::from_export(&w).expect("import");
        let base = g.clone();
        let mut s = ExpectSession::new(GraphSession::new(g, rules), Some(base));
        for h in 0..k.min(halls) {
            for t in TEMPLATES {
                let c = t
                    .replace("{H}", &format!("Museum/Hall-{}", h + 1))
                    .replace("{R}", &format!("Relic-{}", h + 1));
                if c.starts_with("things where") && h > 0 {
                    continue;
                }
                let r = s.call("world", &format!("expect {c}"));
                assert!(!r.text.contains("ERR"), "{c}: {}", r.text);
            }
        }
        Rig { s, w, halls }
    }
}

fn dump(kind: &str, q: &str, budget: usize, text: &str) {
    if let Ok(dir) = std::env::var("VERIFY_OUT") {
        use std::io::Write;
        let _ = std::fs::create_dir_all(&dir);
        if let Ok(mut f) = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(format!("{dir}/budget_replies.jsonl"))
        {
            let _ = writeln!(
                f,
                "{}",
                serde_json::json!({"kind": kind, "q": q, "budget": budget, "est": estimate(text), "reply": text})
            );
        }
    }
}

/// Statements a reply points to (`-> ask X`, `lines: ask X`).
fn pointers(text: &str) -> Vec<String> {
    let mut v = Vec::new();
    for l in text.lines() {
        for key in ["-> ask ", "lines: ask "] {
            if let Some(k) = l.find(key) {
                let rest = &l[k + key.len()..];
                let st = rest.split(')').next().unwrap_or(rest).trim();
                if !st.is_empty() {
                    v.push(st.to_string());
                }
            }
        }
    }
    v
}

/// The reply and every page reachable through its pointers (depth ≤ 12).
fn reach(s: &mut ExpectSession, first: &str) -> (String, usize, Vec<String>) {
    let mut all = first.to_string();
    let mut hops = 0;
    let mut seen = BTreeSet::new();
    let mut todo = pointers(first);
    let mut followed = Vec::new();
    while let Some(p) = todo.pop() {
        if hops >= 12 || !seen.insert(p.clone()) {
            continue;
        }
        hops += 1;
        let r = s.call("ask", &p);
        dump("follow", &p, 0, &r.text);
        followed.push(format!("ask {p} -> {} lines", r.text.lines().count()));
        todo.extend(pointers(&r.text));
        all.push('\n');
        all.push_str(&r.text);
    }
    (all, hops, followed)
}

/// Failing expectation ids named with FAIL in a text (`FAIL e12`, `also FAIL e3, e7`).
fn fail_ids(text: &str) -> BTreeSet<usize> {
    let mut out = BTreeSet::new();
    for l in text.lines() {
        // `eN …: FAIL …` (an expectation listing)
        if let Some(n) = l
            .split_whitespace()
            .next()
            .and_then(|w| w.strip_prefix('e'))
            .and_then(|n| n.parse::<usize>().ok())
        {
            if l.contains(": FAIL") {
                out.insert(n);
                continue;
            }
        }
        let Some(k) = l.find("FAIL e") else { continue };
        // every eN after the FAIL word on this line (lists: `also FAIL e3, e7`)
        for w in l[k..].split([' ', ',', ';', '(']) {
            if let Some(n) = w.strip_prefix('e').and_then(|n| n.parse::<usize>().ok()) {
                out.insert(n);
                if !l.contains("also") {
                    break;
                }
            }
        }
    }
    out
}

fn big_museum() -> museum::Rig {
    museum::rig(30, 77, 30)
}

fn failing(s: &ExpectSession) -> BTreeSet<usize> {
    s.ex.list
        .iter()
        .enumerate()
        .filter(|(_, e)| e.alive && e.outcome.holds == Some(false))
        .map(|(i, _)| i + 1)
        .collect()
}

/// One patch makes 30 expectations fail (every hall's crate 60 kg against `mass <= 50kg`). At each budget the
/// reply plus the pages its pointers reach must name every new FAIL.
#[test]
fn r2_patch_reply_new_fails_all_reachable() {
    let mut bad = Vec::new();
    for b in [40usize, 80, 150, 0, 600] {
        let mut rig = big_museum();
        let before = failing(&rig.s);
        let st = if b == 0 {
            "set things in Museum where stem=Crate mass=60kg".to_string()
        } else {
            format!("set things in Museum where stem=Crate mass=60kg budget={b}")
        };
        let r = rig.s.call("world", &st);
        dump("patch", &st, b, &r.text);
        let new: BTreeSet<usize> = failing(&rig.s).difference(&before).copied().collect();
        let (all, hops, followed) = reach(&mut rig.s, &r.text);
        let seen = fail_ids(&all);
        let missing: Vec<usize> = new.difference(&seen).copied().collect();
        println!(
            "budget {b}: {} new FAIL, reply est {} tokens, {} named in reply, {} after {hops} pointer hops {followed:?}; missing {}",
            new.len(),
            estimate(&r.text),
            fail_ids(&r.text).intersection(&new).count(),
            seen.intersection(&new).count(),
            missing.len()
        );
        if !missing.is_empty() {
            bad.push(format!(
                "budget {b}: {} of {} new FAILs not reachable from the reply:\n{}",
                missing.len(),
                new.len(),
                r.text
            ));
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n---\n"));
}

/// The same with the patch split over several statements in one call.
#[test]
fn r2_multi_statement_patch_new_fails_all_reachable() {
    let mut bad = Vec::new();
    for b in [60usize, 0] {
        let mut rig = big_museum();
        let before = failing(&rig.s);
        let mut st: Vec<String> = (1..=6)
            .map(|h| format!("set things in Museum/Hall-{h} where stem=Crate mass=60kg"))
            .collect();
        st.push("move Museum/Hall-7/Crate by (0,0,3)".into());
        let mut text = st.join("; ");
        if b > 0 {
            text.push_str(&format!(" budget={b}"));
        }
        let r = rig.s.call("world", &text);
        dump("patch_multi", &text, b, &r.text);
        let new: BTreeSet<usize> = failing(&rig.s).difference(&before).copied().collect();
        let (all, hops, _) = reach(&mut rig.s, &r.text);
        let missing: Vec<usize> = new.difference(&fail_ids(&all)).copied().collect();
        println!(
            "multi budget {b}: {} new FAIL, reply est {}, reachable after {hops} hops: {}, missing {}",
            new.len(),
            estimate(&r.text),
            new.len() - missing.len(),
            missing.len()
        );
        if !missing.is_empty() {
            bad.push(format!(
                "budget {b}: missing {missing:?} of {}:\n{}",
                new.len(),
                r.text
            ));
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n---\n"));
}

/// `ask expects failing` and `ask brief` at small budgets with 30+ failing expectations: the
/// failing ones must all be reachable from the reply.
#[test]
fn r2_expects_and_brief_cut_reachable() {
    let mut bad = Vec::new();
    for q in [
        "expects failing budget=40",
        "expects failing budget=120",
        "expects failing",
        "brief budget=60",
        "brief budget=200",
        "brief",
    ] {
        let mut rig = big_museum();
        rig.s
            .call("world", "set things in Museum where stem=Crate mass=60kg");
        let fail = failing(&rig.s);
        let r = rig.s.call("ask", q);
        dump("ask", q, 0, &r.text);
        let (all, hops, followed) = reach(&mut rig.s, &r.text);
        let seen = fail_ids(&all);
        let missing: Vec<usize> = fail.difference(&seen).copied().collect();
        let says_count = r.text.contains(&format!("{} FAIL", fail.len()))
            || r.text.contains(&format!("FAIL {}", fail.len()));
        println!(
            "`ask {q}`: {} failing; reply est {}; named {}; reachable {} after {hops} hops {followed:?}; states the count: {says_count}",
            fail.len(),
            estimate(&r.text),
            fail_ids(&r.text).intersection(&fail).count(),
            seen.intersection(&fail).count()
        );
        if !missing.is_empty() {
            bad.push(format!(
                "`ask {q}`: {} of {} failing expectations not reachable:\n{}",
                missing.len(),
                fail.len(),
                r.text
            ));
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n---\n"));
}

/// Set questions, propose, agg, top: when cut, the lines reachable through the pointers must
/// reach the count the header states.
#[test]
fn r2_set_question_cuts_reachable() {
    let mut rig = big_museum();
    // Plant many outliers and rated supports on a fresh world.
    for h in 1..=30 {
        rig.s.call(
            "world",
            &format!("set Museum/Hall-{h}/Exhibit-2 scale=1000; set Museum/Hall-{h}/Vitrine/Shelf capacity_kg=0.5"),
        );
    }
    let mut bad = Vec::new();
    for (q, header_n, line_pat) in [
        ("outliers budget=200", "outliers: ", " conf "),
        ("outliers budget=4000", "outliers: ", " conf "),
        ("loads budget=100", "loads: ", " OVER"),
        ("entry budget=60", "entry: ", " cannot "),
        ("propose n=200 budget=300", " candidates", " expect "),
        (
            "top 60 things in Museum by mass budget=80",
            "top 60",
            "Hall-",
        ),
        (
            "agg max mass of things in Museum by parent budget=60",
            "group(s)",
            "(n=",
        ),
    ] {
        let r = rig.s.call("ask", q);
        dump("set", q, 0, &r.text);
        let stated: Option<usize> = r.text.lines().find(|l| l.contains(header_n)).and_then(|l| {
            l.split(|c: char| !c.is_ascii_digit())
                .find(|w| !w.is_empty())
                .and_then(|w| w.parse().ok())
        });
        let shown = r.text.lines().filter(|l| l.contains(line_pat)).count();
        let (all, hops, followed) = reach(&mut rig.s, &r.text);
        let mut lines: BTreeSet<&str> = BTreeSet::new();
        for l in all.lines().filter(|l| l.contains(line_pat)) {
            lines.insert(l.trim());
        }
        let cut = r.text.contains("more lines") || r.text.contains("more truth");
        println!(
            "`ask {q}`: header count {stated:?}; shown {shown}; reachable {} after {hops} hops {followed:?}; marked cut: {cut}; est {}",
            lines.len(),
            estimate(&r.text)
        );
        if let Some(n) = stated {
            // `agg` lists 12 groups and says `... K more groups (top N)`: adding `top N`
            // shows them (checked by hand), so a count and a handle are given.
            let hinted = all.contains("more groups (top ");
            if lines.len() < n && n > 0 && !hinted {
                bad.push(format!(
                    "`ask {q}`: header says {n}, {} reachable (marked cut: {cut})\n{}",
                    lines.len(),
                    r.text.lines().take(4).collect::<Vec<_>>().join("\n")
                ));
            }
        }
    }
    assert!(bad.is_empty(), "{}", bad.join("\n---\n"));
}

/// A reply fits the budget its statement states (engine estimator). A patch with 30 truth
/// changes at `budget=40 / 80 / 150` answers in ~138 / 161 / 201 estimated tokens; two
/// statements at `budget=60` in 445; the pages of a cut `propose` exceed their own budget.
#[test]
fn r2_replies_fit_their_stated_budget() {
    let mut over = Vec::new();
    for b in [40usize, 80, 150] {
        let mut rig = big_museum();
        let st = format!("set things in Museum where stem=Crate mass=60kg budget={b}");
        let r = rig.s.call("world", &st);
        if estimate(&r.text) > b {
            over.push(format!("`{st}`: {} > {b}", estimate(&r.text)));
        }
    }
    let mut rig = big_museum();
    let r = rig.s.call(
        "world",
        "set things in Museum/Hall-1 where stem=Crate mass=60kg; move Museum/Hall-2/Crate by (0,0,3) budget=60",
    );
    if estimate(&r.text) > 60 {
        over.push(format!("two statements, budget=60: {}", estimate(&r.text)));
    }
    let r = rig.s.call("ask", "propose n=200 budget=300");
    for p in pointers(&r.text) {
        let b: usize = p
            .rsplit("budget=")
            .next()
            .and_then(|x| x.trim().parse().ok())
            .unwrap_or(1000);
        let r2 = rig.s.call("ask", &p);
        if estimate(&r2.text) > b {
            over.push(format!("`ask {p}`: {} > {b}", estimate(&r2.text)));
        }
    }
    assert!(over.is_empty(), "{}", over.join("\n"));
}
