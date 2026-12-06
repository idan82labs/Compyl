//! Verifier (claim 8, reply side): replies cut by their budget must say so, keep the counts
//! and give a statement that expands them. These tests demonstrate where that does not hold;
//! they are expected to FAIL on the revision under review (do not fix the engine here).

use forma_world::expect::session::ExpectSession;
use forma_world::graph::session::GraphSession;
use forma_world::graph::tokens::estimate;
use serde_json::Value;

fn session(rel: &str) -> ExpectSession {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join(rel);
    let v: Value =
        serde_json::from_str(&std::fs::read_to_string(&p).expect("world file")).expect("json");
    let (g, rules) = forma_world::query::import::from_export(&v).expect("import");
    ExpectSession::new(GraphSession::new(g, rules), None)
}

const OFFICE: &str = "../../bench/world/foreign_dev/worlds/office_1000_s21.json";
const WORKSHOP: &str = "../../bench/world/foreign_dev/worlds/workshop_1000_s22.json";

fn body(t: &str) -> Vec<String> {
    t.lines()
        .skip(1)
        .filter(|l| !l.trim().is_empty())
        .map(str::to_string)
        .collect()
}

/// A legal budget (the engine clamps to >= 24) on a question with long paths: the reply has
/// no line at all -- not the answer, not a count, not a "more" marker.
#[test]
fn small_budget_reply_is_not_silently_empty() {
    let mut s = session(WORKSHOP);
    let r = s.call(
        "ask",
        "touching site/building_1/hall/floor tol=0.05m budget=4000",
    );
    assert!(body(&r.text).len() > 1, "{}", r.text);
    let mut empty = Vec::new();
    for q in [
        "touching site/building_1/hall/floor tol=0.05m budget=40",
        "depends site/building_1/hall/floor budget=24",
        "on site/building_1/hall/floor budget=24",
    ] {
        let r = s.call("ask", q);
        println!("> {q}\n{}", r.text);
        if body(&r.text).is_empty() {
            empty.push(q);
        }
    }
    assert!(
        empty.is_empty(),
        "empty replies (finding hidden, no marker): {empty:?}"
    );
}

/// `top K` and `agg` cut by the budget keep their header but drop rows without a marker.
#[test]
fn cut_tables_say_they_are_cut() {
    let mut s = session(OFFICE);
    let mut silent = Vec::new();
    for (q, full) in [
        ("top 60 site by mass budget=64", 61usize),
        ("agg count mass of site by parent budget=100", 0),
    ] {
        let r = s.call("ask", q);
        println!("> {q}\n{}", r.text);
        let b = body(&r.text);
        let marked = b.iter().any(|l| l.contains("more"));
        let want = if full > 0 {
            full
        } else {
            body(&s.call("ask", &q.replace("budget=100", "budget=4000")).text).len()
        };
        if b.len() < want && !marked {
            silent.push((q, b.len(), want));
        }
    }
    assert!(
        silent.is_empty(),
        "rows dropped without a marker: {silent:?}"
    );
}

/// A batch of questions cut by the shared budget: the expand statement must re-ask the cut
/// question, not `ask expects` (no expectation exists in this session).
#[test]
fn batched_cut_points_to_the_cut_question() {
    let mut s = session(WORKSHOP);
    let r = s.call("ask", "outliers; attachments; loads; entry budget=160");
    println!("{}", r.text);
    assert!(r.tokens <= 160, "over budget: {}", r.tokens);
    let wrong: Vec<&str> = r
        .text
        .lines()
        .filter(|l| l.contains("more lines -> ask expects"))
        .collect();
    assert!(
        wrong.is_empty(),
        "cut batch points to `ask expects` (there are no expectations): {wrong:?}"
    );
}

/// Many expectations change truth in one patch: every change must stay visible (lines, ids,
/// or a count with a statement).
#[test]
fn many_truth_changes_in_one_patch_are_all_reported() {
    let mut s = session(OFFICE);
    let things: Vec<String> =
        s.gs.g
            .glob("site/building_1/open_plan_1/*/*/*")
            .into_iter()
            .map(|i| s.gs.g.path(i))
            .take(80)
            .collect();
    let mut n = 0;
    for t in &things {
        let r = s.call(
            "world",
            &format!("expect gap {t} to site/building_1/corridor/floor <= 60m"),
        );
        if r.text.contains("holds") {
            n += 1;
        }
    }
    assert!(n >= 30, "only {n} holding expectations");
    let r = s.call("world", "move site/building_1/open_plan_1 by (200,0,0)");
    println!("{}", r.text);
    let ids: usize = r.text.matches('e').count(); // rough; precise count below
    let _ = ids;
    let mentioned: std::collections::BTreeSet<String> = r
        .text
        .split(|c: char| !c.is_ascii_alphanumeric())
        .filter(|w| w.starts_with('e') && w[1..].chars().all(|c| c.is_ascii_digit()) && w.len() > 1)
        .map(str::to_string)
        .collect();
    // The same patch at budget=4000 in a fresh session: what the 300-token reply left out.
    let mut s2 = session(OFFICE);
    for t in &things {
        s2.call(
            "world",
            &format!("expect gap {t} to site/building_1/corridor/floor <= 60m"),
        );
    }
    let full = s2.call(
        "world",
        "move site/building_1/open_plan_1 by (200,0,0) budget=4000",
    );
    println!("--- same patch, budget=4000 (last lines):");
    for l in full
        .text
        .lines()
        .rev()
        .take(4)
        .collect::<Vec<_>>()
        .into_iter()
        .rev()
    {
        println!("{}", &l[..l.len().min(400)]);
    }
    let after = s.call("ask", "expects failing budget=4000");
    println!("{}", &after.text[..after.text.len().min(600)]);
    let failing = after.text.lines().filter(|l| l.contains("FAIL")).count();
    println!("expectations failing after the patch (ask expects failing): {failing}");
    let counted = r.text.contains("expects") || r.text.contains("also FAIL");
    println!(
        "holding before: {n}; ids named in the patch reply: {}; reply tokens {}",
        mentioned.len(),
        estimate(&r.text)
    );
    assert!(
        mentioned.len() >= n || counted,
        "{} of {n} truth changes visible and no count/handle",
        mentioned.len()
    );
}
