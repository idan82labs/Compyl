//! Property: every graph reply fits the budget it was given (and the verb default when none
//! was given), on seeded random worlds, random budgets, random queries and random edits.
//! The size is the stated estimator (`graph::tokens::estimate`), which is calibrated as an
//! upper bound of o200k/cl100k counts in `docs/world/graph_slice1.md`.

use forma_world::graph::gen::{generate, THEMES};
use forma_world::graph::project::short;
use forma_world::graph::session::{GraphSession, BUDGET_MAX, BUDGET_MIN};
use forma_world::graph::store::NodeId;
use forma_world::graph::tokens::estimate;
use forma_world::rng::Rng;

fn pick(rng: &mut Rng, n: usize) -> usize {
    (rng.next_u64() % n.max(1) as u64) as usize
}

fn random_node(s: &GraphSession, rng: &mut Rng) -> String {
    let alive: Vec<NodeId> = (0..s.g.nodes.len() as u32)
        .map(NodeId)
        .filter(|&i| s.g.node(i).alive && i != s.g.root)
        .collect();
    let x = alive[pick(rng, alive.len())];
    if rng.next_u64().is_multiple_of(2) {
        s.g.path(x)
    } else {
        short(&s.g, x)
    }
}

fn query(s: &GraphSession, rng: &mut Rng) -> String {
    let p = random_node(s, rng);
    let d = 1 + pick(rng, 5);
    let r = s.rev();
    match pick(rng, 14) {
        0 => "outline".into(),
        1 => format!("outline {p} depth={d}"),
        2 => format!("outline depth={d} dims"),
        3 => format!("tree depth={d}"),
        4 => format!("where is {p}"),
        5 => "find all where finding".into(),
        6 => "things where mass>5kg".into(),
        7 => format!("find things in {p} where dynamic"),
        8 => format!(
            "changed since r{}",
            r.saturating_sub(1 + pick(rng, 3) as u64)
        ),
        9 => "brief".into(),
        10 => "journal".into(),
        11 => format!("dry move {p} by (0.1,0,0)"),
        12 => "unsupported".into(),
        _ => format!("@q1 where mass>1kg; outline {p}"),
    }
}

fn edit(s: &GraphSession, rng: &mut Rng) -> String {
    let p = random_node(s, rng);
    match pick(rng, 4) {
        0 => format!("move {p} by (0.05,0,0)"),
        1 => format!("set {p} material=steel"),
        2 => format!("set {p} mass=3kg"),
        _ => format!("set {p} scale=1.02"),
    }
}

/// Explicit budgets: the reply is never larger than `clamp(budget, MIN, MAX)`.
#[test]
fn replies_never_exceed_the_budget() {
    let mut checked = 0;
    for (ti, t) in THEMES.iter().enumerate() {
        for (n, seed) in [(150, 11), (900, 12)] {
            let w = generate(t, n, seed, true).expect("theme");
            let mut s = GraphSession::new(w.graph, w.rules);
            let mut rng = Rng::stream(seed, 70 + ti as u64);
            for _ in 0..120 {
                let b = match pick(&mut rng, 4) {
                    0 => 1 + pick(&mut rng, 40),
                    1 => 40 + pick(&mut rng, 200),
                    2 => 240 + pick(&mut rng, 1000),
                    _ => 1240 + pick(&mut rng, 4000),
                };
                let (tool, text) = if pick(&mut rng, 4) == 0 {
                    ("world", edit(&s, &mut rng))
                } else {
                    ("ask", query(&s, &mut rng))
                };
                // The budget word goes on the first statement.
                let text = match text.split_once(';') {
                    Some((a, rest)) => format!("{a} budget={b};{rest}"),
                    None => format!("{text} budget={b}"),
                };
                let r = s.call(tool, &text);
                let cap = b.clamp(BUDGET_MIN, BUDGET_MAX);
                assert_eq!(r.tokens, estimate(&r.text), "{t} n={n} {tool} {text}");
                assert!(
                    r.tokens <= cap,
                    "{t} n={n} `{tool} {text}`: {} > {cap}\n{}",
                    r.tokens,
                    r.text
                );
                checked += 1;
            }
        }
    }
    assert_eq!(checked, 720);
}

/// No budget given: each verb's default holds (outline 400, where 200, find 300, brief 500).
#[test]
fn defaults_hold_without_a_budget() {
    for t in THEMES {
        let w = generate(t, 2000, 3, true).expect("theme");
        let mut s = GraphSession::new(w.graph, w.rules);
        let mut rng = Rng::stream(3, 71);
        for (text, cap) in [
            ("outline".to_string(), 400),
            ("tree depth=6".to_string(), 400),
            ("brief".to_string(), 500),
            ("find all where finding".to_string(), 300),
            ("things".to_string(), 300),
            (format!("where is {}", random_node(&s, &mut rng)), 200),
            ("journal".to_string(), 300),
        ] {
            let r = s.call("ask", &text);
            assert!(r.ok, "{t} {text}: {}", r.text);
            assert!(
                r.tokens <= cap,
                "{t} `ask {text}`: {} > {cap}\n{}",
                r.tokens,
                r.text
            );
        }
        // The literal expand statement printed by a cut is itself a valid ask.
        let r = s.call("ask", "outline budget=60");
        let expand = r
            .text
            .lines()
            .find_map(|l| l.split(" -> ask ").nth(1))
            .map(str::to_string);
        if let Some(e) = expand {
            let r2 = s.call("ask", &e);
            assert!(r2.ok, "{t} expand `{e}` failed: {}", r2.text);
        }
    }
}
