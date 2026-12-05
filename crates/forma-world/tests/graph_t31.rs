//! T31 fixtures, "five sessions, one house": a 2,000-object house, 8 prose requirements, 40
//! scripted edits over 5 sessions. Between sessions the agent's context is gone; it resumes
//! from `ask brief` (≤ 500 tokens) and `ask changed since rN`. This test pins the fixture
//! (which requirements each session's edits break) and checks that the surface carries the
//! state: goals in the brief, the edits and their consequences in `changed`, and an
//! identical replay of the 40 edits.
//!
//! Requirements marked `None` need the `expect` track (per-container counts, relations);
//! today they are checked through the proxy selector given in the comment.

use forma_world::graph::gen::generate;
use forma_world::graph::session::{replay_hash, GraphSession};

/// (prose, the ask statement whose match count must be 0 today, or None: needs `expect`).
pub const REQUIREMENTS: [(&str, Option<&str>); 8] = [
    (
        "every doorway stays clear",
        Some("find all where finding=BLOCKED_DOOR"),
    ),
    (
        "nothing floats, tips over or hangs off an edge",
        Some("find all where unsupported"),
    ),
    ("nothing tips over", Some("find all where finding=TOPPLE")),
    (
        "no two objects pass through each other",
        Some("find all where finding=OVERLAP"),
    ),
    (
        "every lamp stays within reach of its floor",
        Some("find all where finding=UNREACHABLE"),
    ),
    (
        "things of one kind in a room share a material",
        Some("find all where finding=MATERIAL"),
    ),
    // needs expect: `expect count(stool in each kitchen) = 3`; proxy: global stool count.
    ("each kitchen keeps three stools", None),
    // needs expect: `expect book_* on wall_shelf`; proxy: no unsupported book.
    ("books stay on the living-room wall shelf", None),
];

const A: &str = "building_1/floor_1/apt_1";
const B: &str = "building_1/floor_2/apt_2";

/// The 40 edits, 8 per session (paths in the house generated with seed 31).
pub fn edits() -> Vec<Vec<String>> {
    let s = |v: &[&str]| {
        v.iter()
            .map(|x| x.replace("{A}", A).replace("{B}", B))
            .collect::<Vec<_>>()
    };
    vec![
        s(&[
            "move {A}/living/chair_1 by (0.05,0,0)",
            "set {A}/living/vase material=glass",
            "rename {A}/living/table dining_table",
            "move {A}/living/sofa by (0,-0.1,0)",
            "set {A}/bedroom/lamp_l mass=2kg",
            "move {A}/kitchen/stool_1 by (0.1,0,0)",
            "set {A}/kitchen/jar_2 material=steel",
            "move {A}/bedroom/nightstand_r by (0,0,0.4)",
        ]),
        s(&[
            "move {A}/bedroom/nightstand_r by (0,0,-0.4)",
            "set {A}/kitchen/jar_2 material=glass",
            "move {B}/living/chair_2 by (-0.05,0,0)",
            "set {B}/bedroom/bed material=oak",
            "rename {B}/kitchen/fridge fridge_big",
            "move {B}/living/book_3 by (0,0,0.3)",
            "set {B}/living/vase scale=1.05",
            "drop {B}/kitchen/stool_3",
        ]),
        s(&[
            "move {B}/living/book_3 by (0,0,-0.3)",
            "make {B}/kitchen/stool_3 like {B}/kitchen/stool_2 at (0,0,0)",
            "move {A}/living/chair_2 by (0,0.05,0)",
            "set {A}/living/chair_3 material=wood",
            "move {B}/bedroom/lamp_r by (0,0,2.5)",
            "set {B}/living/table mass=30kg",
            "move {A}/kitchen/stool_2 by (0,-0.05,0)",
            "move {A}/living/chair_4 by (-0.6,0,0)",
        ]),
        s(&[
            "move {B}/bedroom/lamp_r by (0,0,-2.5)",
            "move {A}/living/chair_4 by (0.6,0,0)",
            "set {B}/living/sofa material=leather",
            "move {B}/bedroom/nightstand_l by (0.02,0,0)",
            "rename {B}/living/vase vase_blue",
            "set {A}/bedroom/wardrobe material=oak",
            "move {A}/living/book_1 by (0,0.05,0)",
            "move {A}/kitchen/fridge by (0,-1.6,0)",
        ]),
        s(&[
            "move {A}/kitchen/fridge by (0,1.6,0)",
            "set {A}/bedroom/wardrobe material=auto",
            "move {B}/kitchen/stool_1 by (0.05,0,0)",
            "set {B}/living/chair_1 mass=6kg",
            "move {A}/bedroom/bed by (0,-0.02,0)",
            "set {B}/kitchen/jar_4 scale=1.02",
            "rename {A}/living/dining_table table",
            "move {B}/living/chair_3 by (0,0.02,0)",
        ]),
    ]
}

fn count(s: &mut GraphSession, q: &str) -> usize {
    let r = s.call("ask", &format!("{q} budget=60"));
    r.text
        .split(": ")
        .nth(1)
        .and_then(|x| x.split(" match").next())
        .and_then(|x| x.trim().parse().ok())
        .unwrap_or_else(|| panic!("`{q}`: {}", r.text))
}

/// Which requirements (by index) are broken now, with the proxies for `None`.
fn broken(s: &mut GraphSession) -> Vec<usize> {
    let mut v = Vec::new();
    for (k, (_, q)) in REQUIREMENTS.iter().enumerate() {
        let bad = match (k, q) {
            (_, Some(q)) => count(s, q) > 0,
            (6, None) => {
                count(s, "things where stem=stool") != 3 * count(s, "things where name=fridge*")
            }
            (_, None) => count(s, "things where stem=book and unsupported") > 0,
        };
        if bad {
            v.push(k + 1);
        }
    }
    v
}

fn run() -> (Vec<Vec<usize>>, Vec<usize>, u64, u64) {
    let w = generate("apartments", 2000, 31, false).expect("theme");
    let base = w.graph.clone();
    let rules = w.rules.clone();
    let mut s = GraphSession::new(w.graph, w.rules);
    let root = s.g.root;
    assert!(s.d.agg(&s.g, root).things >= 1900, "a 2,000-object house");
    assert!(broken(&mut s).is_empty(), "the house starts clean");
    for (p, _) in REQUIREMENTS {
        assert!(s.call("world", &format!("goal {p}")).ok);
    }
    let mut per_session = Vec::new();
    let mut brief_tokens = Vec::new();
    for (k, sess) in edits().iter().enumerate() {
        // Context reset: the agent sees the brief and what changed since its last session.
        let b = s.call("ask", "brief");
        brief_tokens.push(b.tokens);
        assert!(b.tokens <= 500, "{}", b.text);
        assert!(
            b.text.contains("every doorway stays clear"),
            "goals in the brief:\n{}",
            b.text
        );
        let r0 = s.rev();
        for e in sess {
            let r = s.call("world", e);
            assert!(r.ok, "session {} `{e}`:\n{}", k + 1, r.text);
        }
        let c = s.call("ask", &format!("changed since r{r0}"));
        assert!(
            c.text.contains(&format!("{} patches", sess.len())),
            "{}",
            c.text
        );
        per_session.push(broken(&mut s));
    }
    let hash = replay_hash(base, rules, &s.ops()).expect("replay");
    (per_session, brief_tokens, hash, s.g.content_hash())
}

#[test]
fn five_sessions_one_house() {
    let (per, briefs, h1, h2) = run();
    println!("broken after each session: {per:?}; brief tokens {briefs:?}");
    assert_eq!(h1, h2, "the 40 edits replay to the same world");
    let again = run();
    assert_eq!(
        (per.clone(), briefs, h1),
        (again.0, again.1, again.2),
        "deterministic"
    );
    assert_eq!(
        per,
        EXPECTED_BROKEN
            .iter()
            .map(|v| v.to_vec())
            .collect::<Vec<_>>()
    );
}

/// Requirements (1-based) the scripted edits leave broken at the end of each session: the
/// fixture's ground truth. An agent that keeps the requirements ends every session with none.
const EXPECTED_BROKEN: [&[usize]; 5] = [&[2, 6], &[2, 6, 7, 8], &[2, 4, 5, 6], &[4, 6], &[4, 6]];
