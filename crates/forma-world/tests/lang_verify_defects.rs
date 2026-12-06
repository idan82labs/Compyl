//! Defects found by the lang verifier, one failing test each (they fail on d5edfd8 by
//! design: each asserts the behaviour the brief or the card promises). Do not "fix" these by
//! editing the tests; fix the engine and they pass.

use forma_world::graph::derive::Rules;
use forma_world::graph::gen;
use forma_world::graph::store::Graph;
use forma_world::lang::LangSession;
use forma_world::math::V3;

fn empty() -> LangSession {
    LangSession::new(
        Graph::new("world"),
        Rules::from_gravity(V3::new(0.0, 0.0, -9.81)),
    )
}

fn apt(n: usize, seed: u64) -> LangSession {
    let w = gen::generate("apartments", n, seed, false).expect("gen");
    LangSession::new(w.graph, w.rules)
}

fn first(t: &str) -> &str {
    t.lines().next().unwrap_or("")
}

/// D1. The card: "count=N: a group of N uses, placed in a row". In a room made with the
/// card's own `make kitchen : room 5m x 4m`, any count on the floor is refused as
/// "only 0 … fit; use count<=0": the row is placed at the bottom of the room's extent (the
/// underside of its slab), so every candidate spot intersects the slab.
#[test]
fn d1_count_on_the_floor_of_a_lang_room() {
    let mut s = empty();
    assert!(s.call("world", "make kitchen : room 5m x 4m").ok);
    let r = s.call("world", "make kitchen/stools : stool count=3");
    assert!(r.ok, "{}", r.text);
}

/// D2. The card's common statements use the shortest unique suffix (`set table height=75cm`,
/// `put cup on table`). In any world built with `make`, the hidden library part `lib/table`
/// makes `table` ambiguous, and the AMBIGUOUS error carries no `try:`.
#[test]
fn d2_library_parts_make_card_suffixes_ambiguous() {
    let mut s = empty();
    assert!(s.call("world", "make kitchen : room 5m x 4m").ok);
    assert!(s.call("world", "make kitchen/table : table").ok);
    assert!(s.call("world", "make kitchen/cup : cup").ok);
    let r = s.call("world", "put cup on table");
    assert!(r.ok, "{}", r.text);
}

/// D3. A confident destructive fix: a name that does not exist is "repaired" into a
/// library part, and the suggestion, copied verbatim as the card says, deletes that part
/// (which every table in the world instantiates).
#[test]
fn d3_fix_must_not_target_library_parts() {
    let mut s = apt(150, 4);
    let r = s.call("world", "drop apt_1/kitchen/table");
    assert!(!r.ok);
    assert!(!first(&r.text).contains("try: drop lib/"), "{}", r.text);
    let r = s.call("world", "set apt_2/kitchen/table material=oak");
    assert!(!first(&r.text).contains("try: set lib/"), "{}", r.text);
}

/// D4. Dropping a library part that uses still instantiate succeeds and reports "no
/// findings"; the uses keep pointing at a removed node.
#[test]
fn d4_drop_of_a_used_part_is_refused_or_reported() {
    let mut s = apt(150, 4);
    let r = s.call("world", "drop lib/table");
    let dangling = (0..s.gs.g.nodes.len() as u32)
        .map(forma_world::graph::NodeId)
        .filter(|&i| s.gs.g.node(i).alive)
        .filter(|&i| {
            s.gs.g
                .node(i)
                .params
                .part
                .is_some_and(|p| !s.gs.g.node(p).alive)
        })
        .count();
    assert!(
        !r.ok || dangling == 0,
        "{dangling} uses point at a dropped part; reply: {}",
        r.text
    );
}

/// D5. A rule change that makes 81 FAILs appear lists none of them (only the `holds:`
/// tally), and the reply says "0 nodes" recomputed.
#[test]
fn d5_rule_change_names_what_appeared() {
    let mut s = apt(150, 4);
    let r = s.call("world", "rule gravity=(9.81,0,0)m/s2");
    assert!(r.ok, "{}", r.text);
    assert!(
        r.text.contains("+FAIL"),
        "no appeared finding is named:\n{}",
        r.text
    );
}

/// D6. Atomicity: a refused patch that contains a `rule` leaves the finding tallies
/// different from before (found by tests/lang_verify_atomic.rs; seed and pre-edits below).
/// Cause: the rule's undo rebuilds the memo layer from scratch, and the full derivation finds
/// a WARN (ASYMMETRY of lamp_r after lamp_l moved) that the incremental derivation after the
/// pre-edit had missed. The state the agent sees changes although nothing was applied.
#[test]
fn d6_refused_rule_patch_leaves_findings_unchanged() {
    let pre = [
        "set apt_2/bedroom/lamp_l pos=(0,2,0)m",
        "set apt_1/living/book_5 material=steel",
    ];
    let mut s = apt(150, 4);
    for p in pre {
        assert!(s.call("world", p).ok, "{p}");
    }
    let root = s.gs.g.root;
    let a0 = s.gs.d.agg(&s.gs.g, root).clone();
    s.inject_fail = Some(1);
    let r = s.call(
        "world",
        "rule reach=198cm; set apt_1/bedroom/nightstand_r yaw=255deg",
    );
    assert!(!r.ok);
    let a1 = s.gs.d.agg(&s.gs.g, root).clone();
    assert_eq!(
        (a0.fails, a0.warns),
        (a1.fails, a1.warns),
        "finding tallies changed by a refused patch"
    );
}

/// D7. After `set kitchen name=cookroom` (a card key), `make kitchen/mug` is accepted (the
/// old name still resolves) but `put kitchen/mug …` in the same patch cannot find it, and
/// the reply's `try:` moves an unrelated object instead.
#[test]
fn d7_rename_then_make_then_put() {
    let mut s = empty();
    for t in [
        "make kitchen : room 5m x 4m",
        "make kitchen/table : table",
        "set kitchen name=cookroom",
    ] {
        let r = s.call("world", t);
        assert!(r.ok, "{t}: {}", r.text);
    }
    let r = s.call(
        "world",
        "make kitchen/mug : cup; put kitchen/mug on kitchen/table",
    );
    assert!(r.ok, "{}", r.text);
}

/// D8. `put <room> on <thing>` is accepted and moves a whole room (walls, door, fridge)
/// onto a table.
#[test]
fn d8_put_a_room_on_a_thing_is_refused() {
    let mut s = apt(150, 4);
    let r = s.call("world", "put apt_1/kitchen on apt_1/living/table");
    assert!(!r.ok, "{}", r.text);
}

/// D9. Misspelt materials containing a known one (`ssteel`, `bbeech`) are stored as typed
/// and get the known material's density; `beeco` is refused. Either all unknown materials are
/// refused with a fix, or none.
#[test]
fn d9_misspelt_material_is_not_silently_accepted() {
    let mut s = apt(150, 4);
    let r = s.call("world", "set apt_1/living/table material=ssteel");
    assert!(!r.ok, "{}", r.text);
}

/// D10. Confident wrong unit fixes: `90mc` (cm with two letters swapped) → `90m`; `yaw=1.57`
/// (π/2 in radians) → `1.57deg`; `hour=18` → `18s` (stored as 0.005 h).
#[test]
fn d10_unit_fixes_that_change_the_meaning() {
    let mut s = apt(150, 4);
    let a = s.call("world", "set apt_2/kitchen/jar_2 height=90mc");
    assert!(!first(&a.text).contains("height=90m "), "{}", a.text);
    let b = s.call("world", "set apt_2/living/chair_2 yaw=1.57");
    assert!(!first(&b.text).contains("yaw=1.57deg"), "{}", b.text);
    let c = s.call("world", "set apt_1/kitchen hour=18");
    assert!(!first(&c.text).contains("hour=18s"), "{}", c.text);
}

/// D11. A guard at a revision that does not exist yet (`@r9` at r1) is accepted.
#[test]
fn d11_future_revision_guard_is_refused() {
    let mut s = apt(150, 4);
    assert!(s.call("world", "set apt_1/living/table height=80cm").ok);
    let r = s.call("world", "@r9 set apt_1/living/sofa material=leather");
    assert!(!r.ok, "{}", r.text);
}

/// D12. Values that make the world meaningless are accepted: an infinite position from a
/// finite statement, a negative mass.
#[test]
fn d12_nonphysical_values_are_refused() {
    let mut s = apt(150, 4);
    let a = s.call("world", "set apt_1/living/table pos=(1e308,0,0)m");
    assert!(!a.ok, "{}", a.text);
    let b = s.call("world", "set apt_1/living/table mass=-5kg");
    assert!(!b.ok, "{}", b.text);
}

/// D13. Suggestions for names that do not exist pick an existing neighbour with a different
/// number (`chair_9` → `chair_1`, `jar_8` → `jar_1`, `bedroom/lamp` → `lamp_l`): copied
/// verbatim, they act on a different object. A miss whose nearest name differs only in its
/// number (or is one of several equally near) should list names, not offer `try:`.
#[test]
fn d13_no_confident_fix_for_a_different_numbered_object() {
    let mut s = apt(150, 4);
    for t in [
        "drop apt_2/living/chair_9",
        "set apt_1/kitchen/jar_8 material=oak",
        "drop apt_3/bedroom/lamp",
    ] {
        let r = s.call("world", t);
        assert!(!first(&r.text).contains("try:"), "{t}: {}", r.text);
    }
}

/// D14. Defaults a `make` picks without saying how heavy: a default fridge is a solid steel
/// box of 6.9 t (it moves the room's mass by +35 %).
#[test]
fn d14_default_fridge_mass_is_plausible() {
    let mut s = empty();
    assert!(s.call("world", "make kitchen : room 5m x 4m").ok);
    assert!(s.call("world", "make kitchen/fridge : fridge").ok);
    let id = s.gs.g.resolve("kitchen/fridge").expect("fridge");
    let m = s.gs.d.local(&s.gs.g, id).mass;
    assert!(m < 300.0, "default fridge mass {m:.0} kg");
}

/// D16. Consequence diff misses a non-local consequence: moving `lamp_l` makes its mirrored
/// peer `lamp_r` asymmetric (WARN ASYMMETRY on lamp_r, visible after any full re-derivation),
/// but the reply to the move does not name lamp_r and its `holds:` tally is one WARN short.
#[test]
fn d16_move_reports_the_peer_that_became_asymmetric() {
    let mut s = apt(150, 4);
    let r = s.call("world", "set apt_2/bedroom/lamp_l pos=(0,2,0)m");
    assert!(r.ok);
    assert!(r.text.contains("lamp_r"), "{}", r.text);
}

/// D17. At a small budget the reply drops every appeared FAIL *and* the "…N more lines"
/// marker, and still ends with "holds: no other findings": dropping the counter leaves five
/// jars floating, the reply at budget=40 does not say so.
#[test]
fn d17_small_budget_never_hides_that_fails_appeared() {
    let mut s = apt(150, 4);
    let r = s.call("world", "drop apt_1/kitchen/counter budget=40");
    assert!(r.ok);
    assert!(
        r.text.contains("FAIL") || r.text.contains("more"),
        "five jars float, reply says:\n{}",
        r.text
    );
}

/// D19. `height` means two things on the card: as a `set` key it is the thing's height
/// (`set table height=75cm`), as a selector key it is the elevation of its bottom. So
/// `drop things in apt_1/living where height<10cm` ("the small things") matches every
/// floor-standing thing, walls included (dry run: 14 removed, room mass −100 %).
#[test]
fn d19_selector_height_means_the_same_as_set_height() {
    let mut s = apt(150, 4);
    let r = s.call("world?", "drop things in apt_1/living where height<10cm");
    assert!(
        !r.text.contains("wall_n"),
        "a 2.75 m wall matched height<10cm:\n{}",
        r.text
    );
}
