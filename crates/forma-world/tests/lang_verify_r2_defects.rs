//! Round-2 defects on 8e0fdf5, one failing test each (R1–R12). Fix the engine, not the tests.

use forma_world::graph::derive::Rules;
use forma_world::graph::gen;
use forma_world::graph::store::Graph;
use forma_world::lang::LangSession;
use forma_world::math::V3;

fn gen_world(theme: &str, n: usize, seed: u64) -> LangSession {
    let w = gen::generate(theme, n, seed, false).expect("gen");
    LangSession::new(w.graph, w.rules)
}

fn empty() -> LangSession {
    LangSession::new(
        Graph::new("world"),
        Rules::from_gravity(V3::new(0.0, 0.0, -9.81)),
    )
}

fn first(t: &str) -> &str {
    t.lines().next().unwrap_or("")
}

/// R1. Destructive without confirm: an exact path to a container is exempt from the dry run,
/// so `drop zone_1` removes 338 things and `set zone_1 material=steel` changes 301 things in
/// one call. The doc's rule says a set "over containers" needs the dry run.
#[test]
fn r1_container_drop_and_set_need_confirm() {
    let mut s = gen_world("warehouse", 300, 5);
    let r = s.call("world", "drop zone_1");
    assert!(
        !r.ok && r.text.starts_with("ERR CONFIRM"),
        "{}",
        first(&r.text)
    );
    let mut s = gen_world("warehouse", 300, 5);
    let r = s.call("world", "set zone_1 material=steel");
    assert!(
        !r.ok && r.text.starts_with("ERR CONFIRM"),
        "{}",
        first(&r.text)
    );
}

/// R2. A short name that resolves to a library part edits the part silently: `set fan
/// material=steel` in the factory (things are fan_1…fan_4) changes `lib/fan`, no dry run.
#[test]
fn r2_short_name_silently_edits_a_library_part() {
    let mut s = gen_world("factory", 300, 6);
    let r = s.call("world", "set fan material=steel");
    assert!(!r.ok, "{}", first(&r.text));
}

/// R3. Confident wrong fixes: `x+=10` (no unit) → `try: … x+=10m` (a 10-metre move);
/// `put a by b` → `try: put a on b` ("by" is beside, not on).
#[test]
fn r3_no_confident_wrong_fix() {
    let mut s = gen_world("factory", 300, 6);
    let a = s.call("world", "set line_1/machine_2/bolt_2 x+=10");
    assert!(!first(&a.text).contains("x+=10m"), "{}", first(&a.text));
    let b = s.call(
        "world",
        "put line_2/machine_3/workpiece_4 by line_2/machine_3/bench",
    );
    assert!(
        !first(&b.text).contains("try: put line_2/machine_3/workpiece_4 on"),
        "{}",
        first(&b.text)
    );
}

/// R4. `height` still means the bottom's elevation in `ask find` (size in `world`): the same
/// selector picks the five books on the wall shelf in `ask` and the tall things in `world`.
#[test]
fn r4_height_means_size_in_ask_too() {
    let mut s = gen_world("apartments", 150, 4);
    let a = s.call("ask", "find things in apt_1/living where height>1m");
    assert!(!a.text.contains("book_1"), "{}", a.text);
    let b = s.call("ask", "find things in apt_1/living where elevation>1m");
    assert!(b.ok, "card key `elevation` refused by ask: {}", b.text);
}

/// R5. `z` is the base in `set` and the centre in `where`: after `set sofa z=1m`,
/// `things where z=1m` does not find it (its centre is at 1.4 m).
#[test]
fn r5_z_means_the_same_in_set_and_where() {
    let mut s = gen_world("apartments", 150, 4);
    assert!(s.call("world", "set apt_1/living/sofa z=1m").ok);
    let r = s.call("world?", "set things in apt_1/living where z=1m color=red");
    assert!(r.ok && r.text.contains("sofa"), "{}", r.text);
}

/// R6. The card's group idiom collides with plural selectors: after `make k/jars : jar
/// count=4` and `set k/jars material=ceramic`, `drop jars where material=ceramic` matches
/// nothing, while `drop jars` drops the group by exact path without a dry run.
#[test]
fn r6_plural_of_a_count_group() {
    let mut s = empty();
    for t in [
        "make k : room 5m x 4m",
        "make k/jars : jar count=4",
        "set k/jars material=ceramic",
    ] {
        assert!(s.call("world", t).ok, "{t}");
    }
    let r = s.call("world?", "drop jars where material=ceramic");
    assert!(r.ok, "{}", first(&r.text));
}

/// R7. The card's member form `bolts[7]` does not reach the members of a group made with
/// `count=` (`k/jars[2]` → no node; `k/jars/jar_2` works).
#[test]
fn r7_member_index_of_a_count_group() {
    let mut s = empty();
    for t in ["make k : room 5m x 4m", "make k/jars : jar count=4"] {
        assert!(s.call("world", t).ok, "{t}");
    }
    let r = s.call("world", "set k/jars[2] color=red");
    assert!(r.ok, "{}", first(&r.text));
}

/// R8. Plural selectors use the name stem, not what a thing is: `make bedroom/lamp_l : lamp`
/// and `make living/floor_lamp : lamp` are not `lamps` (EMPTY).
#[test]
fn r8_plural_selects_things_made_from_that_archetype() {
    let mut s = empty();
    for t in [
        "make b : room 4m x 4m",
        "make b/lamp_l : lamp at=(1,1,0)m",
        "make b/floor_lamp : lamp at=(2,2,0)m",
    ] {
        assert!(s.call("world", t).ok, "{t}");
    }
    let r = s.call("world", "set lamps in b color=white");
    assert!(r.ok, "{}", first(&r.text));
}

/// R9. `<source> above <path>` (any depth) is empty where `on` is not: the wall shelf rests
/// on wall_w and five books on the shelf.
#[test]
fn r9_above_includes_what_on_finds() {
    let mut s = gen_world("apartments", 150, 4);
    let r = s.call("world?", "drop things above apt_1/living/wall_w");
    assert!(r.ok, "{}", first(&r.text));
}

/// R10. The delegated old form `move … by` (accepted by the same `world` tool) hides FAILs
/// at a budget and has no `findings:`/`holds:` last line: budget=60 → "…cut to budget" while
/// a FAIL appeared.
#[test]
fn r10_move_by_never_hides_a_fail() {
    let mut s = gen_world("apartments", 150, 2);
    let r = s.call("world", "move apt_2/living/sofa by (0,3,0) budget=60");
    let a = s.gs.d.agg(&s.gs.g, s.gs.g.root).fails;
    assert!(
        a == 0 || r.text.contains("FAIL"),
        "{a} FAIL, reply:\n{}",
        r.text
    );
}

/// R11. Scale does not carry what rests on the thing (height does): `set counter scale=0.5`
/// leaves 5 jars floating.
#[test]
fn r11_scale_carries_like_height() {
    let mut s = gen_world("apartments", 150, 4);
    assert!(s.call("world", "set apt_1/kitchen/counter scale=0.5").ok);
    let f = s.gs.d.agg(&s.gs.g, s.gs.g.root).fails;
    assert_eq!(f, 0, "jars left floating");
}

/// R14. The card's in-place replace `set x part=<name>` fails for the world's own library
/// parts whenever a thing has the same leaf name: in the factory `set …/bench part=panel` →
/// "no part 'panel'" although `lib/panel` exists (`part=lib/panel` works); in the apartments
/// `set …/jar_1 part=counter` makes a new `lib/counter_2000x600x900` instead of using
/// `lib/counter`. 6 of 24 fresh replace tasks failed this way.
#[test]
fn r14_part_names_the_worlds_library_part() {
    let mut s = gen_world("factory", 300, 6);
    let r = s.call("world", "set line_1/machine_1/bench part=panel");
    assert!(r.ok, "{}", first(&r.text));
    let mut s = gen_world("apartments", 150, 4);
    let r = s.call("world", "set apt_1/kitchen/jar_1 part=counter");
    assert!(
        r.ok && r.text.contains("lib/counter") && !r.text.contains("counter_"),
        "{}",
        first(&r.text)
    );
}
