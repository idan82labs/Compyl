//! Patches (atomic, order-free, guarded, dry runs, replay), the consequence diff, defaults
//! said once, the expectation hook, and bulk/procedural writes.

use forma_world::graph::gen;
use forma_world::graph::tokens::estimate;
use forma_world::lang::ops::{LOp, Spec};
use forma_world::lang::registry::{ExpectLine, ExpectLines, ExpectReport, Head, HeadCx, PatchView};
use forma_world::lang::{errors::LangError, LEntry, LangSession};
use forma_world::rng::Rng;

const SEED: u64 = 4;

fn world(n: usize) -> LangSession {
    let w = gen::generate("apartments", n, SEED, false).expect("gen");
    LangSession::new(w.graph, w.rules)
}

fn base(n: usize) -> (forma_world::graph::Graph, forma_world::graph::derive::Rules) {
    let w = gen::generate("apartments", n, SEED, false).expect("gen");
    (w.graph, w.rules)
}

const L: &str = "apt_1/living";
const K: &str = "apt_1/kitchen";

fn patches() -> Vec<String> {
    vec![
        format!("set {L}/table height=80cm; put {L}/vase on {L}/table; drop {L}/chair_4"),
        format!("make {K}/island : island; set {L}/sofa material=fabric mass=40kg; rule reach=2.3m"),
        format!("make {L}/wall_shelf/books : books count=4 varied seed=3; set {L}/chair_* material=oak"),
        format!("pattern {L}/chair_1 around {L}/table count=5; set {K}/fridge height=1.9m"),
        format!("set {L}/table height~normal(740mm,15mm); set {K}/stool_* yaw=45deg; put {K}/jar_1 in {K}"),
        format!("make {L}/lamp_2 : lamp; set {L}/bookcase width=1m; drop things on {K}/counter"),
    ]
}

/// Nothing is half-applied: a failure injected after any statement leaves the world hash,
/// the revision, the journal and the findings exactly as before.
/// Sends a patch; a destructive one (selector drop, bulk set) is refused with its dry run
/// first and applied when sent again unchanged.
fn send(s: &mut LangSession, p: &str) -> forma_world::graph::session::GReply {
    let r = s.call("world", p);
    if r.text.starts_with("ERR CONFIRM") {
        return s.call("world", p);
    }
    r
}

#[test]
fn atomic_under_injected_failures() {
    let mut checked = 0;
    for p in patches() {
        let n = forma_world::lang::parse::parse_patch(&p).0.stmts.len();
        for k in 0..n {
            let mut s = world(150);
            let h0 = s.gs.g.content_hash();
            let a0 = s.gs.d.agg(&s.gs.g, s.gs.g.root).clone();
            s.inject_fail = Some(k);
            let r = s.call("world", &p);
            assert!(!r.ok, "{p}\n{}", r.text);
            assert!(r.text.contains("nothing applied"), "{}", r.text);
            assert_eq!(s.gs.g.content_hash(), h0, "{p} @ {k}");
            assert_eq!(s.rev(), 0);
            assert!(s.journal.is_empty());
            let a1 = s.gs.d.agg(&s.gs.g, s.gs.g.root).clone();
            assert_eq!(
                (a0.fails, a0.warns, a0.things),
                (a1.fails, a1.warns, a1.things)
            );
            // The same patch without the injection applies.
            s.inject_fail = None;
            let r = send(&mut s, &p);
            assert!(r.ok, "{p}\n{}", r.text);
            checked += 1;
        }
    }
    assert!(checked >= 15, "{checked}");
    // A resolution error in the last statement rolls back the earlier ones.
    let mut s = world(150);
    let h0 = s.gs.g.content_hash();
    let r = s.call(
        "world",
        &format!("set {L}/table height=80cm; drop {L}/chiar_9"),
    );
    assert!(!r.ok && r.text.contains("UNKNOWN_NAME"), "{}", r.text);
    assert_eq!(s.gs.g.content_hash(), h0);
}

/// Statements are order-free within a patch.
#[test]
fn order_free() {
    let a = format!("put {L}/vase on {L}/shelf_2; make {L}/shelf_2 : shelf at=(1m,1m,0m)");
    let b = format!("make {L}/shelf_2 : shelf at=(1m,1m,0m); put {L}/vase on {L}/shelf_2");
    let mut s1 = world(150);
    let mut s2 = world(150);
    let r1 = s1.call("world", &a);
    let r2 = s2.call("world", &b);
    assert!(r1.ok && r2.ok, "{}\n{}", r1.text, r2.text);
    assert_eq!(s1.gs.g.content_hash(), s2.gs.g.content_hash());
}

#[test]
fn guard_refuses_with_the_difference() {
    let mut s = world(150);
    assert!(s.call("world", &format!("set {L}/table height=80cm")).ok);
    let h = s.gs.g.content_hash();
    let r = s.call("world", &format!("@r0 set {L}/table material=steel"));
    assert!(!r.ok, "{}", r.text);
    assert!(r.text.starts_with("ERR STALE"), "{}", r.text);
    assert!(r.text.contains("r1: set"), "{}", r.text);
    assert!(r.text.contains("@r1"), "{}", r.text);
    assert_eq!(s.gs.g.content_hash(), h);
    // A patch guarded at an old revision that touches nothing that changed applies.
    let r = s.call("world", &format!("@r0 set {L}/sofa material=fabric"));
    assert!(r.ok, "{}", r.text);
    let r = s.call("world", &format!("@r2 set {L}/table material=steel"));
    assert!(r.ok, "{}", r.text);
}

#[test]
fn dry_run_applies_nothing_and_says_the_same() {
    let p = format!("set {L}/table height=40cm; make {K}/island : island");
    let mut s = world(150);
    let h = s.gs.g.content_hash();
    let d = s.call("world?", &p);
    assert!(d.ok && d.text.starts_with("DRY r0"), "{}", d.text);
    assert_eq!(s.gs.g.content_hash(), h);
    assert_eq!(s.rev(), 0);
    let r = s.call("world", &p);
    assert!(r.ok);
    // Same consequences, modulo the revision marker and the wall time.
    let strip = |t: &str| -> Vec<String> { t.lines().skip(1).map(str::to_string).collect() };
    assert_eq!(strip(&d.text), strip(&r.text));
}

/// Replaying the journal (also through JSON lines) reproduces the world bit for bit.
#[test]
fn replay_reproduces_hashes() {
    let mut s = world(150);
    let mut r = Rng::new(9);
    let things: Vec<String> = ["table", "sofa", "chair_1", "chair_2", "vase", "bookcase"]
        .iter()
        .map(|t| format!("{L}/{t}"))
        .collect();
    let mut applied = 0;
    for p in patches() {
        assert!(send(&mut s, &p).ok);
        applied += 1;
    }
    for k in 0..30 {
        let t = &things[(r.next_u64() % things.len() as u64) as usize];
        let p = match k % 5 {
            0 => format!("set {t} height={}cm", 40 + r.next_u64() % 80),
            1 => format!(
                "set {t} material={}",
                ["oak", "steel", "pine"][(r.next_u64() % 3) as usize]
            ),
            2 => format!("set {t} x={}cm", 50 + r.next_u64() % 300),
            3 => format!("rule seed={}", r.next_u64() % 100),
            _ => format!("make {K}/item_{k} : crate"),
        };
        let rep = s.call("world", &p);
        if rep.ok {
            applied += 1;
        }
    }
    assert!(applied >= 30, "{applied}");
    let (g, rules) = base(150);
    let h = LangSession::replay(g, rules, &s.journal).expect("replay");
    assert_eq!(h, s.gs.g.content_hash());
    let jl = s.journal_jsonl();
    let back: Vec<LEntry> = jl
        .lines()
        .map(|l| serde_json::from_str(l).expect("entry"))
        .collect();
    let (g, rules) = base(150);
    assert_eq!(LangSession::replay(g, rules, &back).expect("replay"), h);
}

/// A reply with nothing notable is ≤ 40 tokens; no reply exceeds its budget.
#[test]
fn consequence_diff_budgets() {
    let mut s = world(1000);
    let mut r = Rng::new(3);
    let mut quiet = 0;
    let pool: Vec<String> =
        s.gs.g
            .nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| {
                n.alive
                    && !n.library
                    && matches!(n.name.as_str(), "sofa" | "table" | "bookcase" | "wardrobe")
            })
            .map(|(i, _)| s.gs.g.path(forma_world::graph::NodeId(i as u32)))
            .filter(|p| !p.starts_with("lib"))
            .collect();
    for k in 0..120 {
        let path = pool[(r.next_u64() % pool.len() as u64) as usize].clone();
        let p = match k % 3 {
            0 => format!(
                "set {path} material={}",
                ["oak", "walnut", "pine"][(r.next_u64() % 3) as usize]
            ),
            1 => format!("set {path} mass={}kg", 10 + r.next_u64() % 90),
            _ => format!("set {path} color=red"),
        };
        let budget = 30 + (r.next_u64() % 300) as usize;
        let rep = s.call("world", &format!("{p} budget={budget}"));
        assert!(rep.ok, "{p}\n{}", rep.text);
        assert!(
            rep.tokens <= budget.max(24),
            "{} > {budget}\n{}",
            rep.tokens,
            rep.text
        );
        if rep.text.lines().count() == 2 {
            quiet += 1;
            assert!(rep.tokens <= 40, "{} tokens:\n{}", rep.tokens, rep.text);
        }
    }
    assert!(quiet >= 40, "{quiet}");
}

#[test]
fn defaults_are_said_once_and_queryable() {
    let mut s = world(150);
    let r = s.call("world", &format!("make {K}/island : island"));
    assert!(r.ok, "{}", r.text);
    let d: Vec<&str> = r
        .text
        .lines()
        .filter(|l| l.starts_with("defaults"))
        .collect();
    assert_eq!(d.len(), 1, "{}", r.text);
    assert!(estimate(d[0]) <= 30, "{}", d[0]);
    let q = s.call("ask", &format!("defaults {K}/island"));
    assert!(
        q.text.contains("oak") && q.text.contains("180x90x90cm"),
        "{}",
        q.text
    );
    // Stated facts are not defaults.
    let r = s.call(
        "world",
        &format!("make {K}/island_2 : island steel static at=(30m,1m,0m)"),
    );
    assert!(r.ok, "{}", r.text);
    let q = s.call("ask", &format!("defaults {K}/island_2"));
    assert!(
        !q.text.contains("steel") && !q.text.contains("static"),
        "{}",
        q.text
    );
    // Facts the engine cannot default are asked for, and nothing is applied.
    let h = s.gs.g.content_hash();
    for t in [
        format!("make {K}/b : box"),
        format!("make {K}/w : wall"),
        format!("make {K}/g : gizmo 1m x 1m x 1m"),
    ] {
        let r = s.call("world", &t);
        assert!(!r.ok && r.text.contains("QUESTION"), "{t}\n{}", r.text);
    }
    assert_eq!(s.gs.g.content_hash(), h);
}

struct Mock;

impl ExpectReport for Mock {
    fn after_patch(&mut self, v: &mut PatchView) -> ExpectLines {
        ExpectLines {
            lines: if v.changed.is_empty() {
                Vec::new()
            } else {
                vec![ExpectLine {
                    salience: 95,
                    text: "WARN expect clear: mock 0.3 mm (was 1.2) -> lift <= 8.4 mm".into(),
                }]
            },
            holding: 13,
            rechecked: 2,
        }
    }
}

struct MockExpect;

impl Head for MockExpect {
    fn lower(
        &mut self,
        head: &str,
        rest: &str,
        cx: &mut HeadCx,
    ) -> Result<(Vec<LOp>, Option<String>), LangError> {
        let k = cx.g.nodes.len();
        let mut spec = Spec::default();
        spec.text.insert("claim".into(), rest.to_string());
        Ok((
            vec![LOp::Add {
                path: format!("{head}_{k}"),
                kind: "expect".into(),
                spec: Box::new(spec),
            }],
            Some(format!("expect stored: {rest}")),
        ))
    }
}

#[test]
fn expectation_hook_and_registered_heads() {
    let mut s = world(150);
    s.reg.report(Box::new(Mock));
    s.reg.register("expect", Box::new(MockExpect));
    let r = s.call(
        "world",
        &format!("set {L}/table height=80cm; expect {L}/table clear"),
    );
    assert!(r.ok, "{}", r.text);
    let l: Vec<&str> = r.text.lines().collect();
    assert!(l[1].starts_with("WARN expect clear"), "{}", r.text);
    assert!(r.text.contains("expect stored"), "{}", r.text);
    assert!(
        l.last().is_some_and(|x| x.ends_with("13 expects")),
        "{}",
        r.text
    );
    let (g, rules) = base(150);
    let h = LangSession::replay(g, rules, &s.journal).expect("replay");
    assert_eq!(h, s.gs.g.content_hash());
}

/// Bulk and procedural writes: thousands of nodes in one statement with a summarised diff;
/// patterns and procedural makes create uses; conditional global edits.
#[test]
fn bulk_and_procedural() {
    let mut s = world(10_000);
    let n0 = s.gs.g.len_alive();
    let dry = s.call("world", "set things where material=wood material=oak");
    assert!(dry.text.starts_with("ERR CONFIRM"), "{}", dry.text);
    let r = s.call("world", "confirm");
    assert!(r.ok, "{}", r.text);
    assert!(r.tokens <= 300, "{}", r.text);
    assert!(
        r.text.starts_with("r1 applied as in the dry run"),
        "{}",
        r.text
    );
    // The dry run's header: `DRY r0 <n> things material -> oak (was wood) …`.
    let head = dry.text.lines().nth(1).unwrap_or("");
    let head = head.strip_prefix("DRY ").unwrap_or(head);
    let n: usize = head
        .split_whitespace()
        .nth(1)
        .and_then(|x| x.parse().ok())
        .unwrap_or(0);
    assert!(n >= 2000, "{head}");
    assert!(head.contains("material -> oak (was wood)"), "{head}");
    // Procedural: 40 addressable uses of three book parts.
    let r = s.call(
        "world",
        "make building_1/floor_1/apt_1/living/bookcase/books : books count=12 varied seed=7",
    );
    assert!(r.ok, "{}", r.text);
    let b =
        s.gs.g
            .resolve("building_1/floor_1/apt_1/living/bookcase/books/book_12")
            .expect("addressable");
    assert_eq!(s.gs.g.node(b).kind, forma_world::graph::Kind::Use);
    // Pattern: uses of the source's part.
    let r = s.call("world", "pattern building_1/floor_1/apt_2/living/chair_1 around building_1/floor_1/apt_2/living/table count=6");
    assert!(r.ok, "{}", r.text);
    let c =
        s.gs.g
            .resolve("building_1/floor_1/apt_2/living/chair_5")
            .expect("member");
    let c1 =
        s.gs.g
            .resolve("building_1/floor_1/apt_2/living/chair_1")
            .expect("src");
    assert_eq!(s.gs.g.node(c).params.part, s.gs.g.node(c1).params.part);
    // Conditional: one island per kitchen of at least 14 m² (all kitchens are 3 x 5 m).
    let r = s.call(
        "world",
        "make each/island : island for each rooms where stem=kitchen and area>=14m2",
    );
    assert!(r.ok, "{}", r.text);
    let r2 = s.call(
        "world",
        "set rooms where stem=kitchen and area>=16m2 floor=tile",
    );
    assert!(!r2.ok && r2.text.contains("EMPTY"), "{}", r2.text);
    assert!(s.gs.g.len_alive() > n0);
}

struct MockHole;

impl Head for MockHole {
    fn lower(
        &mut self,
        head: &str,
        rest: &str,
        cx: &mut HeadCx,
    ) -> Result<(Vec<LOp>, Option<String>), LangError> {
        let subject = cx.subject.clone().ok_or_else(|| {
            LangError::new("VALUE", head, "a form statement belongs under a make")
        })?;
        Ok((
            vec![LOp::G {
                op: forma_world::graph::journal::Op::SetText {
                    path: subject,
                    key: head.to_string(),
                    value: Some(rest.to_string()),
                },
            }],
            None,
        ))
    }
}

/// Indented form statements under a `make` go to the model track's handler with the part.
#[test]
fn form_statements_route_with_their_part() {
    let mut s = world(150);
    let r = s.call(
        "world",
        &format!("make {K}/rod : crate\n  hole small_end d=20mm"),
    );
    assert!(
        !r.ok && r.text.contains("NOT_AVAILABLE") && r.text.contains("model"),
        "{}",
        r.text
    );
    s.reg.register("hole", Box::new(MockHole));
    let r = s.call(
        "world",
        &format!("make {K}/rod : crate\n  hole small_end d=20mm"),
    );
    assert!(r.ok, "{}", r.text);
    let id = s.gs.g.resolve(&format!("{K}/rod")).expect("rod");
    assert_eq!(
        s.gs.g.node(id).params.text.get("hole").map(String::as_str),
        Some("small_end d=20mm")
    );
}

/// `dry_ops`: the ops a patch would apply, nothing applied.
#[test]
fn dry_ops_returns_the_ops_without_applying() {
    let mut s = world(150);
    let h = s.gs.g.content_hash();
    let ops = s
        .dry_ops(&format!(
            "set {L}/table material=oak; set {L}/sofa pos+=(0.2,0,0)m"
        ))
        .expect("ops");
    assert!(ops.len() >= 2, "{ops:?}");
    assert_eq!(s.gs.g.content_hash(), h);
    assert!(s.dry_ops("set nothing_here material=oak").is_err());
}
