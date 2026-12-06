//! Grammar properties: parse → print → parse is the identity (canonical printer), the
//! reference card is ≤ 900 tokens, every common statement is ≤ 12 tokens, every card
//! example parses, every head the registry reserves parses and is refused precisely.

use forma_world::graph::tokens::estimate;
use forma_world::lang::ast::{Assign, Cond, PatMode, Sel, Stmt, Target, Value};
use forma_world::lang::lex::Span;
use forma_world::lang::{card, parse};
use forma_world::rng::Rng;

const UNITS: [&str; 16] = [
    "mm",
    "cm",
    "m",
    "kg",
    "g",
    "s",
    "ms",
    "deg",
    "rad",
    "m2",
    "m3",
    "m/s2",
    "kg/m3",
    "N",
    "Nm",
    "deg/frame",
];
const WORDS: [&str; 10] = [
    "oak", "steel", "tile", "red", "matte", "kitchen", "static", "chair_3", "Cube.001", "lamp_r",
];
const PATHS: [&str; 8] = [
    "table",
    "kitchen/table",
    "building_1/floor_2/apt_3/kitchen/chair_12",
    "bolts[7]",
    "rod.small_end",
    "a_b",
    "shelf/books",
    "x1",
];
const KEYS: [&str; 10] = [
    "height", "material", "mass", "pos", "gap", "count", "seed", "r", "step", "yaw",
];

fn pick<T: Copy>(r: &mut Rng, v: &[T]) -> T {
    v[(r.next_u64() % v.len() as u64) as usize]
}

fn num(r: &mut Rng) -> f64 {
    match r.next_u64() % 4 {
        0 => (r.next_u64() % 1000) as f64,
        1 => (r.next_u64() % 10_000) as f64 / 100.0,
        2 => -((r.next_u64() % 500) as f64) / 10.0,
        _ => 0.75,
    }
}

fn scalar(r: &mut Rng) -> Value {
    match r.next_u64() % 4 {
        0 => Value::Num(num(r)),
        1 | 2 => Value::Qty {
            n: num(r),
            unit: pick(r, &UNITS).to_string(),
        },
        _ => Value::Word(pick(r, &WORDS).to_string()),
    }
}

fn value(r: &mut Rng) -> Value {
    match r.next_u64() % 7 {
        0 => Value::Vec {
            items: (0..3).map(|_| Value::Num(num(r))).collect(),
            unit: Some(pick(r, &UNITS).to_string()),
        },
        1 => Value::Vec {
            items: (0..3)
                .map(|_| Value::Qty {
                    n: num(r),
                    unit: "cm".into(),
                })
                .collect(),
            unit: None,
        },
        2 => Value::Range(
            Box::new(Value::Num(num(r))),
            Box::new(Value::Qty {
                n: num(r),
                unit: "deg".into(),
            }),
        ),
        3 => Value::Str("Cube 001".into()),
        _ => scalar(r),
    }
}

fn dist(r: &mut Rng) -> Value {
    match r.next_u64() % 3 {
        0 => Value::Dist {
            kind: "normal".into(),
            args: vec![
                Value::Qty {
                    n: 740.0,
                    unit: "mm".into(),
                },
                Value::Qty {
                    n: 15.0,
                    unit: "mm".into(),
                },
            ],
        },
        1 => Value::Dist {
            kind: "uniform".into(),
            args: vec![Value::Num(num(r)), Value::Num(num(r))],
        },
        _ => Value::Dist {
            kind: "choice".into(),
            args: (0..1 + r.next_u64() % 3)
                .map(|_| Value::Word(pick(r, &WORDS).to_string()))
                .collect(),
        },
    }
}

fn assigns(r: &mut Rng, n: u64) -> Vec<Assign> {
    (0..n)
        .map(|_| {
            let d = r.next_u64().is_multiple_of(5);
            Assign {
                key: pick(r, &KEYS).to_string(),
                dist: d,
                rel: false,
                val: if d { dist(r) } else { value(r) },
                span: Span::default(),
            }
        })
        .collect()
}

fn sel(r: &mut Rng) -> Sel {
    let sources = [
        "all",
        "things",
        "parts",
        "rooms",
        "chairs",
        "kitchen//chair_*",
        "@q3",
        "floating",
    ];
    let mut s = Sel {
        source: pick(r, &sources).to_string(),
        on: None,
        above: false,
        scope: None,
        conds: Vec::new(),
        span: Span::default(),
    };
    // `on`/`above` after any source except a handle or a flag.
    if !s.source.starts_with('@') && s.source != "floating" && r.next_u64().is_multiple_of(2) {
        s.on = Some(pick(r, &PATHS).to_string());
        s.above = r.next_u64().is_multiple_of(2);
    }
    if r.next_u64().is_multiple_of(3) {
        s.scope = Some(pick(r, &PATHS).to_string());
    }
    let n = if s.source == "rooms" || s.source == "chairs" {
        1 + r.next_u64() % 3
    } else {
        r.next_u64() % 3
    };
    for _ in 0..n {
        if r.next_u64().is_multiple_of(4) {
            s.conds.push(Cond::Flag(
                pick(r, &["floating", "dynamic", "changed"]).to_string(),
            ));
        } else {
            s.conds.push(Cond::Cmp {
                key: pick(r, &["material", "mass", "area", "stem", "height", "kind"]).to_string(),
                op: pick(r, &["=", "!=", ">=", "<", ">"]).to_string(),
                val: scalar(r),
            });
        }
    }
    s
}

fn target(r: &mut Rng) -> Target {
    if r.next_u64().is_multiple_of(2) {
        Target::Path {
            path: pick(r, &PATHS).to_string(),
            span: Span::default(),
        }
    } else {
        Target::Sel(sel(r))
    }
}

fn stmt(r: &mut Rng) -> Stmt {
    match r.next_u64() % 8 {
        0 => Stmt::Make {
            path: pick(r, &PATHS).to_string(),
            path_span: Span::default(),
            arch: pick(r, &["table", "books", "box", "room", "like", "M8"]).to_string(),
            size: (0..r.next_u64() % 4)
                .map(|_| Value::Qty {
                    n: num(r).abs() + 1.0,
                    unit: "cm".into(),
                })
                .collect(),
            words: (0..r.next_u64() % 3)
                .map(|_| pick(r, &["oak", "varied", "static", "kitchen/table"]).to_string())
                .collect(),
            args: {
                let k = r.next_u64() % 3;
                assigns(r, k)
            },
            each: r.next_u64().is_multiple_of(3).then(|| sel(r)),
            children: Vec::new(),
        },
        1 => Stmt::Set {
            target: target(r),
            assigns: {
                let k = 1 + r.next_u64() % 3;
                assigns(r, k)
            },
        },
        2 => Stmt::Put {
            // `in` is a relation of put: its selector has no `in <scope>`.
            target: match target(r) {
                Target::Sel(mut s) => {
                    s.scope = None;
                    s.on = None;
                    s.above = false;
                    Target::Sel(s)
                }
                t => t,
            },
            rel: pick(r, &parse::RELATIONS).to_string(),
            other: pick(r, &PATHS).to_string(),
            other_span: Span::default(),
            args: {
                let k = r.next_u64() % 2;
                assigns(r, k)
            },
        },
        3 => Stmt::Drop { target: target(r) },
        4 => Stmt::Pattern {
            path: pick(r, &PATHS).to_string(),
            path_span: Span::default(),
            mode: match r.next_u64() % 3 {
                0 => PatMode::Around(pick(r, &PATHS).to_string()),
                1 => PatMode::Along(pick(r, &PATHS).to_string()),
                _ => PatMode::Grid(
                    (0..2 + r.next_u64() % 2)
                        .map(|_| 1 + (r.next_u64() % 9) as u32)
                        .collect(),
                ),
            },
            args: {
                let k = r.next_u64() % 3;
                assigns(r, k)
            },
        },
        5 => Stmt::Fasten {
            a: pick(r, &PATHS).to_string(),
            b: pick(r, &PATHS).to_string(),
            n: 1 + (r.next_u64() % 8) as u32,
            part: pick(r, &["M4", "M8", "bolt_m6"]).to_string(),
            on: r
                .next_u64()
                .is_multiple_of(2)
                .then(|| "corners".to_string()),
            args: Vec::new(),
        },
        6 => Stmt::Rule {
            assigns: {
                let k = 1 + r.next_u64() % 2;
                assigns(r, k)
            },
        },
        _ => Stmt::Head {
            head: pick(r, &["mate", "expect", "hole", "drive"]).to_string(),
            rest: "a.x to b.y hinge range=-40..40deg".into(),
        },
    }
}

#[test]
fn parse_print_parse_is_identity() {
    let mut r = Rng::new(20_261_205);
    let mut n = 0;
    for _ in 0..5000 {
        let s = stmt(&mut r);
        let text = s.print();
        let p = parse::parse_raw(&text, 1).unwrap_or_else(|e| panic!("{text}\n{}", e.render()));
        assert_eq!(p.without_spans(), s, "\n{text}\n{}", p.print());
        assert_eq!(p.print(), text);
        n += 1;
    }
    assert_eq!(n, 5000);
}

/// The card's limit is in real tokens (o200k_base). The counts are measured with tiktoken
/// by `bench/world/lang/card_tokens.py`, which stores them with the texts it measured; this
/// test checks that those texts are the current ones and the counts within the limits.
#[test]
fn reference_card_fits() {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../bench/world/lang/results/card_tokens.json");
    let v: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(p).expect("card_tokens.json")).expect("json");
    assert_eq!(
        v["card"].as_str(),
        Some(card::CARD),
        "the card changed: rerun bench/world/lang/card_tokens.py"
    );
    let t = v["card_tokens"].as_u64().expect("count");
    println!("card: {t} o200k tokens (estimate {})", estimate(card::CARD));
    assert!(t <= 900, "card is {t} tokens");
    let common: Vec<(String, u64)> = v["common"]
        .as_array()
        .expect("common")
        .iter()
        .map(|x| {
            (
                x[0].as_str().unwrap_or("").to_string(),
                x[1].as_u64().unwrap_or(99),
            )
        })
        .collect();
    assert_eq!(
        common.iter().map(|x| x.0.as_str()).collect::<Vec<_>>(),
        COMMON.to_vec(),
        "the common set changed: rerun bench/world/lang/card_tokens.py"
    );
    for (s, n) in common {
        assert!(n <= 12, "{s}: {n} o200k tokens");
    }
}

/// The common statements (LANGUAGE.md §4: ≤ 12 tokens each).
pub const COMMON: [&str; 23] = [
    "set table height=75cm",
    "set kitchen/table material=oak",
    "set cup mass=350g",
    "set lamp pos=(1,2,0)m",
    "set chair_3 yaw=90deg",
    "set table height~normal(740mm,15mm)",
    "set kitchen/chair_* material=oak",
    "set chairs where material=pine material=oak",
    "put cup on table",
    "put vase on kitchen/shelf",
    "put crate in garage",
    "put sofa against wall_n",
    "put lamp beside bed gap=5cm",
    "drop kitchen/chair_3",
    "drop things on table",
    "make kitchen/table : table",
    "make kitchen/island : island oak",
    "make garage/crate : crate",
    "pattern chair around table count=6",
    "rule gravity=1.62m/s2",
    "@r41 set table height=75cm",
    "make kitchen/chair_5 : like chair_1",
    "make garage/box 40x30x20cm",
];

#[test]
fn common_statements_are_short() {
    let mut worst = 0;
    for s in COMMON {
        let (p, errs) = parse::parse_patch(s);
        assert!(errs.is_empty(), "{s}: {}", errs[0].render());
        assert_eq!(p.stmts.len(), 1);
        let t = estimate(s);
        worst = worst.max(t);
        println!("{t:>3}  {s}");
        assert!(t <= 12, "{s}: {t} estimated tokens");
    }
    println!("worst {worst}");
}

/// Bulk and dimensioned statements (one line for many objects, or a full size). LANGUAGE.md
/// sets no target for them; this test pins ≤ 24 estimated tokens (measured values in lang.md).
pub const BULK: [&str; 6] = [
    "make shelf/books : books count=40 varied seed=7",
    "pattern bolt grid 4 x 3 step=50mm",
    "make garage/box : box 40cm x 30cm x 20cm",
    "set rooms where stem=kitchen and area>=12m2 floor=tile",
    "make each/island : island for each rooms where stem=kitchen and area>=12m2",
    "set table height~normal(740mm,15mm) material~choice(oak,beech)",
];

#[test]
fn bulk_statements_are_short() {
    for s in BULK {
        let (_, errs) = parse::parse_patch(s);
        assert!(errs.is_empty(), "{s}: {}", errs[0].render());
        let t = estimate(s);
        println!("{t:>3}  {s}");
        assert!(t <= 24, "{s}: {t} estimated tokens");
    }
}

#[test]
fn card_examples_parse() {
    for s in [
        "make kitchen/island : island oak at=(2m,1m,0m) yaw=90deg",
        "make each/island : island for each rooms where stem=kitchen and area>=12m2",
        "make flat/kitchen : room 4m x 3m",
        "make lib_wall : wall 4m",
        "set table height~normal(740mm,15mm)",
        "put lamp beside bed gap=5cm",
        "pattern chair around table count=6 r=90cm",
        "pattern post along wall_n count=5",
        "pattern bolt grid 4 x 3 x 2 step=50mm",
        "fasten lid to box with 4 x M4 on corners",
        "rule gravity=1.62m/s2 seed=7 reach=2.1m door_clear=90cm",
        "drive crank 7.5deg/frame",
        "set things on table material=oak",
        "drop unsupported",
        "set parts in kitchen where mass>1kg and floating role=static",
    ] {
        let (_, errs) = parse::parse_patch(s);
        assert!(errs.is_empty(), "{s}: {}", errs[0].render());
    }
}

#[test]
fn reserved_heads_parse_and_are_refused_precisely() {
    use forma_world::graph::gen;
    use forma_world::lang::LangSession;
    let w = gen::generate("warehouse", 100, 1, false).expect("gen");
    let mut s = LangSession::new(w.graph, w.rules);
    let h0 = s.gs.g.content_hash();
    for (h, track) in forma_world::lang::registry::OWNERS {
        let r = s.call("world", &format!("{h} a to b hinge"));
        assert!(!r.ok);
        if track == "mech" {
            // Mechanism heads are lang statements now (lang_asm.rs): with no assembly in the
            // world they ask which one.
            assert!(r.text.starts_with("ERR QUESTION"), "{}", r.text);
        } else {
            assert!(
                r.text.contains("NOT_AVAILABLE") && r.text.contains(track),
                "{}",
                r.text
            );
        }
        assert!(estimate(r.text.lines().next().unwrap_or("")) <= 60);
    }
    assert_eq!(s.gs.g.content_hash(), h0);
}
