//! Verifier's independent parse → print → parse test (not the builder's generator).
//!
//! Starts from TEXT an agent could write (not from a tree): unicode names, extreme numbers,
//! every unit atom with powers and compounds, nested selectors, comments, tabs, CRLF and
//! spaces around `=`. Properties checked per statement:
//!   P1 the text parses;
//!   P2 parse(print(parse(t))) == parse(t) (spans ignored) and print is a fixed point;
//!   P3 the number written survives (the f64 in the tree equals the f64 Rust parses).
//! Failures are counted per class and printed; the test asserts all three properties so a
//! defect shows as a failing test.

use forma_world::lang::ast::{Stmt, Value};
use forma_world::lang::parse;
use forma_world::lang::units::ATOMS;
use forma_world::rng::Rng;

fn pick<'a, T>(r: &mut Rng, v: &'a [T]) -> &'a T {
    &v[(r.uniform() * v.len() as f64) as usize % v.len()]
}

const NAMES: &[&str] = &[
    "table",
    "chair_3",
    "küche",
    "стол",
    "桌子",
    "café_2",
    "Cube.001",
    "shelf-2",
    "o'brien",
    "lamp",
    "bolt_12",
    "naïve_bed",
    "x",
    "a_b_c_d_e_f",
    "Sofa",
    "élan",
    "kitchen",
    "ρ_tank",
];

fn path(r: &mut Rng) -> String {
    let n = 1 + (r.uniform() * 3.0) as usize;
    let mut segs: Vec<String> = (0..n).map(|_| pick(r, NAMES).to_string()).collect();
    match (r.uniform() * 8.0) as u32 {
        0 => segs.push("chair_*".into()),
        1 => {
            let l = segs.len() - 1;
            segs[l] = format!("{}[{}]", segs[l], (r.uniform() * 40.0) as u32);
        }
        2 => return format!("@q{}", 1 + (r.uniform() * 99.0) as u32),
        3 => return format!("{}//bolt_*", segs[0]),
        _ => {}
    }
    segs.join("/")
}

/// Numbers that stress printing: tiny, huge, many digits, negative, binary-inexact.
fn number(r: &mut Rng) -> f64 {
    let v = [
        75.0,
        0.1 + 0.2,
        1e-9,
        123_456_789.123_456_79,
        1.0e15,
        2.5e-7,
        1.797_693_134_862_315_7e308,
        5e-324,
        -30.0,
        -0.0,
        0.000_001,
        999_999_999_999.0,
        1.0 / 3.0,
        12.0,
        7.5,
        1e21,
    ];
    if r.uniform() < 0.5 {
        *pick(r, &v)
    } else {
        // Random decimals with up to 17 significant digits.
        let m = r.uniform() * 10f64.powi((r.uniform() * 12.0) as i32 - 4);
        if r.uniform() < 0.2 {
            -m
        } else {
            m
        }
    }
}

/// How a number is written: shortest repr, scientific, or with trailing zeros.
fn write_num(r: &mut Rng, x: f64) -> String {
    match (r.uniform() * 3.0) as u32 {
        0 => format!("{x:e}"),
        1 if x.fract() == 0.0 && x.abs() < 1e6 => format!("{x:.1}"),
        _ => format!("{x}"),
    }
}

fn unit(r: &mut Rng) -> String {
    let atoms: Vec<&str> = ATOMS.iter().map(|a| a.0).collect();
    let a = pick(r, &atoms).to_string();
    match (r.uniform() * 5.0) as u32 {
        0 if a != "%" && a != "°" => format!("{a}{}", 2 + (r.uniform() * 2.0) as u32),
        1 if a != "%" && a != "°" => {
            format!("{a}/{}", pick(r, &["s", "s2", "m3", "frame", "min"]))
        }
        2 if a != "%" && a != "°" => format!("{a}*{}", pick(r, &["m", "s", "kg"])),
        _ => a,
    }
}

fn ws(r: &mut Rng) -> &'static str {
    pick(r, &[" ", " ", " ", "  ", "\t", " \t "])
}

fn value(r: &mut Rng, nums: &mut Vec<f64>) -> String {
    match (r.uniform() * 7.0) as u32 {
        0 => {
            let x = number(r);
            nums.push(x);
            write_num(r, x)
        }
        1 | 2 => {
            let x = number(r);
            nums.push(x);
            format!("{}{}", write_num(r, x), unit(r))
        }
        3 => {
            let (a, b, c) = (number(r), number(r), number(r));
            nums.extend([a, b, c]);
            format!(
                "({},{},{})m",
                write_num(r, a),
                write_num(r, b),
                write_num(r, c)
            )
        }
        4 => format!(
            "normal({}mm,{}mm)",
            (r.uniform() * 900.0) as u32,
            (r.uniform() * 30.0) as u32 + 1
        ),
        5 => pick(
            r,
            &[
                "oak",
                "\"dark oak\"",
                "pine",
                "стекло",
                "static",
                "choice(oak,beech)",
            ],
        )
        .to_string(),
        _ => format!("-40..{}deg", (r.uniform() * 90.0) as u32),
    }
}

fn selector(r: &mut Rng, nums: &mut Vec<f64>) -> String {
    let mut s = pick(
        r,
        &[
            "things", "all", "parts", "uses", "rooms", "chairs", "floating",
        ],
    )
    .to_string();
    if r.uniform() < 0.3 {
        s.push_str(&format!(" on {}", path(r)));
    }
    if r.uniform() < 0.5 {
        s.push_str(&format!(" in {}", path(r)));
    }
    if r.uniform() < 0.7 {
        let n = 1 + (r.uniform() * 3.0) as usize;
        let conds: Vec<String> = (0..n)
            .map(|_| {
                if r.uniform() < 0.2 {
                    pick(r, &["floating", "unsupported", "failing"]).to_string()
                } else {
                    let k = pick(
                        r,
                        &["mass", "height", "material", "x", "area", "name", "stem"],
                    );
                    let op = pick(r, &["=", "!=", ">", "<", ">=", "<="]);
                    let x = number(r);
                    nums.push(x);
                    format!(
                        "{k}{op}{}{}",
                        write_num(r, x),
                        pick(r, &["kg", "m", "m2", "cm", ""])
                    )
                }
            })
            .collect();
        s.push_str(&format!(" where {}", conds.join(" and ")));
    }
    s
}

fn statement(r: &mut Rng, nums: &mut Vec<f64>) -> String {
    let w = ws(r);
    let keys = [
        "height", "mass", "material", "pos", "yaw", "friction", "label", "density", "scale",
    ];
    match (r.uniform() * 8.0) as u32 {
        0 => {
            let n = 1 + (r.uniform() * 3.0) as usize;
            let a: Vec<String> = (0..n)
                .map(|_| {
                    let k = pick(r, &keys);
                    let eq = pick(r, &["=", "=", "~"]);
                    let v = if *eq == "~" {
                        format!(
                            "uniform({}cm,{}cm)",
                            1 + (r.uniform() * 9.0) as u32,
                            10 + (r.uniform() * 9.0) as u32
                        )
                    } else {
                        value(r, nums)
                    };
                    format!("{k}{eq}{v}")
                })
                .collect();
            let t = if r.uniform() < 0.5 {
                path(r)
            } else {
                selector(r, nums)
            };
            format!("set{w}{t}{w}{}", a.join(w))
        }
        1 => {
            let rel = pick(
                r,
                &[
                    "on", "in", "against", "beside", "near", "under", "centred", "facing",
                ],
            );
            let gap = if r.uniform() < 0.3 {
                format!(" gap={}cm", (r.uniform() * 50.0) as u32)
            } else {
                String::new()
            };
            format!("put{w}{}{w}{rel}{w}{}{gap}", path(r), path(r))
        }
        2 => format!(
            "drop{w}{}",
            if r.uniform() < 0.5 {
                path(r)
            } else {
                selector(r, nums)
            }
        ),
        3 => {
            let size = match (r.uniform() * 3.0) as u32 {
                0 => String::new(),
                1 => {
                    let (a, b) = (number(r).abs(), number(r).abs());
                    nums.extend([a, b]);
                    format!(" {}m x {}cm", write_num(r, a), write_num(r, b))
                }
                _ => " 40cm x 30cm x 20cm".into(),
            };
            let each = if r.uniform() < 0.2 {
                format!(" for each {}", selector(r, nums))
            } else {
                String::new()
            };
            format!(
                "make{w}{}{w}:{w}{}{size}{}{each}",
                path(r),
                pick(
                    r,
                    &["table", "box", "чашка", "M8", "room", "books", "group"]
                ),
                if r.uniform() < 0.4 {
                    " count=12 seed=7 varied"
                } else {
                    ""
                }
            )
        }
        4 => match (r.uniform() * 3.0) as u32 {
            0 => format!(
                "pattern {} around {} count={} r={}cm",
                path(r),
                path(r),
                1 + (r.uniform() * 12.0) as u32,
                (r.uniform() * 200.0) as u32
            ),
            1 => format!("pattern {} along {} count=5 step=4cm", path(r), path(r)),
            _ => format!("pattern {} grid 4 x 3 x 2 step=50mm", path(r)),
        },
        5 => format!(
            "fasten {} to {} with 4 x M4 on {}",
            path(r),
            path(r),
            pick(r, &["corners", "edge", "line"])
        ),
        6 => {
            let x = number(r);
            nums.push(x);
            format!("rule{w}gravity={}m/s2{w}seed=7", write_num(r, x))
        }
        _ => format!(
            "set {} height{}={}75cm",
            path(r),
            pick(r, &[" ", ""]),
            pick(r, &[" ", ""])
        ),
    }
}

/// Every number the tree holds, in order.
fn tree_nums(s: &Stmt) -> Vec<f64> {
    fn v(x: &Value, out: &mut Vec<f64>) {
        match x {
            Value::Num(n) | Value::Qty { n, .. } => out.push(*n),
            Value::Vec { items, .. } | Value::Dist { args: items, .. } => {
                items.iter().for_each(|i| v(i, out))
            }
            Value::Range(a, b) => {
                v(a, out);
                v(b, out);
            }
            _ => {}
        }
    }
    let mut out = Vec::new();
    let dbg = format!("{s:?}");
    // Values are reached through the Debug tree to avoid depending on every variant's fields:
    // numbers are re-read from `n: <f64>` / `Num(<f64>)` occurrences.
    for part in dbg.split(['(', ' ', ',']) {
        let t = part.trim_end_matches([')', ',', '}', ']']);
        if let Ok(x) = t.parse::<f64>() {
            out.push(x);
        }
    }
    let _ = v;
    out
}

#[test]
fn verifier_roundtrip_text_first() {
    let mut r = Rng::new(0x5eed_1a46);
    let (mut p1, mut p1_on, mut p2, mut p3, mut n) = (0, 0, 0, 0, 0);
    let mut shown = 0;
    let mut fails: Vec<String> = Vec::new();
    for i in 0..5000 {
        let mut nums = Vec::new();
        let mut t = statement(&mut r, &mut nums);
        if i % 7 == 0 {
            t.push_str(&format!(
                "{}# a comment, with: punctuation = 3m",
                ws(&mut r)
            ));
        }
        if i % 11 == 0 {
            t = format!("  {t}\r");
        }
        n += 1;
        let (pa, errs) = parse::parse_patch(&t);
        if !errs.is_empty() || pa.stmts.len() != 1 {
            // `<source> on <path>` with a source other than `things`: the doc's EBNF allows
            // it, the parser (and the card) only take `things on`. Counted apart.
            let other_on = [
                "all on",
                "parts on",
                "uses on",
                "rooms on",
                "chairs on",
                "floating on",
            ]
            .iter()
            .any(|k| {
                t.replace(['\t'], " ")
                    .split_whitespace()
                    .collect::<Vec<_>>()
                    .join(" ")
                    .contains(k)
            });
            if other_on {
                p1_on += 1;
                continue;
            }
            p1 += 1;
            if shown < 25 {
                fails.push(format!(
                    "P1 {t:?} -> {}",
                    errs.first()
                        .map(|e| e.render())
                        .unwrap_or(format!("{} stmts", pa.stmts.len()))
                ));
                shown += 1;
            }
            continue;
        }
        let s1 = pa.stmts[0].stmt.without_spans();
        let printed = s1.print();
        let (pb, errs) = parse::parse_patch(&printed);
        let ok2 = errs.is_empty()
            && pb.stmts.len() == 1
            && pb.stmts[0].stmt.without_spans() == s1
            && pb.stmts[0].stmt.print() == printed;
        if !ok2 {
            p2 += 1;
            if shown < 50 {
                fails.push(format!(
                    "P2 {t:?}\n     printed {printed:?}\n     {}",
                    errs.first().map(|e| e.render()).unwrap_or_default()
                ));
                shown += 1;
            }
            continue;
        }
        // P3: every number the agent wrote appears bit-exact in the tree.
        let tn = tree_nums(&s1);
        for x in &nums {
            if !tn
                .iter()
                .any(|y| y.to_bits() == x.to_bits() || (*y == 0.0 && *x == 0.0))
            {
                p3 += 1;
                if shown < 60 {
                    fails.push(format!("P3 {t:?}: {x:e} not in tree {tn:?}"));
                    shown += 1;
                }
                break;
            }
        }
    }
    for f in &fails {
        println!("{f}");
    }
    println!("verifier roundtrip: {n} statements; P1 parse fails {p1} (+{p1_on} '<source> on' forms outside the card); P2 roundtrip fails {p2}; P3 number changed {p3}");
    assert_eq!((p1, p2, p3), (0, 0, 0));
}

/// A `;` inside a comment must not start a statement.
#[test]
fn semicolon_inside_comment_is_comment() {
    let (p, errs) = parse::parse_patch("set table height=75cm # keep; drop table");
    let printed: Vec<String> = p.stmts.iter().map(|s| s.stmt.print()).collect();
    println!(
        "{printed:?} {:?}",
        errs.iter().map(|e| e.render()).collect::<Vec<_>>()
    );
    assert_eq!(
        p.stmts.len(),
        1,
        "comment text became a statement: {printed:?}"
    );
}

/// The doc's EBNF (`selector = source [ "on" path ] ...`) allows `on` after any source; the
/// parser takes it only after `things`. Demonstrates the mismatch (doc or parser to fix).
#[test]
fn selector_on_after_any_source() {
    for t in ["drop chairs on table", "set uses on shelf material=oak"] {
        let (_, errs) = parse::parse_patch(t);
        assert!(errs.is_empty(), "{t}: {}", errs[0].render());
    }
}
