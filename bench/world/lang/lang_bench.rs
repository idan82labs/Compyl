//! Benchmarks of the lang track (`docs/world/lang.md` §9).
//!
//! ```text
//! cargo run --release -p forma-world --example lang_bench -- edits   --out DIR
//! cargo run --release -p forma-world --example lang_bench -- latency [--max 100000]
//! cargo run --release -p forma-world --example lang_bench -- t32     --out DIR
//! cargo run --release -p forma-world --example lang_bench -- corpus  --out DIR
//! ```
//!
//! `edits` writes the 200-task edit suite: `tasks.json` (task specs, plain-text briefs, our
//! reference statement and reply), `worlds/<w>.json` (the base world as the plain JSON
//! scene graph every interface receives, schema forma.graph-export/1) and
//! `ours/<task>.json` (the world after our reference statement). The other interfaces and
//! the truth checks are in `edit_suite.py`, written against the exported JSON only.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::Instant;

use forma_world::graph::bench::export_json;
use forma_world::graph::derive::is_thing;
use forma_world::graph::gen;
use forma_world::graph::project::short;
use forma_world::graph::store::{stem, Graph, NodeId};
use forma_world::graph::tokens::estimate;
use forma_world::lang::units::{self, Dim};
use forma_world::lang::LangSession;
use forma_world::rng::Rng;
use serde_json::{json, Value};

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

fn session(theme: &str, n: usize, seed: u64) -> LangSession {
    let w = gen::generate(theme, n, seed, false).expect("theme");
    LangSession::new(w.graph, w.rules)
}

fn m(x: f64) -> String {
    units::print_si((x * 1000.0).round() / 1000.0, Dim::LENGTH)
}

/// Things of a stem that are not library parts.
fn things(g: &Graph, stems: &[&str]) -> Vec<NodeId> {
    (0..g.nodes.len() as u32)
        .map(NodeId)
        .filter(|&i| {
            let n = g.node(i);
            n.alive
                && !n.library
                && is_thing(g, i)
                && stems.contains(&stem(&n.name))
                && !g.path(i).starts_with("lib/")
        })
        .collect()
}

fn pick<T: Clone>(r: &mut Rng, v: &[T]) -> T {
    v[(r.next_u64() % v.len() as u64) as usize].clone()
}

fn room_of(g: &Graph, id: NodeId) -> NodeId {
    g.node(id).parent.unwrap_or(g.root)
}

const CLASSES: [&str; 8] = [
    "move",
    "retarget",
    "resize",
    "replace",
    "bulk",
    "conditional",
    "add",
    "remove",
];

/// One task: (class, brief, our statement, spec for the other interfaces and the referee).
fn task(
    s: &mut LangSession,
    r: &mut Rng,
    class: &str,
    k: usize,
) -> Option<(String, String, Value)> {
    let g = &s.gs.g;
    let full = |i: NodeId| g.path(i);
    match class {
        "move" => {
            let t = pick(
                r,
                &things(g, &["sofa", "table", "bed", "side_table", "bookcase"]),
            );
            let p = g.node(t).params.pose.translation;
            let dx = (r.next_u64() % 61) as f64 / 100.0 - 0.3;
            let dy = (r.next_u64() % 41) as f64 / 100.0 - 0.2;
            let (dx, dy) = if dx.abs() < 0.05 {
                (0.25, dy)
            } else {
                (dx, dy)
            };
            Some((
                format!(
                    "Move {} by ({}, {}, 0) m, together with everything resting on it.",
                    full(t),
                    units::num(dx),
                    units::num(dy)
                ),
                format!(
                    "set {} pos=({},{},{})m",
                    short(g, t),
                    units::num(((p.x + dx) * 1000.0).round() / 1000.0),
                    units::num(((p.y + dy) * 1000.0).round() / 1000.0),
                    units::num((p.z * 1000.0).round() / 1000.0)
                ),
                json!({"target": full(t), "delta": [dx, dy, 0.0]}),
            ))
        }
        "retarget" => {
            let x = pick(r, &things(g, &["vase", "jar", "lamp_l", "lamp_r", "book"]));
            let sups: Vec<NodeId> = things(g, &["table", "bed"])
                .into_iter()
                .filter(|&y| g.node(room_of(g, y)).parent == g.node(room_of(g, x)).parent)
                .collect();
            let y = pick(r, &sups);
            Some((
                format!(
                    "Put {} on {} (resting on its top, touching nothing else).",
                    full(x),
                    full(y)
                ),
                format!("put {} on {}", short(g, x), short(g, y)),
                json!({"target": full(x), "support": full(y)}),
            ))
        }
        "resize" => {
            let t = pick(
                r,
                &things(g, &["table", "chair", "stool", "bed", "wardrobe", "fridge"]),
            );
            let h = s.gs.d.agg(g, t).bounds.map(|(lo, hi)| hi.z - lo.z)?;
            let f = 0.75 + (r.next_u64() % 50) as f64 / 100.0;
            let nh = ((h * f) * 100.0).round() / 100.0;
            Some((
                format!(
                    "Make {} {} cm tall (keep its base and its centre in plan).",
                    full(t),
                    units::num((nh * 100.0).round())
                ),
                format!(
                    "set {} height={}cm",
                    short(g, t),
                    units::num((nh * 100.0).round())
                ),
                json!({"target": full(t), "height": nh}),
            ))
        }
        "replace" => {
            let t = pick(r, &things(g, &["stool", "chair"]));
            let with = if stem(&g.node(t).name) == "stool" {
                "chair"
            } else {
                "stool"
            };
            let p = g.node(t).params.pose.translation;
            Some((
                format!(
                    "Replace {} by a {} (library part lib/{}) at the same place, under the same name.",
                    full(t),
                    with,
                    with
                ),
                format!(
                    "drop {p0}; make {p0} : {with} at=({},{},{})m",
                    units::num((p.x * 1000.0).round() / 1000.0),
                    units::num((p.y * 1000.0).round() / 1000.0),
                    units::num((p.z * 1000.0).round() / 1000.0),
                    p0 = short(g, t)
                ),
                json!({"target": full(t), "part": format!("lib/{with}")}),
            ))
        }
        "bulk" => {
            let c = pick(r, &things(g, &["chair"]));
            let scope = g
                .node(room_of(g, c))
                .parent
                .and_then(|a| g.node(a).parent)?;
            let mat = pick(r, &["oak", "steel", "walnut", "pine"]);
            Some((
                format!("Make every chair under {} {mat}.", full(scope)),
                format!("set {}//chair_* material={mat}", full(scope)),
                json!({"scope": full(scope), "stem": "chair", "material": mat}),
            ))
        }
        "conditional" => {
            let b = pick(r, &things(g, &["book", "jar"]));
            let st = stem(&g.node(b).name).to_string();
            let scope = g.ancestors(b).into_iter().rev().nth(1)?;
            let z = [0.5, 1.0, 1.4][(r.next_u64() % 3) as usize];
            // A degenerate task (nothing matches) is not generated; checked on the plain
            // graph, not through the language.
            let any = g.descendants(scope).into_iter().any(|x| {
                is_thing(g, x)
                    && stem(&g.node(x).name) == st
                    && g.thing_bounds(x).is_some_and(|(lo, _)| lo.z > z)
            });
            if !any {
                return None;
            }
            let mat = pick(r, &["glass", "ceramic", "plastic", "paper"]);
            Some((
                format!(
                    "Under {}, every {st} whose bottom is higher than {} m above the ground becomes {mat}; leave the others.",
                    full(scope),
                    units::num(z)
                ),
                format!("set things in {} where stem={st} and height>{} material={mat}", short(g, scope), m(z)),
                json!({"scope": full(scope), "stem": st, "zmin": z, "material": mat}),
            ))
        }
        "add" => {
            let y = pick(r, &things(g, &["table", "bed"]));
            let room = room_of(g, y);
            let name = format!("lamp_new_{k}");
            Some((
                format!(
                    "Add a new lamp (library part lib/lamp) named {}/{name}, resting on {} and touching nothing else.",
                    full(room),
                    full(y)
                ),
                format!(
                    "make {r}/{name} : lamp; put {r}/{name} on {}",
                    short(g, y),
                    r = short(g, room)
                ),
                json!({"path": format!("{}/{name}", full(room)), "part": "lib/lamp", "support": full(y)}),
            ))
        }
        _ => {
            let t = pick(
                r,
                &things(g, &["side_table", "counter", "wall_shelf", "nightstand"]),
            );
            Some((
                format!(
                    "Remove {} and everything resting on it (directly or on top of those).",
                    full(t)
                ),
                format!("drop {p}; drop things on {p}", p = short(g, t)),
                json!({"target": full(t)}),
            ))
        }
    }
}

fn edits(out: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(out.join("worlds"))?;
    std::fs::create_dir_all(out.join("ours"))?;
    let worlds = [
        ("apartments", 150usize, 21u64, 80usize),
        ("apartments", 1000, 22, 70),
        ("apartments", 10_000, 23, 50),
    ];
    let mut tasks = Vec::new();
    let mut r = Rng::new(2026);
    let mut id = 0;
    for (theme, n, seed, count) in worlds {
        let wname = format!("{theme}_{n}_{seed}");
        let mut base = session(theme, n, seed);
        let things_n = base.gs.d.agg(&base.gs.g, base.gs.g.root).things;
        std::fs::write(
            out.join("worlds").join(format!("{wname}.json")),
            serde_json::to_vec(&export_json(&mut base.gs))?,
        )?;
        let mut made = 0;
        let mut tries = 0;
        while made < count && tries < count * 20 {
            tries += 1;
            let class = CLASSES[id % CLASSES.len()];
            let Some((brief, stmt, spec)) = task(&mut base, &mut r, class, id) else {
                continue;
            };
            let mut s = session(theme, n, seed);
            let t0 = Instant::now();
            let rep = s.call("world", &stmt);
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            if !rep.ok {
                eprintln!("our reference failed ({class}): {stmt}\n{}", rep.text);
            }
            let tid = format!("t{id:03}");
            std::fs::write(
                out.join("ours").join(format!("{tid}.json")),
                serde_json::to_vec(&export_json(&mut s.gs))?,
            )?;
            tasks.push(json!({
                "id": tid, "class": class, "world": wname, "things": things_n,
                "brief": brief, "spec": spec,
                "ours": {"input": stmt, "reply": rep.text, "calls": 1, "ok": rep.ok,
                         "est_in": estimate(&stmt), "est_out": rep.tokens, "ms": ms},
            }));
            id += 1;
            made += 1;
        }
        eprintln!("{wname}: {things_n} things, {made} tasks");
    }
    std::fs::write(out.join("tasks.json"), serde_json::to_vec_pretty(&tasks)?)?;
    Ok(())
}

/// One-node edit latency (parse + apply + diff) by world size.
fn latency(max: usize) {
    println!("| things | load ms | edit ms median | p90 | max | lower+apply | refresh+findings | reply | nodes median | reply tokens median |");
    println!("|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
    for n in [100usize, 1000, 10_000, 100_000] {
        if n > max {
            break;
        }
        let t0 = Instant::now();
        let mut s = session("apartments", n, 31);
        let load = t0.elapsed().as_secs_f64() * 1000.0;
        let tables = things(&s.gs.g, &["table", "sofa", "bookcase"]);
        let mut r = Rng::new(5);
        let mut ms = Vec::new();
        let mut nodes = Vec::new();
        let mut toks = Vec::new();
        let mut ph = [Vec::new(), Vec::new(), Vec::new()];
        let full = std::env::var("LANG_BENCH_FULL").is_ok();
        for k in 0..60 {
            let t = pick(&mut r, &tables);
            let p = if full {
                s.gs.g.path(t)
            } else {
                short(&s.gs.g, t)
            };
            let stmt = match k % 3 {
                0 => format!(
                    "set {p} material={}",
                    ["oak", "pine", "walnut"][(k % 3) % 3]
                ),
                1 => format!("set {p} height={}cm", 60 + k % 40),
                _ => format!("set {p} mass={}kg", 10 + k),
            };
            let t1 = Instant::now();
            let rep = s.call("world", &stmt);
            let e = t1.elapsed().as_secs_f64() * 1000.0;
            assert!(rep.ok, "{stmt}\n{}", rep.text);
            ms.push(e);
            nodes.push(s.gs.last_edit.map_or(0, |x| x.0.total()));
            toks.push(rep.tokens);
            for (j, v) in ph.iter_mut().enumerate() {
                v.push(s.phase_ms[j]);
            }
        }
        for v in &mut ph {
            v.sort_by(f64::total_cmp);
        }
        ms.sort_by(f64::total_cmp);
        nodes.sort_unstable();
        toks.sort_unstable();
        let things_n = s.gs.d.agg(&s.gs.g, s.gs.g.root).things;
        println!(
            "| {things_n} | {load:.0} | {:.2} | {:.2} | {:.2} | {:.2} | {:.2} | {:.2} | {} | {} |",
            ms[ms.len() / 2],
            ms[ms.len() * 9 / 10],
            ms[ms.len() - 1],
            ph[0][30],
            ph[1][30],
            ph[2][30],
            nodes[nodes.len() / 2],
            toks[toks.len() / 2]
        );
    }
}

/// T32: a 5,000-object district from a written programme, then 10 global edits.
fn t32(out: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(out)?;
    let programme = include_str!("t32_programme.txt");
    let g = forma_world::graph::Graph::new("world");
    let rules = forma_world::graph::derive::Rules::from_gravity(forma_world::math::V3::new(
        0.0, 0.0, -9.81,
    ));
    let mut s = LangSession::new(g, rules);
    // The scripted reference: one patch per house (rooms, furniture, books), statements
    // generated from the programme's numbers.
    let mut patches: Vec<String> = Vec::new();
    patches.push("make district : place; rule seed=7".into());
    let (cols, rows) = (8usize, 8usize);
    for i in 0..cols * rows {
        let (cx, cy) = ((i % cols) as f64 * 16.0, (i / cols) as f64 * 14.0);
        let h = format!("district/house_{}", i + 1);
        let big = i % 3 == 0;
        let kw = if big { 4.0 } else { 3.0 };
        let mut p = vec![format!("make {h} : group")];
        p.push(format!(
            "make {h}/living : room 6m x 5m at=({}m,{}m,0m)",
            units::num(cx),
            units::num(cy)
        ));
        p.push(format!(
            "make {h}/kitchen : room {}m x 4m at=({}m,{}m,0m)",
            units::num(kw),
            units::num(cx + 6.5),
            units::num(cy)
        ));
        p.push(format!(
            "make {h}/bedroom : room 5m x 4m at=({}m,{}m,0m)",
            units::num(cx),
            units::num(cy + 6.5)
        ));
        p.push(format!(
            "make {h}/living/table : table at=({}m,{}m,0m)",
            units::num(cx + 3.0),
            units::num(cy + 2.5)
        ));
        p.push(format!(
            "make {h}/living/chair_1 : chair at=({}m,{}m,0m)",
            units::num(cx + 3.0),
            units::num(cy + 1.55)
        ));
        p.push(format!(
            "pattern {h}/living/chair_1 around {h}/living/table count=4 r=110cm"
        ));
        p.push(format!(
            "make {h}/living/sofa : sofa at=({}m,{}m,0m)",
            units::num(cx + 3.0),
            units::num(cy + 4.4)
        ));
        p.push(format!(
            "make {h}/living/shelf : shelf at=({}m,{}m,0m)",
            units::num(cx + 0.6),
            units::num(cy + 4.6)
        ));
        p.push(format!(
            "make {h}/living/shelf/books : books count=18 varied seed={}",
            i + 1
        ));
        p.push(format!(
            "make {h}/kitchen/counter : counter at=({}m,{}m,0m)",
            units::num(cx + 6.5 + kw - 1.1),
            units::num(cy + 3.55)
        ));
        p.push(format!(
            "make {h}/kitchen/counter/jars : jars count=6 seed={}",
            i + 1
        ));
        p.push(format!(
            "make {h}/kitchen/fridge : fridge at=({}m,{}m,0m)",
            units::num(cx + 7.0),
            units::num(cy + 3.45)
        ));
        p.push(format!(
            "make {h}/bedroom/bed : bed at=({}m,{}m,0m)",
            units::num(cx + 2.5),
            units::num(cy + 9.35)
        ));
        p.push(format!(
            "make {h}/bedroom/nightstand : nightstand at=({}m,{}m,0m)",
            units::num(cx + 1.2),
            units::num(cy + 9.9)
        ));
        p.push(format!("make {h}/bedroom/nightstand/lamp : lamp"));
        p.push(format!(
            "make {h}/bedroom/wardrobe : wardrobe at=({}m,{}m,0m)",
            units::num(cx + 4.2),
            units::num(cy + 7.0)
        ));
        p.push(format!(
            "make {h}/bedroom/shelf : shelf at=({}m,{}m,0m)",
            units::num(cx + 4.4),
            units::num(cy + 10.2)
        ));
        p.push(format!(
            "make {h}/bedroom/shelf/books : books count=18 varied seed={}",
            100 + i
        ));
        p.push(format!(
            "make {h}/kitchen/stool_1 : stool at=({}m,{}m,0m)",
            units::num(cx + 6.5 + kw - 1.7),
            units::num(cy + 2.85)
        ));
        p.push(format!("pattern {h}/kitchen/stool_1 grid 3 x 1 step=60cm"));
        patches.push(p.join("\n"));
    }
    let edits = [
        "make each/island : island for each rooms where stem=kitchen and area>=14m2",
        "set chairs material=pine",
        "set tables height=76cm",
        "set things in district where stem=jar material=ceramic",
        "make each/rug : rug 160cm x 120cm for each rooms where stem=living",
        "set wardrobes material=walnut",
        "drop things on district/house_1/kitchen/counter",
        "set beds width=1.8m",
        "set sofas material=leather",
        "rule reach=2.3m",
    ];
    let mut in_tok = 0usize;
    let mut out_tok = 0usize;
    let mut log = Vec::new();
    let t0 = Instant::now();
    for p in &patches {
        let r = s.call("world", p);
        if !r.ok {
            eprintln!("T32 build failed:\n{p}\n{}", r.text);
            std::process::exit(1);
        }
        in_tok += estimate(p);
        out_tok += r.tokens;
        log.push(json!({"input": p, "reply": r.text}));
    }
    let build_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let placed = s.gs.d.agg(&s.gs.g, s.gs.g.root).things;
    let root = s.gs.d.agg(&s.gs.g, s.gs.g.root).clone();
    std::fs::write(
        out.join("built.json"),
        serde_json::to_vec(&export_json(&mut s.gs))?,
    )?;
    let mut ed = Vec::new();
    for (k, e) in edits.iter().enumerate() {
        let before = export_json(&mut s.gs);
        let t1 = Instant::now();
        let r = s.call("world", e);
        let ms = t1.elapsed().as_secs_f64() * 1000.0;
        let after = export_json(&mut s.gs);
        std::fs::write(
            out.join(format!("edit_{k}_before.json")),
            serde_json::to_vec(&before)?,
        )?;
        std::fs::write(
            out.join(format!("edit_{k}_after.json")),
            serde_json::to_vec(&after)?,
        )?;
        ed.push(json!({"edit": e, "ok": r.ok, "reply": r.text, "est_in": estimate(e), "est_out": r.tokens, "ms": ms}));
        log.push(json!({"input": e, "reply": r.text}));
    }
    let fin = s.gs.d.agg(&s.gs.g, s.gs.g.root).clone();
    let mut codes = BTreeMap::new();
    for (c, n) in &fin.codes {
        codes.insert((*c).to_string(), *n);
    }
    let mut codes0 = BTreeMap::new();
    for (c, n) in &root.codes {
        codes0.insert((*c).to_string(), *n);
    }
    let summary = json!({
        "programme": programme, "patches": patches.len(), "placed_things": placed,
        "build_est_in": in_tok, "build_est_out": out_tok, "build_ms": build_ms,
        "findings_after_build": {"fail": root.fails, "warn": root.warns, "codes": codes0},
        "findings_after_edits": {"fail": fin.fails, "warn": fin.warns, "codes": codes},
        "edits": ed, "final_things": fin.things,
    });
    std::fs::write(
        out.join("summary.json"),
        serde_json::to_vec_pretty(&summary)?,
    )?;
    std::fs::write(out.join("transcript.json"), serde_json::to_vec(&log)?)?;
    println!(
        "{}",
        serde_json::to_string_pretty(&summary).unwrap_or_default()
    );
    Ok(())
}

fn corpus(out: &Path) -> std::io::Result<()> {
    use forma_world::lang::corpus;
    std::fs::create_dir_all(out)?;
    let make = || session("apartments", 150, 5);
    let cases = corpus::cases(&make, 11, 45);
    let res = corpus::run(&make, &cases);
    let rows: Vec<Value> = res
        .iter()
        .map(|o| json!({"class": o.case.class, "base": o.case.base, "mutant": o.case.mutant,
                        "error": o.error, "error_est": o.error_tokens, "fix": o.fix, "result": o.result}))
        .collect();
    std::fs::write(out.join("corpus.json"), serde_json::to_vec_pretty(&rows)?)?;
    let ok = res.iter().filter(|o| o.ok()).count();
    println!(
        "{} cases, {} ok ({:.1}%)",
        res.len(),
        ok,
        100.0 * ok as f64 / res.len() as f64
    );
    Ok(())
}

/// Real replies for the doc's examples.
fn demo() {
    let mut s = session("apartments", 10_000, 23);
    for t in [
        "set things where material=wood material=oak",
        "make building_1/floor_1/apt_1/kitchen/island : island",
        "make building_1/floor_1/apt_1/living/wall_shelf/books : books varied seed=7",
        "set building_1/floor_1/apt_1/living/table height=90cm",
        "put building_1/floor_1/apt_1/living/vase on building_1/floor_1/apt_1/living/table",
        "drop building_1/floor_1/apt_1/living/table",
        "make building_1/floor_1/apt_1/kitchen/b : box",
        "set building_1/floor_1/apt_1/living/sofa height=2kg",
    ] {
        let r = s.call("world", t);
        println!(">> {t}\n{}[{} est tokens]", r.text, r.tokens);
    }
}

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let out = arg(&args, "--out").map_or_else(|| PathBuf::from("lang_bench_out"), PathBuf::from);
    match args.get(1).map(String::as_str) {
        Some("edits") => edits(&out),
        Some("latency") => {
            latency(
                arg(&args, "--max")
                    .and_then(|x| x.parse().ok())
                    .unwrap_or(100_000),
            );
            Ok(())
        }
        Some("t32") => t32(&out),
        Some("corpus") => corpus(&out),
        Some("demo") => {
            demo();
            Ok(())
        }
        _ => {
            eprintln!("usage: lang_bench edits|latency|t32|corpus [--out DIR]");
            Ok(())
        }
    }
}
