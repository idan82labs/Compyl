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
use forma_world::graph::session::GReply;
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
                    "set {} pos+=({},{},0)m",
                    short(g, t),
                    units::num(dx),
                    units::num(dy)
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
            Some((
                format!(
                    "Replace {} by a {} (library part lib/{}) at the same place, under the same name.",
                    full(t),
                    with,
                    with
                ),
                format!("set {} part={with}", short(g, t)),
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
                format!("set things in {} where stem={st} and elevation>{} material={mat}", short(g, scope), m(z)),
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
                format!("drop {p}; drop things above {p}", p = short(g, t)),
                json!({"target": full(t)}),
            ))
        }
    }
}

/// Sends a patch as an agent would: a destructive one is answered with its dry run first
/// then `confirm` applies it. Returns the last reply and (all inputs, all replies, calls).
fn send(s: &mut LangSession, stmt: &str) -> (GReply, (String, String, usize)) {
    let r = s.call("world", stmt);
    if r.text.starts_with("ERR CONFIRM") {
        let r2 = s.call("world", "confirm");
        let io = (
            format!("{stmt}\nconfirm"),
            format!("{}\n{}", r.text, r2.text),
            2,
        );
        return (r2, io);
    }
    let io = (stmt.to_string(), r.text.clone(), 1);
    (r, io)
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
            let (rep, sent) = send(&mut s, &stmt);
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
                "ours": {"input": sent.0, "reply": sent.1, "calls": sent.2, "ok": rep.ok,
                         "est_in": estimate(&sent.0), "est_out": estimate(&sent.1), "ms": ms},
            }));
            id += 1;
            made += 1;
        }
        eprintln!("{wname}: {things_n} things, {made} tasks");
    }
    std::fs::write(out.join("tasks.json"), serde_json::to_vec_pretty(&tasks)?)?;
    Ok(())
}

// ----------------------------------------------------------------------------------------
// Foreign worlds (bench/world/foreign_dev): tasks chosen from geometry and structure only —
// no theme, name or property of a particular author is used.
// ----------------------------------------------------------------------------------------

fn import(v: &Value) -> LangSession {
    let (g, r) = forma_world::lang::import::from_export(v).expect("importable world");
    LangSession::new(g, r)
}

struct Pools {
    things: Vec<NodeId>,
    supports: Vec<NodeId>,
    smalls: Vec<NodeId>,
    movers: Vec<NodeId>,
    resizable: Vec<NodeId>,
    carriers: Vec<NodeId>,
    uses: Vec<NodeId>,
    lib: Vec<NodeId>,
}

fn pools(s: &mut LangSession) -> Pools {
    let g = &s.gs.g;
    let ids: Vec<NodeId> = (0..g.nodes.len() as u32)
        .map(NodeId)
        .filter(|&i| g.node(i).alive && is_thing(g, i) && !g.node(i).library)
        .collect();
    let mut p = Pools {
        things: ids.clone(),
        supports: Vec::new(),
        smalls: Vec::new(),
        movers: Vec::new(),
        resizable: Vec::new(),
        carriers: Vec::new(),
        uses: Vec::new(),
        lib: Vec::new(),
    };
    for i in 0..g.nodes.len() as u32 {
        let id = NodeId(i);
        let n = g.node(id);
        if n.alive
            && n.library
            && n.kind == forma_world::graph::Kind::Part
            && n.params.geom.is_some()
        {
            p.lib.push(id);
        }
    }
    for &t in &ids {
        let Some((lo, hi)) = s.gs.d.agg(&s.gs.g, t).bounds else {
            continue;
        };
        let d = hi - lo;
        let carried = s.gs.d.local(&s.gs.g, t).carried.len();
        let dynamic = s.gs.g.node(t).params.role == Some(forma_world::types::BodyKind::Dynamic);
        if d.x >= 0.5
            && d.y >= 0.4
            && hi.z >= 0.4
            && hi.z <= 1.3
            && carried <= 3
            && d.x <= 3.0
            && d.y <= 3.0
        {
            p.supports.push(t);
        }
        if dynamic && d.x.max(d.y) <= 0.5 && d.z <= 0.6 && carried == 0 {
            p.smalls.push(t);
        }
        if dynamic && d.x.max(d.y) >= 0.3 && d.x.max(d.y) <= 2.5 {
            p.movers.push(t);
        }
        // Upright things only: "tall" is ambiguous for a thing lying on its side.
        let q = s.gs.g.node(t).params.pose.rotation;
        if d.z >= 0.3
            && d.z <= 2.5
            && d.x <= 3.0
            && d.y <= 3.0
            && q.x.abs() < 1e-6
            && q.y.abs() < 1e-6
        {
            p.resizable.push(t);
        }
        if carried > 0 && d.x <= 3.0 && d.y <= 3.0 {
            p.carriers.push(t);
        }
        if s.gs.g.node(t).kind == forma_world::graph::Kind::Use {
            p.uses.push(t);
        }
    }
    p
}

/// The candidate sharing the longest path prefix with `x` (ties: the seed decides).
fn near_in_tree(g: &Graph, r: &mut Rng, x: NodeId, c: &[NodeId]) -> Option<NodeId> {
    let px = g.path(x);
    let common = |y: NodeId| -> usize {
        g.path(y)
            .split('/')
            .zip(px.split('/'))
            .take_while(|(a, b)| a == b)
            .count()
    };
    let best = c.iter().filter(|&&y| y != x).map(|&y| common(y)).max()?;
    let v: Vec<NodeId> = c
        .iter()
        .copied()
        .filter(|&y| y != x && common(y) == best)
        .collect();
    (!v.is_empty()).then(|| pick(r, &v))
}

/// Whether `x` has a free spot on `y`'s top (feasibility of a task, from geometry).
fn fits_on(s: &mut LangSession, x: NodeId, y: NodeId) -> bool {
    let Some((lo, hi)) = s.gs.d.agg(&s.gs.g, x).bounds else {
        return false;
    };
    forma_world::lang::place::spot_on_top_ignoring(&s.gs.g, &mut s.gs.d, y, (hi - lo) * 0.5, &[x])
        .is_some()
}

fn base_centre(s: &mut LangSession, t: NodeId) -> Option<[f64; 3]> {
    let (lo, hi) = s.gs.d.agg(&s.gs.g, t).bounds?;
    Some([(lo.x + hi.x) * 0.5, (lo.y + hi.y) * 0.5, lo.z])
}

fn r3(x: f64) -> String {
    units::num((x * 1000.0).round() / 1000.0)
}

fn ftask(
    s: &mut LangSession,
    r: &mut Rng,
    class: &str,
    k: usize,
) -> Option<(String, String, Value)> {
    let p = pools(s);
    let need = match class {
        "move" => p.movers.len() + p.supports.len(),
        "retarget" | "add" => p.smalls.len().min(p.supports.len()),
        "resize" => p.resizable.len(),
        "replace" => p.uses.len().min(p.lib.len().saturating_sub(1)),
        "bulk" | "conditional" => p.things.len(),
        _ => p.carriers.len() + p.movers.len(),
    };
    if need == 0 {
        return None;
    }
    let g = &s.gs.g;
    let full = |i: NodeId| g.path(i);
    match class {
        "move" => {
            let t = pick(
                r,
                if p.movers.is_empty() {
                    &p.supports
                } else {
                    &p.movers
                },
            );
            let dx = (r.next_u64() % 41) as f64 / 100.0 - 0.2;
            let dy = (r.next_u64() % 41) as f64 / 100.0 - 0.2;
            let (dx, dy) = if dx.abs() < 0.03 { (0.1, dy) } else { (dx, dy) };
            Some((
                format!(
                    "Move {} by ({}, {}, 0) m, together with everything resting on it.",
                    full(t),
                    units::num(dx),
                    units::num(dy)
                ),
                format!("set {} pos+=({},{},0)m", short(g, t), r3(dx), r3(dy)),
                json!({"target": full(t), "delta": [dx, dy, 0.0]}),
            ))
        }
        "retarget" => {
            let x = pick(r, &p.smalls);
            let y = near_in_tree(g, r, x, &p.supports)?;
            if s.gs.d.local(g, x).supports.contains(&y) || !fits_on(s, x, y) {
                return None;
            }
            let g = &s.gs.g;
            let full = |i: NodeId| g.path(i);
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
            let t = pick(r, &p.resizable);
            let h = s.gs.d.agg(g, t).bounds.map(|(lo, hi)| hi.z - lo.z)?;
            let nh = ((h * (0.8 + (r.next_u64() % 40) as f64 / 100.0)) * 100.0).round() / 100.0;
            let cm = units::num((nh * 100.0).round());
            Some((
                format!(
                    "Make {} {cm} cm tall (keep its base and its centre in plan).",
                    full(t)
                ),
                format!("set {} height={cm}cm", short(g, t)),
                json!({"target": full(t), "height": nh}),
            ))
        }
        "replace" => {
            let u = pick(r, &p.uses);
            let cur = s.gs.g.node(u).params.part?;
            let alts: Vec<NodeId> = p.lib.iter().copied().filter(|&q| q != cur).collect();
            let q = pick(r, &alts);
            let b = base_centre(s, u)?;
            let full = |i: NodeId| s.gs.g.path(i);
            let g = &s.gs.g;
            Some((
                format!(
                    "Replace {} by a use of library part {} with the same bottom centre ({}, {}, {}) m, under the same name.",
                    full(u), g.path(q), r3(b[0]), r3(b[1]), r3(b[2])
                ),
                format!("set {} part={}", short(g, u), g.path(q)),
                json!({"target": full(u), "part": g.path(q), "base": b}),
            ))
        }
        "bulk" | "conditional" => {
            // A scope (container) holding >= 3 things of one stem.
            let t = pick(r, &p.things);
            let st = stem(&g.node(t).name).to_string();
            let mut scope = g.node(t).parent?;
            for a in g.ancestors(t) {
                let n = g
                    .descendants(a)
                    .into_iter()
                    .filter(|&x| {
                        is_thing(g, x) && !g.node(x).library && stem(&g.node(x).name) == st
                    })
                    .count();
                if n >= 3 && a != g.root {
                    scope = a;
                    break;
                }
            }
            let members: Vec<NodeId> = g
                .descendants(scope)
                .into_iter()
                .filter(|&x| is_thing(g, x) && stem(&g.node(x).name) == st)
                .collect();
            if members.len() < 3 || st.contains(['"', ' ']) {
                return None;
            }
            let mat = pick(r, &["oak", "steel", "walnut", "glass"]);
            if class == "bulk" {
                return Some((
                    format!(
                        "Make every thing named {st}_<n> or {st} under {} {mat}.",
                        full(scope)
                    ),
                    format!(
                        "set things in {} where stem={st} material={mat}",
                        short(g, scope)
                    ),
                    json!({"scope": full(scope), "stem": st, "material": mat}),
                ));
            }
            let mut zs: Vec<f64> = members
                .iter()
                .filter_map(|&x| g.thing_bounds(x).map(|b| b.0.z))
                .collect();
            zs.sort_by(f64::total_cmp);
            let z = ((zs[zs.len() / 2] - 0.05) * 100.0).round() / 100.0;
            if !zs.iter().any(|&v| v > z) {
                return None;
            }
            Some((
                format!("Under {}, every thing named {st}_<n> or {st} whose bottom is higher than {} m above the ground becomes {mat}; leave the others.", full(scope), units::num(z)),
                format!("set things in {} where stem={st} and elevation>{} material={mat}", short(g, scope), m(z)),
                json!({"scope": full(scope), "stem": st, "zmin": z, "material": mat}),
            ))
        }
        "add" => {
            let src = pick(r, &p.smalls);
            let y = near_in_tree(g, r, src, &p.supports)?;
            if !fits_on(s, src, y) {
                return None;
            }
            let g = &s.gs.g;
            let full = |i: NodeId| g.path(i);
            let room = g.node(y).parent?;
            let name = format!("{}_new_{k}", stem(&g.node(src).name));
            Some((
                format!(
                    "Add a copy of {} named {}/{name}, resting on {} and touching nothing else.",
                    full(src),
                    full(room),
                    full(y)
                ),
                format!(
                    "make {r0}/{name} : like {}; put {r0}/{name} on {}",
                    short(g, src),
                    short(g, y),
                    r0 = short(g, room)
                ),
                json!({"path": format!("{}/{name}", full(room)), "copy_of": full(src), "support": full(y)}),
            ))
        }
        _ => {
            let t = pick(
                r,
                if p.carriers.is_empty() {
                    &p.movers
                } else {
                    &p.carriers
                },
            );
            Some((
                format!(
                    "Remove {} and everything resting on it (directly or on top of those).",
                    full(t)
                ),
                format!("drop {p0}; drop things above {p0}", p0 = short(g, t)),
                json!({"target": full(t)}),
            ))
        }
    }
}

fn edits_foreign(dir: &Path, out: &Path, per_class: usize) -> std::io::Result<()> {
    std::fs::create_dir_all(out.join("worlds"))?;
    std::fs::create_dir_all(out.join("ours"))?;
    let mut files: Vec<PathBuf> = std::fs::read_dir(dir)?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| {
            let n = p.file_name().and_then(|x| x.to_str()).unwrap_or("");
            n.ends_with(".json") && !n.ends_with(".clean.json") && !n.ends_with(".truth.json")
        })
        .collect();
    files.sort();
    let mut tasks = Vec::new();
    let mut r = Rng::new(2027);
    let mut id = 0;
    for f in files {
        let wname = f
            .file_stem()
            .and_then(|x| x.to_str())
            .unwrap_or("w")
            .to_string();
        let text = std::fs::read_to_string(&f)?;
        let v: Value = serde_json::from_str(&text)?;
        std::fs::write(out.join("worlds").join(format!("{wname}.json")), &text)?;
        let mut base = import(&v);
        let things_n = base.gs.d.agg(&base.gs.g, base.gs.g.root).things;
        let mut made = 0;
        for class in CLASSES {
            let mut n = 0;
            let mut tries = 0;
            while n < per_class && tries < 50 {
                tries += 1;
                let Some((brief, stmt, spec)) = ftask(&mut base, &mut r, class, id) else {
                    continue;
                };
                let mut s = import(&v);
                let t0 = Instant::now();
                let (rep, sent) = send(&mut s, &stmt);
                let ms = t0.elapsed().as_secs_f64() * 1000.0;
                if !rep.ok {
                    eprintln!(
                        "our reference failed ({class}, {wname}): {stmt}\n{}",
                        rep.text
                    );
                }
                let tid = format!("f{id:03}");
                std::fs::write(
                    out.join("ours").join(format!("{tid}.json")),
                    serde_json::to_vec(&export_json(&mut s.gs))?,
                )?;
                tasks.push(json!({
                    "id": tid, "class": class, "world": wname, "things": things_n,
                    "brief": brief, "spec": spec,
                    "ours": {"input": sent.0, "reply": sent.1, "calls": sent.2, "ok": rep.ok,
                             "est_in": estimate(&sent.0), "est_out": estimate(&sent.1), "ms": ms},
                }));
                id += 1;
                n += 1;
                made += 1;
            }
        }
        eprintln!("{wname}: {things_n} things, {made} tasks");
    }
    std::fs::write(out.join("tasks.json"), serde_json::to_vec_pretty(&tasks)?)?;
    Ok(())
}

/// One-node edit latency (parse + apply + diff) by world size.
fn latency_graph(max: usize) {
    use forma_world::graph::session::GraphSession;
    println!("| things | edit ms median (graph session only) | p90 | max |");
    println!("|---:|---:|---:|---:|");
    for n in [100usize, 1000, 10_000, 100_000] {
        if n > max {
            break;
        }
        let w = gen::generate("apartments", n, 31, false).expect("gen");
        let mut gs = GraphSession::new(w.graph, w.rules);
        let tables = things(&gs.g, &["table", "sofa", "bookcase"]);
        let mut r = Rng::new(5);
        let mut ms = Vec::new();
        for k in 0..60 {
            let t = pick(&mut r, &tables);
            let p = short(&gs.g, t);
            let stmt = match k % 2 {
                0 => format!("set {p} material={}", ["oak", "pine", "walnut"][k % 3]),
                _ => format!("set {p} mass={}", 10 + k),
            };
            let t1 = Instant::now();
            let rep = gs.call("world", &stmt);
            ms.push(t1.elapsed().as_secs_f64() * 1000.0);
            assert!(rep.ok, "{stmt}\n{}", rep.text);
        }
        ms.sort_by(f64::total_cmp);
        let things_n = gs.d.agg(&gs.g, gs.g.root).things;
        println!(
            "| {things_n} | {:.2} | {:.2} | {:.2} |",
            ms[ms.len() / 2],
            ms[ms.len() * 9 / 10],
            ms[ms.len() - 1]
        );
    }
}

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
/// The T32 programme's scripted reference: one patch per house (rooms, furniture, books),
/// statements generated from the programme's numbers; the district's west edge at `x0`.
fn t32_patches(x0: f64) -> Vec<String> {
    let mut patches: Vec<String> = Vec::new();
    patches.push("make district : place; rule seed=7".into());
    let (cols, rows) = (8usize, 8usize);
    for i in 0..cols * rows {
        let (cx, cy) = (x0 + (i % cols) as f64 * 16.0, (i / cols) as f64 * 14.0);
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
    patches
}

/// Cold start: a 10^4-thing world (apartments, 9,850 things) with the T32 district half
/// built beside it. A scripted agent that lost its context knows only the programme; it sends
/// `ask resume`, reads the reply (budget 500), finds where the build stopped from the patches
/// listed there, and continues. The result must equal the uninterrupted build.
fn coldstart(out: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(out)?;
    let patches = t32_patches(300.0);
    let goal = "goal build the T32 district: 64 houses, one patch per house";
    let fail = |p: &str, t: &str| std::io::Error::other(format!("{p}\n{t}"));
    let run = |upto: usize| -> std::io::Result<LangSession> {
        let mut s = session("apartments", 10_000, 23);
        let _ = s.call("world", goal);
        for p in &patches[..upto] {
            let r = s.call("world", p);
            if !r.ok {
                return Err(fail(p, &r.text));
            }
        }
        Ok(s)
    };
    // The reference: uninterrupted.
    let full = run(patches.len())?;
    let want = full.gs.g.content_hash();
    // Interrupted after house 32 (patch 0 makes the district, 1..=64 one house each).
    let mut s = run(33)?;
    let things_half = s.gs.d.agg(&s.gs.g, s.gs.g.root).things;
    let r = s.call("ask", "resume");
    // The agent: the highest house number in the listed patches is the last one built.
    let last = r
        .text
        .lines()
        .filter_map(|l| l.split("district/house_").nth(1))
        .filter_map(|t| {
            t.chars()
                .take_while(char::is_ascii_digit)
                .collect::<String>()
                .parse::<usize>()
                .ok()
        })
        .max()
        .unwrap_or(0);
    for p in &patches[last + 1..] {
        let r2 = s.call("world", p);
        if !r2.ok {
            return Err(fail(p, &r2.text));
        }
    }
    let same = s.gs.g.content_hash() == want;
    let summary = json!({
        "things_at_interruption": things_half,
        "things_final": s.gs.d.agg(&s.gs.g, s.gs.g.root).things,
        "resume_reply": r.text,
        "resume_est_tokens": r.tokens,
        "last_house_read": last,
        "continued_with_patches": patches.len() - (last + 1),
        "same_hash_as_uninterrupted": same,
    });
    std::fs::write(
        out.join("coldstart.json"),
        serde_json::to_vec_pretty(&summary)?,
    )?;
    println!("{}", serde_json::to_string_pretty(&summary)?);
    if same {
        Ok(())
    } else {
        Err(std::io::Error::other(
            "the resumed build differs from the uninterrupted one",
        ))
    }
}

/// The verifier's office campus (tests/lang_verify_t32.rs: 13 x 10 offices, the same
/// objects at the same places, the same 10 edits) written with the language's own means: a
/// scope block per room (paths relative to it), `make each/lamp : lamp for each desks` for the
/// six lamps. Output in the verifier's format, so `verify/t32v_check.py` grades it unchanged;
/// destructive edits are confirmed (`confirm`, logged under the edit).
fn campus(out: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(out)?;
    let office = |k: usize, x: f64, y: f64| -> String {
        let f = |v: f64| units::num((v * 1000.0).round() / 1000.0);
        [
            format!("make campus/o_{k} : group"),
            format!(
                "make campus/o_{k}/room : room 8m x 6m at=({}m,{}m,0m)",
                f(x),
                f(y)
            ),
            format!("  make desk : desk at=({}m,{}m,0m)", f(x + 1.5), f(y + 1.5)),
            "  pattern desk grid 3 x 2 step=2.2m".to_string(),
            format!(
                "  make chair : chair at=({}m,{}m,0m)",
                f(x + 1.5),
                f(y + 2.4)
            ),
            "  pattern chair grid 3 x 2 step=2.2m".to_string(),
            format!(
                "  make shelf : shelf at=({}m,{}m,0m)",
                f(x + 7.2),
                f(y + 5.5)
            ),
            format!(
                "  make shelf2 : shelf at=({}m,{}m,0m)",
                f(x + 6.1),
                f(y + 5.5)
            ),
            format!("  make shelf/books : books count=4 varied seed={k}"),
            format!(
                "  make shelf2/books : books count=4 varied seed={}",
                k + 100
            ),
            format!(
                "  make cabinet : cabinet at=({}m,{}m,0m)",
                f(x + 0.6),
                f(y + 5.5)
            ),
            format!(
                "  make plant : plant at=({}m,{}m,0m)",
                f(x + 7.4),
                f(y + 0.8)
            ),
            format!(
                "  make crate : crate at=({}m,{}m,0m)",
                f(x + 4.0),
                f(y + 5.5)
            ),
            "  pattern crate grid 2 x 1 step=60cm".to_string(),
            "  make each/lamp : lamp for each desks".to_string(),
        ]
        .join("\n")
    };
    let mut s = LangSession::new(
        Graph::new("world"),
        forma_world::graph::derive::Rules::from_gravity(forma_world::math::V3::new(
            0.0, 0.0, -9.81,
        )),
    );
    let mut patches = vec!["make campus : place; rule seed=11".to_string()];
    for k in 0..130 {
        let (x, y) = ((k % 13) as f64 * 10.0, (k / 13) as f64 * 8.0);
        patches.push(office(k + 1, x, y));
    }
    let edits = [
        "set lamps material=steel",
        "set desks height=72cm",
        "set things in campus where stem=book material=leather",
        "drop things on campus/o_3/room/shelf",
        "make each/rug : rug 2m x 1.5m for each rooms where area>=40m2",
        "set chairs in campus where x>50m material=pine",
        "set crates role=static",
        "set plants scale=1.3",
        "set cabinets material=steel",
        "rule door_clear=1m",
    ];
    let mut log = String::new();
    let t0 = Instant::now();
    for p in &patches {
        let r = s.call("world", p);
        log.push_str(&format!(
            ">>> {}\nok={}\n{}\n",
            p.replace('\n', "; "),
            r.ok,
            r.text
        ));
        if !r.ok {
            return Err(std::io::Error::other(format!("{p}\n{}", r.text)));
        }
    }
    let build_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let a0 = s.gs.d.agg(&s.gs.g, s.gs.g.root).clone();
    log.push_str(&format!(
        "BUILD fails={} warns={} things={} build_ms={build_ms:.0}\n",
        a0.fails, a0.warns, a0.things
    ));
    std::fs::write(
        out.join("export_0.json"),
        export_json(&mut s.gs).to_string(),
    )?;
    for (i, e) in edits.iter().enumerate() {
        let (r, sent) = send(&mut s, e);
        log.push_str(&format!(">>> EDIT {e}\nok={}\n{}\n", r.ok, sent.1));
        std::fs::write(
            out.join(format!("export_{}.json", i + 1)),
            export_json(&mut s.gs).to_string(),
        )?;
    }
    let a = s.gs.d.agg(&s.gs.g, s.gs.g.root).clone();
    log.push_str(&format!(
        "FINAL fails={} warns={} things={} build_ms={build_ms:.0}\n",
        a.fails, a.warns, a.things
    ));
    std::fs::write(out.join("log.txt"), log)?;
    let p: Vec<String> = patches
        .iter()
        .cloned()
        .chain(edits.iter().map(|e| e.to_string()))
        .collect();
    std::fs::write(out.join("patches.json"), serde_json::to_string(&p)?)?;
    Ok(())
}

fn t32(out: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(out)?;
    let programme = include_str!("t32_programme.txt");
    let g = forma_world::graph::Graph::new("world");
    let rules = forma_world::graph::derive::Rules::from_gravity(forma_world::math::V3::new(
        0.0, 0.0, -9.81,
    ));
    let mut s = LangSession::new(g, rules);
    let patches = t32_patches(0.0);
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
        let (r, sent) = send(&mut s, e);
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
        ed.push(json!({"edit": e, "ok": r.ok, "reply": sent.1, "calls": sent.2, "est_in": estimate(&sent.0), "est_out": estimate(&sent.1), "ms": ms}));
        log.push(json!({"input": sent.0, "reply": sent.1}));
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
        Some("edits") => match arg(&args, "--foreign") {
            Some(d) => edits_foreign(
                Path::new(&d),
                &out,
                arg(&args, "--per-class")
                    .and_then(|x| x.parse().ok())
                    .unwrap_or(2),
            ),
            None => edits(&out),
        },
        Some("latency") => {
            latency(
                arg(&args, "--max")
                    .and_then(|x| x.parse().ok())
                    .unwrap_or(100_000),
            );
            Ok(())
        }
        // The same one-node edits through the graph session alone (no lang): what the graph
        // memo layer costs by itself (`latency_repro.sh` runs both).
        Some("latency-graph") => {
            latency_graph(
                arg(&args, "--max")
                    .and_then(|x| x.parse().ok())
                    .unwrap_or(100_000),
            );
            Ok(())
        }
        Some("t32") => t32(&out),
        Some("coldstart") => coldstart(&out),
        Some("campus") => campus(&out),
        Some("corpus") => corpus(&out),
        Some("demo") => {
            demo();
            Ok(())
        }
        // `repl [N] [SEED]`: one patch per stdin line on a fresh apartments world (each line
        // on its own fresh world when it starts with `!`), reply printed.
        Some("repl") => {
            let n: usize = args.get(2).and_then(|x| x.parse().ok()).unwrap_or(150);
            let seed: u64 = args.get(3).and_then(|x| x.parse().ok()).unwrap_or(4);
            let mut s = session("apartments", n, seed);
            for l in std::io::stdin().lines().map_while(Result::ok) {
                let (fresh, t) = match l.strip_prefix('!') {
                    Some(t) => (true, t.to_string()),
                    None => (false, l.clone()),
                };
                if fresh {
                    s = session("apartments", n, seed);
                }
                let r = s.call("world", &t.replace("\\n", "\n"));
                println!(">> {t}\n{}", r.text);
            }
            Ok(())
        }
        _ => {
            eprintln!("usage: lang_bench edits|latency|t32|corpus [--out DIR]");
            Ok(())
        }
    }
}
