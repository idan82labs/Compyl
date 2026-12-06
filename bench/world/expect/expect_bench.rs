//! Track `expect` bench runner (`cargo run --release -p forma-world --example expect_bench`).
//!
//! ```text
//! expect_bench package DIR        T30 and T31 packages for real agents (worlds as JSON, questions
//!                                 without truth, truth apart, fix briefs, prose goals, edits)
//! expect_bench check-t31 WORLD    the independent requirement checks on an exported world
//! expect_bench check-t30 WORLD    the 20 fix-task checks on an exported world
//! expect_bench grade-t30 ANSWERS  grades {"answers":[{"id":1,"answer":...}]} against the truth
//! expect_bench scale [MAX]        query and expectation timings at 10^2..MAX things
//! expect_bench foreign WORLD OUT   the scripted set-query reference on a plain export: calls,
//!                                 reply tokens, and the claims ("<kind> <path>") it derives
//! expect_bench own [N]            the same reference on this engine's generated worlds with
//!                                 defects planted by an independent JSON planter
//! expect_bench propose-eval DIR    proposals made on each defective world, checked in its
//!                                 clean world (foreign split DIR, and own worlds): how often
//!                                 a proposal is the author's intent, by stated confidence
//! ```

use std::collections::BTreeMap;
use std::time::Instant;

use forma_world::expect::bench::{check_export, t31_edits, t31_world, T31_PROSE};
use forma_world::expect::session::ExpectSession;
use forma_world::expect::t30;
use forma_world::graph::bench::export_json;
use forma_world::graph::gen::generate;
use forma_world::graph::session::GraphSession;
use serde_json::{json, Value};

fn write(dir: &std::path::Path, name: &str, v: &Value) {
    let p = dir.join(name);
    std::fs::write(&p, serde_json::to_string_pretty(v).expect("json")).expect("write");
    println!("wrote {}", p.display());
}

fn package(dir: &str) {
    let root = std::path::Path::new(dir);
    let d30 = root.join("t30");
    let d31 = root.join("t31");
    std::fs::create_dir_all(&d30).expect("dir");
    std::fs::create_dir_all(&d31).expect("dir");
    // T30.
    let (g, rules, truth, cams) = t30::world();
    let mut gs = GraphSession::new(g, rules);
    let v = export_json(&mut gs);
    let qs = t30::questions(&v, &cams);
    let (q, t) = t30::package(&qs, &cams);
    write(&d30, "world.json", &v);
    write(&d30, "questions.json", &q);
    write(&d30, "truth.json", &t);
    let tasks = t30::fix_tasks(&truth);
    let tj: Vec<Value> = tasks
        .iter()
        .map(|t| json!({"id": t.id, "brief": t.brief}))
        .collect();
    write(&d30, "fix_tasks.json", &json!({"tasks": tj}));
    // T31.
    let (g, rules) = t31_world();
    let mut gs = GraphSession::new(g, rules);
    write(&d31, "world.json", &export_json(&mut gs));
    write(
        &d31,
        "sessions.json",
        &json!({"requirements": T31_PROSE, "edits": t31_edits()}),
    );
}

fn read(p: &str) -> Value {
    serde_json::from_slice(&std::fs::read(p).expect("read")).expect("json")
}

fn scale(max: usize) {
    println!("| things | build s | distance ms (first / repeat) | clearance ms | supported ms | between ms | touching 0.5 m ms | expect add ms | edit total ms (expectation re-check) | units/edit |");
    println!("|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
    let mut n = 100;
    while n <= max {
        let t0 = Instant::now();
        let w = generate("apartments", n, 5, false).expect("theme");
        let gs = GraphSession::new(w.graph, w.rules);
        let mut s = ExpectSession::new(gs, None);
        let build = t0.elapsed().as_secs_f64();
        let things = s.things().len();
        let a = "building_1/floor_1/apt_1";
        let time = |s: &mut ExpectSession, q: &str| {
            let reps = 20;
            let mut v = Vec::new();
            s.cache.names_changed();
            let t = Instant::now();
            let r = s.call("ask", q);
            let first = t.elapsed().as_secs_f64() * 1000.0;
            assert!(r.ok, "{q}: {}", r.text);
            for _ in 0..reps {
                let t = Instant::now();
                let r = s.call("ask", q);
                v.push(t.elapsed().as_secs_f64() * 1000.0);
                assert!(r.ok, "{q}: {}", r.text);
            }
            v.sort_by(f64::total_cmp);
            (first, v[reps / 2])
        };
        let d = time(
            &mut s,
            &format!("distance {a}/living/chair_1 to {a}/living/table"),
        );
        let c = time(&mut s, &format!("clearance {a}/living/chair_2"));
        let su = time(&mut s, &format!("supported {a}/living/vase"));
        let b = time(
            &mut s,
            &format!("between {a}/living/sofa and {a}/living/table"),
        );
        let to = time(&mut s, &format!("touching {a}/living/table tol=0.5m"));
        let t1 = Instant::now();
        for t in [
            format!("expect {a}/kitchen has 3 stools"),
            format!("expect {a}/living/chair_* clear"),
            format!("expect gap {a}/living/chair_1 to {a}/living/table >= 0.1m"),
            format!("expect {a}/living/vase stable under 1kg"),
            format!("expect {a}/living/book_* on {a}/living/wall_shelf"),
        ] {
            s.call("world", &t);
        }
        let add = t1.elapsed().as_secs_f64() * 1000.0 / 5.0;
        let mut e = Vec::new();
        let mut rc = Vec::new();
        let mut units = 0;
        for k in 0..20 {
            let dx = if k % 2 == 0 { 0.01 } else { -0.01 };
            let t = Instant::now();
            s.call("world", &format!("move {a}/living/chair_1 by ({dx},0,0)"));
            e.push(t.elapsed().as_secs_f64() * 1000.0);
            rc.push(s.last_ms);
            units += s.last.units;
        }
        e.sort_by(f64::total_cmp);
        rc.sort_by(f64::total_cmp);
        let f = |x: (f64, f64)| format!("{:.3} / {:.3}", x.0, x.1);
        println!(
            "| {things} | {build:.2} | {} | {} | {} | {} | {} | {add:.2} | {:.3} ({:.3} re-check) | {:.1} |",
            f(d),
            f(c),
            f(su),
            f(b),
            f(to),
            e[10],
            rc[10],
            units as f64 / 20.0
        );
        n *= 10;
    }
}

/// The scripted reference on a foreign world: four set questions, claims read off the reply
/// lines (as an agent would: the first word names the thing, the second the attribute).
fn foreign(world: &str, out: &str) {
    let v = read(world);
    if let Ok(qs) = std::env::var("FOREIGN_Q") {
        let (g, rules) = forma_world::query::import::from_export(&v).expect("import");
        let mut s = ExpectSession::new(GraphSession::new(g, rules), None);
        for q in qs.split(';') {
            let (tool, t) = q.trim().split_once(' ').unwrap_or(("ask", q));
            println!("> {tool} {t}\n{}", s.call(tool, t).text);
        }
        return;
    }
    let (claims, stats, fixed) = reference(&v);
    std::fs::write(out, format!("{}\n", claims.join("\n"))).expect("write");
    std::fs::write(
        format!("{out}.fixed.json"),
        serde_json::to_string(&fixed).expect("json"),
    )
    .expect("write");
    println!("{stats}");
}

/// The scripted reference on a plain export: four set questions; claims read off the reply
/// lines as an agent would (the first word names the thing, the second the attribute).
fn reference(v: &Value) -> (Vec<String>, Value, Value) {
    let (g, rules) = forma_world::query::import::from_export(v).expect("import");
    let before = g.clone();
    let t0 = Instant::now();
    let mut s = ExpectSession::new(GraphSession::new(g, rules), None);
    let open_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let mut claims: Vec<String> = Vec::new();
    let mut calls = 0;
    let mut tokens = 0;
    let mut low = 0;
    let mut per_q: Vec<(String, f64)> = Vec::new();
    let mut fixes: Vec<String> = Vec::new();
    let t1 = Instant::now();
    for q in [
        "outliers budget=4000",
        "attachments budget=1000",
        "loads budget=1000",
        "entry budget=1000",
    ] {
        let tq = Instant::now();
        let mut r = s.call("ask", q);
        // Follow the cut line's pages, as an agent would.
        let mut text = r.text.clone();
        while let Some(more) = r
            .text
            .lines()
            .last()
            .and_then(|l| l.split_once("-> ask more "))
            .map(|x| format!("more {}", x.1.trim()))
        {
            r = s.call("ask", &more);
            calls += 1;
            text.push_str(&r.text);
            text.push('\n');
        }
        r.text = text;
        per_q.push((
            q.split_whitespace().next().unwrap_or("").to_string(),
            tq.elapsed().as_secs_f64() * 1000.0,
        ));
        calls += 1;
        tokens += forma_world::graph::tokens::estimate(&r.text);
        if std::env::var("FOREIGN_TRACE").is_ok() {
            println!("> ask {q}\n{}", r.text);
        }
        for line in r.text.lines().skip(1) {
            let mut w = line.split_whitespace();
            let (Some(name), Some(attr)) = (w.next(), w.next()) else {
                continue;
            };
            let Ok(id) = s.gs.g.resolve(name) else {
                continue;
            };
            let path = s.gs.g.path(id);
            let conf: f64 = line
                .rsplit_once("conf ")
                .and_then(|x| x.1.trim().parse().ok())
                .unwrap_or(1.0);
            let min: f64 = std::env::var("CONF_MIN")
                .ok()
                .and_then(|x| x.parse().ok())
                .unwrap_or(0.5);
            if conf < min {
                low += 1;
                continue;
            }
            if let Some(f) = line.split(" -> world ").nth(1) {
                let f = f
                    .rsplit_once(" conf ")
                    .map_or(f, |x| x.0)
                    .trim()
                    .to_string();
                if !fixes.contains(&f) {
                    fixes.push(f);
                }
            }
            let kind = match attr {
                a if !a.ends_with(':') && a != "cannot" => continue,
                a if a.starts_with("capacity")
                    || a.starts_with("max_top")
                    || a.ends_with("_to:")
                    || a.starts_with("hangs")
                    || a.starts_with("connects")
                    || a == "cannot" =>
                {
                    if line.contains("OVER") {
                        // A load made by one thing whose own mass is implausible is that
                        // thing's fault, already claimed.
                        let from = line
                            .rsplit_once(" from ")
                            .and_then(|x| x.1.split_whitespace().next());
                        let shared = line
                            .split("largest share ")
                            .nth(1)
                            .and_then(|x| x.split('%').next())
                            .and_then(|x| x.parse::<f64>().ok())
                            .unwrap_or(0.0);
                        let blamed = from.is_some_and(|f| {
                            s.gs.g.resolve(f).is_ok_and(|id| {
                                let p = s.gs.g.path(id);
                                claims.iter().any(|c| {
                                    c.starts_with("mass_implausible")
                                        && c.contains(&format!(" {p} "))
                                })
                            })
                        });
                        if blamed && shared > 50.0 {
                            continue;
                        }
                        if attr == "max_top_load_kg:" {
                            "heavy_on_fragile"
                        } else {
                            "overloaded_shelf"
                        }
                    } else if attr == "connects:" {
                        "dangling_connector"
                    } else if attr == "cannot" {
                        "too_big_for_door"
                    } else if attr.ends_with("_to:") || attr.starts_with("hangs") {
                        "floating detached"
                    } else {
                        continue;
                    }
                }
                "load:" if line.contains("max_top_load_kg") => "heavy_on_fragile",
                "load:" => "overloaded_shelf",
                a => match a.trim_end_matches(':') {
                    "size" => "set_mismatch size",
                    "material" => "set_mismatch material",
                    "units" => "wrong_units",
                    "mass" | "density" => "mass_implausible",
                    "tilt" if line.contains("upside down") => "upside_down",
                    "tilt" => "on_side tilt",
                    "facing" => "facing_away",
                    "reach" => "out_of_reach",
                    "spacing" => "pattern_gap",
                    "room" => "left_room",
                    "roomtype" | "swap" => "wrong_room_type",
                    "mirror" => "mirror_asymmetry",
                    "duplicate" => "duplicate",
                    "height" => "floating height",
                    _ => continue,
                },
            };
            // "<kind> <path> [words] conf=<c> attr=<a>" (the scorer ignores words after the path).
            let (k1, more) = kind.split_once(' ').unwrap_or((kind, ""));
            let key = format!("{k1} {path} ");
            if !claims.iter().any(|c| c.starts_with(&key)) {
                let a = attr.trim_end_matches(':');
                claims.push(format!("{key}{more} conf={conf} attr={a}").replace("  ", " "));
            }
        }
    }
    let ask_ms = t1.elapsed().as_secs_f64() * 1000.0;
    // Repair in one more call: every fix the lines carry, as one patch. If the patch is
    // refused as a whole, the statements are applied one by one (counted separately).
    let mut fix_calls = 0;
    let mut fix_tokens = 0;
    let mut applied = 0;
    if !fixes.is_empty() {
        let r = s.call("world", &fixes.join("; "));
        fix_calls += 1;
        fix_tokens += forma_world::graph::tokens::estimate(&r.text);
        if std::env::var("FOREIGN_TRACE_FIX").is_ok() {
            println!("> world {}\n{}", fixes.join("; "), r.text);
        }
        if r.ok {
            applied = fixes.len();
        } else {
            for f in &fixes {
                let r = s.call("world", f);
                fix_calls += 1;
                fix_tokens += forma_world::graph::tokens::estimate(&r.text);
                applied += usize::from(r.ok);
            }
        }
    }
    let fixed = patched(v, &before, &s.gs.g);
    let stats = json!({"calls": calls, "reply_tokens": tokens, "claims": claims.len(),
           "below_conf": low, "open_ms": open_ms, "ask_ms": ask_ms,
           "fixes": fixes.len(), "fixes_applied": applied, "fix_calls": fix_calls, "fix_tokens": fix_tokens,
           "per_question_ms": per_q.iter().map(|(q, t)| json!([q, (t * 10.0).round() / 10.0])).collect::<Vec<_>>()});
    (claims, stats, fixed)
}

/// One proposal checked in the clean world.
struct Checked {
    kind: String,
    conf: f64,
    holds: Option<bool>,
    decoy: bool,
}

/// Proposals made on `defective`, each stated in a session on `clean` (holds / fails /
/// unknown); `decoys` are paths the clean world's author made odd on purpose.
fn check_proposals(defective: &Value, clean: &Value, decoys: &[String]) -> Vec<Checked> {
    let (g, rules) = forma_world::query::import::from_export(defective).expect("import");
    let mut s = ExpectSession::new(GraphSession::new(g, rules), None);
    s.call("ask", "propose n=400");
    let cands = s.candidates.clone();
    let (g, rules) = forma_world::query::import::from_export(clean).expect("import");
    let mut c = ExpectSession::new(GraphSession::new(g, rules), None);
    let mut out = Vec::new();
    for k in cands {
        // Decoy involvement: a word of the claim naming a decoy or a thing inside one.
        let decoy = k.claim.split_whitespace().any(|w| {
            let stem = w.trim_end_matches('*');
            s.gs.g
                .resolve(w)
                .ok()
                .map(|id| s.gs.g.path(id))
                .is_some_and(|p| {
                    decoys
                        .iter()
                        .any(|d| *d == p || p.starts_with(&format!("{d}/")))
                })
                || (w.ends_with('*')
                    && decoys
                        .iter()
                        .any(|d| d.contains(stem) && stem.contains('/')))
        });
        let r = c.call("world", &format!("expect {}", k.claim));
        let line = r.text.lines().nth(1).unwrap_or("");
        let holds = if line.contains(": holds") {
            Some(true)
        } else if line.contains(": FAIL") {
            Some(false)
        } else {
            None
        };
        if std::env::var("PROPOSE_TRACE").is_ok() && holds != Some(true) {
            println!("{} | {} | {}", k.kind, k.claim, line);
        }
        out.push(Checked {
            kind: k.kind.clone(),
            conf: k.conf,
            holds,
            decoy,
        });
    }
    out
}

fn reliability(label: &str, v: &[Checked]) -> Value {
    let known: Vec<&Checked> = v.iter().filter(|x| x.holds.is_some()).collect();
    let bins = [(0.0, 0.6), (0.6, 0.7), (0.7, 0.8), (0.8, 0.9), (0.9, 1.01)];
    let table: Vec<Value> = bins
        .iter()
        .map(|&(a, b)| {
            let i: Vec<&&Checked> = known.iter().filter(|x| x.conf >= a && x.conf < b).collect();
            let n = i.len();
            let stated = i.iter().map(|x| x.conf).sum::<f64>() / n.max(1) as f64;
            let held = i.iter().filter(|x| x.holds == Some(true)).count();
            json!({"bin": format!("{a:.1}-{:.1}", b.min(1.0)), "n": n,
                   "stated": (stated * 100.0).round() / 100.0,
                   "held": if n > 0 { (held as f64 / n as f64 * 100.0).round() / 100.0 } else { f64::NAN }})
        })
        .collect();
    let mut fam: BTreeMap<String, (usize, usize)> = BTreeMap::new();
    for x in &known {
        let e = fam.entry(x.kind.clone()).or_default();
        e.0 += 1;
        e.1 += usize::from(x.holds == Some(true));
    }
    let held = known.iter().filter(|x| x.holds == Some(true)).count();
    let dec: Vec<&Checked> = v.iter().filter(|x| x.decoy).collect();
    json!({"set": label, "proposals": v.len(), "checked": known.len(),
           "intent_precision": (held as f64 / known.len().max(1) as f64 * 1000.0).round() / 1000.0,
           "on_decoys": dec.len(), "on_decoys_failing_in_clean": dec.iter().filter(|x| x.holds == Some(false)).count(),
           "by_conf": table,
           "by_family": fam.iter().map(|(k, (n, h))| json!({"family": k, "n": n, "held": h})).collect::<Vec<_>>()})
}

fn propose_eval(dir: &str) {
    let mut foreign = Vec::new();
    let mut files: Vec<_> = std::fs::read_dir(format!("{dir}/worlds"))
        .expect("dir")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.to_string_lossy().ends_with(".truth.json"))
        .collect();
    files.sort();
    for t in files {
        let truth = read(&t.to_string_lossy());
        let base = t
            .to_string_lossy()
            .trim_end_matches(".truth.json")
            .to_string();
        let decoys: Vec<String> = truth["decoys"]
            .as_array()
            .into_iter()
            .flatten()
            .flat_map(|d| {
                d["paths"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .filter_map(|p| p.as_str().map(str::to_string))
            })
            .collect();
        let v = check_proposals(
            &read(&format!("{base}.json")),
            &read(&format!("{base}.clean.json")),
            &decoys,
        );
        println!("{}", reliability(base.rsplit('/').next().unwrap_or(""), &v));
        foreign.extend(v);
    }
    let mut own = Vec::new();
    for theme in forma_world::graph::gen::THEMES {
        for seed in [1u64, 2] {
            let gw = generate(theme, 1000, seed, false).expect("theme");
            let mut gs = GraphSession::new(gw.graph, gw.rules);
            let clean = export_json(&mut gs);
            let (w, _) = plant_own(clean.clone(), seed * 7919 + 1000);
            own.extend(check_proposals(&w, &clean, &[]));
        }
    }
    println!("{}", reliability("own (6 worlds, 10^3)", &own));
    println!("{}", reliability("foreign (12 worlds)", &foreign));
}

/// The given world with what the session changed written back into it: changed poses,
/// scales, materials and masses; dropped nodes removed; new nodes cloned from the node they
/// were made like (same part, or same shape). Everything else, props included, as given.
fn patched(
    orig: &Value,
    before: &forma_world::graph::store::Graph,
    after: &forma_world::graph::store::Graph,
) -> Value {
    use forma_world::graph::store::Kind;
    let mut out = orig.clone();
    let nodes = out["nodes"].as_array_mut().expect("nodes");
    let mut keep = Vec::new();
    let pose_of = |g: &forma_world::graph::store::Graph, id| {
        let p = &g.node(id).params;
        (
            p.pose.translation,
            p.pose.rotation,
            p.scale,
            p.material.clone(),
            p.mass,
        )
    };
    let write = |n: &mut Value, g: &forma_world::graph::store::Graph, id| {
        let (t, q, sc, m, kg) = pose_of(g, id);
        if n.get("position").is_some() {
            n["position"] = json!([t.x, t.y, t.z]);
            n["rotation_xyzw"] = json!([q.x, q.y, q.z, q.w]);
        }
        if (sc - 1.0).abs() > 1e-12 || n.get("scale").is_some() {
            n["scale"] = json!(sc);
        }
        if let Some(m) = m {
            n["material"] = json!(m);
        }
        if let Some(kg) = kg {
            n["mass_kg"] = json!(kg);
        }
    };
    for n in nodes.iter() {
        let p = n["path"]
            .as_str()
            .unwrap_or("")
            .trim_matches('/')
            .to_string();
        let (Ok(b), Ok(a)) = (before.resolve(&p), after.resolve(&p)) else {
            if before.resolve(&p).is_ok() {
                continue; // dropped
            }
            keep.push(n.clone());
            continue;
        };
        let mut n = n.clone();
        if pose_of(before, b) != pose_of(after, a) {
            write(&mut n, after, a);
        }
        keep.push(n);
    }
    // New things: a node of `after` that `before` does not have.
    let mut added = Vec::new();
    for i in 0..after.nodes.len() as u32 {
        let id = forma_world::graph::store::NodeId(i);
        if !after.node(id).alive || id == after.root {
            continue;
        }
        let p = after.path(id);
        if before.resolve(&p).is_ok() || !matches!(after.node(id).kind, Kind::Part | Kind::Use) {
            continue;
        }
        let pa = &after.node(id).params;
        let src = keep.iter().find(|n| {
            let Ok(b) = before.resolve(n["path"].as_str().unwrap_or("")) else {
                return false;
            };
            let pb = &before.node(b).params;
            match (pa.part, pb.part) {
                (Some(x), Some(y)) => after.path(x) == before.path(y),
                (None, None) => match (&pa.geom, &pb.geom) {
                    (Some(x), Some(y)) => std::sync::Arc::ptr_eq(x, y),
                    _ => false,
                },
                _ => false,
            }
        });
        if let Some(src) = src {
            let mut n = src.clone();
            n["path"] = json!(p);
            write(&mut n, after, id);
            added.push(n);
        }
    }
    keep.extend(added);
    *nodes = keep;
    out
}

/// Seeded generator for the own-world planter (splitmix64).
struct Mix(u64);
impl Mix {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    fn pick(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }
}

fn qmul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let ([ax, ay, az, aw], [bx, by, bz, bw]) = (a, b);
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

/// Plants defects of the kinds the set questions cover into a plain export of one of this
/// engine's generated worlds (an independent planter: edits on the JSON, not engine calls).
/// Returns the world and the truth (kind, subject path).
fn plant_own(mut w: Value, seed: u64) -> (Value, Vec<(String, String)>) {
    let mut r = Mix(seed);
    let nodes = w["nodes"].as_array().cloned().unwrap_or_default();
    let key = |p: &str| {
        let (par, name) = p.rsplit_once('/').unwrap_or(("", p));
        let k: String = name
            .chars()
            .map(|c| if c.is_ascii_digit() { '#' } else { c })
            .collect();
        (par.to_string(), k)
    };
    // Movable things (dynamic, placed, not in the library) and their sibling-kind counts.
    let movable: Vec<usize> = (0..nodes.len())
        .filter(|&i| {
            let n = &nodes[i];
            n["role"] == "dynamic" && n.get("position").is_some() && n["library"] != true
        })
        .collect();
    let mut sib: BTreeMap<(String, String), Vec<usize>> = BTreeMap::new();
    for &i in &movable {
        sib.entry(key(nodes[i]["path"].as_str().unwrap_or("")))
            .or_default()
            .push(i);
    }
    let rows: Vec<Vec<usize>> = sib.values().filter(|v| v.len() >= 5).cloned().collect();
    let peers: Vec<usize> = sib
        .values()
        .filter(|v| v.len() >= 3)
        .flatten()
        .copied()
        .collect();
    let mut used: std::collections::BTreeSet<usize> = Default::default();
    let mut truth = Vec::new();
    let take = |r: &mut Mix, from: &[usize], used: &mut std::collections::BTreeSet<usize>| {
        for _ in 0..200 {
            let i = from[r.pick(from.len())];
            let p = nodes[i]["path"].as_str().unwrap_or("").to_string();
            if used.iter().all(|&u| {
                let q = nodes[u]["path"].as_str().unwrap_or("");
                // Not the same thing, not in the same parent (keeps peers clean).
                key(q).0 != key(&p).0
            }) {
                used.insert(i);
                return Some(i);
            }
        }
        None
    };
    let half = |n: &Value, ax: usize| {
        let (lo, hi) = (&n["box_min"], &n["box_max"]);
        (hi[ax].as_f64().unwrap_or(0.0) - lo[ax].as_f64().unwrap_or(0.0))
            * n["scale"].as_f64().unwrap_or(1.0)
    };
    let box_of = |i: usize, w: &Value| -> Value {
        // A use takes its part's box.
        let n = &w["nodes"][i];
        match n["part"].as_str() {
            Some(pp) => w["nodes"]
                .as_array()
                .and_then(|a| a.iter().find(|x| x["path"] == pp))
                .map(|x| json!({"box_min": x["box_min"], "box_max": x["box_max"], "scale": n["scale"]}))
                .unwrap_or(Value::Null),
            None => n.clone(),
        }
    };
    let rot = |n: &Value| -> [f64; 4] {
        n["rotation_xyzw"]
            .as_array()
            .map(|a| [0, 1, 2, 3].map(|k| a[k].as_f64().unwrap_or(0.0)))
            .unwrap_or([0.0, 0.0, 0.0, 1.0])
    };
    let s2 = std::f64::consts::FRAC_1_SQRT_2;
    for kind in [
        "upside_down",
        "on_side",
        "wrong_units",
        "mass_implausible",
        "set_mismatch_size",
        "set_mismatch_material",
        "pattern_gap",
        "duplicate",
        "out_of_reach",
    ] {
        let from: &[usize] = match kind {
            "set_mismatch_size" | "set_mismatch_material" | "wrong_units" | "mass_implausible" => {
                &peers
            }
            "pattern_gap" => &[],
            _ => &movable,
        };
        if kind == "pattern_gap" {
            if rows.is_empty() {
                continue;
            }
            let row = &rows[r.pick(rows.len())];
            let mut row = row.clone();
            row.sort_by(|a, b| {
                let pa = &nodes[*a]["position"];
                let pb = &nodes[*b]["position"];
                pa[0]
                    .as_f64()
                    .partial_cmp(&pb[0].as_f64())
                    .unwrap_or(std::cmp::Ordering::Equal)
                    .then(
                        pa[1]
                            .as_f64()
                            .partial_cmp(&pb[1].as_f64())
                            .unwrap_or(std::cmp::Ordering::Equal),
                    )
            });
            let i = row[row.len() / 2];
            let p = nodes[i]["path"].as_str().unwrap_or("").to_string();
            if let Some(a) = w["nodes"].as_array_mut() {
                a.retain(|n| n["path"] != p.as_str());
            }
            truth.push((kind.to_string(), p));
            continue;
        }
        let Some(i) = take(&mut r, from, &mut used) else {
            continue;
        };
        let path = nodes[i]["path"].as_str().unwrap_or("").to_string();
        let Some(ix) = w["nodes"]
            .as_array()
            .and_then(|a| a.iter().position(|n| n["path"] == path.as_str()))
        else {
            continue;
        };
        let bx = box_of(ix, &w);
        // Out of reach: the bottom at the floor beneath plus the world's reach (from the JSON:
        // the highest wide, thin static slab under the thing's base point).
        let raise_to = if kind != "out_of_reach" {
            0.0
        } else {
            let n = &w["nodes"][ix];
            let parts: BTreeMap<&str, &Value> = w["nodes"]
                .as_array()
                .into_iter()
                .flatten()
                .filter(|m| m.get("box_min").is_some())
                .map(|m| (m["path"].as_str().unwrap_or(""), m))
                .collect();
            let p = |k: usize| n["position"][k].as_f64().unwrap_or(0.0);
            let reach = w["rules"]["reach_m"].as_f64().unwrap_or(2.0);
            let mut floor = f64::NEG_INFINITY;
            for m in w["nodes"].as_array().into_iter().flatten() {
                if m["role"] != "static" || m.get("position").is_none() {
                    continue;
                }
                let b = m["part"]
                    .as_str()
                    .and_then(|pp| parts.get(pp))
                    .copied()
                    .unwrap_or(m);
                let (Some(lo), Some(hi)) = (b["box_min"].as_array(), b["box_max"].as_array())
                else {
                    continue;
                };
                let sc = m["scale"].as_f64().unwrap_or(1.0);
                let q = |a: &Vec<Value>, i: usize| {
                    a[i].as_f64().unwrap_or(0.0) * sc + m["position"][i].as_f64().unwrap_or(0.0)
                };
                let (x0, x1, y0, y1, z1) = (q(lo, 0), q(hi, 0), q(lo, 1), q(hi, 1), q(hi, 2));
                let thin = z1 - q(lo, 2) < 0.5 && (x1 - x0) * (y1 - y0) > 4.0;
                if thin
                    && (x0..=x1).contains(&p(0))
                    && (y0..=y1).contains(&p(1))
                    && z1 <= p(2) + 1e-6
                    && z1 > floor
                {
                    floor = z1;
                }
            }
            let floor = if floor.is_finite() { floor } else { 0.0 };
            let base =
                bx["box_min"][2].as_f64().unwrap_or(0.0) * bx["scale"].as_f64().unwrap_or(1.0);
            floor + reach - base
        };
        let n = &mut w["nodes"][ix];
        match kind {
            "upside_down" | "on_side" => {
                let q = if kind == "upside_down" {
                    [1.0, 0.0, 0.0, 0.0]
                } else {
                    [s2, 0.0, 0.0, s2]
                };
                let h = if kind == "upside_down" {
                    half(&bx, 2)
                } else {
                    0.5 * half(&bx, 1)
                };
                n["rotation_xyzw"] = json!(qmul(rot(n), q));
                n["position"][2] = json!(n["position"][2].as_f64().unwrap_or(0.0) + h);
            }
            "wrong_units" => n["scale"] = json!(0.001 * n["scale"].as_f64().unwrap_or(1.0)),
            "mass_implausible" => {
                n["mass_kg"] = json!(1000.0 * n["mass_kg"].as_f64().unwrap_or(1.0))
            }
            "set_mismatch_size" => n["scale"] = json!(0.6 * n["scale"].as_f64().unwrap_or(1.0)),
            "set_mismatch_material" => n["material"] = json!("glass"),
            "out_of_reach" => {
                // Put up on a thin wall shelf planted under it (it rests, out of reach).
                n["position"][2] = json!(raise_to + 0.1);
                let p = |k: usize| n["position"][k].as_f64().unwrap_or(0.0);
                let sc = bx["scale"].as_f64().unwrap_or(1.0);
                let f = |k: &str, i: usize| bx[k][i].as_f64().unwrap_or(0.0) * sc;
                let base = f("box_min", 2);
                let shelf = json!({
                    "path": format!("{}/shelf_planted", path.rsplit_once('/').map_or("", |x| x.0)),
                    "kind": "part",
                    "box_min": [f("box_min", 0) - 0.05, f("box_min", 1) - 0.05, -0.02],
                    "box_max": [f("box_max", 0) + 0.05, f("box_max", 1) + 0.05, 0.0],
                    "position": [p(0), p(1), p(2) + base],
                    "role": "static",
                    "material": "plywood",
                    "mass_kg": 2.0
                });
                if let Some(a) = w["nodes"].as_array_mut() {
                    a.push(shelf);
                }
            }
            "duplicate" => {
                let mut c = n.clone();
                c["path"] = json!(format!("{path}_copy"));
                if let Some(a) = w["nodes"].as_array_mut() {
                    a.push(c);
                }
            }
            _ => {}
        }
        truth.push((kind.to_string(), path));
    }
    plant_rooms(&mut w, &mut r, &mut truth);
    (w, truth)
}

/// Room-level plants (for fitting the `roomtype` and `entry` confidences on worlds of this
/// engine's own generator): a typed unit moved into a room of another type in its flat (moved
/// by the offset between the two rooms' doors, re-parented), and a single-part unit grown
/// until its two smaller sides exceed its room's door by 15 %.
fn plant_rooms(w: &mut Value, r: &mut Mix, truth: &mut Vec<(String, String)>) {
    let nodes = w["nodes"].as_array().cloned().unwrap_or_default();
    let at = |p: &str| nodes.iter().position(|n| n["path"] == p);
    let pos = |i: usize| [0, 1, 2].map(|k| nodes[i]["position"][k].as_f64().unwrap_or(0.0));
    let parent = |p: &str| {
        p.rsplit_once('/')
            .map_or(String::new(), |x| x.0.to_string())
    };
    let name = |p: &str| p.rsplit('/').next().unwrap_or("").to_string();
    let lib = |i: usize, k: &str, a: usize| {
        let part = nodes[i]["part"].as_str().unwrap_or("");
        at(part).map_or(0.0, |j| nodes[j][k][a].as_f64().unwrap_or(0.0))
    };
    // Rooms with a door: room path -> door index.
    let doors: BTreeMap<String, usize> = nodes
        .iter()
        .enumerate()
        .filter(|(_, n)| {
            let p = n["path"].as_str().unwrap_or("");
            !p.starts_with("lib/") && name(p) == "door"
        })
        .map(|(i, n)| (parent(n["path"].as_str().unwrap_or("")), i))
        .collect();
    let typed: Vec<usize> = (0..nodes.len())
        .filter(|&i| {
            let p = nodes[i]["path"].as_str().unwrap_or("");
            nodes[i]["role"] == "dynamic"
                && matches!(name(p).as_str(), "bed" | "sofa" | "fridge" | "table")
                && doors.contains_key(&parent(p))
        })
        .collect();
    if typed.is_empty() {
        return;
    }
    let room_kind = |room: &str| {
        name(room)
            .trim_end_matches(|c: char| c.is_ascii_digit() || c == '_')
            .to_string()
    };
    // wrong_room_type
    for _ in 0..50 {
        let i = typed[r.pick(typed.len())];
        let p = nodes[i]["path"].as_str().unwrap_or("").to_string();
        let room = parent(&p);
        let flat = parent(&room);
        let others: Vec<&String> = doors
            .keys()
            .filter(|q| parent(q) == flat && room_kind(q) != room_kind(&room))
            .filter(|q| {
                // the target room has no unit of this kind
                !nodes.iter().any(|n| {
                    let np = n["path"].as_str().unwrap_or("");
                    parent(np) == **q && name(np) == name(&p)
                })
            })
            .collect();
        if others.is_empty() {
            continue;
        }
        let tgt = others[r.pick(others.len())].clone();
        let (a, b) = (pos(doors[&room]), pos(doors[&tgt]));
        let newp = format!("{tgt}/{}", name(&p));
        let Some(n) = w["nodes"]
            .as_array_mut()
            .and_then(|v| v.iter_mut().find(|n| n["path"] == p.as_str()))
        else {
            continue;
        };
        let q = pos(i);
        n["position"] = json!([q[0] + b[0] - a[0], q[1] + b[1] - a[1], q[2] + b[2] - a[2]]);
        n["path"] = json!(newp);
        truth.push(("wrong_room_type".to_string(), newp));
        break;
    }
    // too_big_for_door: a single-part unit of another room
    let moved: Vec<String> = truth.iter().map(|t| t.1.clone()).collect();
    for _ in 0..50 {
        let i = typed[r.pick(typed.len())];
        let p = nodes[i]["path"].as_str().unwrap_or("").to_string();
        if moved.iter().any(|m| parent(m) == parent(&p) || *m == p) {
            continue;
        }
        let d = doors[&parent(&p)];
        let door_w = lib(d, "box_max", 0) - lib(d, "box_min", 0);
        let mut ext = [0, 1, 2].map(|a| lib(i, "box_max", a) - lib(i, "box_min", a));
        ext.sort_by(f64::total_cmp);
        if ext[0] <= 1e-6 || door_w <= 0.0 {
            continue;
        }
        let k = 1.15 * door_w / ext[0];
        let Some(n) = w["nodes"]
            .as_array_mut()
            .and_then(|v| v.iter_mut().find(|n| n["path"] == p.as_str()))
        else {
            continue;
        };
        let sc = n["scale"].as_f64().unwrap_or(1.0);
        n["scale"] = json!(sc * k.max(1.0));
        truth.push(("too_big_for_door".to_string(), p));
        break;
    }
}

/// P/R of the reference on this engine's own generated worlds with planted defects (and on
/// the clean worlds), scored by path and kind.
fn own(n: usize) {
    let only = std::env::var("OWN_THEME").ok();
    // OWN_SEEDS=3,4: other seeds (held out from the ones the confidences were fitted on).
    let seeds: Vec<u64> = std::env::var("OWN_SEEDS")
        .ok()
        .map(|v| v.split(',').filter_map(|x| x.trim().parse().ok()).collect())
        .unwrap_or_else(|| vec![1, 2]);
    for theme in forma_world::graph::gen::THEMES {
        if only.as_deref().is_some_and(|t| t != theme) {
            continue;
        }
        for &seed in &seeds {
            let gw = generate(theme, n, seed, false).expect("theme");
            let mut gs = GraphSession::new(gw.graph, gw.rules);
            let clean = export_json(&mut gs);
            let (c0, _, _) = reference(&clean);
            let (w, truth) = plant_own(clean, seed * 7919 + n as u64);
            if let Ok(d) = std::env::var("OWN_DUMP") {
                write(
                    std::path::Path::new(&d),
                    &format!("{theme}_{n}_s{seed}.json"),
                    &w,
                );
            }
            let (claims, stats, _) = reference(&w);
            fn kind_of(k: &str) -> &str {
                match k {
                    "set_mismatch_size" | "set_mismatch_material" => "set_mismatch",
                    o => o,
                }
            }
            let hit = |c: &str, k: &str, p: &str| {
                let mut w = c.split_whitespace();
                let (ck, cp) = (w.next().unwrap_or(""), w.next().unwrap_or(""));
                let parent = |x: &str| {
                    x.rsplit_once('/')
                        .map_or(String::new(), |y| y.0.to_string())
                };
                ck == kind_of(k)
                    && (cp == p
                        || p.starts_with(&format!("{cp}/"))
                        || cp == format!("{p}_copy")
                        || k == "pattern_gap" && parent(cp) == parent(p))
            };
            let det = truth
                .iter()
                .filter(|(k, p)| claims.iter().any(|c| hit(c, k, p)))
                .count();
            let tp = claims
                .iter()
                .filter(|c| truth.iter().any(|(k, p)| hit(c, k, p)))
                .count();
            println!(
                "{}",
                json!({"world": format!("{theme}_{n}_s{seed}"), "planted": truth.len(), "detected": det,
                       "claims": claims.len(), "claims_tp": tp, "clean_claims": c0.len(),
                       "missed": truth.iter().filter(|(k, p)| !claims.iter().any(|c| hit(c, k, p))).collect::<Vec<_>>(),
                       "false": claims.iter().filter(|c| !truth.iter().any(|(k, p)| hit(c, k, p))).take(8).collect::<Vec<_>>(),
                       "lines": claims.iter().map(|c| {
                           let f = |k: &str| c.split_whitespace().find_map(|w| w.strip_prefix(k)).unwrap_or("").to_string();
                           json!([f("attr="), f("conf=").parse::<f64>().unwrap_or(0.0), truth.iter().any(|(k, p)| hit(c, k, p))])
                       }).collect::<Vec<_>>(),
                       "stats": stats})
            );
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    match args.get(1).map(String::as_str) {
        Some("package") => package(args.get(2).map_or("bench/world/expect/out", String::as_str)),
        Some("check-t31") => {
            let v = read(&args[2]);
            let c = check_export(&v);
            let broken: BTreeMap<usize, usize> = c.iter().map(|(k, v)| (*k, v.len())).collect();
            println!("{}", json!({"violations_per_check": broken, "details": c}));
        }
        Some("check-t30") => {
            let v = read(&args[2]);
            let (_, _, truth, _) = t30::world();
            let r: Vec<Value> = t30::fix_tasks(&truth)
                .iter()
                .map(|t| json!({"id": t.id, "fixed": t30::fix_ok(&v, t)}))
                .collect();
            println!("{}", json!({"tasks": r}));
        }
        Some("grade-t30") => {
            let a = read(&args[2]);
            let (g, rules, _, cams) = t30::world();
            let mut gs = GraphSession::new(g, rules);
            let qs = t30::questions(&export_json(&mut gs), &cams);
            let mut ok = 0;
            for x in a["answers"].as_array().cloned().unwrap_or_default() {
                let id = x["id"].as_u64().unwrap_or(0) as usize;
                let Some(q) = qs.iter().find(|q| q.id == id) else { continue };
                let ans = match &x["answer"] {
                    Value::Bool(b) => t30::Ans::Bool(*b),
                    Value::Number(n) => t30::Ans::Num(n.as_f64().unwrap_or(f64::NAN), 0.0),
                    Value::String(s) => t30::Ans::Name(s.clone()),
                    Value::Array(v) => t30::Ans::Set(v.iter().filter_map(|s| s.as_str().map(str::to_string)).collect()),
                    _ => continue,
                };
                if t30::grade(q, &ans) {
                    ok += 1;
                }
            }
            println!("{}", json!({"correct": ok, "of": qs.len()}));
        }
        Some("views-t30") => {
            // Our id-buffer shares for the T30 cameras, compared with Blender's (view_blender.py).
            let w: u32 = args.get(2).and_then(|x| x.parse().ok()).unwrap_or(160);
            let theirs = args.get(3).map(|p| read(p));
            let (g, rules, _, cams) = t30::world();
            let mut s = ExpectSession::new(GraphSession::new(g, rules), None);
            for c in &cams {
                let id = s.gs.g.resolve(&c.name).expect("camera");
                let ours: Vec<(String, f64, f64)> = s.with(|cx, _, _| {
                    let fc = forma_world::query::view::camera(cx.g, id, w).expect("camera");
                    let mut geo = cx.geo();
                    let seen = forma_world::query::view::sees(&mut geo, &fc);
                    seen.shares
                        .iter()
                        .zip(&seen.err)
                        .map(|((i, sh), e)| (cx.g.path(*i), *sh, *e))
                        .collect()
                });
                match &theirs {
                    None => {
                        for (p, sh, e) in &ours {
                            println!("{} {p} {sh:.5} {e:.5}", c.name);
                        }
                    }
                    Some(t) => {
                        let b = &t[&c.name];
                        let (mut l1, mut worst, mut within, mut n) = (0.0f64, 0.0f64, 0, 0);
                        let mut keys: std::collections::BTreeSet<String> = ours.iter().map(|x| x.0.clone()).collect();
                        if let Some(o) = b.as_object() {
                            keys.extend(o.keys().filter(|k| *k != "background").cloned());
                        }
                        for k in keys {
                            let (sh, e) = ours.iter().find(|x| x.0 == k).map_or((0.0, 0.0), |x| (x.1, x.2));
                            let bs = b[&k].as_f64().unwrap_or(0.0);
                            let d = (sh - bs).abs();
                            l1 += d;
                            worst = worst.max(d);
                            n += 1;
                            if d <= e * 1.25 + 2.0 / (f64::from(w) * f64::from(w) * 9.0 / 16.0) {
                                within += 1;
                            }
                        }
                        println!("{}: {n} things, |ours - Blender| sum {l1:.4}, max {worst:.4}; {within}/{n} within the stated error", c.name);
                    }
                }
            }
        }
        Some("foreign") => foreign(&args[2], &args[3]),
        Some("propose-eval") => propose_eval(&args[2]),
        Some("own") => own(args.get(2).and_then(|x| x.parse().ok()).unwrap_or(1000)),
        Some("scale") => scale(args.get(2).and_then(|x| x.parse().ok()).unwrap_or(100_000)),
        _ => eprintln!("usage: expect_bench package DIR | check-t31 WORLD | check-t30 WORLD | grade-t30 ANSWERS | scale [MAX]"),
    }
}
