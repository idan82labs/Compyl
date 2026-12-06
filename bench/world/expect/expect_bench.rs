//! Track `expect` bench runner (`cargo run --release -p forma-world --example expect_bench`).
//!
//! ```text
//! expect_bench package DIR        T30 and T31 packages for real agents (worlds as JSON, questions
//!                                 without truth, truth apart, fix briefs, prose goals, edits)
//! expect_bench check-t31 WORLD    the independent requirement checks on an exported world
//! expect_bench check-t30 WORLD    the 20 fix-task checks on an exported world
//! expect_bench grade-t30 ANSWERS  grades {"answers":[{"id":1,"answer":...}]} against the truth
//! expect_bench scale [MAX]        query and expectation timings at 10^2..MAX things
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
        Some("scale") => scale(args.get(2).and_then(|x| x.parse().ok()).unwrap_or(100_000)),
        _ => eprintln!("usage: expect_bench package DIR | check-t31 WORLD | check-t30 WORLD | grade-t30 ANSWERS | scale [MAX]"),
    }
}
