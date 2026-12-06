//! Set questions and the plain-export importer.
//!
//! * Import round trip: a generated world exported and imported again has the same things at
//!   the same world bounds (independent check: bounds recomputed from the JSON boxes, poses
//!   and scales with plain arithmetic, not engine code).
//! * Outliers: defects planted by editing the JSON (upside down, length units, declared mass,
//!   material, a removed row member, a copy) are each reported with the right attribute; the
//!   clean world gives none.
//! * `agg` / `top` against sums and sorts computed from the JSON.

use std::collections::BTreeMap;

use forma_world::expect::session::ExpectSession;
use forma_world::graph::bench::export_json;
use forma_world::graph::gen::generate;
use forma_world::graph::session::GraphSession;
use forma_world::query::import::from_export;
use forma_world::query::sets::kind_key;
use serde_json::{json, Value};

fn world() -> Value {
    let w = generate("apartments", 300, 7, false).expect("theme");
    let mut gs = GraphSession::new(w.graph, w.rules);
    export_json(&mut gs)
}

fn session(v: &Value) -> ExpectSession {
    let (g, rules) = from_export(v).expect("import");
    ExpectSession::new(GraphSession::new(g, rules), None)
}

/// Rotates a vector by a unit quaternion (x, y, z, w).
fn qrot(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let [x, y, z, w] = q;
    let t = [
        2.0 * (y * v[2] - z * v[1]),
        2.0 * (z * v[0] - x * v[2]),
        2.0 * (x * v[1] - y * v[0]),
    ];
    [
        v[0] + w * t[0] + (y * t[2] - z * t[1]),
        v[1] + w * t[1] + (z * t[0] - x * t[2]),
        v[2] + w * t[2] + (x * t[1] - y * t[0]),
    ]
}

/// World bounds of every placed thing, from the JSON alone.
fn json_bounds(v: &Value) -> BTreeMap<String, ([f64; 3], [f64; 3])> {
    let nodes = v["nodes"].as_array().expect("nodes");
    let parts: BTreeMap<&str, &Value> = nodes
        .iter()
        .filter(|n| n.get("box_min").is_some())
        .map(|n| (n["path"].as_str().unwrap_or(""), n))
        .collect();
    let mut out = BTreeMap::new();
    for n in nodes {
        if n["library"] == true || n.get("position").is_none() {
            continue;
        }
        let part = n["part"].as_str().map_or(n, |p| parts[p]);
        let (Some(lo), Some(hi)) = (part["box_min"].as_array(), part["box_max"].as_array()) else {
            continue;
        };
        let f = |a: &Vec<Value>, k: usize| a[k].as_f64().unwrap_or(0.0);
        let s = n["scale"].as_f64().unwrap_or(1.0);
        let q = n["rotation_xyzw"]
            .as_array()
            .map_or([0.0, 0.0, 0.0, 1.0], |a| [0, 1, 2, 3].map(|k| f(a, k)));
        let p = n["position"].as_array().expect("position");
        let mut bl = [f64::INFINITY; 3];
        let mut bh = [f64::NEG_INFINITY; 3];
        for c in 0..8 {
            let corner = [0, 1, 2].map(|k| s * if c >> k & 1 == 1 { f(hi, k) } else { f(lo, k) });
            let r = qrot(q, corner);
            for k in 0..3 {
                bl[k] = bl[k].min(r[k] + f(p, k));
                bh[k] = bh[k].max(r[k] + f(p, k));
            }
        }
        out.insert(n["path"].as_str().unwrap_or("").to_string(), (bl, bh));
    }
    out
}

#[test]
fn import_round_trip() {
    let v = world();
    let want = json_bounds(&v);
    let s = session(&v);
    let mut n = 0;
    let mut worst = 0.0f64;
    for (path, (lo, hi)) in &want {
        let id =
            s.gs.g
                .resolve(path)
                .unwrap_or_else(|_| panic!("{path} missing"));
        let (a, b) = forma_world::query::shape::world_bounds(&s.gs.d, id).expect("bounds");
        for k in 0..3 {
            worst = worst.max((a[k] - lo[k]).abs()).max((b[k] - hi[k]).abs());
        }
        n += 1;
    }
    println!("{n} things, worst bounds difference {worst:.2e} m");
    assert!(n > 250, "{n}");
    assert!(worst < 1e-9, "{worst}");
}

#[test]
fn kind_keys() {
    assert_eq!(kind_key("chair_3_l"), "chair_#");
    assert_eq!(kind_key("binder_12"), "binder_#");
    assert_eq!(kind_key("level_2"), "level_#");
    assert_eq!(kind_key("lamp_right"), "lamp");
    assert_eq!(kind_key("table"), "table");
}

/// Groups of ≥ 4 dynamic siblings of one kind, from the JSON.
fn rows(v: &Value) -> Vec<Vec<String>> {
    let mut by: BTreeMap<(String, String), Vec<String>> = BTreeMap::new();
    for n in v["nodes"].as_array().expect("nodes") {
        if n["role"] != "dynamic" || n.get("position").is_none() {
            continue;
        }
        let p = n["path"].as_str().unwrap_or("");
        let (par, name) = p.rsplit_once('/').unwrap_or(("", p));
        by.entry((par.to_string(), kind_key(name)))
            .or_default()
            .push(p.to_string());
    }
    by.into_values().filter(|r| r.len() >= 4).collect()
}

fn node_mut<'a>(v: &'a mut Value, path: &str) -> &'a mut Value {
    v["nodes"]
        .as_array_mut()
        .expect("nodes")
        .iter_mut()
        .find(|n| n["path"] == path)
        .expect("node")
}

#[test]
fn outliers_find_planted() {
    let clean = world();
    let mut s = session(&clean);
    let r = s.call("ask", "outliers budget=2000");
    println!("clean:\n{}", r.text);
    assert!(r.ok);
    assert!(r.text.contains("outliers: 0 in"), "{}", r.text);

    let rs = rows(&clean);
    assert!(rs.len() >= 6, "{}", rs.len());
    let mut v = clean;
    let pick = |k: usize, j: usize| rs[k][j].clone();
    let (up, units, mass, mat, dup) = (pick(0, 1), pick(1, 1), pick(2, 1), pick(3, 1), pick(4, 1));
    // The middle member of the longest row goes.
    let long = rs.iter().max_by_key(|r| r.len()).expect("row").clone();
    let gone = long[long.len() / 2].clone();
    {
        let n = node_mut(&mut v, &up);
        n["rotation_xyzw"] = json!([1.0, 0.0, 0.0, 0.0]);
    }
    node_mut(&mut v, &units)["scale"] = json!(0.001);
    {
        let n = node_mut(&mut v, &mass);
        n["mass_kg"] = json!(1000.0 * n["mass_kg"].as_f64().unwrap_or(1.0));
    }
    node_mut(&mut v, &mat)["material"] = json!("glass");
    {
        let mut c = node_mut(&mut v, &dup).clone();
        c["path"] = json!(format!("{dup}_copy"));
        v["nodes"].as_array_mut().expect("nodes").push(c);
    }
    v["nodes"]
        .as_array_mut()
        .expect("nodes")
        .retain(|n| n["path"] != gone.as_str());
    let mut s = session(&v);
    let r = s.call("ask", "outliers budget=4000");
    println!("planted:\n{}", r.text);
    let line_of = |path: &str, attr: &str| {
        r.text.lines().any(|l| {
            let mut w = l.split_whitespace();
            let (Some(name), Some(a)) = (w.next(), w.next()) else {
                return false;
            };
            a == format!("{attr}:") && s.gs.g.resolve(name).is_ok_and(|id| s.gs.g.path(id) == path)
        })
    };
    assert!(line_of(&up, "tilt"), "upside down {up}");
    assert!(line_of(&units, "units"), "units {units}");
    assert!(line_of(&mass, "mass"), "mass {mass}");
    assert!(line_of(&mat, "material"), "material {mat}");
    assert!(
        line_of(&format!("{dup}_copy"), "duplicate") || line_of(&dup, "duplicate"),
        "duplicate {dup}"
    );
    let gone_parent = gone.rsplit_once('/').map(|x| x.0).unwrap_or("");
    assert!(
        r.text.lines().any(|l| l.contains(" spacing: ")
            && l.split_whitespace().next().is_some_and(|nm| {
                s.gs.g
                    .resolve(nm)
                    .is_ok_and(|id| s.gs.g.path(id).starts_with(gone_parent))
            })),
        "gap after removing {gone}"
    );
}

#[test]
fn agg_and_top_match_json() {
    let v = world();
    let mut s = session(&v);
    let total: f64 = v["nodes"]
        .as_array()
        .expect("nodes")
        .iter()
        .filter(|n| n.get("position").is_some() && n["library"] != true)
        .filter_map(|n| n["mass_kg"].as_f64())
        .sum();
    let r = s.call("ask", "agg sum mass of //*");
    println!("{}", r.text);
    let got: f64 = r
        .text
        .lines()
        .find(|l| l.trim_start().starts_with("all "))
        .and_then(|l| l.split_whitespace().nth(1))
        .and_then(|x| x.parse().ok())
        .expect("sum line");
    assert!((got - total).abs() <= 1e-3 * total, "{got} vs {total}");
    let mut masses: Vec<(f64, String)> = v["nodes"]
        .as_array()
        .expect("nodes")
        .iter()
        .filter(|n| n.get("position").is_some() && n["library"] != true)
        .filter_map(|n| Some((n["mass_kg"].as_f64()?, n["path"].as_str()?.to_string())))
        .collect();
    masses.sort_by(|a, b| b.0.total_cmp(&a.0));
    let r = s.call("ask", "top 3 //* by mass");
    println!("{}", r.text);
    let first = r
        .text
        .lines()
        .nth(2)
        .and_then(|l| l.split_whitespace().next())
        .expect("line");
    let id = s.gs.g.resolve(first).expect("name");
    let m = masses[0].0;
    // Ties at the top are allowed: the first listed has the largest mass.
    let mine = masses
        .iter()
        .find(|x| x.1 == s.gs.g.path(id))
        .expect("listed")
        .0;
    assert!((mine - m).abs() < 1e-9, "{mine} vs {m}");
}

#[test]
fn batched_asks_share_one_budget() {
    let v = world();
    let mut s = session(&v);
    let q = "outliers; agg count mass of //* by kind; top 3 //* by mass";
    let r = s.call("ask", &format!("{q} budget=300"));
    println!("{}", r.text);
    assert!(r.ok, "{}", r.text);
    for part in q.split(';') {
        assert!(
            r.text.contains(&format!("> {}", part.trim())),
            "{part} unlabelled"
        );
    }
    assert!(r.tokens <= 300, "{} tokens", r.tokens);
    // Each question still answers inside its share.
    assert!(r.text.contains("outliers: "), "{}", r.text);
    assert!(r.text.contains("count mass: "), "{}", r.text);
    assert!(r.text.contains("top 3 of "), "{}", r.text);
}

#[test]
fn card_and_brief_point_at_set_questions() {
    let v = world();
    let mut s = session(&v);
    let h = s.call("ask", "help");
    for verb in ["outliers", "loads", "attachments", "entry", "agg", "top"] {
        assert!(
            h.text.contains(&format!("ask {verb}")),
            "{verb} missing from help"
        );
    }
    let b = s.call("ask", "brief");
    assert!(b.text.contains("ask outliers"), "{}", b.text);
}

#[test]
fn one_cause_for_many_lines() {
    // Every member of one row made implausibly dense: one `set` line, not one line each.
    let mut v = world();
    let rs = rows(&v);
    let row = rs.iter().max_by_key(|r| r.len()).expect("row").clone();
    for p in &row {
        let n = node_mut(&mut v, p);
        n["mass_kg"] = json!(1.0e6 * n["mass_kg"].as_f64().unwrap_or(1.0));
    }
    let mut s = session(&v);
    let r = s.call("ask", "outliers budget=2000");
    println!("{}", r.text);
    let parent = row[0].rsplit_once('/').map(|x| x.0).unwrap_or("");
    let lines_on_members = r
        .text
        .lines()
        .filter(|l| {
            l.split_whitespace().next().is_some_and(|nm| {
                s.gs.g
                    .resolve(nm)
                    .is_ok_and(|id| row.contains(&s.gs.g.path(id)))
            })
        })
        .count();
    assert_eq!(lines_on_members, 0, "members reported one by one");
    assert!(
        r.text.lines().any(|l| l.contains(" set: ")
            && l.split_whitespace()
                .next()
                .is_some_and(|nm| s.gs.g.resolve(nm).is_ok_and(|id| s.gs.g.path(id) == parent))),
        "no set line for {parent}"
    );
}
