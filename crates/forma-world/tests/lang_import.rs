//! Worlds by another author (`bench/world/foreign_dev`): import → export reproduces every
//! placed thing exactly, and lang patches run on them.

use std::path::PathBuf;

use forma_world::graph::bench::export_json;
use forma_world::lang::{import, LangSession};
use serde_json::Value;

fn worlds() -> Vec<PathBuf> {
    let d = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../bench/world/foreign_dev/worlds");
    let mut v: Vec<PathBuf> = std::fs::read_dir(d)
        .expect("foreign_dev worlds")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.to_string_lossy().ends_with("_100_c29.json"))
        .collect();
    v.sort();
    v
}

fn load(p: &PathBuf) -> Value {
    serde_json::from_str(&std::fs::read_to_string(p).expect("read")).expect("json")
}

#[test]
fn round_trip_is_exact() {
    let files = worlds();
    assert!(!files.is_empty());
    for f in files {
        let v = load(&f);
        let (g, r) = import::from_export(&v).expect("import");
        let mut s = LangSession::new(g, r);
        let out = export_json(&mut s.gs);
        let by: std::collections::HashMap<&str, &Value> = out["nodes"]
            .as_array()
            .expect("nodes")
            .iter()
            .map(|n| (n["path"].as_str().unwrap_or(""), n))
            .collect();
        let mut n = 0;
        for a in v["nodes"].as_array().expect("nodes") {
            if a.get("position").is_none() {
                continue;
            }
            let p = a["path"].as_str().unwrap_or("");
            let b = by.get(p).unwrap_or_else(|| panic!("{p} missing"));
            for k in ["position", "box_min", "box_max", "material", "part", "role"] {
                assert_eq!(a.get(k), b.get(k), "{p} {k}");
            }
            let q = a
                .get("rotation_xyzw")
                .cloned()
                .unwrap_or(serde_json::json!([0.0, 0.0, 0.0, 1.0]));
            let qa: Vec<f64> = q
                .as_array()
                .expect("q")
                .iter()
                .filter_map(Value::as_f64)
                .collect();
            let qb: Vec<f64> = b["rotation_xyzw"]
                .as_array()
                .expect("q")
                .iter()
                .filter_map(Value::as_f64)
                .collect();
            assert_eq!(qa, qb, "{p} rotation");
            n += 1;
        }
        assert!(n > 50, "{n}");
    }
}

#[test]
fn put_on_an_occupied_top_finds_a_free_spot_or_refuses() {
    let f = &worlds()[0];
    let (g, r) = import::from_export(&load(f)).expect("import");
    let mut s = LangSession::new(g, r);
    // Every thing resting on another: putting it on that same support again leaves it
    // touching nothing but the support, or is refused; never an overlap.
    let things: Vec<_> = (0..s.gs.g.nodes.len() as u32)
        .map(forma_world::graph::NodeId)
        .filter(|&i| forma_world::graph::derive::is_thing(&s.gs.g, i) && !s.gs.g.node(i).library)
        .collect();
    let mut tried = 0;
    for t in things {
        let sup = s.gs.d.local(&s.gs.g, t).supports.clone();
        let Some(&y) = sup.first() else { continue };
        let others: Vec<_> = (0..s.gs.g.nodes.len() as u32)
            .map(forma_world::graph::NodeId)
            .filter(|&i| i != t && forma_world::graph::derive::is_thing(&s.gs.g, i))
            .filter(|&i| s.gs.d.local(&s.gs.g, i).supports.contains(&y))
            .collect();
        if others.is_empty() {
            continue;
        }
        let (tp, yp) = (s.gs.g.path(t), s.gs.g.path(y));
        let r = s.call("world?", &format!("put {tp} on {yp}"));
        assert!(r.ok || r.text.contains("NO_ROOM"), "{}", r.text);
        if r.ok {
            assert!(!r.text.contains("+FAIL OVERLAP"), "{}", r.text);
        }
        tried += 1;
    }
    assert!(tried > 0);
}
