//! The memo layer is exact: after every edit, the incrementally maintained findings and
//! root aggregates equal a from-scratch computation on the same graph. Also checks that
//! local edits stay local (recompute counts far below the world size).

use std::collections::BTreeSet;

use forma_world::graph::bench::{locality_run, reference_agent};
use forma_world::graph::derive::Derived;
use forma_world::graph::gen::{generate, THEMES};
use forma_world::graph::session::GraphSession;
use forma_world::graph::GFinding;

fn snapshot(g: &forma_world::graph::Graph, d: &mut Derived) -> (BTreeSet<String>, String) {
    let mut v: Vec<GFinding> = Vec::new();
    d.refresh(g, g.root);
    d.findings_under(g, g.root, &mut v);
    let f = v
        .iter()
        .map(|f| format!("{} {} {}", f.code, g.path(f.subject), f.msg))
        .collect();
    let a = d.agg(g, g.root).clone();
    let s = format!(
        "things={} uses={} tris={} mass={:.6} fails={} warns={} deep={:x} parts={}",
        a.things, a.uses, a.tris, a.mass, a.fails, a.warns, a.deep, a.parts
    );
    (f, s)
}

fn check(s: &mut GraphSession, what: &str) {
    let inc = snapshot(&s.g, &mut s.d);
    let mut fresh = Derived::new(&s.g, s.d.rules.clone());
    let full = snapshot(&s.g, &mut fresh);
    assert_eq!(inc.1, full.1, "{what}: aggregates differ");
    let only_inc: Vec<_> = inc.0.difference(&full.0).collect();
    let only_full: Vec<_> = full.0.difference(&inc.0).collect();
    assert!(
        only_inc.is_empty() && only_full.is_empty(),
        "{what}: stale findings {only_inc:?}, missed findings {only_full:?}"
    );
}

#[test]
fn incremental_equals_from_scratch() {
    for t in THEMES {
        let w = generate(t, 1000, 2, true).expect("theme");
        let truth = w.truth.clone();
        let mut s = GraphSession::new(w.graph, w.rules);
        check(&mut s, &format!("{t} load"));
        for tr in &truth {
            let r = reference_agent(&mut s, std::slice::from_ref(tr));
            assert!(r[0].success(), "{t} {}", tr.defect);
            check(&mut s, &format!("{t} after fixing {}", tr.defect));
        }
        for k in 0..25 {
            let e = locality_run(&mut s, 500 + k, 1);
            check(
                &mut s,
                &format!("{t} edit {k}: {:?}", e.first().map(|e| &e.text)),
            );
        }
    }
}

#[test]
fn local_edits_stay_local() {
    for t in THEMES {
        let w = generate(t, 3000, 6, false).expect("theme");
        let mut s = GraphSession::new(w.graph, w.rules);
        let root = s.g.root;
        let things = s.d.agg(&s.g, root).things;
        let edits = locality_run(&mut s, 9, 50);
        let mean = edits.iter().map(|e| e.recomputed).sum::<u64>() as f64 / edits.len() as f64;
        let max = edits.iter().map(|e| e.recomputed).max().unwrap_or(0);
        eprintln!("{t}: {things} things, mean {mean:.1} max {max} recomputed per edit");
        // A local edit recomputes its neighbourhood, its support chain and its ancestors.
        assert!(
            mean < 60.0 && max < 120,
            "{t}: {things} things, mean {mean:.1} max {max} recomputed per edit"
        );
    }
}
