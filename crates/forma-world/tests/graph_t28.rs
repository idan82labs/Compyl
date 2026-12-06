//! T28 reference agent at small sizes, replay of the journal, and locality counters.

use forma_world::graph::bench::{locality_run, reference_agent};
use forma_world::graph::gen::{generate, THEMES};
use forma_world::graph::session::{replay_hash, GraphSession};

#[test]
fn reference_agent_solves_every_task() {
    for t in THEMES {
        for (n, seed) in [(100, 1), (1000, 2)] {
            let w = generate(t, n, seed, true).expect("theme");
            let truth = w.truth.clone();
            let mut s = GraphSession::new(w.graph, w.rules);
            let res = reference_agent(&mut s, &truth);
            for r in &res {
                let tr: Vec<String> = r
                    .calls
                    .iter()
                    .map(|c| format!("> {} {}\n{}", c.tool, c.text, c.reply))
                    .collect();
                assert!(
                    r.success(),
                    "{t} n={n} {}: fixed={} new={} collateral={}\n{}",
                    r.defect,
                    r.fixed,
                    r.new_findings,
                    r.collateral,
                    tr.join("\n")
                );
            }
            let root = s.g.root;
            assert_eq!(
                s.d.agg(&s.g, root).fails + s.d.agg(&s.g, root).warns,
                0,
                "{t}"
            );
        }
    }
}

#[test]
fn journal_replays_to_identical_hashes() {
    for t in THEMES {
        let w = generate(t, 300, 5, true).expect("theme");
        let truth = w.truth.clone();
        let mut s = GraphSession::new(w.graph, w.rules);
        let _ = reference_agent(&mut s, &truth);
        let _ = locality_run(&mut s, 3, 20);
        let now = s.g.content_hash();
        let base = generate(t, 300, 5, true).expect("theme");
        let h = replay_hash(base.graph, base.rules, &s.ops()).expect("replay");
        assert_eq!(h, now, "{t}");
        // And the journal survives a JSON round trip.
        let ops: Vec<forma_world::graph::journal::Op> = s
            .journal_jsonl()
            .lines()
            .map(|l| serde_json::from_str::<forma_world::graph::session::Entry>(l).expect("entry"))
            .flat_map(|e| e.ops)
            .collect();
        let base = generate(t, 300, 5, true).expect("theme");
        assert_eq!(
            replay_hash(base.graph, base.rules, &ops).expect("replay"),
            now
        );
    }
}
