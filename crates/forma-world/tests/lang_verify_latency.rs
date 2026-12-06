//! Verifier's check of the stated cause of the latency growth (lang.md §9.3): the same
//! one-node edit through the lang session and through the graph session's own (old) `set`
//! entry, on the same worlds. If the old entry grows the same way, the growth is in the
//! graph memo layer and not in the language. Prints a table; asserts nothing about time.
//! Run in release: cargo test --release -p forma-world --test lang_verify_latency -- --nocapture

use std::time::Instant;

use forma_world::graph::gen;
use forma_world::graph::session::GraphSession;
use forma_world::lang::LangSession;

fn med(mut v: Vec<f64>) -> f64 {
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

#[test]
fn latency_lang_vs_graph_entry() {
    println!("| things | lang edit ms (median of 60) | lang refresh+findings ms | graph-session edit ms | ratio lang/graph |");
    println!("|---:|---:|---:|---:|---:|");
    for n in [100usize, 1000, 10_000, 100_000] {
        let a = gen::generate("apartments", n, 31, false).expect("gen");
        let b = gen::generate("apartments", n, 31, false).expect("gen");
        let mut l = LangSession::new(a.graph, a.rules);
        let mut g = GraphSession::new(b.graph, b.rules);
        let (mut lt, mut lr, mut gt) = (Vec::new(), Vec::new(), Vec::new());
        let tables: Vec<String> =
            l.gs.g
                .named("table")
                .iter()
                .copied()
                .filter(|&i| l.gs.g.node(i).alive && !l.gs.g.node(i).library)
                .map(|i| l.gs.g.path(i))
                .take(3)
                .collect();
        for k in 0..60 {
            let t = format!(
                "set {} material={}",
                tables[k % tables.len()],
                ["oak", "pine", "walnut"][k % 3]
            );
            let t0 = Instant::now();
            let r = l.call("world", &t);
            lt.push(t0.elapsed().as_secs_f64() * 1000.0);
            assert!(r.ok, "{t}\n{}", r.text);
            lr.push(l.phase_ms[1]);
            let t0 = Instant::now();
            let r = g.call("world", &t);
            gt.push(t0.elapsed().as_secs_f64() * 1000.0);
            assert!(r.ok, "{t}\n{}", r.text);
        }
        let things = l.gs.d.agg(&l.gs.g, l.gs.g.root).things;
        let (a, b) = (med(lt), med(gt));
        println!(
            "| {things} | {a:.3} | {:.3} | {b:.3} | {:.2} |",
            med(lr),
            a / b
        );
    }
}
