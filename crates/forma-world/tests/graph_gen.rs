//! Generated benchmark worlds: clean worlds have no finding; each planted defect gives
//! exactly its finding (code and subject) and nothing else.

use forma_world::graph::gen::{generate, THEMES};
use forma_world::graph::session::GraphSession;
use forma_world::graph::GFinding;

fn findings(s: &mut GraphSession) -> Vec<(String, String)> {
    let mut v: Vec<GFinding> = Vec::new();
    let root = s.g.root;
    s.d.findings_under(&s.g, root, &mut v);
    let mut out: Vec<(String, String)> = v
        .iter()
        .map(|f| (f.code.to_string(), s.g.path(f.subject)))
        .collect();
    out.sort();
    out.dedup();
    out
}

#[test]
fn clean_worlds_have_no_findings() {
    for t in THEMES {
        for n in [100, 1000] {
            let w = generate(t, n, 7, false).expect("theme");
            let mut s = GraphSession::new(w.graph, w.rules);
            let f = findings(&mut s);
            assert!(f.is_empty(), "{t} n={n}: {f:?}");
        }
    }
}

#[test]
fn planted_worlds_have_exactly_the_truth() {
    for t in THEMES {
        for (n, seed) in [(100, 1), (1000, 2), (1000, 3)] {
            let w = generate(t, n, seed, true).expect("theme");
            assert_eq!(w.truth.len(), 12, "{t}");
            let mut want: Vec<(String, String)> = w
                .truth
                .iter()
                .map(|x| (x.code.to_string(), x.subject.clone()))
                .collect();
            want.sort();
            let mut s = GraphSession::new(w.graph, w.rules);
            let got = findings(&mut s);
            assert_eq!(got, want, "{t} n={n} seed={seed}");
        }
    }
}
