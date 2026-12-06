//! Errors that fix themselves: the mutation corpus (≥ 300 malformed statements, 7 classes).
//! Gate (brief): applying the suggestion verbatim yields a statement that parses and does
//! what the original meant in ≥ 90 % of cases; every error ≤ 60 tokens.

use std::collections::BTreeMap;

use forma_world::graph::gen;
use forma_world::lang::corpus::{self, CLASSES};
use forma_world::lang::LangSession;

fn world() -> LangSession {
    let w = gen::generate("apartments", 150, 5, false).expect("gen");
    LangSession::new(w.graph, w.rules)
}

#[test]
fn mutation_corpus() {
    let cases = corpus::cases(&world, 11, 45);
    assert!(cases.len() >= 300, "{} cases", cases.len());
    let out = corpus::run(&world, &cases);
    let mut by: BTreeMap<&str, (usize, usize, BTreeMap<&str, usize>)> = BTreeMap::new();
    let mut worst = 0;
    for o in &out {
        let e = by.entry(o.case.class).or_default();
        e.0 += 1;
        if o.ok() {
            e.1 += 1;
        }
        *e.2.entry(o.result).or_default() += 1;
        worst = worst.max(o.error_tokens);
        assert!(
            o.error_tokens <= 60,
            "{} tokens: {}",
            o.error_tokens,
            o.error
        );
        assert_ne!(
            o.result, "accepted_differs",
            "silently did something else: {:?}",
            o.case
        );
        if !o.ok() {
            println!(
                "MISS [{}] {}\n   base: {}\n   {}\n   fix: {:?} -> {}",
                o.case.class, o.case.mutant, o.case.base, o.error, o.fix, o.result
            );
        }
    }
    let total = out.len();
    let ok = out.iter().filter(|o| o.ok()).count();
    println!("class      cases  ok   rate  outcomes");
    for c in CLASSES {
        if let Some((n, k, m)) = by.get(c) {
            println!(
                "{c:<10} {n:>5} {k:>3} {:>5.1}%  {m:?}",
                100.0 * *k as f64 / *n as f64
            );
        }
    }
    println!(
        "total {total} ok {ok} = {:.1}% ; worst error {worst} tokens",
        100.0 * ok as f64 / total as f64
    );
    // The brief's gate: ≥ 90 % in every class and overall, no class excluded. A left-out
    // value is not inferable: its correct outcome is `asked` (refused, nothing applied, the
    // likely value offered as a ready `suggest:` statement that applies when sent); a
    // `try:` there would be a guess.
    for c in CLASSES {
        let (n, k, m) = &by[c];
        let rate = *k as f64 / *n as f64;
        assert!(rate >= 0.90, "{c}: rate {rate:.3} < 0.90 {m:?}");
    }
    assert!(ok as f64 >= 0.90 * total as f64);
    for o in out.iter().filter(|o| o.case.class == "value") {
        assert!(
            o.error.contains("needs a value") || o.error.contains("e.g."),
            "{}",
            o.error
        );
    }
}
