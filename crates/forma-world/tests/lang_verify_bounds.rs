//! D18: a six-token statement has no size bound. `pattern … grid 100 x 100` makes 10,000
//! uses in ~37 s (measured, quadratic placement); `grid 1000 x 1000` does not finish. A
//! language for agents should refuse (or ask about) a count far beyond the world's scale
//! before applying it. This test fails if the statement is neither refused nor applied
//! within 10 s.

use std::sync::mpsc;
use std::time::Duration;

use forma_world::graph::gen;
use forma_world::lang::LangSession;

#[test]
fn d18_huge_pattern_is_refused_quickly() {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let w = gen::generate("apartments", 150, 4, false).expect("gen");
        let mut s = LangSession::new(w.graph, w.rules);
        let r = s.call("world", "pattern apt_1/living/chair_1 grid 1000 x 1000");
        let _ = tx.send(r.ok);
    });
    match rx.recv_timeout(Duration::from_secs(10)) {
        Ok(ok) => assert!(!ok, "a million chairs were applied"),
        Err(_) => panic!("`pattern … grid 1000 x 1000` did not return within 10 s"),
    }
}
