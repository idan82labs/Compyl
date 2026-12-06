//! D15 (own binary, because it aborts the process): one short statement exhausts memory.
//! `set <thing> scale=1e308` is accepted by the language and the derivation then allocates
//! until the allocator aborts (observed: `rust_oom` after ~24 s on this machine). A language
//! for agents should bound physical values before applying them. This test FAILS by
//! aborting on d5edfd8; run it alone: `cargo test -p forma-world --test lang_verify_oom`.

use forma_world::graph::gen;
use forma_world::lang::LangSession;

#[test]
fn d15_huge_scale_is_refused_not_applied() {
    let w = gen::generate("apartments", 150, 4, false).expect("gen");
    let mut s = LangSession::new(w.graph, w.rules);
    let r = s.call("world", "set apt_1/living/table scale=1e308");
    assert!(!r.ok, "{}", r.text);
}
