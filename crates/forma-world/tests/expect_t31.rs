//! T31 "five sessions, one house": a 2,000-object house plus a 312-part mechanism stand-in,
//! 8 prose requirements stated in session 1, 40 edits over 5 sessions that quietly threaten
//! them, the session saved and restored between sessions (context and process gone).
//! Requirements at the end are graded by an independent checker that reads only the JSON
//! export. Run with `--nocapture` for the `T31` lines.

use forma_world::expect::bench::{check_export, run_t31, t31_edits, t31_world};
use forma_world::graph::bench::export_json;
use forma_world::graph::session::GraphSession;

fn broken(v: &serde_json::Value) -> Vec<usize> {
    check_export(v)
        .into_iter()
        .filter(|(_, x)| !x.is_empty())
        .map(|(k, _)| k)
        .collect()
}

#[test]
fn t31_controls_and_reference_agent() {
    // Positive control: the clean world satisfies all 11 checks.
    let (g, rules) = t31_world();
    let mut gs = GraphSession::new(g, rules);
    let things = gs.d.agg(&gs.g, gs.g.root).things;
    let clean = check_export(&export_json(&mut gs));
    for (k, v) in &clean {
        assert!(
            v.is_empty(),
            "clean world breaks check {k}: {:?}",
            &v[..v.len().min(3)]
        );
    }
    // Negative control: the 40 edits without any repair break requirements.
    for sess in t31_edits() {
        for e in sess {
            let r = gs.call("world", &e);
            assert!(r.ok, "{e}: {}", r.text);
        }
    }
    let passive = broken(&export_json(&mut gs));
    println!("T31 world: {things} things; passive arm (40 edits, nobody repairs): checks broken {passive:?}");
    assert!(
        !passive.is_empty(),
        "the edits must threaten the requirements"
    );

    // Reference agent.
    let (logs, mut s, _) = run_t31();
    let fin = check_export(&export_json(&mut s.gs));
    let fin_broken: Vec<usize> = fin
        .iter()
        .filter(|(_, v)| !v.is_empty())
        .map(|(k, _)| *k)
        .collect();
    let mut tot_calls = 0;
    let mut tot_tokens = 0;
    for (k, l) in logs.iter().enumerate() {
        let calls = l.calls.len();
        let toks: usize = l
            .calls
            .iter()
            .map(|c| c.reply_tokens + c.input_tokens)
            .sum();
        tot_calls += calls;
        tot_tokens += toks;
        println!(
            "T31 session {}: resume brief {} tokens (1 call); {calls} calls, {toks} tokens in+out (estimator), {} repairs, {} expectations failing at the end",
            k + 1,
            l.brief_tokens,
            l.repairs,
            l.failing_end
        );
        assert!(
            l.brief_tokens <= 500,
            "session {} brief {} tokens",
            k + 1,
            l.brief_tokens
        );
    }
    println!(
        "T31 reference agent: {} expectations stored ({} from prose goals, {} accepted proposals, {} stated); {tot_calls} calls, {tot_tokens} tokens; checks broken at the end: {fin_broken:?}",
        s.ex.len_live(),
        s.ex.live().filter(|e| e.from.as_deref().is_some_and(|f| f.starts_with("goal"))).count(),
        s.ex.live().filter(|e| e.from.as_deref().is_some_and(|f| !f.starts_with("goal"))).count(),
        s.ex.live().filter(|e| e.from.is_none()).count(),
    );
    for (k, v) in &fin {
        for x in v.iter().take(3) {
            println!("  check {k}: {x}");
        }
    }
    let b = s.call("ask", "brief");
    println!("final brief ({} tokens):\n{}", b.tokens, b.text);
    assert!(
        fin_broken.is_empty(),
        "requirements broken at the end: {fin_broken:?}"
    );
}
