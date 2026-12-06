//! T30 "no-look": the scripted no-image reference on 30 spatial questions and 20 fix tasks,
//! graded from the JSON export by independent checks. Prints the image arm's token cost at
//! published per-image rates (an estimate). Run with `--nocapture` for the `T30` lines.

use std::collections::BTreeSet;

use forma_world::expect::bench::check_export;
use forma_world::expect::session::ExpectSession;
use forma_world::expect::t30::{fix_ok, fix_tasks, questions, reference, world};
use forma_world::graph::bench::{export_json, fix_of};
use forma_world::graph::session::GraphSession;
use forma_world::graph::tokens::estimate;

fn violations(v: &serde_json::Value) -> BTreeSet<String> {
    check_export(v).into_values().flatten().collect()
}

/// Claude: ⌈w/28⌉·⌈h/28⌉ visual tokens up to 1,568 (standard tier); OpenAI GPT-4o high
/// detail: 85 + 170 per 512-px tile after fitting 2048 px and a 768-px short side.
fn image_tokens(w: u32, h: u32) -> (u32, u32) {
    let claude = (w.div_ceil(28) * h.div_ceil(28)).min(1568);
    let s = 768.0 / f64::from(w.min(h));
    let (w2, h2) = (
        (f64::from(w) * s).round() as u32,
        (f64::from(h) * s).round() as u32,
    );
    let gpt = 85 + 170 * w2.div_ceil(512) * h2.div_ceil(512);
    (claude, gpt)
}

#[test]
fn t30_reference_questions_and_fixes() {
    let (g, rules, truth, cams) = world();
    let base = g.clone();
    let mut s = ExpectSession::new(GraphSession::new(g, rules), Some(base));
    let v0 = export_json(&mut s.gs);
    let qs = questions(&v0, &cams);
    assert_eq!(qs.len(), 30);
    let res = reference(&mut s, &qs);
    let ok = res.iter().filter(|r| r.correct).count();
    let calls: usize = res.iter().map(|r| r.calls).sum();
    let tin: usize = res.iter().map(|r| r.tokens_in).sum();
    let tout: usize = res.iter().map(|r| r.tokens_out).sum();
    for r in res.iter().filter(|r| !r.correct) {
        let q = &qs[r.id - 1];
        println!(
            "  wrong q{} {}: answer {:?} truth {:?}",
            r.id, q.kind, r.answer, q.truth
        );
    }
    println!("T30 questions (no images): {ok}/30 correct, {calls} calls, {tin} tokens in + {tout} out (estimator), {:.0} tokens per question", (tin + tout) as f64 / 30.0);

    // Fix tasks: each starts broken; the reference applies the printed fix.
    let tasks = fix_tasks(&truth);
    assert_eq!(tasks.len(), 20);
    let before = violations(&v0);
    let mut fixed = 0;
    let (mut fcalls, mut ftok) = (0usize, 0usize);
    for t in &tasks {
        assert!(
            !fix_ok(&v0, t),
            "task {} ({}) is not broken at the start",
            t.id,
            t.check
        );
        for (tool, st) in &t.reference {
            let r = s.call(tool, st);
            fcalls += 1;
            ftok += estimate(st) + r.tokens;
            // A graph finding prints its fix (every finding of the code is fixed: the brief
            // names no path); an expectation prints its repair.
            let mut fixes: Vec<String> =
                r.text.lines().filter_map(|l| fix_of(l, &t.check)).collect();
            if fixes.is_empty() {
                fixes.extend(
                    forma_world::expect::bench::repairs_in(&r.text)
                        .into_iter()
                        .take(1),
                );
            }
            for f in fixes {
                let r2 = s.call("world", &f);
                fcalls += 1;
                ftok += estimate(&f) + r2.tokens;
            }
            // Expectations that still fail: follow their repairs (as in T31).
            if t.reference[0].0 == "world" {
                let mut log = forma_world::expect::bench::SessionLog::default();
                forma_world::expect::bench::repair_loop(&mut s, &mut log, "FAIL e".into(), 4);
                fcalls += log.calls.len();
                ftok += log
                    .calls
                    .iter()
                    .map(|c| c.input_tokens + c.reply_tokens)
                    .sum::<usize>();
            }
        }
        let v = export_json(&mut s.gs);
        let done = fix_ok(&v, t);
        if done {
            fixed += 1;
        } else {
            println!("  not fixed: task {} {} ({})", t.id, t.check, t.subject);
        }
    }
    let after = violations(&export_json(&mut s.gs));
    let collateral: Vec<&String> = after.difference(&before).collect();
    println!(
        "T30 fixes (no images): {fixed}/20 fixed, {fcalls} calls, {ftok} tokens (estimator); violations before {}, after {}, new elsewhere {}",
        before.len(),
        after.len(),
        collateral.len()
    );
    for c in collateral.iter().take(5) {
        println!("  new violation: {c}");
    }
    let (c1, g1) = image_tokens(1024, 1024);
    println!(
        "T30 image arm (estimate): one look = 6 views at 1024x1024 = {} tokens at Claude's published rate ({c1} per image), {} at GPT-4o high detail ({g1} per image); one look per question = {} tokens for 30 questions (Claude rate), against {} for the no-image reference",
        6 * c1,
        6 * g1,
        30 * 6 * c1,
        tin + tout
    );
    assert!(ok >= 27, "reference answered {ok}/30");
    assert!(fixed >= 18, "reference fixed {fixed}/20");
}
