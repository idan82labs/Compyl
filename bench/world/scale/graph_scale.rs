//! T28/T29 scale benchmark runner (World Graph slice 1).
//!
//! ```text
//! cargo run --release -p forma-world --example graph_scale -- \
//!     [--sizes 100,1000,10000,100000] [--themes warehouse,apartments,factory] \
//!     [--seed 1] [--out DIR] [--export DIR]
//! ```
//!
//! For each theme and size: generation and load time, memory, latency of the main queries,
//! the reference agent on the 12 planted tasks (calls, tokens, success, collateral), reply
//! sizes against budgets, and 50 local edits (T29). Writes `results.jsonl` and
//! `transcripts.jsonl` (every call and reply, for the tokenizer check) into `--out`.
//! `--export DIR` also writes each world as the plain JSON scene graph baselines receive.

use std::io::Write;
use std::time::Instant;

use forma_world::graph::bench::{export_json, locality_run, reference_agent, rss_kb};
use forma_world::graph::gen::generate;
use forma_world::graph::session::GraphSession;
use forma_world::graph::tokens::estimate;
use serde_json::json;

fn arg(args: &[String], k: &str) -> Option<String> {
    args.iter()
        .position(|a| a == k)
        .and_then(|i| args.get(i + 1).cloned())
}

fn timed<T>(f: impl FnOnce() -> T) -> (T, f64) {
    let t0 = Instant::now();
    let v = f();
    (v, t0.elapsed().as_secs_f64() * 1000.0)
}

/// Peak resident memory of this process, kB (Linux `VmHWM`).
fn peak_kb() -> u64 {
    std::fs::read_to_string("/proc/self/status")
        .ok()
        .and_then(|s| {
            s.lines()
                .find(|l| l.starts_with("VmHWM:"))
                .and_then(|l| l.split_whitespace().nth(1))
                .and_then(|v| v.parse().ok())
        })
        .unwrap_or(0)
}

fn load_avg() -> String {
    std::fs::read_to_string("/proc/loadavg")
        .map(|s| s.split_whitespace().take(3).collect::<Vec<_>>().join(" "))
        .unwrap_or_default()
}

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let sizes: Vec<usize> = arg(&args, "--sizes")
        .unwrap_or_else(|| "100,1000,10000,100000".into())
        .split(',')
        .filter_map(|s| s.parse().ok())
        .collect();
    let themes: Vec<String> = arg(&args, "--themes")
        .unwrap_or_else(|| "warehouse,apartments,factory".into())
        .split(',')
        .map(str::to_string)
        .collect();
    let seed: u64 = arg(&args, "--seed")
        .and_then(|s| s.parse().ok())
        .unwrap_or(1);
    let out = std::path::PathBuf::from(arg(&args, "--out").unwrap_or_else(|| ".".into()));
    let export = arg(&args, "--export").map(std::path::PathBuf::from);
    std::fs::create_dir_all(&out)?;
    let mut res = std::fs::File::create(out.join("results.jsonl"))?;
    let mut tr = std::fs::File::create(out.join("transcripts.jsonl"))?;
    println!("theme       n_asked  things   load_ms  rssMB   outline_ms brief_ms find_ms scan_ms | ok/12 calls tok_task(max) | edit_nodes(mean,max) edit_ms(mean,max) | load {}", load_avg());
    for theme in &themes {
        for &n in &sizes {
            let rss0 = rss_kb().unwrap_or(0);
            let (w, gen_ms) = timed(|| generate(theme, n, seed, true).expect("theme"));
            let truth = w.truth.clone();
            let (mut s, load_ms) = timed(|| GraphSession::new(w.graph, w.rules));
            let rss1 = rss_kb().unwrap_or(0);
            let root = s.g.root;
            let things = s.d.agg(&s.g, root).things;
            if let Some(dir) = &export {
                std::fs::create_dir_all(dir)?;
                let p = dir.join(format!("{theme}_{n}_s{seed}.json"));
                std::fs::write(&p, serde_json::to_vec(&export_json(&mut s))?)?;
                let t: Vec<_> = truth
                    .iter()
                    .map(|t| json!({"defect": t.defect, "code": t.code, "subject": t.subject, "brief": t.brief}))
                    .collect();
                std::fs::write(
                    dir.join(format!("{theme}_{n}_s{seed}.truth.json")),
                    serde_json::to_vec_pretty(&t)?,
                )?;
            }
            // Latency of the main queries (a fresh look each; replies recorded).
            let mut q = Vec::new();
            for (name, tool, text) in [
                ("brief", "ask", "brief".to_string()),
                ("outline", "ask", "outline".to_string()),
                (
                    "outline_d3",
                    "ask",
                    "outline depth=3 budget=800".to_string(),
                ),
                ("tree", "ask", "tree".to_string()),
                ("find", "ask", "find all where finding=FLOATING".to_string()),
                ("scan", "ask", "things where material=glass".to_string()),
                ("where", "ask", format!("where is {}", truth[0].subject)),
            ] {
                let (r, ms) = timed(|| s.call(tool, &text));
                writeln!(
                    tr,
                    "{}",
                    json!({"theme": theme, "n": n, "kind": "query", "name": name, "text": text, "reply": r.text, "est": r.tokens})
                )?;
                q.push((name, ms, r.tokens));
            }
            // Budget sweep: the reply never exceeds the budget.
            let mut over = 0usize;
            let mut sweep = Vec::new();
            for b in [30usize, 60, 120, 250, 500, 1000, 2000] {
                for text in [
                    format!("outline budget={b}"),
                    format!("tree depth=4 budget={b}"),
                    format!("brief budget={b}"),
                    format!("find things where dynamic budget={b}"),
                ] {
                    let r = s.call("ask", &text);
                    if r.tokens > b {
                        over += 1;
                    }
                    sweep.push(json!({"budget": b, "text": text, "est": r.tokens}));
                    writeln!(
                        tr,
                        "{}",
                        json!({"theme": theme, "n": n, "kind": "budget", "budget": b, "text": text, "reply": r.text, "est": r.tokens})
                    )?;
                }
            }
            // T28 reference agent.
            let (tasks, agent_ms) = timed(|| reference_agent(&mut s, &truth));
            let ok = tasks.iter().filter(|t| t.success()).count();
            let calls: usize = tasks.iter().map(|t| t.calls.len()).sum();
            let toks: Vec<usize> = tasks.iter().map(|t| t.tokens_in + t.tokens_out).collect();
            for t in &tasks {
                for c in &t.calls {
                    writeln!(
                        tr,
                        "{}",
                        json!({"theme": theme, "n": n, "kind": "task", "code": t.code, "tool": c.tool, "text": c.text, "reply": c.reply, "est": estimate(&c.reply)})
                    )?;
                }
            }
            // T29: 50 local edits.
            let edits = locality_run(&mut s, seed + 100, 50);
            for e in &edits {
                writeln!(
                    tr,
                    "{}",
                    json!({"theme": theme, "n": n, "kind": "edit", "text": e.text, "est": e.reply_tokens, "recomputed": e.recomputed})
                )?;
            }
            let en: Vec<u64> = edits.iter().map(|e| e.recomputed).collect();
            let et: Vec<f64> = edits.iter().map(|e| e.ms).collect();
            let mean_n = en.iter().sum::<u64>() as f64 / en.len().max(1) as f64;
            let mean_t = et.iter().sum::<f64>() / et.len().max(1) as f64;
            let max_t = et.iter().copied().fold(0.0, f64::max);
            let rss2 = rss_kb().unwrap_or(0);
            let la = load_avg();
            let get = |k: &str| q.iter().find(|x| x.0 == k).map_or(0.0, |x| x.1);
            println!(
                "{theme:<11} {n:>7} {things:>7} {load_ms:>9.1} {:>7.1} {:>9.2} {:>8.2} {:>7.2} {:>7.2} | {ok:>2}/12 {calls:>3} {:>4.0}({:>4}) | {mean_n:>6.1},{:>5} {mean_t:>7.2},{max_t:>7.2} | load {la}",
                rss1.max(rss0) as f64 / 1024.0,
                get("outline"),
                get("brief"),
                get("find"),
                get("scan"),
                toks.iter().sum::<usize>() as f64 / toks.len().max(1) as f64,
                toks.iter().max().copied().unwrap_or(0),
                en.iter().max().copied().unwrap_or(0),
            );
            writeln!(
                res,
                "{}",
                json!({
                    "theme": theme, "n_asked": n, "things": things, "seed": seed,
                    "gen_ms": gen_ms, "load_ms": load_ms, "rss_kb_delta": rss1.saturating_sub(rss0), "rss_kb_after": rss2, "peak_kb": peak_kb(),
                    "queries": q.iter().map(|(k, ms, t)| json!({"name": k, "ms": ms, "est_tokens": t})).collect::<Vec<_>>(),
                    "budget_over": over, "budget_sweep": sweep,
                    "tasks": tasks.iter().map(|t| json!({"defect": t.defect, "code": t.code, "calls": t.calls.len(), "tokens_in": t.tokens_in, "tokens_out": t.tokens_out, "fixed": t.fixed, "new_findings": t.new_findings, "collateral": t.collateral, "success": t.success(), "ms": t.ms})).collect::<Vec<_>>(),
                    "agent_ms": agent_ms,
                    "edits": edits.iter().map(|e| json!({"text": e.text, "recomputed": e.recomputed, "invalidated": e.invalidated, "ms": e.ms, "reply_tokens": e.reply_tokens, "ok": e.ok})).collect::<Vec<_>>(),
                    "loadavg": la,
                })
            )?;
        }
    }
    Ok(())
}
