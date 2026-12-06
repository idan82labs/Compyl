//! Verifier's scaling scan (track `expect`, claim "local queries flat from 10² to 10⁵").
//!
//! Unlike the builder's bench (one query repeated 20 times, median of the repeats), each local
//! question here is asked once per apartment over 20 different apartments (first asks, no
//! warm reply cache), and the non-local questions (set queries, `propose`, `brief`, `expects`,
//! `find failing`) are timed on the same worlds. Replies are written as JSON lines to
//! `$VERIFY_OUT/replies_<n>.jsonl` for counting with a real tokenizer.
//! Sizes from `VERIFY_SIZES` (default 100,1000).

use std::time::Instant;

use forma_world::expect::session::ExpectSession;
use forma_world::graph::gen::generate;
use forma_world::graph::session::GraphSession;
use forma_world::rng::Rng;

fn esc(s: &str) -> String {
    let mut o = String::new();
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            c if (c as u32) < 0x20 => o.push(' '),
            c => o.push(c),
        }
    }
    o
}

#[test]
fn verify_query_scaling() {
    let sizes: Vec<usize> = std::env::var("VERIFY_SIZES")
        .unwrap_or_else(|_| "100,1000".into())
        .split(',')
        .filter_map(|x| x.trim().parse().ok())
        .collect();
    let out = std::env::var("VERIFY_OUT").ok();
    for n in sizes {
        let t0 = Instant::now();
        let w = generate("apartments", n, 5, false).expect("theme");
        let mut s = ExpectSession::new(GraphSession::new(w.graph, w.rules), None);
        let build = t0.elapsed().as_secs_f64();
        let things = s.things().len();
        let apts: Vec<String> =
            s.gs.g
                .glob("building_*/floor_*/apt_*")
                .into_iter()
                .map(|i| s.gs.g.path(i))
                .collect();
        let mut r = Rng::new(3);
        let picks: Vec<String> = (0..20)
            .map(|_| apts[(r.next_u64() % apts.len() as u64) as usize].clone())
            .collect();
        let mut lines: Vec<String> = Vec::new();
        let rec = |q: &str, ms: f64, text: &str, lines: &mut Vec<String>| {
            lines.push(format!(
                "{{\"n\":{things},\"q\":\"{}\",\"ms\":{ms:.4},\"est\":{},\"reply\":\"{}\"}}",
                esc(q),
                forma_world::graph::tokens::estimate(text),
                esc(text)
            ));
        };
        // Local questions, first ask per apartment.
        let local = [
            "distance {A}/living/chair_1 to {A}/living/table",
            "clearance {A}/living/chair_2",
            "supported {A}/living/vase",
            "touching {A}/living/table tol=0.5m",
            "between {A}/living/sofa and {A}/living/table",
        ];
        for q in local {
            let mut v = Vec::new();
            for a in &picks {
                let qq = q.replace("{A}", a);
                let t = Instant::now();
                let rep = s.call("ask", &qq);
                v.push(t.elapsed().as_secs_f64() * 1000.0);
                assert!(rep.ok, "{qq}: {}", rep.text);
                rec(&qq, *v.last().expect("t"), &rep.text, &mut lines);
            }
            v.sort_by(f64::total_cmp);
            println!(
                "SCALEQ things={things} build_s={build:.2} local `{q}` first-ask median {:.3} ms max {:.3} ms",
                v[v.len() / 2],
                v[v.len() - 1]
            );
        }
        // Expectations so `expects`/`brief` have content.
        let a = &apts[0];
        for c in [
            format!("{a}/kitchen has 3 stools"),
            format!("{a}/living/chair_* clear"),
            format!("{a}/living/vase stable under 1kg"),
            "things where stem=vase mass <= 50kg".to_string(),
        ] {
            s.call("world", &format!("expect {c}"));
        }
        let nonlocal = [
            ("ask", "outliers budget=4000"),
            ("ask", "outliers"),
            ("ask", "attachments budget=1000"),
            ("ask", "loads budget=1000"),
            ("ask", "entry budget=1000"),
            ("ask", "agg mean mass of things by kind"),
            ("ask", "top 5 things by mass"),
            ("ask", "propose n=12"),
            ("ask", "brief"),
            ("ask", "expects"),
            ("ask", "find failing"),
            ("world", "expect things where stem=chair clear"),
        ];
        for (tool, q) in nonlocal {
            let t = Instant::now();
            let rep = s.call(tool, q);
            let ms = t.elapsed().as_secs_f64() * 1000.0;
            rec(q, ms, &rep.text, &mut lines);
            println!(
                "SCALEQ things={things} nonlocal `{tool} {q}` {ms:.2} ms est_tokens {} ok={} first: {}",
                forma_world::graph::tokens::estimate(&rep.text),
                rep.ok,
                rep.text.lines().nth(1).unwrap_or("").trim().chars().take(140).collect::<String>()
            );
        }
        if let Some(dir) = &out {
            std::fs::create_dir_all(dir).expect("dir");
            std::fs::write(
                format!("{dir}/replies_{n}.jsonl"),
                format!("{}\n", lines.join("\n")),
            )
            .expect("write");
        }
    }
}
