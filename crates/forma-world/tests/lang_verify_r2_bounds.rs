//! Round 2, bounds: the per-statement cap (2,000 members) is not a per-patch cap. Ten
//! `pattern … grid 44 x 45` (1,980 each) in one patch did not return within 120 s (measured);
//! here a 15 s limit. Plus two inputs that must simply return: a 200,000-character name and a
//! patch of 20,000 statements.

use std::sync::mpsc;
use std::time::{Duration, Instant};

use forma_world::graph::gen;
use forma_world::lang::LangSession;

fn within(secs: u64, text: String) -> Result<(bool, String, f64), String> {
    let (tx, rx) = mpsc::channel();
    std::thread::spawn(move || {
        let w = gen::generate("apartments", 150, 4, false).expect("gen");
        let mut s = LangSession::new(w.graph, w.rules);
        let t0 = Instant::now();
        let r = s.call("world", &text);
        let _ = tx.send((
            r.ok,
            r.text
                .lines()
                .next()
                .unwrap_or("")
                .chars()
                .take(160)
                .collect(),
            t0.elapsed().as_secs_f64(),
        ));
    });
    rx.recv_timeout(Duration::from_secs(secs))
        .map_err(|_| format!("no reply within {secs} s"))
}

#[test]
fn r2_ten_capped_patterns_in_one_patch() {
    let t = (0..10)
        .map(|_| "pattern apt_1/living/chair_1 grid 44 x 45 step=1m")
        .collect::<Vec<_>>()
        .join("; ");
    let r = within(15, t);
    println!("{r:?}");
    assert!(r.is_ok(), "{r:?}");
}

#[test]
fn r2_long_name_and_long_patch_return() {
    let a = within(
        20,
        format!(
            "make apt_1/living/{} : crate at=(1,1,0)m",
            "a".repeat(200_000)
        ),
    );
    println!(
        "long name: {:?}",
        a.as_ref()
            .map(|x| (x.0, x.1.chars().take(80).collect::<String>(), x.2))
    );
    let b = within(
        60,
        (0..20_000)
            .map(|i| format!("set apt_1/living/table height={}cm", 70 + i % 20))
            .collect::<Vec<_>>()
            .join("; "),
    );
    println!("20k statements: {:?}", b);
    assert!(a.is_ok() && b.is_ok());
}
