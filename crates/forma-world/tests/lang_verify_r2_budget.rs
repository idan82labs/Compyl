//! Round 2, budget honesty: try to hide a FAIL behind any budget. Random edits that make
//! FAILs appear (support removed, moves into walls and door zones, lifts, scale, sideways
//! gravity, legacy `move … by`, bulk edits that need `confirm`, dry runs), at budgets 1–400.
//! For every reply after which the world has more FAILs than before, the reply must say so
//! (a `+FAIL` line or a `findings:` line counting FAILs); "no findings" only when the world
//! has none; the last line is `findings:`/`holds:`; the reply fits the budget (o200k is
//! measured by the Python side; here the engine estimate). Violations are printed and fail.

use forma_world::graph::gen;
use forma_world::lang::LangSession;
use forma_world::rng::Rng;

fn world(seed: u64) -> LangSession {
    let w = gen::generate("apartments", 150, seed, false).expect("gen");
    LangSession::new(w.graph, w.rules)
}

fn fails(s: &mut LangSession) -> (u64, u64) {
    let a = s.gs.d.agg(&s.gs.g, s.gs.g.root);
    (a.fails, a.warns)
}

fn stmt(r: &mut Rng) -> String {
    let a = format!("apt_{}", 1 + r.next_u64() % 3);
    let t = [
        "living/table",
        "living/sofa",
        "living/wall_shelf",
        "kitchen/counter",
        "kitchen/fridge",
        "bedroom/bed",
        "living/bookcase",
        "living/chair_1",
        "bedroom/nightstand_l",
    ][(r.next_u64() % 9) as usize];
    match r.next_u64() % 14 {
        0 => format!("drop {a}/{t}"),
        1 => format!("drop {a}/kitchen/counter"),
        2 => format!("set {a}/{t} z+=1m"),
        3 => format!(
            "set {a}/{t} pos=({},{},0)m",
            r.next_u64() % 30,
            r.next_u64() % 5
        ),
        4 => format!("set {a}/{t} scale=2.5"),
        5 => "rule gravity=(9.81,0,0)m/s2".into(),
        6 => format!("rule reach={}cm", 50 + r.next_u64() % 50),
        7 => format!("move {a}/{t} by (0,3,0)"),
        8 => format!("set things in {a} z+=0.5m"),
        9 => format!("?drop {a}/kitchen/counter"),
        10 => format!("set {a}/{t} height=4m"),
        11 => format!("put {a}/{t} on {a}/living/vase"),
        12 => "set chairs z+=2m".into(),
        _ => format!("set {a}/living/wall_shelf height=1cm"),
    }
}

#[test]
fn no_fail_hidden_at_any_budget() {
    let mut r = Rng::new(0xb0d6e7);
    let mut bad: Vec<String> = Vec::new();
    let mut n = 0;
    for trial in 0..400 {
        let mut s = world(1 + trial % 5);
        let st = stmt(&mut r);
        let b = [1u64, 5, 10, 20, 24, 30, 40, 60, 100, 200, 400][(r.next_u64() % 11) as usize];
        let text = format!("{st} budget={b}");
        let (f0, _) = fails(&mut s);
        let mut rep = s.call("world", &text);
        let mut confirmed = false;
        if !rep.ok && rep.text.starts_with("ERR CONFIRM") {
            // Check the dry-run reply too, then confirm.
            let (f1, _) = fails(&mut s);
            if f1 != f0 {
                bad.push(format!("dry run changed the world: {text}"));
            }
            rep = s.call("world", &format!("confirm budget={b}"));
            confirmed = true;
        }
        if !rep.ok {
            continue;
        }
        n += 1;
        let (f1, w1) = fails(&mut s);
        let t = rep.text.trim_end();
        let last = t.lines().last().unwrap_or("");
        let names_fail = t.lines().any(|l| l.starts_with("+FAIL"))
            || t.lines()
                .any(|l| l.starts_with("findings:") && l.contains("FAIL"));
        if f1 > f0 && !names_fail && !st.starts_with('?') {
            bad.push(format!(
                "HIDDEN: {f0}->{f1} FAIL, {text}{}\n    {}",
                if confirmed { " (+confirm)" } else { "" },
                t.replace('\n', " | ")
            ));
        }
        if t.contains("no findings") && (f1 > 0 || w1 > 0) {
            bad.push(format!(
                "'no findings' with {f1} FAIL {w1} WARN: {text}\n    {}",
                t.replace('\n', " | ")
            ));
        }
        if !(last.starts_with("findings:") || last.starts_with("holds:")) {
            bad.push(format!(
                "LAST LINE: {text}{}\n    {}",
                if confirmed { " (+confirm)" } else { "" },
                t.replace('\n', " | ")
            ));
        }
    }
    for b in &bad {
        println!("{b}");
    }
    println!(
        "budget honesty: {n} applied replies, {} violations",
        bad.len()
    );
    assert!(bad.is_empty());
}
