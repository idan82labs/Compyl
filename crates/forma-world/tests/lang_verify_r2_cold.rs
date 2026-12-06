//! Round 2, cold start on the verifier's world: the campus offices of lang_verify_t32.rs,
//! built beside the 9,850-thing apartments world with one patch per office and a stated goal,
//! interrupted after office 40. Checks `ask resume`: its size in estimated tokens, whether it
//! names the last office built (so a scripted continuation can resume), and the same after
//! three global edits made after the last office (the realistic case: the agent edited
//! something else before losing context), and at 98,500 things.

use forma_world::graph::gen;
use forma_world::lang::LangSession;

fn office(k: usize, x: f64, y: f64) -> String {
    let o = format!("campus/o_{k}/room");
    [
        format!("make campus/o_{k} : group"),
        format!("make {o} : room 8m x 6m at=({x}m,{y}m,0m)"),
        format!("make {o}/desk : desk at=({}m,{}m,0m)", x + 1.5, y + 1.5),
        format!("pattern {o}/desk grid 3 x 2 step=2.2m"),
        format!("make {o}/shelf : shelf at=({}m,{}m,0m)", x + 7.2, y + 5.5),
        format!("make {o}/shelf/books : books count=4 varied seed={k}"),
    ]
    .join("\n")
}

fn built(n_apts: usize, offices: usize) -> LangSession {
    let w = gen::generate("apartments", n_apts, 23, false).expect("gen");
    let mut s = LangSession::new(w.graph, w.rules);
    assert!(
        s.call(
            "world",
            "goal build the campus: 80 offices, one patch per office"
        )
        .ok
    );
    assert!(s.call("world", "make campus : place").ok);
    for k in 0..offices {
        let p = office(k + 1, 400.0 + (k % 10) as f64 * 10.0, (k / 10) as f64 * 8.0);
        let r = s.call("world", &p);
        assert!(r.ok, "{p}\n{}", r.text);
    }
    s
}

fn last_office(t: &str) -> usize {
    t.lines()
        .filter_map(|l| l.split("campus/o_").nth(1))
        .filter_map(|x| {
            x.chars()
                .take_while(char::is_ascii_digit)
                .collect::<String>()
                .parse()
                .ok()
        })
        .max()
        .unwrap_or(0)
}

#[test]
fn r2_resume_names_progress_after_other_edits() {
    let mut s = built(10_000, 40);
    let r = s.call("ask", "resume");
    println!(
        "plain: {} est tokens, last office read {}",
        r.tokens,
        last_office(&r.text)
    );
    assert_eq!(last_office(&r.text), 40);
    for e in [
        "set desks height=72cm",
        "confirm",
        "set books in campus material=leather",
        "confirm",
        "rule reach=2.2m",
    ] {
        let _ = s.call("world", e);
    }
    let r = s.call("ask", "resume");
    println!(
        "after 3 edits: {} est tokens, last office read {}\n{}",
        r.tokens,
        last_office(&r.text),
        r.text
    );
    assert!(r.tokens <= 500);
    assert_eq!(
        last_office(&r.text),
        40,
        "resume does not say how far the build got"
    );
}

#[test]
fn r2_resume_size_at_1e5() {
    let mut s = built(100_000, 10);
    let r = s.call("ask", "resume");
    println!("1e5: {} est tokens\n{}", r.tokens, r.text);
    assert!(r.tokens <= 500);
}

/// R13. A room made with the card's `make … : room … at=(x,y,0m)` in a generated world stands
/// unsupported: every wall and the door of each office is FAIL UNSUPPORTED ("0 m above
/// o_1/room/floor"; 24 FAIL for 3 offices). The builder's own cold-start world shows the same
/// (853 FAIL, UNSUPPORTED 800, in results/coldstart.json).
#[test]
fn r13_lang_room_in_a_generated_world_is_supported() {
    let mut s = built(150, 3);
    let f = s.gs.d.agg(&s.gs.g, s.gs.g.root).fails;
    assert_eq!(f, 0, "{f} FAIL after building 3 offices");
}
