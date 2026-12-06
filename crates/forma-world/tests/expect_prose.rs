//! Requirements from prose: the T31 brief's eight requirements and other common phrasings
//! become candidate claims that parse and hold on the clean house; unknown phrasing is said.

use forma_world::expect::session::ExpectSession;
use forma_world::graph::gen::generate;
use forma_world::graph::session::GraphSession;

pub const T31_PROSE: [&str; 8] = [
    "every doorway stays clear",
    "nothing floats, tips over or hangs off an edge",
    "nothing tips over",
    "no two objects pass through each other",
    "every lamp stays within reach of its floor",
    "things of one kind in a room share a material",
    "each kitchen keeps three stools",
    "books stay on the living-room wall shelf",
];

#[test]
fn t31_requirements_become_claims() {
    let w = generate("apartments", 400, 31, false).expect("theme");
    let gs = GraphSession::new(w.graph, w.rules);
    let mut s = ExpectSession::new(gs, None);
    let want = [
        "//door* doorway clear",
        "things where dynamic stable",
        "things where dynamic stable",
        "things clear within 5mm",
        "things where name=lamp* top <= 2.1m",
        "every groups uniform material",
        "every //kitchen has 3 stools",
        "//living/book_* on //wall_shelf",
    ];
    for (p, w) in T31_PROSE.iter().zip(want) {
        let (c, missed) = s.with(|cx, _, _| forma_world::expect::prose::from_prose(cx, p));
        assert!(missed.is_empty(), "'{p}' not understood");
        assert_eq!(c.len(), 1, "'{p}': {c:?}");
        assert_eq!(c[0].claim, w, "'{p}'");
    }
    // As goals: candidates are offered, accepted in one statement, and hold on the clean house.
    for p in T31_PROSE {
        let r = s.call("world", &format!("goal {p}"));
        println!("{}", r.text);
        let a = s.call("world", "expect accept all");
        println!("{}", a.text);
        assert!(a.ok, "{}", a.text);
    }
    let fails: Vec<String> =
        s.ex.live()
            .filter(|e| e.outcome.holds != Some(true))
            .map(|e| format!("{} -> {:?} {}", e.text, e.outcome.holds, e.outcome.why))
            .collect();
    assert!(
        fails.is_empty(),
        "requirements fail on the clean house: {fails:?}"
    );
    // Other phrasings, and phrasing it must refuse to guess.
    let other = [
        (
            "the sofa fits through the door",
            Some("sofa fits through door"),
        ),
        (
            "the fridge weighs at most 120 kg",
            Some("fridge mass <= 120kg"),
        ),
        (
            "the wardrobe is no taller than 2.3 m",
            Some("wardrobe height <= 2.3m"),
        ),
        ("the bed is symmetric", Some("bed symmetric")),
        ("make it cosy", None),
        ("every unicorn keeps three horns", None),
        ("the gear ratio is 1:2", None),
    ];
    let mut understood = 0;
    for (p, w) in other {
        let (c, missed) = s.with(|cx, _, _| forma_world::expect::prose::from_prose(cx, p));
        match w {
            Some(w) => {
                assert_eq!(c.first().map(|x| x.claim.as_str()), Some(w), "'{p}'");
                understood += 1;
            }
            None => assert!(
                c.is_empty() && missed.len() == 1,
                "'{p}' must not be guessed: {c:?}"
            ),
        }
    }
    println!("PROSE: 8/8 T31 requirements and {understood}/4 other measurable phrasings become claims; 3/3 unmeasurable or unknown phrasings are refused, not guessed");
}
