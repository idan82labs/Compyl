//! Smoke: the expectation surface end to end on a generated house (replies printed).
use forma_world::expect::session::ExpectSession;
use forma_world::graph::gen::generate;
use forma_world::graph::session::GraphSession;

#[test]
fn smoke() {
    let w = generate("apartments", 300, 31, false).expect("theme");
    let base = w.graph.clone();
    let gs = GraphSession::new(w.graph, w.rules);
    let mut s = ExpectSession::new(gs, Some(base));
    let a = "building_1/floor_1/apt_1";
    for t in [
        format!("expect {a}/kitchen has 3 stools"),
        format!("expect {a}/living/book_* on {a}/living/wall_shelf"),
        format!("expect {a}/living/chair_* clear"),
        format!("expect gap {a}/living/chair_1 to {a}/living/table >= 0.1m"),
        format!("expect {a}/living/vase stable under 2kg"),
        format!("expect {a}/bedroom symmetric about x"),
        format!("expect {a}/living unchanged"),
        format!("expect {a}/living/sofa fits through {a}/living/door"),
        format!("expect {a}/kitchen/fridge mass <= 150kg"),
    ] {
        let r = s.call("world", &t);
        println!("> {t}\n{}", r.text);
    }
    for t in [
        format!("drop {a}/kitchen/stool_3"),
        format!("move {a}/living/book_2 by (0,0,0.3)"),
        format!("move {a}/living/chair_2 by (0.3,0,0)"),
        format!("move {a}/bedroom/lamp_r by (0.2,0,0)"),
        format!("set {a}/living/vase material=lead"),
    ] {
        let r = s.call("world", &t);
        println!("> {t}\n{}  [{:?}]", r.text, s.last);
    }
    for q in [
        "brief",
        "expects",
        &format!("clearance {a}/living/chair_2"),
        &format!("supported {a}/living/vase"),
        &format!("compare {a}/living@r0 with {a}/living"),
    ] {
        let r = s.call("ask", q);
        println!("> ask {q}\n{}", r.text);
    }
}
