//! The graph surface on a real session (hand-written pull, no Blender): routing next to the
//! existing queries, handles across an edit made by the `world` tool, `ask changed`, the
//! persisted memory, and `budget=N` on existing replies.

mod surface_common;

use forma_world::graph::tokens::estimate;
use forma_world::surface::{self, Session};
use surface_common::*;

#[test]
fn graph_statements_on_a_session() {
    let root = tmp("graph_surface");
    let (objs, rigs) = room14();
    let pull = write_pull(&root.join("scene"), &objs, &rigs, G, 24.0);
    let mut s = Session::load(&root.join("session")).expect("session");
    let r = surface::call(&mut s, "world", &format!("open {}", pull.display()));
    assert!(r.ok, "{}", r.text);
    let rev0 = s.state.revision;

    let o = surface::call(&mut s, "ask", "outline");
    println!("{}", o.text);
    assert!(o.ok, "{}", o.text);
    assert!(o.text.starts_with(&format!("ASK r{rev0}\n")), "{}", o.text);
    assert!(o.text.contains("table"), "{}", o.text);
    assert!(estimate(&o.text) <= 400, "{}", o.text);

    let w = surface::call(&mut s, "ask", "where is mug");
    assert!(w.ok && w.text.contains("mug"), "{}", w.text);
    // The existing query keeps its own reply.
    let legacy = surface::call(&mut s, "ask", "where(mug)");
    assert!(
        legacy.ok && legacy.text.contains(" seed="),
        "{}",
        legacy.text
    );

    let q = surface::call(&mut s, "ask", "things where dynamic");
    assert!(
        q.ok && q.text.contains("@q1 = things where dynamic"),
        "{}",
        q.text
    );

    // An edit through the world tool: the mirror is rebuilt and diffed by path.
    let e = surface::call(&mut s, "world", "place book_a on(shelf)");
    assert!(e.ok, "{}", e.text);
    let rev1 = s.state.revision;
    assert!(rev1 > rev0);
    let c = surface::call(&mut s, "ask", &format!("changed since r{rev0}"));
    println!("{}", c.text);
    assert!(c.ok, "{}", c.text);
    assert!(c.text.contains("edit outside the graph"), "{}", c.text);
    let o2 = surface::call(&mut s, "ask", "outline depth=3 budget=800");
    assert!(
        o2.text.contains(&format!("[changed r{rev1}]")),
        "{}",
        o2.text
    );
    let h = surface::call(&mut s, "ask", "@q1");
    assert!(
        h.text.contains(&format!("(@q1 r{rev0}->r{rev1}:")),
        "{}",
        h.text
    );

    // Memory persists next to the session.
    let p: serde_json::Value = serde_json::from_slice(
        &std::fs::read(root.join("session").join("graph.json")).expect("graph.json"),
    )
    .expect("json");
    assert_eq!(p["rev"].as_u64(), Some(rev1));
    assert!(p["handles"].as_array().is_some_and(|h| !h.is_empty()));

    // `budget=N` caps an existing reply; without it the reply is unchanged.
    let full = surface::call(&mut s, "ask", "findings() relations(mug)");
    let again = surface::call(&mut s, "ask", "findings() relations(mug)");
    assert_eq!(full.text, again.text);
    let cut = surface::call(&mut s, "ask", "findings() relations(mug) budget=40");
    assert!(estimate(&cut.text) <= 40, "{}", cut.text);
    if estimate(&full.text) > 40 {
        assert!(
            cut.text.contains("lines cut; ask findings() budget=120"),
            "{}",
            cut.text
        );
    }
}
