//! Selectors and handles: narrowing, use as an edit target, invalidation against the
//! revision, and the revision guard on edits (`world @rN ...`).

use forma_world::graph::gen::generate;
use forma_world::graph::session::GraphSession;

fn session() -> GraphSession {
    let w = generate("warehouse", 300, 4, false).expect("theme");
    GraphSession::new(w.graph, w.rules)
}

fn count(reply: &str) -> usize {
    reply
        .split(": ")
        .nth(1)
        .and_then(|s| s.split(" match").next())
        .and_then(|s| s.trim().parse().ok())
        .expect("a handle line `@qN = ...: N match`")
}

#[test]
fn handles_narrow_and_stay_subsets() {
    let mut s = session();
    let r1 = s.call("ask", "things where dynamic");
    assert!(r1.text.contains("@q1 = "), "{}", r1.text);
    let n1 = count(&r1.text);
    assert!(n1 > 10, "{}", r1.text);
    let r2 = s.call("ask", "@q1 where name=box_1");
    assert!(
        r2.text.contains("@q2 = @q1 where name=box_1"),
        "{}",
        r2.text
    );
    let n2 = count(&r2.text);
    assert!(n2 > 0 && n2 < n1, "{n2} of {n1}\n{}", r2.text);
    let q1 = s.handles[0].ids.clone();
    assert!(s.handles[1].ids.iter().all(|x| q1.contains(x)));
    // The same selector evaluates to the same set (deterministic order too).
    let r3 = s.call("ask", "things where dynamic");
    assert_eq!(s.handles[2].ids, q1);
    assert_eq!(count(&r3.text), n1);
}

#[test]
fn handles_are_tied_to_their_revision() {
    let mut s = session();
    let r = s.call("ask", "things where material=steel");
    let n0 = count(&r.text);
    let boxes = s.call("ask", "things where name=box_2");
    let target = s.handles[1].ids[0];
    let p = s.g.path(target);
    assert_eq!(s.handles[0].rev, 0);
    let w = s.call("world", &format!("set {p} material=steel"));
    assert!(w.ok && s.rev() == 1, "{}\n{}", boxes.text, w.text);
    // Re-evaluated on use, with the change stated.
    let again = s.call("ask", "@q1");
    assert!(
        again
            .text
            .contains(&format!("(@q1 r0->r1: {n0} -> {})", n0 + 1)),
        "{}",
        again.text
    );
    assert_eq!(s.handles[0].rev, 1);
    assert!(s.handles[0].ids.contains(&target));
    // An unknown handle is an error, not an empty set.
    let bad = s.call("ask", "@q99 where mass>1kg");
    assert!(
        !bad.ok && bad.text.contains("no handle @q99"),
        "{}",
        bad.text
    );
}

#[test]
fn handles_are_edit_targets() {
    let mut s = session();
    s.call("ask", "things where name=box_3");
    let ids = s.handles[0].ids.clone();
    assert!(ids.len() > 3);
    let w = s.call("world", "set @q1 mass=2kg");
    assert!(w.ok, "{}", w.text);
    assert_eq!(s.journal.last().expect("entry").ops.len(), ids.len());
    for x in ids {
        assert_eq!(s.g.node(x).params.mass, Some(2.0));
    }
}

#[test]
fn revision_guard_refuses_stale_edits() {
    let mut s = session();
    s.call("ask", "things where name=box_4");
    let a = s.g.path(s.handles[0].ids[0]);
    let b = s.g.path(s.handles[0].ids[1]);
    let w = s.call("world", &format!("move {a} by (0,0,0.0)"));
    assert!(w.ok);
    let w = s.call("world", &format!("set {a} material=steel"));
    assert!(w.ok && s.rev() >= 1, "{}", w.text);
    let rev = s.rev();
    let jl = s.journal.len();
    // `a` changed after r0: refused with the difference, nothing applied.
    let r = s.call("world", &format!("@r0 set {a} material=oak"));
    assert!(!r.ok, "{}", r.text);
    assert!(
        r.text.contains("ERR STALE") && r.text.contains("nothing applied"),
        "{}",
        r.text
    );
    assert!(
        r.text.contains("material"),
        "the difference is shown:\n{}",
        r.text
    );
    assert_eq!((s.rev(), s.journal.len()), (rev, jl));
    // `b` did not change since r0: the guard passes.
    let r = s.call("world", &format!("@r0 set {b} material=oak"));
    assert!(r.ok, "{}", r.text);
    // Guarding with the current revision passes for `a` too.
    let r = s.call("world", &format!("@r{} set {a} material=oak", s.rev()));
    assert!(r.ok, "{}", r.text);
}
