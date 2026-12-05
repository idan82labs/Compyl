//! `ask lint(character[, frames=(a,b)])`: argument checking and name resolution on a
//! hand-written pull (no Blender). Linting a real animation needs Blender's evaluated
//! armature; the estimator itself is covered by `lint_controls*.rs`.

mod surface_common;

use forma_world::surface::{self, Session};
use surface_common::*;

fn session(name: &str) -> Session {
    let root = tmp(name);
    let (objs, rigs) = room14();
    let pull = write_pull(&root.join("scene"), &objs, &rigs, G, 24.0);
    let mut s = Session::load(&root.join("session")).expect("session");
    let r = surface::call(&mut s, "world", &format!("open {}", pull.display()));
    assert!(r.ok, "{}", r.text);
    s
}

#[test]
fn ask_lint_checks_names_and_arguments() {
    let mut s = session("ask_lint");
    let r = surface::call(&mut s, "ask", "lint(heor)");
    assert!(!r.ok);
    assert!(r.text.contains("ERR UNKNOWN_NAME"), "{}", r.text);
    assert!(r.text.contains("did you mean hero"), "{}", r.text);
    let r = surface::call(&mut s, "ask", "lint(hero, frames=(9,2))");
    assert!(r.text.contains("ERR BAD_ARG"), "{}", r.text);
    let r = surface::call(&mut s, "ask", "lint(hero, speed=2)");
    assert!(r.text.contains("ERR BAD_ARG"), "{}", r.text);
    // A manifest session has no Blender file to evaluate: a clear error, not a verdict.
    let r = surface::call(&mut s, "ask", "lint(hero)");
    assert!(!r.ok, "{}", r.text);
    assert!(r.text.contains("lint(hero): ERR "), "{}", r.text);
    // Other queries in the same call still answer.
    let r = surface::call(&mut s, "ask", "lint(heor); materials()");
    assert!(r.text.contains("materials()"), "{}", r.text);
}
