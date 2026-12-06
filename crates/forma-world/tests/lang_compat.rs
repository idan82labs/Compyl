//! Compatibility: every existing `world` form keeps working with identical replies, and maps
//! onto the new grammar.
//!
//! * Blender-backed sessions (SPEC.md forms): the old grammar is tried first, so those texts
//!   never reach the language; a lang text the old grammar rejects maps onto the old forms
//!   and gives the reply the old form gives.
//! * Graph worlds: the graph session's own entry is untouched (identical replies); through
//!   the lang session, `move rename goal dry` and `make … like … at` are delegated unchanged
//!   (identical replies), and the other forms are lang statements with the same effect
//!   (identical content hash).

mod surface_common;

use std::path::Path;

use forma_world::graph::gen;
use forma_world::graph::session::GraphSession;
use forma_world::lang::LangSession;
use forma_world::surface::{self, parse::parse_world, Session};
use surface_common::*;

fn worlds() -> (GraphSession, LangSession) {
    let a = gen::generate("apartments", 150, 3, true).expect("gen");
    let b = gen::generate("apartments", 150, 3, true).expect("gen");
    (
        GraphSession::new(a.graph, a.rules),
        LangSession::new(b.graph, b.rules),
    )
}

const LIV: &str = "building_1/floor_1/apt_2/living";

/// (old graph form, lang statement with the same effect)
fn pairs() -> Vec<(String, String)> {
    let l = LIV;
    vec![
        (
            format!("set {l}/table material=steel"),
            format!("set {l}/table material=steel"),
        ),
        (
            format!("set {l}/table mass=20kg"),
            format!("set {l}/table mass=20kg"),
        ),
        (
            format!("set {l}/table mass=auto"),
            format!("set {l}/table mass=auto"),
        ),
        (
            format!("set {l}/table scale=1.1"),
            format!("set {l}/table scale=1.1"),
        ),
        (
            format!("set {l}/table role=static"),
            format!("set {l}/table role=static"),
        ),
        (
            format!("set {l}/table pos=(1,2,0)"),
            format!("set {l}/table pos=(1,2,0)m"),
        ),
        (
            format!("set {l}/chair_* material=oak"),
            format!("set {l}/chair_* material=oak"),
        ),
        (
            format!("put {l}/vase on {l}/table"),
            format!("put {l}/vase on {l}/table"),
        ),
        (
            format!("put {l}/vase in {l}"),
            format!("put {l}/vase in {l}"),
        ),
        (format!("drop {l}/chair_2"), format!("drop {l}/chair_2")),
        (
            format!("rename {l}/sofa couch"),
            format!("set {l}/sofa name=couch"),
        ),
        (
            format!("make {l}/chair_9 like {l}/chair_1 at (1,2,0)"),
            format!("make {l}/chair_9 : like {l}/chair_1 at=(1,2,0)m"),
        ),
    ]
}

#[test]
fn graph_forms_have_the_same_effect_in_lang() {
    for (old, new) in pairs() {
        let (mut g, mut s) = worlds();
        let a = g.call("world", &old);
        assert!(a.ok, "old {old}: {}", a.text);
        let b = s.call("world", &new);
        assert!(b.ok, "lang {new}: {}", b.text);
        assert_eq!(
            g.g.content_hash(),
            s.gs.g.content_hash(),
            "different effect: {old} vs {new}\n{}\n{}",
            a.text,
            b.text
        );
    }
}

/// Replies carry wall time; everything else must be byte-identical.
fn mask(t: &str) -> String {
    let mut out = String::new();
    let mut rest = t;
    while let Some(i) = rest.find(" in ") {
        out.push_str(&rest[..i + 4]);
        rest = &rest[i + 4..];
        let n = rest
            .find(|c: char| !(c.is_ascii_digit() || c == '.'))
            .unwrap_or(rest.len());
        if n > 0 && rest[n..].starts_with(" ms") {
            out.push('_');
            rest = &rest[n..];
        }
    }
    out.push_str(rest);
    out
}

/// `things on X` means direct support in both forms (the old graph form and lang agree);
/// `things above X` adds what rests on those at any depth (the jar stacked on a jar). A
/// selector drop needs its dry run first in lang: the same patch is sent twice.
#[test]
fn things_on_is_direct_and_above_is_transitive() {
    let c = "building_1/floor_1/apt_2/kitchen/counter";
    let alive = |gr: &forma_world::graph::Graph| -> std::collections::BTreeSet<String> {
        (0..gr.nodes.len() as u32)
            .map(forma_world::graph::NodeId)
            .filter(|&i| gr.node(i).alive)
            .map(|i| gr.path(i))
            .collect()
    };
    let send = |s: &mut LangSession, t: &str| {
        let r = s.call("world", t);
        assert!(r.text.starts_with("ERR CONFIRM"), "{}", r.text);
        let r = s.call("world", t);
        assert!(r.ok, "{}", r.text);
    };
    let t = format!("drop things on {c}");
    let (mut g, mut s) = worlds();
    assert!(g.call("world", &t).ok);
    send(&mut s, &t);
    assert_eq!(alive(&g.g), alive(&s.gs.g));
    assert_eq!(g.g.content_hash(), s.gs.g.content_hash());
    // `above`: one more, the planted stack (a jar resting on another jar).
    let (g0, mut s2) = worlds();
    send(&mut s2, &format!("drop things above {c}"));
    let (a, b) = (alive(&g0.g), alive(&s2.gs.g));
    let gone_on: Vec<String> = alive(&g0.g).difference(&alive(&s.gs.g)).cloned().collect();
    let gone_above: Vec<&String> = a.difference(&b).collect();
    assert_eq!(gone_above.len(), gone_on.len() + 1, "{gone_above:?}");
    assert!(
        gone_above.iter().all(|p| p.contains("/kitchen/jar_")),
        "{gone_above:?}"
    );
}

/// The intended difference of `set pos` (lang carries what rests on the thing) has an
/// explicit old-behaviour form: `carry=no` moves the thing alone, hash-equal to the old form.
#[test]
fn set_pos_carry_no_is_the_old_form() {
    // The counter carries jars.
    let t = "building_1/floor_1/apt_2/kitchen/counter";
    let (mut g, mut s) = worlds();
    assert!(g.call("world", &format!("set {t} pos=(1,2,0)")).ok);
    let r = s.call("world", &format!("set {t} pos=(1,2,0)m carry=no"));
    assert!(r.ok, "{}", r.text);
    assert_eq!(g.g.content_hash(), s.gs.g.content_hash());
    // Without it, what rests on the table moves along: a different world.
    let (_, mut s2) = worlds();
    assert!(s2.call("world", &format!("set {t} pos=(1,2,0)m")).ok);
    assert_ne!(g.g.content_hash(), s2.gs.g.content_hash());
}

#[test]
fn delegated_graph_forms_reply_identically() {
    let l = LIV;
    for t in [
        format!("move {l}/table by (0.5,0,0)"),
        format!("move {l}/table to (2,2,0)"),
        format!("rename {l}/sofa couch"),
        "goal every door clear".to_string(),
        format!("dry set {l}/table material=steel"),
        format!("make {l}/chair_9 like {l}/chair_1 at (1,2,0)"),
    ] {
        let (mut g, mut s) = worlds();
        let a = g.call("world", &t);
        let b = s.call("world", &t);
        assert_eq!(mask(&a.text), mask(&b.text), "{t}");
        assert_eq!(a.ok, b.ok);
        assert_eq!(g.g.content_hash(), s.gs.g.content_hash());
    }
    // The lang journal holds delegated patches too: replay reproduces the world.
    let (_, mut s) = worlds();
    s.call("world", &format!("move {l}/table by (0.5,0,0)"));
    s.call("world", &format!("set {l}/table height=80cm"));
    let base = gen::generate("apartments", 150, 3, true).expect("gen");
    let h = LangSession::replay(base.graph, base.rules, &s.journal).expect("replay");
    assert_eq!(h, s.gs.g.content_hash());
}

#[test]
fn guard_and_dry_map() {
    let l = LIV;
    let (mut g, mut s) = worlds();
    g.call("world", &format!("set {l}/table material=steel"));
    s.call("world", &format!("set {l}/table material=steel"));
    let a = g.call("world", &format!("@r0 set {l}/table material=oak"));
    let b = s.call("world", &format!("@r0 set {l}/table material=oak"));
    assert!(
        a.text.contains("ERR STALE") && b.text.contains("ERR STALE"),
        "{}\n{}",
        a.text,
        b.text
    );
    assert_eq!(g.g.content_hash(), s.gs.g.content_hash());
    let h = s.gs.g.content_hash();
    let r = s.call("world?", &format!("set {l}/table material=oak"));
    assert!(r.ok && r.text.starts_with("DRY"), "{}", r.text);
    assert_eq!(s.gs.g.content_hash(), h);
}

/// Every `world` example of SPEC.md parses with the old grammar (so the language never sees
/// it and its reply is unchanged).
#[test]
fn spec_forms_never_reach_the_language() {
    let mut n = 0;
    for line in surface::SPEC.lines() {
        let Some(rest) = line.strip_prefix("world ") else {
            continue;
        };
        assert!(parse_world(rest).is_ok(), "{line}");
        n += 1;
    }
    assert!(n >= 8, "{n} examples");
}

fn session(name: &str) -> (Session, std::path::PathBuf) {
    let root = tmp(name);
    let (objs, rigs) = table_scene();
    let pull = write_pull(&root.join("scene"), &objs, &rigs, G, 24.0);
    let s = Session::load(&root.join("session")).expect("session");
    (s, pull)
}

fn open(s: &mut Session, pull: &Path) {
    let r = surface::call(s, "world", &format!("open {}", pull.display()));
    assert!(r.ok, "{}", r.text);
}

/// On a Blender-backed session, lang statements map onto the old forms and reply as they do.
#[test]
fn lang_on_sessions_maps_to_old_forms() {
    for (lang, old) in [
        ("put mug on table", "place mug on(table)"),
        (
            "set mug mass=350g material=ceramic",
            "set mug.mass=0.35 mug.material=ceramic",
        ),
        ("rule gravity=1.62m/s2", "set gravity=1.62"),
        (
            "put book beside crate gap=5cm",
            "place book beside(crate, 0.05)",
        ),
    ] {
        let (mut a, pa) = session(&format!("lang_compat_a_{}", lang.len()));
        let (mut b, pb) = session(&format!("lang_compat_b_{}", lang.len()));
        open(&mut a, &pa);
        open(&mut b, &pb);
        let ra = surface::call(&mut a, "world", lang);
        let rb = surface::call(&mut b, "world", old);
        assert_eq!(ra.text, rb.text, "{lang} vs {old}");
        assert_eq!(ra.ok, rb.ok);
    }
    let (mut a, pa) = session("lang_compat_na");
    open(&mut a, &pa);
    let r = surface::call(&mut a, "world", "drop mug");
    assert!(!r.ok && r.text.contains("NOT_AVAILABLE"), "{}", r.text);
    // A text that is neither keeps the old parse error.
    let r = surface::call(&mut a, "world", "plaec mug on(table)");
    assert!(!r.ok && !r.text.contains("NOT_AVAILABLE"), "{}", r.text);
}

/// On a Blender-backed session the `world` tool takes mechanism statements in lang: the
/// assembly is built by the mech track's `world assemble` path and answers `ask assembly`;
/// the same mechanism as the mech text gives the same reply.
#[test]
fn lang_mechanisms_on_sessions() {
    let lang = "make sc : assembly frames=1..49 ground=base
make base : plate x=20mm y=20mm z=5mm
make crank : link l=40mm
make rod : link l=120mm
make slider : plate x=30mm y=20mm z=10mm
connector base.pivot at=(0,0,0)mm axis=z
connector base.rail at=(0,0,0)mm axis=x ref=z
connector slider.pin at=(0,0,0)mm axis=z
connector slider.rail at=(0,0,0)mm axis=x ref=z
mate base.pivot to crank.a revolute name=crank
mate crank.b to rod.a revolute
mate rod.b to slider.pin revolute
mate base.rail to slider.rail prismatic
drive crank speed=7.5deg/frame
expect slider travel=80mm";
    let mech = "assembly sc\nframes 1 49\nground base\npart base = plate x=20 y=20 z=5\n\
                part crank = link l=40\npart rod = link l=120\npart slider = plate x=30 y=20 z=10\n\
                connector base.pivot at 0,0,0 axis z\nconnector base.rail at 0,0,0 axis x ref z\n\
                connector slider.pin at 0,0,0 axis z\nconnector slider.rail at 0,0,0 axis x ref z\n\
                mate base.pivot to crank.a revolute as crank\nmate crank.b to rod.a revolute\n\
                mate rod.b to slider.pin revolute\nmate base.rail to slider.rail prismatic\n\
                drive crank at 7.5 deg/frame\nexpect slider travel 80mm\n";
    let (mut a, pa) = session("lang_mech_a");
    let (mut b, pb) = session("lang_mech_b");
    open(&mut a, &pa);
    open(&mut b, &pb);
    let ra = surface::call(&mut a, "world", lang);
    let f = b.dir.join("mech.asm");
    std::fs::write(&f, mech).expect("write");
    let rb = surface::call(&mut b, "world", &format!("assemble {}", f.display()));
    assert!(ra.ok, "{}", ra.text);
    assert_eq!(ra.text, rb.text);
    let qa = surface::call(&mut a, "ask", "assembly dof");
    let qb = surface::call(&mut b, "ask", "assembly dof");
    assert!(qa.ok, "{}", qa.text);
    assert_eq!(qa.text, qb.text);
    // An edit in lang on the session's assembly.
    let r = surface::call(&mut a, "world", "set sc/rod l=130mm");
    assert!(r.ok, "{}", r.text);
    // Lang errors are lang's.
    let r = surface::call(&mut a, "world", "mate base.nope to crank.a revolute");
    assert!(!r.ok && r.text.contains("ERR ASSEMBLY"), "{}", r.text);
}
