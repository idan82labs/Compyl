//! Verifier's compatibility dump: replies of the Blender-backed session `world` tool to old
//! forms, malformed old forms and new-language texts. Compiles on the base revision too
//! (c4925b7: only surface APIs), so the two dumps can be diffed byte for byte:
//!   LANG_VERIFY_COMPAT_OUT=<file> cargo test -p forma-world --test lang_verify_compat
//! Each text runs on a fresh session opened on the same scene.

mod surface_common;

use forma_world::surface::{self, Session};
use surface_common::*;

const TEXTS: &[&str] = &[
    // SPEC.md forms (valid)
    "show",
    "show mug",
    "set gravity=1.62",
    "set gravity=(0,0,-3.7) fps=24 seed=7",
    "set mug.mass=0.35 mug.material=ceramic table.role=static crate.friction=0.6",
    "set mug.mass=auto",
    "set Armature.bone.LeftFoot=foot.L",
    "place mug on(table)",
    "place mug on(table) near(crate, 0.1, 0.4) facing(book)",
    "check",
    "place book beside(crate, 0.05)",
    "place mug in(crate)",
    "set Cube.001.mass=2",
    "place Cube.001 on(table)",
    "set mug.material=glass book.mass=0.5",
    // malformed old forms (their errors must not change)
    "plaec mug on(table)",
    "place mug on table",
    "set mug.mass=",
    "set mug mass=0.3",
    "place mug",
    "set gravity",
    "show nosuch",
    "set nosuch.mass=1",
    "place nosuch on(table)",
    "set mug.mass=abc",
    "place mug on(nosuch)",
    "",
    "   ",
    "set",
    "place",
    "drop mug",
    "put mug",
    "put mug on",
    "set mug.mass=0.3; place mug on(table)",
    "place mug on(table) near(",
    "set mug.material=ceramic,",
    "rule",
    "make mug : cup",
    "set mug pos=(1,2,0)",
    "put mug on table",
    "set mug mass=350g",
    "rule gravity=1.62",
    "rule gravity=1.62m/s2",
    "set table role=static",
    "put mug in crate",
    "put mug on table gap=5cm",
    "set mug mass=0.35kg material=ceramic friction=0.6",
    "set mug height=10cm",
    "put mug against table",
    "set mug yaw=90deg",
    "rule seed=7 fps=24",
];

#[test]
fn dump_session_replies() {
    let out = std::env::var("LANG_VERIFY_COMPAT_OUT").unwrap_or_else(|_| {
        concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../target/lang_verify/compat_session.txt"
        )
        .into()
    });
    let mut text = String::new();
    for (k, t) in TEXTS.iter().enumerate() {
        let root = tmp(&format!("lang_verify_compat_{k}"));
        let (objs, rigs) = table_scene();
        let pull = write_pull(&root.join("scene"), &objs, &rigs, G, 24.0);
        let mut s = Session::load(&root.join("session")).expect("session");
        let r = surface::call(&mut s, "world", &format!("open {}", pull.display()));
        assert!(r.ok, "{}", r.text);
        let r = surface::call(&mut s, "world", t);
        let reply = r.text.replace(&root.display().to_string(), "<ROOT>");
        text.push_str(&format!(">>> world {t}\nok={}\n{reply}\n", r.ok));
    }
    if let Some(d) = std::path::Path::new(&out).parent() {
        std::fs::create_dir_all(d).expect("dir");
    }
    std::fs::write(&out, text).expect("write");
}
