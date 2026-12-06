//! A kernel-built model through the whole surface: program → look → critique → edit → shot.
//! The preview path needs no Blender; the Cycles final runs only when `FORMA_BLENDER_PY` is set.

use std::path::{Path, PathBuf};

use forma_world::surface::{self, approx_tokens, Session};

fn tmp(name: &str) -> PathBuf {
    let d = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("model")
        .join(name);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("tmp dir");
    d
}

/// A small kettle: body with a capacity, a hinged lid, a knob and a handle through the wall.
const KETTLE: &str = r#"// e2e kettle
units("mm")
param d = 80mm in 60mm..110mm
body = cyl(d / 2, 70, 48) | shell(1.5) | fillet("convex", 0.4) | connector("hinge", at=(0, d / 2 + 1, 37), axis=(-1, 0, 0)) | finish("brushed_steel") | capacity(250ml, fill=20)
lid = cyl(d / 2, 4, 48) | fillet("convex", 1) | on(body.top) | hinge(body.hinge, range=(0, 80)) | finish("brushed_steel")
knob = sphere(7) | coaxial(lid) | on(lid.top) | finish("phenolic_black")
handle = box(10, 12, 50) | fillet("convex", 2) | onto(body, az=0, z=0, gap=-1) | through(body) | finish("phenolic_black")
"#;

fn images(r: &surface::Reply) -> Vec<PathBuf> {
    r.json["images"]
        .as_array()
        .map(|a| {
            a.iter()
                .filter_map(|v| v.as_str())
                .map(PathBuf::from)
                .collect()
        })
        .unwrap_or_default()
}

fn png_ok(p: &Path) {
    let b = std::fs::read(p).unwrap_or_else(|e| panic!("{}: {e}", p.display()));
    assert!(
        b.len() > 1000 && b.starts_with(b"\x89PNG"),
        "{}",
        p.display()
    );
}

#[test]
fn program_look_critique_edit_shot() {
    let root = tmp("kettle");
    let prog = root.join("kettle.fp");
    std::fs::write(&prog, KETTLE).unwrap();
    let mut s = Session::load(&root.join("session")).expect("session");

    let r = surface::call(&mut s, "world", &format!("open {}", prog.display()));
    assert!(r.ok, "{}", r.text);

    // The sketch names every part, carries provenance tags and stays within budget.
    let r = surface::call(&mut s, "ask", "look");
    assert!(r.ok, "{}", r.text);
    for p in ["body", "lid", "knob", "handle"] {
        assert!(r.text.contains(p), "sketch lacks {p}:\n{}", r.text);
    }
    assert!(r.text.contains("~ estimated"), "{}", r.text);
    assert!(
        approx_tokens(&r.text) <= 400,
        "sketch {} tokens:\n{}",
        approx_tokens(&r.text),
        r.text
    );

    // Critique of a seated, rounded, finished model: no FAIL.
    let r = surface::call(&mut s, "ask", "critique");
    assert!(r.ok, "{}", r.text);
    assert!(!r.text.contains(" FAIL "), "{}", r.text);

    // A delta edit of one parameter; the dependents recompute.
    let r = surface::call(&mut s, "world", "edit set d = 90mm");
    assert!(r.ok, "{}", r.text);
    let r = surface::call(&mut s, "ask", "look part body");
    assert!(r.ok && r.text.contains("body"), "{}", r.text);
    // The delta sheet shows before and after side by side.
    let r = surface::call(&mut s, "ask", "look delta front");
    assert!(r.ok, "{}", r.text);
    png_ok(&images(&r)[0]);

    // A seeded fault is caught with a one-line fix.
    let r = surface::call(&mut s, "world", "edit knob = sphere(7) | coaxial(lid) | on(lid.top) | move(0, 0, 5) | finish(\"phenolic_black\")");
    assert!(r.ok, "{}", r.text);
    let r = surface::call(&mut s, "ask", "critique");
    let line = r
        .text
        .lines()
        .find(|l| l.contains("G_NO_CONTACT"))
        .unwrap_or_else(|| panic!("{}", r.text));
    assert!(line.contains("knob") && line.contains(" -> "), "{line}");

    // Preview shot: an in-process image, labelled, with its timing and load.
    let r = surface::call(&mut s, "shot", "preview hero");
    assert!(r.ok, "{}", r.text);
    assert!(r.text.contains("load"), "{}", r.text);
    let ims = images(&r);
    assert_eq!(ims.len(), 1, "{}", r.json);
    png_ok(&ims[0]);

    // Cycles final through the fixed bridge commands, when Blender is present.
    if std::env::var_os("FORMA_BLENDER_PY").is_some_and(|v| !v.is_empty()) {
        let r = surface::call(&mut s, "shot", "final hero spp=8 res=320x180");
        assert!(r.ok, "{}", r.text);
        let ims = images(&r);
        assert_eq!(ims.len(), 1, "{}", r.json);
        png_ok(&ims[0]);
    } else {
        eprintln!("SKIP shot final: FORMA_BLENDER_PY is not set");
    }
}

#[test]
fn trial_one_pot_has_no_failures() {
    let pot =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../bench/world/modeling/trial1/pot.fp");
    let root = tmp("pot");
    let mut s = Session::load(&root.join("session")).expect("session");
    let r = surface::call(&mut s, "world", &format!("open {}", pot.display()));
    assert!(r.ok, "{}", r.text);
    let r = surface::call(&mut s, "ask", "look");
    assert!(
        approx_tokens(&r.text) <= 400,
        "sketch {} tokens:\n{}",
        approx_tokens(&r.text),
        r.text
    );
    let r = surface::call(&mut s, "ask", "critique");
    assert!(r.ok && !r.text.contains(" FAIL "), "{}", r.text);
}
