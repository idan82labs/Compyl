//! Delta edits: change one parameter or part without resending the program; only the
//! statements that depend on the change are evaluated again.

use forma_core::Scene;
use forma_lang::edit::apply_edits;
use forma_lang::{eval_program_incremental, eval_script, Dialect, ProgramCache};

const SRC: &str = r#"
units("mm")
param d = 90mm in 70mm..120mm
param knob_r = 8mm in 5mm..12mm
def ring(r, z) = (z, circle(r, 48))
boiler = loft([ring(d / 2, 0), ring(d / 2 + 4, 40), ring(d / 2, 80)], 48, smooth="c1") | shell(2)
top = cyl(d / 2, 60, 48) | attach(boiler.top, at="bottom")
lid = cyl(d / 2 - 1, 3, 48) | on(top.top)
knob = sphere(knob_r) | on(lid.top)
"#;

#[test]
fn only_dependents_are_reevaluated() {
    let mut s = Scene::new();
    let mut cache = ProgramCache::default();
    let (_, st) = eval_program_incremental(&mut s, SRC, &mut cache).expect("first run");
    assert_eq!(st.evaluated, st.statements - 1, "all but the def line");
    let boiler_v = std::sync::Arc::clone(s.get_part("boiler").unwrap());

    // A knob-only parameter: the knob is the only part evaluated again.
    let (src2, _) = apply_edits(SRC, "set knob_r = 10mm").unwrap();
    let (_, st) = eval_program_incremental(&mut s, &src2, &mut cache).expect("delta");
    assert_eq!(st.evaluated_names, vec!["knob_r", "knob"], "{st:?}");
    assert!(
        std::sync::Arc::ptr_eq(&boiler_v, s.get_part("boiler").unwrap()),
        "boiler reused, not rebuilt"
    );
    let k = s.get_part("knob").unwrap().aabb().size();
    assert!((k.x - 20.0).abs() < 1e-9);

    // The same result as evaluating the edited program from scratch.
    let mut fresh = Scene::new();
    eval_script(&mut fresh, Dialect::Pipe, &src2).unwrap();
    for p in ["boiler", "top", "lid", "knob"] {
        let (a, b) = (
            s.get_part(p).unwrap().aabb(),
            fresh.get_part(p).unwrap().aabb(),
        );
        assert!(
            (a.min - b.min).len() < 1e-12 && (a.max - b.max).len() < 1e-12,
            "{p}"
        );
    }

    // The body diameter moves everything above it.
    let (src3, _) = apply_edits(&src2, "set d = 100mm").unwrap();
    let (_, st) = eval_program_incremental(&mut s, &src3, &mut cache).expect("delta d");
    assert_eq!(
        st.evaluated_names,
        vec!["d", "boiler", "top", "lid", "knob"]
    );

    // Dropping a part removes it; an error leaves scene and cache untouched.
    let (src4, _) = apply_edits(&src3, "drop knob").unwrap();
    let (_, st) = eval_program_incremental(&mut s, &src4, &mut cache).expect("drop");
    assert_eq!(st.removed_parts, vec!["knob"]);
    assert!(s.get_part("knob").is_err());
    let bad = src4.replace("on(top.top)", "on(top.nowhere)");
    assert!(eval_program_incremental(&mut s, &bad, &mut cache).is_err());
    assert!(s.get_part("lid").is_ok());
    let (_, st) = eval_program_incremental(&mut s, &src4, &mut cache).expect("unchanged");
    assert_eq!(st.evaluated, 0, "{st:?}");
}

#[test]
fn delta_is_small_and_faster() {
    // Measured saving: edit size vs program size, and evaluation time.
    let mut s = Scene::new();
    let mut cache = ProgramCache::default();
    let t0 = std::time::Instant::now();
    eval_program_incremental(&mut s, SRC, &mut cache).unwrap();
    let full = t0.elapsed();
    let edit = "set knob_r = 9mm";
    let (src2, _) = apply_edits(SRC, edit).unwrap();
    let t1 = std::time::Instant::now();
    eval_program_incremental(&mut s, &src2, &mut cache).unwrap();
    let delta = t1.elapsed();
    let ratio = edit.len() as f64 / SRC.trim().len() as f64;
    eprintln!(
        "delta chars {} / program {} = {:.1} %; time {:?} vs {:?}",
        edit.len(),
        SRC.trim().len(),
        ratio * 100.0,
        delta,
        full
    );
    assert!(ratio < 0.15);
    assert!(delta < full);
}
