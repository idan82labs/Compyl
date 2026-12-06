//! Parts as first-class objects: parameters with units and ranges, frames, parents,
//! connectors, relations kept as data, finishes, capacities.

use forma_core::math::Vec3;
use forma_core::Scene;
use forma_lang::{eval_script, Dialect};

fn run(script: &str) -> Scene {
    let mut s = Scene::new();
    let obs = eval_script(&mut s, Dialect::Pipe, script)
        .unwrap_or_else(|e| panic!("script failed:\n{script}\nerr: {e}"));
    assert!(obs.ok, "{}", obs.text);
    s
}

fn err(script: &str) -> String {
    let mut s = Scene::new();
    eval_script(&mut s, Dialect::Pipe, script).expect_err("should fail")
}

const POT: &str = r#"
units("mm")
param body_d = 90mm in 70mm..120mm
param wall = 2mm in 1.5mm..4mm
boiler = cyl(body_d / 2, 80, 48) | shell(wall) | finish("cast_aluminium", wear=0.3, seed=7) | capacity(150ml, fill=60)
top = cyl(body_d / 2, 70, 48) | connector("hinge", at=(0, -body_d / 2, 35), axis=(1, 0, 0)) | attach(boiler.top, at="bottom") | finish("cast_aluminium")
lid = cyl(body_d / 2 - 1, 3, 48) | on(top.top) | hinge(top.hinge, range=(0, 110))
knob = sphere(8) | coaxial(lid) | on(lid) | finish("phenolic_black")
handle = box(10, 14, 60) | onto(top, az=0, z=80) | through(top) | finish("phenolic_black")
"#;

#[test]
fn parts_record_frames_parents_relations_and_finishes() {
    let s = run(POT);
    let m = &s.model;
    // Parameters with units and ranges at the top of the program.
    let p = &m.params["body_d"];
    assert_eq!(p.unit, "mm");
    assert_eq!(p.value, 90.0);
    assert_eq!(p.range, Some((70.0, 120.0)));
    // Parents follow the first relation; frames are rigid world_from_local.
    assert_eq!(m.parts["top"].parent.as_deref(), Some("boiler"));
    assert_eq!(m.parts["lid"].parent.as_deref(), Some("top"));
    assert_eq!(m.parts["boiler"].parent, None);
    // Primitives are centred: the boiler spans z -40..40, `top` is built at -35..35 and
    // attached to the boiler's top, so its frame moved it up by 75.
    assert!(
        (m.parts["top"].frame_t[2] - 75.0).abs() < 1e-9,
        "{:?}",
        m.parts["top"].frame_t
    );
    let top = s.get_part("top").unwrap().aabb();
    assert!((top.min.z - 40.0).abs() < 1e-9 && (top.max.z - 110.0).abs() < 1e-9);
    // The user connector moved with the part.
    let h = &m.parts["top"].connectors["hinge"];
    assert!(
        (h.origin[2] - 110.0).abs() < 1e-9 && h.source == "user",
        "{h:?}"
    );
    // Relations are data, with the free axis and range of the hinge.
    let hinge = m
        .relations
        .iter()
        .find(|r| r.kind == "hinge")
        .expect("hinge");
    assert_eq!(
        (
            hinge.part_a.as_str(),
            hinge.part_b.as_str(),
            hinge.connector_b.as_str()
        ),
        ("lid", "top", "hinge")
    );
    assert_eq!(hinge.range, Some((0.0, 110.0)));
    assert_eq!(hinge.free_kind.as_deref(), Some("rotate"));
    let (o, a) = hinge.free_axis.unwrap();
    assert!((o[2] - 110.0).abs() < 1e-9 && (a[0] - 1.0).abs() < 1e-12);
    let co = m
        .relations
        .iter()
        .find(|r| r.kind == "coaxial")
        .expect("coaxial");
    assert_eq!(co.free_kind.as_deref(), Some("rotate+slide"));
    assert!(m
        .relations
        .iter()
        .any(|r| r.kind == "through" && r.part_a == "handle" && r.contact == "through"));
    // The handle sits on the outer surface of `top` at +x.
    let hb = s.get_part("handle").unwrap().aabb();
    assert!((hb.min.x - 45.0).abs() < 0.2, "handle min x {}", hb.min.x);
    // Finishes with knobs; the capacity in mm³.
    let f = m.parts["boiler"].finish.as_ref().unwrap();
    assert_eq!(
        (f.name.as_str(), f.knobs["wear"], f.seed),
        ("cast_aluminium", 0.3, 7)
    );
    assert!((m.capacities["boiler"].volume - 150_000.0).abs() < 1e-6);
    // The sidecar carries everything.
    let j = m.to_json("mm");
    assert_eq!(j["schema"], "forma.model/1");
    assert!(j["relations"].as_array().unwrap().len() >= 6);
}

#[test]
fn attach_aligns_frames_with_spin_and_gap() {
    let s = run(r#"
base = box(4, 4, 1) | connector("side", at=(2, 0, 0.5), axis=(1, 0, 0), ref=(0, 0, 1))
peg = cyl(0.25, 2, 24) | attach(base.side, at="bottom", gap=0.1)
"#);
    // The peg's bottom faces the side connector: its axis now runs along +x from x = 2.1.
    let b = s.get_part("peg").unwrap().aabb();
    assert!(
        (b.min.x - 2.1).abs() < 1e-9 && (b.max.x - 4.1).abs() < 1e-9,
        "{b:?}"
    );
    assert!((b.min.z + b.max.z - 1.0).abs() < 1e-9);
    let r = &s.model.parts["peg"].frame_r;
    let ax = Vec3::Z.mul_mat3(r);
    assert!((ax - Vec3::X).len() < 1e-12, "local z now +x: {ax:?}");
}

#[test]
fn relation_errors_name_the_fix() {
    let e = err("a = box(1,1,1)\nb = box(1,1,1) | on(a.nowhere)\n");
    assert!(
        e.contains("line 2") && e.contains("no connector 'nowhere'") && e.contains("fix:"),
        "{e}"
    );
    let e = err("b = box(1,1,1) | on(ghost.top)\n");
    assert!(e.contains("no part 'ghost'") && e.contains("fix:"), "{e}");
    let e = err("param w = 5 in 1..3\n");
    assert!(e.contains("outside its range") && e.contains("fix:"), "{e}");
    let e = err("a = box(1,1,1) | finish(\"unobtainium\")\n");
    assert!(e.contains("cast_aluminium") && e.contains("fix:"), "{e}");
    let e = err("a = box(1,1,1) | finish(\"brass\", shine=2)\n");
    assert!(e.contains("no knob") && e.contains("fix:"), "{e}");
    let e = err("a = box(1,1,1) | cut(box(1,1,1) | finish(\"brass\"))\n");
    assert!(e.contains("whole part") && e.contains("fix:"), "{e}");
}

#[test]
fn old_programs_keep_working() {
    // `on(base)` with a bare part keeps its old meaning (rest on the base's top) and now also
    // records the relation.
    let s = run("a = box(2, 2, 1)\nb = box(1, 1, 1) | on(a, 0.5)\n");
    let b = s.get_part("b").unwrap().aabb();
    // Centred boxes: a spans z -0.5..0.5, b rests 0.5 above it, moved up by 1.5.
    assert!((b.min.z - 1.0).abs() < 1e-9, "{b:?}");
    assert_eq!(s.model.parts["b"].parent.as_deref(), Some("a"));
    assert!((s.model.parts["b"].frame_t[2] - 1.5).abs() < 1e-9);
}
