//! Ingest from a hand-written `forma.scene/1` pull directory (no Blender needed).

mod surface_common;

use forma_world::bridge::load::load_scene;
use forma_world::ingest::{self, BodyOverride, IngestOptions, Overrides, Source};
use forma_world::math::V3;
use forma_world::types::{BodyKind, Provenance, Severity};
use surface_common::*;

fn ingest_table(name: &str, ov: &Overrides, edit: impl FnOnce(&mut Vec<Obj>)) -> ingest::Ingested {
    let (mut objs, rigs) = table_scene();
    edit(&mut objs);
    let dir = write_pull(&tmp(name), &objs, &rigs, G, 24.0);
    let scene = load_scene(&dir).expect("load");
    ingest::build(&scene, ov, &IngestOptions::default()).expect("ingest")
}

fn codes_for<'a>(ing: &'a ingest::Ingested, subject: &str) -> Vec<&'a str> {
    ing.report
        .findings
        .iter()
        .filter(|f| f.subject == subject)
        .map(|f| f.code.as_str())
        .collect()
}

#[test]
fn bodies_roles_and_characters() {
    let ing = ingest_table("ingest_roles", &Overrides::default(), |_| {});
    let w = &ing.world;
    assert_eq!(w.bodies.len(), 6, "floor table mug book crate Cube.001");
    assert_eq!(ing.bodies.len(), w.bodies.len());
    let kind = |n: &str| w.body(n).map(|b| b.kind).expect(n);
    assert_eq!(kind("floor"), BodyKind::Static);
    assert_eq!(kind("table"), BodyKind::Static);
    for n in ["mug", "book", "crate", "Cube.001"] {
        assert_eq!(kind(n), BodyKind::Dynamic, "{n}");
    }
    assert_eq!(w.rules.gravity, V3::from_array(G));
    assert_eq!(w.fps, 24.0);
    assert_eq!(ing.info.gravity_src, Source::Declared);

    // The rig becomes a character; the skinned body is not a rigid body.
    assert_eq!(w.characters.len(), 1);
    let c = &ing.chars[0];
    assert_eq!(c.name, "Armature");
    assert_eq!(c.built, Some(0));
    assert_eq!(c.roles_mapped, c.roles_required);
    assert!((1.5..2.0).contains(&c.height), "height {}", c.height);
    assert!(matches!(c.mass_how, Provenance::Estimated { .. }));
}

#[test]
fn provenance_and_findings() {
    let ing = ingest_table("ingest_findings", &Overrides::default(), |_| {});
    let info = |n: &str| ing.bodies[ing.body_index(n).expect(n)].clone();

    // Unnamed object: role guessed and reported, with the opposite role as the fix.
    let cube = info("Cube.001");
    assert!(cube.generic_name);
    assert_eq!(cube.role, Source::Inferred);
    assert!(codes_for(&ing, "Cube.001").contains(&"ROLE_GUESSED"));
    let rg = ing
        .report
        .findings
        .iter()
        .find(|f| f.code == "ROLE_GUESSED")
        .expect("ROLE_GUESSED");
    assert_eq!(rg.severity, Severity::Warn);
    assert_eq!(rg.fix.as_deref(), Some("world set Cube.001.role=static"));

    // Open mesh: mass estimated from the hull, with a literal numeric fix.
    let crate_ = info("crate");
    assert!(crate_.mesh_issue.is_some());
    let me = ing
        .report
        .findings
        .iter()
        .find(|f| f.code == "MASS_EST" && f.subject == "crate")
        .expect("MASS_EST crate");
    let fix = me.fix.as_deref().expect("fix");
    assert!(fix.starts_with("world set crate.mass="), "{fix}");
    let m: f64 = fix["world set crate.mass=".len()..]
        .parse()
        .expect("number");
    let body_m = ing.world.body("crate").expect("crate").mass.mass;
    assert!(
        (m - body_m).abs() / body_m < 0.05,
        "fix {m} vs body {body_m}"
    );

    // Closed props: watertight, so no MASS_EST; the material came from the slot.
    assert!(info("mug").mesh_issue.is_none());
    assert!(!codes_for(&ing, "mug").contains(&"MASS_EST"));
    assert_eq!(ing.world.body("mug").expect("mug").material.name, "ceramic");
    assert!(codes_for(&ing, "Cube.001").contains(&"MATERIAL_ASSUMED"));

    // Static bodies are never reported for mass.
    assert!(
        codes_for(&ing, "table").is_empty(),
        "{:?}",
        codes_for(&ing, "table")
    );
    assert!(
        codes_for(&ing, "floor").is_empty(),
        "{:?}",
        codes_for(&ing, "floor")
    );
}

#[test]
fn precedence_override_declared_inferred() {
    // The book declares a 0.9 kg rigid body; the mug is inferred; the crate is overridden.
    let mut ov = Overrides::default();
    ov.bodies.insert(
        "crate".into(),
        BodyOverride {
            mass: Some(12.0),
            ..Default::default()
        },
    );
    ov.bodies.insert(
        "book".into(),
        BodyOverride {
            friction: Some(0.8),
            ..Default::default()
        },
    );
    ov.gravity = Some(V3::new(0.0, 0.0, -1.62));
    let ing = ingest_table("ingest_precedence", &ov, |objs| {
        let book = objs.iter_mut().find(|o| o.name == "book").expect("book");
        book.rigid = Some(("ACTIVE", 0.9, 0.3));
    });
    let i = |n: &str| ing.body_index(n).expect(n);
    let book = &ing.world.bodies[i("book")];
    assert_eq!(ing.bodies[i("book")].mass, Source::Declared);
    assert!((book.mass.mass - 0.9).abs() < 1e-9);
    assert_eq!(ing.bodies[i("book")].friction, Source::Override);
    assert!((book.material.friction - 0.8).abs() < 1e-9);

    let crate_ = &ing.world.bodies[i("crate")];
    assert_eq!(ing.bodies[i("crate")].mass, Source::Override);
    assert!((crate_.mass.mass - 12.0).abs() < 1e-9);
    assert!(
        !codes_for(&ing, "crate").contains(&"MASS_EST"),
        "an overridden mass is not an estimate"
    );

    assert_eq!(ing.bodies[i("mug")].mass, Source::Inferred);
    assert_eq!(ing.info.gravity_src, Source::Override);
    assert_eq!(ing.world.rules.gravity, V3::new(0.0, 0.0, -1.62));
}

#[test]
fn role_override_beats_rigid_body() {
    let mut ov = Overrides::default();
    ov.bodies.insert(
        "book".into(),
        BodyOverride {
            kind: Some(BodyKind::Static),
            ..Default::default()
        },
    );
    let ing = ingest_table("ingest_role_override", &ov, |objs| {
        let book = objs.iter_mut().find(|o| o.name == "book").expect("book");
        book.rigid = Some(("ACTIVE", 0.9, 0.3));
    });
    let i = ing.body_index("book").expect("book");
    assert_eq!(ing.world.bodies[i].kind, BodyKind::Static);
    assert_eq!(ing.bodies[i].role, Source::Override);
}
