//! Placement by relation on synthetic assets: settled results, refusals with their
//! limiting numbers, and seeded determinism.

mod assets_common;

use assets_common::*;
use forma_world::assets::place::{self, Spec, PEN_TOL};
use forma_world::assets::scene::{Library, Room, Scene};

fn room(w: f64, d: f64) -> Scene {
    Scene {
        room: Some(Room {
            w,
            d,
            h: 2.5,
            doors: Vec::new(),
        }),
        ..Scene::default()
    }
}

fn spec(on: Option<&str>, against: Option<&str>) -> Spec {
    Spec {
        on: on.map(str::to_string),
        against: against.map(str::to_string),
        ..Spec::default()
    }
}

#[test]
fn against_wall_and_on_top_settle_without_penetration() {
    let f = ingested("place_basic");
    let mut lib = Library::open(&f.lib);
    let mut s = room(3.0, 3.0);
    let t = place::add(
        &mut s,
        &mut lib,
        "syn_table",
        "table",
        &spec(Some("floor"), Some("wall_n")),
        "",
    )
    .expect("table");
    let tp = t[0].pose;
    // Back of the 0.8 m deep table against wall_n (y = 1.5): centre at 1.5 - 0.4 - 1 mm.
    assert!(
        (tp.translation.y - (1.5 - 0.4 - 1e-3)).abs() <= 5e-3,
        "{tp:?}"
    );
    assert!(t[0].penetration <= PEN_TOL && t[0].supported);
    let b = place::add(
        &mut s,
        &mut lib,
        "syn_block",
        "book",
        &spec(Some("table"), None),
        "",
    )
    .expect("book");
    assert!(b[0].supported && b[0].penetration <= PEN_TOL);
    assert!(
        (b[0].pose.translation.z - 0.75).abs() <= 2e-3,
        "{:?}",
        b[0].pose
    );
    assert!(b[0].drift <= place::DRIFT_TOL);
}

#[test]
fn refusals_state_the_limiting_number() {
    let f = ingested("place_refuse");
    let mut lib = Library::open(&f.lib);
    let mut s = room(3.0, 3.0);
    place::add(
        &mut s,
        &mut lib,
        "syn_shelf",
        "shelf",
        &spec(Some("floor"), Some("wall_e")),
        "",
    )
    .expect("shelf");
    place::add(
        &mut s,
        &mut lib,
        "syn_table",
        "table",
        &spec(Some("floor"), Some("wall_n")),
        "",
    )
    .expect("table");
    // A table on a table: 1.2 m needed, the top is ~1.2 m minus a cell but 0.8 deep.
    let r = place::add(
        &mut s,
        &mut lib,
        "syn_table",
        "t2",
        &spec(Some("table"), None),
        "",
    )
    .expect_err("table on table");
    assert_eq!(r.code, "DOES_NOT_FIT");
    assert!(r.need > r.have, "{r}");
    // Taller than the shelf gap.
    let r = place::add(
        &mut s,
        &mut lib,
        "syn_table",
        "t3",
        &spec(Some("shelf.shelf_1"), None),
        "",
    )
    .expect_err("headroom");
    assert_eq!(r.code, "NO_HEADROOM");
    assert!(r.need > 0.74 && r.have < 0.4, "{r}");
    // Fill wall_n until the gap is too small; the refusal names the largest gap.
    let mut last = None;
    for k in 0..4 {
        match place::add(
            &mut s,
            &mut lib,
            "syn_table",
            &format!("w{k}"),
            &spec(Some("floor"), Some("wall_n")),
            "",
        ) {
            Ok(_) => {}
            Err(e) => {
                last = Some(e);
                break;
            }
        }
    }
    let e = last.expect("the wall fills up");
    assert_eq!(e.code, "DOES_NOT_FIT");
    assert!(e.have < e.need && (e.need - 1.2).abs() < 0.01, "{e}");
    // Inside something that holds nothing.
    let sp = Spec {
        inside: Some("table".into()),
        ..Spec::default()
    };
    let r = place::add(&mut s, &mut lib, "syn_block", "b", &sp, "").expect_err("not a container");
    assert_eq!(r.code, "NOT_A_CONTAINER");
    // Unknown names are listed.
    let r = place::add(
        &mut s,
        &mut lib,
        "syn_block",
        "b",
        &spec(Some("tabel"), None),
        "",
    )
    .expect_err("unknown");
    assert_eq!(r.code, "UNKNOWN_TARGET");
    assert!(r.message.contains("table"));
}

#[test]
fn scatter_is_deterministic_per_seed() {
    let f = ingested("place_scatter");
    let run = |seed: u64| {
        let mut lib = Library::open(&f.lib);
        let mut s = room(3.0, 3.0);
        place::add(
            &mut s,
            &mut lib,
            "syn_table",
            "table",
            &spec(Some("floor"), None),
            "",
        )
        .expect("table");
        let out = place::scatter(
            &mut s,
            &mut lib,
            &["syn_block".to_string(), "syn_cup".to_string()],
            6,
            "table",
            false,
            "obj",
            seed,
            "",
        )
        .expect("scatter");
        for p in &out {
            assert!(p.supported && p.penetration <= PEN_TOL, "{p:?}");
        }
        serde_json::to_string(&s.items).expect("json")
    };
    assert_eq!(run(4), run(4));
    assert_ne!(run(4), run(5));
}

#[test]
fn inside_a_container() {
    let f = ingested("place_inside");
    let mut lib = Library::open(&f.lib);
    let mut s = room(3.0, 3.0);
    place::add(
        &mut s,
        &mut lib,
        "syn_table",
        "table",
        &spec(Some("floor"), None),
        "",
    )
    .expect("table");
    place::add(
        &mut s,
        &mut lib,
        "syn_cup",
        "cup",
        &spec(Some("table"), None),
        "",
    )
    .expect("cup");
    let sp = Spec {
        inside: Some("cup".into()),
        ..Spec::default()
    };
    // The book does not fit in an 8 cm cup.
    let r = place::add(&mut s, &mut lib, "syn_block", "b", &sp, "").expect_err("too big");
    assert_eq!(r.code, "DOES_NOT_FIT");
}

/// Relations and support are re-verified on the final poses by `check_scene`: a scene
/// whose item was turned away from its target, or lifted off its support, fails there
/// (geometry, not the surface table, decides support).
#[test]
fn check_scene_reverifies_relations_and_support_on_geometry() {
    let f = ingested("place_reverify");
    let mut lib = Library::open(&f.lib);
    let mut s = room(4.0, 4.0);
    place::add(
        &mut s,
        &mut lib,
        "syn_table",
        "table",
        &Spec {
            on: Some("floor".into()),
            centred: true,
            ..Spec::default()
        },
        "",
    )
    .expect("table");
    place::add(
        &mut s,
        &mut lib,
        "syn_block",
        "seat",
        &Spec {
            on: Some("floor".into()),
            facing: Some("table".into()),
            near: Some(("table".into(), 1.0)),
            ..Spec::default()
        },
        "",
    )
    .expect("seat");
    place::add(
        &mut s,
        &mut lib,
        "syn_block",
        "r",
        &Spec {
            on: Some("floor".into()),
            against: Some("wall_s".into()),
            row: Some((3, 0.05)),
            ..Spec::default()
        },
        "",
    )
    .expect("row");
    let ok = place::check_scene(&s, &mut lib).expect("check");
    for c in &ok {
        assert!(
            c.relation_violations.is_empty() && c.supported,
            "{}: {:?}",
            c.name,
            c.relation_violations
        );
    }
    // Turn the seat by 90 degrees about its vertical axis.
    let mut bad = s.clone();
    let it = bad
        .items
        .iter_mut()
        .find(|i| i.name == "seat")
        .expect("seat");
    let p = it.pose();
    let q = forma_world::math::Quat::from_rotation_z(std::f64::consts::FRAC_PI_2) * p.rotation;
    it.pose = [
        p.translation.x,
        p.translation.y,
        p.translation.z,
        q.x,
        q.y,
        q.z,
        q.w,
    ];
    // Lift the middle row member by 3 cm.
    let it = bad.items.iter_mut().find(|i| i.name == "r_2").expect("r_2");
    it.pose[2] += 0.03;
    let c = place::check_scene(&bad, &mut lib).expect("check");
    let seat = c.iter().find(|c| c.name == "seat").expect("seat");
    assert!(
        seat.relation_violations
            .iter()
            .any(|v| v.starts_with("facing")),
        "{:?}",
        seat.relation_violations
    );
    let r2 = c.iter().find(|c| c.name == "r_2").expect("r_2");
    assert!(
        !r2.supported,
        "lifted item reads as supported: gap {}",
        r2.support_gap
    );
}
