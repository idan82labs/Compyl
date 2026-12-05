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
