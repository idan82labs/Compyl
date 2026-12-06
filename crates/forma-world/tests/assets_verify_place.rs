//! Independent verification (assets track): `facing` must turn the item towards its
//! target from where the item ends up. On the audited revision the yaw is computed from the
//! support's centroid (the room centre for `on floor`) before the position is chosen, so
//! chairs placed `facing table near table` around a centred table all get one yaw (the
//! builder's own kitchen dry run: 4 chairs, 53-128 deg off). See
//! `docs/world/evidence/assets/VERIFY.md`.

mod assets_common;

use assets_common::*;
use forma_world::assets::place::{self, Spec};
use forma_world::assets::scene::{Library, Room, Scene};
use forma_world::math::V3;

#[test]
fn facing_turns_each_item_towards_its_target() {
    let f = ingested("verify_facing");
    let mut lib = Library::open(&f.lib);
    let mut s = Scene {
        room: Some(Room {
            w: 4.0,
            d: 4.0,
            h: 2.5,
            doors: Vec::new(),
        }),
        ..Scene::default()
    };
    let table = place::add(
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
    let tc = table[0].pose.translation;
    let mut worst = 0.0f64;
    let mut report = Vec::new();
    for k in 0..4 {
        let name = format!("seat{k}");
        let placed = place::add(
            &mut s,
            &mut lib,
            "syn_block",
            &name,
            &Spec {
                on: Some("floor".into()),
                facing: Some("table".into()),
                near: Some(("table".into(), 1.0)),
                ..Spec::default()
            },
            "",
        )
        .expect("seat");
        let p = placed[0].pose;
        let front = p.rotation * V3::new(0.0, -1.0, 0.0);
        let to = V3::new(tc.x - p.translation.x, tc.y - p.translation.y, 0.0);
        let ang = libm::atan2(
            front.x * to.y - front.y * to.x,
            front.x * to.x + front.y * to.y,
        )
        .to_degrees()
        .abs();
        worst = worst.max(ang);
        report.push(format!(
            "{name} at ({:.2}, {:.2}) front ({:.2}, {:.2}) {ang:.0} deg off",
            p.translation.x, p.translation.y, front.x, front.y
        ));
    }
    assert!(
        worst <= 30.0,
        "items placed `facing table` do not face it:\n{}",
        report.join("\n")
    );
}

/// A `row` keeps its spacing or is refused. On the audited revision each member takes the
/// nearest free slot on its own, so a row interrupted by an earlier item is split (bench:
/// 8 of 28 rows with 0.73-0.88 m gaps for a stated 0.05-0.2 m spacing) and accepted.
#[test]
fn a_row_keeps_its_spacing_or_is_refused() {
    let f = ingested("verify_row");
    let mut lib = Library::open(&f.lib);
    let mut s = Scene {
        room: Some(Room {
            w: 3.0,
            d: 3.0,
            h: 2.5,
            doors: Vec::new(),
        }),
        ..Scene::default()
    };
    place::add(
        &mut s,
        &mut lib,
        "syn_block",
        "obstacle",
        &Spec {
            on: Some("floor".into()),
            against: Some("wall_n".into()),
            ..Spec::default()
        },
        "",
    )
    .expect("obstacle");
    let row = place::add(
        &mut s,
        &mut lib,
        "syn_block",
        "r",
        &Spec {
            on: Some("floor".into()),
            against: Some("wall_n".into()),
            row: Some((3, 0.05)),
            ..Spec::default()
        },
        "",
    );
    let Ok(row) = row else {
        return; // refused: acceptable
    };
    let xs: Vec<f64> = row.iter().map(|p| p.pose.translation.x).collect();
    // Blocks are 0.2 m long: centre-to-centre should be 0.25 m.
    for w in xs.windows(2) {
        let pitch = (w[1] - w[0]).abs();
        assert!(
            (pitch - 0.25).abs() <= 5e-3,
            "row placed with centres {xs:?} (pitch {pitch:.3} m, wanted 0.250 m)"
        );
    }
}

/// Round 2: `near <item> max=…` is checked centre to centre, so any pair whose half-sizes add
/// up to more than `max` is refused even when the room is empty (fresh rooms: a coffee table
/// "near sofa max=0.5m" with 27.5 m2 free, four classroom chairs "near desk_k max=0.4m" — all
/// `NO_FREE_SPOT`). An agent's "near" is a gap between the objects.
#[test]
fn near_with_a_max_gap_is_satisfiable_beside_a_big_item() {
    let f = ingested("verify_near");
    let mut lib = Library::open(&f.lib);
    let mut s = Scene {
        room: Some(Room {
            w: 4.0,
            d: 4.0,
            h: 2.5,
            doors: Vec::new(),
        }),
        ..Scene::default()
    };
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
    // A 0.20 x 0.12 m block within 0.4 m of a 1.2 x 0.8 m table: e.g. touching its long side.
    let r = place::add(
        &mut s,
        &mut lib,
        "syn_block",
        "box",
        &Spec {
            on: Some("floor".into()),
            near: Some(("table".into(), 0.4)),
            ..Spec::default()
        },
        "",
    );
    assert!(
        r.is_ok(),
        "refused although the floor around the table is empty: {:?}",
        r.err()
    );
}
