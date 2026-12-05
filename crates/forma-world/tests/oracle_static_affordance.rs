//! Affordances on a hand-built table, chair and 5-step staircase; sight and fit tests.

use forma_world::math::{Pose, Quat, V3};
use forma_world::oracle::affordance::{affordances, AffordanceParams, SurfaceKind};
use forma_world::oracle::sight::{fits, line_of_sight, Opening};
use forma_world::types::{Body, BodyKind, Provenance, TriMeshData, World, WorldRules};
use forma_world::world::{
    box_mesh, box_mesh_between, finalize_body, merge_meshes, BodySpec, BuildParams,
};

fn body(name: &str, mesh: TriMeshData, pose: Pose, kind: BodyKind) -> Body {
    let mut s = BodySpec::new(name, mesh, pose);
    s.kind = Some(kind);
    finalize_body(s, &WorldRules::default(), &BuildParams::default())
}

fn bx(lo: (f64, f64, f64), hi: (f64, f64, f64)) -> TriMeshData {
    box_mesh_between(V3::new(lo.0, lo.1, lo.2), V3::new(hi.0, hi.1, hi.2))
}

/// Table: 1.2 × 0.8 top, 3 cm thick, surface at 0.75, four 5 cm legs; centred at (x0, 0).
fn table(x0: f64) -> TriMeshData {
    let leg = |x: f64, y: f64| bx((x0 + x, y, 0.0), (x0 + x + 0.05, y + 0.05, 0.72));
    merge_meshes(&[
        bx((x0 - 0.6, -0.4, 0.72), (x0 + 0.6, 0.4, 0.75)),
        leg(-0.6, -0.4),
        leg(0.55, -0.4),
        leg(-0.6, 0.35),
        leg(0.55, 0.35),
    ])
}

/// Chair: 0.45 × 0.45 seat with its surface at 0.45, backrest 4 cm deep along +Y edge.
fn chair(x0: f64, y0: f64) -> TriMeshData {
    let leg = |x: f64, y: f64| bx((x0 + x, y0 + y, 0.0), (x0 + x + 0.04, y0 + y + 0.04, 0.42));
    merge_meshes(&[
        bx((x0, y0, 0.42), (x0 + 0.45, y0 + 0.45, 0.45)),
        leg(0.0, 0.0),
        leg(0.41, 0.0),
        leg(0.0, 0.41),
        leg(0.41, 0.41),
        bx((x0, y0 + 0.41, 0.45), (x0 + 0.45, y0 + 0.45, 0.95)),
    ])
}

/// Solid staircase of `n` blocks: riser `r`, tread `t`, 1 m wide, rising along +X from x0.
fn stairs(x0: f64, n: usize, r: f64, t: f64) -> TriMeshData {
    let blocks: Vec<TriMeshData> = (0..n)
        .map(|k| {
            let k = k as f64;
            bx(
                (x0 + k * t, 2.0, 0.0),
                (x0 + (k + 1.0) * t, 3.0, (k + 1.0) * r),
            )
        })
        .collect();
    merge_meshes(&blocks)
}

fn scene() -> World {
    World {
        bodies: vec![
            body(
                "floor",
                bx((-3.0, -3.0, -0.1), (5.0, 5.0, 0.0)),
                Pose::IDENTITY,
                BodyKind::Static,
            ),
            body("table", table(0.0), Pose::IDENTITY, BodyKind::Static),
            body("chair", chair(-0.2, -1.2), Pose::IDENTITY, BodyKind::Static),
            body(
                "stairs",
                stairs(2.0, 5, 0.18, 0.28),
                Pose::IDENTITY,
                BodyKind::Static,
            ),
            body(
                "mug",
                box_mesh(V3::new(0.05, 0.05, 0.05)),
                Pose::from_translation(V3::new(0.3, 0.0, 0.80)),
                BodyKind::Dynamic,
            ),
        ],
        fps: 24.0,
        ..Default::default()
    }
}

#[test]
fn table_chair_and_staircase_affordances() {
    let w = scene();
    let a = affordances(&w, &AffordanceParams::default());

    let floors: Vec<_> = a.floors().collect();
    assert_eq!(floors.len(), 1, "{:#?}", a.surfaces);
    assert_eq!(floors[0].body, "floor");

    let tops: Vec<_> = a.tabletops().collect();
    assert_eq!(tops.len(), 1, "{:#?}", a.surfaces);
    let top = tops[0];
    assert_eq!(top.body, "table");
    assert!((top.height - 0.75).abs() < 1e-12);
    assert!((top.height_above_ground - 0.75).abs() < 1e-9);
    assert!((top.area - 0.96).abs() < 1e-9);
    assert!((top.size.0 - 1.2).abs() < 1e-9 && (top.size.1 - 0.8).abs() < 1e-9);
    // The 10 × 10 cm mug blocks 0.01 m² of the top (sampled).
    assert!(
        (top.free_area - 0.95).abs() < 0.004,
        "free {}",
        top.free_area
    );
    assert_eq!(
        top.free_how,
        Provenance::Estimated {
            reason: "GRID_SAMPLED".into()
        }
    );

    let seats: Vec<_> = a.seats().collect();
    assert_eq!(seats.len(), 1, "{:#?}", a.surfaces);
    let seat = seats[0];
    assert_eq!(seat.body, "chair");
    assert!((seat.height_above_ground - 0.45).abs() < 1e-9);
    assert!((seat.area - 0.2025).abs() < 1e-9);
    // Backrest footprint 0.45 × 0.04 = 0.018 m² is not free.
    assert!(
        (seat.free_area - 0.1845).abs() < 0.004,
        "free {}",
        seat.free_area
    );

    assert_eq!(a.stairs.len(), 1, "{:#?}", a.stairs);
    let st = &a.stairs[0];
    assert_eq!(st.steps.len(), 5);
    assert!((st.riser - 0.18).abs() < 1e-9, "riser {}", st.riser);
    assert!((st.tread - 0.28).abs() < 1e-9, "tread {}", st.tread);
    assert!((st.direction - V3::X).length() < 1e-9);
    for (k, &i) in st.steps.iter().enumerate() {
        let s = &a.surfaces[i];
        assert_eq!(s.kind, SurfaceKind::Step);
        assert_eq!(s.body, "stairs");
        assert!((s.height - 0.18 * (k + 1) as f64).abs() < 1e-9);
    }
}

#[test]
fn seat_range_follows_the_character() {
    let w = scene();
    // A tall character: seats 0.50–0.70 m. The 0.45 m chair no longer qualifies.
    let p = AffordanceParams {
        seat_range: (0.50, 0.70),
        ..Default::default()
    };
    let a = affordances(&w, &p);
    assert!(a.seats().all(|s| s.body != "chair"), "{:#?}", a.surfaces);
}

#[test]
fn affordances_follow_gravity() {
    // Same table rotated so its top faces +X, with gravity along -X: still a tabletop.
    let q = Quat::from_rotation_y(std::f64::consts::FRAC_PI_2);
    let mut w = World {
        bodies: vec![
            body(
                "floor",
                bx((-0.1, -3.0, -3.0), (0.0, 3.0, 3.0)),
                Pose::IDENTITY,
                BodyKind::Static,
            ),
            body(
                "table",
                table(0.0),
                Pose::from_rotation(q),
                BodyKind::Static,
            ),
        ],
        ..Default::default()
    };
    w.rules.gravity = V3::new(-9.80665, 0.0, 0.0);
    let a = affordances(&w, &AffordanceParams::default());
    let tops: Vec<_> = a.tabletops().collect();
    assert_eq!(tops.len(), 1, "{:#?}", a.surfaces);
    assert!((tops[0].height_above_ground - 0.75).abs() < 1e-9);
}

#[test]
fn line_of_sight_and_ignore() {
    let wall = body(
        "wall",
        bx((0.9, -2.0, 0.0), (1.1, 2.0, 2.5)),
        Pose::IDENTITY,
        BodyKind::Static,
    );
    let w = World {
        bodies: vec![wall],
        ..Default::default()
    };
    let s = line_of_sight(&w, V3::new(0.0, 0.0, 1.6), V3::new(3.0, 0.0, 1.6), &[]);
    assert!(!s.clear);
    assert_eq!(s.blocker.as_deref(), Some("wall"));
    assert!((s.distance - 0.9).abs() < 1e-9);
    assert_eq!(s.how, Provenance::Exact);
    let s = line_of_sight(
        &w,
        V3::new(0.0, 0.0, 1.6),
        V3::new(3.0, 0.0, 1.6),
        &["wall"],
    );
    assert!(s.clear && (s.distance - 3.0).abs() < 1e-12);
    // Over the wall.
    let s = line_of_sight(&w, V3::new(0.0, 0.0, 2.6), V3::new(3.0, 0.0, 2.6), &[]);
    assert!(s.clear);
}

#[test]
fn fit_through_openings() {
    let q = Quat::from_rotation_z(0.5);
    let crate_ = body(
        "crate",
        box_mesh(V3::new(0.25, 0.2, 0.15)),
        Pose::from_parts(V3::new(0.0, 0.0, 0.15), q),
        BodyKind::Dynamic,
    );
    let w = World {
        bodies: vec![crate_],
        ..Default::default()
    };
    let door = |width: f64| Opening::Aperture {
        center: V3::new(2.0, 0.0, 1.0),
        normal: V3::X,
        width_axis: V3::Y,
        width,
        height: 2.0,
    };
    let f = fits(&w, "crate", &door(0.45)).expect("fit");
    assert!(f.fits);
    assert!((f.body_dims[0] - 0.5).abs() < 1e-9 && (f.body_dims[1] - 0.4).abs() < 1e-9);
    assert!((f.clearance - 0.15).abs() < 1e-9, "{}", f.clearance);
    assert_eq!(f.how, Provenance::Exact);

    let f = fits(&w, "crate", &door(0.25)).expect("fit");
    assert!(!f.fits);
    assert!((f.clearance - -0.05).abs() < 1e-9);
    assert_eq!(
        f.how,
        Provenance::Estimated {
            reason: "OBB_CONSERVATIVE".into()
        }
    );

    let shelf = Opening::Box {
        min: V3::ZERO,
        max: V3::new(0.6, 0.35, 0.45),
    };
    let f = fits(&w, "crate", &shelf).expect("fit");
    assert!(
        f.fits && (f.clearance - 0.05).abs() < 1e-9,
        "{}",
        f.clearance
    );
}
