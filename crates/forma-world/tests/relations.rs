//! Relations: `place` then `check` round-trips; impossible requests are refused with a
//! numeric reason; results depend only on the seed.

use forma_world::math::{Pose, V3};
use forma_world::oracle::stable_static;
use forma_world::relations::{check, place, Axis, Relation};
use forma_world::types::{Body, BodyKind, Severity, TriMeshData, World, WorldRules};
use forma_world::world::{
    box_mesh, box_mesh_between, finalize_body, merge_meshes, BodySpec, BuildParams,
};
use forma_world::WorldError;

fn body(name: &str, mesh: TriMeshData, at: V3, kind: BodyKind) -> Body {
    let mut s = BodySpec::new(name, mesh, Pose::from_translation(at));
    s.kind = Some(kind);
    s.material = Some("wood".into());
    finalize_body(s, &WorldRules::default(), &BuildParams::default())
}

fn bx(lo: (f64, f64, f64), hi: (f64, f64, f64)) -> TriMeshData {
    box_mesh_between(V3::new(lo.0, lo.1, lo.2), V3::new(hi.0, hi.1, hi.2))
}

/// Open-top crate centred at (cx, cy): inner 0.4 × 0.4 × 0.3, 2 cm walls.
fn crate_mesh(cx: f64, cy: f64) -> TriMeshData {
    let (h, t, i) = (0.32, 0.02, 0.2);
    merge_meshes(&[
        bx((cx - i - t, cy - i - t, 0.0), (cx + i + t, cy + i + t, t)),
        bx((cx - i - t, cy - i - t, t), (cx - i, cy + i + t, h)),
        bx((cx + i, cy - i - t, t), (cx + i + t, cy + i + t, h)),
        bx((cx - i, cy - i - t, t), (cx + i, cy - i, h)),
        bx((cx - i, cy + i, t), (cx + i, cy + i + t, h)),
    ])
}

fn scene() -> World {
    World {
        bodies: vec![
            body(
                "floor",
                bx((-3.0, -3.0, -0.1), (3.0, 3.0, 0.0)),
                V3::ZERO,
                BodyKind::Static,
            ),
            body(
                "table",
                bx((-0.6, -0.4, 0.0), (0.6, 0.4, 0.75)),
                V3::ZERO,
                BodyKind::Static,
            ),
            body(
                "chair",
                bx((-0.225, -1.225, 0.0), (0.225, -0.775, 0.45)),
                V3::ZERO,
                BodyKind::Static,
            ),
            body(
                "wall",
                bx((2.5, -3.0, 0.0), (2.7, 3.0, 2.5)),
                V3::ZERO,
                BodyKind::Static,
            ),
            body("crate", crate_mesh(-1.5, 1.5), V3::ZERO, BodyKind::Static),
            body(
                "laptop",
                box_mesh(V3::new(0.17, 0.12, 0.01)),
                V3::new(0.3, 0.1, 0.7601),
                BodyKind::Dynamic,
            ),
            body(
                "mug",
                box_mesh(V3::new(0.04, 0.04, 0.05)),
                V3::new(-2.0, -2.0, 0.0501),
                BodyKind::Dynamic,
            ),
            body(
                "shelf",
                box_mesh(V3::new(0.4, 0.15, 0.9)),
                V3::new(-2.0, 2.5, 0.9001),
                BodyKind::Dynamic,
            ),
            body(
                "toy",
                box_mesh(V3::splat(0.08)),
                V3::new(2.0, -2.0, 0.0801),
                BodyKind::Dynamic,
            ),
            body(
                "big",
                box_mesh(V3::splat(0.3)),
                V3::new(1.5, 2.0, 0.3001),
                BodyKind::Dynamic,
            ),
        ],
        fps: 24.0,
        ..Default::default()
    }
}

fn apply(w: &mut World, name: &str, pose: Pose) {
    let b = w.bodies.iter_mut().find(|b| b.name == name).expect("body");
    b.rest = pose;
}

fn assert_all_pass(w: &World, name: &str, rels: &[Relation]) {
    let r = check(w, name, rels).expect("check");
    assert_eq!(r.findings.len(), rels.len());
    assert_eq!(r.fails(), 0, "{:#?}", r.findings);
    assert!(r.findings.iter().all(|f| f.severity == Severity::Pass));
}

#[test]
fn place_then_check_round_trips() {
    let mut w = scene();
    // The scene starts clean.
    let r0 = stable_static(&w);
    assert_eq!(r0.fails(), 0, "{:#?}", r0.findings);

    let rels = vec![
        Relation::On("table".into()),
        Relation::Near {
            target: "laptop".into(),
            min: 0.05,
            max: 0.20,
        },
        Relation::Facing {
            target: "chair".into(),
            offset: 0.0,
        },
    ];
    let p = place(&w, "mug", &rels, 7).expect("placed");
    assert!(
        p.report
            .findings
            .iter()
            .all(|f| f.severity == Severity::Pass),
        "{:#?}",
        p.report.findings
    );
    apply(&mut w, "mug", p.pose);
    assert_all_pass(&w, "mug", &rels);
    // The placed mug is at rest: no static failures anywhere.
    let r = stable_static(&w);
    assert_eq!(r.fails(), 0, "{:#?}", r.findings);

    // Against the wall, standing on the floor, back to the wall.
    let rels = vec![Relation::Against {
        target: "wall".into(),
        margin: 0.0,
    }];
    let p = place(&w, "shelf", &rels, 1).expect("shelf");
    apply(&mut w, "shelf", p.pose);
    assert_all_pass(&w, "shelf", &rels);
    assert_eq!(stable_static(&w).fails(), 0);

    // Aligned with the table's X axis, near it, facing it.
    let rels = vec![
        Relation::Aligned {
            target: "table".into(),
            axis: Axis::X,
        },
        Relation::Near {
            target: "table".into(),
            min: 0.2,
            max: 0.5,
        },
        Relation::Facing {
            target: "table".into(),
            offset: 0.0,
        },
    ];
    let p = place(&w, "toy", &rels, 3).expect("toy");
    apply(&mut w, "toy", p.pose);
    assert_all_pass(&w, "toy", &rels);

    // Beside the chair, then inside the crate.
    let rels = vec![Relation::Beside {
        target: "chair".into(),
        max_gap: 0.15,
    }];
    let p = place(&w, "big", &rels, 5).expect("big");
    apply(&mut w, "big", p.pose);
    assert_all_pass(&w, "big", &rels);

    let rels = vec![Relation::In("crate".into())];
    let p = place(&w, "laptop", &[Relation::On("floor".into())], 2).expect("laptop off table");
    apply(&mut w, "laptop", p.pose);
    let p = place(&w, "mug", &rels, 9).expect("mug in crate");
    apply(&mut w, "mug", p.pose);
    assert_all_pass(&w, "mug", &rels);
    assert_eq!(
        stable_static(&w).fails(),
        0,
        "{:#?}",
        stable_static(&w).findings
    );
}

#[test]
fn impossible_requests_are_refused_with_numbers() {
    let w = scene();
    // A 0.6 m cube cannot go in a crate with a 0.4 m opening.
    let e = place(&w, "big", &[Relation::In("crate".into())], 0).expect_err("must refuse");
    let WorldError::Invalid(msg) = e else {
        panic!("wrong error kind: {e:?}");
    };
    assert!(
        msg.contains("no pose met the hard rules in 300 samples"),
        "{msg}"
    );
    assert!(msg.contains("in(crate)"), "{msg}");
    assert!(
        msg.chars().any(|c| c.is_ascii_digit()) && msg.contains("cm"),
        "{msg}"
    );

    // An unmet soft relation is not a refusal: it is listed.
    let p = place(
        &w,
        "mug",
        &[
            Relation::On("table".into()),
            Relation::Near {
                target: "wall".into(),
                min: 0.0,
                max: 0.1,
            },
        ],
        0,
    )
    .expect("placed");
    let warn: Vec<_> = p
        .report
        .findings
        .iter()
        .filter(|f| f.severity == Severity::Warn)
        .collect();
    assert_eq!(warn.len(), 1, "{:#?}", p.report.findings);
    assert_eq!(warn[0].code, "REL_NEAR");
    assert!(
        warn[0].value > 1.5,
        "distance to the wall {}",
        warn[0].value
    );

    // Self-relations and unknown targets are errors.
    assert!(place(&w, "mug", &[Relation::On("mug".into())], 0).is_err());
    assert!(place(&w, "mug", &[Relation::On("nowhere".into())], 0).is_err());
}

#[test]
fn same_seed_same_pose() {
    let w = scene();
    let rels = vec![
        Relation::On("table".into()),
        Relation::Beside {
            target: "laptop".into(),
            max_gap: 0.3,
        },
    ];
    let a = place(&w, "mug", &rels, 42).expect("a");
    let b = place(&w, "mug", &rels, 42).expect("b");
    let bits = |p: &Pose| {
        [
            p.translation.x,
            p.translation.y,
            p.translation.z,
            p.rotation.x,
            p.rotation.y,
            p.rotation.z,
            p.rotation.w,
        ]
        .map(f64::to_bits)
    };
    assert_eq!(bits(&a.pose), bits(&b.pose));
    assert_eq!(a.samples_tried, b.samples_tried);
}

#[test]
fn check_reports_unmet_relations_with_values() {
    let w = scene();
    // The mug starts on the floor in a corner.
    let r = check(
        &w,
        "mug",
        &[
            Relation::On("table".into()),
            Relation::On("floor".into()),
            Relation::Near {
                target: "chair".into(),
                min: 0.0,
                max: 0.5,
            },
        ],
    )
    .expect("check");
    assert_eq!(r.findings[0].severity, Severity::Fail);
    assert_eq!(r.findings[1].severity, Severity::Pass);
    assert!(
        (r.findings[1].value - 4.0).abs() < 1e-6,
        "margin cm {}",
        r.findings[1].value
    );
    assert_eq!(r.findings[2].severity, Severity::Fail);
    assert!(r.findings[2].fix.is_some());
}
