//! Regression: a marginal static answer is never a clean pass (referee finding F4). Tall
//! bodies a degree or two from tipping and blocks holding on a slope with almost no friction
//! to spare used to get an empty report (indistinguishable from "comfortably stable").
//! Correct answers must not flip: comfortable scenes stay silent, failures stay failures.

use forma_world::math::{Pose, Quat, V3};
use forma_world::oracle::stable_static;
use forma_world::types::{Body, BodyKind, Finding, Report, Severity, World, WorldRules};
use forma_world::world::{box_mesh, box_mesh_between, finalize_body, BodySpec, BuildParams};

fn mk(name: &str, lo: V3, hi: V3, kind: BodyKind) -> Body {
    let mut s = BodySpec::new(name, box_mesh_between(lo, hi), Pose::IDENTITY);
    s.kind = Some(kind);
    s.material = Some("oak".into());
    finalize_body(s, &WorldRules::default(), &BuildParams::default())
}

fn world(bodies: Vec<Body>) -> World {
    World {
        bodies,
        fps: 24.0,
        ..Default::default()
    }
}

fn floor() -> Body {
    mk(
        "floor",
        V3::new(-3.0, -3.0, -0.1),
        V3::new(3.0, 3.0, 0.0),
        BodyKind::Static,
    )
}

fn find<'a>(r: &'a Report, code: &str, subject: &str) -> Option<&'a Finding> {
    r.findings
        .iter()
        .find(|f| f.code == code && f.subject == subject)
}

/// Upright `w × w × h` pole on the floor, centred.
fn pole(w: f64, h: f64) -> World {
    world(vec![
        floor(),
        mk(
            "pole",
            V3::new(-w / 2.0, -w / 2.0, 0.0),
            V3::new(w / 2.0, w / 2.0, h),
            BodyKind::Dynamic,
        ),
    ])
}

/// 0.2 m cube on a ramp tilted `deg`, both with friction `mu` (pair μ = `mu`).
fn ramp_world(deg: f64, mu: f64) -> World {
    let q = Quat::from_rotation_y(deg.to_radians());
    let ramp_pose = Pose::from_parts(V3::new(0.0, 0.0, 0.5), q);
    let mut ramp = BodySpec::new("ramp", box_mesh(V3::new(1.0, 0.5, 0.05)), ramp_pose);
    ramp.kind = Some(BodyKind::Static);
    ramp.friction = Some(mu);
    let cube_pose = ramp_pose * Pose::from_translation(V3::new(0.2, 0.0, 0.15));
    let mut cube = BodySpec::new("cube", box_mesh(V3::splat(0.1)), cube_pose);
    cube.kind = Some(BodyKind::Dynamic);
    cube.friction = Some(mu);
    let rules = WorldRules::default();
    let bp = BuildParams::default();
    world(vec![
        floor(),
        finalize_body(ramp, &rules, &bp),
        finalize_body(cube, &rules, &bp),
    ])
}

#[test]
fn tall_pole_within_two_degrees_of_tipping_is_fragile() {
    // 10 cm base, 3 m tall: margin 5 cm (> 5 mm) but it tips at atan(0.05 / 1.5) = 1.9°.
    let r = stable_static(&pole(0.1, 3.0));
    let f = find(&r, "FRAGILE", "pole").unwrap_or_else(|| panic!("{:#?}", r.findings));
    assert_eq!(f.severity, Severity::Warn);
    assert_eq!(f.unit, "deg");
    assert!(
        (f.value - (0.05f64 / 1.5).atan().to_degrees()).abs() < 1e-6,
        "{f:?}"
    );
    assert!((f.limit - 2.0).abs() < 1e-12);
    assert!(f.fix.is_some());
    assert!(r.findings.iter().all(|f| f.severity != Severity::Fail));

    // A stocky 1 m pole (tips at 5.7°) stays silent.
    let r = stable_static(&pole(0.1, 1.0));
    assert!(r.findings.is_empty(), "{:#?}", r.findings);
}

#[test]
fn block_holding_on_a_slope_with_little_friction_to_spare_is_fragile_friction() {
    // tan 28° = 0.532 against μ 0.55: 97 % of the friction is used.
    let r = stable_static(&ramp_world(28.0, 0.55));
    let f = find(&r, "FRAGILE_FRICTION", "cube").unwrap_or_else(|| panic!("{:#?}", r.findings));
    assert_eq!(f.severity, Severity::Warn);
    assert!(
        (f.value - 28f64.to_radians().tan() / 0.55).abs() < 1e-6,
        "{f:?}"
    );
    assert!((f.limit - 0.9).abs() < 1e-12);
    let fix = f.fix.as_deref().expect("fix");
    assert!(fix.contains("friction") && fix.contains("slope"), "{fix}");
    assert!(find(&r, "SLIDES", "cube").is_none());

    // Over the limit: still a plain failure, no fragile warning on top.
    let r = stable_static(&ramp_world(28.0, 0.5));
    assert!(find(&r, "SLIDES", "cube").is_some());
    assert!(find(&r, "FRAGILE_FRICTION", "cube").is_none());

    // Comfortable reserve: silent.
    let r = stable_static(&ramp_world(20.0, 0.6));
    assert!(r.findings.is_empty(), "{:#?}", r.findings);
}

#[test]
fn neutral_and_thin_margin_warnings_carry_a_fix() {
    let q = Quat::from_rotation_y(std::f64::consts::FRAC_PI_4);
    let h = 0.1 * std::f64::consts::SQRT_2;
    let mut s = BodySpec::new(
        "edge",
        box_mesh(V3::splat(0.1)),
        Pose::from_parts(V3::new(0.0, 0.0, h), q),
    );
    s.kind = Some(BodyKind::Dynamic);
    let r = stable_static(&world(vec![
        floor(),
        finalize_body(s, &WorldRules::default(), &BuildParams::default()),
    ]));
    let f = find(&r, "NEUTRAL", "edge").unwrap_or_else(|| panic!("{:#?}", r.findings));
    assert_eq!(f.severity, Severity::Warn);
    assert!(f.fix.is_some(), "NEUTRAL without a fix hint: {f:?}");

    // A 0.2 m box whose COM is 2 mm inside the table edge.
    let table = mk(
        "table",
        V3::new(-0.5, -0.4, 0.0),
        V3::new(0.5, 0.4, 0.75),
        BodyKind::Static,
    );
    let x0 = 0.5 - 0.002;
    let r = stable_static(&world(vec![
        floor(),
        table,
        mk(
            "box",
            V3::new(x0 - 0.1, -0.1, 0.75),
            V3::new(x0 + 0.1, 0.1, 0.95),
            BodyKind::Dynamic,
        ),
    ]));
    let f = find(&r, "FRAGILE", "box").unwrap_or_else(|| panic!("{:#?}", r.findings));
    assert_eq!(f.unit, "cm");
    assert!(
        (f.value - 0.2).abs() < 1e-6 && (f.limit - 0.5).abs() < 1e-12,
        "{f:?}"
    );
    assert!(f.fix.is_some());
}
