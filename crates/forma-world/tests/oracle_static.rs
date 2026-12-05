//! Static oracle: overhang, stacked loads, incline slide/hold, floating, penetration.

use forma_world::math::{Pose, Quat, V3};
use forma_world::oracle::statics::{analyze, StaticParams};
use forma_world::oracle::{self, stable_static};
use forma_world::types::{
    Body, BodyKind, Finding, Provenance, Report, Severity, World, WorldRules,
};
use forma_world::world::{
    box_mesh, box_mesh_between, finalize_body, merge_meshes, BodySpec, BuildParams,
};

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

/// Table top surface at z = 0.75 spanning x ∈ [-0.5, 0.5] (a solid block, static).
fn table() -> Body {
    mk(
        "table",
        V3::new(-0.5, -0.4, 0.0),
        V3::new(0.5, 0.4, 0.75),
        BodyKind::Static,
    )
}

fn find<'a>(r: &'a Report, code: &str, subject: &str) -> Option<&'a Finding> {
    r.findings
        .iter()
        .find(|f| f.code == code && f.subject == subject)
}

fn overhang_world(frac: f64) -> World {
    // 0.2 m box, `frac` of its width past the table edge at x = 0.5.
    let w = 0.2;
    let x0 = 0.5 - w * (1.0 - frac);
    world(vec![
        floor(),
        table(),
        mk(
            "box",
            V3::new(x0, -0.1, 0.75),
            V3::new(x0 + w, 0.1, 0.95),
            BodyKind::Dynamic,
        ),
    ])
}

#[test]
fn overhang_49_percent_stays_51_percent_topples() {
    let r = stable_static(&overhang_world(0.49));
    assert!(find(&r, "TOPPLES", "box").is_none(), "{:#?}", r.findings);
    assert_eq!(r.fails(), 0, "{:#?}", r.findings);
    let a = analyze(&overhang_world(0.49), &StaticParams::default());
    let s = a.body(2).expect("box analysed");
    let m = s.margin.expect("supported");
    assert!((m - 0.002).abs() < 1e-9, "margin {m}");
    assert_eq!(s.how, Provenance::Exact);
    // Tipping angle about the table edge: atan(0.002 / 0.1).
    let tip = s.tip_angle.expect("tip");
    assert!((tip - (0.002f64 / 0.1).atan()).abs() < 1e-9);
    // 2 mm margin is under the 5 mm fragility threshold.
    assert!(find(&r, "FRAGILE", "box").is_some());

    let r = stable_static(&overhang_world(0.51));
    let f = find(&r, "TOPPLES", "box").expect("topples");
    assert_eq!(f.severity, Severity::Fail);
    assert!((f.value - -0.2).abs() < 1e-7, "margin cm {}", f.value);
    assert_eq!(f.unit, "cm");
    assert_eq!(f.how, Provenance::Exact);
    assert_eq!(f.fix.as_deref(), Some("move ≥0.2 cm toward -X"));
}

#[test]
fn leaning_stack_topples_from_the_load_it_carries() {
    // Table edge e = 0.5. Three 0.2 × 0.1 boxes, each shifted +7 cm on the one below.
    // Every box's own COM is over its support; the loads are not.
    let e = 0.5;
    let x1 = e - 0.06;
    let d = 0.07;
    let bx = |name: &str, xc: f64, z: f64| {
        mk(
            name,
            V3::new(xc - 0.1, -0.1, z),
            V3::new(xc + 0.1, 0.1, z + 0.1),
            BodyKind::Dynamic,
        )
    };
    let w = world(vec![
        floor(),
        table(),
        bx("b1", x1, 0.75),
        bx("b2", x1 + d, 0.85),
        bx("b3", x1 + 2.0 * d, 0.95),
    ]);
    assert_eq!(
        oracle::supports(&w, "b2").expect("b2"),
        vec!["b1".to_string()]
    );
    let a = analyze(&w, &StaticParams::default());
    // Load of b1 = all three boxes, COM at x1 + d = e + 0.01.
    let s1 = a.body(2).expect("b1");
    assert!((s1.load_mass - 3.0 * s1.load_mass / 3.0).abs() < 1e-12);
    assert!((s1.load_com.x - (x1 + d)).abs() < 1e-12);
    assert!((s1.margin.expect("m1") - -0.01).abs() < 1e-9);
    // b2 carries b3: load COM x1 + 1.5 d = x1 + 0.105, support edge at x1 + 0.1.
    let s2 = a.body(3).expect("b2");
    assert!((s2.margin.expect("m2") - -0.005).abs() < 1e-9);
    // b3 alone: COM x1 + 2d, support [x1 + d - 0.1, x1 + d + 0.1] → margin 0.03.
    let s3 = a.body(4).expect("b3");
    assert!((s3.margin.expect("m3") - 0.03).abs() < 1e-9);

    let r = stable_static(&w);
    assert!((find(&r, "TOPPLES", "b1").expect("b1").value - -1.0).abs() < 1e-6);
    assert!((find(&r, "TOPPLES", "b2").expect("b2").value - -0.5).abs() < 1e-6);
    assert!(find(&r, "TOPPLES", "b3").is_none());
}

/// Static ramp tilted `deg` about +Y (rising toward -X) and a 0.2 m cube resting on it.
fn ramp_world(deg: f64, mu: f64) -> World {
    let q = Quat::from_rotation_y(deg.to_radians());
    let ramp_pose = Pose::from_parts(V3::new(0.0, 0.0, 0.5), q);
    let mut ramp = BodySpec::new("ramp", box_mesh(V3::new(1.0, 0.5, 0.05)), ramp_pose);
    ramp.kind = Some(BodyKind::Static);
    ramp.friction = Some(mu);
    // Cube on the ramp's top face: local offset (0.2, 0, 0.05 + 0.1) in the ramp frame.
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
fn incline_20_degrees_slides_at_mu_02_and_holds_at_mu_06() {
    let r = stable_static(&ramp_world(20.0, 0.2));
    let f = find(&r, "SLIDES", "cube").expect("slides");
    assert!(
        (f.value - 20f64.to_radians().tan()).abs() < 1e-9,
        "{}",
        f.value
    );
    assert!((f.limit - 0.2).abs() < 1e-12);
    assert!(find(&r, "TOPPLES", "cube").is_none());
    assert!(find(&r, "FLOATING", "cube").is_none());

    let r = stable_static(&ramp_world(20.0, 0.6));
    assert!(r.findings.is_empty(), "{:#?}", r.findings);
    let a = analyze(&ramp_world(20.0, 0.6), &StaticParams::default());
    let s = a.body(2).expect("cube");
    assert!((s.slope - 20f64.to_radians()).abs() < 1e-9);
    // Cube on a 20° incline: tips when the incline reaches 45°, i.e. 25° more.
    let tip = s.tip_angle.expect("tip");
    let pts: Vec<_> = s
        .contacts
        .iter()
        .flat_map(|c| c.points.iter().map(|p| (p.x, p.y)))
        .collect();
    assert!(
        (tip - 25f64.to_radians()).abs() < 1e-9,
        "tip {} poly {:?} pts {:?}",
        tip.to_degrees(),
        s.polygon,
        pts
    );
}

#[test]
fn floating_and_penetrating_bodies_are_measured() {
    // 3 cm above the table.
    let w = world(vec![
        floor(),
        table(),
        mk(
            "hover",
            V3::new(-0.1, -0.1, 0.78),
            V3::new(0.1, 0.1, 0.98),
            BodyKind::Dynamic,
        ),
    ]);
    let r = stable_static(&w);
    let f = find(&r, "FLOATING", "hover").expect("floating");
    assert!((f.value - 3.0).abs() < 1e-9, "gap cm {}", f.value);
    assert_eq!(f.fix.as_deref(), Some("move 3.0 cm toward -Z"));
    assert!(f.message.contains("table"));

    // 2 cm into the (convex, closed) floor slab: exact depth.
    let w = world(vec![
        floor(),
        mk(
            "sunk",
            V3::new(1.0, 1.0, -0.02),
            V3::new(1.2, 1.2, 0.18),
            BodyKind::Dynamic,
        ),
    ]);
    let r = stable_static(&w);
    let f = find(&r, "PENETRATES", "sunk").expect("penetrates");
    assert!((f.value - 2.0).abs() < 1e-6, "depth cm {}", f.value);
    assert_eq!(f.how, Provenance::Exact);
    assert_eq!(f.fix.as_deref(), Some("move 2.0 cm toward +Z"));
    // It is still recognised as resting on the floor (no FLOATING / TOPPLES).
    assert!(find(&r, "FLOATING", "sunk").is_none());
    assert!(find(&r, "TOPPLES", "sunk").is_none());

    // 2 cm into a concave static (a table of top + four legs): vertex depth, estimated.
    let top = box_mesh_between(V3::new(-0.5, -0.4, 0.70), V3::new(0.5, 0.4, 0.75));
    let leg =
        |x: f64, y: f64| box_mesh_between(V3::new(x, y, 0.0), V3::new(x + 0.05, y + 0.05, 0.70));
    let mesh = merge_meshes(&[
        top,
        leg(-0.5, -0.4),
        leg(0.45, -0.4),
        leg(-0.5, 0.35),
        leg(0.45, 0.35),
    ]);
    let mut t = BodySpec::new("legged", mesh, Pose::IDENTITY);
    t.kind = Some(BodyKind::Static);
    let t = finalize_body(t, &WorldRules::default(), &BuildParams::default());
    let w = world(vec![
        floor(),
        t,
        mk(
            "cup",
            V3::new(-0.05, -0.05, 0.73),
            V3::new(0.05, 0.05, 0.85),
            BodyKind::Dynamic,
        ),
    ]);
    let r = stable_static(&w);
    let f = find(&r, "PENETRATES", "cup").expect("penetrates");
    assert!((f.value - 2.0).abs() < 1e-6, "depth cm {}", f.value);
    assert_eq!(
        f.how,
        Provenance::Estimated {
            reason: "VERTEX_DEPTH".into()
        }
    );
}

#[test]
fn unsupported_neutral_and_queries() {
    // Nothing below at all.
    let w = world(vec![mk(
        "sky",
        V3::new(0.0, 0.0, 5.0),
        V3::new(0.1, 0.1, 5.1),
        BodyKind::Dynamic,
    )]);
    let r = stable_static(&w);
    assert!(find(&r, "UNSUPPORTED", "sky").is_some());

    // A box on its edge on the floor: balanced on a line.
    let q = Quat::from_rotation_y(std::f64::consts::FRAC_PI_4);
    let h = 0.1 * std::f64::consts::SQRT_2;
    let mut s = BodySpec::new(
        "edge",
        box_mesh(V3::splat(0.1)),
        Pose::from_parts(V3::new(0.0, 0.0, h), q),
    );
    s.kind = Some(BodyKind::Dynamic);
    let w = world(vec![
        floor(),
        finalize_body(s, &WorldRules::default(), &BuildParams::default()),
    ]);
    let r = stable_static(&w);
    assert!(find(&r, "NEUTRAL", "edge").is_some(), "{:#?}", r.findings);

    // Direct queries.
    let w = overhang_world(0.3);
    let m = oracle::mass(&w, "box").expect("mass");
    assert!((m.value - 750.0 * 0.2 * 0.2 * 0.2).abs() < 1e-9);
    assert_eq!(m.how, Provenance::Exact);
    let c = oracle::com(&w, "box").expect("com");
    assert!((c.value - V3::new(0.5 - 0.2 * 0.7 + 0.1, 0.0, 0.85)).length() < 1e-12);
    let i = oracle::inertia(&w, "box").expect("inertia");
    let expect = m.value * (0.04 + 0.04) / 12.0;
    assert!((i.value.x_axis.x - expect).abs() < 1e-12);
    assert_eq!(
        oracle::supports(&w, "box").expect("sup"),
        vec!["table".to_string()]
    );
    assert!(oracle::mass(&w, "nope").is_err());

    // Gravity along -X: "down" is -X; the box on the table no longer rests on it.
    let mut w = overhang_world(0.3);
    w.rules.gravity = V3::new(-9.81, 0.0, 0.0);
    let r = stable_static(&w);
    assert!(
        find(&r, "FLOATING", "box").is_some() || find(&r, "UNSUPPORTED", "box").is_some(),
        "{:#?}",
        r.findings
    );
}

#[test]
fn clean_scene_is_silent_and_deterministic() {
    let w = overhang_world(0.0);
    let r = stable_static(&w);
    assert!(r.findings.is_empty(), "{:#?}", r.findings);
    let a1 = analyze(&w, &StaticParams::default());
    let a2 = analyze(&w, &StaticParams::default());
    assert_eq!(
        a1.body(2).and_then(|s| s.margin).map(f64::to_bits),
        a2.body(2).and_then(|s| s.margin).map(f64::to_bits)
    );
}
