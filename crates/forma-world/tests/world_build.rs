//! Materials, roles, colliders and building a world from a Forma scene.

use forma_core::scene::Scene;
use forma_lang::{eval_script, Dialect};
use forma_world::math::{Pose, Quat, V3};
use forma_world::types::{BodyKind, ColliderShape, Provenance, TriMeshData, WorldRules};
use forma_world::world::colliders::{choose, ColliderParams};
use forma_world::world::materials::{self, lookup, pair_friction, pair_restitution};
use forma_world::world::{
    box_mesh, box_mesh_between, finalize_body, merge_meshes, world_from_scene, BodySpec,
    BuildParams, FromFormaOptions,
};

fn est(reason: &str) -> Provenance {
    Provenance::Estimated {
        reason: reason.into(),
    }
}

#[test]
fn material_table_and_fuzzy_lookup() {
    assert!(materials::names().len() >= 25);
    let m = materials::find("brushed_steel").expect("steel");
    assert_eq!(m.name, "steel");
    assert_eq!(m.how, est("MATERIAL_TABLE"));
    assert_eq!(materials::find("Wood.001").expect("wood").name, "wood");
    assert_eq!(materials::find("oak table").expect("oak").name, "oak");
    assert_eq!(materials::find("OakVeneer").expect("oak").name, "oak");
    assert_eq!(
        materials::find("STAINLESS-steel").expect("ss").name,
        "stainless_steel"
    );
    assert_eq!(materials::find("Aluminum").expect("al").name, "aluminium");
    assert_eq!(
        materials::find("brushedsteelframe").expect("sub").name,
        "steel"
    );
    assert!(materials::find("Material.003").is_none());

    // Object nouns are weaker hints.
    let mug = lookup(None, "coffee_mug.002");
    assert_eq!(mug.name, "ceramic");
    assert_eq!(mug.how, est("MATERIAL_FROM_OBJECT_NAME"));
    // A material name beats the object name.
    assert_eq!(lookup(Some("glass"), "oak table").name, "glass");
    // Nothing matched → explicit default.
    let d = lookup(Some("Material.003"), "Cube.017");
    assert_eq!(d.name, "assumed_default");
    assert_eq!(d.how, est("ASSUMED_DEFAULT"));

    let steel = materials::find("steel").expect("steel");
    let ice = materials::find("ice").expect("ice");
    let mu = pair_friction(&steel, &ice);
    assert!((mu - (0.6f64 * 0.1).sqrt()).abs() < 1e-12);
    assert!((pair_friction(&steel, &steel) - steel.friction).abs() < 1e-12);
    assert!((pair_restitution(&steel, &ice) - 0.45).abs() < 1e-12);
}

#[test]
fn role_rules() {
    let rules = WorldRules::default();
    let bp = BuildParams::default();
    let mk = |name: &str, half: V3, kind: Option<BodyKind>| {
        let mut s = BodySpec::new(name, box_mesh(half), Pose::IDENTITY);
        s.kind = kind;
        finalize_body(s, &rules, &bp)
    };
    let floor = mk("Floor.001", V3::new(1.0, 1.0, 0.05), None);
    assert_eq!(floor.kind, BodyKind::Static);
    assert!(floor
        .notes
        .iter()
        .any(|n| n.starts_with("ROLE_GUESSED static (name 'floor')")));

    let big = mk("Cube", V3::new(3.0, 0.2, 0.2), None);
    assert_eq!(big.kind, BodyKind::Static);
    assert!(big.notes.iter().any(|n| n.contains("extent")));

    let heavy = mk("ingot", V3::new(0.2, 0.2, 0.2), None); // 0.064 m³ of water-density = 64 kg
    assert_eq!(heavy.kind, BodyKind::Dynamic);
    let mut s = BodySpec::new("ingot", box_mesh(V3::splat(0.2)), Pose::IDENTITY);
    s.mass = Some(900.0);
    let heavy = finalize_body(s, &rules, &bp);
    assert_eq!(heavy.kind, BodyKind::Static);
    assert!(heavy.notes.iter().any(|n| n.contains("mass 900 kg")));

    let declared = mk("floor", V3::splat(0.5), Some(BodyKind::Dynamic));
    assert_eq!(declared.kind, BodyKind::Dynamic);
    assert!(!declared.notes.iter().any(|n| n.starts_with("ROLE_GUESSED")));

    let crate_ = mk("Crate", V3::splat(0.25), None);
    assert_eq!(crate_.kind, BodyKind::Dynamic);
    assert!(crate_
        .notes
        .iter()
        .any(|n| n == "ROLE_GUESSED dynamic (default)"));
}

#[test]
fn finalize_body_recentres_at_com_and_keeps_world_geometry() {
    let rules = WorldRules::default();
    let q = Quat::from_rotation_z(0.4);
    let pose = Pose::from_parts(V3::new(2.0, 1.0, 0.0), q);
    let lo = V3::new(0.0, 0.0, 0.0);
    let hi = V3::new(0.4, 0.2, 0.1);
    let mut spec = BodySpec::new("brick_1", box_mesh_between(lo, hi), pose);
    spec.material = Some("Brick".into());
    let b = finalize_body(spec, &rules, &BuildParams::default());
    assert_eq!(b.material.name, "brick");
    assert_eq!(b.mass.how, Provenance::Exact);
    assert!((b.mass.mass - 1900.0 * 0.4 * 0.2 * 0.1).abs() < 1e-9);
    assert!(b.mass.com_local.length() < 1e-15);
    assert!(b.mesh.watertight);
    // World COM = pose applied to the original centre.
    let com_w = b.rest.transform_point(V3::ZERO);
    assert!((com_w - pose.transform_point((lo + hi) * 0.5)).length() < 1e-12);
    // Mesh vertices still land at the same world positions.
    let v0 = b.rest.transform_point(b.mesh.verts[0]);
    assert!((v0 - pose.transform_point(lo)).length() < 1e-12);
    // A rotated box gets a box collider (axes along the local frame here: identity).
    match &b.collider {
        ColliderShape::Box { half } => assert!((*half - (hi - lo) * 0.5).length() < 1e-12),
        other => panic!("expected box, got {other:?}"),
    }
}

fn uv_sphere(r: f64, nu: usize, nv: usize) -> TriMeshData {
    let mut verts = vec![V3::new(0.0, 0.0, r)];
    for i in 1..nv {
        let th = std::f64::consts::PI * i as f64 / nv as f64;
        for j in 0..nu {
            let ph = 2.0 * std::f64::consts::PI * j as f64 / nu as f64;
            verts.push(V3::new(
                r * th.sin() * ph.cos(),
                r * th.sin() * ph.sin(),
                r * th.cos(),
            ));
        }
    }
    verts.push(V3::new(0.0, 0.0, -r));
    let south = (verts.len() - 1) as u32;
    let ring = |i: usize, j: usize| (1 + (i - 1) * nu + (j % nu)) as u32;
    let mut tris = Vec::new();
    for j in 0..nu {
        tris.push([0, ring(1, j), ring(1, j + 1)]);
        tris.push([south, ring(nv - 1, j + 1), ring(nv - 1, j)]);
    }
    for i in 1..nv - 1 {
        for j in 0..nu {
            let (a, b, c, d) = (
                ring(i, j),
                ring(i, j + 1),
                ring(i + 1, j),
                ring(i + 1, j + 1),
            );
            tris.push([a, c, d]);
            tris.push([a, d, b]);
        }
    }
    TriMeshData {
        verts,
        tris,
        watertight: true,
    }
}

#[test]
fn collider_rules() {
    let p = ColliderParams::default();
    let vol = |m: &TriMeshData| {
        forma_world::world::mass::mass_properties(m, 1.0)
            .props
            .volume
    };

    // Static → trimesh regardless of shape.
    let b = box_mesh(V3::splat(0.5));
    assert!(matches!(
        choose(&b, BodyKind::Static, 1.0, &p).shape,
        ColliderShape::TriMesh
    ));

    // Rotated box → box wrapped with its pose.
    let q = Quat::from_axis_angle(V3::new(1.0, 2.0, 3.0).normalize(), 0.7);
    let rb = TriMeshData {
        verts: b
            .verts
            .iter()
            .map(|v| q * (*v + V3::new(0.0, 0.0, 0.0)))
            .collect(),
        tris: b.tris.clone(),
        watertight: true,
    };
    match choose(&rb, BodyKind::Dynamic, vol(&rb), &p).shape {
        ColliderShape::Compound(parts) => {
            assert_eq!(parts.len(), 1);
            assert!(matches!(parts[0].1, ColliderShape::Box { .. }));
        }
        other => panic!("{other:?}"),
    }

    // Sphere.
    let s = uv_sphere(0.3, 48, 24);
    let c = choose(&s, BodyKind::Dynamic, vol(&s), &p);
    match c.shape {
        ColliderShape::Sphere { r } => assert!((r - 0.3).abs() < 1e-12),
        other => panic!("{other:?} {:?}", c.notes),
    }

    // Capsule: cylinder + two hemispheres along Z, centred at origin.
    let (r, hh) = (0.1, 0.3);
    let mut cap = uv_sphere(r, 32, 16);
    for v in &mut cap.verts {
        // Split the sphere at the equator and push the halves apart.
        if v.z > 1e-12 {
            v.z += hh;
        } else if v.z < -1e-12 {
            v.z -= hh;
        }
    }
    // Rings exactly at the equator (nv even) sit at z=0; move them to the top half.
    let cv = vol(&cap);
    match choose(&cap, BodyKind::Dynamic, cv, &p).shape {
        ColliderShape::Capsule {
            half_height,
            r: cr,
            axis,
        } => {
            assert!((cr - r).abs() < 1e-9);
            assert!(axis.z.abs() > 1.0 - 1e-9);
            assert!(half_height > 0.2 && half_height < 0.35, "{half_height}");
        }
        other => panic!("capsule expected, got {other:?}"),
    }

    // Mildly concave (hull ≤ 1.15 × volume) → convex hull.
    let notch = merge_meshes(&[
        box_mesh_between(V3::new(0.0, 0.0, 0.0), V3::new(1.0, 1.0, 1.0)),
        box_mesh_between(V3::new(1.0, 0.0, 0.0), V3::new(1.1, 1.0, 0.9)),
    ]);
    let nv = vol(&notch);
    let c = choose(&notch, BodyKind::Dynamic, nv, &p);
    assert!(
        matches!(c.shape, ColliderShape::Convex { .. }),
        "{:?}",
        c.notes
    );

    // Strongly concave (an L of two long bars) → compound with a stated inflation.
    let l = merge_meshes(&[
        box_mesh_between(V3::new(0.0, 0.0, 0.0), V3::new(2.0, 0.2, 0.2)),
        box_mesh_between(V3::new(0.0, 0.2, 0.0), V3::new(0.2, 2.0, 0.2)),
    ]);
    let lv = vol(&l);
    let c = choose(&l, BodyKind::Dynamic, lv, &p);
    match &c.shape {
        ColliderShape::Compound(parts) => assert!(parts.len() >= 2, "{} parts", parts.len()),
        ColliderShape::Convex { .. } => {
            assert!(
                c.notes.iter().any(|n| n.starts_with("CONCAVE_AS_HULL")),
                "{:?}",
                c.notes
            )
        }
        other => panic!("{other:?}"),
    }
    assert!(
        c.notes
            .iter()
            .any(|n| n.starts_with("COLLIDER_DECOMP") || n.starts_with("CONCAVE_AS_HULL")),
        "{:?}",
        c.notes
    );
}

#[test]
fn world_from_forma_scene() {
    let script = r#"
        floor = box(6, 6, 0.1, z0=-0.1) | mat("concrete")
        table = box(1.2, 0.8, 0.75, z0=0) | mat("oak")
        mug = cyl(0.04, 0.1, segs=24, at=(0.2, 0.1, 0.8)) | mat("porcelain")
        ball = sphere(0.11, at=(2, 0, 0.11))
        thing = box(0.3, 0.3, 0.3, at=(-2, 0, 0.15))
    "#;
    let mut scene = Scene::new();
    let obs = eval_script(&mut scene, Dialect::Pipe, script).expect("eval");
    assert!(obs.ok, "{}", obs.text);
    let w = world_from_scene(&scene, &FromFormaOptions::default()).expect("world");
    assert_eq!(w.bodies.len(), 5);

    let floor = w.body("floor").expect("floor");
    assert_eq!(floor.kind, BodyKind::Static);
    assert_eq!(floor.material.name, "concrete");
    assert!(matches!(floor.collider, ColliderShape::TriMesh));

    let table = w.body("table").expect("table");
    assert_eq!(table.kind, BodyKind::Static); // furniture name rule
    assert_eq!(table.material.name, "oak");
    assert_eq!(table.mass.how, Provenance::Exact);
    assert!((table.mass.mass - 750.0 * 1.2 * 0.8 * 0.75).abs() < 1e-6);
    assert!((table.rest.translation - V3::new(0.0, 0.0, 0.375)).length() < 1e-9);

    let mug = w.body("mug").expect("mug");
    assert_eq!(mug.material.name, "ceramic");
    assert_eq!(mug.kind, BodyKind::Dynamic);
    assert_eq!(mug.mass.how, Provenance::Exact, "{:?}", mug.notes);

    let ball = w.body("ball").expect("ball");
    assert_eq!(ball.material.name, "rubber"); // from the object noun
    assert_eq!(ball.material.how, est("MATERIAL_FROM_OBJECT_NAME"));

    let thing = w.body("thing").expect("thing");
    assert_eq!(thing.material.how, est("ASSUMED_DEFAULT"));
    assert!(thing
        .notes
        .iter()
        .any(|n| n.starts_with("MATERIAL_ASSUMED")));
    assert!(matches!(thing.collider, ColliderShape::Box { .. }));
}
