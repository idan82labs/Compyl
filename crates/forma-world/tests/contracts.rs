//! Contract tests owned by the lead: FK convention and scene queries.

use std::sync::Arc;

use forma_world::geom::SceneGeom;
use forma_world::math::{Pose, Quat, M3, V3};
use forma_world::skeleton::{Joint, Skeleton};
use forma_world::types::{
    Body, BodyKind, ColliderShape, MassProps, PhysMaterial, Provenance, TriMeshData, World,
};

fn joint(name: &str, parent: Option<usize>, rest_local: Pose, length: f64) -> Joint {
    Joint {
        name: name.to_string(),
        role: None,
        parent,
        rest_local,
        length,
        mass: 1.0,
        com_local: V3::new(0.0, length * 0.5, 0.0),
        radius: 0.05,
    }
}

#[test]
fn fk_chains_rest_then_pose_in_the_joint_frame() {
    // Two bones along +Y of length 1; the child sits at the parent's tail.
    let sk = Skeleton {
        joints: vec![
            joint("a", None, Pose::IDENTITY, 1.0),
            joint(
                "b",
                Some(0),
                Pose::from_translation(V3::new(0.0, 1.0, 0.0)),
                1.0,
            ),
        ],
        ..Default::default()
    };
    let mut f = sk.rest_frame(Pose::from_translation(V3::new(10.0, 0.0, 0.0)));
    let w = sk.fk(&f);
    assert!((w[1].translation - V3::new(10.0, 1.0, 0.0)).length() < 1e-12);

    // Rotating the parent 90° about Z swings the child head to -X.
    f.rot[0] = Quat::from_rotation_z(std::f64::consts::FRAC_PI_2);
    let w = sk.fk(&f);
    assert!((w[1].translation - V3::new(9.0, 0.0, 0.0)).length() < 1e-12);

    // Two unit masses at the bone midpoints: (9.5, 0, 0) and (8.5, 0, 0).
    let com = sk.com(&w);
    assert!((com - V3::new(9.0, 0.0, 0.0)).length() < 1e-12);
}

fn slab(name: &str, z_top: f64) -> Body {
    let h = 5.0;
    let verts = vec![
        V3::new(-h, -h, z_top),
        V3::new(h, -h, z_top),
        V3::new(h, h, z_top),
        V3::new(-h, h, z_top),
    ];
    Body {
        name: name.to_string(),
        kind: BodyKind::Static,
        mesh: Arc::new(TriMeshData {
            verts,
            tris: vec![[0, 1, 2], [0, 2, 3]],
            watertight: false,
        }),
        rest: Pose::IDENTITY,
        collider: ColliderShape::TriMesh,
        mass: MassProps {
            mass: 0.0,
            volume: 0.0,
            com_local: V3::ZERO,
            inertia_local: M3::IDENTITY,
            how: Provenance::Estimated {
                reason: "OPEN_MESH".into(),
            },
        },
        material: PhysMaterial {
            name: "concrete".into(),
            density: 2400.0,
            friction: 0.7,
            restitution: 0.1,
            how: Provenance::Estimated {
                reason: "TABLE".into(),
            },
        },
        notes: vec![],
    }
}

#[test]
fn scene_queries_find_the_top_surface() {
    let world = World {
        bodies: vec![slab("floor", 0.0), slab("deck", 1.5)],
        fps: 24.0,
        ..Default::default()
    };
    let g = SceneGeom::statics(&world);
    let (body, z) = g.ground_height(0.3, -0.2, 10.0).expect("hit");
    assert_eq!(world.bodies[body].name, "deck");
    assert!((z - 1.5).abs() < 1e-9);
    let (body, z) = g.ground_height(0.3, -0.2, 1.0).expect("hit");
    assert_eq!(world.bodies[body].name, "floor");
    assert!(z.abs() < 1e-9);
    let (_, p, d) = g.closest(V3::new(0.0, 0.0, 0.4)).expect("closest");
    assert!((d - 0.4).abs() < 1e-9 && p.z.abs() < 1e-9);
}

#[test]
fn mannequin_stands_on_the_ground_facing_minus_y() {
    use forma_world::mannequin::mannequin;
    use forma_world::skeleton::Role;
    let c = mannequin("m", 1.75, 70.0, Pose::IDENTITY);
    let sk = &c.skeleton;
    assert_eq!(sk.joints.len(), 19);
    for r in Role::REQUIRED {
        assert!(sk.joint(r).is_some(), "missing {r:?}");
    }
    for (i, j) in sk.joints.iter().enumerate() {
        assert!(j.parent.is_none_or(|p| p < i));
    }
    assert!((sk.total_mass() - 70.0).abs() < 1e-9);
    let w = sk.fk(&sk.rest_frame(c.root_rest));
    // Soles on the ground.
    for p in sk.contact_positions(&w) {
        assert!(p.z.abs() < 1e-9, "contact off ground: {p:?}");
    }
    // Head top at standing height, left hand on +X, toes ahead of heels along -Y.
    let head = sk.joint(Role::Head).unwrap();
    let top = w[head].transform_point(V3::new(0.0, sk.joints[head].length, 0.0));
    assert!((top.z - 1.75).abs() < 1e-9);
    assert!(w[sk.joint(Role::LeftHand).unwrap()].translation.x > 0.5);
    assert!(w[sk.joint(Role::LeftToes).unwrap()].translation.y < 0.0);
    // Centre of mass near 55-58% of height, over the feet.
    let com = sk.com(&w);
    assert!(
        com.z > 0.54 * 1.75 && com.z < 0.60 * 1.75,
        "com z {}",
        com.z
    );
    assert!(com.x.abs() < 1e-9 && com.y.abs() < 0.03);
    // Bone frames keep local +Y along the bone.
    let knee = sk.joint(Role::LeftLowerLeg).unwrap();
    let along = w[knee].transform_vector(V3::Y);
    assert!((along - V3::NEG_Z).length() < 1e-9);
}

#[test]
fn film_camera_ray_and_project_round_trip() {
    use forma_world::film::{FilmCamera, Projection, SensorFit};
    use forma_world::math::V3;
    let mut cam = FilmCamera::look_at(V3::new(3.0, -4.0, 2.0), V3::new(0.0, 0.0, 1.0), [640, 360]);
    cam.shift = [0.1, -0.05];
    for fit in [SensorFit::Auto, SensorFit::Horizontal, SensorFit::Vertical] {
        cam.sensor_fit = fit;
        for (px, py) in [(0.5, 0.5), (320.0, 180.0), (639.5, 359.5), (100.25, 300.75)] {
            let (o, d) = cam.ray(px, py);
            let (uv, depth) = cam.project(o + d * 7.0).expect("in front of the camera");
            assert!(
                (uv[0] - px).abs() < 1e-8 && (uv[1] - py).abs() < 1e-8,
                "{fit:?} {uv:?}"
            );
            assert!(depth > 0.0);
        }
    }
    // The image centre looks at the target when there is no shift.
    cam.shift = [0.0, 0.0];
    cam.sensor_fit = SensorFit::Auto;
    let (uv, _) = cam
        .project(V3::new(0.0, 0.0, 1.0))
        .expect("target is visible");
    assert!((uv[0] - 320.0).abs() < 1e-8 && (uv[1] - 180.0).abs() < 1e-8);
    // Horizontal field of view of a 50 mm lens on a 36 mm sensor.
    let (_, left) = cam.ray(0.0, 180.0);
    let (_, right) = cam.ray(640.0, 180.0);
    let fov = left.dot(right).acos();
    assert!((fov - 2.0 * (18.0f64 / 50.0).atan()).abs() < 1e-9);
    // Orthographic: parallel rays, extent equals the scale.
    cam.projection = Projection::Orthographic(4.0);
    let (o0, d0) = cam.ray(0.0, 180.0);
    let (o1, d1) = cam.ray(640.0, 180.0);
    assert!((d0 - d1).length() < 1e-12 && ((o1 - o0).length() - 4.0).abs() < 1e-9);
    assert!(cam.project(o0 + d0 * 2.0).is_some());
}
