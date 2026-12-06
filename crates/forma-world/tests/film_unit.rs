//! Film snapshot tests that need no Blender: skinning identities, the frame builder on a
//! synthetic scene (sharing, topology keys, visibility, determinism, light formulas) and
//! the ID rasteriser against analytic ray casts of spheres and boxes.

use std::collections::BTreeMap;
use std::sync::Arc;

use forma_world::bridge::load::{
    BoneSamples, CameraDump, LightDump, LoadedObject, LoadedScene, SceneMeta, SkinnedMesh,
};
use forma_world::film::{FilmCamera, FrameMesh, Light, Projection, SensorFit};
use forma_world::film_build::raster::rasterize_with;
use forma_world::film_build::{CameraChoice, FrameBuilder, FrameInputs, Options, RigPose, Skinner};
use forma_world::math::{Pose, Quat, G_EARTH, V3};
use forma_world::rng::Rng;
use forma_world::skeleton::{RigBone, RigDump};
use forma_world::types::{Trajectory, TriMeshData};

// ---------------------------------------------------------------------------------------
// Synthetic rig and skin
// ---------------------------------------------------------------------------------------

fn bone(name: &str, parent: Option<&str>, head: V3, tail: V3, rest_rot: Quat) -> RigBone {
    RigBone {
        name: name.into(),
        parent: parent.map(Into::into),
        head,
        tail,
        rest: Pose::from_parts(head, rest_rot),
        use_deform: true,
        has_constraints: false,
        skin_volume: None,
        skin_radius: None,
    }
}

/// root (+Z) → a (+Z) → b (+X), armature placed off the origin and turned.
fn rig() -> RigDump {
    let up = Quat::from_rotation_x(std::f64::consts::FRAC_PI_2); // local +Y → world +Z
    let side = Quat::from_rotation_z(-std::f64::consts::FRAC_PI_2); // local +Y → world +X
    RigDump {
        object: "Arm".into(),
        world_from_armature: Pose::from_parts(
            V3::new(0.3, -0.2, 0.05),
            Quat::from_rotation_z(0.436),
        ),
        bones: vec![
            bone("root", None, V3::ZERO, V3::new(0.0, 0.0, 0.5), up),
            bone(
                "a",
                Some("root"),
                V3::new(0.0, 0.0, 0.5),
                V3::new(0.0, 0.0, 1.0),
                up,
            ),
            bone(
                "b",
                Some("a"),
                V3::new(0.0, 0.0, 1.0),
                V3::new(0.5, 0.0, 1.0),
                side,
            ),
        ],
        sole_points: Vec::new(),
        family_hint: None,
    }
}

/// A strip of vertices along the chain; weights by `w(i)`; vertex `n-1` unweighted.
fn skin(n: usize, w: impl Fn(usize) -> Vec<(u16, f32)>) -> SkinnedMesh {
    let mut rest = Vec::new();
    let mut infl = Vec::new();
    for i in 0..n {
        let t = i as f64 / (n - 1) as f64;
        rest.push(V3::new(0.05 + 0.4 * t * t, 0.03 * (i % 3) as f64, 1.2 * t));
        infl.push(if i + 1 == n { Vec::new() } else { w(i) });
    }
    let tris = (0..n as u32 - 2).map(|i| [i, i + 1, i + 2]).collect();
    SkinnedMesh {
        object: "Skin".into(),
        armature: "Arm".into(),
        joint_names: vec!["root".into(), "a".into(), "b".into()],
        rest_positions: rest,
        tris,
        influences: infl,
        material_slots: Vec::new(),
        tri_material: Vec::new(),
        tri_smooth: None,
        visible_render: true,
        preserve_volume: false,
        use_bone_envelopes: false,
        modifiers_after: Vec::new(),
        modifiers_before: Vec::new(),
        shape_keys: 0,
        parented_to_armature: true,
    }
}

fn random_pose(rng: &mut Rng) -> Pose {
    let axis = V3::new(
        rng.range(-1.0, 1.0),
        rng.range(-1.0, 1.0),
        rng.range(-1.0, 1.0),
    )
    .normalize_or(V3::Z);
    Pose::from_parts(
        V3::new(
            rng.range(-2.0, 2.0),
            rng.range(-2.0, 2.0),
            rng.range(0.0, 2.0),
        ),
        Quat::from_axis_angle(axis, rng.range(-3.0, 3.0)),
    )
}

#[test]
fn rest_pose_reproduces_rest_mesh() {
    let r = rig();
    let m = skin(40, |i| vec![(0, 0.2), (1, 0.5 + 0.01 * i as f32), (2, 0.3)]);
    let s = Skinner::new(&m, &r).expect("bind");
    assert!(s
        .notes
        .iter()
        .any(|n| n.starts_with("SKIN_UNWEIGHTED:Skin:1 ")));
    let w = r.world_from_armature;
    let p = s.positions_f64(&RigPose::rest(&r, w)).expect("skin");
    let err = p
        .iter()
        .zip(&m.rest_positions)
        .map(|(a, b)| (*a - w.transform_point(*b)).length())
        .fold(0.0, f64::max);
    assert!(err < 1e-12, "rest pose moved the mesh by {err} m");
}

#[test]
fn single_bone_skin_is_the_bone_transform() {
    let r = rig();
    let m = skin(30, |_| vec![(2, 1.0)]);
    let s = Skinner::new(&m, &r).expect("bind");
    let mut rng = Rng::new(11);
    for _ in 0..20 {
        let pose = RigPose {
            world_from_armature: random_pose(&mut rng),
            bones: (0..3).map(|_| random_pose(&mut rng)).collect(),
        };
        let p = s.positions_f64(&pose).expect("skin");
        let t = pose.bones[2] * r.bones[2].rest.inverse();
        let n = p.len();
        for (i, (a, b)) in p.iter().zip(&m.rest_positions).enumerate() {
            let want = if i + 1 == n {
                pose.world_from_armature.transform_point(*b) // unweighted vertex
            } else {
                t.transform_point(*b)
            };
            assert!((*a - want).length() < 1e-12);
        }
        // Rigid: pairwise distances of weighted vertices are preserved.
        for i in 0..n - 2 {
            let d0 = (m.rest_positions[i] - m.rest_positions[i + 1]).length();
            let d1 = (p[i] - p[i + 1]).length();
            assert!((d0 - d1).abs() < 1e-12);
        }
    }
}

#[test]
fn blended_vertex_is_weighted_mean_and_weights_renormalise() {
    let r = rig();
    // Weights sum to 0.5: Blender divides by the total, so this is 0.25/0.75 of a and b.
    let m = skin(12, |_| vec![(2, 0.375), (1, 0.125)]);
    let s = Skinner::new(&m, &r).expect("bind");
    let mut rng = Rng::new(5);
    let pose = RigPose {
        world_from_armature: random_pose(&mut rng),
        bones: (0..3).map(|_| random_pose(&mut rng)).collect(),
    };
    let p = s.positions_f64(&pose).expect("skin");
    let ta = pose.bones[1] * r.bones[1].rest.inverse();
    let tb = pose.bones[2] * r.bones[2].rest.inverse();
    for (a, v) in p.iter().zip(&m.rest_positions).take(11) {
        let want = ta.transform_point(*v) * 0.25 + tb.transform_point(*v) * 0.75;
        assert!((*a - want).length() < 1e-12);
    }
}

#[test]
fn skinner_refuses_unknown_joint() {
    let r = rig();
    let mut m = skin(5, |_| vec![(0, 1.0)]);
    m.joint_names[0] = "nope".into();
    assert!(Skinner::new(&m, &r).is_err());
}

// ---------------------------------------------------------------------------------------
// FrameBuilder on a synthetic scene
// ---------------------------------------------------------------------------------------

fn cube_mesh(h: f64) -> TriMeshData {
    let mut verts = Vec::new();
    for i in 0..8 {
        verts.push(V3::new(
            if i & 1 == 0 { -h } else { h },
            if i & 2 == 0 { -h } else { h },
            if i & 4 == 0 { -h } else { h },
        ));
    }
    let q = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let tris = q
        .iter()
        .flat_map(|f| [[f[0], f[1], f[2]], [f[0], f[2], f[3]]])
        .collect();
    TriMeshData {
        verts,
        tris,
        watertight: true,
    }
}

fn object(name: &str, at: V3, mesh: TriMeshData, renders: bool) -> LoadedObject {
    let n = mesh.tris.len();
    LoadedObject {
        name: name.into(),
        is_instance: false,
        instancer: None,
        parent: None,
        collections: Vec::new(),
        visible_render: true,
        render_visible: renders,
        animated: false,
        rigid_body: None,
        materials: Vec::new(),
        pose: Pose::from_parts(at, Quat::IDENTITY),
        mesh: Arc::new(mesh),
        mesh_id: format!("mesh:{name}"),
        mirrored: false,
        material_slots: Vec::new(),
        tri_material: Arc::new(Vec::new()),
        tri_smooth: Some(Arc::new(vec![false; n])),
        n_sharp_edges: 0,
        custom_normals: false,
    }
}

fn light(name: &str, kind: &str) -> LightDump {
    LightDump {
        object: name.into(),
        kind: kind.into(),
        color: [1.0, 0.5, 0.25],
        energy: 10.0,
        pose: Pose::from_parts(V3::new(1.0, 2.0, 3.0), Quat::from_rotation_x(0.3)),
        size_m: Some(0.5),
        size_y_m: Some(0.2),
        spot_size_rad: Some(0.8),
        spot_blend: Some(0.2),
        shape: Some("RECTANGLE".into()),
        sun_angle_rad: Some(0.01),
        radius_m: 0.1,
        exposure: 0.0,
        normalize: true,
        temperature_color: None,
        visible_render: true,
        object_scale: [1.0; 3],
        spread_rad: None,
        spot_square: false,
    }
}

fn scene() -> LoadedScene {
    let r = rig();
    let frames = vec![1, 2, 3];
    let names: Vec<String> = vec!["mover".into(), "still".into()];
    let still = Pose::from_parts(V3::new(-1.0, 0.0, 0.5), Quat::IDENTITY);
    let traj = Trajectory {
        fps: 24.0,
        names,
        frames: frames
            .iter()
            .map(|&f| {
                vec![
                    Pose::from_parts(V3::new(f64::from(f), 0.0, 0.5), Quat::IDENTITY),
                    still,
                ]
            })
            .collect(),
        events: Vec::new(),
        how: None,
    };
    let bones = BoneSamples {
        object: "Arm".into(),
        frames: frames.clone(),
        bones: r.bones.iter().map(|b| b.name.clone()).collect(),
        armature_from_bone: frames
            .iter()
            .map(|&f| {
                r.bones
                    .iter()
                    .map(|b| {
                        Pose::from_parts(V3::ZERO, Quat::from_rotation_z(0.1 * f64::from(f)))
                            * b.rest
                    })
                    .collect()
            })
            .collect(),
    };
    let mut sun = light("sun", "SUN");
    sun.exposure = 1.0;
    let mut disk = light("disk", "AREA");
    disk.shape = Some("DISK".into());
    disk.normalize = false;
    disk.object_scale = [2.0, 2.0, 1.0];
    let mut hidden = light("hidden_light", "POINT");
    hidden.visible_render = false;
    let cam_pose = Pose::from_parts(V3::new(0.0, -6.0, 1.0), Quat::from_rotation_x(1.5));
    LoadedScene {
        meta: SceneMeta {
            pull_id: "synthetic".into(),
            scene: "Scene".into(),
            detail: "full".into(),
            blender_version: vec![5, 3, 0],
            blend_sha256: None,
            fps: 24.0,
            frame_start: 1,
            frame_end: 3,
            frame_current: 1,
            bu_to_m: 1.0,
            unit_system: "METRIC".into(),
            gravity: V3::new(0.0, 0.0, -G_EARTH),
            gravity_raw: V3::new(0.0, 0.0, -G_EARTH),
            use_gravity: true,
            rigid_body_world: None,
        },
        objects: vec![
            object("still", still.translation, cube_mesh(0.3), true),
            object("mover", V3::new(1.0, 0.0, 0.5), cube_mesh(0.2), true),
            object("twin", V3::new(0.0, 2.0, 0.5), cube_mesh(0.3), true),
            object("ghost", V3::new(0.0, 3.0, 0.5), cube_mesh(0.3), false),
        ],
        skinned: vec![skin(20, |_| vec![(1, 0.5), (2, 0.5)])],
        rigs: vec![r],
        rig_extras: Vec::new(),
        cameras: vec![CameraDump {
            object: "Cam".into(),
            is_scene_camera: true,
            projection: "PERSP".into(),
            lens_mm: 35.0,
            sensor_width_mm: 36.0,
            sensor_height_mm: 24.0,
            sensor_fit: "AUTO".into(),
            shift: [0.0, 0.0],
            clip_m: [0.1, 100.0],
            ortho_scale_m: 6.0,
            resolution: [160, 90],
            pixel_aspect: [1.0, 1.0],
            pose: cam_pose,
            frames: Vec::new(),
            world_per_frame: Vec::new(),
            lens_per_frame: Vec::new(),
        }],
        lights: vec![
            sun,
            light("bulb", "POINT"),
            light("spot", "SPOT"),
            disk,
            hidden,
        ],
        object_samples: Some(traj),
        sample_frames: frames,
        bone_samples: vec![bones],
        warnings: Vec::new(),
        materials: Vec::new(),
        world: None,
        surface: None, // film/2 (materials)
    }
}

fn frame(b: &FrameBuilder<'_>, f: i32) -> forma_world::film::FrameScene {
    b.frame(FrameInputs {
        frame: f,
        object_poses: None,
        characters: &[],
        camera: CameraChoice::Scene,
    })
    .expect("frame")
}

#[test]
fn builder_shares_static_geometry_and_keeps_keys() {
    let sc = scene();
    let b = FrameBuilder::new(&sc, Options::default()).expect("builder");
    let ids = b.object_ids();
    // Sorted by name from 1; the render-disabled object is absent.
    assert_eq!(
        ids,
        BTreeMap::from([
            ("Skin".to_string(), 1),
            ("mover".to_string(), 2),
            ("still".to_string(), 3),
            ("twin".to_string(), 4)
        ])
    );
    let (f1, f2) = (frame(&b, 1), frame(&b, 2));
    let get = |fs: &forma_world::film::FrameScene, n: &str| -> FrameMesh {
        fs.meshes
            .iter()
            .find(|m| m.name == n)
            .expect("mesh")
            .clone()
    };
    for n in ["still", "twin", "mover", "Skin"] {
        let (a, c) = (get(&f1, n), get(&f2, n));
        assert_eq!(
            a.topology_key, c.topology_key,
            "{n}: key changes across frames"
        );
        assert!(Arc::ptr_eq(&a.tris, &c.tris), "{n}: tris not shared");
    }
    // Same topology → same key, across objects too; different topology → different key.
    assert_eq!(
        get(&f1, "still").topology_key,
        get(&f1, "twin").topology_key
    );
    assert_ne!(
        get(&f1, "still").topology_key,
        get(&f1, "Skin").topology_key
    );
    // Static geometry is shared and not deforming; moving and skinned are rebuilt.
    let (s1, s2) = (get(&f1, "still"), get(&f2, "still"));
    assert!(!s1.deforming && Arc::ptr_eq(&s1.positions, &s2.positions));
    let (m1, m2) = (get(&f1, "mover"), get(&f2, "mover"));
    assert!(m1.deforming && !Arc::ptr_eq(&m1.positions, &m2.positions));
    // The mover follows the pulled samples: +1 m in x per frame.
    let dx = f64::from(m2.positions[0][0] - m1.positions[0][0]);
    assert!((dx - 1.0).abs() < 1e-6, "{dx}");
    assert!(get(&f1, "Skin").deforming);
    // Flat-shaded objects carry no normals; skin (smooth by default) does.
    assert!(s1.normals.is_none());
    assert!(get(&f1, "Skin").normals.is_some());
    // Untouched pose sampling: frame 9 is not sampled → mover at its pull pose, noted.
    let f9 = frame(&b, 9);
    assert!(f9
        .notes
        .iter()
        .any(|n| n.starts_with("ANIMATION_FRAME_NOT_SAMPLED:mover")));
    assert!(f9
        .notes
        .iter()
        .any(|n| n.starts_with("CHARACTER_AT_REST:Arm")));
    assert!(f1
        .notes
        .iter()
        .any(|n| n == "HIDDEN_FROM_RENDER_EXCLUDED:1"));
    // Determinism.
    let again = FrameBuilder::new(&sc, Options::default()).expect("builder");
    let g = frame(&again, 2);
    assert_eq!(g.notes, f2.notes);
    for (x, y) in g.meshes.iter().zip(&f2.meshes) {
        assert_eq!((x.object_id, &x.name), (y.object_id, &y.name));
        assert_eq!(*x.positions, *y.positions);
        assert_eq!(x.normals.as_deref(), y.normals.as_deref());
    }
    // include_hidden brings the object and the light back.
    let all = FrameBuilder::new(
        &sc,
        Options {
            include_hidden: true,
            ..Options::default()
        },
    )
    .expect("builder");
    let fa = frame(&all, 1);
    assert!(fa.meshes.iter().any(|m| m.name == "ghost"));
    assert_eq!(fa.lights.len(), 5);
}

#[test]
fn lights_follow_the_documented_formulas() {
    let sc = scene();
    let b = FrameBuilder::new(&sc, Options::default()).expect("builder");
    let fs = frame(&b, 1);
    assert_eq!(fs.lights.len(), 4, "hidden light dropped");
    let base = [10.0f32, 5.0, 2.5];
    let close = |a: [f32; 3], b: [f32; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-5);
    let z = Quat::from_rotation_x(0.3) * V3::Z;
    match &fs.lights[0] {
        Light::Sun {
            direction,
            irradiance,
            ..
        } => {
            assert!(
                close(*irradiance, base.map(|v| v * 2.0)),
                "exposure 1 doubles"
            );
            assert!(close(*direction, [z.x as f32, z.y as f32, z.z as f32]));
        }
        l => panic!("{l:?}"),
    }
    assert!(
        matches!(&fs.lights[1], Light::Point { power, radius, .. } if close(*power, base) && (*radius - 0.1).abs() < 1e-7)
    );
    assert!(
        matches!(&fs.lights[2], Light::Spot { cone, blend, .. } if (*cone - 0.8).abs() < 1e-7 && (*blend - 0.2).abs() < 1e-7)
    );
    match &fs.lights[3] {
        Light::Area {
            size,
            ellipse,
            power,
            ..
        } => {
            // DISK: size_y ignored, both axes × object scale 2; unnormalised → × π/4·d².
            assert!(*ellipse);
            assert!((size[0] - 1.0).abs() < 1e-7 && (size[1] - 1.0).abs() < 1e-7);
            let k = std::f32::consts::FRAC_PI_4;
            assert!(close(*power, base.map(|v| v * k)), "{power:?}");
        }
        l => panic!("{l:?}"),
    }
    assert!(fs
        .notes
        .iter()
        .any(|n| n.starts_with("LIGHT_UNNORMALIZED:disk")));
    assert!(fs.notes.iter().any(|n| n.starts_with("WORLD_NONE")));
}

// ---------------------------------------------------------------------------------------
// Raster against analytic ray casts
// ---------------------------------------------------------------------------------------

fn uv_sphere(c: V3, r: f64, seg: u32, rings: u32) -> FrameMesh {
    let mut p = Vec::new();
    for i in 0..=rings {
        let th = std::f64::consts::PI * f64::from(i) / f64::from(rings);
        for j in 0..seg {
            let ph = std::f64::consts::TAU * f64::from(j) / f64::from(seg);
            let v = c + V3::new(th.sin() * ph.cos(), th.sin() * ph.sin(), th.cos()) * r;
            p.push([v.x as f32, v.y as f32, v.z as f32]);
        }
    }
    let mut t = Vec::new();
    for i in 0..rings {
        for j in 0..seg {
            let a = i * seg + j;
            let b = i * seg + (j + 1) % seg;
            let (c2, d) = (a + seg, b + seg);
            t.push([a, c2, d]);
            t.push([a, d, b]);
        }
    }
    mesh_of(1, p, t)
}

fn mesh_of(id: u32, p: Vec<[f32; 3]>, t: Vec<[u32; 3]>) -> FrameMesh {
    FrameMesh {
        name: format!("m{id}"),
        object_id: id,
        positions: Arc::new(p),
        tris: Arc::new(t),
        normals: None,
        tri_material: Arc::new(vec![0]),
        topology_key: 0,
        deforming: false,
        surface: None, // film/2 (materials)
    }
}

fn box_mesh(id: u32, pose: Pose, h: V3) -> FrameMesh {
    let m = cube_mesh(1.0);
    let p = m
        .verts
        .iter()
        .map(|v| {
            let w = pose.transform_point(V3::new(v.x * h.x, v.y * h.y, v.z * h.z));
            [w.x as f32, w.y as f32, w.z as f32]
        })
        .collect();
    mesh_of(id, p, m.tris)
}

fn ray_sphere(o: V3, d: V3, c: V3, r: f64) -> Option<f64> {
    let oc = o - c;
    let b = oc.dot(d);
    let disc = b * b - (oc.length_squared() - r * r);
    (disc >= 0.0).then(|| -b - disc.sqrt())
}

fn ray_box(o: V3, d: V3, pose: Pose, h: V3) -> Option<f64> {
    let inv = pose.inverse();
    let (o, d) = (inv.transform_point(o), inv.rotation * d);
    let (mut t0, mut t1) = (f64::NEG_INFINITY, f64::INFINITY);
    for k in 0..3 {
        let (ok, dk, hk) = (o[k], d[k], h[k]);
        if dk.abs() < 1e-15 {
            if ok.abs() > hk {
                return None;
            }
            continue;
        }
        let (a, b) = ((-hk - ok) / dk, (hk - ok) / dk);
        t0 = t0.max(a.min(b));
        t1 = t1.min(a.max(b));
    }
    (t0 <= t1 && t1 > 0.0).then_some(t0)
}

/// Analytic ID/depth image by casting `cam.ray` through every pixel centre.
fn cast(cam: &FilmCamera, hit: impl Fn(V3, V3) -> Option<(u32, f64)>) -> (Vec<u32>, Vec<f64>) {
    let [w, h] = cam.resolution;
    let fwd = cam.world_from_camera.rotation * -V3::Z;
    let mut ids = vec![0; (w * h) as usize];
    let mut depth = vec![f64::INFINITY; (w * h) as usize];
    for y in 0..h {
        for x in 0..w {
            let (o, d) = cam.ray(f64::from(x) + 0.5, f64::from(y) + 0.5);
            if let Some((id, t)) = hit(o, d) {
                let i = (y * w + x) as usize;
                ids[i] = id;
                depth[i] = (d * t).dot(fwd) + (o - cam.world_from_camera.translation).dot(fwd);
            }
        }
    }
    (ids, depth)
}

fn cameras() -> Vec<FilmCamera> {
    let t = V3::new(0.0, 0.0, 0.5);
    let mut a = FilmCamera::look_at(V3::new(2.0, -3.0, 1.5), t, [200, 150]);
    a.shift = [0.04, -0.03];
    a.pixel_aspect = 1.3;
    let mut b = FilmCamera::look_at(V3::new(-2.5, -1.0, 2.5), t, [150, 200]);
    b.sensor_fit = SensorFit::Vertical;
    b.lens_mm = 35.0;
    let mut c = FilmCamera::look_at(V3::new(0.5, 3.0, 0.8), t, [180, 120]);
    c.projection = Projection::Orthographic(2.5);
    c.pixel_aspect = 0.8;
    vec![a, b, c]
}

#[test]
fn raster_sphere_matches_analytic_coverage() {
    let (c, r) = (V3::new(0.1, 0.0, 0.5), 0.6);
    let m = uv_sphere(c, r, 256, 128);
    for cam in cameras() {
        let img = rasterize_with(&cam, std::slice::from_ref(&m));
        let (ids, depth) = cast(&cam, |o, d| ray_sphere(o, d, c, r).map(|t| (1, t)));
        let n_true = ids.iter().filter(|&&v| v == 1).count();
        let n_ours = img.coverage(1);
        // The inscribed tessellation lies at most `delta` inside the sphere (two chord
        // sagittas, ≈ 90 µm here): it can only lose a thin rim, never gain, and along a ray
        // meeting the sphere at incidence θ its depth is at most `delta / cos θ` deeper.
        let delta = 2.0 * r * (1.0 - (std::f64::consts::PI / 256.0).cos());
        let w = cam.resolution[0];
        let (mut miss, mut extra, mut worst) = (0usize, 0usize, 0.0f64);
        for i in 0..ids.len() {
            match (ids[i] == 1, img.ids[i] == 1) {
                (true, false) => miss += 1,
                (false, true) => extra += 1,
                (true, true) => {
                    let (x, y) = ((i as u32 % w) as f64 + 0.5, (i as u32 / w) as f64 + 0.5);
                    let (o, d) = cam.ray(x, y);
                    let t = ray_sphere(o, d, c, r).expect("hit");
                    let cos = ((o + d * t - c) / r).dot(d).abs();
                    if cos > 0.05 {
                        let err = f64::from(img.depth[i]) - depth[i];
                        assert!(err > -1e-5, "raster in front of the true sphere: {err}");
                        worst = worst.max(err / (delta / cos + 1e-5));
                    }
                }
                _ => {}
            }
        }
        eprintln!("RASTER sphere: {n_true} px true, {miss} missed, {extra} extra, depth {worst:.3} x bound");
        assert_eq!(extra, 0, "pixels outside the true sphere");
        assert!(
            (miss as f64) < 0.002 * n_true as f64 + 2.0,
            "missed {miss} of {n_true} ({n_ours})"
        );
        assert!(worst <= 1.0, "depth error {worst} x bound");
        assert!(n_true > 3000);
    }
}

#[test]
fn raster_boxes_match_analytic_ids_and_depth() {
    let b1 = (
        Pose::from_parts(V3::new(0.0, 0.0, 0.5), Quat::from_rotation_z(0.37)),
        V3::new(0.5, 0.3, 0.4),
    );
    let b2 = (
        Pose::from_parts(
            V3::new(0.35, -0.3, 0.7),
            Quat::from_axis_angle(V3::new(1.0, 1.0, 0.0).normalize(), 0.6),
        ),
        V3::new(0.2, 0.25, 0.3),
    );
    let ms = [box_mesh(1, b1.0, b1.1), box_mesh(2, b2.0, b2.1)];
    for cam in cameras() {
        let img = rasterize_with(&cam, &ms);
        let (ids, depth) = cast(&cam, |o, d| {
            let h1 = ray_box(o, d, b1.0, b1.1).map(|t| (1, t));
            let h2 = ray_box(o, d, b2.0, b2.1).map(|t| (2, t));
            match (h1, h2) {
                (Some(a), Some(b)) => Some(if a.1 <= b.1 { a } else { b }),
                (a, b) => a.or(b),
            }
        });
        let mut wrong = 0usize;
        let mut dmax = 0.0f64;
        for i in 0..ids.len() {
            if ids[i] != img.ids[i] {
                wrong += 1;
            } else if ids[i] != 0 {
                dmax = dmax.max((f64::from(img.depth[i]) - depth[i]).abs());
            }
        }
        let covered = ids.iter().filter(|&&v| v != 0).count();
        eprintln!("RASTER boxes: {covered} px, {wrong} differ, depth max {dmax:.2e} m");
        // Flat faces are exact: only pixel centres within float noise of an edge may differ.
        assert!(wrong <= 2, "{wrong} of {covered} pixels differ");
        assert!(dmax < 1e-5, "depth {dmax}");
        assert!(covered > 2000);
    }
}
