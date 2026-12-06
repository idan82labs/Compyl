//! `FrameBuilder` against Blender on a mixed scene (`film_scene` fixture): keyed armature
//! with a skinned body, static and keyed rigid objects, a mirrored object, a collection
//! instance, hidden and collection-excluded objects, all four light kinds plus a hidden
//! light, a world background and an animated camera (vertical fit, shift, keyed lens).
//!
//! At frames 1, 12 and 24 the snapshot must agree with what Blender evaluates:
//! - the set of rendered mesh objects (instances included, hidden/excluded absent);
//! - rigid world positions (both-way nearest-vertex distance ≤ 0.01 mm) and the skinned
//!   body driven by the pulled bone samples (per vertex ≤ 0.1 mm @ 1.7 m);
//! - the scene camera: probe points through `FilmCamera::project` vs
//!   `world_to_camera_view` ≤ 0.01 px;
//! - lights (position, axis, power with exposure/temperature, cone, area size × scale,
//!   unnormalised area) and world radiance.
//!
//! Plus structural checks that need no oracle: Arc sharing of static geometry, `deforming`,
//! stable `topology_key`s, determinism across builders, material provenance, trajectory
//! overrides and their clamping.

mod film_common;

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::sync::Arc;

use film_common::{blender_job, open, pull, read_v3, skip};
use forma_world::film::{FrameScene, Light};
use forma_world::film_build::{CameraChoice, FrameBuilder, FrameInputs, Options};
use forma_world::math::{Pose, Quat, V3};
use forma_world::types::{Provenance, Trajectory};
use serde_json::{json, Value};

const RIGID_GATE_M: f64 = 1e-5;
const SKIN_GATE_M: f64 = 1e-4;
const CAMERA_GATE_PX: f64 = 0.01;

fn v3(a: [f32; 3]) -> V3 {
    V3::new(f64::from(a[0]), f64::from(a[1]), f64::from(a[2]))
}

fn jv3(v: &Value) -> V3 {
    V3::new(
        v[0].as_f64().expect("x"),
        v[1].as_f64().expect("y"),
        v[2].as_f64().expect("z"),
    )
}

fn jf(v: &Value) -> f64 {
    v.as_f64().expect("number")
}

/// Largest distance from a point of `a` to its nearest point of `b` (1 cm grid hash).
fn directed_hausdorff(a: &[V3], b: &[V3]) -> f64 {
    const CELL: f64 = 0.01;
    let key = |p: V3| {
        (
            (p.x / CELL).floor() as i64,
            (p.y / CELL).floor() as i64,
            (p.z / CELL).floor() as i64,
        )
    };
    let mut grid: HashMap<(i64, i64, i64), Vec<V3>> = HashMap::new();
    for &p in b {
        grid.entry(key(p)).or_default().push(p);
    }
    let mut worst = 0.0f64;
    for &p in a {
        let (x, y, z) = key(p);
        let mut best = f64::INFINITY;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(v) = grid.get(&(x + dx, y + dy, z + dz)) {
                        for q in v {
                            best = best.min((p - *q).length());
                        }
                    }
                }
            }
        }
        worst = worst.max(best);
    }
    worst
}

fn rel_close3(a: [f32; 3], b: [f64; 3], tol: f64) -> bool {
    a.iter()
        .zip(b)
        .all(|(&x, y)| (f64::from(x) - y).abs() <= tol * y.abs().max(1e-3))
}

fn amount(l: &Value) -> [f64; 3] {
    let k = jf(&l["energy"]) * 2f64.powf(jf(&l["exposure"]));
    let c = &l["color"];
    let t = &l["tint"];
    [0, 1, 2].map(|i| jf(&c[i]) * jf(&t[i]) * k)
}

/// Check one converted light against Blender's values; returns the largest position/axis
/// deviation.
fn check_light(name: &str, ours: &Light, l: &Value) -> f64 {
    let loc = jv3(&l["location_m"]);
    let z = jv3(&l["z_axis"]);
    let p = amount(l);
    let kind = l["type"].as_str().expect("type");
    let mut dev = 0.0f64;
    match (kind, ours) {
        (
            "SUN",
            Light::Sun {
                direction,
                irradiance,
                angle,
            },
        ) => {
            dev = dev.max((v3(*direction) - z).length());
            assert!(
                rel_close3(*irradiance, p, 1e-5),
                "{name}: {irradiance:?} vs {p:?}"
            );
            assert!(
                (f64::from(*angle) - jf(&l["angle"])).abs() < 1e-6,
                "{name} angle"
            );
        }
        (
            "POINT",
            Light::Point {
                position,
                power,
                radius,
            },
        ) => {
            dev = dev.max((v3(*position) - loc).length());
            assert!(rel_close3(*power, p, 1e-5), "{name}: {power:?} vs {p:?}");
            assert!(
                (f64::from(*radius) - jf(&l["radius_m"])).abs() < 1e-6,
                "{name} radius"
            );
        }
        (
            "SPOT",
            Light::Spot {
                pose,
                power,
                radius,
                cone,
                blend,
            },
        ) => {
            dev = dev.max((pose.translation - loc).length());
            dev = dev.max((pose.rotation * V3::Z - z).length());
            assert!(rel_close3(*power, p, 1e-5), "{name}: {power:?} vs {p:?}");
            assert!(
                (f64::from(*radius) - jf(&l["radius_m"])).abs() < 1e-6,
                "{name} radius"
            );
            assert!(
                (f64::from(*cone) - jf(&l["spot_size"])).abs() < 1e-6,
                "{name} cone"
            );
            assert!(
                (f64::from(*blend) - jf(&l["spot_blend"])).abs() < 1e-6,
                "{name} blend"
            );
        }
        (
            "AREA",
            Light::Area {
                pose,
                size,
                ellipse,
                power,
            },
        ) => {
            dev = dev.max((pose.translation - loc).length());
            dev = dev.max((pose.rotation * V3::Z - z).length());
            let shape = l["shape"].as_str().expect("shape");
            let s = &l["size_m"];
            let sc = &l["scale"];
            let sy = if matches!(shape, "RECTANGLE" | "ELLIPSE") {
                jf(&s[1])
            } else {
                jf(&s[0])
            };
            let want = [jf(&s[0]) * jf(&sc[0]).abs(), sy * jf(&sc[1]).abs()];
            for i in 0..2 {
                assert!(
                    (f64::from(size[i]) - want[i]).abs() < 1e-6,
                    "{name} size {size:?} vs {want:?}"
                );
            }
            let is_ellipse = matches!(shape, "DISK" | "ELLIPSE");
            assert_eq!(*ellipse, is_ellipse, "{name} ellipse");
            let area = want[0]
                * want[1]
                * if is_ellipse {
                    std::f64::consts::FRAC_PI_4
                } else {
                    1.0
                };
            let k = if l["normalize"].as_bool().expect("normalize") {
                1.0
            } else {
                area
            };
            let p = p.map(|x| x * k);
            assert!(rel_close3(*power, p, 1e-5), "{name}: {power:?} vs {p:?}");
        }
        (k, o) => panic!("{name}: Blender {k} vs ours {o:?}"),
    }
    dev
}

fn build(scene: &forma_world::bridge::load::LoadedScene, frame: i32) -> FrameScene {
    FrameBuilder::new(scene, Options::default())
        .expect("builder")
        .frame(FrameInputs {
            frame,
            object_poses: None,
            characters: &[],
            camera: CameraChoice::Scene,
        })
        .expect("frame")
}

#[test]
fn frame_builder_matches_blender() {
    if skip("frame_builder_matches_blender") {
        return;
    }
    let (dir, mut w) = open("frame", "frame", "film_scene");
    let scene = pull(
        &mut w,
        &dir,
        "pull",
        json!({"frames": "scene", "objects": "all", "armatures": true}),
    );
    w.shutdown().expect("shutdown");
    let frames = [1, 12, 24];
    let mut probes = Vec::new();
    for i in 0..5 {
        for j in 0..5 {
            for k in 0..3 {
                probes.push(V3::new(
                    -2.0 + f64::from(i),
                    -2.0 + f64::from(j),
                    0.8 * f64::from(k),
                ));
            }
        }
    }
    let oracle = dir.join("oracle");
    blender_job(
        &dir,
        "frames",
        &json!({
            "job": "frames",
            "blend": dir.join("film_scene.blend"),
            "bu_to_m": scene.meta.bu_to_m,
            "frames": frames,
            "probe_points_m": probes.iter().map(|p| [p.x, p.y, p.z]).collect::<Vec<_>>(),
            "out_dir": oracle,
        }),
    );
    let idx: Value =
        serde_json::from_slice(&std::fs::read(oracle.join("index.json")).expect("index"))
            .expect("json");

    let builder = FrameBuilder::new(&scene, Options::default()).expect("builder");
    let ids = builder.object_ids();
    assert!(!ids.contains_key("hidden_box") && !ids.contains_key("excluded_box"));
    let (mut rigid_max, mut skin_max, mut cam_max, mut light_max) =
        (0.0f64, 0.0f64, 0.0f64, 0.0f64);
    let mut n_probe = 0;
    let mut snaps: Vec<FrameScene> = Vec::new();
    for (fi, &f) in frames.iter().enumerate() {
        let fs = builder
            .frame(FrameInputs {
                frame: f,
                object_poses: None,
                characters: &[],
                camera: CameraChoice::Scene,
            })
            .expect("frame");
        let e = &idx["frames"][fi];
        assert_eq!(e["frame"].as_i64(), Some(i64::from(f)));
        let theirs: BTreeSet<&str> = e["objects"]
            .as_object()
            .expect("objects")
            .keys()
            .map(String::as_str)
            .collect();
        let ours: BTreeSet<&str> = fs.meshes.iter().map(|m| m.name.as_str()).collect();
        assert_eq!(ours, theirs, "rendered mesh objects at frame {f}");
        for m in &fs.meshes {
            let bp = read_v3(e["objects"][&m.name]["positions"].as_str().expect("path"));
            let op: Vec<V3> = m.positions.iter().map(|p| v3(*p)).collect();
            if m.name == "Body" {
                // Same vertex order: the shading split appends its copies after the source
                // vertices.
                assert!(op.len() >= bp.len());
                let err = bp
                    .iter()
                    .zip(&op)
                    .map(|(a, b)| (*a - *b).length())
                    .fold(0.0, f64::max);
                skin_max = skin_max.max(err);
                assert!(
                    directed_hausdorff(&op, &bp) <= SKIN_GATE_M,
                    "Body split copies"
                );
            } else {
                let err = directed_hausdorff(&op, &bp).max(directed_hausdorff(&bp, &op));
                assert!(err <= RIGID_GATE_M, "{} at frame {f}: {err} m", m.name);
                rigid_max = rigid_max.max(err);
            }
        }
        // Camera.
        let cam = &e["camera"];
        for (p, b) in probes
            .iter()
            .zip(cam["probe_px"].as_array().expect("probe_px"))
        {
            if jf(&b[2]) <= fs.camera.clip[0] {
                continue;
            }
            let (px, _) = fs.camera.project(*p).expect("in front");
            let d = ((px[0] - jf(&b[0])).powi(2) + (px[1] - jf(&b[1])).powi(2)).sqrt();
            cam_max = cam_max.max(d);
            n_probe += 1;
        }
        let lens = jf(&cam["lens"]);
        assert!((fs.camera.lens_mm - lens).abs() < 1e-9, "lens {lens}");
        // Lights: ours keep the pulled order, hidden ones dropped.
        let bl = e["lights"].as_object().expect("lights");
        let shown: Vec<&str> = scene
            .lights
            .iter()
            .filter(|l| l.visible_render)
            .map(|l| l.object.as_str())
            .collect();
        let want: BTreeSet<&str> = bl
            .iter()
            .filter(|(_, v)| v["renders"].as_bool() == Some(true))
            .map(|(k, _)| k.as_str())
            .collect();
        assert_eq!(
            shown.iter().copied().collect::<BTreeSet<_>>(),
            want,
            "lights"
        );
        assert_eq!(fs.lights.len(), shown.len());
        for (name, l) in shown.iter().zip(&fs.lights) {
            light_max = light_max.max(check_light(name, l, &bl[*name]));
        }
        let wr = &e["world_radiance"];
        for i in 0..3 {
            assert!(
                (f64::from(fs.world.radiance[i]) - jf(&wr[i])).abs() < 1e-6,
                "world"
            );
        }
        snaps.push(fs);
    }
    eprintln!(
        "FRAME vs Blender (frames 1/12/24): rigid {:.2e} m, skinned body {:.2e} m ({:.5} mm), camera {:.2e} px over {} probes, lights {:.1e}",
        rigid_max,
        skin_max,
        skin_max * 1000.0,
        cam_max,
        n_probe,
        light_max
    );
    assert!(skin_max <= SKIN_GATE_M, "skinned body {skin_max} m");
    assert!(cam_max <= CAMERA_GATE_PX, "camera {cam_max} px");
    assert!(light_max < 1e-6, "light pose {light_max}");
    assert!(n_probe >= 100);

    // Structure: sharing, deforming, topology keys.
    let by = |fs: &FrameScene| -> BTreeMap<String, usize> {
        fs.meshes
            .iter()
            .enumerate()
            .map(|(i, m)| (m.name.clone(), i))
            .collect()
    };
    let (a, b) = (&snaps[0], &snaps[1]);
    let (ia, ib) = (by(a), by(b));
    for (name, &i) in &ia {
        let (ma, mb) = (&a.meshes[i], &b.meshes[ib[name]]);
        assert_eq!(ma.topology_key, mb.topology_key, "{name} topology");
        assert_eq!(ma.object_id, mb.object_id, "{name} id");
        assert!(Arc::ptr_eq(&ma.tris, &mb.tris), "{name} tris shared");
        let moving = matches!(name.as_str(), "ball" | "Body");
        assert_eq!(ma.deforming, moving, "{name} deforming");
        assert_eq!(
            Arc::ptr_eq(&ma.positions, &mb.positions),
            !moving,
            "{name} positions shared"
        );
    }

    // Determinism: a second builder gives bit-identical snapshots and notes.
    let again = build(&scene, 12);
    assert_eq!(again.notes, b.notes);
    assert_eq!(again.meshes.len(), b.meshes.len());
    for (x, y) in again.meshes.iter().zip(&b.meshes) {
        assert_eq!(x.name, y.name);
        assert_eq!(x.object_id, y.object_id);
        assert_eq!(*x.positions, *y.positions);
        assert_eq!(x.normals.as_deref(), y.normals.as_deref());
        assert_eq!(*x.tri_material, *y.tri_material);
    }

    // Materials.
    let mat = |n: &str| {
        b.materials
            .iter()
            .position(|m| m.name == n)
            .unwrap_or_else(|| panic!("material {n}"))
    };
    let metal = &b.materials[mat("metal")];
    assert!(matches!(metal.how, Provenance::Exact), "{:?}", metal.how);
    assert_eq!(metal.metallic, 1.0);
    assert!((metal.roughness - 0.2).abs() < 1e-6);
    let glow = &b.materials[mat("shade_glow")];
    assert!(matches!(glow.how, Provenance::Exact), "{:?}", glow.how);
    assert!(rel_close3(glow.emission, [5.0, 4.0, 2.5], 1e-6));
    let panel = &b.materials[mat("panel_emit")];
    assert!(rel_close3(panel.emission, [0.4, 2.0, 0.6], 1e-6));
    assert!(
        matches!(&panel.how, Provenance::Estimated { reason } if reason.contains("EMISSION_SHADER"))
    );
    // film/2 (materials track): an image texture into Base Color is imported exactly (film/1
    // approximated it by a viewport colour, `Estimated`).
    let tex = &b.materials[mat("textured")];
    assert!(matches!(tex.how, Provenance::Exact), "{:?}", tex.how);
    assert!(tex
        .inputs
        .as_ref()
        .is_some_and(|i| i.base_color.tex().is_some()));
    assert!(!b
        .notes
        .iter()
        .any(|n| n.starts_with("MATERIAL_ESTIMATED:textured")));
    let mirrored = &b.meshes[ib["mirrored"]];
    assert_eq!(
        b.materials[mirrored.tri_material[0] as usize].name,
        "forma_default_grey"
    );
    for note in ["HIDDEN_FROM_RENDER_EXCLUDED", "LIGHT_UNNORMALIZED:disk"] {
        assert!(
            b.notes.iter().any(|n| n.starts_with(note)),
            "note {note}: {:?}",
            b.notes
        );
    }
    eprintln!("FRAME notes at 12: {:?}", b.notes);

    // Engine trajectory overrides the keyed ball (row 0 = frame 12), clamped after.
    let target = Pose::from_parts(V3::new(0.1, 0.2, 0.3), Quat::from_rotation_z(0.5));
    let traj = Trajectory {
        fps: 24.0,
        names: vec!["ball".into()],
        frames: vec![vec![target]],
        events: Vec::new(),
        how: None,
    };
    let tb = FrameBuilder::new(
        &scene,
        Options {
            trajectory_frame_start: Some(12),
            ..Options::default()
        },
    )
    .expect("builder");
    let local = &scene.object("ball").expect("ball").mesh.verts;
    for (f, clamped) in [(12, false), (13, true)] {
        let fs = tb
            .frame(FrameInputs {
                frame: f,
                object_poses: Some(&traj),
                characters: &[],
                camera: CameraChoice::Scene,
            })
            .expect("frame");
        let ball = fs.meshes.iter().find(|m| m.name == "ball").expect("ball");
        assert!(ball.deforming);
        let err = local
            .iter()
            .zip(ball.positions.iter())
            .map(|(l, p)| (target.transform_point(*l) - v3(*p)).length())
            .fold(0.0, f64::max);
        assert!(err < 1e-6, "trajectory pose {err}");
        assert_eq!(
            fs.notes
                .iter()
                .any(|n| n.starts_with("TRAJECTORY_CLAMPED:ball")),
            clamped
        );
    }
}
