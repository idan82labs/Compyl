//! Silhouette proof: the snapshot's skinned character, rasterised by `film_build::raster`
//! through `FilmCamera`, against Blender's own render of the same pose (Workbench, flat
//! colour, transparent film; mask = alpha ≥ 50 %). 10 poses × 5 cameras (perspective with
//! shift and pixel aspect ≠ 1, vertical fit, orthographic). Gate: IoU ≥ 0.98 per image
//! (the plan's T7 asks ≥ 0.9). Difference images go to `FORMA_FILM_EVIDENCE`.

mod film_common;

use std::time::Instant;

use film_common::{blender_job, character, evidence_dir, open, pose_json, pull, skip, test_poses};
use forma_world::film::{FilmCamera, Projection, SensorFit};
use forma_world::film_build::raster::rasterize_with;
use forma_world::film_build::{CameraChoice, FrameBuilder, FrameInputs, Options};
use forma_world::math::{Pose, Quat, M3, V3};
use serde_json::json;

const GATE_IOU: f64 = 0.98;

fn look(eye: V3, target: V3) -> Pose {
    let fwd = (target - eye).normalize();
    let right = fwd.cross(V3::Z).normalize();
    let up = right.cross(fwd);
    Pose::from_parts(eye, Quat::from_mat3(&M3::from_cols(right, up, -fwd)))
}

fn cameras() -> Vec<FilmCamera> {
    let t = V3::new(0.3, -0.1, 0.9);
    let mut a = FilmCamera::look_at(V3::new(4.0, -4.5, 1.6), t, [480, 360]);
    a.lens_mm = 40.0;
    a.shift = [0.05, -0.03];
    let mut b = FilmCamera::look_at(V3::new(-4.5, -2.0, 2.8), t, [320, 480]);
    b.lens_mm = 35.0;
    b.sensor_fit = SensorFit::Vertical;
    let mut c = FilmCamera::look_at(V3::new(0.5, 5.0, 1.0), t, [512, 288]);
    c.lens_mm = 32.0;
    c.pixel_aspect = 1.25;
    c.shift = [-0.04, 0.06];
    let mut d = FilmCamera::look_at(V3::new(3.0, 1.0, 5.5), t, [400, 400]);
    d.lens_mm = 28.0;
    d.sensor_fit = SensorFit::Horizontal;
    let mut e = FilmCamera::look_at(V3::new(-3.0, -5.0, 1.2), t, [480, 320]);
    e.projection = Projection::Orthographic(3.4);
    e.pixel_aspect = 0.8;
    for cam in [&mut a, &mut b, &mut c, &mut d, &mut e] {
        cam.world_from_camera = look(cam.world_from_camera.translation, t);
        cam.clip = [0.1, 100.0];
    }
    vec![a, b, c, d, e]
}

fn blender_cam(c: &FilmCamera) -> serde_json::Value {
    let r = c.world_from_camera.to_mat4().transpose().to_cols_array();
    let pa = if c.pixel_aspect >= 1.0 {
        [c.pixel_aspect, 1.0]
    } else {
        [1.0, 1.0 / c.pixel_aspect]
    };
    json!({
        "matrix_world": r,
        "type": match c.projection { Projection::Perspective => "PERSP", Projection::Orthographic(_) => "ORTHO" },
        "lens_mm": c.lens_mm,
        "sensor_mm": [c.sensor_width_mm, c.sensor_height_mm],
        "fit": match c.sensor_fit { SensorFit::Auto => "AUTO", SensorFit::Horizontal => "HORIZONTAL", SensorFit::Vertical => "VERTICAL" },
        "shift": c.shift,
        "clip_m": c.clip,
        "ortho_scale_m": match c.projection { Projection::Orthographic(s) => s, Projection::Perspective => 0.0 },
        "resolution": c.resolution,
        "pixel_aspect": pa,
    })
}

#[test]
fn silhouette_iou_matches_blender() {
    if skip("silhouette_iou_matches_blender") {
        return;
    }
    let (dir, mut w) = open("sil", "silhouette", "film_smooth");
    let scene = pull(
        &mut w,
        &dir,
        "pull",
        json!({"frames": "current", "objects": "none"}),
    );
    w.shutdown().expect("shutdown");
    let ch = character(&scene, "Armature");
    let mut poses = test_poses(&ch, 42);
    let p43 = test_poses(&ch, 43);
    poses.extend([p43[1].clone(), p43[3].clone(), p43[4].clone()]);
    poses.push(test_poses(&ch, 44)[3].clone());
    assert_eq!(poses.len(), 10);
    let cams = cameras();
    let extra = &scene.rig_extras[0];
    for aa in ["OFF", "8"] {
        let out = dir.join(format!("eval_{aa}"));
        let req = json!({
            "job": "poses",
            "blend": dir.join("film_smooth.blend"),
            "armature": "Armature",
            "meshes": ["Body"],
            "bu_to_m": scene.meta.bu_to_m,
            "armature_unit_m": extra.armature_unit_m,
            "bone_order": scene.rigs[0].bones.iter().map(|b| b.name.clone()).collect::<Vec<_>>(),
            "poses": poses.iter().map(|p| pose_json(&ch, p)).collect::<Vec<_>>(),
            "cameras": cams.iter().map(blender_cam).collect::<Vec<_>>(),
            "aa": aa,
            "out_dir": out,
        });
        blender_job(&dir, &format!("poses_{aa}"), &req);
    }
    let builder = FrameBuilder::new(&scene, Options::default()).expect("builder");
    let body_id = builder.object_ids()["Body"];
    let mut ious = Vec::new();
    let mut ious_aa = Vec::new();
    let mut pairs = Vec::new();
    let mut raster_ms = Vec::new();
    for (i, pf) in poses.iter().enumerate() {
        for (j, cam) in cams.iter().enumerate() {
            let fs = builder
                .frame(FrameInputs {
                    frame: 1,
                    object_poses: None,
                    characters: &[(&ch, pf)],
                    camera: CameraChoice::Explicit(cam.clone()),
                })
                .expect("frame");
            let body: Vec<_> = fs
                .meshes
                .iter()
                .filter(|m| m.object_id == body_id)
                .cloned()
                .collect();
            let t0 = Instant::now();
            let img = rasterize_with(&fs.camera, &body);
            raster_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
            let ours = img.mask(body_id);
            for (aa, store) in [("OFF", &mut ious), ("8", &mut ious_aa)] {
                let a = std::fs::read(
                    dir.join(format!("eval_{aa}"))
                        .join(format!("p{i}_c{j}.alpha")),
                )
                .expect("alpha");
                assert_eq!(a.len(), ours.len(), "image size");
                let (mut inter, mut uni) = (0usize, 0usize);
                for (&b, &o) in a.iter().zip(&ours) {
                    let b = b >= 128;
                    inter += usize::from(b && o);
                    uni += usize::from(b || o);
                }
                let iou = if uni == 0 {
                    1.0
                } else {
                    inter as f64 / uni as f64
                };
                store.push((iou, i, j, uni));
            }
            let mp = dir.join(format!("ours_p{i}_c{j}.u8"));
            std::fs::write(&mp, ours.iter().map(|&b| u8::from(b)).collect::<Vec<_>>())
                .expect("write mask");
            pairs.push(json!({
                "blender": dir.join("eval_OFF").join(format!("p{i}_c{j}.alpha")),
                "ours": mp,
                "w": cam.resolution[0], "h": cam.resolution[1],
                "png": dir.join(format!("diff_p{i}_c{j}.png")),
            }));
        }
    }
    let stats = |v: &[(f64, usize, usize, usize)]| {
        let min = v.iter().map(|x| x.0).fold(1.0, f64::min);
        let mean = v.iter().map(|x| x.0).sum::<f64>() / v.len() as f64;
        (min, mean)
    };
    let (min, mean) = stats(&ious);
    let (min_aa, mean_aa) = stats(&ious_aa);
    let worst = ious
        .iter()
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .expect("some");
    eprintln!(
        "SILHOUETTE IoU (Blender AA off, pixel-centre samples): min {min:.5} mean {mean:.5} over {} images (worst pose {} cam {}, {} px union)",
        ious.len(), worst.1, worst.2, worst.3
    );
    eprintln!("SILHOUETTE IoU (Blender 8x AA, alpha >= 0.5): min {min_aa:.5} mean {mean_aa:.5}");
    raster_ms.sort_by(f64::total_cmp);
    eprintln!(
        "TIMING raster {} tris: median {:.2} ms per frame ({} build)",
        scene.skinned[0].tris.len(),
        raster_ms[raster_ms.len() / 2],
        if cfg!(debug_assertions) {
            "debug"
        } else {
            "release"
        }
    );
    blender_job(&dir, "diff", &json!({"job": "diff", "pairs": pairs}));
    if let Some(out) = evidence_dir() {
        std::fs::create_dir_all(&out).expect("evidence");
        // The worst image and a spread of others.
        let mut pick: Vec<(usize, usize)> = vec![(worst.1, worst.2)];
        for (i, j) in [(2, 0), (5, 1), (3, 2), (4, 3), (8, 4)] {
            if !pick.contains(&(i, j)) {
                pick.push((i, j));
            }
        }
        for (i, j) in pick {
            std::fs::copy(
                dir.join(format!("diff_p{i}_c{j}.png")),
                out.join(format!("silhouette_diff_p{i}_c{j}.png")),
            )
            .expect("copy");
        }
        let rows: Vec<_> = ious
            .iter()
            .zip(&ious_aa)
            .map(|(a, b)| json!({"pose": a.1, "camera": a.2, "iou_aa_off": a.0, "iou_aa8": b.0, "union_px": a.3}))
            .collect();
        std::fs::write(
            out.join("silhouette_results.json"),
            serde_json::to_vec_pretty(&json!({"gate": GATE_IOU, "min": min, "mean": mean, "min_aa8": min_aa, "mean_aa8": mean_aa, "images": rows})).expect("json"),
        )
        .expect("write");
    }
    assert!(
        min >= GATE_IOU,
        "silhouette IoU {min} < {GATE_IOU} (pose {} cam {})",
        worst.1,
        worst.2
    );
}
