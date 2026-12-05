//! World-Bench T7: `FilmCamera::project` against Blender, gate fixed.
//!
//! Nine small spheres at known world points, 50 seeded random cameras (lens 18–120 mm,
//! five sensor sizes, sensor fit Auto/Horizontal/Vertical, shift ±0.25, non-square
//! resolutions, pixel aspect ≠ 1 on two thirds of them, ten orthographic cameras):
//! (a) `bpy_extras.object_utils.world_to_camera_view` — gate ≤ 0.01 px (max);
//! (b) the coverage-weighted centroid of each sphere in a Workbench render — gate ≤ 0.5 px
//!     RMS. The expected centroid is the area centroid of the sphere's projected silhouette
//!     (an ellipse under perspective), computed with `FilmCamera::project` alone; the raw
//!     centre projection is reported too.
//! Blender side: `bench/world/camera/blender_camera_bench.py`. Evidence (overlay of our
//! projected crosses on Blender's renders, error histogram) goes to `FORMA_FILM_EVIDENCE`.

mod film_common;

use std::path::PathBuf;

use film_common::{evidence_dir, repo, run_py, skip};
use forma_world::film::{FilmCamera, Projection, SensorFit};
use forma_world::math::{Pose, Quat, M3, V3};
use forma_world::rng::Rng;
use serde_json::{json, Value};

const RADIUS: f64 = 0.03;
const GATE_W2CV_PX: f64 = 0.01;
const GATE_RENDER_RMS_PX: f64 = 0.5;

fn points() -> Vec<V3> {
    [
        (-0.6, -0.4, 0.6),
        (0.0, -0.5, 1.0),
        (0.6, -0.3, 1.4),
        (-0.5, 0.1, 1.2),
        (0.05, 0.0, 0.9),
        (0.55, 0.2, 0.5),
        (-0.6, 0.5, 1.5),
        (0.0, 0.6, 0.7),
        (0.6, 0.45, 1.1),
    ]
    .into_iter()
    .map(|(x, y, z)| V3::new(x, y, z))
    .collect()
}

fn look(eye: V3, target: V3, roll: f64) -> Pose {
    let fwd = (target - eye).normalize();
    let right = fwd.cross(V3::Z).normalize();
    let up = right.cross(fwd);
    let m = M3::from_cols(right, up, -fwd);
    Pose::from_parts(eye, Quat::from_mat3(&m) * Quat::from_rotation_z(roll))
}

/// Seeded camera `k`; orthographic for `k >= 40`. Shrinks the field until every sphere
/// centre is inside the frame with a margin.
fn camera(k: usize, rng: &mut Rng) -> FilmCamera {
    let sensors = [
        (36.0, 24.0),
        (23.6, 15.6),
        (36.0, 36.0),
        (17.3, 13.0),
        (36.0, 20.25),
    ];
    let fits = [SensorFit::Auto, SensorFit::Horizontal, SensorFit::Vertical];
    let centre = V3::new(0.0, 0.05, 1.0);
    let az = rng.range(0.0, std::f64::consts::TAU);
    let el = rng.range(-0.15, 1.0);
    let dist = rng.range(3.0, 6.0);
    let eye = centre + V3::new(el.cos() * az.cos(), el.cos() * az.sin(), el.sin()) * dist;
    let target = centre
        + V3::new(
            rng.range(-0.2, 0.2),
            rng.range(-0.2, 0.2),
            rng.range(-0.2, 0.2),
        );
    let roll = rng.range(-0.35, 0.35);
    let (sw, sh) = sensors[rng.next_u64() as usize % sensors.len()];
    let w = 360 + (rng.next_u64() % 540) as u32;
    let h = 240 + (rng.next_u64() % 520) as u32;
    let pa = match k % 3 {
        0 => [1.0, 1.0],
        1 => [rng.range(1.0, 2.0), 1.0],
        _ => [1.0, rng.range(1.0, 2.0)],
    };
    let mut cam = FilmCamera {
        world_from_camera: look(eye, target, roll),
        projection: if k >= 40 {
            Projection::Orthographic(rng.range(2.5, 4.0))
        } else {
            Projection::Perspective
        },
        lens_mm: rng.range(18.0, 120.0),
        sensor_width_mm: sw,
        sensor_height_mm: sh,
        sensor_fit: fits[k % 3],
        shift: [rng.range(-0.25, 0.25), rng.range(-0.25, 0.25)],
        clip: [0.1, 100.0],
        resolution: [w, h],
        pixel_aspect: pa[0] / pa[1],
    };
    // Shrink (shorter lens or larger ortho scale) until everything is framed.
    for _ in 0..200 {
        let margin = 0.06;
        let ok = points().iter().all(|p| {
            cam.project(*p).is_some_and(|(q, _)| {
                q[0] > margin * f64::from(w)
                    && q[0] < (1.0 - margin) * f64::from(w)
                    && q[1] > margin * f64::from(h)
                    && q[1] < (1.0 - margin) * f64::from(h)
            })
        });
        if ok {
            break;
        }
        match cam.projection {
            Projection::Perspective => cam.lens_mm *= 0.93,
            Projection::Orthographic(s) => cam.projection = Projection::Orthographic(s * 1.07),
        }
        cam.shift = [cam.shift[0] * 0.9, cam.shift[1] * 0.9];
    }
    // Remember the Blender pixel aspect pair through the ratio sign: x/y.
    cam
}

fn pixel_aspect_pair(pa: f64) -> [f64; 2] {
    if pa >= 1.0 {
        [pa, 1.0]
    } else {
        [1.0, 1.0 / pa]
    }
}

fn blender_params(c: &FilmCamera) -> Value {
    let m = c.world_from_camera.to_mat4();
    let r = m.transpose().to_cols_array(); // row-major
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
        "pixel_aspect": pixel_aspect_pair(c.pixel_aspect),
    })
}

/// Area centroid of the sphere's projected silhouette, from `FilmCamera::project` only.
fn silhouette_centroid(c: &FilmCamera, centre: V3, r: f64) -> [f64; 2] {
    let o = c.world_from_camera.translation;
    let (axis, plane_c, rho) = match c.projection {
        Projection::Perspective => {
            let d = (centre - o).length();
            let u = (centre - o) / d;
            (
                u,
                o + u * (d - r * r / d),
                r * (1.0 - r * r / (d * d)).sqrt(),
            )
        }
        Projection::Orthographic(_) => {
            let u = c.world_from_camera.rotation * V3::NEG_Z;
            (u, centre, r)
        }
    };
    let e1 = axis.any_orthonormal_vector();
    let e2 = axis.cross(e1);
    let n = 720;
    let pts: Vec<[f64; 2]> = (0..n)
        .map(|i| {
            let t = std::f64::consts::TAU * i as f64 / n as f64;
            let q = plane_c + (e1 * t.cos() + e2 * t.sin()) * rho;
            c.project(q).expect("in front").0
        })
        .collect();
    let (mut a, mut cx, mut cy) = (0.0, 0.0, 0.0);
    for i in 0..n {
        let (p, q) = (pts[i], pts[(i + 1) % n]);
        let cr = p[0] * q[1] - q[0] * p[1];
        a += cr;
        cx += (p[0] + q[0]) * cr;
        cy += (p[1] + q[1]) * cr;
    }
    [cx / (3.0 * a), cy / (3.0 * a)]
}

/// Largest on-screen radius of a sphere at `p`, pixels (both axes, pixel aspect included).
fn radius_px(c: &FilmCamera, p: V3) -> f64 {
    let vp = c.view_plane();
    let unit = match c.projection {
        Projection::Perspective => c.project(p).map_or(1.0, |(_, d)| d.max(1e-9)),
        Projection::Orthographic(_) => 1.0,
    };
    RADIUS / unit / vp.per_pixel[0].min(vp.per_pixel[1])
}

fn rms(v: &[f64]) -> f64 {
    (v.iter().map(|x| x * x).sum::<f64>() / v.len().max(1) as f64).sqrt()
}

#[test]
fn t7_camera_matches_blender() {
    if skip("t7_camera_matches_blender") {
        return;
    }
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("film_camera");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("dir");
    let mut rng = Rng::new(0x7_7);
    let cams: Vec<FilmCamera> = (0..50).map(|k| camera(k, &mut rng)).collect();
    let pts = points();
    let req = json!({
        "job": "measure",
        "points": pts.iter().map(|p| [p.x, p.y, p.z]).collect::<Vec<_>>(),
        "radius": RADIUS,
        "cameras": cams
            .iter()
            .map(|c| {
                let mut v = blender_params(c);
                v["window_px"] = json!(pts.iter().map(|p| 3.0 * radius_px(c, *p) + 6.0).collect::<Vec<_>>());
                v
            })
            .collect::<Vec<_>>(),
        "out_dir": dir,
        "render": true,
    });
    let rp = dir.join("measure_req.json");
    std::fs::write(&rp, serde_json::to_vec(&req).expect("json")).expect("write");
    let script = repo().join("bench/world/camera/blender_camera_bench.py");
    run_py(&script, &[&rp]);
    let m: Value = serde_json::from_slice(&std::fs::read(dir.join("measure.json")).expect("read"))
        .expect("json");

    let mut err_a = Vec::new();
    let mut err_b = Vec::new();
    let mut err_b_raw = Vec::new();
    let mut skipped = 0usize;
    let mut mean_d = [0.0f64; 2];
    let mut worst_a = (0.0, String::new());
    let mut per_kind: std::collections::BTreeMap<String, Vec<f64>> = Default::default();
    let mut overlays = Vec::new();
    for (k, c) in cams.iter().enumerate() {
        let e = &m["cameras"][k];
        let ours: Vec<[f64; 2]> = pts
            .iter()
            .map(|p| c.project(*p).expect("in front").0)
            .collect();
        for (i, p) in pts.iter().enumerate() {
            let a = &e["w2cv"][i];
            let (ax, ay) = (a[0].as_f64().expect("x"), a[1].as_f64().expect("y"));
            let d = ((ours[i][0] - ax).powi(2) + (ours[i][1] - ay).powi(2)).sqrt();
            err_a.push(d);
            if d > worst_a.0 {
                worst_a = (
                    d,
                    format!("cam {k} sphere {i}: {:?} {:?}", c.projection, c.sensor_fit),
                );
            }
            // (b) Render centroids; skip spheres smaller than 2 px or overlapping another.
            let rpx = radius_px(c, *p);
            let crowded = pts.iter().enumerate().any(|(j, q)| {
                j != i && {
                    let o = c.project(*q).expect("front").0;
                    ((o[0] - ours[i][0]).powi(2) + (o[1] - ours[i][1]).powi(2)).sqrt()
                        < 3.0 * rpx + 4.0
                }
            });
            let cent = &e["centroids"][i];
            if crowded || rpx < 2.0 || cent.is_null() {
                skipped += 1;
                continue;
            }
            let (bx, by) = (cent[0].as_f64().expect("x"), cent[1].as_f64().expect("y"));
            let want = silhouette_centroid(c, *p, RADIUS);
            let db = ((want[0] - bx).powi(2) + (want[1] - by).powi(2)).sqrt();
            mean_d[0] += bx - want[0];
            mean_d[1] += by - want[1];
            if db > 0.3 {
                eprintln!(
                    "T7 outlier cam {k} sphere {i}: err {db:.3} px (dx {:.3}, dy {:.3}), r {rpx:.1} px, {:?} {:?} pa {:.3} res {:?}",
                    bx - want[0], by - want[1], c.projection, c.sensor_fit, c.pixel_aspect, c.resolution
                );
            }
            err_b.push(db);
            err_b_raw.push(((ours[i][0] - bx).powi(2) + (ours[i][1] - by).powi(2)).sqrt());
            let kind = format!(
                "{}-{:?}-pa{}",
                if matches!(c.projection, Projection::Orthographic(_)) {
                    "ortho"
                } else {
                    "persp"
                },
                c.sensor_fit,
                if (c.pixel_aspect - 1.0).abs() < 1e-9 {
                    "1"
                } else {
                    "!=1"
                }
            );
            per_kind.entry(kind).or_default().push(db);
        }
        if k % 6 == 0 || k == 45 {
            overlays.push(json!({"render": e["render"], "ours_px": ours}));
        }
    }
    let max_a = err_a.iter().copied().fold(0.0, f64::max);
    let rms_b = rms(&err_b);
    let max_b = err_b.iter().copied().fold(0.0, f64::max);
    eprintln!(
        "T7 (a) world_to_camera_view: n={} rms {:.2e} px, max {:.2e} px (worst {})",
        err_a.len(),
        rms(&err_a),
        max_a,
        worst_a.1
    );
    eprintln!(
        "T7 (b) render centroid vs silhouette centroid: n={} rms {:.4} px, max {:.4} px; raw centre projection rms {:.4} px; {} spheres skipped (crowded or < 2 px)",
        err_b.len(), rms_b, max_b, rms(&err_b_raw), skipped
    );
    let nb = err_b.len().max(1) as f64;
    let mean_off = [mean_d[0] / nb, mean_d[1] / nb];
    eprintln!(
        "T7 (b) mean offset Blender - ours: ({:.4}, {:.4}) px",
        mean_off[0], mean_off[1]
    );
    for (k, v) in &per_kind {
        eprintln!(
            "T7 (b) {k}: n={} rms {:.4} px max {:.4} px",
            v.len(),
            rms(v),
            v.iter().copied().fold(0.0, f64::max)
        );
    }
    // Evidence.
    let ev = json!({
        "job": "evidence",
        "overlays": overlays,
        "columns": 3,
        "overlay_png": dir.join("t7_overlay.png"),
        "histogram_png": dir.join("t7_error_histogram.png"),
        "histograms": [
            {"label": "(b) render centroid error", "values": err_b, "gate_px": GATE_RENDER_RMS_PX, "max_px": 0.6},
            {"label": "(a) world_to_camera_view error", "values": err_a, "gate_px": GATE_W2CV_PX, "max_px": 0.012},
        ],
    });
    let ep = dir.join("evidence_req.json");
    std::fs::write(&ep, serde_json::to_vec(&ev).expect("json")).expect("write");
    run_py(&script, &[&ep]);
    let summary = json!({
        "cameras": cams.len(), "spheres": pts.len(), "radius_m": RADIUS,
        "a_world_to_camera_view": {"n": err_a.len(), "rms_px": rms(&err_a), "max_px": max_a, "gate_max_px": GATE_W2CV_PX},
        "b_render_centroid": {"n": err_b.len(), "rms_px": rms_b, "max_px": max_b, "gate_rms_px": GATE_RENDER_RMS_PX,
                               "raw_centre_rms_px": rms(&err_b_raw), "skipped": skipped,
                               "mean_offset_px": mean_off},
        "per_kind_rms_px": per_kind.iter().map(|(k, v)| (k.clone(), json!(rms(v)))).collect::<serde_json::Map<_, _>>(),
        "blender_version": m["blender_version"],
    });
    std::fs::write(
        dir.join("t7_results.json"),
        serde_json::to_vec_pretty(&summary).expect("json"),
    )
    .expect("write");
    if let Some(out) = evidence_dir() {
        std::fs::create_dir_all(&out).expect("evidence dir");
        for f in [
            "t7_overlay.png",
            "t7_error_histogram.png",
            "t7_error_histogram.png.txt",
            "t7_results.json",
        ] {
            std::fs::copy(dir.join(f), out.join(f)).expect("copy evidence");
        }
    }
    assert!(
        max_a <= GATE_W2CV_PX,
        "T7 (a) max {max_a} px > {GATE_W2CV_PX} ({})",
        worst_a.1
    );
    assert!(
        err_b.len() >= 300,
        "too few measurable spheres: {}",
        err_b.len()
    );
    assert!(
        rms_b <= GATE_RENDER_RMS_PX,
        "T7 (b) rms {rms_b} px > {GATE_RENDER_RMS_PX}"
    );
}
