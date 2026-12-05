//! Agreement with Blender Cycles (the oracle): T-U5 (camera projection), T-I1 (mean
//! luminance), T-I2 (structure), per-light-kind agreement, T-D1 (denoisers).
//!
//! Needs `FORMA_BLENDER_PY` = a Python with `bpy`; prints SKIP otherwise. Cycles renders are
//! cached by content hash under `FORMA_RENDER_CACHE` (default: cargo's tmp dir).

mod common;

use common::{blender_py, cycles_ref, heavy, loadavg, nightly, settings};
use forma_render::metrics::{compare, Agreement};
use forma_render::{scenes, Backend, Denoise, Renderer};
use forma_world::film::FrameScene;
use std::process::Command;

fn cpu() -> Renderer {
    Renderer::new(Backend::Cpu).expect("cpu")
}

fn show(a: &Agreement) -> String {
    format!(
        "lum ratio {:.4}, PSNR {:.1} dB, SSIM {:.4}",
        a.lum_ratio, a.psnr_db, a.ssim
    )
}

// ------------------------------------------------------------------------------------ T-U5

fn project_with_blender(py: &str, scene: &FrameScene, pts: &[[f64; 3]]) -> Vec<[f64; 3]> {
    let dir = common::cache_dir().join(format!("project_{}", std::process::id()));
    forma_render::export::write(scene, &dir).expect("export");
    let json: Vec<String> = pts
        .iter()
        .map(|p| format!("[{},{},{}]", p[0], p[1], p[2]))
        .collect();
    let pf = dir.join("points.json");
    std::fs::write(&pf, format!("[{}]", json.join(","))).expect("points");
    let out = Command::new(py)
        .arg(common::tool("cycles_ref.py"))
        .arg("project")
        .arg(&dir)
        .arg(&pf)
        .output()
        .expect("run cycles_ref.py project");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let _ = std::fs::remove_dir_all(&dir);
    let text = String::from_utf8_lossy(&out.stdout);
    let line = text
        .lines()
        .rfind(|l| l.starts_with("[["))
        .expect("projection output");
    let compact: String = line.chars().filter(|c| !c.is_whitespace()).collect();
    compact
        .trim_matches(|c| c == '[' || c == ']')
        .split("],[")
        .map(|t| {
            let v: Vec<f64> = t
                .split(',')
                .map(|x| x.trim().parse().expect("number"))
                .collect();
            [v[0], v[1], v[2]]
        })
        .collect()
}

#[test]
fn t_u5_camera_matches_blender_projection() {
    let Some(py) = blender_py("T-U5") else { return };
    let mut cases: Vec<(&str, FrameScene)> = vec![
        ("character perspective", scenes::character(640, 360, 0.0)),
        ("ellipse orthographic", scenes::studio("ellipse", 640, 360)),
    ];
    let mut shifted = scenes::character(360, 640, 0.0);
    shifted.camera.shift = [0.07, -0.03];
    cases.push(("portrait perspective + shift", shifted));
    for (label, scene) in cases {
        // Nine sphere centres spread over the frame at several depths.
        let cam = &scene.camera;
        let [w, h] = cam.resolution;
        let mut pts = Vec::new();
        for (k, (fx, fy)) in [
            (0.1, 0.1),
            (0.5, 0.1),
            (0.9, 0.1),
            (0.1, 0.5),
            (0.5, 0.5),
            (0.9, 0.5),
            (0.1, 0.9),
            (0.5, 0.9),
            (0.9, 0.9),
        ]
        .iter()
        .enumerate()
        {
            let (o, d) = cam.ray(fx * f64::from(w), fy * f64::from(h));
            let p = o + d * (1.5 + 0.7 * k as f64);
            pts.push([p.x, p.y, p.z]);
        }
        let blender = project_with_blender(&py, &scene, &pts);
        let mut se = 0.0;
        for (p, b) in pts.iter().zip(&blender) {
            let ([x, y], depth) = cam
                .project(forma_world::math::V3::new(p[0], p[1], p[2]))
                .expect("in front");
            se += (x - b[0]).powi(2) + (y - b[1]).powi(2);
            assert!(
                (depth - b[2]).abs() <= 1e-3 * depth.abs().max(1.0),
                "depth {depth} vs {}",
                b[2]
            );
        }
        let rms = (se / pts.len() as f64).sqrt();
        println!(
            "T-U5 {label}: RMS {rms:.4} px over 9 points vs world_to_camera_view (threshold 0.5)"
        );
        assert!(rms <= 0.5);
    }
}

// ------------------------------------------------------------------------------ T-I1 / T-I2

#[test]
fn t_i1_mean_luminance_cornell_character() {
    let Some(py) = blender_py("T-I1") else { return };
    if !heavy("T-I1") {
        return;
    }
    for (name, scene) in [
        ("cornell", scenes::cornell(640, 360)),
        ("character", scenes::character(640, 360, 0.0)),
    ] {
        let reference = cycles_ref(&py, &scene, &["--spp", "4096", "--bounces", "16"]);
        let out = common::render(&cpu(), &scene, &settings(256, 16, 1));
        let a = compare(&out.color, &reference, 640, 360);
        println!(
            "T-I1 {name} 640x360 ours 256 spp vs Cycles 4096: {} (ours {:.1}s, loadavg {})",
            show(&a),
            out.diagnostics.render_s,
            loadavg()
        );
        assert!((0.98..=1.02).contains(&a.lum_ratio));
    }
}

#[test]
fn t_i2_structure_cornell_character() {
    let Some(py) = blender_py("T-I2") else { return };
    if !nightly("T-I2") {
        return;
    }
    for (name, scene, psnr_min, ssim_min) in [
        ("cornell", scenes::cornell(640, 360), 44.0, 0.97),
        ("character", scenes::character(640, 360, 0.0), 50.0, 0.995),
    ] {
        let r4096 = cycles_ref(&py, &scene, &["--spp", "4096", "--bounces", "16"]);
        let r256 = cycles_ref(
            &py,
            &scene,
            &["--spp", "256", "--bounces", "16", "--seed", "2"],
        );
        let ours4096 = common::render(&cpu(), &scene, &settings(4096, 16, 1));
        let ours256 = common::render(&cpu(), &scene, &settings(256, 16, 3));
        let a = compare(&ours4096.color, &r4096, 640, 360);
        let o256 = compare(&ours256.color, &r4096, 640, 360);
        let c256 = compare(&r256, &r4096, 640, 360);
        println!(
            "T-I2 {name}: ours 4096 vs Cycles 4096: {} (ours {:.0}s, loadavg {}); at 256 spp ours {:.1} dB vs Cycles {:.1} dB (Δ {:+.1} dB)",
            show(&a),
            ours4096.diagnostics.render_s,
            loadavg(),
            o256.psnr_db,
            c256.psnr_db,
            o256.psnr_db - c256.psnr_db
        );
        assert!(a.psnr_db >= psnr_min && a.ssim >= ssim_min);
        assert!(o256.psnr_db >= c256.psnr_db - 1.5);
    }
}

// ------------------------------------------------------------------------- per light kind

#[test]
fn light_kinds_agree_with_cycles() {
    let Some(py) = blender_py("light kinds") else {
        return;
    };
    if !heavy("light kinds") {
        return;
    }
    let mut fails = Vec::new();
    for kind in ["sun", "point", "spot", "area", "ellipse", "world"] {
        let scene = scenes::studio(kind, 320, 180);
        let reference = cycles_ref(&py, &scene, &["--spp", "4096", "--bounces", "8"]);
        let out = common::render(&cpu(), &scene, &settings(1024, 8, 1));
        let a = compare(&out.color, &reference, 320, 180);
        println!(
            "light {kind:8} 320x180 ours 1024 spp vs Cycles 4096: {} (ours {:.1}s, loadavg {})",
            show(&a),
            out.diagnostics.render_s,
            loadavg()
        );
        if !(0.98..=1.02).contains(&a.lum_ratio) {
            fails.push(kind);
        }
    }
    assert!(fails.is_empty(), "outside [0.98, 1.02]: {fails:?}");
}

// ------------------------------------------------------------------------------------ T-D1

#[test]
fn t_d1_denoisers_improve_on_noisy() {
    let Some(py) = blender_py("T-D1") else { return };
    if !heavy("T-D1") {
        return;
    }
    for (name, scene) in [
        ("cornell", scenes::cornell(640, 360)),
        ("character", scenes::character(640, 360, 0.0)),
    ] {
        let reference = cycles_ref(&py, &scene, &["--spp", "4096", "--bounces", "16"]);
        let mut s = settings(16, 16, 1);
        s.denoise = Denoise::Atrous;
        let out = common::render(&cpu(), &scene, &s);
        let noisy = compare(
            out.color_noisy.as_deref().expect("noisy kept"),
            &reference,
            640,
            360,
        );
        let atrous = compare(&out.color, &reference, 640, 360);
        println!(
            "T-D1 {name} 16 spp: noisy {}; à-trous {} (Δ {:+.1} dB, {:.3}s)",
            show(&noisy),
            show(&atrous),
            atrous.psnr_db - noisy.psnr_db,
            out.diagnostics.denoise_s
        );
        assert!(atrous.psnr_db >= noisy.psnr_db + 2.0 && atrous.ssim >= noisy.ssim);
        if cfg!(feature = "oidn") {
            s.denoise = Denoise::Oidn;
            let o = common::render(&cpu(), &scene, &s);
            assert_eq!(o.diagnostics.denoiser, "oidn", "{:?}", o.diagnostics.notes);
            let oi = compare(&o.color, &reference, 640, 360);
            println!(
                "T-D1 {name} 16 spp: OIDN {} (Δ {:+.1} dB, {:.3}s)",
                show(&oi),
                oi.psnr_db - noisy.psnr_db,
                o.diagnostics.denoise_s
            );
            assert!(oi.psnr_db >= noisy.psnr_db + 6.0 && oi.ssim >= noisy.ssim);
        } else {
            println!("SKIP T-D1 OIDN part: built without feature `oidn`");
        }
    }
}
