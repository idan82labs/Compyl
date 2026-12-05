//! T-I3 (noise falls as 1/√spp) and T-P3 (peak memory, measured in a fresh process).

mod common;

use common::{heavy, loadavg, settings};
use forma_render::{scenes, Backend, Renderer};

fn rmse(a: &[[f32; 3]], b: &[[f32; 3]]) -> f64 {
    let mut s = 0.0;
    for (x, y) in a.iter().zip(b) {
        for c in 0..3 {
            s += (f64::from(x[c]) - f64::from(y[c])).powi(2);
        }
    }
    (s / (3 * a.len()) as f64).sqrt()
}

/// Log-log slope of RMSE against a 4096-spp reference (different seed) over 4..256 spp.
fn noise_slope(scene: &forma_world::film::FrameScene) -> f64 {
    let r = Renderer::new(Backend::Cpu).expect("cpu");
    let prep = r.prepare(scene).expect("prepare");
    let reference = r
        .render(&prep, &settings(4096, 16, 777))
        .expect("reference");
    let mut pts = Vec::new();
    for spp in [4u32, 16, 64, 256] {
        let out = r.render(&prep, &settings(spp, 16, 1)).expect("render");
        let e = rmse(&out.color, &reference.color);
        println!("  {spp:4} spp: RMSE {e:.5}");
        pts.push((f64::from(spp).ln(), e.ln()));
    }
    let n = pts.len() as f64;
    let (mx, my) = (
        pts.iter().map(|p| p.0).sum::<f64>() / n,
        pts.iter().map(|p| p.1).sum::<f64>() / n,
    );
    pts.iter().map(|p| (p.0 - mx) * (p.1 - my)).sum::<f64>()
        / pts.iter().map(|p| (p.0 - mx).powi(2)).sum::<f64>()
}

#[test]
fn t_i3_noise_scaling_cornell() {
    if !heavy("T-I3 cornell") {
        return;
    }
    let slope = noise_slope(&scenes::cornell(160, 90));
    println!("T-I3 cornell 160x90: RMSE slope {slope:.3} over 4..256 spp (threshold −0.5 ± 0.05), loadavg {}", loadavg());
    assert!((slope + 0.5).abs() <= 0.05);
}

/// Known miss at the time of writing (threshold unchanged, so this fails in release builds):
/// the character scene has sun caustics through the rough gold sphere (diffuse → glossy →
/// 0.5° sun, reached by BSDF sampling with MIS, as in Cycles with reflective caustics on).
/// Their heavy-tailed variance makes the RMSE fall erratically: measured −0.70 (160×90),
/// about −0.35 (320×180), −0.42 averaged over 8 seeds. See the crate README.
#[test]
fn t_i3_noise_scaling_character() {
    if !heavy("T-I3 character") {
        return;
    }
    let slope = noise_slope(&scenes::character(160, 90, 0.0));
    println!("T-I3 character 160x90: RMSE slope {slope:.3} over 4..256 spp (threshold −0.5 ± 0.05), loadavg {}", loadavg());
    assert!((slope + 0.5).abs() <= 0.05);
}

#[test]
fn t_p3_peak_memory_character_720p() {
    if !heavy("T-P3") {
        return;
    }
    let exe = env!("CARGO_BIN_EXE_forma-render");
    let dir = std::path::PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("t_p3");
    std::fs::create_dir_all(&dir).expect("dir");
    let out = std::process::Command::new(exe)
        .args([
            "demo",
            "character",
            "--backend",
            "cpu",
            "--size",
            "1280x720",
            "--spp",
            "4",
            "--bounces",
            "8",
            "--denoise",
            "atrous",
            "--out",
        ])
        .arg(dir.join("character"))
        .output()
        .expect("run forma-render");
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let text = String::from_utf8_lossy(&out.stdout);
    let rss: f64 = text
        .split("\"peak_rss_mb\":")
        .nth(1)
        .and_then(|t| t.split([',', '}']).next())
        .and_then(|v| v.parse().ok())
        .expect("peak_rss_mb in diagnostics");
    println!("T-P3 character 1280x720 (CPU, à-trous): peak RSS {rss:.1} MB (threshold 256 MB)");
    assert!(rss <= 256.0);
}
