//! Density: Catmull–Clark levels 0–3 of one figure, timing, memory, posed validity.
//! Memory is reported twice: the bytes of the level's arrays (positions, quads, UVs, weights)
//! and the process's peak resident set so far (`VmHWM`, Linux), which includes the posed
//! copy, normals, triangles, the assets and the allocator.
use std::time::Instant;

use forma_figure::figure::Prep;
use forma_figure::quality::{self, Motion};
use forma_figure::skin;
use forma_figure::subdiv::{subdivide, Dense};
use forma_figure::FigureSpec;

/// Peak resident set of this process, MB (Linux `VmHWM`; NaN elsewhere).
fn peak_rss_mb() -> f64 {
    std::fs::read_to_string("/proc/self/status")
        .ok()
        .and_then(|s| {
            s.lines()
                .find(|l| l.starts_with("VmHWM:"))
                .and_then(|l| l.split_whitespace().nth(1)?.parse::<f64>().ok())
        })
        .map_or(f64::NAN, |kb| kb / 1e3)
}

fn main() {
    let prep = Prep::load_default().expect("assets");
    let f = forma_figure::build(
        &prep,
        &FigureSpec::parse("male age=30 height=1.80m seed=5").expect("spec"),
    )
    .expect("build");
    let base = Dense::from_figure(&f);
    let pose = quality::pose_for(&f, Motion::ElbowFlexion, 90.0);
    let mats = skin::matrices(&f.skeleton, &pose);
    for level in 0..=3 {
        let t0 = Instant::now();
        let d = subdivide(&base, level);
        let dt = t0.elapsed().as_secs_f64() * 1e3;
        let t1 = Instant::now();
        let posed = skin::dqs(&d.pos, &d.weights, &mats);
        let dp = t1.elapsed().as_secs_f64() * 1e3;
        let tris = d.tris();
        let n = skin::normals(&posed, &tris);
        let ok_n = n
            .iter()
            .all(|v| v.is_finite() && (v.length() - 1.0).abs() < 1e-6);
        let ok_b = posed.iter().all(|p| p.is_finite());
        let wmax = (0..d.weights.vertices())
            .map(|v| d.weights.count(v))
            .max()
            .unwrap_or(0);
        let wsum = (0..d.weights.vertices())
            .map(|v| (d.weights.of(v).map(|x| x.1).sum::<f64>() - 1.0).abs())
            .fold(0.0, f64::max);
        println!(
            "| {level} | {} | {} | {:.0} | {:.1} | {:.1} | {:.0} | {} | {} | {wmax} | {wsum:.1e} | {:.4} |",
            d.pos.len(),
            d.triangles(),
            dt,
            dp,
            d.bytes() as f64 / 1e6,
            peak_rss_mb(),
            ok_b,
            ok_n,
            forma_figure::measure::volume(&d.pos, &tris) * 1e3
        );
    }
}
