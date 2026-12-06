//! Face solve over a sampled population: the five survey dimensions (target vs measured),
//! the solve's time, and how different the faces are (no two identical).
//!
//! `cargo run --release -p forma-figure --example faces -- [n]`

use forma_figure::face::{self, DIMS};
use forma_figure::figure::Prep;
use forma_figure::FigureSpec;

fn main() {
    let n: u64 = std::env::args()
        .nth(1)
        .and_then(|x| x.parse().ok())
        .unwrap_or(40);
    let prep = Prep::load_default().expect("assets");
    let mut worst = [0.0f64; 5];
    let mut sum = [0.0f64; 5];
    let mut faces: Vec<Vec<forma_figure::math::V3>> = Vec::new();
    let mut ms = Vec::new();
    let head: Vec<usize> = (0..prep.body.len())
        .filter(|&v| prep.seg[v] == forma_figure::segments::Segment::HeadNeck)
        .collect();
    for i in 0..n {
        let stmt = format!(
            "{} vary=1 seed={}",
            if i % 2 == 0 { "male" } else { "female" },
            5000 + i
        );
        let f =
            forma_figure::build(&prep, &FigureSpec::parse(&stmt).expect("spec")).expect("build");
        ms.push(f.build_ms);
        let r = &f.face;
        for k in 0..5 {
            let e = (r.got[k] - r.target[k]).abs();
            worst[k] = worst[k].max(e);
            sum[k] += e;
        }
        if i < 6 {
            println!(
                "{stmt}: target {:?} mm, got {:?} mm, solved {:?}",
                r.target.map(|x| (x * 1e4).round() / 10.0),
                r.got.map(|x| (x * 1e4).round() / 10.0),
                r.solved.map(|x| (x * 100.0).round() / 100.0)
            );
        }
        // Face shape relative to the eyes' midpoint, for the uniqueness check.
        let el = f.skeleton.bone("eye.L").map(|b| b.head).unwrap_or_default();
        let er = f.skeleton.bone("eye.R").map(|b| b.head).unwrap_or_default();
        let c = (el + er) * 0.5;
        faces.push(head.iter().map(|&v| f.positions[v] - c).collect());
    }
    println!("| dimension | mean abs error mm | max abs error mm |");
    println!("|---|---|---|");
    for k in 0..5 {
        println!(
            "| {} | {:.2} | {:.2} |",
            DIMS[k],
            sum[k] / n as f64 * 1e3,
            worst[k] * 1e3
        );
    }
    let mut min_rms = f64::INFINITY;
    for a in 0..faces.len() {
        for b in a + 1..faces.len() {
            let rms = (faces[a]
                .iter()
                .zip(&faces[b])
                .map(|(p, q)| (*p - *q).length_sq())
                .sum::<f64>()
                / faces[a].len() as f64)
                .sqrt();
            min_rms = min_rms.min(rms);
        }
    }
    ms.sort_by(f64::total_cmp);
    println!(
        "pairs {}, smallest head-shape RMS difference {:.2} mm; build median {:.0} ms p95 {:.0} ms",
        faces.len() * (faces.len() - 1) / 2,
        min_rms * 1e3,
        ms[ms.len() / 2],
        ms[(ms.len() * 95 / 100).min(ms.len() - 1)]
    );
    let _ = face::target_names;
}
