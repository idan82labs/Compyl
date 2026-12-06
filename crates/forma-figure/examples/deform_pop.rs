//! Deformation over a population: every standard pose on `n` sampled figures, with
//! dual-quaternion skinning alone and with the contact pass; gates from `quality.rs`
//! (|ΔV| ≤ 10 %; penetration ≤ 25 mm at elbow/knee ≥ 120°, ≤ 10 mm elsewhere; twist ≥ 85 %).
//!
//! `cargo run --release -p forma-figure --example deform_pop -- <out_dir> [n]`

use std::fmt::Write as _;
use std::fs;
use std::path::PathBuf;

use forma_figure::figure::Prep;
use forma_figure::quality::{Deformer, Method, Motion};
use forma_figure::{quality, FigureSpec};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let out = PathBuf::from(
        args.first()
            .cloned()
            .unwrap_or_else(|| "/tmp/deform".into()),
    );
    let n: u64 = args.get(1).and_then(|x| x.parse().ok()).unwrap_or(200);
    fs::create_dir_all(&out).expect("out");
    let prep = Prep::load_default().expect("assets");
    let mut csv = String::from(
        "figure,motion,method,angle_deg,dvol_pct,penetration_mm,twist_area,valid,pass\n",
    );
    // Per (method, motion, angle): samples, passes, worst penetration, worst |ΔV|.
    type Key = (String, String, i64);
    let mut agg: std::collections::BTreeMap<Key, (usize, usize, f64, f64)> = Default::default();
    let t0 = std::time::Instant::now();
    // Figures in parallel (one per thread at a time); rows sorted by figure afterwards.
    let threads = std::thread::available_parallelism()
        .map(|x| x.get())
        .unwrap_or(4) as u64;
    let rows: Vec<(u64, Vec<quality::Sample>)> = std::thread::scope(|sc| {
        let hs: Vec<_> = (0..threads)
            .map(|t| {
                let prep = &prep;
                sc.spawn(move || {
                    let mut v = Vec::new();
                    let mut i = t;
                    while i < n {
                        let stmt = format!(
                            "{} vary=1 seed={}",
                            if i % 2 == 0 { "male" } else { "female" },
                            1000 + i
                        );
                        let f = forma_figure::build(prep, &FigureSpec::parse(&stmt).expect("spec"))
                            .expect("build");
                        let dfm = Deformer::new(&f);
                        let mut s = Vec::new();
                        for m in Motion::ALL {
                            for method in [Method::Dqs, Method::Contact] {
                                s.extend(quality::measure_motion_with(&dfm, m, method));
                            }
                        }
                        v.push((i, s));
                        i += threads;
                    }
                    v
                })
            })
            .collect();
        let mut all: Vec<(u64, Vec<quality::Sample>)> = hs
            .into_iter()
            .flat_map(|h| h.join().expect("thread"))
            .collect();
        all.sort_by_key(|x| x.0);
        all
    });
    for (i, samples) in &rows {
        for x in samples {
            let _ = writeln!(
                csv,
                "{i},{},{},{:.0},{:.3},{:.2},{},{},{}",
                x.motion.code(),
                x.method.code(),
                x.angle,
                x.dvol_pct,
                x.penetration * 1e3,
                x.twist_area.map_or(String::new(), |a| format!("{a:.4}")),
                x.valid,
                x.passes()
            );
            let e = agg
                .entry((
                    x.method.code().to_string(),
                    x.motion.code().to_string(),
                    x.angle as i64,
                ))
                .or_insert((0, 0, 0.0, 0.0));
            e.0 += 1;
            e.1 += x.passes() as usize;
            e.2 = e.2.max(x.penetration);
            e.3 = e.3.max(x.dvol_pct.abs());
        }
    }
    fs::write(out.join("deformation_population.csv"), &csv).expect("csv");
    let mut md = format!("# Deformation over {n} sampled figures (left side)\n\n| method | motion | angle | figures | pass | worst penetration mm | worst abs dV % |\n|---|---|---|---|---|---|---|\n");
    let mut tot: std::collections::BTreeMap<String, (usize, usize)> = Default::default();
    for ((method, motion, angle), (k, pass, pen, dv)) in &agg {
        let _ = writeln!(
            md,
            "| {method} | {motion} | {angle}° | {k} | {pass} | {:.1} | {dv:.1} |",
            pen * 1e3
        );
        let t = tot.entry(method.clone()).or_insert((0, 0));
        t.0 += k;
        t.1 += pass;
    }
    for (m, (k, p)) in tot {
        let _ = writeln!(
            md,
            "\n{m}: {p} of {k} pose samples pass ({:.1} %).",
            100.0 * p as f64 / k as f64
        );
    }
    let _ = writeln!(
        md,
        "\nRun time {:.0} s on {threads} threads.",
        t0.elapsed().as_secs_f64()
    );
    fs::write(out.join("deformation_population.md"), &md).expect("md");
    print!("{md}");
}
