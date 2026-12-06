//! Shape plausibility referee: circumferences (chest, waist at the navel, buttock, thigh, calf,
//! neck) as z-scores against the survey's regression on sex, stature and mass.
//! (1) held-out real rows (`holdout.stmts` + `holdout.json` from `fit_survey.py`): our girth
//! vs the real person's own girth; (2) 200 sampled survey figures; (3) a grid of extremes.
//!
//! `cargo run --release -p forma-figure --example plausibility -- <holdout_dir> <out.md>`

use std::fmt::Write as _;

use forma_figure::figure::Prep;
use forma_figure::FigureSpec;

const NAMES: [&str; 6] = ["chest", "waist", "buttock", "thigh", "calf", "neck"];
const COLS: [&str; 6] = [
    "chestcircumference",
    "waistcircumference",
    "buttockcircumference",
    "thighcircumference",
    "calfcircumference",
    "neckcircumference",
];

fn par<T: Send>(items: &[String], f: &(dyn Fn(&str) -> T + Sync)) -> Vec<T> {
    let threads = std::thread::available_parallelism()
        .map(|x| x.get())
        .unwrap_or(4);
    let mut out: Vec<(usize, T)> = std::thread::scope(|sc| {
        let hs: Vec<_> = (0..threads)
            .map(|t| {
                sc.spawn(move || {
                    (t..items.len())
                        .step_by(threads)
                        .map(|i| (i, f(&items[i])))
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        hs.into_iter()
            .flat_map(|h| h.join().expect("thread"))
            .collect()
    });
    out.sort_by_key(|x| x.0);
    out.into_iter().map(|x| x.1).collect()
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let dir = std::path::PathBuf::from(&a[0]);
    let prep = Prep::load_default().expect("assets");
    let build = |s: &str| {
        forma_figure::build(&prep, &FigureSpec::parse(s).expect("spec"))
            .ok()
            .map(|f| (f.girths, f.plausibility))
    };
    let mut md = String::new();
    // (1) Held-out real people.
    let stmts: Vec<String> = std::fs::read_to_string(dir.join("holdout.stmts"))
        .expect("stmts")
        .lines()
        .filter(|l| !l.is_empty())
        .map(str::to_string)
        .collect();
    let rows: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("holdout.json")).expect("json"))
            .expect("json");
    let got = par(&stmts, &build);
    let _ = writeln!(md, "## Held-out real people ({} rows): our circumference vs the person's own\n\n| circumference | median rel. error | p05 | p95 | our |z| p95 | our |z| max |\n|---|---|---|---|---|---|", stmts.len());
    for k in 0..6 {
        let mut e = Vec::new();
        let mut z = Vec::new();
        for (i, g) in got.iter().enumerate() {
            let Some((g, pz)) = g else { continue };
            let truth = rows[i][COLS[k]].as_f64().unwrap_or(0.0);
            if truth > 0.0 {
                e.push((g[k] - truth) / truth);
            }
            z.push(pz[k].abs());
        }
        e.sort_by(f64::total_cmp);
        z.sort_by(f64::total_cmp);
        let q = |v: &[f64], p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
        let _ = writeln!(
            md,
            "| {} | {:+.1} % | {:+.1} % | {:+.1} % | {:.2} | {:.2} |",
            NAMES[k],
            100.0 * q(&e, 0.5),
            100.0 * q(&e, 0.05),
            100.0 * q(&e, 0.95),
            q(&z, 0.95),
            q(&z, 1.0)
        );
    }
    // (2) Sampled survey population.
    let pop: Vec<String> = (0..200)
        .map(|i| {
            format!(
                "{} vary=1 seed={}",
                if i % 2 == 0 { "male" } else { "female" },
                1000 + i
            )
        })
        .collect();
    let gp = par(&pop, &build);
    let _ = writeln!(md, "\n## 200 sampled survey figures (vary=1)\n\n| circumference | |z| p50 | |z| p95 | |z| max | over 3 |\n|---|---|---|---|---|");
    for (k, name) in NAMES.iter().enumerate() {
        let mut z: Vec<f64> = gp.iter().flatten().map(|x| x.1[k].abs()).collect();
        z.sort_by(f64::total_cmp);
        let q = |p: f64| z[((z.len() - 1) as f64 * p).round() as usize];
        let _ = writeln!(
            md,
            "| {} | {:.2} | {:.2} | {:.2} | {} |",
            name,
            q(0.5),
            q(0.95),
            q(1.0),
            z.iter().filter(|x| **x > 3.0).count()
        );
    }
    // (3) Extremes.
    let mut grid = Vec::new();
    for sex in ["female", "male"] {
        for h in [1.41, 1.55, 1.70, 1.85, 2.0] {
            for bmi in [15.0, 18.0, 22.0, 27.0, 32.0, 38.0, 45.0, 50.0] {
                grid.push(format!("{sex} height={h:.2}m mass={:.1}kg", bmi * h * h));
            }
        }
    }
    let gg = par(&grid, &build);
    let _ = writeln!(md, "\n## Extremes grid (both sexes, 1.41–2.00 m, BMI 15–50)\n\n| figure | worst circumference | z | all z (chest waist buttock thigh calf neck) |\n|---|---|---|---|");
    for (s, g) in grid.iter().zip(&gg) {
        match g {
            Some((_, z)) => {
                let (k, w) = z
                    .iter()
                    .enumerate()
                    .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
                    .map(|(k, w)| (k, *w))
                    .unwrap_or((0, 0.0));
                let _ = writeln!(
                    md,
                    "| {s} | {} | {w:+.2} | {} |",
                    NAMES[k],
                    z.iter()
                        .map(|x| format!("{x:+.1}"))
                        .collect::<Vec<_>>()
                        .join(" ")
                );
            }
            None => {
                let _ = writeln!(md, "| {s} | refused | – | – |");
            }
        }
    }
    std::fs::write(&a[1], &md).expect("md");
    print!("{md}");
}
