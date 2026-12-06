//! Held-out real survey rows: every row of `holdout.stmts` (from
//! `bench/world/figures/fit_survey.py`: ANSUR II odd subject ids, never used to fit) is built
//! with all seven dimensions stated; per dimension the solver's residual on our own ruler,
//! with misses over the gates (stature 1 %, others 3 %). Exchange files of every k-th row go to
//! `<out>/xchg/` for the independent referee (`bench/world/figures/verify/measure_indep.py`).
//!
//! `cargo run --release -p forma-figure --example survey_rows -- <holdout.stmts> <out_dir> [k]`

use std::fmt::Write as _;
use std::fs;
use std::path::PathBuf;

use forma_figure::figure::Prep;
use forma_figure::FigureSpec;

/// Row index, statement, solver residuals, rig defects, bideltoid, extrapolated levers.
type Row = (
    usize,
    String,
    Vec<(&'static str, f64)>,
    usize,
    f64,
    Vec<String>,
);

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let stmts: Vec<String> = fs::read_to_string(&a[0])
        .expect("stmts")
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(str::to_string)
        .collect();
    let out = PathBuf::from(&a[1]);
    let every: usize = a.get(2).and_then(|x| x.parse().ok()).unwrap_or(5);
    fs::create_dir_all(out.join("xchg")).expect("out");
    let prep = Prep::load_default().expect("assets");
    let threads = std::thread::available_parallelism()
        .map(|x| x.get())
        .unwrap_or(4);
    let res: Vec<Row> = std::thread::scope(|sc| {
        let hs: Vec<_> = (0..threads)
            .map(|t| {
                let (prep, stmts, out) = (&prep, &stmts, &out);
                sc.spawn(move || {
                    let mut v = Vec::new();
                    for i in (t..stmts.len()).step_by(threads) {
                        let s = &stmts[i];
                        let f = forma_figure::build(prep, &FigureSpec::parse(s).expect("spec"))
                            .expect("build");
                        let r: Vec<(&'static str, f64)> = f
                            .solve
                            .residuals
                            .iter()
                            .map(|r| (r.name, r.rel()))
                            .collect();
                        if i % every == 0 {
                            forma_figure::export::write_exchange(
                                &out.join("xchg").join(format!("row_{i:03}.json")),
                                &f,
                                &format!("row_{i:03}"),
                            )
                            .expect("x");
                        }
                        v.push((
                            i,
                            s.clone(),
                            r,
                            f.defects().len(),
                            f.anthro.bideltoid,
                            f.solve.extrapolated.iter().map(|x| x.to_string()).collect(),
                        ));
                    }
                    v
                })
            })
            .collect();
        let mut all: Vec<_> = hs
            .into_iter()
            .flat_map(|h| h.join().expect("thread"))
            .collect();
        all.sort_by_key(|x| x.0);
        all
    });
    let names = [
        "stature",
        "mass",
        "shoulders",
        "hips",
        "legs",
        "arms",
        "feet",
    ];
    let mut md = format!("# Held-out real survey rows ({} rows, never fitted on)\n\nSolver residuals on our own ruler (|realised − requested| / requested); gates: stature 1 %, others 3 %.\n\n| dimension | median | p95 | max | over gate |\n|---|---|---|---|---|\n", res.len());
    let mut csv = String::from("row,statement,dimension,rel,defects,extrapolated\n");
    let mut misses = Vec::new();
    for n in names {
        let mut v: Vec<f64> = res
            .iter()
            .filter_map(|r| r.2.iter().find(|x| x.0 == n).map(|x| x.1.abs()))
            .collect();
        v.sort_by(f64::total_cmp);
        let gate = if n == "stature" { 0.01 } else { 0.03 };
        let over = v.iter().filter(|x| **x > gate).count();
        let q = |p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
        let _ = writeln!(
            md,
            "| {n} | {:.3} % | {:.3} % | {:.3} % | {over} |",
            100.0 * q(0.5),
            100.0 * q(0.95),
            100.0 * q(1.0)
        );
    }
    for (i, s, r, d, _, ex) in &res {
        for (n, x) in r {
            let _ = writeln!(csv, "{i},\"{s}\",{n},{x:.5},{d},{}", ex.join("+"));
            let gate = if *n == "stature" { 0.01 } else { 0.03 };
            if x.abs() > gate {
                misses.push(format!("- row {i}: {n} {:+.2} % — `{s}`", 100.0 * x));
            }
        }
    }
    let defects: usize = res.iter().map(|r| r.3).sum();
    let ext = res.iter().filter(|r| !r.5.is_empty()).count();
    let _ = writeln!(md, "\nRig defects over all rows: {defects}. Rows using extrapolated levers: {ext} of {}.\n\nMisses ({}):\n", res.len(), misses.len());
    for m in &misses {
        let _ = writeln!(md, "{m}");
    }
    fs::write(out.join("survey_rows.md"), &md).expect("md");
    fs::write(out.join("survey_rows.csv"), &csv).expect("csv");
    print!("{md}");
}
