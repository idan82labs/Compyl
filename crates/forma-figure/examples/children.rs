//! Children 1–17 y: stature and mass against the CDC 2000 medians, rig defects, build time.
//!
//! `cargo run --release -p forma-figure --example children`

use forma_figure::figure::Prep;
use forma_figure::FigureSpec;

fn main() {
    let prep = Prep::load_default().expect("assets");
    let g = prep
        .growth
        .as_ref()
        .expect("growth charts: run bench/world/figures/fetch_assets.sh");
    println!("| age y | sex | stature m (CDC median) | mass kg (CDC median) | worst solved residual | defects | ms |");
    println!("|---|---|---|---|---|---|---|");
    let mut worst = 0.0f64;
    for age in [1u32, 2, 3, 5, 7, 9, 11, 13, 15, 17] {
        for sex in ["female", "male"] {
            let f = forma_figure::build(
                &prep,
                &FigureSpec::parse(&format!("{sex} age={age}")).expect("spec"),
            )
            .expect("build");
            let male = sex == "male";
            let (hs, ms) = (
                g.stature(male, age as f64, 0.0).unwrap_or(0.0),
                g.weight(male, age as f64, 0.0).unwrap_or(0.0),
            );
            let w = f
                .solve
                .residuals
                .iter()
                .map(|r| (r.name, r.rel()))
                .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
                .unwrap_or(("-", 0.0));
            worst = worst.max(w.1.abs());
            println!(
                "| {age} | {sex} | {:.3} ({hs:.3}) | {:.1} ({ms:.1}) | {} {:+.2} % | {} | {:.0} |",
                f.anthro.stature,
                f.anthro.mass,
                w.0,
                100.0 * w.1,
                f.defects().len(),
                f.build_ms
            );
        }
    }
    println!("worst solved residual {:.2} %", 100.0 * worst);
}
