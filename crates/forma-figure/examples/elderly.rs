//! Elderly standing posture: kyphosis excess, height loss, forward head, gaze, by age.
//!
//! `cargo run --release -p forma-figure --example elderly`

use forma_figure::figure::Prep;
use forma_figure::{posture, FigureSpec};

fn main() {
    let prep = Prep::load_default().expect("assets");
    println!(
        "| figure | kyphosis ° (excess) | stance height loss mm | head forward mm | gaze pitch ° |"
    );
    println!("|---|---|---|---|---|");
    for stmt in [
        "female age=30 seed=61",
        "female age=55 seed=61",
        "female age=70 seed=61",
        "female age=85 seed=61",
        "male age=30 seed=62",
        "male age=70 seed=62",
        "male age=88 seed=62",
    ] {
        let f = forma_figure::build(&prep, &FigureSpec::parse(stmt).expect("spec")).expect("build");
        let (k, dh, fwd, gaze) = posture::stance_effect(&f);
        println!(
            "| {stmt} | {:.1} ({k:+.1}) | {:.1} | {:.1} | {gaze:+.1} |",
            posture::kyphosis_deg(f.targets.age),
            dh * 1e3,
            fwd * 1e3
        );
    }
}
