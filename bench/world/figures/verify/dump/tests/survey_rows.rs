//! Failing checks found by the verifier on the figures track (needs the figure assets:
//! `bench/world/figures/fetch_assets.sh`, `FORMA_FIGURE_ASSETS`).
//!
//! 1. Real ANSUR II rows with every target stated (not targets drawn from the track's own
//!    regression): the track's solver misses its own 3 % gate, measured with its own ruler.
//! 2. The `ask` report's bideltoid breadth is measured in the A-pose (arms away from the body):
//!    for a 1.68 m / 62 kg woman it reports ≈ 53.5 cm; ANSUR II women of 1.65–1.71 m and
//!    59–65 kg have a median of 43.4 cm (n = 76) and a maximum of 55.8 cm over all 1,986.

use forma_figure::figure::Prep;
use forma_figure::FigureSpec;

fn prep() -> Prep {
    Prep::load_default().expect("figure assets missing: run bench/world/figures/fetch_assets.sh")
}

#[test]
fn real_survey_rows_meet_the_three_percent_gate() {
    let p = prep();
    let rows = [
        // ANSUR II male, lowest mass in the file.
        "male age=25 height=1.6000m mass=39.3kg shoulders=0.3370m hips=0.2640m legs=0.7580m arms=0.2820m feet=0.2160m seed=1",
        // ANSUR II female, largest biacromial breadth.
        "female age=22 height=1.7680m mass=73.5kg shoulders=0.4220m hips=0.3340m legs=0.8980m arms=0.3230m feet=0.2720m seed=1",
        // ANSUR II female, largest crotch height.
        "female age=22 height=1.7490m mass=77.0kg shoulders=0.3730m hips=0.3800m legs=0.9470m arms=0.3600m feet=0.2760m seed=1",
    ];
    let mut misses = Vec::new();
    for s in rows {
        let f = forma_figure::build(&p, &FigureSpec::parse(s).expect("spec")).expect("build");
        for r in &f.solve.residuals {
            let gate = if r.name == "stature" { 0.01 } else { 0.03 };
            if r.rel().abs() > gate {
                misses.push(format!("{s}: {} {:+.2}%", r.name, 100.0 * r.rel()));
            }
        }
    }
    assert!(misses.is_empty(), "{misses:#?}");
}

#[test]
fn ask_bideltoid_is_a_standing_arms_down_breadth() {
    let p = prep();
    let f = forma_figure::build(&p, &FigureSpec::parse("female age=34 height=1.68m mass=62kg").expect("spec"))
        .expect("build");
    let b = f.anthro.bideltoid;
    assert!(b <= 0.499, "bideltoid {:.1} cm (ANSUR II female p95 49.9 cm, same-size median 43.4 cm)", b * 100.0);
}
