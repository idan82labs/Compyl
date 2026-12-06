//! Silhouette plausibility: chest, waist (at the navel height the survey predicts) and buttock
//! circumferences of thin, average, heavy and very heavy figures against ANSUR II regressions
//! on stature and mass (fitted on the public files; residual SD in brackets). Plausible: within
//! 2 survey SDs.
//!
//! `cargo run --release -p forma-figure --example silhouette`

use forma_figure::figure::Prep;
use forma_figure::measure::{hull_perimeter, slice};
use forma_figure::FigureSpec;

/// (intercept, stature slope, mass slope, residual SD), metres / kg.
struct Reg(f64, f64, f64, f64);
impl Reg {
    fn at(&self, s: f64, m: f64) -> f64 {
        self.0 + self.1 * s + self.2 * m
    }
}

fn main() {
    let prep = Prep::load_default().expect("assets");
    let male = [
        Reg(1.036434, -0.290944, 0.006235, 0.0323),
        Reg(1.024906, -0.435768, 0.007962, 0.0440),
        Reg(0.808411, -0.140143, 0.005346, 0.0263),
        Reg(-0.20437, 0.744771, -0.000551, 0.0207),
    ];
    let female = [
        Reg(0.990341, -0.329162, 0.007269, 0.0426),
        Reg(1.014124, -0.471719, 0.009076, 0.0485),
        Reg(0.846892, -0.178405, 0.006861, 0.0295),
        Reg(-0.223598, 0.76517, -0.000624, 0.0201),
    ];
    println!(
        "| figure | BMI | chest cm (survey ± SD) z | waist at navel cm z | buttock cm z | flags |"
    );
    println!("|---|---|---|---|---|---|");
    for stmt in [
        "male height=1.80m mass=55kg",
        "male height=1.78m mass=75kg",
        "male height=1.75m mass=105kg",
        "male height=1.75m mass=130kg",
        "male height=1.75m mass=150kg",
        "female height=1.68m mass=45kg",
        "female height=1.65m mass=62kg",
        "female height=1.62m mass=95kg",
        "female height=1.62m mass=125kg",
    ] {
        let f = forma_figure::build(&prep, &FigureSpec::parse(stmt).expect("spec")).expect("build");
        let r = if stmt.starts_with("male") {
            &male
        } else {
            &female
        };
        let (s, m) = (f.anthro.stature, f.anthro.mass);
        let tt = &prep.lm.trunk_tris;
        let girth = |z: f64| hull_perimeter(&slice(&f.positions, tt, z));
        let chest = f.anthro.chest_circ;
        let navel = r[3].at(s, m);
        let waist = girth(navel);
        let hip_z = f.anthro.hip_joint_height;
        // Buttock: the whole body's section (buttocks belong to the thigh segment), arms
        // (lateral, in the A pose) left out, widest from 6 cm below to 9 cm above the hip
        // joints.
        let all_tris = f.tris();
        let butt = |z: f64| {
            let pts: Vec<(f64, f64)> = slice(&f.positions, &all_tris, z)
                .into_iter()
                .filter(|p| p.0.abs() < 0.30)
                .collect();
            hull_perimeter(&pts)
        };
        let buttock = (0..30)
            .map(|k| butt(hip_z - 0.06 + 0.005 * k as f64))
            .fold(0.0, f64::max);
        let z = |k: usize, v: f64| (v - r[k].at(s, m)) / r[k].3;
        let zs = [z(0, chest), z(1, waist), z(2, buttock)];
        let flag = if zs.iter().all(|x| x.abs() <= 2.0) {
            "plausible".to_string()
        } else {
            format!(
                "outside 2 SD ({})",
                ["chest", "waist", "buttock"]
                    .iter()
                    .zip(zs)
                    .filter(|x| x.1.abs() > 2.0)
                    .map(|x| *x.0)
                    .collect::<Vec<_>>()
                    .join(", ")
            )
        };
        println!(
            "| {stmt} | {:.1} | {:.1} ({:.1} ± {:.1}) {:+.1} | {:.1} ({:.1}) {:+.1} | {:.1} ({:.1}) {:+.1} | {flag}{} |",
            m / (s * s),
            chest * 100.0, r[0].at(s, m) * 100.0, r[0].3 * 100.0, zs[0],
            waist * 100.0, r[1].at(s, m) * 100.0, zs[1],
            buttock * 100.0, r[2].at(s, m) * 100.0, zs[2],
            if f.solve.at_bound.is_empty() { String::new() } else { format!("; levers at bound: {}", f.solve.at_bound.join(",")) }
        );
    }
}
