//! Grasps: cylinder, box and sphere in both hands of several figures; penetration (gate
//! ≤ 2 mm), chains in contact, contacts, solve time.
//!
//! `cargo run --release -p forma-figure --example grasp`

use forma_figure::figure::Prep;
use forma_figure::grasp::{self, Shape};
use forma_figure::FigureSpec;

fn main() {
    let prep = Prep::load_default().expect("assets");
    let shapes = [
        (
            "cylinder r20 mm (handle)",
            Shape::Cylinder {
                radius: 0.02,
                length: 0.14,
            },
        ),
        (
            "cylinder r35 mm (bottle)",
            Shape::Cylinder {
                radius: 0.035,
                length: 0.22,
            },
        ),
        (
            "box 60x30x100 mm",
            Shape::Box {
                half: [0.03, 0.05, 0.015],
            },
        ),
        ("sphere r40 mm", Shape::Sphere { radius: 0.04 }),
    ];
    println!(
        "| figure | hand | object | penetration mm | chains touching (T I M R L) | contacts | ms |"
    );
    println!("|---|---|---|---|---|---|---|");
    let mut worst = 0.0f64;
    for stmt in [
        "female age=30 height=1.60m seed=51",
        "male age=40 height=1.85m seed=52",
        "male age=55 mass=105kg seed=53",
    ] {
        let f = forma_figure::build(&prep, &FigureSpec::parse(stmt).expect("spec")).expect("build");
        for side in ["L", "R"] {
            for (name, s) in shapes {
                let t = std::time::Instant::now();
                let g = grasp::grasp(&f, s, side).expect("grasp");
                let ms = t.elapsed().as_secs_f64() * 1e3;
                worst = worst.max(g.penetration);
                let tch: String = g
                    .touching
                    .iter()
                    .map(|x| if *x { 'x' } else { '.' })
                    .collect();
                println!(
                    "| {stmt} | {side} | {name} | {:.2} | {tch} | {} | {ms:.0} |",
                    g.penetration * 1e3,
                    g.contacts.len()
                );
            }
        }
    }
    println!("worst penetration {:.2} mm (gate 2 mm)", worst * 1e3);
}
