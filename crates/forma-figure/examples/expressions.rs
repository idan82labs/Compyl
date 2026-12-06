//! Expressions through the face bones: measured mouth-corner travel, lip and lid apertures,
//! brow lift; gaze moves the eyes; every expression on 20 faces.
//!
//! `cargo run --release -p forma-figure --example expressions`

use forma_figure::face::{self, Expression};
use forma_figure::figure::Prep;
use forma_figure::{features, skin, FigureSpec};

fn main() {
    let prep = Prep::load_default().expect("assets");
    println!("| expression | mouth corner travel mm | lip landmark distance mm | lid gap (vertical) mm | brow lift mm |");
    println!("|---|---|---|---|---|");
    let mut rows: Vec<(Expression, [f64; 4], [f64; 4])> = Vec::new();
    for i in 0..20u64 {
        let stmt = format!(
            "{} vary=1 seed={}",
            if i % 2 == 0 { "male" } else { "female" },
            7000 + i
        );
        let f =
            forma_figure::build(&prep, &FigureSpec::parse(&stmt).expect("spec")).expect("build");
        for e in Expression::ALL {
            let pose = face::expression_pose(&f, &[(e, 1.0)], (0.0, 0.0));
            let mats = skin::matrices(&f.skeleton, &pose);
            let p = skin::dqs(&f.positions, &f.weights, &mats);
            let m = face::expression_metrics(&f, &p);
            match rows.iter_mut().find(|r| r.0 == e) {
                Some(r) => {
                    for (k, x) in m.iter().enumerate() {
                        r.1[k] = r.1[k].min(*x);
                        r.2[k] = r.2[k].max(*x);
                    }
                }
                None => rows.push((e, m, m)),
            }
        }
        if i == 0 {
            let eyes = features::eyes(&prep, &f, [0.3, 0.4, 0.6]).expect("eyes");
            for gaze in [(35.0, 0.0), (0.0, 25.0), (60.0, 0.0)] {
                let pose = face::expression_pose(&f, &[], gaze);
                let mats = skin::matrices(&f.skeleton, &pose);
                let p = skin::dqs(&eyes.mesh.pos, &eyes.mesh.weights, &mats);
                // Pupil centre direction (left eye) after the gaze.
                let c = f.skeleton.bone("eye.L").map(|b| b.head).unwrap_or_default();
                let pupil: Vec<_> = eyes
                    .mesh
                    .quads
                    .iter()
                    .zip(&eyes.face_material)
                    .filter(|(_, m)| **m == 3)
                    .flat_map(|(q, _)| q.iter().map(|&v| p[v as usize]))
                    .filter(|q| q.x > 0.0)
                    .collect();
                let pc = pupil
                    .iter()
                    .fold(forma_figure::math::V3::ZERO, |s, q| s + *q)
                    / pupil.len().max(1) as f64;
                let d = (pc - c).normalize_or(forma_figure::math::V3::Y);
                println!(
                    "gaze {gaze:?}: pupil direction yaw {:.1}° pitch {:.1}°",
                    d.x.atan2(-d.y).to_degrees(),
                    d.z.atan2((d.x * d.x + d.y * d.y).sqrt()).to_degrees()
                );
            }
        }
    }
    for (e, lo, hi) in rows {
        let r = |k: usize| format!("{:.1}–{:.1}", lo[k], hi[k]);
        println!(
            "| {} | {} | {} | {} | {} |",
            e.word(),
            r(0),
            r(1),
            r(2),
            r(3)
        );
    }
}
