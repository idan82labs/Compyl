//! Clothes evidence: fitted tights and eye proxy on one figure, body-under-cloth culling,
//! poke-through at the standard poses (dual-quaternion skinning for body and garment).
//!
//! `cargo run --release -p forma-figure --example clothes -- <out_dir>`

use std::fs;
use std::path::PathBuf;

use forma_figure::clothes;
use forma_figure::figure::Prep;
use forma_figure::quality::{self, Motion};
use forma_figure::FigureSpec;

fn main() {
    let out = PathBuf::from(
        std::env::args()
            .nth(1)
            .unwrap_or_else(|| "docs/world/evidence/figures".into()),
    );
    fs::create_dir_all(&out).expect("out");
    let prep = Prep::load_default().expect("assets");
    let f = forma_figure::build(
        &prep,
        &FigureSpec::parse("female age=34 height=1.68m mass=62kg seed=3").expect("spec"),
    )
    .expect("build");
    let t0 = std::time::Instant::now();
    let g = clothes::tights(&prep, &f).expect("tights");
    let hidden = clothes::covered(&f, &g, 0.02);
    let eyes = clothes::eyes(&prep, &f).expect("eyes");
    let ms = t0.elapsed().as_secs_f64() * 1e3;
    let nh = hidden.iter().filter(|h| **h).count();
    println!("tights: {} vertices {} quads; body quads hidden {} of {}; eyes {} vertices; fit+cull {:.0} ms", g.pos.len(), g.quads.len(), nh, f.quads.len(), eyes.pos.len(), ms);
    println!("| pose | angle | hidden skin vertices outside the garment | max outside mm |");
    println!("|---|---|---|---|");
    let rest = forma_figure::skin::Pose::rest(f.skeleton.bones.len());
    let (c, w) = clothes::poke_through(&f, &g, &hidden, &rest);
    println!("| rest | - | {c} | {:.2} |", w * 1e3);
    for m in Motion::ALL {
        for &a in m.angles() {
            let (c, w) = clothes::poke_through(&f, &g, &hidden, &quality::pose_for(&f, m, a));
            println!("| {} | {a:.0} | {c} | {:.2} |", m.code(), w * 1e3);
        }
    }
    // Exports: visible body, tights, eyes.
    let vis: Vec<[u32; 4]> = f
        .quads
        .iter()
        .zip(&hidden)
        .filter(|(_, h)| !**h)
        .map(|(q, _)| *q)
        .collect();
    forma_figure::export::write_obj(&out.join("clothed_body.obj"), &f.positions, &vis, &[], &[])
        .expect("obj");
    forma_figure::export::write_obj(&out.join("clothed_tights.obj"), &g.pos, &g.quads, &[], &[])
        .expect("obj");
    forma_figure::export::write_obj(
        &out.join("clothed_eyes.obj"),
        &eyes.pos,
        &eyes.quads,
        &[],
        &[],
    )
    .expect("obj");
}
