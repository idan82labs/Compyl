//! Native hair over a solved body: every style and beard, strand counts, length, build time,
//! and how many strand points end up inside the head (collision check).
//!
//! `cargo run --release -p forma-figure --example hair -- <out_dir>`

use std::fs;
use std::path::PathBuf;
use std::time::Instant;

use forma_figure::bvh::Bvh;
use forma_figure::figure::Prep;
use forma_figure::hair::{self, Beard, HairSpec, Style};
use forma_figure::FigureSpec;

fn main() {
    let out = PathBuf::from(
        std::env::args()
            .nth(1)
            .unwrap_or_else(|| "/tmp/hair".into()),
    );
    fs::create_dir_all(&out).expect("out");
    let prep = Prep::load_default().expect("assets");
    let f = forma_figure::build(
        &prep,
        &FigureSpec::parse("male age=35 height=1.78m seed=41").expect("spec"),
    )
    .expect("build");
    let body = Bvh::new(&f.positions, &f.tris());
    println!(
        "| style | beard | strands | points | length m | ms | scalp/beard points inside body | scalp visible front / side / back (ribbons ×1.2; gate ≤ 2 %) |"
    );
    println!("|---|---|---|---|---|---|---|---|");
    let mut cases: Vec<(Style, Beard)> = Style::ALL.iter().map(|s| (*s, Beard::None)).collect();
    cases.extend([
        (Style::Short, Beard::Stubble),
        (Style::Short, Beard::Short),
        (Style::Buzz, Beard::Full),
    ]);
    for (s, b) in cases {
        let mut h = HairSpec::new(s, 7);
        h.beard = b;
        let t = Instant::now();
        let hr = hair::generate(&f, &h).expect("hair");
        let ms = t.elapsed().as_secs_f64() * 1e3;
        let pts: usize = hr.strands.iter().map(|x| x.len()).sum();
        // Scalp hair and beard (groups 0, 1); brows and lashes sit at the eye openings, where
        // a parity inside test is undefined.
        let inside = hr
            .strands
            .iter()
            .zip(&hr.group)
            .filter(|(_, g)| **g <= 1)
            .flat_map(|(x, _)| x.iter().skip(1))
            .filter(|p| body.inside(**p))
            .count();
        let vis = hair::scalp_visible(&f, &hr, &h, 1.2);
        println!(
            "| {} | {} | {} | {pts} | {:.0} | {ms:.0} | {inside} ({:.2} %) | {:.1} / {:.1} / {:.1} % |",
            s.word(),
            b.word(),
            hr.strands.len(),
            hair::total_length(&hr),
            100.0 * inside as f64 / pts.max(1) as f64,
            100.0 * vis[0],
            100.0 * vis[1],
            100.0 * vis[2]
        );
        let (p, t) = hair::ribbons(&hr, 1.0);
        let q: Vec<[u32; 4]> = t.iter().map(|t| [t[0], t[1], t[2], t[2]]).collect();
        forma_figure::export::write_obj(
            &out.join(format!("hair_{}_{}.obj", s.word(), b.word())),
            &p,
            &q,
            &[],
            &[],
        )
        .expect("obj");
    }
}
