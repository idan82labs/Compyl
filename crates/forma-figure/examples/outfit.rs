//! Garments on bodies: generated outfits, mass, layering, and poke-through at the standard
//! poses with contact-aware skinning (body and garments rebuilt per pose).
//!
//! `cargo run --release -p forma-figure --example outfit -- <out_dir>`

use std::fs;
use std::path::PathBuf;

use forma_figure::bvh::Bvh;
use forma_figure::figure::Prep;
use forma_figure::garment::{self, Kind};
use forma_figure::quality::{self, Deformer, Method, Motion};
use forma_figure::{skin, FigureSpec};

fn main() {
    let out = PathBuf::from(
        std::env::args()
            .nth(1)
            .unwrap_or_else(|| "/tmp/outfit".into()),
    );
    fs::create_dir_all(&out).expect("out");
    let prep = Prep::load_default().expect("assets");
    let bodies = [
        ("slim", "female age=28 height=1.70m build=slim seed=31"),
        ("average", "male age=40 height=1.78m seed=32"),
        ("heavy", "male age=50 height=1.74m mass=112kg seed=33"),
    ];
    let outfits: [(&str, &[Kind]); 4] = [
        (
            "casual",
            &[
                Kind::Underwear,
                Kind::Socks,
                Kind::TShirt,
                Kind::Jeans,
                Kind::Sneakers,
            ],
        ),
        (
            "office",
            &[
                Kind::Underwear,
                Kind::Socks,
                Kind::Shirt,
                Kind::Trousers,
                Kind::Jacket,
                Kind::Shoes,
            ],
        ),
        ("dress", &[Kind::Underwear, Kind::Dress, Kind::Shoes]),
        (
            "summer",
            &[
                Kind::Underwear,
                Kind::TShirt,
                Kind::Shorts,
                Kind::Skirt,
                Kind::Sneakers,
            ],
        ),
    ];
    println!("| body | outfit | garments (mass g) | hidden skin quads | poses | worst poke mm (pose) | poke > 3 mm | deepest hollow mm (garment; gate 3) |");
    println!("|---|---|---|---|---|---|---|---|");
    for (bn, stmt) in bodies {
        let f = forma_figure::build(&prep, &FigureSpec::parse(stmt).expect("spec")).expect("build");
        let dfm = Deformer::new(&f);
        for (on, kinds) in outfits {
            let t0 = std::time::Instant::now();
            let worn = garment::dress(&f, kinds).expect("dress");
            let dress_ms = t0.elapsed().as_secs_f64() * 1e3;
            let mut hidden = vec![false; f.positions.len()];
            let mut hq = 0;
            for w in &worn {
                for &q in &w.drape.hides {
                    hq += 1;
                    for &v in &f.quads[q as usize] {
                        hidden[v as usize] = true;
                    }
                }
            }
            let mut worst = (0.0f64, String::new());
            let mut over = 0;
            let mut poses = 0;
            for m in Motion::ALL {
                for &a in m.angles() {
                    poses += 1;
                    let pose = quality::pose_for(&f, m, a);
                    let centre = quality::centre_of(&f, m);
                    let sp = dfm.deform(&pose, Method::Contact, centre);
                    let sn = garment::smooth_normals(&sp, &dfm.tris, &dfm.nb);
                    let mats = skin::matrices(&f.skeleton, &pose);
                    let body = Bvh::new(&sp, &dfm.tris);
                    let gs: Vec<(Vec<_>, Vec<[u32; 3]>)> = worn
                        .iter()
                        .map(|w| (garment::pose(w, &mats, &sp, &sn, &body), w.mesh.tris()))
                        .collect();
                    let (c, d) = garment::poke(&sp, &dfm.tris, &sn, &hidden, &gs);
                    if d > 0.003 {
                        over += 1;
                    }
                    if d > worst.0 {
                        worst = (d, format!("{} {a:.0}°, {c} vertices", m.code()));
                    }
                }
            }
            let list: Vec<String> = worn
                .iter()
                .map(|w| format!("{} {:.0}", w.mesh.name, w.drape.mass * 1e3))
                .collect();
            let hollow = worn
                .iter()
                .map(|w| (garment::hollow_depth(&f, w), w.mesh.name.clone()))
                .fold(
                    (0.0f64, String::new()),
                    |a, b| if b.0 > a.0 { b } else { a },
                );
            println!(
                "| {bn} | {on} | {} | {hq} | {poses} | {:.1} ({}) | {over} | {:.1} ({}) | dress {dress_ms:.0} ms",
                list.join(", "),
                worst.0 * 1e3,
                if worst.1.is_empty() { "-".into() } else { worst.1.clone() },
                hollow.0 * 1e3,
                hollow.1
            );
            for w in &worn {
                forma_figure::export::write_obj(
                    &out.join(format!("{bn}_{on}_{}.obj", w.mesh.name)),
                    &w.mesh.pos,
                    &w.mesh.quads,
                    &[],
                    &[],
                )
                .expect("obj");
            }
            let vis: Vec<[u32; 4]> = f
                .quads
                .iter()
                .enumerate()
                .filter(|(qi, _)| !worn.iter().any(|w| w.drape.hides.contains(&(*qi as u32))))
                .map(|(_, q)| *q)
                .collect();
            forma_figure::export::write_obj(
                &out.join(format!("{bn}_{on}_body.obj")),
                &f.positions,
                &vis,
                &[],
                &[],
            )
            .expect("obj");
        }
    }
}
