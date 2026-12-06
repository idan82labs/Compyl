//! Shape truth on dimensions the solver never sees: bideltoid breadth (standing, arms down)
//! and sitting height (hips flexed 90°, vertex to the lowest point of the buttocks and upper
//! thighs), on held-out real survey rows against each person's own values, and the body
//! ratios of sampled survey figures for the population comparison
//! (`bench/world/figures/shape_truth.py` adds the survey's distributions).
//!
//! `cargo run --release -p forma-figure --example shape_truth -- <holdout.stmts> <out_dir> [n_sampled]`
//!
//! Writes `<out>/rows.csv` (row, sex, stature, mass, biacromial, bideltoid, hip, crotch,
//! sitting) and `<out>/sampled.csv` (same columns, row = seed).

use std::fmt::Write as _;
use std::fs;
use std::path::PathBuf;

use forma_figure::figure::{Figure, Prep};
use forma_figure::math::Quat;
use forma_figure::quality::{self, Motion};
use forma_figure::segments::Segment;
use forma_figure::skin::{self, Pose};
use forma_figure::FigureSpec;

/// Sitting height: both hips flexed 90° (the right mirrored from the left), vertex of the
/// head to the lowest point of the trunk and the upper thighs.
fn sitting_height(f: &Figure) -> f64 {
    let l = quality::pose_for(f, Motion::HipFlexion, 90.0);
    let mut p = Pose::rest(f.skeleton.bones.len());
    for (i, b) in f.skeleton.bones.iter().enumerate() {
        let q = l.delta[i];
        if q.angle() > 1e-9 {
            p.delta[i] = q;
            if let Some(j) = f.skeleton.index(&b.name.replace(".L", ".R")) {
                p.delta[j] = Quat {
                    w: q.w,
                    x: q.x,
                    y: -q.y,
                    z: -q.z,
                };
            }
        }
    }
    let m = skin::matrices(&f.skeleton, &p);
    let posed = skin::dqs(&f.positions, &f.weights, &m);
    let crotch = f.anthro.crotch_height;
    let top = posed.iter().map(|q| q.z).fold(f64::NEG_INFINITY, f64::max);
    let seat = posed
        .iter()
        .enumerate()
        .filter(|(v, _)| {
            let seg = f
                .weights
                .of(*v)
                .next()
                .map(|(b, _)| f.skeleton.bones[b].segment)
                .unwrap_or(Segment::Trunk);
            matches!(seg, Segment::Trunk | Segment::ThighL | Segment::ThighR)
                && f.positions[*v].z > crotch - 0.08
        })
        .map(|(_, q)| q.z)
        .fold(f64::INFINITY, f64::min);
    top - seat
}

/// Acromial height as the survey takes it: floor to the skin top at the acromion's x (half
/// the biacromial breadth), in the coronal slab ±1.5 cm through the shoulder joint, taken on the
/// skin triangles (a vertex window can miss every shoulder vertex), mean of sides.
fn acromial_height(f: &Figure) -> f64 {
    let sole = f
        .positions
        .iter()
        .map(|q| q.z)
        .fold(f64::INFINITY, f64::min);
    let x = f.anthro.biacromial / 2.0;
    let tris = f.tris();
    let mut s = 0.0;
    for (side, sign) in [("L", 1.0), ("R", -1.0)] {
        let gh = f
            .skeleton
            .bone(&format!("upperarm01.{side}"))
            .map_or(f.positions[0], |b| b.head);
        let top = forma_figure::measure::skin_top(&f.positions, &tris, sign * x, gh.y, 0.015);
        s += top.unwrap_or(f64::NAN) - sole;
    }
    s / 2.0
}

fn line(id: u64, f: &Figure) -> String {
    let a = &f.anthro;
    format!(
        "{id},{},{:.4},{:.2},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}",
        if f.is_male() { "male" } else { "female" },
        a.stature,
        a.mass,
        a.biacromial,
        a.bideltoid,
        a.hip_breadth,
        a.crotch_height,
        sitting_height(f),
        acromial_height(f)
    )
}

fn par(jobs: &[(u64, String)], prep: &Prep) -> Vec<String> {
    let threads = std::thread::available_parallelism().map_or(4, |x| x.get());
    let mut out: Vec<(u64, String)> = std::thread::scope(|sc| {
        let hs: Vec<_> = (0..threads)
            .map(|t| {
                sc.spawn(move || {
                    let mut v = Vec::new();
                    for (id, s) in jobs.iter().skip(t).step_by(threads) {
                        match FigureSpec::parse(s)
                            .map_err(|e| e.to_string())
                            .and_then(|sp| {
                                forma_figure::build(prep, &sp).map_err(|e| e.to_string())
                            }) {
                            Ok(f) => v.push((*id, line(*id, &f))),
                            Err(e) => eprintln!("{id}: {s}: {e}"),
                        }
                    }
                    v
                })
            })
            .collect();
        hs.into_iter()
            .flat_map(|h| h.join().expect("thread"))
            .collect()
    });
    out.sort_by_key(|x| x.0);
    out.into_iter().map(|x| x.1).collect()
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let out = PathBuf::from(&a[1]);
    fs::create_dir_all(&out).expect("out");
    let n: u64 = a.get(2).and_then(|x| x.parse().ok()).unwrap_or(200);
    let prep = Prep::load_default().expect("assets");
    let head = "row,sex,stature,mass,biacromial,bideltoid,hip,crotch,sitting,acromial\n";
    let rows: Vec<(u64, String)> = fs::read_to_string(&a[0])
        .expect("stmts")
        .lines()
        .filter(|l| !l.trim().is_empty())
        .enumerate()
        .map(|(i, s)| (i as u64, s.to_string()))
        .collect();
    let mut csv = String::from(head);
    for l in par(&rows, &prep) {
        let _ = writeln!(csv, "{l}");
    }
    fs::write(out.join("rows.csv"), csv).expect("rows");
    let mut jobs = Vec::new();
    for k in 0..n {
        let sex = if k % 2 == 0 { "female" } else { "male" };
        jobs.push((5000 + k, format!("{sex} vary=1 seed={}", 5000 + k)));
    }
    let mut csv = String::from(head);
    for l in par(&jobs, &prep) {
        let _ = writeln!(csv, "{l}");
    }
    fs::write(out.join("sampled.csv"), csv).expect("sampled");
}
