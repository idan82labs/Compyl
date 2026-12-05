//! Built figures: deterministic bytes, measured targets within the T35 gates, a valid rig,
//! and subdivision keeping weights normalised. Needs the assets
//! (`bench/world/figures/fetch_assets.sh`).
#![cfg(feature = "figure-assets")]

use forma_figure::figure::Prep;
use forma_figure::subdiv::{subdivide, Dense};
use forma_figure::FigureSpec;

fn prep() -> Prep {
    Prep::load_default().expect("figure assets missing: run bench/world/figures/fetch_assets.sh")
}

#[test]
fn same_statement_same_bytes_and_targets_met() {
    let p = prep();
    for stmt in [
        "female age=34 height=1.68m mass=62kg seed=3",
        "male age=55 height=1.84m mass=96kg build=heavy seed=4",
        "male height=normal(1.76m,7cm) vary=1 seed=9",
    ] {
        let spec = FigureSpec::parse(stmt).expect("spec");
        let a = forma_figure::build(&p, &spec).expect("build");
        let b = forma_figure::build(&p, &spec).expect("build");
        let ja = serde_json::to_string(&forma_figure::export::exchange(&a, "x")).expect("json");
        let jb = serde_json::to_string(&forma_figure::export::exchange(&b, "x")).expect("json");
        assert_eq!(ja, jb, "{stmt}: not deterministic");
        for r in &a.solve.residuals {
            let gate = if r.name == "stature" { 0.01 } else { 0.03 };
            assert!(
                r.rel().abs() <= gate,
                "{stmt}: {} {:+.3}%",
                r.name,
                100.0 * r.rel()
            );
        }
        let d = a.defects();
        assert!(d.is_empty(), "{stmt}: {d:?}");
        assert_eq!(a.skeleton.bones.len(), 163);
    }
}

#[test]
fn subdivision_keeps_a_valid_skinned_mesh() {
    let p = prep();
    let f =
        forma_figure::build(&p, &FigureSpec::parse("female seed=1").expect("spec")).expect("build");
    let d = subdivide(&Dense::from_figure(&f), 1);
    assert_eq!(d.quads.len(), 4 * f.quads.len());
    assert_eq!(d.weights.vertices(), d.pos.len());
    for v in 0..d.pos.len() {
        let s: f64 = d.weights.of(v).map(|x| x.1).sum();
        assert!((s - 1.0).abs() < 1e-9 && d.weights.count(v) <= 8);
    }
    let v0 = forma_figure::measure::volume(&f.positions, &f.tris());
    let v1 = forma_figure::measure::volume(&d.pos, &d.tris());
    assert!((v1 - v0).abs() / v0 < 0.02, "volume {v0} -> {v1}");
}
