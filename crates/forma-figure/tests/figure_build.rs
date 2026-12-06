//! Built figures: deterministic bytes, targets met **on the verifier's independent ruler**
//! (`bench/world/figures/verify/measure_indep.py`, run unchanged; needs `python3` with numpy),
//! a valid rig, and subdivision keeping weights normalised. Needs the assets
//! (`bench/world/figures/fetch_assets.sh`).
#![cfg(feature = "figure-assets")]

use forma_figure::figure::Prep;
use forma_figure::subdiv::{subdivide, Dense};
use forma_figure::FigureSpec;

fn prep() -> Prep {
    Prep::load_default().expect("figure assets missing: run bench/world/figures/fetch_assets.sh")
}

/// The verifier's ruler on an exported figure (keys and values of its `--json` output).
fn referee(f: &forma_figure::Figure, tag: &str) -> std::collections::BTreeMap<String, f64> {
    let dir = std::env::temp_dir().join(format!("forma_figure_build_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("temp dir");
    let file = dir.join(format!(
        "{}.json",
        tag.len() ^ tag.bytes().map(usize::from).sum::<usize>()
    ));
    forma_figure::export::write_exchange(&file, f, "x").expect("exchange");
    let script = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../bench/world/figures/verify/measure_indep.py");
    let out = std::process::Command::new("python3")
        .arg("-I")
        .arg(&script)
        .arg(&file)
        .arg("--json")
        .output()
        .expect("python3 is needed for the independent ruler");
    assert!(
        out.status.success(),
        "referee failed: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let v: serde_json::Value = serde_json::from_slice(&out.stdout).expect("referee json");
    let _ = std::fs::remove_file(&file);
    v.as_object()
        .expect("object")
        .iter()
        .filter_map(|(k, x)| x.as_f64().map(|x| (k.clone(), x)))
        .collect()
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
        // The referee measures the exported figure; its numbers are compared with what the
        // statement asked for (stated or drawn from the survey). Dimensions both rulers define
        // the same way: stature, crotch height, hip breadth, foot length; and the referee's
        // divergence volume against the engine's mass model (mass / density).
        let m = referee(&a, stmt);
        let t = &a.targets;
        for (name, got, want, gate) in [
            ("stature", m["stature"], t.stature, 0.01),
            ("crotch_height", m["crotch_height"], t.legs, 0.03),
            ("hip_breadth", m["hip_breadth"], t.hips, 0.03),
            ("foot_length", m["foot_length"], t.feet, 0.03),
            (
                "volume_div",
                m["volume_div"],
                forma_figure::measure::volume(&a.positions, &a.tris()),
                0.01,
            ),
        ] {
            let e = (got - want) / want;
            assert!(
                e.abs() <= gate,
                "{stmt}: referee {name} {got:.4} vs {want:.4} ({:+.2}%)",
                100.0 * e
            );
        }
        assert_eq!(m["open_edges"], 0.0, "{stmt}: open edges");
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
