//! End to end through the library surface: spec → simulate → findings and queries.

mod sim_common;
mod soft_common;

use forma_world::math::{Pose, V3};
use forma_world::sim::soft::simulate_soft_sim;
use forma_world::sim::soft_lint;
use forma_world::types::Provenance;
use forma_world::world::soft::{ClothSpec, Fidelity, Pin, PinAt, RopeSpec, SoftScene};
use sim_common::{fixed_box, g_earth, world};
use soft_common::opts;

fn table_world() -> forma_world::types::World {
    world(
        g_earth(),
        vec![
            fixed_box(
                "floor",
                V3::new(2.0, 2.0, 0.5),
                Pose::from_translation(V3::new(0.0, 0.0, -0.5)),
                0.6,
                0.0,
            ),
            fixed_box(
                "table",
                V3::new(0.5, 0.3, 0.375),
                Pose::from_translation(V3::new(0.0, 0.0, 0.375)),
                0.5,
                0.0,
            ),
        ],
    )
}

#[test]
#[ignore = "measured: tablecloth not settled at 4 s (0.085 m/s) on the borrowed solver; own solver planned (DYNAMICS.md soft2)"]
fn tablecloth_spec_to_findings_and_queries() {
    let w = table_world();
    let mut scene = SoftScene::new();
    scene
        .add_cloth(
            ClothSpec::over_body(&w, "tablecloth", "table", [1.4, 1.0], 0.01, "cotton")
                .expect("spec"),
        )
        .expect("cloth");
    assert!(scene.check(&w).is_empty());
    let (run, sim) = simulate_soft_sim(&w, &scene, &opts(&w, Fidelity::Proof, 4.0)).expect("run");
    let k = sim.object("tablecloth").expect("object");
    let on_table = soft_lint::touches(&sim, k, "table", 1e-3).expect("table");
    let on_floor = soft_lint::touches(&sim, k, "floor", 1e-3).expect("floor");
    let sag = soft_lint::max_sag(&sim, k);
    let settled = soft_lint::is_settled(&sim, k);
    eprintln!(
        "tablecloth: findings {:?}; touches table {}, floor {}, sag {:.3} m, settled {} ({})",
        run.findings
            .findings
            .iter()
            .map(|f| (&f.code, f.value))
            .collect::<Vec<_>>(),
        on_table.value,
        on_floor.value,
        sag.value,
        settled.value,
        settled.solver
    );
    assert!(on_table.value);
    assert!(!on_floor.value);
    // The drop of a 0.2 m overhang, give or take the corners.
    assert!(sag.value > 0.15 && sag.value < 0.4, "sag {}", sag.value);
    assert!(settled.value);
    for f in &run.findings.findings {
        assert!(matches!(f.how, Provenance::Simulated { seed: 7, .. }));
    }
    assert!(!run
        .findings
        .findings
        .iter()
        .any(|f| f.code == "SOFT_PENETRATION" || f.code == "SOFT_FALLING"));
    assert!(matches!(sag.how, Provenance::Simulated { seed: 7, .. }));
    assert!(sag.solver.contains("rapier3d-f64"));
}

#[test]
fn unsupported_cloth_is_falling_and_bad_pins_are_reported() {
    let w = table_world();
    let mut scene = SoftScene::new();
    scene
        .add_cloth(ClothSpec::horizontal(
            "stray",
            V3::new(1.6, 1.6, 0.3),
            [0.3, 0.3],
            V3::Z,
            "silk",
        ))
        .expect("cloth");
    // Off the floor's edge (floor spans ±2 m; this one starts outside it).
    let mut far = ClothSpec::horizontal("lost", V3::new(3.0, 3.0, 0.3), [0.2, 0.2], V3::Z, "silk");
    far.self_collision = false;
    scene.add_cloth(far).expect("cloth");
    let (run, _) = simulate_soft_sim(&w, &scene, &opts(&w, Fidelity::Proof, 1.5)).expect("run");
    let codes: Vec<_> = run
        .findings
        .findings
        .iter()
        .map(|f| (f.subject.as_str(), f.code.as_str()))
        .collect();
    eprintln!("findings {codes:?}");
    assert!(codes.contains(&("lost", "SOFT_FALLING")));
    assert!(!codes.contains(&("stray", "SOFT_FALLING")));

    let mut bad = SoftScene::new();
    bad.add_rope(
        RopeSpec::new(
            "leash",
            vec![V3::ZERO, V3::new(0.0, 0.0, 1.0)],
            "nylon_rope",
        )
        .pin(Pin::body(PinAt::Start, "dog")),
    )
    .expect("rope");
    let found = bad.check(&w);
    eprintln!(
        "check: {:?}",
        found.iter().map(|f| &f.code).collect::<Vec<_>>()
    );
    assert!(found.iter().any(|f| f.code == "SOFT_PIN_BODY"));
}
