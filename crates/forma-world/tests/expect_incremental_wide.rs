//! The incremental gate at width: the verifier's harness (`expect_verify_incremental.rs`:
//! 30 claim templates incl. selectors and frozen claims, 18 edit kinds incl. renames of
//! things, rooms and apartments, re-parenting, roles, library parts, whole rooms) run over
//! several houses and seeds until `EXPECT_WIDE_EDITS` edits have been applied (default 2,000;
//! the recorded run uses 10,000 in release). After every edit each expectation is compared
//! with the engine's from-scratch evaluation and with a fresh session that re-states every
//! claim from its text (the independent reference); every truth change must be in the reply.

#[path = "expect_verify_incremental.rs"]
mod verify;

/// The verifier's claim templates (copied: its constant is private to its test file).
const TEMPLATES: [&str; 30] = [
    "{A}/kitchen has 3 stools",
    "{A}/living/book_* on {A}/living/wall_shelf",
    "{A}/living/wall_shelf supports {A}/living/book_2",
    "{A}/living/chair_* clear",
    "{A}/living/chair_1 clear of {A}/living/table",
    "gap {A}/living/chair_1 to {A}/living/table >= 0.1m",
    "{A}/living/sofa gap >= 0.02m",
    "{A}/living/vase stable under 1kg",
    "{A}/bedroom/lamp_l same as {A}/bedroom/lamp_r",
    "{A}/living/sofa fits through {A}/living/door",
    "{A}/kitchen/fridge mass <= 8000kg",
    "{A}/kitchen/stool_* mass <= 30kg",
    "{A}/living unchanged",
    "{A}/kitchen/jar_* spaced 0.4m",
    "{A}/kitchen/jar_1 on {A}/kitchen/counter",
    "{CAM} sees {A}/living/sofa >= 1%",
    "{ACT} can reach {A}/kitchen/jar_3 arm=0.8m",
    "{A}/bedroom/nightstand_l coaxial {A}/bedroom/lamp_l within 1mm",
    "{A}/bedroom/nightstand_l aligned {A}/bedroom/nightstand_r",
    "{A}/living/table height = 0.75m within 1mm",
    "{A}/living/sofa size <= (2.5,1.2,1.2)",
    "{A}/bedroom symmetric",
    "{A}/kitchen/jar_2 inside {A}/kitchen/counter",
    "{A}/*/door doorway clear",
    "{A}/living/book_* top <= 2.2m",
    "{A}/kitchen uniform material",
    "every {A}/* uniform material",
    // Selector subjects (no path scope: re-expanded only on structural changes).
    "things in {A}/kitchen where material=glass mass <= 0.5kg",
    "things in {A}/living where dynamic stable",
    "things in {A}/bedroom where mass > 20kg clear",
];

#[test]
fn incremental_equals_fresh_restatement_over_wide_random_edits() {
    let want: usize = std::env::var("EXPECT_WIDE_EDITS")
        .ok()
        .and_then(|x| x.parse().ok())
        .unwrap_or(2000);
    let (mut applied, mut stale_full, mut stale_fresh, mut unreported) = (0, 0, 0, 0);
    let mut seed = 0u64;
    let mut lines = Vec::new();
    while applied < want {
        seed += 1;
        let mut rig = verify::rig(1000, 100 + seed, 8, &TEMPLATES);
        let t = verify::run(&mut rig, 9000 + seed, 1500, 1);
        applied += t.applied;
        stale_full += t.vs_full.len();
        stale_fresh += t.vs_fresh.len();
        unreported += t.unreported.len();
        lines.extend(
            t.vs_full
                .iter()
                .chain(&t.vs_fresh)
                .chain(&t.unreported)
                .take(10)
                .cloned(),
        );
        println!(
            "WIDE seed {seed}: applied {} (total {applied}); stale vs full {}, vs fresh {}, unreported {}; by kind {:?}",
            t.applied,
            t.vs_full.len(),
            t.vs_fresh.len(),
            t.unreported.len(),
            t.by_kind
        );
    }
    println!("WIDE total: {applied} applied edits over {seed} houses; stale vs full {stale_full}, vs fresh {stale_fresh}, unreported truth changes {unreported}");
    assert!(
        stale_full == 0 && stale_fresh == 0 && unreported == 0,
        "{}",
        lines.join("\n")
    );
}
