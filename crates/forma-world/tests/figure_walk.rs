//! Figures track: three sampled figures (short, tall, heavy) become characters through the
//! imported-rig path (rig dump → role mapper → character builder) with no manual step, plan a
//! 6 m flat walk and the 5-riser stair flight of the motion gate, and are linted exactly as
//! any rig. The same scenarios are run for the references — `rig_b` (the gate's A-pose rig),
//! height-matched mannequins, and a Mixamo-style armature through the import path — and the
//! table is printed (`--nocapture`); `docs/world/evidence/figures/walk.md` records it.
//!
//! Asserted here: roles mapped with nothing ambiguous; every plan succeeds; no contact-
//! integrity failure (M1 drift/skate, M2 penetration, M3 float) — the parts of the result the
//! figure's rig, feet and soles decide. The comparative gate is reported, not asserted: on
//! this revision the planner collapses the pelvis of every character built through the
//! import path (figures and the Mixamo-style fixture alike; column "min pelvis / rest"),
//! which the lint does not flag. Reproduction: `cargo run --release -p forma-world
//! --example figure_walk_repro`.
//!
//! Needs the figure assets: `bench/world/figures/fetch_assets.sh` (sha256-pinned).
#![cfg(feature = "figure-assets")]

mod motion_support;

use forma_world::figure;
use forma_world::lint::{lint_clip, score, summary_values, LintOptions};
use forma_world::mannequin::mannequin;
use forma_world::math::{Pose, Quat, G_EARTH, V3};
use forma_world::motion::{plan, Action, PlanOptions, Speed, Target};
use forma_world::rig::fixtures;
use forma_world::rig::{build_character, map_roles, BuildOptions, Overrides};
use forma_world::skeleton::{Character, Role};
use forma_world::types::{Severity, World};
use motion_support::*;

fn facing_x() -> Pose {
    Pose::from_parts(V3::ZERO, Quat::from_rotation_z(std::f64::consts::FRAC_PI_2))
}

fn mixamo_import() -> Character {
    let mut s = fixtures::mixamo().spec;
    s.world_from_armature = facing_x();
    s.soles = true;
    s.skin = true;
    let f = fixtures::build(&s);
    let r = map_roles(&f.dump, &Overrides::default());
    assert!(r.ok_for_push, "{:?}", r.blockers);
    build_character(&f.dump, &r, &BuildOptions::default()).expect("reference")
}

struct Row {
    fails: usize,
    contact_fails: Vec<String>,
    line: String,
}

fn run(who: &str, w: &World, ch: &Character, scenario: &str, to: V3) -> Row {
    let acts = [Action::Walk {
        to: Target::Point(to),
        speed: Speed::Auto,
    }];
    let p = match plan(w, ch, &acts, &PlanOptions::default()) {
        Ok(p) => p,
        Err(e) => {
            return Row {
                fails: usize::MAX,
                contact_fails: vec!["PLAN_ERROR".into()],
                line: format!("| {who} | {scenario} | plan error: {e} |"),
            }
        }
    };
    let rep = lint_clip(w, ch, &p.clip, &LintOptions::default());
    // Posture the lint does not judge: lowest pelvis height over the clip / at rest.
    let hips = ch.skeleton.joint(Role::Hips).expect("hips");
    let rest_z = ch.skeleton.fk(&ch.skeleton.rest_frame(ch.root_rest))[hips]
        .translation
        .z;
    let low = p
        .clip
        .frames
        .iter()
        .map(|f| ch.skeleton.fk(f)[hips].translation.z)
        .fold(f64::INFINITY, f64::min)
        - to.z.min(0.0);
    let sv = summary_values(&rep);
    let fails: Vec<&str> = rep
        .findings
        .iter()
        .filter(|f| f.severity == Severity::Fail)
        .map(|f| f.code.as_str())
        .collect();
    let mut codes: Vec<String> = Vec::new();
    for c in &fails {
        let n = fails.iter().filter(|x| *x == c).count();
        let s = format!("{c}×{n}");
        if !codes.contains(&s) {
            codes.push(s);
        }
    }
    let contact_fails = fails
        .iter()
        .filter(|c| c.starts_with("M1_") || c.starts_with("M2_") || c.starts_with("M3_"))
        .map(|c| c.to_string())
        .collect();
    let o = |x: Option<f64>| x.map_or("-".into(), |v| format!("{v:.2}"));
    Row {
        fails: fails.len(),
        contact_fails,
        line: format!(
            "| {who} | {scenario} | {:.2} | {} | {} | {:.3} | {} | {} | {} | {} |",
            low / rest_z,
            fails.len(),
            rep.findings
                .iter()
                .filter(|f| f.severity == Severity::Warn)
                .count(),
            score(&rep),
            o(sv.skate_mm_per_frame),
            o(sv.max_penetration_mm),
            o(sv.min_zmp_margin_cm),
            codes.join(" ")
        ),
    }
}

#[test]
fn sampled_figures_walk_flat_and_stairs_through_the_rig_path() {
    let prep =
        figure::prep().expect("figure assets missing: run bench/world/figures/fetch_assets.sh");
    let flat = world(vec![floor()], G_EARTH);
    let stairs = stairs_world(G_EARTH);
    let goals = [
        ("flat 6 m", &flat, V3::new(6.0, 0.0, 0.0)),
        (
            "stairs up",
            &stairs,
            V3::new(STAIR_X0 + 4.0 * TREAD + 0.8, 0.0, 5.0 * RISER),
        ),
    ];
    let mut refs: Vec<(String, Character)> = vec![
        ("rig_b (A-pose, 1.62 m)".into(), rig_b("b", facing_x())),
        ("mixamo import (1.75 m)".into(), mixamo_import()),
    ];
    for h in [1.52, 1.75, 1.95] {
        refs.push((
            format!("mannequin {h} m"),
            mannequin("m", h, 22.0 * h * h, facing_x()),
        ));
    }
    println!(
        "| rig | scenario | FAIL | WARN | score | skate mm/f | pen mm | min ZMP cm | FAIL codes |"
    );
    println!("|---|---|---|---|---|---|---|---|---|");
    for (who, ch) in &refs {
        for (sc, w, to) in &goals {
            println!("{}", run(who, w, ch, sc, *to).line);
        }
    }
    let people = [
        ("short", "female age=40 height=1.52m seed=11"),
        ("tall", "male age=28 height=1.95m seed=12"),
        ("heavy", "male age=45 height=1.75m mass=115kg seed=13"),
    ];
    let mut problems = Vec::new();
    for (who, stmt) in people {
        let fc =
            figure::make(&prep, who, stmt, facing_x()).unwrap_or_else(|e| panic!("{who}: {e}"));
        assert!(
            fc.roles.ambiguous.is_empty(),
            "{who}: ambiguous {:?}",
            fc.roles.ambiguous
        );
        assert!(
            fc.roles.unmapped.is_empty(),
            "{who}: unmapped {:?}",
            fc.roles.unmapped
        );
        assert!(
            fc.roles.confidence >= 0.85,
            "{who}: confidence {}",
            fc.roles.confidence
        );
        let label = format!(
            "figure {who} ({:.2} m, {:.0} kg)",
            fc.figure.anthro.stature, fc.figure.anthro.mass
        );
        for (sc, w, to) in &goals {
            let r = run(&label, w, &fc.character, sc, *to);
            println!("{}", r.line);
            if r.fails == usize::MAX || !r.contact_fails.is_empty() {
                problems.push(format!("{label} {sc}: {:?}", r.contact_fails));
            }
        }
        println!("  {who}: roles settled from construction {:?}", fc.settled);
    }
    assert!(problems.is_empty(), "{problems:#?}");
}
