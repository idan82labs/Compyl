//! Lead-owned cross-check: clips from the motion compiler judged by the motion lint.
//! The two were written independently against the shared contracts.

mod motion_support;

use forma_world::lint::{format_report, lint_clip, Header, LintOptions};
use forma_world::math::{G_EARTH, V3};
use forma_world::motion::{plan, Action, PlanOptions, Speed, Target};
use forma_world::skeleton::Character;
use forma_world::types::{Report, Severity, World};
use motion_support::*;

const G_MOON: f64 = 1.62;

fn judge(name: &str, w: &World, ch: &Character, acts: &[Action]) -> Report {
    let p = plan(w, ch, acts, &PlanOptions::default()).expect("plan");
    let opts = LintOptions::default();
    let rep = lint_clip(w, ch, &p.clip, &opts);
    println!(
        "{}",
        format_report(&rep, &Header::for_clip(name, w, &p.clip, &opts))
    );
    let rep_i = lint_clip(w, ch, &p.internal, &opts);
    println!("INTERNAL {name}: fails {:?}", fail_codes(&rep_i));
    for f in rep_i
        .findings
        .iter()
        .filter(|f| f.severity == Severity::Fail)
        .take(40)
    {
        println!(
            "  I {} {:?} v={:.3} lim={:.3} {} | {}",
            f.code, f.frames, f.value, f.limit, f.unit, f.message
        );
    }
    rep
}

fn fail_codes(rep: &Report) -> Vec<String> {
    let mut v: Vec<String> = rep
        .findings
        .iter()
        .filter(|f| f.severity == Severity::Fail)
        .map(|f| f.code.clone())
        .collect();
    v.sort();
    v.dedup();
    v
}

fn walk_to(x: f64, z: f64) -> [Action; 1] {
    [Action::Walk {
        to: Target::Point(V3::new(x, 0.0, z)),
        speed: Speed::Auto,
    }]
}

/// Prints the lint reports for planned clips. Run with
/// `cargo test -p forma-world --test integration_motion_lint -- --ignored --nocapture`.
/// It asserts nothing yet: at the time of writing every clip here fails several lint
/// families, and the gate is added once the planner and the lint are reconciled.
#[test]
#[ignore = "diagnostic probe: slow, prints reports, no gate yet"]
fn probe_planned_clips_through_the_lint() {
    let mut summary = Vec::new();
    let flat = world(vec![floor()], G_EARTH);
    let moon = world(vec![floor()], G_MOON);
    let stairs = stairs_world(G_EARTH);
    let boxw = world(
        vec![
            floor(),
            stat("box", V3::new(-0.4, -0.4, 0.0), V3::new(0.4, 0.4, 0.6)),
        ],
        G_EARTH,
    );
    let cases: Vec<(&str, &World, Character, Vec<Action>)> = vec![
        (
            "flat_walk",
            &flat,
            man_at(0.0, 0.0, 0.0),
            walk_to(6.0, 0.0).to_vec(),
        ),
        (
            "lunar_walk",
            &moon,
            man_at(0.0, 0.0, 0.0),
            walk_to(6.0, 0.0).to_vec(),
        ),
        (
            "stairs_up",
            &stairs,
            man_at(0.0, 0.0, 0.0),
            walk_to(STAIR_X0 + 4.0 * TREAD + 0.8, 5.0 * RISER).to_vec(),
        ),
        (
            "jump_down",
            &boxw,
            man_at(0.15, 0.0, 0.6),
            vec![Action::Jump {
                to: Target::Point(V3::new(0.95, 0.0, 0.0)),
            }],
        ),
    ];
    for (name, w, ch, acts) in &cases {
        let rep = judge(name, w, ch, acts);
        summary.push(format!("{name}: fails {:?}", fail_codes(&rep)));
    }
    println!("\nSUMMARY\n{}", summary.join("\n"));
}
