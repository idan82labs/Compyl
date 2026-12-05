//! Motion on scenes pulled from the real Blender pipeline (bench fixtures), without Blender.
//!
//! A bench session keeps the pull of its scene (`session/pull/<hash>/scene.json` +
//! `buffers/`). These diagnostics rebuild the world and the user's rig from such a pull,
//! plan the scenario's actions and print the planner's stage gates and both lint reports
//! (output frames and internal track). They need a pull directory, so they are opt-in:
//!
//! ```text
//! FW_PULL=<pull dir> FW_ACTS='walk(to=goal_marker)' [FW_G=1.62] [FW_SEED=0] \
//!   cargo test --release -p forma-world --test motion_real -- --ignored --nocapture
//! ```

use std::path::PathBuf;

use forma_world::bridge::load::load_scene;
use forma_world::ingest::{self, IngestOptions, Overrides};
use forma_world::lint::{format_report, lint_clip, Header, LintOptions};
use forma_world::math::V3;
use forma_world::motion::{parse_actions, plan, PlanOptions};
use forma_world::types::Severity;

#[test]
#[ignore = "diagnostic: needs FW_PULL (a bench session's pull directory)"]
fn probe_pull() {
    let Ok(dir) = std::env::var("FW_PULL") else {
        println!("FW_PULL not set");
        return;
    };
    let acts = std::env::var("FW_ACTS").unwrap_or_else(|_| "walk(to=goal_marker)".into());
    let seed: u64 = std::env::var("FW_SEED")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    let var: f64 = std::env::var("FW_VAR")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(0.0);
    let scene = load_scene(&PathBuf::from(dir)).expect("pull loads");
    let mut ov = Overrides::default();
    if let Some(g) = std::env::var("FW_G")
        .ok()
        .and_then(|s| s.parse::<f64>().ok())
    {
        ov.gravity = Some(V3::new(0.0, 0.0, -g));
    }
    let ing = ingest::build(&scene, &ov, &IngestOptions::default()).expect("ingest");
    let ch = &ing.world.characters[0];
    println!(
        "character {} H={:.3} leg={:.3} contacts:",
        ch.name, ch.height, ch.leg_length
    );
    let fk = ch.skeleton.fk(&ch.skeleton.rest_frame(ch.root_rest));
    for c in &ch.skeleton.contacts {
        let p = fk[c.joint].transform_point(c.local);
        println!(
            "  {:?} on {} at ({:.4}, {:.4}, {:.4})",
            c.kind, ch.skeleton.joints[c.joint].name, p.x, p.y, p.z
        );
    }
    for n in &ch.notes {
        println!("  note {n}");
    }
    let acts = parse_actions(&acts).expect("actions parse");
    let t0 = std::time::Instant::now();
    let p = plan(
        &ing.world,
        ch,
        &acts,
        &PlanOptions {
            seed,
            variation: var,
            ..PlanOptions::default()
        },
    )
    .expect("plan");
    println!(
        "planned {} frames in {:.3} s",
        p.clip.frames.len(),
        t0.elapsed().as_secs_f64()
    );
    for n in &p.notes {
        println!("  note {n}");
    }
    for f in &p.findings {
        println!("  finding {:?} {} {}", f.severity, f.code, f.message);
    }
    if let Ok(fs) = std::env::var("FW_FRAMES") {
        for f in fs.split(',').filter_map(|x| x.parse::<usize>().ok()) {
            let w = ch.skeleton.fk(&p.clip.frames[f]);
            println!("FRAME {f}");
            for c in &ch.skeleton.contacts {
                let q = w[c.joint].transform_point(c.local);
                println!(
                    "  {:?} {} ({:.4}, {:.4}, {:.4})",
                    c.kind, ch.skeleton.joints[c.joint].name, q.x, q.y, q.z
                );
            }
            for (j, jt) in ch.skeleton.joints.iter().enumerate() {
                if jt.name.contains("Foot") || jt.name.contains("Toe") {
                    let t = w[j].translation;
                    println!("  joint {} ({:.4}, {:.4}, {:.4})", jt.name, t.x, t.y, t.z);
                }
            }
        }
    }
    if std::env::var("FW_ANGLES").is_ok() {
        let am = forma_world::lint::angles::AngleModel::new(ch);
        let names: Vec<String> = am
            .specs
            .iter()
            .map(|s| format!("{}:{}", s.joint, s.pos_name))
            .collect();
        println!("ANGLES {}", names.join(" | "));
        for (f, fr) in p.clip.frames.iter().enumerate() {
            let w = ch.skeleton.fk(fr);
            let v = am.eval(&w);
            let txt: Vec<String> = v.iter().map(|x| format!("{x:6.1}")).collect();
            println!("A f{f:03} {}", txt.join(" "));
        }
    }
    let lo = LintOptions::default();
    for (name, clip) in [("output", &p.clip), ("internal", &p.internal)] {
        let rep = lint_clip(&ing.world, ch, clip, &lo);
        let nf = rep
            .findings
            .iter()
            .filter(|f| f.severity == Severity::Fail)
            .count();
        println!("LINT {name}: {nf} FAIL");
        if std::env::var("FW_VERBOSE").is_ok() || name == "output" {
            println!(
                "{}",
                format_report(&rep, &Header::for_clip(name, &ing.world, clip, &lo))
            );
        } else {
            for f in rep.findings.iter().filter(|f| f.severity == Severity::Fail) {
                println!("  {} {:?} {:.3} {}", f.code, f.frames, f.value, f.message);
            }
        }
    }
}
