//! Projection of the planner's scenario clips (both test rigs), measured before and after.
//! Diagnostic runs, ignored by default (minutes each under load):
//!
//! ```text
//! WBTO_ONLY=flat_walk WBTO_RIG=man WBTO_OUT=/tmp/x \
//!   cargo test --release -p forma-world --test wbto_scenarios -- --ignored --nocapture
//! ```
//! `WBTO_OUT` also writes, per clip, the MJCF and the projection's labels (`<stem>.xml`,
//! `<stem>.npz`, `<stem>.json`) for `bench/world/dynamics/referee.py` and the execution spike,
//! and the unprojected clip's labels as `<stem>_ref.*`.

mod idyn_common;
mod motion_support;
mod wbto_common;

use std::path::PathBuf;

use forma_world::idyn::labels::{from_dynamics, labels};
use forma_world::idyn::mjcf::{export_model, MjcfOptions};
use forma_world::idyn::HumanStrength;
use forma_world::wbto::metrics::projected_dynamics;
use forma_world::wbto::{Options, Schedule};
use wbto_common::*;

fn env(k: &str) -> Option<String> {
    std::env::var(k).ok().filter(|v| !v.is_empty())
}

#[test]
#[ignore = "diagnostic: projects the planner scenario clips (slow)"]
fn planner_scenarios() {
    let only = env("WBTO_ONLY");
    let rig = env("WBTO_RIG").unwrap_or_else(|| "both".into());
    let out = env("WBTO_OUT").map(PathBuf::from);
    let mut opts = Options {
        threads: env("WBTO_THREADS")
            .and_then(|t| t.parse().ok())
            .unwrap_or(1),
        verbose: env("WBTO_VERBOSE").is_some(),
        ..Options::default()
    };
    if let Some(set) = env("WBTO_SET") {
        apply_overrides(&mut opts, &set);
    }
    for kind_b in [false, true] {
        let rn = if kind_b { "rig_b" } else { "man" };
        if rig != "both" && rig != rn {
            continue;
        }
        for (name, w, ch, acts) in scenarios(kind_b) {
            if only
                .as_ref()
                .is_some_and(|o| !o.split(',').any(|x| x == name))
            {
                continue;
            }
            let stem = format!("{name}_{rn}");
            let Some(p) = planned(&w, &ch, &acts) else {
                println!("ROW {stem}: plan failed");
                continue;
            };
            let sched = Schedule::from_plan(&p, &ch);
            if env("WBTO_SPANS").is_some() {
                let nf = p.clip.frames.len();
                let gaps: Vec<usize> = (0..nf.saturating_sub(1))
                    .filter(|&f| !sched.spans.iter().any(|s| s.f0 <= f && s.f1 > f))
                    .collect();
                println!("{stem}: {nf} frames, intervals without a held contact: {gaps:?}");
                for s in &sched.spans {
                    println!("  point {} frames {}..={}", s.point, s.f0, s.f1);
                }
                continue;
            }
            let (row, proj) = run(&stem, &w, &ch, &p.clip, &sched, &opts);
            print_row(&row);
            if let (Some(dir), Some(pr)) = (out.as_ref(), proj.as_ref()) {
                std::fs::create_dir_all(dir).expect("out dir");
                let xml = export_model(&pr.model, &pr.character, Some(&w), &MjcfOptions::default());
                std::fs::write(dir.join(format!("{stem}.xml")), &xml).expect("xml");
                let d = projected_dynamics(pr, &w);
                let lab = from_dynamics(
                    d,
                    &pr.internal,
                    &w,
                    &pr.character,
                    &HumanStrength::default(),
                );
                lab.write(dir, &stem).expect("labels");
                // The unprojected clip, same model, for the execution comparison.
                if let Ok(l0) = labels(&p.clip, &w, &pr.character) {
                    std::fs::write(dir.join(format!("{stem}_ref.xml")), &xml).expect("xml");
                    l0.write(dir, &format!("{stem}_ref")).expect("labels ref");
                }
            }
        }
    }
}
