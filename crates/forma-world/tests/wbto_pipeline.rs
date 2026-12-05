//! Planner → projection → lint, end to end, through the library hook `wbto::project_plan`.
//!
//! A short planned walk whose planner clip needs more torque than the mannequin has: the
//! projected clip satisfies full rigid-body dynamics with its own contact forces (base
//! residual within tolerance, every torque within the allowed 80 % of its limit, as
//! `WbtoReport` and an independent re-computation from the written clip show), and the lint
//! (M10 on) judges the written clip.

mod motion_support;

use forma_world::idyn::{analyze, rnea, IdynOptions};
use forma_world::math::V3;
use forma_world::motion::{plan, Action, PlanOptions, Speed, Target};
use forma_world::types::Severity;
use forma_world::wbto::kin::{id, BodyForce};
use forma_world::wbto::{project_plan, Options};
use motion_support::*;

#[test]
fn plan_project_lint() {
    let w = world(vec![floor()], 9.80665);
    let ch = man_at(0.0, 0.0, 0.0);
    let p = plan(
        &w,
        &ch,
        &[Action::Walk {
            to: Target::Point(V3::new(0.6, 0.0, 0.0)),
            speed: Speed::Auto,
        }],
        &PlanOptions::default(),
    )
    .expect("plan");
    let opts = Options::default();
    let (pr, report) = project_plan(&w, &ch, &p, &opts).expect("project");
    let r = &pr.report;
    println!(
        "converged {} it {} outer {} wall {:.1}s | base {:.2e} BW, torque {:.2} of limit, rom {:.2} deg",
        r.converged, r.iterations, r.outer, r.wall_s, r.base, r.max_torque_ratio, r.rom
    );
    for f in &report.findings {
        if f.severity != Severity::Pass {
            println!("lint {:?} {} {}", f.severity, f.code, f.message);
        }
    }
    assert!(r.converged, "{:?}", r.findings);
    assert!(r.base <= opts.tol_base);
    assert!(r.max_torque_ratio <= opts.torque_frac * (1.0 + opts.tol_torque) + 1e-9);
    // The written clip is what the projection solved for: re-analysed from scratch it has
    // the projection's states.
    let d = analyze(&w, &pr.character, &pr.clip, &IdynOptions::default()).expect("analyze");
    assert_eq!(d.samples.len(), pr.torques.len());
    let mut worst: f64 = 0.0;
    for s in 0..pr.v.len() {
        for (x, y) in d.states.v[s].iter().zip(&pr.v[s]) {
            worst = worst.max((x - y).abs());
        }
    }
    assert!(
        worst < 1e-8,
        "written clip's velocities differ by {worst:.2e}"
    );
    // RNEA of those states with the projection's contact forces gives its torques back.
    let mut dt: f64 = 0.0;
    for s in 0..pr.q.len() {
        let poses = rnea::fk(&pr.model, &d.states.q[s]);
        let bf: Vec<BodyForce> = pr.contact_forces[s]
            .iter()
            .map(|c| BodyForce {
                body: c.body,
                local: poses[c.body].inverse_transform_point(c.pos),
                force: c.force,
            })
            .collect();
        let tau = id(
            &pr.model,
            &d.states.q[s],
            &d.states.v[s],
            &d.states.a[s],
            &bf,
        );
        for (x, y) in tau.iter().zip(&pr.torques[s]) {
            dt = dt.max((x - y).abs());
        }
    }
    println!("torques recomputed from the written clip: max difference {dt:.2e} N·m");
    assert!(dt < 1e-6, "torques differ by {dt:.2e}");
    // The lint ran with M10 and judged the projected clip (its verdicts are reported above).
    assert!(report.findings.iter().any(|f| f.code.starts_with("M10")));
}
