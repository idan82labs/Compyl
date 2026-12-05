//! Shared scenario set and measurement helpers for the projection tests.
#![allow(
    dead_code,
    reason = "each test binary uses a different subset of the helpers"
)]

use std::time::Instant;

use forma_world::lint::Thresholds;
use forma_world::math::{Pose, Quat, G_EARTH, V3};
use forma_world::motion::{plan, Action, Hand, Plan, PlanOptions, Speed, Target};
use forma_world::skeleton::Character;
use forma_world::types::World;
use forma_world::wbto::metrics::{analyze_metrics, displacement, lint_counts, LintCounts};
use forma_world::wbto::{project, Options, Projected, Schedule};

use crate::motion_support::*;

/// The planner scenario set of `integration_motion_lint.rs` / `idyn_lint.rs` (copied: those
/// files are not modules), restricted to the brief's eight. Box bodies are `centred` (as in
/// `idyn_mujoco.rs`) so the exported MJCF collides with the surface the lint sees.
pub fn scenarios(kind_b: bool) -> Vec<(&'static str, World, Character, Vec<Action>)> {
    scenarios_raw(kind_b)
        .into_iter()
        .map(|(n, w, c, a)| (n, centred_world(w), c, a))
        .collect()
}

/// Every box body of `w` wrapped by `idyn_common::centred`.
pub fn centred_world(mut w: World) -> World {
    w.bodies = w
        .bodies
        .into_iter()
        .map(crate::idyn_common::centred)
        .collect();
    w
}

fn scenarios_raw(kind_b: bool) -> Vec<(&'static str, World, Character, Vec<Action>)> {
    let at = |x: f64, y: f64, z: f64, yaw: f64| {
        if kind_b {
            rig_b(
                "b",
                Pose::from_parts(V3::new(x, y, z), Quat::from_rotation_z(yaw)),
            )
        } else {
            man_yaw(x, y, z, yaw)
        }
    };
    let walk = |to: V3| Action::Walk {
        to: Target::Point(to),
        speed: Speed::Auto,
    };
    let _ = Hand::Right;
    let tilt = Quat::from_axis_angle(V3::new(1.0, 1.0, 0.0).normalize(), 30f64.to_radians());
    let mut tilted = world(vec![], G_EARTH);
    let mut fl = floor();
    fl.rest = Pose::from_parts(V3::ZERO, tilt);
    tilted.bodies.push(fl);
    tilted.rules.gravity = tilt * V3::new(0.0, 0.0, -G_EARTH);
    let mut tch = at(0.0, 0.0, 0.0, 0.0);
    tch.root_rest = Pose::from_parts(V3::ZERO, tilt) * tch.root_rest;
    vec![
        (
            "stand_still",
            world(vec![floor()], G_EARTH),
            at(0.0, 0.0, 0.0, 0.0),
            vec![Action::Wait { seconds: 1.0 }],
        ),
        (
            "flat_walk",
            world(vec![floor()], G_EARTH),
            at(0.0, 0.0, 0.0, 0.0),
            vec![walk(V3::new(6.0, 0.0, 0.0))],
        ),
        (
            "turn_90",
            world(vec![floor()], G_EARTH),
            at(0.0, 0.0, 0.0, 0.0),
            vec![Action::Turn {
                to: None,
                angle: Some(90f64.to_radians()),
            }],
        ),
        (
            "lunar_walk",
            world(vec![floor()], G_MOON),
            at(0.0, 0.0, 0.0, 0.0),
            vec![walk(V3::new(6.0, 0.0, 0.0))],
        ),
        (
            "tilted_walk",
            tilted,
            tch,
            vec![walk(tilt * V3::new(5.0, 0.0, 0.0))],
        ),
        (
            "stairs_up",
            stairs_world(G_EARTH),
            at(0.0, 0.0, 0.0, 0.0),
            vec![walk(V3::new(
                STAIR_X0 + 4.0 * TREAD + 0.8,
                0.0,
                5.0 * RISER,
            ))],
        ),
        (
            "sit_stand",
            world(
                vec![
                    floor(),
                    stat("stool", V3::new(1.3, -0.22, 0.0), V3::new(1.75, 0.22, 0.45)),
                ],
                G_EARTH,
            ),
            at(0.0, 0.0, 0.0, 0.0),
            vec![
                Action::Sit { on: "stool".into() },
                Action::Wait { seconds: 1.0 },
                Action::Stand,
            ],
        ),
        (
            "jump_down",
            world(
                vec![
                    floor(),
                    stat("box", V3::new(-0.4, -0.4, 0.0), V3::new(0.4, 0.4, 0.6)),
                ],
                G_EARTH,
            ),
            at(0.0, 0.0, 0.6, 0.0),
            vec![Action::Jump {
                to: Target::Point(V3::new(0.9, 0.0, 0.0)),
            }],
        ),
    ]
}

/// Before/after numbers of one projection.
#[derive(Debug)]
pub struct Row {
    pub name: String,
    pub converged: bool,
    pub iterations: usize,
    pub outer: usize,
    pub wall_s: f64,
    pub motion_s: f64,
    pub load: f64,
    pub tq_before: f64,
    pub tq_after_own: f64,
    pub tq_after_analyze: f64,
    pub res_before: f64,
    pub res_after_own: f64,
    pub res_after_analyze: f64,
    pub joint_mean_deg: f64,
    pub joint_max_deg: f64,
    pub ee_mean_cm: f64,
    pub ee_max_cm: f64,
    pub lint_before: LintCounts,
    pub lint_after: LintCounts,
    pub lint_after_internal: LintCounts,
    pub findings: Vec<String>,
}

pub fn load_avg() -> f64 {
    std::fs::read_to_string("/proc/loadavg")
        .ok()
        .and_then(|s| s.split_whitespace().next().and_then(|x| x.parse().ok()))
        .unwrap_or(f64::NAN)
}

/// Project and measure.
pub fn run(
    name: &str,
    w: &World,
    ch: &Character,
    clip: &forma_world::skeleton::MotionClip,
    sched: &Schedule,
    opts: &Options,
) -> (Row, Option<Projected>) {
    let lim = std::sync::Arc::clone(&opts.limits);
    let vch = sched.character(ch);
    let mut ref_clip = clip.clone();
    ref_clip.contacts = sched.spans.clone();
    let (lint_before, rep_before) = lint_counts(w, &vch, &ref_clip, std::sync::Arc::clone(&lim));
    let before = analyze_metrics(w, &vch, &ref_clip, lim.as_ref()).ok();
    let load = load_avg();
    let t0 = Instant::now();
    let p = project(w, ch, clip, sched, opts);
    let wall = t0.elapsed().as_secs_f64();
    let motion_s = (clip.frames.len().saturating_sub(1)) as f64 / clip.fps;
    let mut row = Row {
        name: name.to_string(),
        converged: false,
        iterations: 0,
        outer: 0,
        wall_s: wall,
        motion_s,
        load,
        tq_before: before.as_ref().map_or(f64::NAN, |b| b.1.max_torque_ratio),
        tq_after_own: f64::NAN,
        tq_after_analyze: f64::NAN,
        res_before: before.as_ref().map_or(f64::NAN, |b| b.1.res_force_max),
        res_after_own: f64::NAN,
        res_after_analyze: f64::NAN,
        joint_mean_deg: f64::NAN,
        joint_max_deg: f64::NAN,
        ee_mean_cm: f64::NAN,
        ee_max_cm: f64::NAN,
        lint_before,
        lint_after: LintCounts::default(),
        lint_after_internal: LintCounts::default(),
        findings: Vec::new(),
    };
    for f in rep_before
        .findings
        .iter()
        .filter(|f| f.code.starts_with('M') && f.severity == forma_world::types::Severity::Fail)
    {
        row.findings.push(format!(
            "lint before: {} {} (frames {:?})",
            f.code, f.message, f.frames
        ));
    }
    let p = match p {
        Ok(p) => p,
        Err(e) => {
            row.findings.push(format!("error: {e}"));
            return (row, None);
        }
    };
    row.converged = p.report.converged;
    row.iterations = p.report.iterations;
    row.outer = p.report.outer;
    row.tq_after_own = p.report.max_torque_ratio;
    row.res_after_own = p.report.base;
    if let Ok((_, m)) = analyze_metrics(w, &p.character, &p.clip, lim.as_ref()) {
        row.tq_after_analyze = m.max_torque_ratio;
        row.res_after_analyze = m.res_force_max;
    }
    let d = displacement(
        &p.model,
        &p.character,
        clip,
        &p.clip,
        Thresholds::default().internal_hz,
    );
    row.joint_mean_deg = d.joint_mean_deg;
    row.joint_max_deg = d.joint_max_deg;
    row.ee_mean_cm = 100.0 * d.ee_mean_m;
    row.ee_max_cm = 100.0 * d.ee_max_m;
    row.findings
        .push(format!("worst joint change: {}", d.joint_worst));
    let (la, rep) = lint_counts(w, &p.character, &p.clip, std::sync::Arc::clone(&lim));
    row.lint_after = la;
    for f in rep
        .findings
        .iter()
        .filter(|f| f.code.starts_with('M') && f.severity == forma_world::types::Severity::Fail)
    {
        row.findings.push(format!(
            "lint after: {} {} (frames {:?})",
            f.code, f.message, f.frames
        ));
    }
    row.lint_after_internal = lint_counts(w, &p.character, &p.internal, lim).0;
    row.findings
        .extend(p.report.notes.iter().map(|n| format!("note: {n}")));
    row.findings.extend(
        p.report
            .findings
            .iter()
            .map(|f| format!("{} {:?} {}", f.code, f.severity, f.message)),
    );
    (row, Some(p))
}

pub fn print_row(r: &Row) {
    println!(
        "ROW {:<22} conv {:<5} it {:>3}/{:<2} {:>6.1}s ({:.2} s/s, load {:.1}) | tq {:.2} -> {:.2} (analyze {:.2}) | res {:.3} -> {:.1e} (analyze {:.1e}) | joint {:.1}/{:.1} deg ee {:.1}/{:.1} cm | lint P/W/F {}/{}/{} -> {}/{}/{} (internal {}/{}/{}) fails {:?}",
        r.name,
        r.converged,
        r.iterations,
        r.outer,
        r.wall_s,
        r.wall_s / r.motion_s.max(1e-9),
        r.load,
        r.tq_before,
        r.tq_after_own,
        r.tq_after_analyze,
        r.res_before,
        r.res_after_own,
        r.res_after_analyze,
        r.joint_mean_deg,
        r.joint_max_deg,
        r.ee_mean_cm,
        r.ee_max_cm,
        r.lint_before.pass,
        r.lint_before.warn,
        r.lint_before.fail,
        r.lint_after.pass,
        r.lint_after.warn,
        r.lint_after.fail,
        r.lint_after_internal.pass,
        r.lint_after_internal.warn,
        r.lint_after_internal.fail,
        r.lint_after.failing,
    );
    for f in &r.findings {
        println!("    {f}");
    }
}

/// Apply `name=value` overrides (comma-separated, from `WBTO_SET`) to options, for
/// experiments: weights, tolerances, `rom`, `max_outer`, `max_inner`, `max_step_rot`.
pub fn apply_overrides(o: &mut Options, spec: &str) {
    for kv in spec.split(',').filter(|x| !x.is_empty()) {
        let Some((k, v)) = kv.split_once('=') else {
            continue;
        };
        let x: f64 = v.parse().unwrap_or(f64::NAN);
        match k {
            "w_effort" => o.w_effort = x,
            "w_acc" => o.w_acc = x,
            "w_acc_lin" => o.w_acc_lin = x,
            "w_posture" => o.w_posture = x,
            "w_base" => o.w_base = x,
            "w_base_rot" => o.w_base_rot = x,
            "w_effector" => o.w_effector = x,
            "w_force" => o.w_force = x,
            "rom" => o.rom = x != 0.0,
            "pops" => o.pops = x != 0.0,
            "pop_frac" => o.pop_frac = x,
            "max_outer" => o.max_outer = x as usize,
            "max_inner" => o.max_inner = x as usize,
            "max_step_rot" => o.max_step_rot = x,
            "torque_frac" => o.torque_frac = x,
            _ => panic!("unknown override {k}"),
        }
    }
}

/// Plan a scenario.
pub fn planned(w: &World, ch: &Character, acts: &[Action]) -> Option<Plan> {
    plan(w, ch, acts, &PlanOptions::default()).ok()
}
