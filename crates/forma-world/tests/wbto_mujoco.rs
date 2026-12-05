//! The projection judged by MuJoCo: `bench/world/dynamics/referee_wbto.py` reads only the
//! exported MJCF and labels of a projected clip and reproduces its torques with our contact
//! forces (`qfrc_inverse − Jᵀf`), measures the base residual MuJoCo still needs, and checks
//! the contact forces against the floor's friction cone.
//!
//! Gated on a Python with `mujoco` (`FORMA_MUJOCO_PY`, else `FORMA_BLENDER_PY`); without one
//! the test prints `SKIPPED …` and passes. Gates (brief): torques within 1e-6 of the largest
//! joint torque, base residual force ≤ 1% BW, unilateral and friction-cone violations within
//! the projection's own tolerance (`tol_cone`, BW units).

mod idyn_common;
mod motion_support;

use std::path::{Path, PathBuf};
use std::process::Command;

use forma_world::idyn::labels::from_dynamics;
use forma_world::idyn::mjcf::{export_model, MjcfOptions};
use forma_world::idyn::HumanStrength;
use forma_world::math::V3;
use forma_world::motion::{plan, Action, PlanOptions, Speed, Target};
use forma_world::wbto::metrics::projected_dynamics;
use forma_world::wbto::{project, Options, Schedule};
use motion_support::*;
use serde_json::Value;

fn python() -> Option<PathBuf> {
    ["FORMA_MUJOCO_PY", "FORMA_BLENDER_PY"]
        .iter()
        .find_map(|k| std::env::var_os(k).filter(|v| !v.is_empty()))
        .map(PathBuf::from)
}

fn script() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../bench/world/dynamics/referee_wbto.py")
        .canonicalize()
        .expect("referee_wbto script")
}

fn num(v: &Value, path: &[&str]) -> f64 {
    let mut x = v;
    for p in path {
        x = &x[*p];
    }
    x.as_f64().unwrap_or(f64::NAN)
}

#[test]
fn mujoco_reproduces_projected_torques_and_residual() {
    let Some(py) = python() else {
        eprintln!(
            "SKIPPED wbto_mujoco: no Python with mujoco (set FORMA_MUJOCO_PY or FORMA_BLENDER_PY)"
        );
        return;
    };
    let w = world(vec![idyn_common::centred(floor())], 9.80665);
    let ch = man_at(0.0, 0.0, 0.0);
    let cases = [
        ("stand", vec![Action::Wait { seconds: 0.5 }]),
        (
            "step",
            vec![Action::Walk {
                to: Target::Point(V3::new(0.6, 0.0, 0.0)),
                speed: Speed::Auto,
            }],
        ),
    ];
    let dir = PathBuf::from(env!("CARGO_TARGET_TMPDIR")).join("wbto_referee");
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("dir");
    let opts = Options::default();
    let mu = floor().material.friction;
    for (stem, acts) in cases {
        let p = plan(&w, &ch, &acts, &PlanOptions::default()).expect("plan");
        let sched = Schedule::from_plan(&p, &ch);
        let pr = project(&w, &ch, &p.clip, &sched, &opts).expect("project");
        println!(
            "{stem}: converged {} it {} base {:.2e} max torque ratio {:.2}",
            pr.report.converged, pr.report.iterations, pr.report.base, pr.report.max_torque_ratio
        );
        assert!(pr.report.converged, "{stem}: {:?}", pr.report.findings);
        let xml = export_model(&pr.model, &pr.character, Some(&w), &MjcfOptions::default());
        std::fs::write(dir.join(format!("{stem}.xml")), xml).expect("xml");
        let d = projected_dynamics(&pr, &w);
        let lab = from_dynamics(
            d,
            &pr.internal,
            &w,
            &pr.character,
            &HumanStrength::default(),
        );
        lab.write(&dir, stem).expect("labels");
        let out = Command::new(&py)
            .current_dir(&dir)
            .arg(script())
            .args([
                "--dir",
                &dir.to_string_lossy(),
                "--stem",
                stem,
                "--mu",
                &mu.to_string(),
            ])
            .output()
            .expect("spawn python");
        let stdout = String::from_utf8_lossy(&out.stdout);
        if out.status.code() == Some(3) {
            eprintln!("SKIPPED wbto_mujoco: {}", stdout.trim());
            return;
        }
        assert!(
            out.status.success(),
            "referee failed: {stdout}\n{}",
            String::from_utf8_lossy(&out.stderr)
        );
        let v: Value = serde_json::from_str(stdout.lines().last().expect("output")).expect("json");
        let tq = num(&v, &["torque_rel_err_max"]);
        let res = num(&v, &["base_residual_force_bw", "max"]);
        let neg = num(&v, &["normal_force_negative_bw_max"]);
        let cone = num(&v, &["friction_cone_excess_bw_max"]);
        println!(
            "{stem}: MuJoCo torque rel err {tq:.2e}, base residual {res:.2e} BW, negative normal {neg:.2e} BW, cone excess {cone:.2e} BW"
        );
        assert!(tq <= 1e-6, "{stem}: torque disagreement {tq:.3e}");
        assert!(res <= 0.01, "{stem}: base residual {res:.3e} BW");
        assert!(
            neg <= opts.tol_cone,
            "{stem}: negative normal force {neg:.3e} BW"
        );
        assert!(
            cone <= opts.tol_cone,
            "{stem}: friction cone excess {cone:.3e} BW"
        );
    }
}
