//! T12: the engine's articulated inverse dynamics against MuJoCo, through the independent
//! referee `bench/world/dynamics/referee.py` (it reads only the exported MJCF and arrays).
//!
//! Gated on a Python with `mujoco`: `FORMA_MUJOCO_PY`, else `FORMA_BLENDER_PY`. Without one
//! (or when `import mujoco` fails) every test prints `SKIPPED …` and passes.
//!
//! Gates (brief, PLAN §9.3 T12): on ≥ 1000 seeded random states without contacts the
//! relative error of the generalised force is ≤ 1e-6 (max over states); the forward round
//! trip on 100 states reproduces qacc within 1e-6; along real clips the labelled torques
//! equal MuJoCo's `qfrc_inverse − Jᵀf` with our contact forces within 1e-6.

mod idyn_common;
mod motion_support;

use std::path::{Path, PathBuf};
use std::process::Command;

use forma_world::idyn::mjcf::{export_model, MjcfOptions};
use forma_world::idyn::npy::{write_npz, Array, Data};
use forma_world::idyn::{labels, rnea, Model, ModelOptions};
use forma_world::math::{Pose, Quat, G_EARTH, V3};
use forma_world::motion::{plan, Action, PlanOptions, Target};
use forma_world::rig::fixtures;
use forma_world::rig::{build_character, map_roles, BuildOptions, Overrides};
use forma_world::rng::Rng;
use forma_world::skeleton::Character;
use forma_world::types::World;
use idyn_common::centred;
use motion_support::*;
use serde_json::Value;

fn python() -> Option<PathBuf> {
    ["FORMA_MUJOCO_PY", "FORMA_BLENDER_PY"]
        .iter()
        .find_map(|k| std::env::var_os(k).filter(|v| !v.is_empty()))
        .map(PathBuf::from)
}

fn referee_script() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../bench/world/dynamics/referee.py")
        .canonicalize()
        .expect("referee script")
}

fn out_dir(name: &str) -> PathBuf {
    let d = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("idyn_referee")
        .join(name);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).expect("out dir");
    d
}

/// Run the referee; `None` when it cannot run here (reported as SKIPPED).
fn referee(test: &str, args: &[&str]) -> Option<Value> {
    let Some(py) = python() else {
        eprintln!(
            "SKIPPED {test}: no Python with mujoco (set FORMA_MUJOCO_PY or FORMA_BLENDER_PY)"
        );
        return None;
    };
    let out = Command::new(&py)
        .arg(referee_script())
        .args(args)
        .output()
        .expect("spawn python");
    let stdout = String::from_utf8_lossy(&out.stdout);
    if out.status.code() == Some(3) {
        eprintln!("SKIPPED {test}: {}", stdout.trim());
        return None;
    }
    assert!(
        out.status.success(),
        "referee failed: {}\n{}",
        stdout,
        String::from_utf8_lossy(&out.stderr)
    );
    let line = stdout.lines().last().expect("referee output");
    Some(serde_json::from_str(line).expect("referee json"))
}

fn unreal_character() -> Character {
    let f = fixtures::unreal();
    let r = map_roles(&f.dump, &Overrides::default());
    build_character(&f.dump, &r, &BuildOptions::default()).expect("build unreal rig")
}

fn random_quat(rng: &mut Rng, max_angle: f64) -> Quat {
    let axis = V3::new(rng.normal(), rng.normal(), rng.normal()).normalize_or(V3::Z);
    Quat::from_axis_angle(axis, rng.range(0.0, max_angle))
}

/// Seeded random states: base anywhere, any orientation; ball joints rotated up to 90° about
/// random axes; velocities and accelerations normal.
fn random_states(model: &Model, n: usize, seed: u64) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut rng = Rng::new(seed);
    let (mut qs, mut vs, mut as_) = (Vec::new(), Vec::new(), Vec::new());
    for _ in 0..n {
        let base = Pose::from_parts(
            V3::new(
                rng.range(-2.0, 2.0),
                rng.range(-2.0, 2.0),
                rng.range(0.0, 2.0),
            ),
            random_quat(&mut rng, std::f64::consts::PI),
        );
        let mut q = model.q_rest(base);
        for b in &model.bodies[1..] {
            let r = random_quat(&mut rng, std::f64::consts::FRAC_PI_2);
            q[b.qpos_adr..b.qpos_adr + 4].copy_from_slice(&[r.w, r.x, r.y, r.z]);
        }
        let mut v = vec![0.0; model.nv];
        let mut a = vec![0.0; model.nv];
        for i in 0..model.nv {
            let (sv, sa) = if i < 3 { (1.0, 5.0) } else { (3.0, 30.0) };
            v[i] = sv * rng.normal();
            a[i] = sa * rng.normal();
        }
        qs.extend(q);
        vs.extend(v);
        as_.extend(a);
    }
    (qs, vs, as_)
}

struct Case {
    name: &'static str,
    ch: Character,
    gravity: V3,
}

fn cases() -> Vec<Case> {
    let tilt = Quat::from_axis_angle(V3::new(1.0, 1.0, 0.0).normalize(), 30f64.to_radians());
    vec![
        Case {
            name: "mannequin_earth",
            ch: man_at(0.0, 0.0, 0.0),
            gravity: V3::new(0.0, 0.0, -G_EARTH),
        },
        Case {
            name: "rig_b_moon",
            ch: rig_b("b", Pose::IDENTITY),
            gravity: V3::new(0.0, 0.0, -G_MOON),
        },
        Case {
            name: "unreal_tilted",
            ch: unreal_character(),
            gravity: tilt * V3::new(0.0, 0.0, -G_EARTH),
        },
    ]
}

#[test]
fn rnea_matches_mujoco_on_random_states() {
    let per_case = 400;
    let mut total = 0usize;
    let mut worst_inv: f64 = 0.0;
    let mut worst_fwd: f64 = 0.0;
    let mut medians = Vec::new();
    let mut ran = false;
    for (ci, c) in cases().into_iter().enumerate() {
        let model = Model::build(&c.ch, &ModelOptions::new(c.gravity)).expect("model");
        let mut world = World::default();
        world.rules.gravity = c.gravity;
        let xml = export_model(&model, &c.ch, Some(&world), &MjcfOptions::default());
        let dir = out_dir(c.name);
        std::fs::write(dir.join("model.xml"), &xml).expect("write xml");
        let (q, v, a) = random_states(&model, per_case, 1000 + ci as u64);
        let mut tau = Vec::with_capacity(per_case * model.nv);
        for s in 0..per_case {
            let qs = &q[s * model.nq..(s + 1) * model.nq];
            let vs = &v[s * model.nv..(s + 1) * model.nv];
            let as_ = &a[s * model.nv..(s + 1) * model.nv];
            tau.extend(rnea::rnea(&model, qs, vs, as_, &[]));
        }
        let arr = |name: &str, w: usize, d: Vec<f64>| Array {
            name: name.into(),
            shape: vec![per_case, w],
            data: Data::F64(d),
        };
        write_npz(
            &dir.join("states.npz"),
            &[
                arr("qpos", model.nq, q),
                arr("qvel", model.nv, v),
                arr("qacc", model.nv, a),
                arr("qfrc", model.nv, tau),
            ],
        )
        .expect("npz");
        let Some(r) = referee(
            "rnea_matches_mujoco_on_random_states",
            &[
                "random",
                "--dir",
                dir.to_str().expect("utf8"),
                "--fwd",
                "34",
            ],
        ) else {
            return;
        };
        ran = true;
        let inv = &r["inverse_rel_err"];
        let fwd = &r["forward_roundtrip_rel_err"];
        println!(
            "T12 random {}: nv={} n={} inverse rel err max {:.3e} median {:.3e} p99 {:.3e}; \
             forward round trip n={} max {:.3e} median {:.3e}",
            c.name,
            model.nv,
            inv["n"],
            inv["max"].as_f64().unwrap_or(f64::NAN),
            inv["median"].as_f64().unwrap_or(f64::NAN),
            inv["p99"].as_f64().unwrap_or(f64::NAN),
            fwd["n"],
            fwd["max"].as_f64().unwrap_or(f64::NAN),
            fwd["median"].as_f64().unwrap_or(f64::NAN),
        );
        total += inv["n"].as_u64().unwrap_or(0) as usize;
        worst_inv = worst_inv.max(inv["max"].as_f64().unwrap_or(f64::INFINITY));
        worst_fwd = worst_fwd.max(fwd["max"].as_f64().unwrap_or(f64::INFINITY));
        medians.push(inv["median"].as_f64().unwrap_or(f64::NAN));
    }
    if !ran {
        return;
    }
    println!(
        "T12 random total n={total}: inverse max rel err {worst_inv:.3e}, forward max {worst_fwd:.3e}"
    );
    assert!(total >= 1000, "only {total} states");
    assert!(worst_inv <= 1e-6, "inverse rel err {worst_inv:.3e} > 1e-6");
    assert!(
        worst_fwd <= 1e-6,
        "forward round trip rel err {worst_fwd:.3e} > 1e-6"
    );
}

fn planned(world: &World, ch: &Character, actions: &[Action]) -> forma_world::skeleton::MotionClip {
    plan(world, ch, actions, &PlanOptions::default())
        .expect("plan")
        .clip
}

fn clip_check(name: &str, world: &World, ch: &Character, actions: &[Action]) -> Option<Value> {
    let clip = planned(world, ch, actions);
    let lab = labels(&clip, world, ch).expect("labels");
    let dir = out_dir(&format!("clip_{name}"));
    let model = &lab.dynamics.model;
    let xml = export_model(model, ch, Some(world), &MjcfOptions::default());
    std::fs::write(dir.join(format!("{name}.xml")), xml).expect("xml");
    lab.write(&dir, name).expect("labels write");
    let r = referee(
        "labels_match_mujoco_along_clips",
        &["clip", "--dir", dir.to_str().expect("utf8"), "--stem", name],
    )?;
    let g = |path: &[&str]| -> f64 {
        let mut v = &r;
        for k in path {
            v = &v[*k];
        }
        v.as_f64().unwrap_or(f64::NAN)
    };
    println!(
        "T12 clip {name}: rows {} | FK site err max {:.2e} m | inverse-with-contacts rel err max \
         {:.3e} median {:.3e} | forward qacc rel err max {:.3e} median {:.3e}",
        r["rows"],
        g(&["fk_site_err_m", "max"]),
        g(&["inverse_with_contacts_rel_err", "max"]),
        g(&["inverse_with_contacts_rel_err", "median"]),
        g(&["forward_qacc_rel_err", "max"]),
        g(&["forward_qacc_rel_err", "median"]),
    );
    if let Some(h) = r["open_loop_by_horizon"].as_object() {
        for (k, v) in h {
            println!(
                "    open loop {k}: windows {} | root drift median {:.2e} max {:.2e} m | joint \
                 RMS median {:.2e} max {:.2e} deg | worst joint max {:.2e} deg",
                v["root_pos_err_m"]["n"],
                v["root_pos_err_m"]["median"].as_f64().unwrap_or(f64::NAN),
                v["root_pos_err_m"]["max"].as_f64().unwrap_or(f64::NAN),
                v["joint_rms_err_deg"]["median"]
                    .as_f64()
                    .unwrap_or(f64::NAN),
                v["joint_rms_err_deg"]["max"].as_f64().unwrap_or(f64::NAN),
                v["joint_max_err_deg"]["max"].as_f64().unwrap_or(f64::NAN),
            );
        }
    }
    Some(r)
}

#[test]
fn labels_match_mujoco_along_clips() {
    let flat = world(vec![centred(floor())], G_EARTH);
    let ch = man_at(0.0, 0.0, 0.0);
    let cases: Vec<(&str, World, Character, Vec<Action>)> = vec![
        (
            "stand_still",
            flat.clone(),
            ch.clone(),
            vec![Action::Wait { seconds: 1.0 }],
        ),
        (
            "flat_walk",
            flat,
            ch,
            vec![Action::Walk {
                to: Target::Point(V3::new(3.0, 0.0, 0.0)),
                speed: forma_world::motion::Speed::Auto,
            }],
        ),
        (
            // A clip with a flight phase (the planner's jump down from a 0.6 m box).
            "jump_down_earth",
            world(
                vec![
                    centred(floor()),
                    centred(stat(
                        "box",
                        V3::new(-0.4, -0.4, 0.0),
                        V3::new(0.4, 0.4, 0.6),
                    )),
                ],
                G_EARTH,
            ),
            man_at(0.0, 0.0, 0.6),
            vec![Action::Jump {
                to: Target::Point(V3::new(0.9, 0.0, 0.0)),
            }],
        ),
        (
            "rig_b_walk_moon",
            world(vec![centred(floor())], G_MOON),
            rig_b("b", Pose::from_parts(V3::ZERO, Quat::IDENTITY)),
            vec![Action::Walk {
                to: Target::Point(V3::new(3.0, 0.0, 0.0)),
                speed: forma_world::motion::Speed::Auto,
            }],
        ),
    ];
    for (name, w, c, acts) in cases {
        let Some(r) = clip_check(name, &w, &c, &acts) else {
            return;
        };
        let fk = r["fk_site_err_m"]["max"].as_f64().unwrap_or(f64::INFINITY);
        let inv = r["inverse_with_contacts_rel_err"]["max"]
            .as_f64()
            .unwrap_or(f64::INFINITY);
        let fwd = r["forward_qacc_rel_err"]["max"]
            .as_f64()
            .unwrap_or(f64::INFINITY);
        assert!(fk <= 1e-9, "{name}: contact-site FK differs by {fk:.3e} m");
        assert!(
            inv <= 1e-6,
            "{name}: inverse with contacts rel err {inv:.3e}"
        );
        assert!(fwd <= 1e-6, "{name}: forward qacc rel err {fwd:.3e}");
    }
}
