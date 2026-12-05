//! Projection of real motion capture (CMU clips exported by
//! `bench/world/dynamics/mocap_export.py`) retargeted onto the mannequin. Diagnostic, ignored
//! by default:
//!
//! ```text
//! WBTO_MOCAP=/path/to/dir_with_json [WBTO_ONLY=16_15] [WBTO_OUT=/tmp/x] \
//!   cargo test --release -p forma-world --test wbto_mocap -- --ignored --nocapture
//! ```
//!
//! Retarget (direction-preserving, no IK): the two characters' rest frames are aligned by the
//! hip line and the up axis; every mapped mannequin bone gets the capture bone's world
//! rotation-from-rest `D(t)` applied after the shortest arc `S` that takes the mannequin's
//! rest bone direction onto the capture's (`W(t) = D(t) S W_rest`), so bone directions match
//! the capture; feet and toes instead map the mannequin's flat rest sole onto the capture's
//! fitted rest sole frame; the pelvis follows the capture root, translated by the leg-length
//! ratio; the clip is lifted so that the median over frames of the lowest contact point is on
//! the floor. Contacts come
//! from the lint's auto-labelling (`Schedule::auto`) with height and speed tolerances widened
//! to the retarget's error. The retargeted clip is the reference;
//! its own inconsistencies (foot skate, penetration, scale) are what the projection removes.

mod idyn_common;
mod motion_support;
mod wbto_common;

use std::collections::BTreeMap;
use std::path::PathBuf;

use forma_world::idyn::labels::{from_dynamics, labels};
use forma_world::idyn::mjcf::{export_model, MjcfOptions};
use forma_world::idyn::HumanStrength;
use forma_world::lint::Thresholds;
use forma_world::math::{Pose, Quat, V3};
use forma_world::skeleton::{Character, MotionClip, Role};
use forma_world::wbto::metrics::projected_dynamics;
use forma_world::wbto::{Options, Schedule};
use motion_support::*;
use serde_json::Value;
use wbto_common::*;

fn env(k: &str) -> Option<String> {
    std::env::var(k).ok().filter(|v| !v.is_empty())
}

struct Capture {
    id: String,
    kind: String,
    fps: f64,
    names: Vec<String>,
    rest_head: Vec<V3>,
    rest_tail: Vec<V3>,
    head: Vec<Vec<V3>>,
    rot: Vec<Vec<Quat>>,
    /// Rest sole frames: (side, foot or toes) → (downward normal, forward).
    sole: BTreeMap<(char, bool), (V3, V3)>,
}

fn v3(v: &Value) -> V3 {
    V3::new(
        v[0].as_f64().unwrap_or(0.0),
        v[1].as_f64().unwrap_or(0.0),
        v[2].as_f64().unwrap_or(0.0),
    )
}

fn load(path: &std::path::Path) -> Capture {
    let v: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("read")).expect("json");
    let arr = |k: &str| v[k].as_array().cloned().unwrap_or_default();
    let names = arr("names")
        .iter()
        .map(|x| x.as_str().unwrap_or("").to_string())
        .collect();
    let rest_head = arr("rest_head").iter().map(v3).collect();
    let rest_tail = arr("rest_tail").iter().map(v3).collect();
    let head = arr("head")
        .iter()
        .map(|f| f.as_array().expect("frame").iter().map(v3).collect())
        .collect();
    let rot = arr("rot")
        .iter()
        .map(|f| {
            f.as_array()
                .expect("frame")
                .iter()
                .map(|m| {
                    let e: Vec<f64> = m
                        .as_array()
                        .expect("mat")
                        .iter()
                        .map(|x| x.as_f64().unwrap_or(0.0))
                        .collect();
                    // Row-major 3×3 → columns.
                    let mat = forma_world::math::M3::from_cols(
                        V3::new(e[0], e[3], e[6]),
                        V3::new(e[1], e[4], e[7]),
                        V3::new(e[2], e[5], e[8]),
                    );
                    Quat::from_mat3(&mat).normalize()
                })
                .collect()
        })
        .collect();
    let mut sole = BTreeMap::new();
    for side in ['L', 'R'] {
        let sv = &v["sole"][side.to_string()];
        sole.insert((side, false), (v3(&sv["n_foot"]), v3(&sv["fwd"])));
        sole.insert((side, true), (v3(&sv["n_toe"]), v3(&sv["fwd_toe"])));
    }
    Capture {
        sole,
        id: v["id"].as_str().unwrap_or("").to_string(),
        kind: v["kind"].as_str().unwrap_or("").to_string(),
        fps: v["fps"].as_f64().unwrap_or(24.0),
        names,
        rest_head,
        rest_tail,
        head,
        rot,
    }
}

/// Capture bone per mannequin role (CMU ASF names).
fn mapping() -> Vec<(Role, &'static str)> {
    vec![
        (Role::Spine, "lowerback"),
        (Role::Chest, "upperback"),
        (Role::UpperChest, "thorax"),
        (Role::Neck, "lowerneck"),
        (Role::Head, "head"),
        (Role::LeftShoulder, "lclavicle"),
        (Role::LeftUpperArm, "lhumerus"),
        (Role::LeftLowerArm, "lradius"),
        (Role::LeftHand, "lhand"),
        (Role::RightShoulder, "rclavicle"),
        (Role::RightUpperArm, "rhumerus"),
        (Role::RightLowerArm, "rradius"),
        (Role::RightHand, "rhand"),
        (Role::LeftUpperLeg, "lfemur"),
        (Role::LeftLowerLeg, "ltibia"),
        (Role::LeftFoot, "lfoot"),
        (Role::LeftToes, "ltoes"),
        (Role::RightUpperLeg, "rfemur"),
        (Role::RightLowerLeg, "rtibia"),
        (Role::RightFoot, "rfoot"),
        (Role::RightToes, "rtoes"),
    ]
}

/// Orthonormal frame (columns right, forward, up) from a right-pointing vector and up.
fn frame(right: V3, up: V3) -> Quat {
    let u = up.normalize();
    let r = (right - u * right.dot(u)).normalize();
    let f = u.cross(r);
    Quat::from_mat3(&forma_world::math::M3::from_cols(r, f, u)).normalize()
}

fn retarget(cap: &Capture, ch: &Character) -> MotionClip {
    let sk = &ch.skeleton;
    let idx: BTreeMap<&str, usize> = cap
        .names
        .iter()
        .enumerate()
        .map(|(i, n)| (n.as_str(), i))
        .collect();
    let c = |n: &str| idx[n];
    let up = V3::Z;
    let rest = sk.fk(&sk.rest_frame(ch.root_rest));
    let jr = |r: Role| sk.joint(r).expect("role");
    // Align the capture's world to the mannequin's by the hip line (left → right) and up.
    let f_c = frame(cap.rest_head[c("rfemur")] - cap.rest_head[c("lfemur")], up);
    let f_m = frame(
        rest[jr(Role::RightUpperLeg)].translation - rest[jr(Role::LeftUpperLeg)].translation,
        up,
    );
    let a = f_m * f_c.inverse();
    let bone = |i: usize| (cap.rest_tail[i] - cap.rest_head[i]).length();
    let scale = (rest[jr(Role::LeftUpperLeg)].translation - rest[jr(Role::LeftFoot)].translation)
        .length()
        / (bone(c("lfemur")) + bone(c("ltibia")));
    // Per mapped joint: S taking the mannequin's rest bone direction onto the capture's.
    let mut map: BTreeMap<usize, (usize, Quat)> = BTreeMap::new();
    // Feet and toes: S takes the mannequin's rest sole frame (flat, facing forward) onto the
    // capture's rest sole frame, so a flat capture foot gives a flat mannequin foot.
    let fwd_m = ch.root_rest.rotation.mul_vec3(ch.forward);
    let sole_m = frame(fwd_m.cross(up), up);
    let soles = [
        (Role::LeftFoot, ('L', false)),
        (Role::LeftToes, ('L', true)),
        (Role::RightFoot, ('R', false)),
        (Role::RightToes, ('R', true)),
    ];
    for (role, mut name) in mapping() {
        // Without an upper chest the chest bone spans the capture's upper back and thorax.
        if role == Role::Chest && sk.joint(Role::UpperChest).is_none() {
            name = "thorax";
        }
        let (Some(j), Some(&ci)) = (sk.joint(role), idx.get(name)) else {
            continue;
        };
        let d_m = rest[j].rotation.mul_vec3(V3::Y);
        let d_c = a.mul_vec3(cap.rest_tail[ci] - cap.rest_head[ci]);
        let sole = soles
            .iter()
            .find(|(r, _)| *r == role)
            .and_then(|(_, key)| cap.sole.get(key));
        let s = if let Some(&(n, f)) = sole {
            let (n, f) = (a.mul_vec3(n), a.mul_vec3(f));
            frame(f.cross(-n), -n) * sole_m.inverse()
        } else if d_c.length() > 1e-6 {
            Quat::from_rotation_arc(d_m.normalize(), d_c.normalize())
        } else {
            Quat::IDENTITY
        };
        map.insert(j, (ci, s));
    }
    let hips = jr(Role::Hips);
    let root_c = c("root");
    let n = cap.head.len();
    let p0 = a.mul_vec3(cap.head[0][root_c]);
    let hips_rest = rest[hips].translation;
    let mut frames = Vec::with_capacity(n);
    for t in 0..n {
        let mut fr = sk.rest_frame(ch.root_rest);
        let mut world: Vec<Pose> = Vec::with_capacity(sk.joints.len());
        for (j, jt) in sk.joints.iter().enumerate() {
            let parent = jt.parent.map_or(ch.root_rest, |p| world[p]);
            let base = parent * jt.rest_local;
            let target_rot = if j == hips {
                Some(a * cap.rot[t][root_c] * a.inverse() * rest[hips].rotation)
            } else {
                map.get(&j)
                    .map(|&(ci, s)| a * cap.rot[t][ci] * a.inverse() * s * rest[j].rotation)
            };
            if let Some(w) = target_rot {
                fr.rot[j] = (base.rotation.inverse() * w).normalize();
            }
            if j == hips {
                let p = a.mul_vec3(cap.head[t][root_c]);
                let target = V3::new(
                    hips_rest.x + scale * (p.x - p0.x),
                    hips_rest.y + scale * (p.y - p0.y),
                    scale * p.z,
                );
                fr.loc[j] = base.inverse().transform_point(target);
            }
            world.push(base * Pose::from_parts(fr.loc[j], fr.rot[j]));
        }
        frames.push(fr);
    }
    // Lift (or lower) so the stance foot is on the floor: the median over frames of each
    // frame's lowest contact point goes to zero (some foot is in stance in most frames).
    let mut lows: Vec<f64> = frames
        .iter()
        .map(|fr| {
            let w = sk.fk(fr);
            sk.contact_positions(&w)
                .iter()
                .fold(f64::INFINITY, |m, p| m.min(p.z))
        })
        .collect();
    lows.sort_by(f64::total_cmp);
    let low = lows[lows.len() / 2];
    for fr in &mut frames {
        let w = sk.fk(fr);
        let parent = sk.joints[hips].parent.map_or(ch.root_rest, |p| w[p]);
        let d = (parent * sk.joints[hips].rest_local)
            .rotation
            .inverse()
            .mul_vec3(V3::new(0.0, 0.0, -low));
        fr.loc[hips] += d;
    }
    MotionClip {
        character: ch.name.clone(),
        fps: cap.fps,
        frame_start: 1,
        frames,
        contacts: Vec::new(),
        phases: Vec::new(),
        props: None,
        seed: 0,
    }
}

#[test]
#[ignore = "diagnostic: needs exported mocap JSON (WBTO_MOCAP) and minutes per clip"]
fn mocap_clips() {
    let Some(dir) = env("WBTO_MOCAP").map(PathBuf::from) else {
        eprintln!("SKIPPED wbto_mocap: set WBTO_MOCAP to a directory of exported clips");
        return;
    };
    let only = env("WBTO_ONLY");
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
    let mut files: Vec<PathBuf> = std::fs::read_dir(&dir)
        .expect("dir")
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|x| x == "json"))
        .collect();
    files.sort();
    let w = centred_world(world(vec![floor()], 9.80665));
    let ch = man_at(0.0, 0.0, 0.0);
    for f in files {
        let cap = load(&f);
        if only
            .as_ref()
            .is_some_and(|o| !o.split(',').any(|x| x == cap.id))
        {
            continue;
        }
        let clip = retarget(&cap, &ch);
        if env("WBTO_DEBUG").is_some() {
            for f in [0, clip.frames.len() / 2] {
                let wpos = ch.skeleton.fk(&clip.frames[f]);
                let hs: Vec<String> = ch
                    .skeleton
                    .contact_positions(&wpos)
                    .iter()
                    .map(|p| format!("{:.3}", p.z))
                    .collect();
                println!("frame {f} contact heights {hs:?}");
            }
        }
        // Contact labelling of the retargeted capture (an input to the projection, not a
        // judge): the lint's auto-labeller with tolerances widened to the retarget's error
        // (the mannequin's feet sit within a few cm of where the capture's were).
        let label_th = Thresholds {
            contact_height: 0.03,
            contact_exit_height: 0.04,
            contact_speed: 0.25,
            contact_exit_speed: 0.35,
            ..Thresholds::default()
        };
        let sched = Schedule::auto(&w, &ch, &clip, &label_th);
        let stem = format!("mocap_{}_{}", cap.kind, cap.id);
        println!(
            "{stem}: {} frames, {} contact spans",
            clip.frames.len(),
            sched.spans.len()
        );
        let (row, proj) = run(&stem, &w, &ch, &clip, &sched, &opts);
        print_row(&row);
        if let (Some(d), Some(pr)) = (out.as_ref(), proj.as_ref()) {
            std::fs::create_dir_all(d).expect("out dir");
            let xml = export_model(&pr.model, &pr.character, Some(&w), &MjcfOptions::default());
            std::fs::write(d.join(format!("{stem}.xml")), &xml).expect("xml");
            let dy = projected_dynamics(pr, &w);
            let lab = from_dynamics(
                dy,
                &pr.internal,
                &w,
                &pr.character,
                &HumanStrength::default(),
            );
            lab.write(d, &stem).expect("labels");
            let mut rc = clip.clone();
            rc.contacts = sched.spans.clone();
            if let Ok(l0) = labels(&rc, &w, &pr.character) {
                std::fs::write(d.join(format!("{stem}_ref.xml")), &xml).expect("xml");
                l0.write(d, &format!("{stem}_ref")).expect("labels ref");
            }
        }
    }
}
