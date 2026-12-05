//! Verifier helper: dump the track's own numbers and data for independent checking.
//!
//! ```text
//! figure-verify-dump dump  <out_dir> <statements-file>   # one statement per line
//! figure-verify-dump pose  <statement> <pose.json> <out.json>
//! figure-verify-dump time  <statements-file>             # build_ms per statement
//! figure-verify-dump brief <statement>                   # the `ask` report text
//! figure-verify-dump rig   <statement> <out.json>        # RigDump handed to the planner
//! ```
//!
//! `pose.json`: `{"pose_name": {"bone": [ax, ay, az, angle_deg], ...}, ...}`; rotations are in
//! armature space about the bone's rest head, applied on top of the parent (the track's
//! `skin::Pose` convention). Output: per pose, DQS and LBS vertex positions.

use std::fs;
use std::path::PathBuf;

use forma_figure::figure::{Figure, Prep};
use forma_figure::math::{Quat, V3};
use forma_figure::skin;
use forma_figure::FigureSpec;
use serde_json::{json, Value};

fn build(prep: &Prep, stmt: &str) -> Figure {
    let spec = FigureSpec::parse(stmt).expect("statement parses");
    forma_figure::build(prep, &spec).expect("figure builds")
}

fn theirs(f: &Figure) -> Value {
    let a = &f.anthro;
    let t = &f.targets;
    json!({
        "statement": f.spec.statement(),
        "targets": {"stature": t.stature, "mass": t.mass, "shoulders": t.shoulders,
                    "hips": t.hips, "legs": t.legs, "arms": t.arms, "feet": t.feet,
                    "age": t.age},
        "anthro": {"stature": a.stature, "mass": a.mass, "volume": a.volume,
                   "crotch_height": a.crotch_height, "biacromial": a.biacromial,
                   "hip_breadth": a.hip_breadth, "acromion_radiale": a.acromion_radiale,
                   "radiale_stylion": a.radiale_stylion, "chest_circ": a.chest_circ,
                   "waist_circ": a.waist_circ, "bideltoid": a.bideltoid,
                   "foot_length": a.foot_length, "hand_length": a.hand_length,
                   "eye_height": a.eye_height, "com_height": a.com_height,
                   "arm_reach": a.arm_reach, "knee_height": a.knee_height,
                   "hip_joint_height": a.hip_joint_height},
        "solve": {"params": f.solve.params.to_vec(), "extrapolated": f.solve.extrapolated,
                  "at_bound": f.solve.at_bound, "iterations": f.solve.iterations,
                  "residuals": f.solve.residuals.iter().map(|r| json!([r.name, r.target, r.got])).collect::<Vec<_>>()},
        "segments": f.mass.segments.iter().map(|s| json!({"segment": format!("{:?}", s.segment),
                    "volume": s.volume, "mass": s.mass, "com": [s.com.x, s.com.y, s.com.z]})).collect::<Vec<_>>(),
        "defects": f.defects().iter().map(|d| format!("{} {}", d.code, d.message)).collect::<Vec<_>>(),
        "limits": f.limits.iter().map(|l| format!("{:?}", l)).collect::<Vec<_>>(),
        "build_ms": f.build_ms,
    })
}

fn lines(path: &str) -> Vec<String> {
    fs::read_to_string(path)
        .expect("statements file")
        .lines()
        .map(str::trim)
        .filter(|l| !l.is_empty() && !l.starts_with('#'))
        .map(String::from)
        .collect()
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let prep = Prep::load_default().expect("assets (FORMA_FIGURE_ASSETS)");
    match a.first().map(String::as_str) {
        Some("dump") => {
            let out = PathBuf::from(&a[1]);
            for (i, stmt) in lines(&a[2]).iter().enumerate() {
                let f = build(&prep, stmt);
                let d = out.join(format!("{i:03}"));
                fs::create_dir_all(&d).expect("dir");
                forma_figure::export::write_exchange(&d.join("fig.json"), &f, "fig")
                    .expect("exchange");
                fs::write(d.join("their.json"), theirs(&f).to_string()).expect("their");
                eprintln!("{i:03} {stmt} {:.0} ms", f.build_ms);
            }
        }
        Some("pose") => {
            let f = build(&prep, &a[1]);
            let poses: Value =
                serde_json::from_str(&fs::read_to_string(&a[2]).expect("pose file")).expect("json");
            let mut out = serde_json::Map::new();
            for (pname, bones) in poses.as_object().expect("object") {
                let mut p = skin::Pose::rest(f.skeleton.bones.len());
                for (bn, v) in bones.as_object().expect("object") {
                    let v: Vec<f64> = v
                        .as_array()
                        .expect("array")
                        .iter()
                        .map(|x| x.as_f64().expect("num"))
                        .collect();
                    let i = f.skeleton.index(bn).expect("bone name");
                    p.delta[i] = Quat::from_axis_angle(
                        V3::new(v[0], v[1], v[2]).normalize_or(V3::X),
                        v[3].to_radians(),
                    );
                }
                let m = skin::matrices(&f.skeleton, &p);
                let dq = skin::dqs(&f.positions, &f.weights, &m);
                let lb = skin::lbs(&f.positions, &f.weights, &m);
                let arr = |v: &[V3]| v.iter().map(|p| json!([p.x, p.y, p.z])).collect::<Vec<_>>();
                out.insert(pname.clone(), json!({"dqs": arr(&dq), "lbs": arr(&lb)}));
            }
            fs::write(&a[3], Value::Object(out).to_string()).expect("write");
        }
        Some("time") => {
            for stmt in lines(&a[1]) {
                let t = std::time::Instant::now();
                let f = build(&prep, &stmt);
                println!(
                    "{:.1} {:.1} {}",
                    f.build_ms,
                    t.elapsed().as_secs_f64() * 1e3,
                    stmt
                );
            }
        }
        Some("brief") => {
            let f = build(&prep, &a[1]);
            print!("{}", forma_figure::report::brief(&f, "ann", f.defects().len()));
        }
        Some("rig") => {
            use forma_world::math::{Pose, Quat as WQ, V3 as WV};
            let facing_x = Pose::from_parts(WV::ZERO, WQ::from_rotation_z(std::f64::consts::FRAC_PI_2));
            let fc = forma_world::figure::make(&prep, "f", &a[1], facing_x).expect("character");
            let d = forma_world::figure::rig_dump(&fc.figure, "f", facing_x);
            let ch = &fc.character;
            let bones: Vec<Value> = d
                .bones
                .iter()
                .map(|b| {
                    let q = b.rest.rotation;
                    let t = b.rest.translation;
                    json!({"name": b.name, "parent": b.parent, "head": [b.head.x, b.head.y, b.head.z],
                           "tail": [b.tail.x, b.tail.y, b.tail.z], "rest_t": [t.x, t.y, t.z],
                           "rest_q_xyzw": [q.x, q.y, q.z, q.w], "deform": b.use_deform,
                           "skin_radius": b.skin_radius})
                })
                .collect();
            let joints: Vec<Value> = ch
                .skeleton
                .joints
                .iter()
                .map(|j| json!({"name": j.name, "parent": j.parent, "role": format!("{:?}", j.role)}))
                .collect();
            fs::write(
                &a[2],
                json!({"bones": bones,
                       "sole_points": d.sole_points.iter().map(|(n,p)| json!([n, [p.x,p.y,p.z]])).collect::<Vec<_>>(),
                       "character": {"height": ch.height, "leg_length": ch.leg_length,
                                     "notes": ch.notes, "joints": joints},
                       "settled": format!("{:?}", fc.settled)})
                .to_string(),
            )
            .expect("write");
        }
        _ => eprintln!("usage: see source header"),
    }
}
