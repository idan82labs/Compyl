//! Verifier helper: dump the track's own numbers and data for independent checking.
//!
//! ```text
//! figure-verify-dump dump  <out_dir> <statements-file>   # one statement per line
//! figure-verify-dump pose  <statement> <pose.json> <out.json>
//! figure-verify-dump time  <statements-file>             # build_ms per statement
//! figure-verify-dump brief <statement>                   # the `ask` report text
//! figure-verify-dump rig   <statement> <out.json>        # RigDump handed to the planner
//! figure-verify-dump walk  <statement> <dist>...          # min pelvis / rest over a planned walk
//! figure-verify-dump walkjson <rig.json> <dist>...        # same, from a dumped rig file
//! figure-verify-dump perturb  <rig.json> <dist>           # same rig, tiny rigid moves
//! figure-verify-dump prune    <rig.json> <out.json>       # keep only role bones (+ their soles)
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

use verify_walk as walk;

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
        "girths": f.girths.to_vec(),
        "plausibility": f.plausibility.to_vec(),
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
    // Loaded on first use: the rig-file commands (walkjson, perturb, prune) need no assets.
    let prep = std::cell::LazyCell::new(|| Prep::load_default().expect("assets (FORMA_FIGURE_ASSETS)"));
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
            let mut ov = forma_world::rig::Overrides::default();
            for r in &fc.settled {
                let bone = forma_world::figure::CONSTRUCTION_ROLES
                    .iter()
                    .find(|(x, _)| x == r)
                    .map(|(_, b)| (*b).to_string())
                    .expect("construction role");
                ov.roles.insert(*r, bone);
            }
            let doc = walk::dump_json(&d, &ov, fc.figure.anthro.mass);
            fs::write(&a[2], serde_json::to_string_pretty(&doc).expect("json")).expect("write");
            // Same character from the file?
            let (_, ch) = walk::load(&doc);
            println!(
                "dumped {} bones; height {:.4} vs {:.4}, leg {:.4} vs {:.4}",
                d.bones.len(), ch.height, fc.character.height, ch.leg_length, fc.character.leg_length
            );
        }
        Some("walk") => {
            use forma_world::math::{Pose, Quat as WQ, V3 as WV};
            let facing_x = Pose::from_parts(WV::ZERO, WQ::from_rotation_z(std::f64::consts::FRAC_PI_2));
            let fc = forma_world::figure::make(&prep, "f", &a[1], facing_x).expect("character");
            for d in &a[2..] {
                let dist: f64 = d.parse().expect("distance");
                match walk::walk(&fc.character, dist) {
                    Ok((r, loc, root)) => println!("{} dist {dist} min_pelvis/rest {r:.3} f0 hips loc ({:.3},{:.3},{:.3}) root ({:.3},{:.3},{:.3})",
                        a[1], loc.x, loc.y, loc.z, root.x, root.y, root.z),
                    Err(e) => println!("{} dist {dist} plan error {e}", a[1]),
                }
            }
        }
        Some("walkjson") => {
            let doc: Value = serde_json::from_str(&fs::read_to_string(&a[1]).expect("rig")).expect("json");
            let (d, ch) = walk::load(&doc);
            println!("{} bones, height {:.4} leg {:.4} notes {:?}", d.bones.len(), ch.height, ch.leg_length, ch.notes);
            for x in &a[2..] {
                let dist: f64 = x.parse().expect("distance");
                match walk::walk(&ch, dist) {
                    Ok((r, loc, root)) => println!("dist {dist} min_pelvis/rest {r:.3} f0 hips loc ({:.3},{:.3},{:.3}) root ({:.3},{:.3},{:.3})", loc.x, loc.y, loc.z, root.x, root.y, root.z),
                    Err(e) => println!("dist {dist} plan error {e}"),
                }
            }
        }
        Some("perturb") => {
            use forma_world::math::V3 as WV;
            let doc: Value = serde_json::from_str(&fs::read_to_string(&a[1]).expect("rig")).expect("json");
            let dist: f64 = a[2].parse().expect("distance");
            let run = |label: &str, doc: &Value| {
                let (_, ch) = walk::load(doc);
                match walk::walk(&ch, dist) {
                    Ok((r, _, _)) => println!("{label:40} min_pelvis/rest {r:.3}"),
                    Err(e) => println!("{label:40} plan error {e}"),
                }
            };
            run("as dumped", &doc);
            // Rigid translation of every armature-space point (bones, rest frames, soles).
            for dz in [1e-9, 1e-6, 1e-4, -1e-4, 1e-3] {
                let mut d = doc.clone();
                let sh = WV::new(0.0, dz, 0.0);
                for b in d["bones"].as_array_mut().expect("bones") {
                    for k in ["head", "tail", "rest_t"] {
                        let v = b[k].as_array().expect("v").iter().map(|x| x.as_f64().expect("f")).collect::<Vec<_>>();
                        b[k] = json!([v[0] + sh.x, v[1] + sh.y, v[2] + sh.z]);
                    }
                }
                for s in d["sole_points"].as_array_mut().expect("soles") {
                    let v = s[1].as_array().expect("v").iter().map(|x| x.as_f64().expect("f")).collect::<Vec<_>>();
                    s[1] = json!([v[0] + sh.x, v[1] + sh.y, v[2] + sh.z]);
                }
                run(&format!("all points moved {dz:e} m along armature Y"), &d);
            }
            for dm in [-0.5, 0.5, 2.0] {
                let mut d = doc.clone();
                d["mass"] = json!(doc["mass"].as_f64().expect("mass") + dm);
                run(&format!("mass {dm:+} kg"), &d);
            }
        }
        Some("prune") => {
            let doc: Value = serde_json::from_str(&fs::read_to_string(&a[1]).expect("rig")).expect("json");
            let (d, ch) = walk::load(&doc);
            let keep: std::collections::BTreeSet<String> = ch.skeleton.joints.iter().map(|j| j.name.clone()).collect();
            let parent: std::collections::BTreeMap<String, Option<String>> = d.bones.iter().map(|b| (b.name.clone(), b.parent.clone())).collect();
            let kept_anc = |mut n: Option<String>| {
                while let Some(x) = n.clone() {
                    if keep.contains(&x) { return Some(x); }
                    n = parent.get(&x).cloned().flatten();
                }
                None
            };
            let mut out = doc.clone();
            let bones: Vec<Value> = doc["bones"].as_array().expect("bones").iter()
                .filter(|b| keep.contains(b["name"].as_str().expect("n")))
                .map(|b| { let mut b = b.clone(); let p = kept_anc(b["parent"].as_str().map(String::from)); b["parent"] = json!(p); b })
                .collect();
            out["bones"] = json!(bones);
            let soles: Vec<Value> = doc["sole_points"].as_array().expect("s").iter().map(|s| {
                let n = s[0].as_str().expect("n").to_string();
                let k = if keep.contains(&n) { Some(n) } else { kept_anc(Some(n)) };
                json!([k, s[1].clone()])
            }).collect();
            out["sole_points"] = json!(soles);
            // Every role stated: the pruned skeleton has no fingers for the mapper to find hands.
            out["overrides"] = json!(forma_world::figure::CONSTRUCTION_ROLES
                .iter()
                .map(|(r, b)| (format!("{r:?}"), json!(b)))
                .collect::<serde_json::Map<_, _>>());
            fs::write(&a[2], serde_json::to_string_pretty(&out).expect("json")).expect("write");
            println!("kept {} of {} bones: {:?}", bones.len(), d.bones.len(), keep);
        }
        _ => eprintln!("usage: see source header"),
    }
}
