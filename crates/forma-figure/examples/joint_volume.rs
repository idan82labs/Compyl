//! Engine-posed meshes for the verifier's deformation referee
//! (`bench/world/figures/verify/deform_indep.py`, run unchanged by
//! `bench/world/figures/joint_volume.py`).
//!
//! `joint_volume export <statement> <fig.json>` — build and write the exchange file.
//! `joint_volume pose <statement> <poses.json> <out.json>` — for every pose of a
//! `poses.py` file (bone → [ax, ay, az, deg] in armature space about the bone's rest head),
//! the shipping deformation (dual quaternion + contact pass) and dual quaternion alone:
//! `{pose: {"contact": [[x,y,z]…], "dqs": […]}}`.

use std::fs;

use forma_figure::figure::Prep;
use forma_figure::math::{Quat, V3};
use forma_figure::quality::{Deformer, Method};
use forma_figure::skin::Pose;
use forma_figure::FigureSpec;
use serde_json::{json, Value};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let prep = Prep::load_default().expect("assets");
    let f = forma_figure::build(&prep, &FigureSpec::parse(&a[1]).expect("spec")).expect("build");
    match a[0].as_str() {
        "export" => {
            forma_figure::export::write_exchange(std::path::Path::new(&a[2]), &f, "fig")
                .expect("exchange");
        }
        "pose" => {
            let poses: Value =
                serde_json::from_str(&fs::read_to_string(&a[2]).expect("poses")).expect("json");
            let d = Deformer::new(&f);
            let arr = |v: &[V3]| v.iter().map(|p| json!([p.x, p.y, p.z])).collect::<Vec<_>>();
            let mut out = serde_json::Map::new();
            for (name, bones) in poses.as_object().expect("object") {
                let mut p = Pose::rest(f.skeleton.bones.len());
                let mut centre = V3::ZERO;
                for (bn, v) in bones.as_object().expect("object") {
                    let v: Vec<f64> = v
                        .as_array()
                        .expect("array")
                        .iter()
                        .map(|x| x.as_f64().expect("num"))
                        .collect();
                    let i = f.skeleton.index(bn).expect("bone");
                    p.delta[i] = Quat::from_axis_angle(
                        V3::new(v[0], v[1], v[2]).normalize_or(V3::X),
                        v[3].to_radians(),
                    );
                    centre = f.skeleton.bones[i].head;
                }
                out.insert(
                    name.clone(),
                    json!({
                        "contact": arr(&d.deform(&p, Method::Contact, centre)),
                        "dqs": arr(&d.deform(&p, Method::Dqs, centre)),
                    }),
                );
            }
            fs::write(&a[3], Value::Object(out).to_string()).expect("write");
        }
        _ => eprintln!("usage: joint_volume export|pose …"),
    }
}
