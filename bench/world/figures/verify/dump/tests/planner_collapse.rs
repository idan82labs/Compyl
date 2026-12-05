//! Failing reproduction for the motion planner (owned by another track; not fixed here).
//!
//! `../planner_collapse_rig.json` is the rig the figures track hands to the planner for
//! `female age=30 height=1.68m seed=21`, pruned to the 22 bones that carry a role (every role
//! stated as an override, soles kept). It needs no figure assets.
//!
//! Expected: a flat 3 m and 6 m walk keep the pelvis above 60 % of its rest height, and a rigid
//! 1 nm move of the whole armature does not change that. Observed on this revision: the pelvis
//! collapses to ≈ 3 % of rest on both, and the 1 nm move makes the 6 m walk succeed — the
//! outcome is decided by last-digit noise in the centre-of-mass QP, not by the rig.

use serde_json::{json, Value};

fn rig() -> Value {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/../planner_collapse_rig.json");
    serde_json::from_str(&std::fs::read_to_string(p).expect("rig file")).expect("json")
}

fn shifted(doc: &Value, dy: f64) -> Value {
    let mut d = doc.clone();
    let mv = |v: &Value| {
        let a: Vec<f64> = v.as_array().expect("v").iter().map(|x| x.as_f64().expect("f")).collect();
        json!([a[0], a[1] + dy, a[2]])
    };
    for b in d["bones"].as_array_mut().expect("bones") {
        for k in ["head", "tail", "rest_t"] {
            b[k] = mv(&b[k]);
        }
    }
    for s in d["sole_points"].as_array_mut().expect("soles") {
        s[1] = mv(&s[1]);
    }
    d
}

fn pelvis_ratio(doc: &Value, dist: f64) -> f64 {
    let (_, ch) = verify_walk::load(doc);
    verify_walk::walk(&ch, dist).expect("plan").0
}

#[test]
fn pruned_figure_rig_walks_3m_with_pelvis_up() {
    let r = pelvis_ratio(&rig(), 3.0);
    assert!(r > 0.6, "min pelvis / rest = {r:.3} on a 3 m walk");
}

#[test]
fn pruned_figure_rig_walks_6m_with_pelvis_up() {
    let r = pelvis_ratio(&rig(), 6.0);
    assert!(r > 0.6, "min pelvis / rest = {r:.3} on a 6 m walk");
}

#[test]
fn a_one_nanometre_rigid_move_does_not_change_the_walk() {
    let doc = rig();
    let a = pelvis_ratio(&doc, 6.0);
    let b = pelvis_ratio(&shifted(&doc, 1e-9), 6.0);
    assert!((a - b).abs() < 0.05, "min pelvis / rest {a:.3} -> {b:.3} after a 1 nm move");
}
