//! `act` and `tx` against a real Blender: push → read-back within the bridge tolerance,
//! `tx revert` → a re-pull identical (by hash) to the pre-push pull, checkpoints, props, and
//! byte-identical replies for the same inputs. The original file is never written.
//!
//! These tests do not depend on planner quality: today's planned clips FAIL the lint, so
//! every push here uses `force`, and lint outcomes are only printed (REPORTING ONLY).

mod act_common;

use std::path::Path;

use act_common::*;
use forma_world::surface::{self, Session};
use serde_json::{json, Value};

const WALK: &str = "Armature: walk(to=chair) n=1";

fn open(d: &Path, blend: &Path) -> Session {
    let mut s = Session::load(&d.join("session")).expect("session");
    let r = surface::call(&mut s, "world", &format!("open {}", blend.display()));
    assert!(r.ok, "{}", r.text);
    s
}

/// Hash of a physics pull of the working copy with object and bone samples over frames 1-60.
fn state_hash(s: &mut Session, rel: &str) -> String {
    s.pull_samples(
        rel,
        json!({"frames": [1, 60], "objects": "all", "armatures": true}),
    )
    .expect("pull");
    pull_hash(&s.dir.join(rel))
}

fn header(r: &surface::Reply) -> &str {
    r.text.lines().next().unwrap_or("")
}

fn bake(r: &surface::Reply) -> (f64, f64) {
    let b = &r.json["summary"]["bake"];
    (
        b["max_rot_deg"].as_f64().expect("rot"),
        b["max_pos_mm"].as_f64().expect("pos"),
    )
}

#[test]
fn act_push_read_back_and_tx_revert() {
    if skip("act_push_read_back_and_tx_revert") {
        return;
    }
    let (d, blend) = job("act_push", "surface_room");
    let original = sha(&blend);
    let mut s = open(&d, &blend);
    let h0 = state_hash(&mut s, "h0");

    // Without force a failing clip is not written; the lint outcome is reported only.
    let dry = surface::call(&mut s, "act", WALK);
    println!("{}", dry.text);
    if !dry.ok {
        assert!(dry.text.contains("ERR LINT_FAIL"), "{}", dry.text);
        assert!(
            dry.text.contains(&format!("act {WALK} force")),
            "{}",
            dry.text
        );
        assert!(s.state.pushes.is_empty());
    }

    let r = surface::call(&mut s, "act", &format!("{WALK} force"));
    println!("{}", r.text);
    assert!(r.ok, "{}", r.text);
    let (rot, pos) = bake(&r);
    println!("bake read-back: {rot:.3e} deg, {pos:.3e} mm");
    assert!(rot < 0.05 && pos < 0.1, "read-back {rot} deg {pos} mm");
    let id = r.json["summary"]["push_id"]
        .as_str()
        .expect("push id")
        .to_string();
    assert!(id.starts_with("mp_"), "{id}");
    assert!(header(&r).contains(&format!("push {id}")), "{}", r.text);

    // The scene changed, and the frame range follows the clip.
    let h1 = state_hash(&mut s, "h1");
    assert_ne!(h0, h1);

    let l = surface::call(&mut s, "tx", "list");
    println!("{}", l.text);
    assert!(l.text.contains(&id), "{}", l.text);
    assert!(
        l.text.contains("act Armature: walk(to=chair)"),
        "{}",
        l.text
    );

    let rv = surface::call(&mut s, "tx", "revert last");
    println!("{}", rv.text);
    assert!(rv.ok, "{}", rv.text);
    assert!(
        header(&rv).contains(&format!("reverted {id}")),
        "{}",
        rv.text
    );
    let h2 = state_hash(&mut s, "h2");
    assert_eq!(
        h0, h2,
        "re-pull after tx revert differs from the pre-push pull"
    );
    assert!(s.state.pushes.is_empty());

    // The session log records the push id.
    let log = std::fs::read_to_string(s.dir.join("log.jsonl")).expect("log");
    let entries: Vec<Value> = log
        .lines()
        .map(|l| serde_json::from_str(l).expect("json line"))
        .collect();
    assert!(entries
        .iter()
        .any(|e| e["tool"] == "act" && e["push_ids"][0] == id.as_str()));
    s.close();
    assert_eq!(sha(&blend), original, "the original file was written");
}

#[test]
fn act_props_and_checkpoint_restore() {
    if skip("act_props_and_checkpoint_restore") {
        return;
    }
    let (d, blend) = job("act_props", "surface_room");
    let original = sha(&blend);
    let mut s = open(&d, &blend);
    let h0 = state_hash(&mut s, "h0");
    let c = surface::call(&mut s, "tx", "checkpoint start");
    assert!(c.ok, "{}", c.text);

    let r = surface::call(&mut s, "act", "props: simulate(t=1) force");
    println!("{}", r.text);
    assert!(r.ok, "{}", r.text);
    assert!(header(&r).starts_with("ACT props"), "{}", r.text);
    let id = r.json["summary"]["push_id"]
        .as_str()
        .expect("the overhanging book falls: something moved")
        .to_string();
    assert!(id.starts_with("pp_"), "{id}");
    let (rot, pos) = bake(&r);
    println!("props read-back: {rot:.3e} deg, {pos:.3e} mm");
    assert!(rot < 0.05 && pos < 0.1);
    assert_ne!(state_hash(&mut s, "h1"), h0);

    let rs = surface::call(&mut s, "tx", "restore start");
    println!("{}", rs.text);
    assert!(rs.ok, "{}", rs.text);
    assert_eq!(
        state_hash(&mut s, "h2"),
        h0,
        "restore differs from the checkpoint"
    );
    assert!(s.state.pushes.is_empty());
    s.close();
    assert_eq!(sha(&blend), original);
}

#[test]
fn act_replies_are_deterministic() {
    if skip("act_replies_are_deterministic") {
        return;
    }
    let mut texts = Vec::new();
    for k in 0..2 {
        let (d, blend) = job(&format!("act_det_{k}"), "surface_room");
        let mut s = open(&d, &blend);
        let r = surface::call(&mut s, "act", &format!("{WALK} seed=7 force"));
        assert!(r.ok, "{}", r.text);
        texts.push(r.text.clone());
        s.close();
    }
    assert_eq!(texts[0], texts[1]);
}
