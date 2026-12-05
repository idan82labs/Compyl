//! `transform.set` through the Rust worker client: set → re-pull within 1e-6 m, revert →
//! the same pull (by hash), the original file untouched; `world place` writes with it.

mod act_common;

use act_common::*;
use forma_world::bridge::load::load_scene;
use forma_world::bridge::worker::Worker;
use forma_world::math::{Pose, Quat, V3};
use forma_world::surface::{self, Session};
use serde_json::json;

#[test]
fn set_repull_revert_on_blend() {
    if skip("set_repull_revert_on_blend") {
        return;
    }
    let (d, blend) = job("transform_set", "surface_table");
    let original = sha(&blend);
    let mut w = Worker::from_env(&d).expect("worker");
    w.open("surface_table.blend").expect("open");
    w.pull("p0", json!({"detail": "physics"})).expect("pull");
    let target = Pose::from_parts(
        V3::new(0.41, -0.27, 0.75),
        Quat::from_axis_angle(V3::Z, 0.83),
    );
    let r = w
        .set_transform("mug", &target, json!({}))
        .expect("transform.set");
    let push_id = r.data["push_id"].as_str().expect("push id").to_string();
    assert!(push_id.starts_with("tf_"), "{push_id}");
    w.pull("p1", json!({"detail": "physics"})).expect("pull");
    let s1 = load_scene(&d.join("p1")).expect("load");
    let got = s1.object("mug").expect("mug").pose;
    let dp = (got.translation - target.translation).length();
    let dr = got.rotation.angle_between(target.rotation);
    println!("transform.set re-pull: {dp:.2e} m, {dr:.2e} rad");
    assert!(dp < 1e-6, "position {dp} m");
    assert!(dr < 1e-6, "rotation {dr} rad");
    w.revert(&push_id).expect("revert");
    w.pull("p2", json!({"detail": "physics"})).expect("pull");
    assert_eq!(pull_hash(&d.join("p0")), pull_hash(&d.join("p2")));
    let _ = w.shutdown();
    assert_eq!(sha(&blend), original);
}

#[test]
fn place_writes_with_transform_set() {
    if skip("place_writes_with_transform_set") {
        return;
    }
    let (d, blend) = job("transform_place", "surface_table");
    let original = sha(&blend);
    let mut s = Session::load(&d.join("session")).expect("session");
    let r = surface::call(&mut s, "world", &format!("open {}", blend.display()));
    assert!(r.ok, "{}", r.text);
    let r = surface::call(&mut s, "world", "place book on(table)");
    println!("{}", r.text);
    assert!(r.ok, "{}", r.text);
    assert!(
        r.text.contains("written to the working copy (tf_"),
        "{}",
        r.text
    );
    let p = &s.state.placements[0];
    assert!(p.push_id.as_deref().is_some_and(|x| x.starts_with("tf_")));
    assert_eq!(s.state.pushes.len(), 1);
    // The book is not animated in the working copy: no hold track was written.
    let ing = s.ingested().expect("ingest");
    let i = ing.body_index("book").expect("book");
    assert!(!ing.bodies[i].animated);
    s.close();
    assert_eq!(sha(&blend), original);
}
