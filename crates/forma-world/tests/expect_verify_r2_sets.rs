//! Verifier, round 2: set questions on a world the builder has not seen (hotel theme, fresh
//! seed, SketchUp-like names `Leaf#1`, `LeftNightStand` / `RightNightStand`, a load limit under
//! `weight_limit_kg`, Y-up). The same world in the round-1 conventions (`r1conv`: `Door.001`,
//! `NightStand.L/.R`, `rated_load_kg`, Z-up) is the control: there each planted defect is found,
//! so a failure on `fresh` is the naming / key convention alone
//! (`docs/world/evidence/expect/VERIFY.md`, Round 2).

use forma_world::expect::session::ExpectSession;
use forma_world::graph::session::GraphSession;
use serde_json::Value;

fn load(name: &str) -> Value {
    let p = format!(
        "{}/../../bench/world/expect/verify/sets/fixtures/{name}",
        env!("CARGO_MANIFEST_DIR")
    );
    serde_json::from_str(&std::fs::read_to_string(&p).expect("fixture")).expect("json")
}

fn session(w: &Value) -> ExpectSession {
    let (g, rules) = forma_world::query::import::from_export(w).expect("import");
    ExpectSession::new(GraphSession::new(g, rules), None)
}

/// The path (in this style) of the planted defect of `kind`.
fn subject(style: &str, kind: &str) -> String {
    let t = load(&format!("r2_{style}_hotel_100_s302.truth.json"));
    t["defects"]
        .as_array()
        .expect("defects")
        .iter()
        .find(|d| d["kind"] == kind)
        .and_then(|d| d["subject"].as_str())
        .expect("planted")
        .to_string()
}

/// Does any reply line (followed through its pages) name the subject's last segment with
/// `word` on the same line?
fn found(style: &str, ask: &str, kind: &str, word: &str) -> (bool, String) {
    let mut s = session(&load(&format!("r2_{style}_hotel_100_s302.json")));
    let sub = subject(style, kind);
    let leaf = sub.rsplit('/').next().expect("leaf").to_string();
    let mut text = s.call("ask", ask).text;
    let mut all = text.clone();
    for _ in 0..20 {
        let Some(more) = text
            .lines()
            .last()
            .and_then(|l| l.split_once("-> ask more "))
            .map(|x| format!("more {}", x.1.trim()))
        else {
            break;
        };
        text = s.call("ask", &more).text;
        all.push_str(&text);
    }
    let hit = all.lines().any(|l| l.contains(&leaf) && l.contains(word));
    (hit, all)
}

#[test]
fn control_round1_conventions_find_the_three_defects() {
    for (ask, kind, word) in [
        ("loads budget=2000", "overloaded", "OVER"),
        ("outliers budget=4000", "mirror", "mirror"),
        ("entry budget=2000", "too_big_for_door", "cannot"),
    ] {
        let (hit, all) = found("r1conv", ask, kind, word);
        assert!(hit, "control: {kind} not found by `ask {ask}`:\n{all}");
    }
}

/// A load limit under `weight_limit_kg` is a load limit: the board loaded to several times it
/// is over its limit. Only keys containing `capacity` or `load` are read.
#[test]
fn verify_r2_load_limit_under_another_key_is_read() {
    let (hit, all) = found("fresh", "loads budget=2000", "overloaded", "OVER");
    assert!(
        hit,
        "overloaded board (limit in weight_limit_kg) not reported:\n{all}"
    );
}

/// `LeftNightStand` / `RightNightStand` are a mirror pair: the pair moved off its mirror is
/// reported. Sides are read only as suffixes (`_l`, `.L`, ...).
#[test]
fn verify_r2_mirror_pair_named_by_prefix_is_checked() {
    let (hit, all) = found("fresh", "outliers budget=4000", "mirror", "mirror");
    assert!(hit, "broken Left/Right pair not reported:\n{all}");
}

/// A wardrobe 1.035 m deep cannot pass a 0.9 m door leaf named `Leaf#1`. Openings are said to
/// be found from geometry ("names play no part"), yet with the leaf renamed no room has a way in.
#[test]
fn verify_r2_door_found_without_its_name() {
    let (hit, all) = found("fresh", "entry budget=2000", "too_big_for_door", "cannot");
    assert!(
        hit,
        "too-big wardrobe not reported when the leaf is not named door:\n{all}"
    );
}

/// A screen resting on a wall bracket above reach is fixed equipment, like the projector on a
/// ceiling mount the engine exempts; it is claimed out of reach with a fix that puts it on the
/// floor.
#[test]
fn verify_r2_screen_on_wall_bracket_is_not_out_of_reach() {
    let mut s = session(&load("r2_fresh_hotel_100_s302.json"));
    let r = s.call("ask", "outliers budget=4000").text;
    let bad: Vec<&str> = r
        .lines()
        .filter(|l| l.contains("WallScreen reach:"))
        .collect();
    assert!(bad.is_empty(), "wall-bracket screen claimed: {bad:?}");
}
