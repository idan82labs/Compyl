//! `shot` against a real Blender: preflight, safe fixes, framing, lighting, check, a proof
//! with its contact sheet and metrics, the engine-renderer seam, and `tx revert` of every
//! know-how push back to the opened state (by pull hash). The original file is untouched.

mod act_common;

use act_common::*;
use forma_world::surface::{self, Session};
use serde_json::json;

fn hash(s: &mut Session, rel: &str) -> String {
    s.pull_samples(
        rel,
        json!({"frames": [1, 4], "objects": "all", "armatures": true}),
    )
    .expect("pull");
    pull_hash(&s.dir.join(rel))
}

#[test]
fn shot_proof_and_revert() {
    if skip("shot_proof_and_revert") {
        return;
    }
    let (d, blend) = job("shot_proof", "surface_room");
    let original = sha(&blend);
    let mut s = Session::load(&d.join("session")).expect("session");
    let r = surface::call(&mut s, "world", &format!("open {}", blend.display()));
    assert!(r.ok, "{}", r.text);
    let h0 = hash(&mut s, "h0");

    let p = surface::call(&mut s, "shot", "preflight");
    println!("{}", p.text);
    assert!(p.ok, "{}", p.text);
    assert!(p.text.contains(" preflight proof: "), "{}", p.text);

    let f = surface::call(&mut s, "shot", "fix");
    println!("{}", f.text);
    assert!(f.ok, "{}", f.text);

    let fl = surface::call(&mut s, "shot", "frame(Armature, medium) light(three_point)");
    println!("{}", fl.text);
    assert!(fl.ok, "{}", fl.text);
    assert!(
        fl.text
            .contains(" frame Armature medium eye: FORMA_cam lens 50mm"),
        "{}",
        fl.text
    );
    assert!(fl.text.contains(" light three_point: "), "{}", fl.text);

    let c = surface::call(&mut s, "shot", "check");
    println!("{}", c.text);
    assert!(c.ok, "{}", c.text);
    assert!(
        c.text.contains(" check Armature on FORMA_cam: "),
        "{}",
        c.text
    );

    let pr = surface::call(&mut s, "shot", "render(proof)");
    println!("{}", pr.text);
    assert!(pr.ok, "{}", pr.text);
    assert!(
        pr.text.contains(" proof renders/proof/proof_sheet.png ("),
        "{}",
        pr.text
    );
    assert!(pr.text.contains(" coverage "), "{}", pr.text);
    assert!(pr.text.contains(" key "), "{}", pr.text);
    let images = pr.json["images"].as_array().expect("images");
    assert!(!images.is_empty());
    for i in images {
        assert!(std::path::Path::new(i.as_str().expect("path")).exists());
    }

    let e = surface::call(&mut s, "shot", "render(proof) renderer=engine");
    assert!(e.text.contains("ERR NOT_AVAILABLE "), "{}", e.text);
    let bad = surface::call(&mut s, "shot", "frame(Armatur, medium)");
    assert!(bad.text.contains("did you mean Armature"), "{}", bad.text);
    let bad = surface::call(&mut s, "shot", "frame(Armature, mediun)");
    assert!(bad.text.contains("did you mean medium"), "{}", bad.text);

    let l = surface::call(&mut s, "tx", "list");
    println!("{}", l.text);
    let n = s.state.pushes.len();
    assert!(n >= 3, "{}", l.text);
    assert!(
        l.text.contains(" shot frame Armature medium eye "),
        "{}",
        l.text
    );
    for _ in 0..n {
        let r = surface::call(&mut s, "tx", "revert last");
        assert!(r.ok, "{}", r.text);
    }
    assert!(s.state.pushes.is_empty());
    assert_eq!(
        hash(&mut s, "h1"),
        h0,
        "reverting every shot push differs from the opened state"
    );
    s.close();
    assert_eq!(sha(&blend), original);
}
