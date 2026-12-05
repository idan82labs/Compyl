//! The `forma-world` binary: stateless calls over a session directory.

mod surface_common;

use std::path::Path;
use std::process::Command;

use surface_common::*;

fn run(cwd: &Path, args: &[&str]) -> (i32, String) {
    let o = Command::new(env!("CARGO_BIN_EXE_forma-world"))
        .args(args)
        .current_dir(cwd)
        .output()
        .expect("run forma-world");
    (
        o.status.code().unwrap_or(-1),
        String::from_utf8_lossy(&o.stdout).into_owned(),
    )
}

#[test]
fn spec_and_usage() {
    let d = tmp("cli_spec");
    let (code, out) = run(&d, &["spec"]);
    assert_eq!(code, 0);
    assert_eq!(out, forma_world::surface::SPEC);
    let (code, _) = run(&d, &[]);
    assert_eq!(code, 2);
    // No session yet.
    let (code, _) = run(&d, &["ask", "stable()"]);
    assert_eq!(code, 2);
}

#[test]
fn stateless_calls_share_the_session() {
    let root = tmp("cli_session");
    let (objs, rigs) = table_scene();
    let pull = write_pull(&root.join("scene"), &objs, &rigs, G, 24.0);
    let p = pull.display().to_string();

    // Default session directory: .forma-world/<stem>/ under the working directory.
    let (code, out) = run(&root, &["world", "open", &p]);
    assert_eq!(code, 0, "{out}");
    assert!(out.starts_with("WORLD r1 scene "), "{out}");
    assert!(root.join(".forma-world/scene/session.json").is_file());

    // Later calls find it through .forma-world/CURRENT.
    let (code, out) = run(&root, &["ask", "stable()"]);
    assert_eq!(code, 0, "{out}");
    assert!(out.contains("FAIL TOPPLES book"), "{out}");
    let (code, out) = run(&root, &["world", "place", "book", "on(table)"]);
    assert_eq!(code, 0, "{out}");
    assert!(out.starts_with("WORLD r2\n"), "{out}");
    let (code, out) = run(&root, &["world", "check", "--json"]);
    assert_eq!(code, 0, "{out}");
    let j: serde_json::Value = serde_json::from_str(&out).expect("json");
    assert_eq!(j["ok"], true);
    assert_eq!(j["fails"].as_array().map(Vec::len), Some(0));

    // An explicit session directory and a refused call.
    let other = root.join("explicit");
    let other_s = other.display().to_string();
    let (code, _) = run(
        &root,
        &["world", &format!("open {p}"), "--session", &other_s],
    );
    assert_eq!(code, 0);
    let (code, out) = run(
        &root,
        &["world", "place crate in(mug)", "--session", &other_s],
    );
    assert_eq!(code, 1, "{out}");
    assert!(out.contains("ERR PLACE_REFUSED"), "{out}");
    let (code, out) = run(&root, &["act", "walk", "--session", &other_s]);
    assert_eq!(code, 1);
    assert!(out.contains("NOT_AVAILABLE"), "{out}");
    // --seed changes the reply header only for this call.
    let (_, out) = run(
        &root,
        &["ask", "stable()", "--seed=7", "--session", &other_s],
    );
    assert!(out.starts_with("ASK r1 seed=7\n"), "{out}");
}
