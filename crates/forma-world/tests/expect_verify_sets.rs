//! Verifier's tests for the set questions and `propose` (track `expect`). Each test states
//! what a correct engine does; the ones that fail demonstrate a defect found by the
//! verification (`docs/world/evidence/expect/VERIFY.md` §3, §5, §8). Worlds are built here as
//! plain `forma.graph-export/1` JSON, or read from the verifier's fixture.

use forma_world::expect::session::ExpectSession;
use forma_world::graph::session::GraphSession;
use serde_json::{json, Value};

fn session(w: &Value) -> ExpectSession {
    let (g, rules) = forma_world::query::import::from_export(w).expect("import");
    ExpectSession::new(GraphSession::new(g, rules), None)
}

fn world(nodes: Vec<Value>) -> Value {
    json!({"schema": "forma.graph-export/1", "title": "verify", "units": "m, kg",
           "gravity": [0, 0, -9.80665],
           "rules": {"reach_m": 2.0, "door_clear_m": 0.9, "contact_tol_m": 0.002, "penetration_tol_m": 0.001},
           "nodes": nodes})
}

fn part(path: &str, half: [f64; 3], pos: [f64; 3], yaw: f64, mass: f64, role: &str) -> Value {
    let (s, c) = (0.5 * yaw).sin_cos();
    json!({"path": path, "kind": "part", "box_min": [-half[0], -half[1], 0.0],
           "box_max": [half[0], half[1], 2.0 * half[2]], "position": pos,
           "rotation_xyzw": [0.0, 0.0, s, c], "material": "wood", "role": role, "mass_kg": mass})
}

fn floor(room: &str) -> Value {
    json!({"path": format!("{room}/Floor"), "kind": "part", "box_min": [-10.0, -10.0, -0.2],
           "box_max": [10.0, 10.0, 0.0], "position": [0.0, 0.0, 0.0], "material": "concrete",
           "role": "static", "mass_kg": 50000.0})
}

/// A candidate the engine proposes must hold when it is accepted on the same, unchanged
/// world. On the verifier's clean clinic, `<room> symmetric about x` is proposed ("2 mirror
/// pairs") and FAILs by 3.6 m the moment it is accepted.
#[test]
fn verify_accepted_proposals_hold_on_the_world_they_came_from() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../bench/world/expect/verify/sets/fixtures/clinic_100_s199.json"
    );
    let w: Value =
        serde_json::from_str(&std::fs::read_to_string(path).expect("fixture")).expect("json");
    let mut s = session(&w);
    s.call("ask", "propose n=400");
    let n = s.candidates.len();
    assert!(n > 0);
    s.call("world", &format!("expect accept 1-{n}"));
    let r = s.call("ask", "expects failing budget=4000");
    let failing: Vec<&str> = r.text.lines().filter(|l| l.contains(": FAIL")).collect();
    assert!(
        failing.is_empty(),
        "{} of {n} accepted proposals fail on the world they were proposed on:\n{}",
        failing.len(),
        failing.join("\n")
    );
}

/// When `ask outliers` is cut by its budget, the statement it points to must show more of
/// the list. The budget is clamped to 4,000, so `budget=8000` returns the same lines and the
/// same pointer: the rest of the findings cannot be listed by following the reply.
#[test]
fn verify_outliers_cut_pointer_expands() {
    let mut nodes = vec![json!({"path": "Depot", "kind": "place"}), floor("Depot")];
    for i in 0..1200 {
        let big = i % 5 == 0; // 240 cartons twice the size of their 960 peers
        let k = if big { 2.0 } else { 1.0 };
        let (x, y) = ((i % 40) as f64 * 0.5 - 9.8, (i / 40) as f64 * 0.6 - 9.5);
        nodes.push(part(
            &format!("Depot/Rack/Carton.{i:04}"),
            [0.1 * k, 0.1 * k, 0.1 * k],
            [x, y, 0.0],
            0.0,
            5.0 * k * k * k,
            "dynamic",
        ));
    }
    let mut s = session(&world(nodes));
    let first = s.call("ask", "outliers budget=4000").text;
    let cut = first.lines().last().expect("lines").to_string();
    let Some((_, next)) = cut.split_once("-> ask ") else {
        panic!("reply not cut (test world too small):\n{first}");
    };
    let second = s.call("ask", next.trim()).text;
    let shown = |t: &str| t.lines().filter(|l| l.contains(" conf ")).count();
    assert!(
        shown(&second) > shown(&first),
        "following the cut line `{}` shows {} findings, as before ({}); last line now: {}",
        next.trim(),
        shown(&second),
        shown(&first),
        second.lines().last().unwrap_or("")
    );
}

/// A correctly mirrored pair of pairs in a room whose building is turned 25 degrees is not
/// a mirror outlier. The check assumes the mirror plane is normal to world x or y.
#[test]
fn verify_mirror_pairs_in_a_rotated_room_are_not_outliers() {
    let yaw = 25f64.to_radians();
    let rot = |x: f64, y: f64| [x * yaw.cos() - y * yaw.sin(), x * yaw.sin() + y * yaw.cos()];
    let mut nodes = vec![
        json!({"path": "Flat", "kind": "place"}),
        json!({"path": "Flat/Bedroom", "kind": "place", "props": {"room_type": "bedroom"}}),
        floor("Flat/Bedroom"),
    ];
    for (name, half, z) in [
        ("NightStand", [0.22, 0.2, 0.275], 0.0),
        ("Lamp", [0.1, 0.1, 0.22], 0.55),
    ] {
        for (side, sx) in [("l", -1.0), ("r", 1.0)] {
            let p = rot(sx * 0.75, 1.5);
            nodes.push(part(
                &format!("Flat/Bedroom/BedSet/{name}_{side}"),
                half,
                [p[0], p[1], z],
                yaw,
                5.0,
                "dynamic",
            ));
        }
    }
    let mut s = session(&world(nodes));
    let r = s.call("ask", "outliers budget=1000").text;
    assert!(
        !r.contains(" mirror:"),
        "an exact mirror pair in a turned room is claimed:\n{r}"
    );
}

/// With two identical chairs, one knocked on its side, the upright one is not "tilted".
/// Peers are parts grouped across objects; with two objects the median sits between them.
#[test]
fn verify_upright_chair_not_claimed_when_its_only_peer_is_tilted() {
    let mut nodes = vec![json!({"path": "Clinic", "kind": "place"}), floor("Clinic")];
    for (k, x) in [(1, -2.0), (2, 2.0)] {
        let c = format!("Clinic/Exam{k}/DeskSet/Chair");
        nodes.push(json!({"path": c, "kind": "group"}));
        let mut parts = vec![("Seat", [0.22, 0.21, 0.02], [0.0, 0.0, 0.43])];
        for (j, (lx, ly)) in [(-0.2, -0.19), (-0.2, 0.19), (0.2, -0.19), (0.2, 0.19)]
            .iter()
            .enumerate()
        {
            let _ = j;
            parts.push(("Leg", [0.015, 0.015, 0.215], [*lx, *ly, 0.0]));
        }
        for (j, (n, h, p)) in parts.into_iter().enumerate() {
            let mut v = part(
                &format!("{c}/{n}.{j:03}"),
                h,
                [x + p[0], p[1], p[2]],
                0.0,
                1.0,
                "dynamic",
            );
            if k == 2 {
                // knocked over: turned 90 degrees about y, lying on the floor
                let q = [
                    0.0,
                    (0.25f64 * std::f64::consts::PI).sin(),
                    0.0,
                    (0.25f64 * std::f64::consts::PI).cos(),
                ];
                v["rotation_xyzw"] = json!(q);
                v["position"] = json!([x + p[2], p[1], 0.25 - p[0]]);
            }
            nodes.push(v);
        }
    }
    let mut s = session(&world(nodes));
    let r = s.call("ask", "outliers budget=1000").text;
    let upright: Vec<&str> = r
        .lines()
        .filter(|l| l.contains("Exam1") && l.contains(" tilt:"))
        .collect();
    assert!(
        upright.is_empty(),
        "the upright chair is claimed as tilted:\n{r}"
    );
}

/// Building structure is not a furnishing outlier: walls of different lengths in one room
/// are claimed as `size`/`mass` outliers unless the author's `category: structure` key is
/// present (the verifier's worlds without that key: 966 such claims in 36 worlds).
#[test]
fn verify_walls_without_category_key_are_not_outliers() {
    let mut nodes = vec![json!({"path": "Ward", "kind": "place"}), floor("Ward")];
    // a 9 x 5 m room with a door gap: six wall pieces of very different lengths, x 12 rooms
    for r in 0..12 {
        let y0 = r as f64 * 6.0 - 9.0;
        for (j, (len, x)) in [
            (4.05, -2.475),
            (4.05, 2.475),
            (0.9, 0.0),
            (9.0, 0.0),
            (4.76, -4.44),
            (4.76, 4.44),
        ]
        .iter()
        .enumerate()
        {
            let along_y = j >= 4;
            let half = if along_y {
                [0.06, len / 2.0, 1.4]
            } else {
                [len / 2.0, 0.06, 1.4]
            };
            let y = if j == 3 {
                y0 + 4.9
            } else if along_y {
                y0 + 2.5
            } else {
                y0
            };
            nodes.push(
                json!({"path": format!("Ward/Room.{r:03}/Wall.{:03}", j + 1), "kind": "part",
                "box_min": [-half[0], -half[1], 0.0], "box_max": [half[0], half[1], 2.0 * half[2]],
                "position": [x, y, 0.0], "material": "plaster", "role": "static",
                "mass_kg": 900.0 * 8.0 * half[0] * half[1] * half[2]}),
            );
        }
    }
    let mut s = session(&world(nodes));
    let r = s.call("ask", "outliers budget=2000").text;
    let walls: Vec<&str> = r.lines().filter(|l| l.contains("Wall.")).collect();
    assert!(
        walls.is_empty(),
        "{} wall lines claimed as outliers, e.g. {}",
        walls.len(),
        walls.first().unwrap_or(&"")
    );
}
