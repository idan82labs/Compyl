//! References through the `ask` text for the six verbs that had none (size, touching, on,
//! uses, depends, compare): generated scenes, written as plain `forma.graph-export/1` JSON,
//! asked through `ExpectSession::call("ask", ..)` (parsing, names, formatting included), and
//! graded against answers computed here from the scene's construction (box corners, gaps in a
//! shared frame, footprint rectangles, the stacking built), not by engine functions.
//! At least 200 cases per verb; every disagreement fails with its scene.

use forma_world::expect::session::ExpectSession;
use forma_world::graph::session::GraphSession;
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};

/// A small deterministic generator (splitmix64), separate from the engine's.
struct Mix(u64);
impl Mix {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    fn f(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn pick(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
}

fn world(nodes: Vec<Value>) -> Value {
    json!({"schema": "forma.graph-export/1", "title": "refs", "units": "m, kg",
           "gravity": [0, 0, -9.80665],
           "rules": {"reach_m": 2.0, "door_clear_m": 0.9, "contact_tol_m": 0.002, "penetration_tol_m": 0.001},
           "nodes": nodes})
}

fn session(w: &Value) -> ExpectSession {
    let (g, rules) = forma_world::query::import::from_export(w).expect("import");
    ExpectSession::new(GraphSession::new(g, rules), None)
}

/// A box part: half extents in x, y; height `h` from its base; base centre `pos`; yaw (rad).
#[expect(
    clippy::too_many_arguments,
    reason = "a box is written out in full in each scene"
)]
fn bx(
    path: &str,
    hx: f64,
    hy: f64,
    h: f64,
    pos: [f64; 3],
    yaw: f64,
    mass: f64,
    mat: &str,
    role: &str,
) -> Value {
    let (s, c) = (0.5 * yaw).sin_cos();
    json!({"path": path, "kind": "part", "box_min": [-hx, -hy, 0.0], "box_max": [hx, hy, h],
           "position": pos, "rotation_xyzw": [0.0, 0.0, s, c], "material": mat, "role": role,
           "mass_kg": mass})
}

fn group(path: &str) -> Value {
    json!({"path": path, "kind": "group"})
}

/// The reply body (the lines after `ASK rN`), trimmed.
fn ask(s: &mut ExpectSession, q: &str) -> Vec<String> {
    let r = s.call("ask", &format!("{q} budget=4000"));
    r.text
        .lines()
        .skip(1)
        .map(|l| l.trim().to_string())
        .filter(|l| !l.is_empty())
        .collect()
}

/// A length as printed: `0.713 m`, `41 mm`, `1.2 km`.
fn parse_len(v: &str, unit: &str) -> f64 {
    let x: f64 = v.parse().unwrap_or(f64::NAN);
    match unit {
        "mm" => x * 1e-3,
        "cm" => x * 1e-2,
        "km" => x * 1e3,
        _ => x,
    }
}

/// Numbers of a text, in order.
fn nums(t: &str) -> Vec<f64> {
    let mut v = Vec::new();
    let mut cur = String::new();
    for ch in t.chars().chain(std::iter::once(' ')) {
        if ch.is_ascii_digit() || ch == '.' || (ch == '-' && cur.is_empty()) {
            cur.push(ch);
        } else {
            if let Ok(x) = cur.parse::<f64>() {
                v.push(x);
            }
            cur.clear();
        }
    }
    v
}

/// Printed to about three decimals or four significant digits.
fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 6e-4 + 1e-3 * b.abs()
}

/// Corners of a yawed box (base centre `p`).
fn corners(hx: f64, hy: f64, h: f64, p: [f64; 3], yaw: f64) -> Vec<[f64; 3]> {
    let (s, c) = yaw.sin_cos();
    let mut v = Vec::new();
    for sx in [-1.0, 1.0] {
        for sy in [-1.0, 1.0] {
            for z in [0.0, h] {
                let (x, y) = (sx * hx, sy * hy);
                v.push([p[0] + c * x - s * y, p[1] + s * x + c * y, p[2] + z]);
            }
        }
    }
    v
}

fn aabb(pts: &[[f64; 3]]) -> ([f64; 3], [f64; 3]) {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for p in pts {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    (lo, hi)
}

#[test]
fn size_by_text_matches_corners() {
    let mut r = Mix(11);
    let mut bad = Vec::new();
    let n = 240;
    for case in 0..n {
        let k = if case % 3 == 0 { 2 + r.pick(3) } else { 1 };
        let mut nodes = vec![group("s"), group("s/g")];
        let mut pts = Vec::new();
        let mut dims = [0.0; 3];
        for j in 0..k {
            let (hx, hy, h) = (r.f(0.02, 1.5), r.f(0.02, 1.5), r.f(0.02, 2.0));
            let p = [r.f(-20.0, 20.0), r.f(-20.0, 20.0), r.f(0.0, 3.0)];
            let yaw = if r.pick(3) == 0 { 0.0 } else { r.f(-3.1, 3.1) };
            nodes.push(bx(
                &format!("s/g/b{j}"),
                hx,
                hy,
                h,
                p,
                yaw,
                1.0,
                "wood",
                "dynamic",
            ));
            pts.extend(corners(hx, hy, h, p, yaw));
            dims = [2.0 * hx, 2.0 * hy, h];
        }
        let q = if k == 1 { "s/g/b0" } else { "s/g" };
        let mut s = session(&world(nodes));
        let body = ask(&mut s, &format!("size {q}"));
        let (lo, hi) = aabb(&pts);
        let want = [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]];
        let line = body
            .iter()
            .find(|l| l.contains("world box"))
            .cloned()
            .unwrap_or_default();
        let after = line.split("world box").nth(1).unwrap_or("");
        let v = nums(after);
        let ok = v.len() >= 9
            && (0..3).all(|i| close(v[i], want[i]))
            && (0..3).all(|i| close(v[3 + i], lo[i]) && close(v[6 + i], hi[i]))
            && (k > 1
                || body.iter().any(|l| {
                    let o = nums(l.split("own frame").nth(1).unwrap_or("x"));
                    o.len() >= 3 && (0..3).all(|i| close(o[i], dims[i]))
                }));
        if !ok {
            bad.push(format!(
                "case {case}: want {want:?} {lo:?}..{hi:?} own {dims:?}; got {body:?}"
            ));
        }
    }
    println!(
        "REF size (ask text): {n} cases (yawed boxes, groups of 2-4), {} disagree",
        bad.len()
    );
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

#[test]
fn touching_by_text_matches_gaps_in_a_shared_frame() {
    let mut r = Mix(12);
    let mut bad = Vec::new();
    let n = 220;
    let mut pairs = 0;
    for case in 0..n {
        // Boxes share one yaw: their gaps are axis gaps in that frame, exact.
        let yaw = r.f(-3.1, 3.1);
        let (s_, c_) = yaw.sin_cos();
        let to_w = |x: f64, y: f64| [c_ * x - s_ * y, s_ * x + c_ * y];
        let (ax, ay, ah) = (r.f(0.2, 0.6), r.f(0.2, 0.6), r.f(0.2, 0.6));
        let base = [r.f(-5.0, 5.0), r.f(-5.0, 5.0), 1.0];
        let mut nodes = vec![
            group("s"),
            bx("s/a", ax, ay, ah, base, yaw, 1.0, "wood", "static"),
        ];
        let tol = if case % 4 == 0 { 0.05 } else { 0.002 };
        let gaps = [-0.004, 0.0, 0.0005, 0.0015, 0.0035, 0.02, 0.04, 0.08, 0.3];
        let mut want: BTreeMap<String, f64> = BTreeMap::new();
        // One neighbour per side: +x, -x, +y, -y, +z.
        for (j, side) in ["px", "nx", "py", "ny", "pz"].iter().enumerate() {
            if r.pick(4) == 0 {
                continue;
            }
            let g = gaps[r.pick(gaps.len())];
            let (bxh, byh, bh) = (r.f(0.05, 0.3), r.f(0.05, 0.3), r.f(0.05, 0.3));
            let (lx, ly, lz) = match *side {
                "px" => (ax + g + bxh, 0.0, 0.0),
                "nx" => (-(ax + g + bxh), 0.0, 0.0),
                "py" => (0.0, ay + g + byh, 0.0),
                "ny" => (0.0, -(ay + g + byh), 0.0),
                _ => (0.0, 0.0, ah + g),
            };
            let w = to_w(lx, ly);
            let name = format!("n{j}");
            nodes.push(bx(
                &format!("s/{name}"),
                bxh,
                byh,
                bh,
                [base[0] + w[0], base[1] + w[1], base[2] + lz],
                yaw,
                1.0,
                "wood",
                "static",
            ));
            if g <= tol + 1e-9 {
                want.insert(name, g);
            }
        }
        let mut s = session(&world(nodes));
        let q = if tol == 0.002 {
            "touching s/a".to_string()
        } else {
            "touching s/a tol=0.05m".to_string()
        };
        let body = ask(&mut s, &q);
        let mut got: BTreeMap<String, f64> = BTreeMap::new();
        for l in body.iter().skip(1) {
            let w: Vec<&str> = l.split_whitespace().collect();
            if w.len() >= 4 {
                let d = parse_len(w[2], w[3]);
                got.insert(
                    w[0].trim_start_matches("s/").to_string(),
                    if w[1] == "overlap" { -d } else { d },
                );
            }
        }
        pairs += want.len();
        let same = want.keys().eq(got.keys())
            && want
                .iter()
                .all(|(k, g)| (got[k] - g).abs() <= 6e-4 + 1e-3 * g.abs());
        if !same {
            bad.push(format!(
                "case {case} tol {tol}: want {want:?}; got {body:?}"
            ));
        }
    }
    println!("REF touching (ask text): {n} scenes, {pairs} touching pairs (overlap, contact, gaps around the tolerance, turned frames), {} disagree", bad.len());
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

#[test]
fn on_by_text_matches_footprints() {
    let mut r = Mix(13);
    let mut bad = Vec::new();
    let n = 220;
    let mut items = 0;
    for case in 0..n {
        let yaw = r.f(-3.1, 3.1);
        let (s_, c_) = yaw.sin_cos();
        let to_w = |x: f64, y: f64| [c_ * x - s_ * y, s_ * x + c_ * y];
        let (tx, ty, th) = (r.f(0.4, 0.9), r.f(0.3, 0.6), r.f(0.6, 0.9));
        let o = [r.f(-5.0, 5.0), r.f(-5.0, 5.0)];
        let as_group = case % 2 == 1;
        let mut nodes = vec![
            group("s"),
            bx(
                "s/floor",
                20.0,
                20.0,
                0.1,
                [0.0, 0.0, -0.1],
                0.0,
                1e4,
                "concrete",
                "static",
            ),
        ];
        let top_h = 0.04;
        if as_group {
            nodes.push(group("s/table"));
            nodes.push(bx(
                "s/table/top",
                tx,
                ty,
                top_h,
                [o[0], o[1], th - top_h],
                yaw,
                15.0,
                "wood",
                "static",
            ));
            for (k, (sx, sy)) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)]
                .iter()
                .enumerate()
            {
                let w = to_w(sx * (tx - 0.05), sy * (ty - 0.05));
                nodes.push(bx(
                    &format!("s/table/leg{k}"),
                    0.03,
                    0.03,
                    th - top_h,
                    [o[0] + w[0], o[1] + w[1], 0.0],
                    yaw,
                    2.0,
                    "wood",
                    "static",
                ));
            }
        } else {
            nodes.push(bx(
                "s/table",
                tx,
                ty,
                th,
                [o[0], o[1], 0.0],
                yaw,
                30.0,
                "wood",
                "static",
            ));
        }
        let mut want = BTreeSet::new();
        for j in 0..4 {
            // Items apart from each other: one per quarter of the top along y.
            let (ix, ih) = (r.f(0.03, 0.15), r.f(0.05, 0.3));
            let iy = r.f(0.01, ty / 4.0 - 0.005);
            let ly = -ty + (2.0 * j as f64 + 1.0) * ty / 4.0;
            // Placement in the table's frame: on, overhanging, beside (side gap), floating.
            let kind = r.pick(4);
            let (lx, z) = match kind {
                0 => (r.f(-(tx - ix), tx - ix), th),
                1 => (tx + ix * r.f(-0.8, 0.8), th),
                2 => (tx + ix + r.f(0.0005, 0.01), th),
                _ => (r.f(-(tx - ix), tx - ix), th + r.f(0.005, 0.05)),
            };
            let w = to_w(lx, ly);
            let name = format!("i{j}");
            nodes.push(bx(
                &format!("s/{name}"),
                ix,
                iy,
                ih,
                [o[0] + w[0], o[1] + w[1], z],
                yaw,
                0.5,
                "wood",
                "dynamic",
            ));
            if kind <= 1 {
                want.insert(name);
            }
            items += 1;
        }
        let mut s = session(&world(nodes));
        let body = ask(&mut s, "on s/table");
        let got: BTreeSet<String> = match body.first() {
            Some(l) if l.starts_with("on ") => l
                .split_once(": ")
                .map(|x| x.1)
                .unwrap_or("")
                .rsplit_once(" (")
                .map(|x| x.0)
                .unwrap_or("")
                .split(", ")
                .map(|x| x.trim_start_matches("s/").to_string())
                .filter(|x| !x.is_empty())
                .collect(),
            _ => BTreeSet::new(),
        };
        if got != want {
            bad.push(format!(
                "case {case} (group {as_group}): want {want:?}; got {body:?}"
            ));
        }
    }
    println!("REF on (ask text): {n} tables (half made of parts, turned), {items} items on / overhanging / beside / floating, {} disagree", bad.len());
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

#[test]
fn uses_and_depends_by_text_match_the_stacks_built() {
    let mut r = Mix(14);
    let mut bad = Vec::new();
    let n = 220;
    for case in 0..n {
        let mut nodes = vec![
            group("lib"),
            json!({"path": "lib/cup", "kind": "part", "library": true, "box_min": [-0.04, -0.04, 0.0],
                   "box_max": [0.04, 0.04, 0.1], "material": "ceramic", "mass_kg": 0.3}),
            group("s"),
            bx(
                "s/floor",
                20.0,
                20.0,
                0.1,
                [0.0, 0.0, -0.1],
                0.0,
                1e4,
                "concrete",
                "static",
            ),
        ];
        // Stacks on the floor: each a column of 1-4 boxes; the top of some is a cup instance.
        let mut rests: Vec<(String, String)> = Vec::new(); // (thing, on)
        let mut cups = Vec::new();
        let stacks = 1 + r.pick(4);
        for k in 0..stacks {
            let (x, y) = (k as f64 * 2.0, r.f(-1.0, 1.0));
            let mut z = 0.0;
            let mut below = "floor".to_string();
            let levels = 1 + r.pick(4);
            for l in 0..levels {
                let name = format!("b{k}_{l}");
                let h = r.f(0.1, 0.4);
                let half = 0.3 - 0.05 * l as f64;
                nodes.push(bx(
                    &format!("s/{name}"),
                    half,
                    half,
                    h,
                    [x, y, z],
                    0.0,
                    2.0,
                    "wood",
                    "dynamic",
                ));
                rests.push((name.clone(), below.clone()));
                below = name;
                z += h;
            }
            if r.pick(2) == 0 {
                let name = format!("cup{k}");
                nodes.push(
                    json!({"path": format!("s/{name}"), "kind": "use", "part": "lib/cup",
                                  "position": [x, y, z], "role": "dynamic", "mass_kg": 0.3}),
                );
                rests.push((name.clone(), below.clone()));
                cups.push(name);
            }
        }
        // The question: the floor, a random box, or the library cup.
        let mut names: Vec<String> = rests
            .iter()
            .map(|x| x.0.clone())
            .filter(|x| !x.starts_with("cup"))
            .collect();
        names.push("floor".into());
        let target = if case % 5 == 0 {
            "cup".to_string()
        } else {
            names[r.pick(names.len())].clone()
        };
        let mut want: BTreeMap<String, &str> = BTreeMap::new();
        if target == "cup" {
            for c in &cups {
                want.insert(c.clone(), "instance of");
            }
        } else {
            // Direct: rests on the target; carried: rests on something that depends on it.
            let mut frontier = vec![target.clone()];
            while let Some(t) = frontier.pop() {
                for (a, b) in &rests {
                    if *b == t && !want.contains_key(a) {
                        want.insert(
                            a.clone(),
                            if t == target {
                                "rests on it"
                            } else {
                                "carried by it"
                            },
                        );
                        frontier.push(a.clone());
                    }
                }
            }
        }
        let path = if target == "cup" {
            "lib/cup".to_string()
        } else {
            format!("s/{target}")
        };
        let mut s = session(&world(nodes));
        let parse = |body: &[String]| -> BTreeMap<String, String> {
            body.iter()
                .skip(1)
                .filter_map(|l| {
                    let (nm, why) = l.split_once(" (")?;
                    Some((
                        nm.trim_start_matches("s/").to_string(),
                        why.trim_end_matches(')').to_string(),
                    ))
                })
                .collect()
        };
        let dep = ask(&mut s, &format!("depends {path}"));
        let got = parse(&dep);
        let want_s: BTreeMap<String, String> = want
            .iter()
            .map(|(a, b)| (a.clone(), b.to_string()))
            .collect();
        let count_ok = dep
            .first()
            .is_some_and(|l| l.ends_with(&format!(": {}", want.len())));
        if got != want_s || !count_ok {
            bad.push(format!(
                "case {case} depends {path}: want {want_s:?}; got {dep:?}"
            ));
        }
        let uses = ask(&mut s, &format!("uses {path}"));
        let want_u: BTreeMap<String, String> = if target == "cup" {
            cups.iter()
                .map(|c| (c.clone(), "instance of".to_string()))
                .collect()
        } else {
            BTreeMap::new()
        };
        if parse(&uses) != want_u {
            bad.push(format!(
                "case {case} uses {path}: want {want_u:?}; got {uses:?}"
            ));
        }
    }
    println!("REF uses/depends (ask text): {n} worlds of 1-4 stacks (1-4 levels, cup instances of a library part), {} disagree", bad.len());
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}

#[test]
fn compare_by_text_lists_exactly_the_differences_built() {
    let mut r = Mix(15);
    let mut bad = Vec::new();
    let n = 240;
    let mats = ["wood", "steel", "glass"];
    for case in 0..n {
        let (hx, hy, h) = (r.f(0.05, 1.0), r.f(0.05, 1.0), r.f(0.05, 1.0));
        let m = r.f(0.5, 50.0);
        let mat = mats[r.pick(3)];
        let (d_size, d_mass, d_mat) = (r.pick(3) == 0, r.pick(3) == 0, r.pick(3) == 0);
        let (hx2, hy2, h2) = if d_size {
            (hx * r.f(1.1, 2.0), hy, h)
        } else {
            (hx, hy, h)
        };
        let m2 = if d_mass { m * r.f(1.1, 3.0) } else { m };
        let mat2 = if d_mat {
            mats[(mats.iter().position(|x| *x == mat).unwrap_or(0) + 1) % 3]
        } else {
            mat
        };
        let (y1, y2) = (r.f(-3.1, 3.1), r.f(-3.1, 3.1));
        let nodes = vec![
            group("s"),
            bx("s/a", hx, hy, h, [0.0, 0.0, 0.0], y1, m, mat, "dynamic"),
            bx(
                "s/b",
                hx2,
                hy2,
                h2,
                [5.0, 3.0, 0.0],
                y2,
                m2,
                mat2,
                "dynamic",
            ),
        ];
        let mut s = session(&world(nodes));
        let body = ask(&mut s, "compare s/a with s/b");
        let mut want = BTreeSet::new();
        if d_size {
            want.insert("size");
        }
        if d_mass {
            want.insert("mass");
        }
        if d_mat {
            want.insert("material");
        }
        let got: BTreeSet<&str> = body
            .iter()
            .skip(1)
            .filter_map(|l| l.split_whitespace().next())
            .collect();
        let head_ok = body.first().is_some_and(|l| {
            if want.is_empty() {
                l.contains("no difference")
            } else {
                l.ends_with(&format!("{} difference(s)", want.len()))
            }
        });
        // The size line states both sizes.
        let size_ok = !d_size
            || body.iter().any(|l| {
                let v = nums(l.strip_prefix("size").unwrap_or("x"));
                l.starts_with("size")
                    && v.len() >= 6
                    && close(v[0], 2.0 * hx)
                    && close(v[3], 2.0 * hx2)
            });
        if got != want || !head_ok || !size_ok {
            bad.push(format!("case {case}: want {want:?}; got {body:?}"));
        }
    }
    println!("REF compare (ask text): {n} pairs (size, mass, material changed or not; turned), {} disagree", bad.len());
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
