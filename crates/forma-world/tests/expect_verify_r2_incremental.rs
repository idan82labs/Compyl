//! Verifier, round 2: incremental expectation re-check on a NEW world source (a museum built
//! here as `forma.graph-export/1` JSON and imported, hyphenated CamelCase names, nested
//! containers, a support that lives in a sibling container), fresh seeds, and edit kinds
//! beyond round 1: rename-and-back, renames that collide with a sibling or a glob, drop +
//! re-add under the same path, unit changes (scale x1000 / x0.001) of a thing and of a
//! container, attribute edits that change selector membership, supports removed from outside
//! a selector's container, and save / restore of the session (the graph session has no
//! undo / tx rollback verb: `world tx …` is not a verb here).
//!
//! After every edit every live expectation is compared with (1) the engine's own from-scratch
//! evaluation and (2) a fresh session on a clone of the current graph in which every claim is
//! re-stated from its (current) text. `R2_EDITS=N` (default 600) edits per seed.

use forma_world::expect::session::ExpectSession;
use forma_world::graph::session::GraphSession;
use forma_world::graph::store::NodeId;
use forma_world::rng::Rng;
use forma_world::types::BodyKind;
use serde_json::{json, Value};

fn part(path: &str, half: [f64; 3], pos: [f64; 3], mat: &str, role: &str, mass: f64) -> Value {
    json!({"path": path, "kind": "part", "box_min": [-half[0], -half[1], 0.0],
           "box_max": [half[0], half[1], 2.0 * half[2]], "position": pos,
           "material": mat, "role": role, "mass_kg": mass})
}

/// A museum: `halls` halls in a row, each a room with a floor, three walls and a door leaf;
/// a row of plinths with exhibits; a vitrine (group) with a shelf and items; a mirrored pair
/// of benches; a crate; a vase in `Display` resting on a bracket that lives in `Fixtures`.
pub fn museum(halls: usize, seed: u64) -> Value {
    let mut r = Rng::new(seed);
    let mut n = vec![json!({"path": "Museum", "kind": "place"})];
    for h in 0..halls {
        let hp = format!("Museum/Hall-{}", h + 1);
        let x0 = h as f64 * 14.0;
        n.push(json!({"path": hp, "kind": "place"}));
        n.push(
            json!({"path": format!("{hp}/Floor"), "kind": "part", "box_min": [0.0, 0.0, -0.2],
            "box_max": [12.0, 9.0, 0.0], "position": [x0, 0.0, 0.0], "material": "stone",
            "role": "static", "mass_kg": 40000.0}),
        );
        n.push(part(
            &format!("{hp}/Wall-N"),
            [6.0, 0.06, 1.5],
            [x0 + 6.0, 9.0, 0.0],
            "plaster",
            "static",
            2000.0,
        ));
        n.push(part(
            &format!("{hp}/Wall-W"),
            [0.06, 4.5, 1.5],
            [x0, 4.5, 0.0],
            "plaster",
            "static",
            1500.0,
        ));
        n.push(part(
            &format!("{hp}/Wall-E"),
            [0.06, 4.5, 1.5],
            [x0 + 12.0, 4.5, 0.0],
            "plaster",
            "static",
            1500.0,
        ));
        n.push(part(
            &format!("{hp}/Door-1"),
            [0.45, 0.02, 1.05],
            [x0 + 6.0, 0.0, 0.0],
            "oak",
            "static",
            30.0,
        ));
        for k in 0..4 {
            let x = x0 + 2.0 + 2.5 * k as f64;
            n.push(part(
                &format!("{hp}/Plinth-{}", k + 1),
                [0.3, 0.3, 0.45],
                [x, 6.0, 0.0],
                "stone",
                "static",
                300.0,
            ));
            let m = 5.0 + 10.0 * r.uniform();
            n.push(part(
                &format!("{hp}/Exhibit-{}", k + 1),
                [0.15, 0.15, 0.2],
                [x, 6.0, 0.9],
                "bronze",
                "dynamic",
                m,
            ));
        }
        let v = format!("{hp}/Vitrine");
        n.push(json!({"path": v, "kind": "group"}));
        n.push(part(
            &format!("{v}/Base"),
            [1.0, 0.3, 0.45],
            [x0 + 6.0, 2.5, 0.0],
            "oak",
            "static",
            80.0,
        ));
        n.push(part(
            &format!("{v}/Shelf"),
            [1.0, 0.3, 0.015],
            [x0 + 6.0, 2.5, 0.9],
            "glass",
            "static",
            20.0,
        ));
        for k in 0..5 {
            n.push(part(
                &format!("{v}/Item-{}", k + 1),
                [0.06, 0.06, 0.1],
                [x0 + 5.4 + 0.3 * k as f64, 2.5, 0.93],
                "glass",
                "dynamic",
                0.4,
            ));
        }
        n.push(part(
            &format!("{hp}/Bench-A"),
            [0.8, 0.2, 0.22],
            [x0 + 3.0, 4.0, 0.0],
            "oak",
            "dynamic",
            25.0,
        ));
        n.push(part(
            &format!("{hp}/Bench-B"),
            [0.8, 0.2, 0.22],
            [x0 + 9.0, 4.0, 0.0],
            "oak",
            "dynamic",
            25.0,
        ));
        n.push(part(
            &format!("{hp}/Crate"),
            [0.4, 0.3, 0.3],
            [x0 + 10.5, 1.5, 0.0],
            "pine",
            "dynamic",
            20.0,
        ));
        n.push(json!({"path": format!("{hp}/Fixtures"), "kind": "group"}));
        n.push(part(
            &format!("{hp}/Fixtures/Bracket"),
            [0.2, 0.15, 0.015],
            [x0 + 1.0, 8.7, 1.4],
            "steel",
            "static",
            3.0,
        ));
        n.push(json!({"path": format!("{hp}/Display"), "kind": "group"}));
        n.push(part(
            &format!("{hp}/Display/Vase"),
            [0.08, 0.08, 0.15],
            [x0 + 1.0, 8.7, 1.43],
            "porcelain",
            "dynamic",
            1.5,
        ));
        n.push(part(
            &format!("{hp}/Display/Relic-{}", h + 1),
            [0.05, 0.05, 0.05],
            [x0 + 1.2, 8.7, 1.43],
            "gold",
            "dynamic",
            2.0,
        ));
    }
    json!({"schema": "forma.graph-export/1", "title": "museum", "units": "m, kg",
           "gravity": [0, 0, -9.80665],
           "rules": {"reach_m": 2.0, "door_clear_m": 0.9, "contact_tol_m": 0.002, "penetration_tol_m": 0.001},
           "nodes": n})
}

/// Claim templates; {H} = a hall path, {R} = that hall's relic short name.
pub const TEMPLATES: [&str; 24] = [
    "{H}/Vitrine/Item-* on {H}/Vitrine/Shelf",
    "{H}/Vitrine/Shelf supports {H}/Vitrine/Item-2",
    "{H}/Exhibit-* clear",
    "{H}/Exhibit-1 clear of {H}/Plinth-2",
    "gap {H}/Bench-A to {H}/Bench-B >= 1m",
    "{H}/Crate mass <= 50kg",
    "{H}/Exhibit-* mass <= 30kg",
    "{H}/Vitrine unchanged",
    "{H}/Vitrine/Item-* spaced 0.3m",
    "{H}/Crate fits through {H}/Door-1",
    "{H}/Bench-A same as {H}/Bench-B",
    "{H}/Exhibit-1 stable under 2kg",
    "{H}/Crate size <= (1,1,1)",
    "{H}/Display/Vase on {H}/Fixtures/Bracket",
    "{H}/Vitrine/Item-* top <= 1.5m",
    "{H}/Vitrine uniform material",
    "{H}/Door-1 doorway clear",
    "{H}/Vitrine has 5 Items",
    "{R} mass <= 5kg",
    // Selector subjects.
    "things in {H}/Display where floating clear",
    "things in {H} where material=glass mass <= 1kg",
    "things in {H}/Vitrine where z > 1m top <= 1.6m",
    "things in {H} where mass > 100kg clear",
    "things where mass > 1000kg clear",
];

fn frozen(claim: &str) -> bool {
    claim.contains(" unchanged") || claim.contains(" symmetric")
}

pub struct Rig {
    pub s: ExpectSession,
    pub w: Value,
    pub halls: usize,
}

pub fn rig(halls: usize, seed: u64, k: usize) -> Rig {
    let w = museum(halls, seed);
    let (g, rules) = forma_world::query::import::from_export(&w).expect("import");
    let base = g.clone();
    let mut s = ExpectSession::new(GraphSession::new(g, rules), Some(base));
    for h in 0..k.min(halls) {
        for t in TEMPLATES {
            let c = t
                .replace("{H}", &format!("Museum/Hall-{}", h + 1))
                .replace("{R}", &format!("Relic-{}", h + 1));
            if c.starts_with("things where") && h > 0 {
                continue;
            }
            let r = s.call("world", &format!("expect {c}"));
            assert!(!r.text.contains("ERR"), "{c}: {}", r.text);
        }
    }
    Rig { s, w, halls }
}

fn pick<T: Copy>(r: &mut Rng, v: &[T]) -> Option<T> {
    (!v.is_empty()).then(|| v[(r.next_u64() % v.len() as u64) as usize])
}

/// One random edit: (kind, statement).
pub fn edit(rig: &Rig, r: &mut Rng, k: usize) -> (&'static str, String) {
    let g = &rig.s.gs.g;
    let halls: Vec<NodeId> = g
        .resolve("Museum")
        .map(|m| g.node(m).children.clone())
        .unwrap_or_default();
    let Some(h) = pick(r, &halls) else {
        return ("none", String::new());
    };
    let hp = g.path(h);
    let things: Vec<NodeId> = g
        .descendants(h)
        .into_iter()
        .filter(|&x| forma_world::graph::derive::is_thing(g, x))
        .collect();
    let Some(x) = pick(r, &things) else {
        return ("none", String::new());
    };
    let p = g.path(x);
    let name = g.node(x).name.clone();
    let parent = g.node(x).parent.map(|q| g.path(q)).unwrap_or_default();
    let conts: Vec<NodeId> = g
        .descendants(h)
        .into_iter()
        .filter(|&c| !forma_world::graph::derive::is_thing(g, c) && c != h)
        .collect();
    let u = r.uniform();
    let mats = ["glass", "oak", "steel", "gold", "stone"];
    if u < 0.14 {
        let dz = if r.uniform() < 0.25 { 0.3 } else { 0.0 };
        (
            "move",
            format!(
                "move {p} by ({:.3},{:.3},{dz})",
                r.range(-0.4, 0.4),
                r.range(-0.4, 0.4)
            ),
        )
    } else if u < 0.20 {
        let m = mats[(r.next_u64() % 5) as usize];
        ("material", format!("set {p} material={m}"))
    } else if u < 0.25 {
        let m = [0.3, 4.0, 60.0, 150.0, 1500.0][(r.next_u64() % 5) as usize];
        ("mass", format!("set {p} mass={m}kg"))
    } else if u < 0.29 {
        let role = if g.node(x).params.role == Some(BodyKind::Dynamic) {
            "static"
        } else {
            "dynamic"
        };
        ("role", format!("set {p} role={role}"))
    } else if u < 0.34 {
        let s = [1000.0, 0.001, 1.0][(r.next_u64() % 3) as usize];
        ("units_thing", format!("set {p} scale={s}"))
    } else if u < 0.38 {
        let Some(c) = pick(r, &conts) else {
            return ("none", String::new());
        };
        let s = [1000.0, 0.001, 1.0][(r.next_u64() % 3) as usize];
        ("units_container", format!("set {} scale={s}", g.path(c)))
    } else if u < 0.43 {
        ("drop", format!("drop {p}"))
    } else if u < 0.50 {
        // Remove and re-add under the same path (a copy of a sibling, or of itself first).
        let sib: Vec<NodeId> = things
            .iter()
            .copied()
            .filter(|&y| y != x && g.node(y).parent == g.node(x).parent)
            .collect();
        let at = g.node(x).params.pose.translation;
        match pick(r, &sib) {
            Some(y) => (
                "drop_readd",
                format!(
                    "drop {p}; make {p} like {} at ({:.4},{:.4},{:.4})",
                    g.path(y),
                    at.x,
                    at.y,
                    at.z
                ),
            ),
            None => ("none", String::new()),
        }
    } else if u < 0.55 {
        let at = g.node(x).params.pose.translation;
        (
            "copy",
            format!(
                "make {parent}/{}-c{k} like {p} at ({:.3},{:.3},{:.3})",
                forma_world::graph::store::stem(&name),
                at.x + r.range(-0.6, 0.6),
                at.y + r.range(-0.6, 0.6),
                at.z
            ),
        )
    } else if u < 0.60 {
        let new = if let Some(b) = name.strip_suffix("-v") {
            b.to_string()
        } else {
            format!("{name}-v")
        };
        ("rename_thing_back", format!("rename {p} {new}"))
    } else if u < 0.64 {
        // Rename into a glob's range (Item-x still matches Item-*), or out of it.
        let new = match name.as_str() {
            n if n.starts_with("Item-") => format!("Thing-{k}"),
            n if n.starts_with("Thing-") => format!("Item-{k}"),
            n if n.starts_with("Exhibit-") => format!("Exhibit-{k}x"),
            _ => format!("Item-{k}"),
        };
        ("rename_glob", format!("rename {p} {new}"))
    } else if u < 0.67 {
        // Rename to a sibling's name (should be refused).
        let sib: Vec<NodeId> = things
            .iter()
            .copied()
            .filter(|&y| y != x && g.node(y).parent == g.node(x).parent)
            .collect();
        match pick(r, &sib) {
            Some(y) => ("rename_collide", format!("rename {p} {}", g.node(y).name)),
            None => ("none", String::new()),
        }
    } else if u < 0.73 {
        let Some(c) = pick(r, &conts) else {
            return ("none", String::new());
        };
        let cn = g.node(c).name.clone();
        let new = if let Some(b) = cn.strip_suffix("-v") {
            b.to_string()
        } else {
            format!("{cn}-v")
        };
        ("rename_container", format!("rename {} {new}", g.path(c)))
    } else if u < 0.77 {
        let hn = g.node(h).name.clone();
        let new = if let Some(b) = hn.strip_suffix("-v") {
            b.to_string()
        } else {
            format!("{hn}-v")
        };
        ("rename_hall", format!("rename {hp} {new}"))
    } else if u < 0.82 {
        // Re-parent by copy + drop into another container of the hall (or the hall itself).
        let mut targets = conts.clone();
        targets.push(h);
        let Some(c) = pick(r, &targets) else {
            return ("none", String::new());
        };
        if Some(c) == g.node(x).parent || g.child(c, &name).is_some() {
            return ("none", String::new());
        }
        let at = g.node(x).params.pose.translation;
        (
            "reparent",
            format!(
                "make {}/{name} like {p} at ({:.4},{:.4},{:.4}); drop {p}",
                g.path(c),
                at.x,
                at.y,
                at.z
            ),
        )
    } else if u < 0.87 {
        // Remove what holds a selector's members up from outside the selector's container.
        match g.resolve(&format!("{hp}/Fixtures/Bracket")) {
            Ok(b) => {
                if r.uniform() < 0.5 {
                    ("support_outside", format!("drop {}", g.path(b)))
                } else {
                    (
                        "support_outside",
                        format!("move {} by (0,0,-0.4)", g.path(b)),
                    )
                }
            }
            Err(_) => {
                let at = [
                    1.0 + 14.0 * halls.iter().position(|&q| q == h).unwrap_or(0) as f64,
                    8.7,
                    1.4,
                ];
                (
                    "support_outside",
                    format!(
                        "make {hp}/Fixtures/Bracket like {hp}/Vitrine/Shelf at ({},{},{})",
                        at[0], at[1], at[2]
                    ),
                )
            }
        }
    } else if u < 0.92 {
        ("move_hall", format!("move {hp} by (0.2,0,0)"))
    } else if u < 0.96 {
        let Some(c) = pick(r, &conts) else {
            return ("none", String::new());
        };
        ("drop_container", format!("drop {}", g.path(c)))
    } else {
        ("save_restore", String::from("<save_restore>"))
    }
}

fn same(a: f64, b: f64) -> bool {
    (a.is_nan() && b.is_nan()) || a == b || (a - b).abs() <= 1e-9 * (1.0 + a.abs().max(b.abs()))
}

#[derive(Default, Debug)]
pub struct Tally {
    pub applied: usize,
    pub refused: usize,
    pub vs_full: Vec<String>,
    pub vs_fresh: Vec<String>,
    pub unreported: Vec<String>,
    pub over_budget: usize,
    pub over_text: Vec<String>,
    pub by_kind: std::collections::BTreeMap<&'static str, (usize, usize, usize)>,
}

fn restated(rig: &Rig) -> Vec<(usize, Option<bool>, f64, String)> {
    let gs = GraphSession::new(rig.s.gs.g.clone(), rig.s.gs.d.rules.clone());
    let mut fs = ExpectSession::new(gs, None);
    let mut out = Vec::new();
    for (i, ex) in rig.s.ex.list.iter().enumerate() {
        if !ex.alive || frozen(&ex.text) {
            continue;
        }
        let n0 = fs.ex.list.len();
        let rep = fs.call("world", &format!("expect {}", ex.text));
        let (h, v) = if fs.ex.list.len() > n0 {
            (fs.ex.list[n0].outcome.holds, fs.ex.list[n0].outcome.value)
        } else {
            (None, f64::NAN)
        };
        out.push((
            i,
            h,
            v,
            rep.text.lines().nth(1).unwrap_or("").trim().to_string(),
        ));
    }
    out
}

pub fn run(rig: &mut Rig, seed: u64, n: usize) -> Tally {
    let mut r = Rng::new(seed);
    let mut t = Tally::default();
    let mut prev: Vec<Option<bool>> = rig.s.ex.list.iter().map(|e| e.outcome.holds).collect();
    let mut sf: std::collections::HashSet<usize> = Default::default();
    let mut sr: std::collections::HashSet<usize> = Default::default();
    for k in 0..n {
        let (kind, st) = edit(rig, &mut r, k);
        if st.is_empty() {
            continue;
        }
        let rep_text;
        if st == "<save_restore>" {
            let saved = rig.s.save();
            let (g0, rules) = forma_world::query::import::from_export(&rig.w).expect("import");
            match ExpectSession::restore(g0, rules, &saved) {
                Ok(s2) => rig.s = s2,
                Err(e) => panic!("restore failed: {e}"),
            }
            rep_text = String::from("(restored)");
        } else {
            let rev0 = rig.s.gs.rev();
            let rep = rig.s.call("world", &st);
            if rig.s.gs.rev() == rev0 {
                t.refused += 1;
                continue;
            }
            let est = forma_world::graph::tokens::estimate(&rep.text);
            if est > 300 {
                t.over_budget += 1;
                if t.over_text.len() < 3 {
                    t.over_text
                        .push(format!("[{kind}] `{st}` -> {est} tokens:\n{}", rep.text));
                }
            }
            rep_text = rep.text;
        }
        t.applied += 1;
        let e = t.by_kind.entry(kind).or_default();
        e.0 += 1;
        prev.resize(rig.s.ex.list.len(), None);
        let full = rig.s.with(|cx, ex, _| ex.full(cx));
        let mut bad = 0;
        for (i, f) in full.iter().enumerate() {
            let ex = &rig.s.ex.list[i];
            if !ex.alive {
                continue;
            }
            let inc = &ex.outcome;
            let differ = inc.holds != f.holds
                || (f.holds.is_some() && !(same(inc.value, f.value) && same(inc.margin, f.margin)));
            if !differ {
                sf.remove(&i);
            } else if sf.insert(i) {
                bad += 1;
                if t.vs_full.len() < 30 {
                    t.vs_full.push(format!(
                        "edit {k} [{kind}] `{st}`: e{} `{}` inc {:?} {} vs full {:?} {}",
                        i + 1,
                        ex.text,
                        inc.holds,
                        inc.value,
                        f.holds,
                        f.value
                    ));
                }
            }
            if kind != "save_restore" && prev[i] != inc.holds {
                let id = format!("e{}", i + 1);
                let found = rep_text.match_indices(&id).any(|(j, _)| {
                    !rep_text[j + id.len()..].starts_with(|c: char| c.is_ascii_digit())
                });
                if !found {
                    t.unreported.push(format!(
                        "edit {k} [{kind}] `{st}`: {id} {:?} -> {:?} not in reply:\n{rep_text}",
                        prev[i], inc.holds
                    ));
                }
            }
            prev[i] = inc.holds;
        }
        let mut badf = 0;
        for (i, h, v, line) in restated(rig) {
            let inc = &rig.s.ex.list[i].outcome;
            let differ = inc.holds != h || (h.is_some() && !same(inc.value, v));
            if !differ {
                sr.remove(&i);
            } else if sr.insert(i) {
                badf += 1;
                if t.vs_fresh.len() < 30 {
                    t.vs_fresh.push(format!(
                        "edit {k} [{kind}] `{st}`: e{} `{}` inc {:?} {} vs fresh {:?} {} ({line})",
                        i + 1,
                        rig.s.ex.list[i].text,
                        inc.holds,
                        inc.value,
                        h,
                        v
                    ));
                }
            }
        }
        let e = t.by_kind.entry(kind).or_default();
        e.1 += bad;
        e.2 += badf;
    }
    t
}

fn n_edits() -> usize {
    std::env::var("R2_EDITS")
        .ok()
        .and_then(|x| x.parse().ok())
        .unwrap_or(600)
}

/// The round-2 property test over three fresh seeds.
#[test]
fn r2_incremental_equals_full_and_fresh_on_a_museum() {
    let mut lines = Vec::new();
    let (mut applied, mut refused, mut vf, mut vr, mut un, mut ob) = (0, 0, 0, 0, 0, 0);
    let mut kinds: std::collections::BTreeMap<&'static str, (usize, usize, usize)> =
        Default::default();
    for seed in [31u64, 32, 33] {
        let mut rig = rig(4, seed, 4);
        let t = run(&mut rig, 7000 + seed, n_edits());
        applied += t.applied;
        refused += t.refused;
        vf += t.vs_full.len();
        vr += t.vs_fresh.len();
        un += t.unreported.len();
        ob += t.over_budget;
        for (k, v) in &t.by_kind {
            let e = kinds.entry(k).or_default();
            e.0 += v.0;
            e.1 += v.1;
            e.2 += v.2;
        }
        lines.extend(t.vs_full.into_iter().take(8));
        lines.extend(t.vs_fresh.into_iter().take(8));
        lines.extend(t.unreported.into_iter().take(4));
        lines.extend(t.over_text.into_iter().take(2));
    }
    let report = format!(
        "R2 incremental: {applied} applied ({refused} refused); stale onsets vs full {vf}, vs fresh {vr}; unreported truth changes {un}; replies over budget {ob}\nby kind (applied, stale vs full, vs fresh): {kinds:?}\n{}",
        lines.join("\n")
    );
    println!("{report}");
    assert!(vf == 0 && vr == 0 && un == 0, "{report}");
}

/// Minimal: a claim's second path (the door of `fits through`) is dropped and made again at
/// the same path. A fresh session and the engine's own full check evaluate the new door; the
/// incremental state stays `unknown` (the claim is not re-expanded when its other side
/// re-appears).
#[test]
fn r2_stale_after_drop_and_readd_of_a_claims_other_path() {
    let mut rig = rig(1, 41, 0);
    rig.s.call(
        "world",
        "expect Museum/Hall-1/Crate fits through Museum/Hall-1/Door-1",
    );
    rig.s.call(
        "world",
        "drop Museum/Hall-1/Door-1; make Museum/Hall-1/Door-1 like Museum/Hall-1/Wall-N at (6,0,0)",
    );
    let inc = rig.s.ex.list[0].outcome.holds;
    let full = rig.s.with(|cx, ex, _| ex.full(cx))[0].holds;
    let fresh = restated(&rig)[0].1;
    assert!(
        inc == full && inc == fresh,
        "incremental {inc:?}, full {full:?}, fresh {fresh:?}"
    );
}

/// Minimal: a selector whose membership depends on support (`where floating`) is not
/// re-expanded when the support lives outside the selector's container. The vase and relic in
/// `Display` float once the bracket in `Fixtures` is dropped (the claim FAILs, 3.5 kg); a new
/// bracket is made in `Fixtures` away from them, then MOVED under them (a pose edit outside
/// the selector's container): from scratch nothing matches (unknown), the incremental state
/// keeps the old members.
#[test]
fn r2_stale_selector_when_support_outside_its_container_changes() {
    let mut rig = rig(1, 42, 0);
    rig.s.call(
        "world",
        "expect things in Museum/Hall-1/Display where floating mass <= 1kg",
    );
    let a = rig.s.call("world", "drop Museum/Hall-1/Fixtures/Bracket");
    println!("{}", a.text);
    let rep = rig.s.call(
        "world",
        "make Museum/Hall-1/Fixtures/Bracket2 like Museum/Hall-1/Vitrine/Shelf at (6.0,6.0,0.0)",
    );
    println!("{}", rep.text);
    let rep = rig.s.call(
        "world",
        "move Museum/Hall-1/Fixtures/Bracket2 by (-5.0,2.7,1.4)",
    );
    println!("{}", rep.text);
    let o = &rig.s.ex.list[0].outcome;
    let inc = (o.holds, o.value);
    let f = &rig.s.with(|cx, ex, _| ex.full(cx))[0];
    let full = (f.holds, f.value);
    let fresh = restated(&rig)[0].clone();
    assert!(
        inc.0 == full.0 && inc.0 == fresh.1,
        "incremental {inc:?}, full {full:?}, fresh {:?} ({})",
        (fresh.1, fresh.2),
        fresh.3
    );
}

/// Probe: one selector patch that edits 120 things (every exhibit of 30 halls): incremental
/// vs full vs fresh.
#[test]
fn r2_bulk_selector_patch_matches_full_and_fresh() {
    let mut rig = rig(30, 77, 30);
    let r = rig.s.call(
        "world",
        "set things in Museum where material=bronze mass=150kg",
    );
    println!("{}", r.text);
    let full = rig.s.with(|cx, ex, _| ex.full(cx));
    let fresh = restated(&rig);
    let mut diff = Vec::new();
    for (i, h, _, line) in fresh {
        let inc = rig.s.ex.list[i].outcome.holds;
        if inc != full[i].holds || inc != h {
            diff.push(format!(
                "e{} `{}` inc {inc:?} full {:?} fresh {h:?} ({line})",
                i + 1,
                rig.s.ex.list[i].text,
                full[i].holds
            ));
        }
    }
    let fails = rig
        .s
        .ex
        .list
        .iter()
        .filter(|e| e.outcome.holds == Some(false))
        .count();
    println!(
        "failing after the patch: {fails}; differences: {}",
        diff.len()
    );
    assert!(diff.is_empty(), "{}", diff.join("\n"));
}
