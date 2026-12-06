//! T31 ("five sessions, one house") and T30 ("no-look") fixtures, the scripted reference
//! agent, and the independent requirement checker.
//!
//! The checker ([`check_export`]) reads only the plain JSON export (`forma.graph-export/1`)
//! and recomputes every requirement from boxes, positions and names with its own geometry;
//! it never calls the expectation engine or the query module.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use serde_json::Value;

use super::session::ExpectSession;
use crate::graph::gen::generate;
use crate::graph::session::GraphSession;
use crate::graph::store::{Geom, Graph, Kind, NodeId, Params};
use crate::graph::tokens::estimate;
use crate::math::{Pose, V3};
use crate::types::BodyKind;

/// The eight requirements of session 1, in prose (kept verbatim as goals).
pub const T31_PROSE: [&str; 8] = [
    "every doorway stays clear",
    "nothing floats, tips over or hangs off an edge",
    "nothing tips over",
    "no two objects pass through each other",
    "every lamp stays within reach of its floor",
    "things of one kind in a room share a material",
    "each kitchen keeps three stools",
    "books stay on the living-room wall shelf",
];

const A: &str = "building_1/floor_1/apt_1";
const B: &str = "building_1/floor_2/apt_2";
/// Machines of the mechanism stand-in.
pub const MACHINES: usize = 13;

/// The 40 edits, 8 per session: the house edits of the graph track's T31 fixture with one
/// edit per session replaced by an edit of the mechanism.
pub fn t31_edits() -> Vec<Vec<String>> {
    let s = |v: &[&str]| {
        v.iter()
            .map(|x| x.replace("{A}", A).replace("{B}", B))
            .collect::<Vec<_>>()
    };
    vec![
        s(&[
            "move {A}/living/chair_1 by (0.05,0,0)",
            "set {A}/living/vase material=glass",
            "rename {A}/living/table dining_table",
            "move {A}/living/sofa by (0,-0.1,0)",
            "move workshop/machine_3/wheel_2b by (0,0,0.003)",
            "move {A}/kitchen/stool_1 by (0.1,0,0)",
            "set {A}/kitchen/jar_2 material=steel",
            "move {A}/bedroom/nightstand_r by (0,0,0.4)",
        ]),
        s(&[
            "move {A}/bedroom/nightstand_r by (0,0,-0.4)",
            "set {A}/kitchen/jar_2 material=glass",
            "move {B}/living/chair_2 by (-0.05,0,0)",
            "set {B}/bedroom/bed material=oak",
            "drop workshop/machine_5/bolt_7",
            "move {B}/living/book_3 by (0,0,0.3)",
            "set {B}/living/vase scale=1.05",
            "drop {B}/kitchen/stool_3",
        ]),
        s(&[
            "move {B}/living/book_3 by (0,0,-0.3)",
            "make {B}/kitchen/stool_3 like {B}/kitchen/stool_2 at (0,0,0)",
            "move {A}/living/chair_2 by (0,0.05,0)",
            "set workshop/machine_2/can scale=4",
            "move {B}/bedroom/lamp_r by (0,0,2.5)",
            "set {B}/living/table mass=30kg",
            "move {A}/kitchen/stool_2 by (0,-0.05,0)",
            "move {A}/living/chair_4 by (-0.6,0,0)",
        ]),
        s(&[
            "move {B}/bedroom/lamp_r by (0,0,-2.5)",
            "move {A}/living/chair_4 by (0.6,0,0)",
            "set {B}/living/sofa material=leather",
            "move {B}/bedroom/nightstand_l by (0.02,0,0)",
            "rename {B}/living/vase vase_blue",
            "move workshop/machine_7/lid by (0.5,0,0)",
            "move {A}/living/book_1 by (0,0.05,0)",
            "move {A}/kitchen/fridge by (0,-1.6,0)",
        ]),
        s(&[
            "move {A}/kitchen/fridge by (0,1.6,0)",
            "set {A}/bedroom/wardrobe material=auto",
            "move {B}/kitchen/stool_1 by (0.05,0,0)",
            "set {B}/living/chair_1 mass=6kg",
            "move {A}/bedroom/bed by (0,-0.02,0)",
            "move workshop/machine_9/bolt_4 by (0.03,0,0)",
            "rename {A}/living/dining_table table",
            "move {B}/living/chair_3 by (0,0.02,0)",
        ]),
    ]
}

/// Adds the mechanism stand-in: `MACHINES` machines of 24 parts (base, side plates, a hinged
/// lid, two axles with wheels at their ends, a row of 12 bolts, a can behind the hinge).
pub fn add_workshop(g: &mut Graph) {
    let root = g.root;
    let lib = g.resolve("lib").unwrap_or(root);
    let mut parts: BTreeMap<String, NodeId> = BTreeMap::new();
    let mut part = |g: &mut Graph, name: &str, d: [f64; 3]| -> NodeId {
        if let Some(&p) = parts.get(name) {
            return p;
        }
        let ge = Geom::boxed(
            V3::new(-d[0] / 2.0, -d[1] / 2.0, 0.0),
            V3::new(d[0] / 2.0, d[1] / 2.0, d[2]),
        );
        let id = g
            .add(
                lib,
                &format!("ws_{name}"),
                Kind::Part,
                Params {
                    geom: Some(Arc::new(ge)),
                    material: Some("steel".into()),
                    ..Default::default()
                },
            )
            .expect("workshop part");
        g.nodes[id.ix()].library = true;
        parts.insert(name.to_string(), id);
        id
    };
    let ws = g
        .add(root, "workshop", Kind::Group, Params::default())
        .expect("workshop");
    let floor = part(g, "floor", [44.0, 6.0, 0.25]);
    add_use(
        g,
        ws,
        "floor",
        floor,
        V3::new(78.0, 1.0, -0.25),
        false,
        "concrete",
    );
    for m in 0..MACHINES {
        let o = V3::new(58.0 + 3.2 * m as f64, 0.0, 0.0);
        let mg = g
            .add(
                ws,
                &format!("machine_{}", m + 1),
                Kind::Group,
                Params::default(),
            )
            .expect("machine");
        let mut p = |name: &str, d: [f64; 3], g: &mut Graph| part(g, name, d);
        let base = p("base", [1.2, 0.8, 0.05], g);
        add_use(g, mg, "base", base, o, false, "steel");
        let side = p("side", [0.05, 0.8, 0.5], g);
        add_use(
            g,
            mg,
            "side_l",
            side,
            o + V3::new(-0.575, 0.0, 0.05),
            false,
            "steel",
        );
        add_use(
            g,
            mg,
            "side_r",
            side,
            o + V3::new(0.575, 0.0, 0.05),
            false,
            "steel",
        );
        let lid = p("lid", [1.2, 0.8, 0.02], g);
        add_use(
            g,
            mg,
            "lid",
            lid,
            o + V3::new(0.0, 0.0, 0.55),
            true,
            "steel",
        );
        let axle = p("axle", [0.04, 0.6, 0.04], g);
        let wheel = p("wheel", [0.2, 0.05, 0.2], g);
        for (k, x) in [(1, -0.25), (2, 0.25)] {
            add_use(
                g,
                mg,
                &format!("axle_{k}"),
                axle,
                o + V3::new(x, 0.0, 0.13),
                false,
                "steel",
            );
            add_use(
                g,
                mg,
                &format!("wheel_{k}a"),
                wheel,
                o + V3::new(x, -0.325, 0.05),
                false,
                "rubber",
            );
            add_use(
                g,
                mg,
                &format!("wheel_{k}b"),
                wheel,
                o + V3::new(x, 0.325, 0.05),
                false,
                "rubber",
            );
        }
        let bolt = p("bolt", [0.02, 0.02, 0.03], g);
        for b in 0..12 {
            add_use(
                g,
                mg,
                &format!("bolt_{}", b + 1),
                bolt,
                o + V3::new(-0.44 + 0.08 * b as f64, -0.37, 0.05),
                true,
                "steel",
            );
        }
        let can = p("can", [0.1, 0.1, 0.25], g);
        add_use(
            g,
            mg,
            "can",
            can,
            o + V3::new(-0.8, 0.0, 0.0),
            true,
            "steel",
        );
    }
}

fn add_use(
    g: &mut Graph,
    parent: NodeId,
    name: &str,
    part: NodeId,
    at: V3,
    dynamic: bool,
    mat: &str,
) -> NodeId {
    g.add(
        parent,
        name,
        Kind::Use,
        Params {
            pose: Pose::from_translation(at),
            part: Some(part),
            material: Some(mat.to_string()),
            role: Some(if dynamic {
                BodyKind::Dynamic
            } else {
                BodyKind::Static
            }),
            ..Default::default()
        },
    )
    .expect("unique name")
}

/// The T31 world: the 2,000-object house (apartments, seed 31) and the workshop.
pub fn t31_world() -> (Graph, crate::graph::derive::Rules) {
    let w = generate("apartments", 2000, 31, false).expect("theme");
    let mut g = w.graph;
    add_workshop(&mut g);
    (g, w.rules)
}

/// One call of the reference agent.
#[derive(Clone, Debug)]
pub struct Call {
    pub tool: String,
    pub text: String,
    pub reply_tokens: usize,
    pub input_tokens: usize,
}

/// A session's record.
#[derive(Clone, Debug, Default)]
pub struct SessionLog {
    pub brief_tokens: usize,
    pub calls: Vec<Call>,
    /// Expectations failing at the end of the session (engine's view).
    pub failing_end: usize,
    /// Repairs applied.
    pub repairs: usize,
}

pub fn call(s: &mut ExpectSession, log: &mut SessionLog, tool: &str, text: &str) -> String {
    let r = s.call(tool, text);
    if std::env::var("T31_TRACE").is_ok() {
        eprintln!("=> {tool} {text}\n{}", r.text);
    }
    log.calls.push(Call {
        tool: tool.into(),
        text: text.into(),
        reply_tokens: r.tokens,
        input_tokens: estimate(text),
    });
    r.text
}

/// The executable repairs printed in a reply (`-> <statement>`), most restorative first.
pub fn repairs_in(reply: &str) -> Vec<String> {
    let mut v: Vec<String> = Vec::new();
    for l in reply.lines() {
        let l = l.trim();
        if !(l.starts_with("FAIL e") || l.starts_with("e") && l.contains(": FAIL")) {
            continue;
        }
        if let Some((_, r)) = l.rsplit_once(" -> ") {
            let r = r.split(" (was ").next().unwrap_or(r);
            let r = r.split(" or ").next().unwrap_or(r).trim();
            // A trailing note in parentheses (not a vector) is not part of the statement.
            let r = match r.rfind(" (") {
                Some(i)
                    if r.ends_with(')') && r[i + 2..].chars().any(|c| c.is_ascii_alphabetic()) =>
                {
                    r[..i].trim()
                }
                _ => r,
            };
            let verb = r.split_whitespace().next().unwrap_or("");
            if matches!(verb, "make" | "put" | "move" | "set" | "drop") {
                v.push(r.to_string());
            }
        }
    }
    let rank = |r: &String| match r.split_whitespace().next() {
        Some("make") => 0,
        Some("put") => 1,
        Some("move") => 2,
        _ => 3,
    };
    v.sort_by_key(rank);
    v.dedup();
    v
}

/// Applies printed repairs; while expectations fail, reads `ask expects failing` and applies
/// the first executable repair (≤ `max` repairs). A repair that does not change the failing
/// set ends the loop.
pub fn repair_loop(s: &mut ExpectSession, log: &mut SessionLog, reply: String, max: usize) {
    if !reply.contains("FAIL e") && !reply.contains(": FAIL") {
        return;
    }
    let mut tried: BTreeSet<String> = BTreeSet::new();
    let mut n = 0;
    loop {
        let failing = call(s, log, "ask", "expects failing");
        let reps: Vec<String> = repairs_in(&failing)
            .into_iter()
            .filter(|r| !tried.contains(r))
            .collect();
        if reps.is_empty() {
            break;
        }
        for r in reps {
            if n >= max {
                return;
            }
            n += 1;
            log.repairs += 1;
            call(s, log, "world", &r);
            tried.insert(r);
        }
    }
}

/// Runs T31 with the scripted reference agent. Between sessions the session is saved and
/// restored (a process restart; the agent's context is gone): it resumes from `ask brief`.
pub fn run_t31() -> (Vec<SessionLog>, ExpectSession, Graph) {
    let (g, rules) = t31_world();
    let base = g.clone();
    let mut s = ExpectSession::new(GraphSession::new(g, rules.clone()), Some(base.clone()));
    let mut logs = Vec::new();
    for (k, edits) in t31_edits().iter().enumerate() {
        if k > 0 {
            let saved = s.save();
            s = ExpectSession::restore(base.clone(), rules.clone(), &saved).expect("restore");
        }
        let mut log = SessionLog::default();
        let brief = call(&mut s, &mut log, "ask", "brief");
        log.brief_tokens = log.calls[0].reply_tokens;
        repair_loop(&mut s, &mut log, brief, 8);
        if k == 0 {
            // Requirements first: each goal kept verbatim, its candidates accepted.
            let text: Vec<String> = T31_PROSE
                .iter()
                .map(|p| format!("goal {p}; expect accept all"))
                .collect();
            call(&mut s, &mut log, "world", &text.join("; "));
            // Design intent of one machine, accepted from the engine's proposals, and the
            // lids' swing for every machine (one statement each).
            call(
                &mut s,
                &mut log,
                "ask",
                "propose in workshop/machine_3 n=40",
            );
            call(&mut s, &mut log, "world", "expect accept all");
            for m in [2, 5, 9] {
                call(
                    &mut s,
                    &mut log,
                    "ask",
                    &format!("propose in workshop/machine_{m} n=40"),
                );
                call(&mut s, &mut log, "world", "expect accept all");
            }
            let lids: Vec<String> = (1..=MACHINES)
                .map(|m| format!("expect workshop/machine_{m}/lid clear over swing workshop/machine_{m}/lid axis=y open=100deg"))
                .collect();
            call(&mut s, &mut log, "world", &lids.join("; "));
        }
        for e in edits {
            let r = call(&mut s, &mut log, "world", e);
            repair_loop(&mut s, &mut log, r, 8);
        }
        log.failing_end =
            s.ex.live()
                .filter(|e| e.outcome.holds == Some(false))
                .count();
        logs.push(log);
    }
    (logs, s, base)
}

// --------------------------------------------------------------------------------------
// Independent requirement checker (reads only the JSON export)
// --------------------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct Bx {
    path: String,
    name: String,
    parent: String,
    lo: [f64; 3],
    hi: [f64; 3],
    dynamic: bool,
    material: String,
}

fn stem_of(n: &str) -> &str {
    let t = n.trim_end_matches(|c: char| c.is_ascii_digit());
    if t.len() == n.len() || t.is_empty() {
        n
    } else {
        t.trim_end_matches(['_', '.', '-'])
    }
}

fn boxes(v: &Value) -> Vec<Bx> {
    let nodes = v["nodes"].as_array().cloned().unwrap_or_default();
    let mut part_box: BTreeMap<String, ([f64; 3], [f64; 3])> = BTreeMap::new();
    let arr = |x: &Value| -> [f64; 3] {
        let a = x.as_array().cloned().unwrap_or_default();
        [
            a.first().and_then(Value::as_f64).unwrap_or(0.0),
            a.get(1).and_then(Value::as_f64).unwrap_or(0.0),
            a.get(2).and_then(Value::as_f64).unwrap_or(0.0),
        ]
    };
    for n in &nodes {
        if n["box_min"].is_array() {
            part_box.insert(
                n["path"].as_str().unwrap_or("").to_string(),
                (arr(&n["box_min"]), arr(&n["box_max"])),
            );
        }
    }
    let mut out = Vec::new();
    for n in &nodes {
        if n["library"].as_bool() == Some(true) || n["position"].is_null() {
            continue;
        }
        let path = n["path"].as_str().unwrap_or("").to_string();
        let (blo, bhi) = match n["part"].as_str() {
            Some(p) => match part_box.get(p) {
                Some(b) => *b,
                None => continue,
            },
            None => match part_box.get(&path) {
                Some(b) => *b,
                None => continue,
            },
        };
        let p = arr(&n["position"]);
        let s = n["scale"].as_f64().unwrap_or(1.0);
        // Export worlds are axis-aligned (rotation identity); checked here.
        let q = n["rotation_xyzw"].as_array().cloned().unwrap_or_default();
        let w = q.get(3).and_then(Value::as_f64).unwrap_or(1.0);
        assert!(
            w.abs() > 0.999_999,
            "checker supports axis-aligned exports only"
        );
        let lo = [p[0] + blo[0] * s, p[1] + blo[1] * s, p[2] + blo[2] * s];
        let hi = [p[0] + bhi[0] * s, p[1] + bhi[1] * s, p[2] + bhi[2] * s];
        let name = path.rsplit('/').next().unwrap_or("").to_string();
        let parent = path
            .rsplit_once('/')
            .map_or(String::new(), |x| x.0.to_string());
        out.push(Bx {
            path,
            name,
            parent,
            lo,
            hi,
            dynamic: n["role"].as_str() == Some("dynamic"),
            material: n["material"].as_str().unwrap_or("-").to_string(),
        });
    }
    out
}

fn ov(a: &Bx, b: &Bx, k: usize) -> f64 {
    a.hi[k].min(b.hi[k]) - a.lo[k].max(b.lo[k])
}

/// Per requirement (1-based, the eight prose ones, then 9 = machine wheels on their axles,
/// 10 = 12 evenly spaced bolts per machine, 11 = lids open 100° without hitting anything):
/// the list of violations.
pub fn check_export(v: &Value) -> BTreeMap<usize, Vec<String>> {
    let bs = boxes(v);
    let tol = v["rules"]["contact_tol_m"].as_f64().unwrap_or(0.005);
    let reach = v["rules"]["reach_m"].as_f64().unwrap_or(2.1);
    let door_clear = v["rules"]["door_clear_m"].as_f64().unwrap_or(0.9);
    let ground = bs
        .iter()
        .filter(|b| !b.dynamic)
        .map(|b| b.lo[2])
        .fold(f64::INFINITY, f64::min);
    // Grid for neighbours.
    let cell = 1.0;
    let mut grid: BTreeMap<(i64, i64), Vec<usize>> = BTreeMap::new();
    for (i, b) in bs.iter().enumerate() {
        let (x0, x1) = (
            (b.lo[0] / cell).floor() as i64,
            (b.hi[0] / cell).floor() as i64,
        );
        let (y0, y1) = (
            (b.lo[1] / cell).floor() as i64,
            (b.hi[1] / cell).floor() as i64,
        );
        if (x1 - x0 + 1) * (y1 - y0 + 1) > 400 {
            grid.entry((i64::MAX, 0)).or_default().push(i);
            continue;
        }
        for x in x0..=x1 {
            for y in y0..=y1 {
                grid.entry((x, y)).or_default().push(i);
            }
        }
    }
    let near = |lo: [f64; 3], hi: [f64; 3]| -> Vec<usize> {
        let mut v: BTreeSet<usize> = BTreeSet::new();
        for x in (lo[0] / cell).floor() as i64..=(hi[0] / cell).floor() as i64 {
            for y in (lo[1] / cell).floor() as i64..=(hi[1] / cell).floor() as i64 {
                if let Some(c) = grid.get(&(x, y)) {
                    v.extend(c.iter().copied());
                }
            }
        }
        if let Some(c) = grid.get(&(i64::MAX, 0)) {
            v.extend(c.iter().copied());
        }
        v.into_iter().collect()
    };
    let floorlike =
        |b: &Bx| (b.hi[0] - b.lo[0]) * (b.hi[1] - b.lo[1]) > 4.0 && b.hi[2] - b.lo[2] < 0.5;
    let mut out: BTreeMap<usize, Vec<String>> = (1..=11).map(|k| (k, Vec::new())).collect();
    for (i, a) in bs.iter().enumerate() {
        let nb = near(
            [a.lo[0] - 1.0, a.lo[1] - 1.0, 0.0],
            [a.hi[0] + 1.0, a.hi[1] + 1.0, 0.0],
        );
        // 4: overlaps deeper than 5 mm.
        for &j in &nb {
            if j <= i {
                continue;
            }
            let b = &bs[j];
            let d = ov(a, b, 0).min(ov(a, b, 1)).min(ov(a, b, 2));
            if d > 0.005 {
                out.entry(4)
                    .or_default()
                    .push(format!("{} into {} by {:.3}", a.path, b.path, d));
            }
        }
        // 2, 3: dynamic things rest on something with their centre over the support.
        if a.dynamic {
            let sup: Vec<&Bx> = nb
                .iter()
                .map(|&j| &bs[j])
                .filter(|b| {
                    b.path != a.path
                        && (b.hi[2] - a.lo[2]).abs() <= tol
                        && ov(a, b, 0) > 0.001
                        && ov(a, b, 1) > 0.001
                })
                .collect();
            let on_ground = a.lo[2] <= ground + tol;
            if sup.is_empty() && !on_ground {
                out.entry(2).or_default().push(format!("{} floats", a.path));
            } else if !sup.is_empty() {
                let c = [(a.lo[0] + a.hi[0]) / 2.0, (a.lo[1] + a.hi[1]) / 2.0];
                // Centre within the bounding rectangle of the contact patches.
                let (mut l0, mut l1, mut h0, mut h1) = (
                    f64::INFINITY,
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                    f64::NEG_INFINITY,
                );
                for b in &sup {
                    l0 = l0.min(a.lo[0].max(b.lo[0]));
                    l1 = l1.min(a.lo[1].max(b.lo[1]));
                    h0 = h0.max(a.hi[0].min(b.hi[0]));
                    h1 = h1.max(a.hi[1].min(b.hi[1]));
                }
                if c[0] < l0 - 1e-9 || c[0] > h0 + 1e-9 || c[1] < l1 - 1e-9 || c[1] > h1 + 1e-9 {
                    out.entry(3).or_default().push(format!("{} tips", a.path));
                    out.entry(2)
                        .or_default()
                        .push(format!("{} hangs off", a.path));
                }
            }
        }
        // 5: lamps' tops within reach above the floor beneath.
        if a.name.starts_with("lamp") {
            let fl = nb
                .iter()
                .map(|&j| &bs[j])
                .filter(|b| {
                    floorlike(b)
                        && b.hi[2] <= a.lo[2] + 1e-6
                        && ov(a, b, 0) > 0.0
                        && ov(a, b, 1) > 0.0
                })
                .map(|b| b.hi[2])
                .fold(ground, f64::max);
            if a.hi[2] - fl > reach + 1e-9 {
                out.entry(5).or_default().push(format!(
                    "{} top {:.2} m above its floor",
                    a.path,
                    a.hi[2] - fl
                ));
            }
        }
        // 8: books in living rooms rest on a wall shelf.
        if a.parent.ends_with("/living") && stem_of(&a.name) == "book" {
            let ok = nb.iter().map(|&j| &bs[j]).any(|b| {
                b.name == "wall_shelf"
                    && (b.hi[2] - a.lo[2]).abs() <= tol
                    && ov(a, b, 0) > 0.0
                    && ov(a, b, 1) > 0.0
            });
            if !ok {
                out.entry(8)
                    .or_default()
                    .push(format!("{} not on its wall shelf", a.path));
            }
        }
        // 1: door clear zones (both sides, the leaf's width, from 2 cm above its foot).
        if a.name == "door" || a.name.starts_with("door_") {
            let thin = if a.hi[0] - a.lo[0] < a.hi[1] - a.lo[1] {
                0
            } else {
                1
            };
            let mut zlo = a.lo;
            let mut zhi = a.hi;
            zlo[thin] -= door_clear;
            zhi[thin] += door_clear;
            zlo[2] += 0.02;
            for &j in &near(zlo, zhi) {
                let b = &bs[j];
                if b.path == a.path || floorlike(b) {
                    continue;
                }
                // Things touching the closed leaf (walls, frame) are not obstructions.
                let touches = (0..3).all(|k| ov(a, b, k) >= -tol);
                if touches {
                    continue;
                }
                let d = (0..3)
                    .map(|k| b.hi[k].min(zhi[k]) - b.lo[k].max(zlo[k]))
                    .fold(f64::INFINITY, f64::min);
                if d > 1e-4 {
                    out.entry(1)
                        .or_default()
                        .push(format!("{} in the clear zone of {}", b.path, a.path));
                }
            }
        }
    }
    // 6: one material per kind in each group.
    let mut kinds: BTreeMap<(String, String), BTreeSet<String>> = BTreeMap::new();
    for b in &bs {
        kinds
            .entry((b.parent.clone(), stem_of(&b.name).to_string()))
            .or_default()
            .insert(b.material.clone());
    }
    for ((p, k), m) in &kinds {
        if m.len() > 1 {
            out.entry(6).or_default().push(format!("{p}: {k} in {m:?}"));
        }
    }
    // 7: three stools per kitchen.
    let mut stools: BTreeMap<String, usize> = BTreeMap::new();
    for b in bs.iter().filter(|b| b.parent.ends_with("/kitchen")) {
        stools.entry(b.parent.clone()).or_insert(0);
        if stem_of(&b.name) == "stool" {
            *stools.entry(b.parent.clone()).or_insert(0) += 1;
        }
    }
    for (k, n) in stools {
        if n != 3 {
            out.entry(7)
                .or_default()
                .push(format!("{k} has {n} stools"));
        }
    }
    // 9-11: the machines.
    for m in 1..=MACHINES {
        let pre = format!("workshop/machine_{m}/");
        let get = |n: &str| bs.iter().find(|b| b.path == format!("{pre}{n}"));
        for k in [1, 2] {
            let Some(ax) = get(&format!("axle_{k}")) else {
                out.entry(9)
                    .or_default()
                    .push(format!("{pre}axle_{k} missing"));
                continue;
            };
            let c = [(ax.lo[0] + ax.hi[0]) / 2.0, (ax.lo[2] + ax.hi[2]) / 2.0];
            for w in ["a", "b"] {
                match get(&format!("wheel_{k}{w}")) {
                    Some(wh) => {
                        let cw = [(wh.lo[0] + wh.hi[0]) / 2.0, (wh.lo[2] + wh.hi[2]) / 2.0];
                        if (cw[0] - c[0]).abs() > 1e-4 || (cw[1] - c[1]).abs() > 1e-4 {
                            out.entry(9)
                                .or_default()
                                .push(format!("{pre}wheel_{k}{w} off its axle"));
                        }
                    }
                    None => out
                        .entry(9)
                        .or_default()
                        .push(format!("{pre}wheel_{k}{w} missing")),
                }
            }
        }
        let mut xs: Vec<f64> = bs
            .iter()
            .filter(|b| b.path.starts_with(&pre) && stem_of(&b.name) == "bolt")
            .map(|b| (b.lo[0] + b.hi[0]) / 2.0)
            .collect();
        xs.sort_by(f64::total_cmp);
        let even = xs.windows(2).all(|w| (w[1] - w[0] - 0.08).abs() <= 1e-3);
        if xs.len() != 12 || !even {
            out.entry(10)
                .or_default()
                .push(format!("{pre}: {} bolts, even {even}", xs.len()));
        }
        // Lid swing: about its bottom -x edge (axis y), 0..100 deg in 1 deg steps; the
        // swept leaf against every other thing, as oriented-box separation (SAT).
        if let Some(lid) = get("lid") {
            let h = [
                (lid.hi[0] - lid.lo[0]) / 2.0,
                (lid.hi[1] - lid.lo[1]) / 2.0,
                (lid.hi[2] - lid.lo[2]) / 2.0,
            ];
            let hinge = [lid.lo[0], lid.lo[2]];
            let cy = (lid.lo[1] + lid.hi[1]) / 2.0;
            let others: Vec<&Bx> = bs
                .iter()
                .filter(|b| {
                    b.path != lid.path
                        && b.lo[0] < lid.hi[0] + 1.5
                        && b.hi[0] > lid.lo[0] - 1.5
                        && (b.lo[1] - cy).abs() < 3.0
                })
                .collect();
            let mut hit = None;
            for deg in 1..=100 {
                let t = (deg as f64).to_radians();
                // Lid centre relative to the hinge (x, z), rotated so the free end lifts.
                let (rx, rz) = (h[0], h[2]);
                let (c, s) = (t.cos(), t.sin());
                let cx = hinge[0] + rx * c - rz * s;
                let cz = hinge[1] + rx * s + rz * c;
                for b in &others {
                    // SAT in the x–z plane (y overlap checked separately): axes x, z, and the
                    // lid's two in-plane axes.
                    if ov(lid, b, 1) <= 0.0 {
                        continue;
                    }
                    let corners_b = [
                        [b.lo[0], b.lo[2]],
                        [b.hi[0], b.lo[2]],
                        [b.lo[0], b.hi[2]],
                        [b.hi[0], b.hi[2]],
                    ];
                    let u = [c, s];
                    let wv = [-s, c];
                    let lid_c = [
                        [
                            cx + u[0] * h[0] + wv[0] * h[2],
                            cz + u[1] * h[0] + wv[1] * h[2],
                        ],
                        [
                            cx - u[0] * h[0] + wv[0] * h[2],
                            cz - u[1] * h[0] + wv[1] * h[2],
                        ],
                        [
                            cx + u[0] * h[0] - wv[0] * h[2],
                            cz + u[1] * h[0] - wv[1] * h[2],
                        ],
                        [
                            cx - u[0] * h[0] - wv[0] * h[2],
                            cz - u[1] * h[0] - wv[1] * h[2],
                        ],
                    ];
                    let mut sep = f64::NEG_INFINITY;
                    for ax in [[1.0, 0.0], [0.0, 1.0], u, wv] {
                        let pa: Vec<f64> =
                            lid_c.iter().map(|p| p[0] * ax[0] + p[1] * ax[1]).collect();
                        let pb: Vec<f64> = corners_b
                            .iter()
                            .map(|p| p[0] * ax[0] + p[1] * ax[1])
                            .collect();
                        let (amin, amax) = (
                            pa.iter().cloned().fold(f64::INFINITY, f64::min),
                            pa.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
                        );
                        let (bmin, bmax) = (
                            pb.iter().cloned().fold(f64::INFINITY, f64::min),
                            pb.iter().cloned().fold(f64::NEG_INFINITY, f64::max),
                        );
                        sep = sep.max(bmin - amax).max(amin - bmax);
                    }
                    if sep < -2e-4 {
                        hit = Some(format!("{}lid hits {} at {deg} deg", pre, b.path));
                        break;
                    }
                }
                if hit.is_some() {
                    break;
                }
            }
            if let Some(h) = hit {
                out.entry(11).or_default().push(h);
            }
        }
    }
    out
}
