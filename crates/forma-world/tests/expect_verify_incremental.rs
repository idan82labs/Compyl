//! Verifier's property tests for incremental expectation re-checking (track `expect`).
//!
//! Written by the verifier, independent of the builder's gate (`expect_incremental.rs`): a
//! wider set of claim forms (including selector subjects and frozen claims), and edit kinds the
//! builder's gate does not make (renaming containers, re-parenting by copy + drop, role, camera,
//! actor, static structure, library part, whole rooms). After every edit the incremental state
//! is compared with (1) the engine's own from-scratch evaluation (`Expectations::full`, same
//! evaluator, so this checks the dependency index) and (2) a fresh session on a clone of the
//! current graph in which every non-frozen claim is re-stated from its text (this also catches
//! stale subject expansion and stale path resolution). The graph has no undo verb and world
//! rules cannot be edited by a statement, so neither is exercised (said in VERIFY.md).
//!
//! `VERIFY_EDITS=N` (default 400) sets the number of random edits; `VERIFY_SIZES=100,1000,...`
//! runs the cost scan (default: skipped sizes above 1,000).

use forma_world::expect::session::ExpectSession;
use forma_world::graph::gen::generate;
use forma_world::graph::session::GraphSession;
use forma_world::graph::store::{Graph, Kind, NodeId, Params};
use forma_world::math::{Pose, Quat, V3};
use forma_world::rng::Rng;
use forma_world::types::BodyKind;

/// Claim templates: {A} apartment, {B} another apartment, {CAM} camera, {ACT} actor.
const TEMPLATES: [&str; 30] = [
    "{A}/kitchen has 3 stools",
    "{A}/living/book_* on {A}/living/wall_shelf",
    "{A}/living/wall_shelf supports {A}/living/book_2",
    "{A}/living/chair_* clear",
    "{A}/living/chair_1 clear of {A}/living/table",
    "gap {A}/living/chair_1 to {A}/living/table >= 0.1m",
    "{A}/living/sofa gap >= 0.02m",
    "{A}/living/vase stable under 1kg",
    "{A}/bedroom/lamp_l same as {A}/bedroom/lamp_r",
    "{A}/living/sofa fits through {A}/living/door",
    "{A}/kitchen/fridge mass <= 8000kg",
    "{A}/kitchen/stool_* mass <= 30kg",
    "{A}/living unchanged",
    "{A}/kitchen/jar_* spaced 0.4m",
    "{A}/kitchen/jar_1 on {A}/kitchen/counter",
    "{CAM} sees {A}/living/sofa >= 1%",
    "{ACT} can reach {A}/kitchen/jar_3 arm=0.8m",
    "{A}/bedroom/nightstand_l coaxial {A}/bedroom/lamp_l within 1mm",
    "{A}/bedroom/nightstand_l aligned {A}/bedroom/nightstand_r",
    "{A}/living/table height = 0.75m within 1mm",
    "{A}/living/sofa size <= (2.5,1.2,1.2)",
    "{A}/bedroom symmetric",
    "{A}/kitchen/jar_2 inside {A}/kitchen/counter",
    "{A}/*/door doorway clear",
    "{A}/living/book_* top <= 2.2m",
    "{A}/kitchen uniform material",
    "every {A}/* uniform material",
    // Selector subjects (no path scope: re-expanded only on structural changes).
    "things in {A}/kitchen where material=glass mass <= 0.5kg",
    "things in {A}/living where dynamic stable",
    "things in {A}/bedroom where mass > 20kg clear",
];

/// Claims whose truth depends on what was frozen when they were stated.
fn frozen(claim: &str) -> bool {
    claim.contains(" unchanged") || claim.contains(" symmetric")
}

pub struct Rig {
    pub s: ExpectSession,
    pub apts: Vec<String>,
    pub rules: forma_world::graph::derive::Rules,
    pub k_apts: usize,
}

/// A house of about `n` things, cameras and people in the first `k` apartments, and every
/// template stated for each of them.
pub fn rig(n: usize, seed: u64, k: usize, templates: &[&str]) -> Rig {
    let w = generate("apartments", n, seed, false).expect("theme");
    let mut g = w.graph;
    let apts: Vec<String> = g
        .glob("building_*/floor_*/apt_*")
        .into_iter()
        .map(|i| g.path(i))
        .collect();
    let k = k.min(apts.len());
    add_cams(&mut g, &apts, k);
    let base = g.clone();
    let rules = w.rules.clone();
    let gs = GraphSession::new(g, w.rules);
    let mut s = ExpectSession::new(gs, Some(base));
    for (ai, a) in apts.iter().enumerate().take(k) {
        for t in templates {
            let c = fill(t, a, ai);
            let r = s.call("world", &format!("expect {c}"));
            assert!(!r.text.contains("ERR"), "{c}: {}", r.text);
        }
    }
    Rig {
        s,
        apts,
        rules,
        k_apts: k,
    }
}

fn fill(t: &str, a: &str, ai: usize) -> String {
    t.replace("{A}", a)
        .replace("{CAM}", &format!("cam_{}", ai + 1))
        .replace("{ACT}", &format!("person_{}", ai + 1))
}

fn add_cams(g: &mut Graph, apts: &[String], k: usize) {
    let root = g.root;
    for (i, a) in apts.iter().take(k).enumerate() {
        let sofa = g.resolve(&format!("{a}/living/sofa")).expect("sofa");
        let t = g.node(sofa).params.pose.translation;
        let eye = t + V3::new(0.0, -4.2, 1.6);
        let cam =
            forma_world::film::FilmCamera::look_at(eye, t + V3::new(0.0, 0.0, 0.4), [160, 90]);
        let mut p = Params {
            pose: cam.world_from_camera,
            ..Default::default()
        };
        p.text.insert("lens_mm".into(), "35".into());
        g.add(root, &format!("cam_{}", i + 1), Kind::Camera, p)
            .expect("camera");
        let jar = g.resolve(&format!("{a}/kitchen/jar_3")).expect("jar");
        let jt = g.node(jar).params.pose.translation;
        g.add(
            root,
            &format!("person_{}", i + 1),
            Kind::Actor,
            Params {
                pose: Pose::from_parts(V3::new(jt.x, jt.y - 1.0, jt.z - 0.9), Quat::IDENTITY),
                ..Default::default()
            },
        )
        .expect("actor");
    }
}

fn things_under(g: &Graph, p: &str) -> Vec<NodeId> {
    let Ok(id) = g.resolve(p) else {
        return Vec::new();
    };
    g.descendants(id)
        .into_iter()
        .filter(|&x| forma_world::graph::derive::is_thing(g, x))
        .collect()
}

fn pick<T: Copy>(r: &mut Rng, v: &[T]) -> Option<T> {
    (!v.is_empty()).then(|| v[(r.next_u64() % v.len() as u64) as usize])
}

/// One random edit: (kind, statement text). Statements may be several, separated by `;`.
pub fn edit(rig: &Rig, r: &mut Rng, k: usize) -> (&'static str, String) {
    let g = &rig.s.gs.g;
    let live: Vec<&String> = rig
        .apts
        .iter()
        .take(rig.k_apts)
        .filter(|a| g.resolve(a).is_ok())
        .collect();
    let Some(a) = pick(r, &live) else {
        return ("none", String::new());
    };
    let ts = things_under(g, a);
    let dynamic: Vec<NodeId> = ts
        .iter()
        .copied()
        .filter(|&t| g.node(t).params.role == Some(BodyKind::Dynamic))
        .collect();
    let stat: Vec<NodeId> = ts
        .iter()
        .copied()
        .filter(|&t| g.node(t).params.role == Some(BodyKind::Static))
        .collect();
    let Some(x) = pick(r, &dynamic).or_else(|| pick(r, &ts)) else {
        return ("none", String::new());
    };
    let p = g.path(x);
    let rooms: Vec<NodeId> = g
        .resolve(a)
        .map(|id| g.node(id).children.clone())
        .unwrap_or_default();
    let u = r.uniform();
    let mats = ["wood", "steel", "glass", "oak", "fabric"];
    if u < 0.22 {
        let z = if r.uniform() < 0.2 { 0.25 } else { 0.0 };
        (
            "move",
            format!(
                "move {p} by ({:.3},{:.3},{z})",
                r.range(-0.3, 0.3),
                r.range(-0.3, 0.3)
            ),
        )
    } else if u < 0.30 {
        let m = mats[(r.next_u64() % 5) as usize];
        ("material", format!("set {p} material={m}"))
    } else if u < 0.34 {
        ("scale", format!("set {p} scale={:.3}", r.range(0.9, 1.1)))
    } else if u < 0.38 {
        ("mass", format!("set {p} mass={:.2}kg", r.range(0.2, 40.0)))
    } else if u < 0.42 {
        ("drop", format!("drop {p}"))
    } else if u < 0.47 {
        let at = g.node(x).params.pose.translation
            + V3::new(r.range(-0.5, 0.5), r.range(-0.5, 0.5), 0.0);
        let parent = g.path(g.node(x).parent.expect("parent"));
        let name = format!("{}_c{k}", forma_world::graph::store::stem(&g.node(x).name));
        (
            "copy",
            format!(
                "make {parent}/{name} like {p} at ({:.3},{:.3},{:.3})",
                at.x, at.y, at.z
            ),
        )
    } else if u < 0.51 {
        let name = g.node(x).name.clone();
        ("rename_thing", format!("rename {p} {name}x"))
    } else if u < 0.56 {
        // Rename a room (a container in the subject paths), and sometimes back.
        let Some(room) = pick(r, &rooms) else {
            return ("none", String::new());
        };
        let name = g.node(room).name.clone();
        let rp = g.path(room);
        let new = if let Some(b) = name.strip_suffix("_v") {
            b.to_string()
        } else {
            format!("{name}_v")
        };
        ("rename_room", format!("rename {rp} {new}"))
    } else if u < 0.59 {
        // Rename an apartment (an ancestor of every subject path of that apartment).
        let name = g.node(g.resolve(a).expect("apt")).name.clone();
        ("rename_apt", format!("rename {a} {name}v"))
    } else if u < 0.65 {
        // Re-parent: copy into another room of the same apartment at the same place, drop the
        // original, then give the copy the original's name.
        let Some(room) = pick(r, &rooms) else {
            return ("none", String::new());
        };
        let rp = g.path(room);
        let name = g.node(x).name.clone();
        if g.child(room, &name).is_some() {
            return ("none", String::new());
        }
        let at = g.node(x).params.pose.translation;
        (
            "reparent",
            format!(
                "make {rp}/{name} like {p} at ({:.4},{:.4},{:.4}); drop {p}",
                at.x, at.y, at.z
            ),
        )
    } else if u < 0.69 {
        let role = if g.node(x).params.role == Some(BodyKind::Dynamic) {
            "static"
        } else {
            "dynamic"
        };
        ("role", format!("set {p} role={role}"))
    } else if u < 0.73 {
        let ai = rig.apts.iter().position(|q| q == a).unwrap_or(0);
        let lens = [18, 24, 35, 50, 85][(r.next_u64() % 5) as usize];
        ("camera_lens", format!("set cam_{} lens_mm={lens}", ai + 1))
    } else if u < 0.76 {
        let ai = rig.apts.iter().position(|q| q == a).unwrap_or(0);
        (
            "camera_move",
            format!(
                "move cam_{} by ({:.2},{:.2},0)",
                ai + 1,
                r.range(-1.0, 1.0),
                r.range(-1.0, 1.0)
            ),
        )
    } else if u < 0.79 {
        let ai = rig.apts.iter().position(|q| q == a).unwrap_or(0);
        (
            "actor_move",
            format!(
                "move person_{} by ({:.2},{:.2},0)",
                ai + 1,
                r.range(-0.6, 0.6),
                r.range(-0.6, 0.6)
            ),
        )
    } else if u < 0.84 {
        let Some(w) = pick(r, &stat) else {
            return ("none", String::new());
        };
        (
            "move_static",
            format!(
                "move {} by ({:.3},{:.3},{:.3})",
                g.path(w),
                r.range(-0.2, 0.2),
                r.range(-0.2, 0.2),
                if r.uniform() < 0.3 { -0.05 } else { 0.0 }
            ),
        )
    } else if u < 0.88 {
        let lib = ["chair", "jar", "stool", "lamp", "book", "vase", "sofa"];
        let l = lib[(r.next_u64() % lib.len() as u64) as usize];
        if r.uniform() < 0.5 {
            (
                "library",
                format!("set lib/{l} scale={:.3}", r.range(0.9, 1.15)),
            )
        } else {
            let m = mats[(r.next_u64() % 5) as usize];
            ("library", format!("set lib/{l} material={m}"))
        }
    } else if u < 0.92 {
        let Some(room) = pick(r, &rooms) else {
            return ("none", String::new());
        };
        (
            "move_room",
            format!(
                "move {} by ({:.3},{:.3},0)",
                g.path(room),
                r.range(-0.2, 0.2),
                r.range(-0.2, 0.2)
            ),
        )
    } else if u < 0.95 {
        let Some(room) = pick(r, &rooms) else {
            return ("none", String::new());
        };
        let m = mats[(r.next_u64() % 5) as usize];
        (
            "room_material",
            format!("set {} material={m}", g.path(room)),
        )
    } else if u < 0.97 {
        let Some(room) = pick(r, &rooms) else {
            return ("none", String::new());
        };
        ("drop_room", format!("drop {}", g.path(room)))
    } else {
        ("text", format!("set {p} note=checked"))
    }
}

fn same(a: f64, b: f64) -> bool {
    (a.is_nan() && b.is_nan()) || a == b || (a - b).abs() <= 1e-9 * (1.0 + a.abs().max(b.abs()))
}

#[derive(Default, Debug)]
pub struct Tally {
    pub applied: usize,
    pub units: u64,
    pub max_units: u64,
    pub vs_full: Vec<String>,
    pub vs_fresh: Vec<String>,
    pub unreported: Vec<String>,
    pub over_budget: Vec<String>,
    pub by_kind: std::collections::BTreeMap<&'static str, (usize, usize, usize)>,
}

/// Runs `n` random edits and compares after each.
pub fn run(rig: &mut Rig, seed: u64, n: usize, fresh_every: usize) -> Tally {
    let mut r = Rng::new(seed);
    let mut t = Tally::default();
    let mut prev: Vec<Option<bool>> = rig.s.ex.list.iter().map(|e| e.outcome.holds).collect();
    // Expectations currently stale (vs full / vs fresh): only onsets are counted.
    let mut stale_full: std::collections::HashSet<usize> = Default::default();
    let mut stale_fresh: std::collections::HashSet<usize> = Default::default();
    for k in 0..n {
        let (kind, st) = edit(rig, &mut r, k);
        if st.is_empty() {
            continue;
        }
        let rev0 = rig.s.gs.rev();
        let units0 = rig.s.ex.counters.units;
        let rep = rig.s.call("world", &st);
        if rig.s.gs.rev() == rev0 {
            continue;
        }
        t.applied += 1;
        let du = rig.s.ex.counters.units - units0;
        t.units += du;
        t.max_units = t.max_units.max(du);
        let e = t.by_kind.entry(kind).or_default();
        e.0 += 1;
        let est = forma_world::graph::tokens::estimate(&rep.text);
        if est > 300 {
            t.over_budget.push(format!(
                "edit {k} `{st}`: {est} tokens > 300:\n{}",
                rep.text
            ));
        }
        let full = rig.s.with(|cx, ex, _| ex.full(cx));
        let mut bad = 0;
        for (i, f) in full.iter().enumerate() {
            let inc = &rig.s.ex.list[i].outcome;
            if !rig.s.ex.list[i].alive {
                continue;
            }
            let differ = inc.holds != f.holds
                || (f.holds.is_some() && !(same(inc.value, f.value) && same(inc.margin, f.margin)));
            if !differ {
                stale_full.remove(&i);
            }
            if differ && stale_full.insert(i) {
                bad += 1;
                if t.vs_full.len() < 40 {
                    t.vs_full.push(format!(
                        "edit {k} [{kind}] `{st}`: e{} `{}` incremental {:?} {} vs full {:?} {}",
                        i + 1,
                        rig.s.ex.list[i].text,
                        inc.holds,
                        inc.value,
                        f.holds,
                        f.value
                    ));
                }
            }
            if prev[i] != inc.holds {
                let id = format!("e{}", i + 1);
                let found = rep.text.match_indices(&id).any(|(j, _)| {
                    !rep.text[j + id.len()..].starts_with(|c: char| c.is_ascii_digit())
                });
                if !found {
                    t.unreported.push(format!(
                        "edit {k} `{st}`: {id} {:?} -> {:?} not in reply:\n{}",
                        prev[i], inc.holds, rep.text
                    ));
                }
            }
            prev[i] = inc.holds;
        }
        e.1 += bad;
        // Fresh session on a clone of the current graph, non-frozen claims re-stated.
        if fresh_every > 0 && k % fresh_every == 0 {
            let gs = GraphSession::new(rig.s.gs.g.clone(), rig.rules.clone());
            let mut fs = ExpectSession::new(gs, None);
            let mut badf = 0;
            for i in 0..rig.s.ex.list.len() {
                let ex = &rig.s.ex.list[i];
                if !ex.alive || frozen(&ex.text) {
                    continue;
                }
                let n0 = fs.ex.list.len();
                let rep = fs.call("world", &format!("expect {}", ex.text));
                let (fh, fv) = if fs.ex.list.len() > n0 {
                    let o = &fs.ex.list[n0].outcome;
                    (o.holds, o.value)
                } else {
                    (None, f64::NAN)
                };
                let inc = &ex.outcome;
                let differ = inc.holds != fh || (fh.is_some() && !same(inc.value, fv));
                if !differ {
                    stale_fresh.remove(&i);
                }
                if differ && stale_fresh.insert(i) {
                    badf += 1;
                    if t.vs_fresh.len() < 40 {
                        t.vs_fresh.push(format!(
                            "edit {k} [{kind}] `{st}`: e{} `{}` incremental {:?} {} vs fresh {:?} {} ({})",
                            i + 1,
                            ex.text,
                            inc.holds,
                            inc.value,
                            fh,
                            fv,
                            rep.text.lines().nth(1).unwrap_or("").trim()
                        ));
                    }
                }
            }
            t.by_kind.entry(kind).or_default().2 += badf;
        }
    }
    t
}

fn n_edits() -> usize {
    std::env::var("VERIFY_EDITS")
        .ok()
        .and_then(|x| x.parse().ok())
        .unwrap_or(400)
}

/// The property test: incremental == full and == fresh re-statement after every random edit,
/// and every truth change is in the patch reply. Expected to FAIL on this revision (see
/// VERIFY.md); the failure message lists the stale results by edit kind.
#[test]
fn verify_incremental_random_edits_all_kinds() {
    let mut rig = rig(1000, 11, 8, &TEMPLATES);
    let total_units: usize = rig.s.ex.live().map(|e| e.units.len()).sum();
    let n_exp = rig.s.ex.len_live();
    let t = run(&mut rig, 2024, n_edits(), 1);
    let report = format!(
        "VERIFY incremental: {n_exp} expectations ({total_units} units), {} applied edits; units/edit mean {:.2} max {}; stale onsets vs full {}, vs fresh {}, unreported truth changes {}, replies over budget {}\nby edit kind (applied, stale onsets vs full, vs fresh): {:?}\nvs full:\n{}\nvs fresh:\n{}\nunreported:\n{}",
        t.applied,
        t.units as f64 / t.applied.max(1) as f64,
        t.max_units,
        t.by_kind.values().map(|x| x.1).sum::<usize>(),
        t.by_kind.values().map(|x| x.2).sum::<usize>(),
        t.unreported.len(),
        t.over_budget.len(),
        t.by_kind,
        t.vs_full.join("\n"),
        t.vs_fresh.join("\n"),
        t.unreported.iter().take(10).cloned().collect::<Vec<_>>().join("\n"),
    );
    println!("over budget:\n{}", t.over_budget.join("\n"));
    println!("{report}");
    assert!(
        t.vs_full.is_empty() && t.vs_fresh.is_empty() && t.unreported.is_empty(),
        "{report}"
    );
}

/// A small house and its first apartment's path.
fn small() -> (ExpectSession, String) {
    let w = generate("apartments", 150, 7, false).expect("theme");
    let g = w.graph;
    let a = g
        .glob("building_*/floor_*/apt_*")
        .into_iter()
        .map(|i| g.path(i))
        .next()
        .expect("apartment");
    let base = g.clone();
    (
        ExpectSession::new(GraphSession::new(g, w.rules), Some(base)),
        a,
    )
}

fn state(s: &mut ExpectSession, e: usize) -> (Option<bool>, Option<bool>) {
    let full = s.with(|cx, ex, _| ex.full(cx));
    (s.ex.list[e].outcome.holds, full[e].holds)
}

/// A selector subject (`things in K where material=glass`) is re-expanded only on structural
/// changes; a material change that adds a member leaves the expectation `unknown` while a
/// from-scratch check says FAIL, and the patch reply says nothing.
#[test]
fn verify_stale_selector_after_material_change() {
    let (mut s, a) = small();
    let r = s.call(
        "world",
        &format!("expect things in {a}/kitchen where material=glass mass <= 0.5kg"),
    );
    println!("{}", r.text);
    let rep = s.call("world", &format!("set {a}/kitchen/jar_2 material=glass"));
    println!("{}", rep.text);
    let (inc, full) = state(&mut s, 0);
    let failing = s.call("ask", "expects failing");
    println!("{}", failing.text);
    assert_eq!(
        inc, full,
        "incremental {inc:?} vs from-scratch {full:?}; patch reply:\n{}",
        rep.text
    );
}

/// The same for a role change (`where dynamic`): a thing made static stays a member.
#[test]
fn verify_stale_selector_after_role_change() {
    let (mut s, a) = small();
    s.call(
        "world",
        &format!("expect things in {a}/kitchen where dynamic mass <= 100kg"),
    );
    let v0 = s.ex.list[0].outcome.value;
    let rep = s.call("world", &format!("set {a}/kitchen/fridge role=static"));
    let inc = s.ex.list[0].outcome.clone();
    let full = s.with(|cx, ex, _| ex.full(cx))[0].clone();
    println!(
        "before {v0}; incremental {:?} {}; full {:?} {}\n{}",
        inc.holds, inc.value, full.holds, full.value, rep.text
    );
    assert!(
        inc.holds == full.holds && same(inc.value, full.value),
        "incremental {:?} {} vs from-scratch {:?} {}",
        inc.holds,
        inc.value,
        full.holds,
        full.value
    );
}

/// Renaming the room in a glob subject's path: the expectation keeps reporting on the old
/// members (from-scratch: nothing matches); renaming it back leaves it `unknown` while the
/// from-scratch check gives a truth value.
#[test]
fn verify_stale_glob_after_room_rename_and_back() {
    let (mut s, a) = small();
    s.call("world", &format!("expect {a}/living/chair_* clear"));
    let mut log = Vec::new();
    for st in [
        format!("rename {a}/living living_v"),
        format!("rename {a}/living_v living"),
    ] {
        let rep = s.call("world", &st);
        let (inc, full) = state(&mut s, 0);
        log.push(format!(
            "`{st}`: incremental {inc:?} vs full {full:?}\n{}",
            rep.text
        ));
    }
    println!("{}", log.join("\n"));
    assert!(
        log.iter().all(|l| {
            let x = l.lines().next().unwrap_or("");
            let (i, f) = x.split_once(" vs full ").unwrap_or(("", ""));
            i.ends_with(f)
        }),
        "{}",
        log.join("\n")
    );
}

/// Renaming an apartment (an ancestor of every subject path in it).
#[test]
fn verify_stale_after_ancestor_rename() {
    let (mut s, a) = small();
    s.call("world", &format!("expect {a}/kitchen/stool_* mass <= 30kg"));
    let rep = s.call("world", &format!("rename {a} flat_9"));
    let (inc, full) = state(&mut s, 0);
    assert_eq!(inc, full, "after renaming {a}:\n{}", rep.text);
}

/// Two patches in one call: the second statement's truth change is cut by the reply budget
/// behind `ask changed`, which does not list expectations.
#[test]
fn verify_truth_change_hidden_in_multi_statement_reply() {
    let (mut s, a) = small();
    s.call("world", &format!("expect {a}/living/chair_1 clear"));
    // First statement: many findings (a copy of the living room's books into the kitchen
    // wall); second: chair_1 into the table.
    let mut st: Vec<String> = (1..=5)
        .map(|k| format!("move {a}/living/book_{k} by (0,0,-0.6)"))
        .collect();
    st.push(format!("move {a}/living/chair_1 to (0,0,0)"));
    let t = st.join("; ");
    let before = s.ex.list[0].outcome.holds;
    let rep = s.call("world", &t);
    let after = s.ex.list[0].outcome.holds;
    println!("{before:?} -> {after:?}\n{}", rep.text);
    // The cut line's handle: does it lead to the hidden truth change?
    let more = s.call("ask", "changed budget=1000");
    println!("ask changed budget=1000:\n{}", more.text);
    if before != after {
        let has = |t: &str| t.contains("e1 ") || t.contains("e1,") || t.contains("e1\n");
        assert!(
            has(&rep.text) || has(&more.text),
            "truth change of e1 ({before:?} -> {after:?}) neither in the reply nor behind its handle:\n{}\n--- ask changed budget=1000:\n{}",
            rep.text,
            more.text
        );
    }
}

/// Re-check cost against world size for one fixed expectation set (the 30 templates over 8
/// apartments plus one world-wide selector), by edit class. Sizes from `VERIFY_SIZES`
/// (default 100,1000). Prints `SCALE` lines; asserts nothing about time.
#[test]
fn verify_recheck_cost_vs_size() {
    let sizes: Vec<usize> = std::env::var("VERIFY_SIZES")
        .unwrap_or_else(|_| "100,1000".into())
        .split(',')
        .filter_map(|x| x.trim().parse().ok())
        .collect();
    for n in sizes {
        let t0 = std::time::Instant::now();
        let mut rig = rig(n, 7, 8, &TEMPLATES);
        rig.s
            .call("world", "expect things where stem=vase mass <= 50kg");
        let build_s = t0.elapsed().as_secs_f64();
        let things = rig.s.things().len();
        let units_total: usize = rig.s.ex.live().map(|e| e.units.len()).sum();
        let a0 = rig.apts[0].clone();
        let far = rig.apts.last().expect("apt").clone();
        let classes: Vec<(&str, Vec<String>)> = vec![
            (
                "local move",
                vec![
                    format!("move {a0}/living/chair_2 by (0.01,0,0)"),
                    format!("move {a0}/living/chair_2 by (-0.01,0,0)"),
                ],
            ),
            (
                "far move",
                vec![
                    format!("move {far}/living/chair_2 by (0.01,0,0)"),
                    format!("move {far}/living/chair_2 by (-0.01,0,0)"),
                ],
            ),
            (
                "far copy+drop",
                vec![
                    format!("make {far}/kitchen/jar_x like {far}/kitchen/jar_1 at (0,0,-50)"),
                    format!("drop {far}/kitchen/jar_x"),
                ],
            ),
            (
                "library part",
                vec![
                    "set lib/chair scale=1.01".to_string(),
                    "set lib/chair scale=1".to_string(),
                ],
            ),
            (
                "floor slab",
                vec![
                    "move building_1/floor_1/slab by (0,0,0.001)".to_string(),
                    "move building_1/floor_1/slab by (0,0,-0.001)".to_string(),
                ],
            ),
            (
                "rename top",
                vec![
                    "rename building_1 block_1".to_string(),
                    "rename block_1 building_1".to_string(),
                ],
            ),
        ];
        for (name, sts) in classes {
            let (mut units, mut ms, mut wall, mut k, mut tok) = (0u64, 0.0, 0.0, 0, 0usize);
            for _ in 0..5 {
                for st in &sts {
                    let u0 = rig.s.ex.counters.units;
                    let t = std::time::Instant::now();
                    let rep = rig.s.call("world", st);
                    wall += t.elapsed().as_secs_f64() * 1000.0;
                    assert!(rep.ok, "{st}: {}", rep.text);
                    units += rig.s.ex.counters.units - u0;
                    ms += rig.s.last_ms;
                    tok += forma_world::graph::tokens::estimate(&rep.text);
                    k += 1;
                }
            }
            println!(
                "SCALE n={n} things={things} units_total={units_total} build_s={build_s:.2} | {name}: units/edit {:.1} recheck_ms {:.3} call_ms {:.3} reply_tok {:.0}",
                units as f64 / k as f64,
                ms / k as f64,
                wall / k as f64,
                tok as f64 / k as f64
            );
        }
    }
}
