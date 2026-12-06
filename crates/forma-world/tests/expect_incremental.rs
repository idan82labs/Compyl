//! The incremental-checking gate: 500 expectations of 15 kinds over a generated house, 1,000
//! seeded edits. After every edit the incrementally maintained outcome of every expectation
//! must equal a from-scratch evaluation (truth, value and margin), and the number of units
//! re-evaluated per edit is reported against the number whose value actually changed.
//! Run with `--nocapture` for the `GATE` line.

use forma_world::expect::session::ExpectSession;
use forma_world::graph::gen::generate;
use forma_world::graph::session::GraphSession;
use forma_world::graph::store::{Kind, NodeId, Params};
use forma_world::math::{Pose, Quat, V3};
use forma_world::rng::Rng;

const TEMPLATES: [&str; 15] = [
    "{A}/kitchen has 3 stools",
    "{A}/living/book_* on {A}/living/wall_shelf",
    "{A}/living/chair_* clear",
    "gap {A}/living/chair_1 to {A}/living/table >= 0.1m",
    "{A}/living/vase stable under 1kg",
    "{A}/bedroom/lamp_l same as {A}/bedroom/lamp_r",
    "{A}/living/sofa fits through {A}/living/door",
    "{A}/kitchen/fridge mass <= 8000kg",
    "{A}/living unchanged",
    "{A}/kitchen/jar_* spaced 0.4m",
    "{A}/kitchen/jar_1 on {A}/kitchen/counter",
    "{CAM} sees {A}/living/sofa >= 1%",
    "{ACT} can reach {A}/kitchen/jar_3 arm=0.8m",
    "{A}/bedroom/nightstand_l coaxial {A}/bedroom/lamp_l within 1mm",
    "{A}/living/table height = 0.75m within 1mm",
];

pub struct Rig {
    pub s: ExpectSession,
    pub apts: Vec<String>,
}

/// A house of about `n` things with a camera and a person in each of the first apartments.
pub fn rig(n: usize, seed: u64, n_exp: usize) -> Rig {
    let w = generate("apartments", n, seed, false).expect("theme");
    let mut g = w.graph;
    let apts: Vec<String> = g
        .glob("building_*/floor_*/apt_*")
        .into_iter()
        .map(|i| g.path(i))
        .collect();
    // Cameras and people (the generator has none): one per apartment of the first 40.
    let root = g.root;
    for (k, a) in apts.iter().take(40).enumerate() {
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
        g.add(root, &format!("cam_{}", k + 1), Kind::Camera, p)
            .expect("camera");
        let jar = g.resolve(&format!("{a}/kitchen/jar_3")).expect("jar");
        let jt = g.node(jar).params.pose.translation;
        g.add(
            root,
            &format!("person_{}", k + 1),
            Kind::Actor,
            Params {
                pose: Pose::from_parts(V3::new(jt.x, jt.y - 1.0, jt.z - 0.9), Quat::IDENTITY),
                ..Default::default()
            },
        )
        .expect("actor");
    }
    let base = g.clone();
    let gs = GraphSession::new(g, w.rules);
    let mut s = ExpectSession::new(gs, Some(base));
    let mut k = 0;
    'outer: for (ai, a) in apts.iter().enumerate().take(40) {
        for t in TEMPLATES {
            if k >= n_exp {
                break 'outer;
            }
            let c = t
                .replace("{A}", a)
                .replace("{CAM}", &format!("cam_{}", ai + 1))
                .replace("{ACT}", &format!("person_{}", ai + 1));
            let r = s.call("world", &format!("expect {c}"));
            assert!(!r.text.contains("ERR"), "{c}: {}", r.text);
            k += 1;
        }
    }
    Rig { s, apts }
}

fn things_in(s: &ExpectSession, a: &str) -> Vec<NodeId> {
    let id = s.gs.g.resolve(a).expect("apt");
    s.gs.g
        .descendants(id)
        .into_iter()
        .filter(|&x| forma_world::graph::derive::is_thing(&s.gs.g, x))
        .collect()
}

/// A random edit statement near the expectations (and sometimes elsewhere).
pub fn edit(s: &ExpectSession, apts: &[String], r: &mut Rng, k: usize) -> String {
    let a = if r.uniform() < 0.7 {
        &apts[(r.next_u64() % 40.min(apts.len()) as u64) as usize]
    } else {
        &apts[(r.next_u64() % apts.len() as u64) as usize]
    };
    let ts = things_in(s, a);
    let dynamic: Vec<NodeId> = ts
        .iter()
        .copied()
        .filter(|&t| s.gs.g.node(t).params.role == Some(forma_world::types::BodyKind::Dynamic))
        .collect();
    let pick = |r: &mut Rng, v: &[NodeId]| v[(r.next_u64() % v.len() as u64) as usize];
    let x = pick(r, &dynamic);
    let p = s.gs.g.path(x);
    let u = r.uniform();
    if u < 0.45 {
        let z = if r.uniform() < 0.2 { 0.25 } else { 0.0 };
        format!(
            "move {p} by ({:.3},{:.3},{z})",
            r.range(-0.3, 0.3),
            r.range(-0.3, 0.3)
        )
    } else if u < 0.6 {
        let m = ["wood", "steel", "glass", "oak", "fabric"][(r.next_u64() % 5) as usize];
        format!("set {p} material={m}")
    } else if u < 0.7 {
        format!("set {p} scale={:.3}", r.range(0.9, 1.1))
    } else if u < 0.78 {
        format!("drop {p}")
    } else if u < 0.88 {
        let at = s.gs.g.node(x).params.pose.translation
            + V3::new(r.range(-0.5, 0.5), r.range(-0.5, 0.5), 0.0);
        let parent = s.gs.g.path(s.gs.g.node(x).parent.expect("parent"));
        let name = format!(
            "{}_c{k}",
            forma_world::graph::store::stem(&s.gs.g.node(x).name)
        );
        format!(
            "make {parent}/{name} like {p} at ({:.3},{:.3},{:.3})",
            at.x, at.y, at.z
        )
    } else if u < 0.93 {
        let name = s.gs.g.node(x).name.clone();
        format!("rename {p} {name}x")
    } else {
        format!("set {p} mass={:.2}kg", r.range(0.5, 30.0))
    }
}

fn same(a: f64, b: f64) -> bool {
    (a.is_nan() && b.is_nan()) || a == b || (a - b).abs() <= 1e-9 * (1.0 + a.abs().max(b.abs()))
}

#[test]
fn incremental_equals_full_over_1000_edits() {
    let mut rig = rig(3000, 7, 500);
    let s = &mut rig.s;
    assert_eq!(s.ex.len_live(), 500);
    let total_units: usize = s.ex.live().map(|e| e.units.len()).sum();
    let mut r = Rng::new(99);
    let (mut evals, mut maxe, mut zero, mut changed_vals, mut truth_changes, mut applied) =
        (0u64, 0u64, 0usize, 0usize, 0usize, 0usize);
    let mut prev: Vec<(Option<bool>, f64)> =
        s.ex.list
            .iter()
            .map(|e| (e.outcome.holds, e.outcome.value))
            .collect();
    for k in 0..1000 {
        let st = edit(s, &rig.apts, &mut r, k);
        let rev0 = s.gs.rev();
        let rep = s.call("world", &st);
        if s.gs.rev() == rev0 {
            // Refused (e.g. a name clash): nothing changed, nothing re-checked.
            continue;
        }
        applied += 1;
        let c = s.last;
        evals += c.units;
        maxe = maxe.max(c.units);
        if c.units == 0 {
            zero += 1;
        }
        let full = s.with(|cx, ex, _| ex.full(cx));
        for (e, f) in full.iter().enumerate() {
            let inc = &s.ex.list[e].outcome;
            assert_eq!(
                inc.holds,
                f.holds,
                "edit {k} `{st}`: e{} truth {:?} vs full {:?}\n{}",
                e + 1,
                inc.holds,
                f.holds,
                rep.text
            );
            assert!(
                same(inc.value, f.value) && same(inc.margin, f.margin),
                "edit {k} `{st}`: e{} value {} vs full {}",
                e + 1,
                inc.value,
                f.value
            );
            if !same(prev[e].1, f.value) {
                changed_vals += 1;
            }
            if prev[e].0 != f.holds {
                truth_changes += 1;
                let id = format!("e{}", e + 1);
                let found = rep.text.match_indices(&id).any(|(i, _)| {
                    !rep.text[i + id.len()..].starts_with(|c: char| c.is_ascii_digit())
                });
                assert!(
                    found,
                    "edit {k}: truth change of {id} not reported:\n{}",
                    rep.text
                );
            }
            prev[e] = (f.holds, f.value);
        }
    }
    println!(
        "GATE incremental: 500 expectations ({total_units} units) over ~3,000 things, {applied} applied edits: incremental == full after every edit; units re-evaluated per edit mean {:.2} max {maxe} ({zero} edits re-checked nothing); expectation values that changed {changed_vals}, truth changes {truth_changes} (all reported)",
        evals as f64 / applied as f64
    );
}
