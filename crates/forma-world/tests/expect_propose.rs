//! Precision and recall of `propose` against planted design intent. The generator here is
//! written independently of the proposer: it builds rooms with intended symmetric sets,
//! patterned rows, coaxial assemblies and supports, and plants decoys that look similar but
//! are coincidences or near-misses (a mirror partner 2–6 cm off, one gap of a row 3–8 % off,
//! a row of mixed sizes, a wheel 1–3 mm off its axle, a cup hovering 1 cm above a table).
//! Run with `--nocapture` for the `PR` lines.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use forma_world::expect::session::ExpectSession;
use forma_world::graph::derive::Rules;
use forma_world::graph::session::GraphSession;
use forma_world::graph::store::{Geom, Graph, Kind, NodeId, Params};
use forma_world::math::{Pose, Quat, V3};
use forma_world::rng::Rng;
use forma_world::types::BodyKind;

type Truth = BTreeSet<(String, BTreeSet<String>)>;

struct Gen {
    g: Graph,
    parts: BTreeMap<String, NodeId>,
    intent: Truth,
    decoys: Truth,
}

impl Gen {
    fn new() -> Self {
        let mut g = Graph::new("planted");
        let root = g.root;
        let lib = g
            .add(root, "lib", Kind::Group, Params::default())
            .expect("lib");
        g.nodes[lib.ix()].library = true;
        let mut s = Self {
            g,
            parts: BTreeMap::new(),
            intent: Truth::new(),
            decoys: Truth::new(),
        };
        s.lib_part("floor", [12.0, 12.0, 0.2]);
        s
    }
    fn lib_part(&mut self, name: &str, d: [f64; 3]) -> NodeId {
        if let Some(&p) = self.parts.get(name) {
            return p;
        }
        let lib = self.g.resolve("lib").expect("lib");
        let ge = Geom::boxed(
            V3::new(-d[0] / 2.0, -d[1] / 2.0, -d[2] / 2.0),
            V3::new(d[0] / 2.0, d[1] / 2.0, d[2] / 2.0),
        );
        let id = self
            .g
            .add(
                lib,
                name,
                Kind::Part,
                Params {
                    geom: Some(Arc::new(ge)),
                    material: Some("wood".into()),
                    ..Default::default()
                },
            )
            .expect("part");
        self.g.nodes[id.ix()].library = true;
        self.parts.insert(name.to_string(), id);
        id
    }
    fn group(&mut self, parent: NodeId, name: &str) -> NodeId {
        self.g
            .add(parent, name, Kind::Group, Params::default())
            .expect("group")
    }
    /// A use of a box part `d` centred at `c`.
    fn put(
        &mut self,
        parent: NodeId,
        name: &str,
        d: [f64; 3],
        c: V3,
        rot: Quat,
        dynamic: bool,
    ) -> String {
        let key = format!("b{:.4}x{:.4}x{:.4}", d[0], d[1], d[2]);
        let part = self.lib_part(&key, d);
        let id = self
            .g
            .add(
                parent,
                name,
                Kind::Use,
                Params {
                    pose: Pose::from_parts(c, rot),
                    part: Some(part),
                    material: Some("wood".into()),
                    role: Some(if dynamic {
                        BodyKind::Dynamic
                    } else {
                        BodyKind::Static
                    }),
                    ..Default::default()
                },
            )
            .expect("thing");
        self.g.path(id)
    }
}

fn set(v: &[&String]) -> BTreeSet<String> {
    v.iter().map(|s| (*s).clone()).collect()
}

/// One room at x offset `ox` with a seeded mix of intended structures and decoys.
fn room(gn: &mut Gen, k: usize, r: &mut Rng) {
    let root = gn.g.root;
    let ox = k as f64 * 14.0;
    let rm = gn.group(root, &format!("room_{}", k + 1));
    gn.put(
        rm,
        "floor",
        [12.0, 12.0, 0.2],
        V3::new(ox, 0.0, -0.1),
        Quat::IDENTITY,
        false,
    );
    // Bed set: bed at the centre, nightstands and lamps mirrored about x = ox.
    let bs = gn.group(rm, "bedset");
    let bed_w = r.range(1.4, 1.8);
    let bed = gn.put(
        bs,
        "bed",
        [bed_w, 2.0, 0.5],
        V3::new(ox, 3.0, 0.25),
        Quat::IDENTITY,
        false,
    );
    let _ = bed;
    let off = bed_w / 2.0 + 0.35;
    let decoy_sym = r.uniform() < 0.4;
    let shift = if decoy_sym { r.range(0.02, 0.06) } else { 0.0 };
    let nl = gn.put(
        bs,
        "nightstand_l",
        [0.45, 0.4, 0.55],
        V3::new(ox - off, 3.6, 0.275),
        Quat::IDENTITY,
        false,
    );
    let nr = gn.put(
        bs,
        "nightstand_r",
        [0.45, 0.4, 0.55],
        V3::new(ox + off + shift, 3.6, 0.275),
        Quat::IDENTITY,
        false,
    );
    let ll = gn.put(
        bs,
        "lamp_l",
        [0.15, 0.15, 0.4],
        V3::new(ox - off, 3.6, 0.75),
        Quat::IDENTITY,
        true,
    );
    let lr = gn.put(
        bs,
        "lamp_r",
        [0.15, 0.15, 0.4],
        V3::new(ox + off + shift, 3.6, 0.75),
        Quat::IDENTITY,
        true,
    );
    let bsp = gn.g.path(bs);
    if decoy_sym {
        gn.decoys.insert(("symmetry".into(), set(&[&bsp])));
    } else {
        gn.intent.insert(("symmetry".into(), set(&[&bsp])));
    }
    gn.intent.insert(("support".into(), set(&[&ll])));
    gn.intent.insert(("support".into(), set(&[&lr])));
    let _ = (nl, nr);
    // Shelf: two posts, a board, a row of books (pattern) — or a decoy row.
    let sh = gn.group(rm, "shelf");
    let bz = 1.2;
    gn.put(
        sh,
        "post_a",
        [0.05, 0.3, bz],
        V3::new(ox - 2.0, -3.0, bz / 2.0),
        Quat::IDENTITY,
        false,
    );
    gn.put(
        sh,
        "post_b",
        [0.05, 0.3, bz],
        V3::new(ox + 0.025, -3.0, bz / 2.0),
        Quat::IDENTITY,
        false,
    );
    let board = gn.put(
        sh,
        "board",
        [2.1, 0.3, 0.03],
        V3::new(ox - 0.99, -3.0, bz + 0.015),
        Quat::IDENTITY,
        false,
    );
    let _ = board;
    let n = 4 + (r.next_u64() % 6) as usize;
    let pitch = r.range(0.06, 0.2);
    let kind = r.next_u64() % 3; // 0 intended, 1 irregular decoy, 2 mixed-size decoy
    let bad = 1 + (r.next_u64() % (n as u64 - 2)) as usize;
    let mut books = Vec::new();
    let mut x = ox - 1.9;
    for b in 0..n {
        let (w, h) = if kind == 2 && b % 2 == 1 {
            (0.045, 0.27)
        } else {
            (0.04, 0.25)
        };
        let p = gn.put(
            sh,
            &format!("book_{}", b + 1),
            [w, 0.2, h],
            V3::new(x, -3.0, bz + 0.03 + h / 2.0),
            Quat::IDENTITY,
            true,
        );
        books.push(p);
        x += if kind == 1 && b == bad {
            pitch * r.range(1.03, 1.08)
        } else {
            pitch
        };
    }
    let glob = format!("{}/book_*", gn.g.path(sh));
    if kind == 0 {
        gn.intent.insert(("pattern".into(), set(&[&glob])));
        gn.intent.insert(("support".into(), set(&[&glob])));
    } else {
        gn.decoys.insert(("pattern".into(), set(&[&glob])));
        // Each book still rests on the board on purpose.
        for b in &books {
            gn.intent.insert(("support".into(), set(&[b])));
        }
    }
    // Axle and wheel: coaxial on purpose, or 1–3 mm off.
    let mc = gn.group(rm, "cart");
    let q = Quat::from_rotation_x(std::f64::consts::FRAC_PI_2)
        * Quat::from_rotation_z(r.range(0.0, 1.0));
    let ac = V3::new(ox + 3.0, -3.0, 0.4);
    let axle = gn.put(mc, "axle", [0.04, 0.04, 0.8], ac, q, false);
    let off_ax = if r.uniform() < 0.4 {
        r.range(0.001, 0.003)
    } else {
        0.0
    };
    let wheel = gn.put(
        mc,
        "wheel",
        [0.3, 0.3, 0.05],
        ac + V3::new(off_ax, 0.0, 0.0) + q * V3::new(0.0, 0.0, 0.3),
        q,
        false,
    );
    if off_ax > 0.0 {
        gn.decoys.insert(("coaxial".into(), set(&[&axle, &wheel])));
    } else {
        gn.intent.insert(("coaxial".into(), set(&[&axle, &wheel])));
    }
    // Table with a vase (intended support) and a hovering cup (decoy).
    let tb = gn.group(rm, "dining");
    gn.put(
        tb,
        "table",
        [1.4, 0.8, 0.75],
        V3::new(ox - 3.0, 2.0, 0.375),
        Quat::IDENTITY,
        false,
    );
    let vase = gn.put(
        tb,
        "vase",
        [0.15, 0.15, 0.3],
        V3::new(ox - 3.2, 2.0, 0.9),
        Quat::IDENTITY,
        true,
    );
    gn.intent.insert(("support".into(), set(&[&vase])));
    let cup = gn.put(
        tb,
        "cup",
        [0.08, 0.08, 0.1],
        V3::new(ox - 2.7, 2.0, 0.76 + 0.01 + 0.05),
        Quat::IDENTITY,
        true,
    );
    gn.decoys.insert(("support".into(), set(&[&cup])));
    // Coincidences (exact, not intended): a pendant lamp that happens to hang on the vase's
    // axis, and crates dropped on a 1 m storage grid that sometimes land evenly spaced.
    if r.uniform() < 0.5 {
        let pend = gn.put(
            tb,
            "pendant",
            [0.1, 0.1, 0.3],
            V3::new(ox - 3.2, 2.0, 1.05 + 0.03 + 0.15),
            Quat::IDENTITY,
            false,
        );
        gn.decoys.insert(("coaxial".into(), set(&[&vase, &pend])));
    }
    let st = gn.group(rm, "store");
    let nc = 3 + (r.next_u64() % 3) as usize;
    let mut x = ox + 1.5;
    for c in 0..nc {
        gn.put(
            st,
            &format!("crate_{}", c + 1),
            [0.6, 0.6, 0.6],
            V3::new(x, 5.0, 0.3),
            Quat::IDENTITY,
            false,
        );
        x += if r.uniform() < 0.7 { 1.0 } else { 2.0 };
    }
    let cg = format!("{}/crate_*", gn.g.path(st));
    gn.decoys.insert(("pattern".into(), set(&[&cg])));
}

#[test]
fn proposals_precision_recall_against_planted_intent() {
    let mut r = Rng::new(41);
    let mut gn = Gen::new();
    for k in 0..30 {
        room(&mut gn, k, &mut r);
    }
    let rules = Rules::from_gravity(V3::new(0.0, 0.0, -forma_world::math::G_EARTH));
    let gs = GraphSession::new(gn.g, rules);
    let mut s = ExpectSession::new(gs, None);
    let cands = s.with(|cx, ex, _| forma_world::expect::propose::propose(cx, ex, 100_000));
    // Map each candidate to (family, members as written by the generator).
    let mut got: Truth = Truth::new();
    let mut by_kind: BTreeMap<String, usize> = BTreeMap::new();
    for c in &cands {
        *by_kind.entry(c.kind.clone()).or_insert(0) += 1;
        let claim = forma_world::expect::claim::parse(&c.claim).expect("candidate parses");
        let full = |s: &ExpectSession, t: &str| -> String {
            if t.contains('*') {
                t.to_string()
            } else {
                s.gs.g
                    .resolve(t)
                    .map(|i| s.gs.g.path(i))
                    .unwrap_or_else(|_| t.to_string())
            }
        };
        use forma_world::expect::claim::Claim;
        let key = match &claim {
            Claim::Symmetric { a, .. } => Some(("symmetry", vec![full(&s, a)])),
            Claim::Spaced { s: x, .. } => Some(("pattern", vec![full(&s, x)])),
            Claim::On { b, .. } => Some(("support", vec![full(&s, b)])),
            Claim::Coaxial { a, b, .. } => Some(("coaxial", vec![full(&s, a), full(&s, b)])),
            _ => None,
        };
        if let Some((k, v)) = key {
            got.insert((k.to_string(), v.into_iter().collect()));
        }
    }
    for fam in ["symmetry", "pattern", "coaxial", "support"] {
        let t: BTreeSet<_> = gn.intent.iter().filter(|x| x.0 == fam).collect();
        let p: BTreeSet<_> = got.iter().filter(|x| x.0 == fam).collect();
        let tp = p.iter().filter(|x| t.contains(*x)).count();
        let decoys_hit = p.iter().filter(|x| gn.decoys.contains(**x)).count();
        let n_decoys = gn.decoys.iter().filter(|x| x.0 == fam).count();
        let precision = tp as f64 / p.len().max(1) as f64;
        let recall = tp as f64 / t.len().max(1) as f64;
        println!(
            "PR {fam}: {} planted, {} decoys, {} proposed: precision {:.3}, recall {:.3}, decoys proposed {decoys_hit}",
            t.len(),
            n_decoys,
            p.len(),
            precision,
            recall
        );
        for x in p.iter().filter(|x| !t.contains(*x)).take(3) {
            println!("  false positive: {x:?}");
        }
        for x in t.iter().filter(|x| !p.contains(*x)).take(5) {
            println!("  missed: {x:?}");
        }
    }
    println!("PR other families proposed (not graded: counts, clearances, containment, framing are facts of the present, not intent): {by_kind:?}");
    // Accepting every proposal in one statement holds by construction.
    let r = s.call("ask", "propose n=12");
    println!("{}", r.text);
    let a = s.call("world", "expect accept all");
    assert!(a.ok, "{}", a.text);
    assert!(
        s.ex.live().all(|e| e.outcome.holds == Some(true)),
        "an accepted proposal fails now"
    );
}
