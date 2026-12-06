//! Seeded benchmark worlds (T28/T29) with planted defects and ground truth.
//!
//! Three themes, each built from repeated units until the world has at least the asked
//! number of things:
//!
//! | theme | unit (things) | container levels |
//! |---|---|---|
//! | `warehouse` | rack bay: 4 posts, 2 caps, 4 levels × (2 beams, deck, 6 boxes) = 42 | zone / rack / bay / level |
//! | `apartments` | flat: living, bedroom, kitchen rooms with walls, doors, furniture = 49 | building / floor / apt / room |
//! | `factory` | machine: base, housing, arms, guards, 10 bolts, fans, panel, bench, 4 workpieces = 26 | hall / line / machine |
//!
//! Twelve defects are planted (one of each kind, in distinct units chosen by the seed);
//! each produces exactly one finding of a known code on a known subject — the generator
//! test checks that a clean world has no finding and a planted world has exactly these.
//! Everything is a pure function of `(theme, n, seed)`; worlds are never stored.

use std::collections::{BTreeMap, HashMap};

use super::derive::Rules;
use super::store::{Geom, Graph, Kind, NodeId, Params};
use crate::math::{Pose, V3};
use crate::rng::Rng;
use crate::types::BodyKind;

/// One planted defect.
#[derive(Clone, Debug, PartialEq)]
pub struct Truth {
    /// Defect kind (`floating`, `interpenetration`, ...).
    pub defect: &'static str,
    /// Finding code that reports it.
    pub code: &'static str,
    /// Full path of the finding's subject.
    pub subject: String,
    /// The task as a plain-text brief for an agent (names no path).
    pub brief: String,
}

/// A generated world.
pub struct Generated {
    pub graph: Graph,
    pub rules: Rules,
    pub truth: Vec<Truth>,
    pub theme: &'static str,
    pub n: usize,
    pub seed: u64,
}

pub const THEMES: [&str; 3] = ["warehouse", "apartments", "factory"];

/// The twelve defect kinds, in task order.
pub const DEFECTS: [(&str, &str); 12] = [
    ("floating", "FLOATING"),
    ("interpenetration", "OVERLAP"),
    ("unsupported shelf", "UNSUPPORTED"),
    ("wrong scale", "SCALE"),
    ("duplicate at the same pose", "DUPLICATE"),
    ("missing member of a pattern", "PATTERN_GAP"),
    ("blocked doorway", "BLOCKED_DOOR"),
    ("mislabelled material", "MATERIAL"),
    ("object outside its room", "OUTSIDE"),
    ("unstable stack", "TOPPLE"),
    ("unreachable item", "UNREACHABLE"),
    ("broken symmetry", "ASYMMETRY"),
];

struct B {
    g: Graph,
    lib: NodeId,
    parts: HashMap<&'static str, NodeId>,
    mats: HashMap<&'static str, &'static str>,
}

impl B {
    fn new(title: &str, parts: &[(&'static str, [f64; 3], &'static str)]) -> Self {
        let mut g = Graph::new(title);
        let lib = g
            .add(g.root, "lib", Kind::Group, Params::default())
            .expect("fresh graph");
        g.nodes[lib.ix()].library = true;
        let mut b = Self {
            g,
            lib,
            parts: HashMap::new(),
            mats: HashMap::new(),
        };
        for &(k, d, m) in parts {
            let geom = Geom::boxed(
                V3::new(-d[0] / 2.0, -d[1] / 2.0, 0.0),
                V3::new(d[0] / 2.0, d[1] / 2.0, d[2]),
            );
            let id =
                b.g.add(
                    b.lib,
                    k,
                    Kind::Part,
                    Params {
                        geom: Some(std::sync::Arc::new(geom)),
                        material: Some(m.to_string()),
                        ..Default::default()
                    },
                )
                .expect("unique part names");
            b.g.nodes[id.ix()].library = true;
            b.parts.insert(k, id);
            b.mats.insert(k, m);
        }
        b
    }

    fn grp(&mut self, parent: NodeId, name: &str) -> NodeId {
        self.g
            .add(parent, name, Kind::Group, Params::default())
            .expect("unique group names")
    }

    /// A use of library part `key` with its base centre at `at`.
    fn put(
        &mut self,
        parent: NodeId,
        name: &str,
        key: &'static str,
        at: [f64; 3],
        dynamic: bool,
    ) -> NodeId {
        let part = self.parts[key];
        self.g
            .add(
                parent,
                name,
                Kind::Use,
                Params {
                    pose: Pose::from_translation(V3::new(at[0], at[1], at[2])),
                    part: Some(part),
                    material: Some(self.mats[key].to_string()),
                    role: Some(if dynamic {
                        BodyKind::Dynamic
                    } else {
                        BodyKind::Static
                    }),
                    ..Default::default()
                },
            )
            .expect("unique thing names")
    }

    fn things(&self) -> usize {
        self.g
            .nodes
            .iter()
            .filter(|n| n.alive && !n.library && n.kind.is_thing())
            .count()
    }

    fn mv(&mut self, id: NodeId, d: [f64; 3]) {
        self.g.params_mut(id).pose.translation += V3::new(d[0], d[1], d[2]);
        self.g.rehash(id);
    }

    fn at(&self, id: NodeId) -> V3 {
        self.g.node(id).params.pose.translation
    }

    fn set_at(&mut self, id: NodeId, p: V3) {
        self.g.params_mut(id).pose.translation = p;
        self.g.rehash(id);
    }

    fn copy(&mut self, src: NodeId, name: &str, at: V3) -> NodeId {
        let parent = self.g.node(src).parent.expect("not root");
        let mut p = self.g.node(src).params.clone();
        p.pose.translation = at;
        let k = self.g.node(src).kind;
        self.g.add(parent, name, k, p).expect("free name")
    }

    fn child(&self, parent: NodeId, name: &str) -> NodeId {
        self.g.child(parent, name).expect("layout child")
    }
}

/// Floor slab (optional), four walls and a door on the -y side. Returns (room, door).
#[expect(
    clippy::too_many_arguments,
    reason = "a room is described by its plain parameters"
)]
fn room(
    b: &mut B,
    parent: NodeId,
    name: &str,
    x0: f64,
    y0: f64,
    sx: f64,
    sy: f64,
    slab: Option<&'static str>,
    wall: (&'static str, &'static str, &'static str, f64),
    door: &'static str,
) -> (NodeId, NodeId) {
    let r = b.grp(parent, name);
    let (wx, wy, ws, t) = wall; // wall parts along x, along y, door-side halves; thickness
    let (x1, y1) = (x0 + sx, y0 + sy);
    let cx = x0 + sx / 2.0;
    if let Some(s) = slab {
        b.put(r, "floor", s, [cx, y0 + sy / 2.0, -0.2], false);
    }
    b.put(r, "wall_n", wx, [cx, y1 - t / 2.0, 0.0], false);
    b.put(r, "wall_e", wy, [x1 - t / 2.0, y0 + sy / 2.0, 0.0], false);
    b.put(r, "wall_w", wy, [x0 + t / 2.0, y0 + sy / 2.0, 0.0], false);
    let half = (sx - 1.0) / 2.0; // door 1.0 wide in the middle (0.9 leaf + frames)
    b.put(
        r,
        "wall_s_a",
        ws,
        [x0 + half / 2.0, y0 + t / 2.0, 0.0],
        false,
    );
    b.put(
        r,
        "wall_s_b",
        ws,
        [x1 - half / 2.0, y0 + t / 2.0, 0.0],
        false,
    );
    let d = b.put(r, "door", door, [cx, y0 + t / 2.0, 0.0], false);
    (r, d)
}

/// Offsets every thing of a subtree's origin by `o` (rooms are built at the origin).
fn shift(b: &mut B, id: NodeId, o: V3) {
    for x in b.g.descendants(id) {
        if b.g.node(x).kind.is_thing() {
            b.g.params_mut(x).pose.translation += o;
            b.g.rehash(x);
        }
    }
}

/// Builds a world. `n` is the minimum number of things (each theme has a minimum unit
/// count so that every defect has its own unit).
pub fn generate(theme: &str, n: usize, seed: u64, plant: bool) -> Option<Generated> {
    let mut rng = Rng::stream(seed, 0x5ca1e);
    let (b, truth, reach) = match theme {
        "warehouse" => warehouse(n, &mut rng, plant),
        "apartments" => apartments(n, &mut rng, plant),
        "factory" => factory(n, &mut rng, plant),
        _ => return None,
    };
    let mut rules = Rules::from_gravity(V3::new(0.0, 0.0, -crate::math::G_EARTH));
    rules.reach = reach;
    let mut g = b.g;
    g.params_mut(g.root)
        .text
        .insert("_gen".into(), format!("{theme} n={n} seed={seed}"));
    g.rehash(g.root);
    Some(Generated {
        graph: g,
        rules,
        truth,
        theme: match theme {
            "warehouse" => "warehouse",
            "apartments" => "apartments",
            _ => "factory",
        },
        n,
        seed,
    })
}

/// Picks a unit for each plant: distinct per resource, seeded.
fn assign(rng: &mut Rng, units: usize, resources: &[&str]) -> Vec<usize> {
    let mut used: BTreeMap<(&str, usize), bool> = BTreeMap::new();
    let mut order: Vec<usize> = (0..units).collect();
    // Fisher–Yates with the seeded stream.
    for i in (1..order.len()).rev() {
        let j = (rng.next_u64() % (i as u64 + 1)) as usize;
        order.swap(i, j);
    }
    let mut out = Vec::new();
    let mut k = 0usize;
    for r in resources {
        let mut tries = 0;
        loop {
            let u = order[k % units];
            k += 1;
            tries += 1;
            if !used.contains_key(&(*r, u)) || tries > units {
                used.insert((*r, u), true);
                out.push(u);
                break;
            }
        }
    }
    out
}

fn truth(b: &B, defect_ix: usize, subject: NodeId, brief: String) -> Truth {
    Truth {
        defect: DEFECTS[defect_ix].0,
        code: DEFECTS[defect_ix].1,
        subject: b.g.path(subject),
        brief,
    }
}

// --------------------------------------------------------------------------------------
// Warehouse
// --------------------------------------------------------------------------------------

struct Bay {
    bay: NodeId,
    levels: Vec<(NodeId, NodeId, Vec<NodeId>)>, // level, deck, boxes
}

fn warehouse(n: usize, rng: &mut Rng, plant: bool) -> (B, Vec<Truth>, f64) {
    let mut b = B::new(
        "warehouse",
        &[
            ("slab", [14.2, 14.2, 0.2], "concrete"),
            ("wall_x", [14.2, 0.2, 6.0], "brick"),
            ("wall_y", [0.2, 13.8, 6.0], "brick"),
            ("wall_half", [6.6, 0.2, 6.0], "brick"),
            ("dock_door", [1.0, 0.05, 2.1], "steel"),
            ("post", [0.08, 0.08, 5.0], "steel"),
            ("cap", [2.76, 0.08, 0.05], "steel"),
            ("beam", [2.6, 0.1, 0.08], "steel"),
            ("deck", [2.5, 1.0, 0.04], "steel"),
            ("box", [0.4, 0.6, 0.4], "cardboard"),
            ("pallet", [1.2, 0.8, 0.15], "wood"),
        ],
    );
    let bays_needed = n.saturating_sub(7).div_ceil(42).max(3);
    let mut bays: Vec<Bay> = Vec::new();
    let mut zones: Vec<(NodeId, NodeId)> = Vec::new();
    let mut z = 0;
    while bays.len() < bays_needed {
        let zx = z as f64 * 15.0;
        let zn = b.grp(b.g.root, &format!("zone_{}", z + 1));
        let (_, door) = {
            // The zone is its own room: slab, walls and door are its direct things.
            let r = zn;
            b.put(r, "floor", "slab", [zx, 0.0, -0.2], false);
            b.put(r, "wall_n", "wall_x", [zx, 7.0, 0.0], false);
            b.put(r, "wall_e", "wall_y", [zx + 7.0, 0.0, 0.0], false);
            b.put(r, "wall_w", "wall_y", [zx - 7.0, 0.0, 0.0], false);
            b.put(r, "wall_s_a", "wall_half", [zx - 3.8, -7.0, 0.0], false);
            b.put(r, "wall_s_b", "wall_half", [zx + 3.8, -7.0, 0.0], false);
            let d = b.put(r, "door", "dock_door", [zx, -7.0, 0.0], false);
            (r, d)
        };
        zones.push((zn, door));
        'racks: for ri in 0..3 {
            let ry = -3.5 + 3.5 * ri as f64;
            let rk = b.grp(zn, &format!("rack_{}", ri + 1));
            for bi in 0..4 {
                if bays.len() >= bays_needed {
                    break 'racks;
                }
                let bx = zx - 4.2 + 2.8 * bi as f64;
                let bay = b.grp(rk, &format!("bay_{}", bi + 1));
                for (nm, dx, dy) in [
                    ("post_front_l", -1.34, -0.54),
                    ("post_front_r", 1.34, -0.54),
                    ("post_back_l", -1.34, 0.54),
                    ("post_back_r", 1.34, 0.54),
                ] {
                    b.put(bay, nm, "post", [bx + dx, ry + dy, 0.0], false);
                }
                b.put(bay, "cap_front", "cap", [bx, ry - 0.54, 5.0], false);
                b.put(bay, "cap_back", "cap", [bx, ry + 0.54, 5.0], false);
                let mut levels = Vec::new();
                for li in 0..4 {
                    let zl = 0.15 + 1.3 * li as f64;
                    let lv = b.grp(bay, &format!("level_{}", li + 1));
                    b.put(lv, "beam_front", "beam", [bx, ry - 0.45, zl], false);
                    b.put(lv, "beam_back", "beam", [bx, ry + 0.45, zl], false);
                    let deck = b.put(lv, "deck", "deck", [bx, ry, zl + 0.08], false);
                    let boxes: Vec<NodeId> = (0..6)
                        .map(|k| {
                            b.put(
                                lv,
                                &format!("box_{}", k + 1),
                                "box",
                                [bx - 1.05 + 0.42 * k as f64, ry, zl + 0.12],
                                true,
                            )
                        })
                        .collect();
                    levels.push((lv, deck, boxes));
                }
                bays.push(Bay { bay, levels });
            }
        }
        z += 1;
    }
    let mut truth_v = Vec::new();
    if plant {
        // Resources: a level for each level-plant, a bay for symmetry, the zone door.
        let levels: Vec<(usize, usize)> = (0..bays.len())
            .flat_map(|i| (0..4).map(move |l| (i, l)))
            .collect();
        let pick = assign(rng, levels.len(), &["lv"; 10]);
        let bay_sym = assign(rng, bays.len(), &["sym"])[0];
        let zone_door = assign(rng, zones.len(), &["door"])[0];
        let mut lv = pick.into_iter().map(|k| levels[k]);
        let mut nx = || lv.next().expect("10 distinct levels");
        // 0 floating
        let (bi, li) = nx();
        let x = bays[bi].levels[li].2[5];
        b.mv(x, [0.0, 0.0, 0.25]);
        truth_v.push(truth(&b, 0, x, "A stock box hovers in mid-air above its shelf deck. Find it and make it rest on what is below it.".into()));
        // 1 interpenetration
        let (bi, li) = nx();
        let x = bays[bi].levels[li].2[1];
        b.mv(x, [0.22, 0.0, 0.0]);
        truth_v.push(truth(
            &b,
            1,
            x,
            "Two stock boxes on one shelf deck pass through each other. Separate them.".into(),
        ));
        // 2 unsupported deck: deck and its boxes raised 0.15 m off their beams
        let (bi, li) = nx();
        let (_, deck, boxes) = bays[bi].levels[li].clone();
        b.mv(deck, [0.0, 0.0, 0.15]);
        for x in boxes {
            b.mv(x, [0.0, 0.0, 0.15]);
        }
        truth_v.push(truth(&b, 2, deck, "One shelf deck is held by nothing: it sits above its beams. Put it back on its beams with its load.".into()));
        // 3 wrong scale
        let (bi, li) = nx();
        let x = bays[bi].levels[li].2[3];
        b.g.params_mut(x).scale = 0.3;
        b.g.rehash(x);
        truth_v.push(truth(&b, 3, x, "One stock box has the wrong scale compared with the boxes around it. Restore its size.".into()));
        // 4 duplicate
        let (bi, li) = nx();
        let src = bays[bi].levels[li].2[2];
        let p = b.at(src);
        let x = b.copy(src, "box_7", p);
        truth_v.push(truth(&b, 4, x, "A stock box was duplicated in place: two identical boxes share one pose. Remove the extra one.".into()));
        // 5 missing member
        let (bi, li) = nx();
        let (lvn, _, boxes) = bays[bi].levels[li].clone();
        b.g.remove(boxes[2]);
        truth_v.push(truth(
            &b,
            5,
            lvn,
            "A row of stock boxes on one deck is missing one box. Put a box back in the gap."
                .into(),
        ));
        // 7 material
        let (bi, li) = nx();
        let x = bays[bi].levels[li].2[4];
        b.g.params_mut(x).material = Some("glass".into());
        b.g.rehash(x);
        truth_v.push(truth(&b, 7, x, "One stock box is labelled with the wrong material compared with the others. Fix its material.".into()));
        // 8 outside: a box on the aisle floor
        let (bi, li) = nx();
        let x = bays[bi].levels[li].2[5];
        let p = b.at(x);
        b.set_at(x, V3::new(p.x, p.y - 1.75, 0.0));
        truth_v.push(truth(
            &b,
            8,
            x,
            "A stock box has left its shelf level and stands outside it. Put it back on its level."
                .into(),
        ));
        // 9 unstable stack: a box on box_1, overhanging
        let (bi, li) = nx();
        let base = bays[bi].levels[li].2[0];
        let p = b.at(base);
        let x = b.copy(base, "box_7", V3::new(p.x, p.y + 0.45, p.z + 0.4));
        truth_v.push(truth(
            &b,
            9,
            x,
            "A box stacked on another box overhangs so far it would topple. Make the stack stable."
                .into(),
        ));
        // 10 unreachable: box_6 of level 1 put on the front cap (5 m)
        let (bi, li) = nx();
        let x = bays[bi].levels[li].2[5];
        let cap = b.child(bays[bi].bay, "cap_front");
        let c = b.at(cap);
        let p = b.at(x);
        b.set_at(x, V3::new(p.x, c.y, c.z + 0.05));
        truth_v.push(truth(
            &b,
            10,
            x,
            "A stock box sits where no one can reach it. Bring it back to where it can be picked."
                .into(),
        ));
        // 11 symmetry
        let post = b.child(bays[bay_sym].bay, "post_back_r");
        b.mv(post, [0.0, 0.03, 0.0]);
        truth_v.push(truth(&b, 11, post, "One rack bay is not symmetric: one upright is out of line with its mirror. Restore the symmetry.".into()));
        // 6 blocked doorway
        let (zn, door) = zones[zone_door];
        let d = b.at(door);
        let x = b.put(zn, "pallet_1", "pallet", [d.x, d.y + 0.6, 0.0], true);
        truth_v.push(truth(
            &b,
            6,
            x,
            "Something blocks a dock doorway. Clear the doorway.".into(),
        ));
        truth_v.sort_by_key(|t| DEFECTS.iter().position(|d| d.1 == t.code));
    }
    let _ = b.things();
    (b, truth_v, 5.0)
}

// --------------------------------------------------------------------------------------
// Apartments
// --------------------------------------------------------------------------------------

struct Apt {
    living: NodeId,
    bedroom: NodeId,
    kitchen: NodeId,
}

fn apartments(n: usize, rng: &mut Rng, plant: bool) -> (B, Vec<Truth>, f64) {
    let mut b = B::new(
        "apartments",
        &[
            ("slab", [48.0, 5.0, 0.25], "concrete"),
            ("wall5", [5.0, 0.1, 2.75], "plaster brick"),
            ("wall4", [4.0, 0.1, 2.75], "plaster brick"),
            ("wall3", [3.0, 0.1, 2.75], "plaster brick"),
            ("wall_side", [0.1, 4.8, 2.75], "plaster brick"),
            ("half5", [2.0, 0.1, 2.75], "plaster brick"),
            ("half4", [1.5, 0.1, 2.75], "plaster brick"),
            ("half3", [1.0, 0.1, 2.75], "plaster brick"),
            ("door", [1.0, 0.05, 2.1], "wood"),
            ("sofa", [2.0, 0.9, 0.8], "fabric"),
            ("table", [1.4, 0.8, 0.75], "wood"),
            ("chair", [0.45, 0.45, 0.9], "wood"),
            ("side_table", [0.5, 0.5, 0.6], "wood"),
            ("vase", [0.15, 0.15, 0.3], "ceramic"),
            ("bookcase", [0.9, 0.35, 2.3], "wood"),
            ("wall_shelf", [0.25, 1.0, 0.03], "wood"),
            ("book", [0.2, 0.04, 0.25], "paper"),
            ("bed", [1.6, 2.0, 0.5], "wood"),
            ("nightstand", [0.45, 0.4, 0.55], "wood"),
            ("lamp", [0.15, 0.15, 0.4], "brass"),
            ("wardrobe", [1.2, 0.6, 2.2], "wood"),
            ("counter", [2.6, 0.6, 0.9], "wood"),
            ("jar", [0.12, 0.12, 0.18], "ceramic"),
            ("fridge", [0.7, 0.7, 1.8], "steel"),
            ("stool", [0.35, 0.35, 0.65], "wood"),
            ("bag", [0.5, 0.3, 0.4], "fabric"),
        ],
    );
    let apts_needed = n.div_ceil(50).max(3);
    let mut apts: Vec<Apt> = Vec::new();
    let mut bld = 0;
    while apts.len() < apts_needed {
        let (ox, oy) = ((bld % 8) as f64 * 52.0, (bld / 8) as f64 * 8.0);
        let bn = b.grp(b.g.root, &format!("building_{}", bld + 1));
        'floors: for fl in 0..10 {
            if apts.len() >= apts_needed {
                break;
            }
            let fz = 3.0 * fl as f64;
            let fln = b.grp(bn, &format!("floor_{}", fl + 1));
            b.put(fln, "slab", "slab", [ox + 24.0, oy + 2.5, fz - 0.25], false);
            for ai in 0..4 {
                if apts.len() >= apts_needed {
                    break 'floors;
                }
                let ax = ox + 12.0 * ai as f64;
                let an = b.grp(fln, &format!("apt_{}", ai + 1));
                let o = V3::new(ax, oy, fz);
                // living 5 x 5
                let (lv, _) = room(
                    &mut b,
                    an,
                    "living",
                    0.0,
                    0.0,
                    5.0,
                    5.0,
                    None,
                    ("wall5", "wall_side", "half5", 0.1),
                    "door",
                );
                b.put(lv, "sofa", "sofa", [2.5, 4.44, 0.0], true);
                b.put(lv, "table", "table", [2.5, 2.5, 0.0], true);
                for k in 0..4 {
                    b.put(
                        lv,
                        &format!("chair_{}", k + 1),
                        "chair",
                        [1.6 + 0.6 * k as f64, 1.75, 0.0],
                        true,
                    );
                }
                b.put(lv, "side_table", "side_table", [0.6, 4.2, 0.0], false);
                b.put(lv, "vase", "vase", [0.6, 4.2, 0.6], true);
                b.put(lv, "bookcase", "bookcase", [4.25, 4.72, 0.0], false);
                b.put(lv, "wall_shelf", "wall_shelf", [0.225, 2.5, 1.5], false);
                for k in 0..5 {
                    b.put(
                        lv,
                        &format!("book_{}", k + 1),
                        "book",
                        [0.225, 2.1 + 0.2 * k as f64, 1.53],
                        true,
                    );
                }
                shift(&mut b, lv, o);
                // bedroom 4 x 5
                let (bd, _) = room(
                    &mut b,
                    an,
                    "bedroom",
                    5.0,
                    0.0,
                    4.0,
                    5.0,
                    None,
                    ("wall4", "wall_side", "half4", 0.1),
                    "door",
                );
                b.put(bd, "bed", "bed", [7.0, 3.89, 0.0], true);
                b.put(bd, "nightstand_l", "nightstand", [5.9, 4.69, 0.0], true);
                b.put(bd, "nightstand_r", "nightstand", [8.1, 4.69, 0.0], true);
                b.put(bd, "lamp_l", "lamp", [5.9, 4.69, 0.55], true);
                b.put(bd, "lamp_r", "lamp", [8.1, 4.69, 0.55], true);
                b.put(bd, "wardrobe", "wardrobe", [5.75, 0.45, 0.0], false);
                shift(&mut b, bd, o);
                // kitchen 3 x 5
                let (kt, _) = room(
                    &mut b,
                    an,
                    "kitchen",
                    9.0,
                    0.0,
                    3.0,
                    5.0,
                    None,
                    ("wall3", "wall_side", "half3", 0.1),
                    "door",
                );
                b.put(kt, "counter", "counter", [10.5, 4.595, 0.0], false);
                for k in 0..5 {
                    b.put(
                        kt,
                        &format!("jar_{}", k + 1),
                        "jar",
                        [9.7 + 0.4 * k as f64, 4.595, 0.9],
                        true,
                    );
                }
                b.put(kt, "fridge", "fridge", [9.5, 2.0, 0.0], true);
                for k in 0..3 {
                    b.put(
                        kt,
                        &format!("stool_{}", k + 1),
                        "stool",
                        [9.9 + 0.6 * k as f64, 3.8, 0.0],
                        true,
                    );
                }
                shift(&mut b, kt, o);
                apts.push(Apt {
                    living: lv,
                    bedroom: bd,
                    kitchen: kt,
                });
            }
        }
        bld += 1;
    }
    let mut tv = Vec::new();
    if plant {
        let res = [
            "vase", "chairs", "shelf", "chairs", "jars", "shelf", "door", "jars", "chairs", "jars",
            "vase", "lamps",
        ];
        let u = assign(rng, apts.len(), &res);
        let a = |k: usize| &apts[u[k]];
        // 0 floating vase
        let x = b.child(a(0).living, "vase");
        b.mv(x, [0.0, 0.0, 0.25]);
        tv.push(truth(
            &b,
            0,
            x,
            "A vase floats above the side table it should stand on. Make it rest.".into(),
        ));
        // 1 overlap chairs
        let x = b.child(a(1).living, "chair_2");
        b.mv(x, [0.375, 0.0, 0.0]);
        tv.push(truth(
            &b,
            1,
            x,
            "Two dining chairs pass through each other. Separate them.".into(),
        ));
        // 2 unsupported wall shelf (pulled 5 cm off the wall with its books)
        let sh = b.child(a(2).living, "wall_shelf");
        b.mv(sh, [0.05, 0.0, 0.0]);
        for k in 0..5 {
            let bk = b.child(a(2).living, &format!("book_{}", k + 1));
            b.mv(bk, [0.05, 0.0, 0.0]);
        }
        tv.push(truth(
            &b,
            2,
            sh,
            "A wall shelf is not attached to anything. Fix it so it is held.".into(),
        ));
        // 3 scale
        let x = b.child(a(3).living, "chair_4");
        b.g.params_mut(x).scale = 0.3;
        b.g.rehash(x);
        tv.push(truth(
            &b,
            3,
            x,
            "One dining chair has the wrong scale compared with the others. Restore its size."
                .into(),
        ));
        // 4 duplicate jar
        let src = b.child(a(4).kitchen, "jar_2");
        let p = b.at(src);
        let x = b.copy(src, "jar_6", p);
        tv.push(truth(
            &b,
            4,
            x,
            "A kitchen jar was duplicated in place. Remove the extra one.".into(),
        ));
        // 5 missing book
        let bk = b.child(a(5).living, "book_3");
        b.g.remove(bk);
        tv.push(truth(
            &b,
            5,
            a(5).living,
            "A row of books on a wall shelf is missing one book. Put one back in the gap.".into(),
        ));
        // 6 blocked bedroom door
        let bd = a(6).bedroom;
        let door = b.child(bd, "door");
        let d = b.at(door);
        let x = b.put(bd, "bag_1", "bag", [d.x, d.y + 0.5, d.z], true);
        tv.push(truth(
            &b,
            6,
            x,
            "Something blocks a bedroom doorway. Clear it.".into(),
        ));
        // 7 material jar
        let x = b.child(a(7).kitchen, "jar_4");
        b.g.params_mut(x).material = Some("glass".into());
        b.g.rehash(x);
        tv.push(truth(
            &b,
            7,
            x,
            "One kitchen jar is labelled with the wrong material compared with the others. Fix it."
                .into(),
        ));
        // 8 outside: chair_4 into the bedroom
        let x = b.child(a(8).living, "chair_4");
        let bdo = b.at(b.child(a(8).bedroom, "bed"));
        b.set_at(x, V3::new(bdo.x + 1.2, bdo.y - 2.29, bdo.z));
        tv.push(truth(
            &b,
            8,
            x,
            "A dining chair is standing in the wrong room. Put it back in its room.".into(),
        ));
        // 9 topple: a jar on jar_1, overhanging
        let j1 = b.child(a(9).kitchen, "jar_1");
        let p = b.at(j1);
        let x = b.copy(j1, "jar_6", V3::new(p.x, p.y - 0.09, p.z + 0.18));
        tv.push(truth(
            &b,
            9,
            x,
            "A jar stacked on another jar overhangs and would fall. Make the stack stable.".into(),
        ));
        // 10 unreachable: vase on the bookcase
        let x = b.child(a(10).living, "vase");
        let bc = b.at(b.child(a(10).living, "bookcase"));
        b.set_at(x, V3::new(bc.x, bc.y, bc.z + 2.3));
        tv.push(truth(
            &b,
            10,
            x,
            "A vase was put where no one can reach it. Bring it back within reach.".into(),
        ));
        // 11 symmetry: a bedside lamp out of line
        let x = b.child(a(11).bedroom, "lamp_r");
        b.mv(x, [0.0, -0.04, 0.0]);
        tv.push(truth(
            &b,
            11,
            x,
            "The bedside arrangement of one bedroom is no longer symmetric. Restore it.".into(),
        ));
    }
    (b, tv, 2.1)
}

// --------------------------------------------------------------------------------------
// Factory
// --------------------------------------------------------------------------------------

fn factory(n: usize, rng: &mut Rng, plant: bool) -> (B, Vec<Truth>, f64) {
    let mut b = B::new(
        "factory",
        &[
            ("slab", [20.2, 14.2, 0.2], "concrete"),
            ("wall_x", [20.2, 0.2, 5.0], "brick"),
            ("wall_y", [0.2, 13.8, 5.0], "brick"),
            ("wall_half", [9.6, 0.2, 5.0], "brick"),
            ("door", [1.0, 0.05, 2.1], "steel"),
            ("base", [2.0, 1.0, 0.3], "steel"),
            ("housing", [1.6, 0.8, 1.6], "steel"),
            ("arm", [0.2, 0.6, 0.4], "steel"),
            ("guard", [0.05, 0.8, 1.0], "steel"),
            ("bolt", [0.03, 0.03, 0.05], "steel"),
            ("fan", [0.2, 0.2, 0.05], "aluminium"),
            ("panel", [0.5, 0.05, 0.6], "aluminium"),
            ("bench", [1.6, 0.6, 0.9], "steel"),
            ("workpiece", [0.2, 0.2, 0.1], "aluminium"),
            ("cart", [0.8, 0.6, 0.9], "steel"),
        ],
    );
    let machines_needed = n.saturating_sub(7).div_ceil(26).max(8);
    let mut machines: Vec<NodeId> = Vec::new();
    let mut halls: Vec<(NodeId, NodeId)> = Vec::new();
    let mut h = 0;
    while machines.len() < machines_needed {
        let hx = h as f64 * 21.0;
        let hn = b.grp(b.g.root, &format!("hall_{}", h + 1));
        b.put(hn, "floor", "slab", [hx, 0.0, -0.2], false);
        b.put(hn, "wall_n", "wall_x", [hx, 7.0, 0.0], false);
        b.put(hn, "wall_e", "wall_y", [hx + 10.0, 0.0, 0.0], false);
        b.put(hn, "wall_w", "wall_y", [hx - 10.0, 0.0, 0.0], false);
        b.put(hn, "wall_s_a", "wall_half", [hx - 5.3, -7.0, 0.0], false);
        b.put(hn, "wall_s_b", "wall_half", [hx + 5.3, -7.0, 0.0], false);
        let door = b.put(hn, "door", "door", [hx, -7.0, 0.0], false);
        halls.push((hn, door));
        'lines: for li in 0..2 {
            let my = if li == 0 { -3.0 } else { 3.0 };
            let ln = b.grp(hn, &format!("line_{}", li + 1));
            for mi in 0..6 {
                if machines.len() >= machines_needed {
                    break 'lines;
                }
                let mx = hx - 8.0 + 3.2 * mi as f64;
                let m = b.grp(ln, &format!("machine_{}", mi + 1));
                b.put(m, "base", "base", [mx, my, 0.0], false);
                b.put(m, "housing", "housing", [mx, my, 0.3], false);
                b.put(m, "arm_l", "arm", [mx - 0.9, my, 1.4], false);
                b.put(m, "arm_r", "arm", [mx + 0.9, my, 1.4], false);
                b.put(m, "guard_l", "guard", [mx - 0.85, my, 0.3], false);
                b.put(m, "guard_r", "guard", [mx + 0.85, my, 0.3], false);
                for k in 0..10 {
                    b.put(
                        m,
                        &format!("bolt_{}", k + 1),
                        "bolt",
                        [mx - 0.675 + 0.15 * k as f64, my + 0.45, 0.3],
                        false,
                    );
                }
                for k in 0..4 {
                    b.put(
                        m,
                        &format!("fan_{}", k + 1),
                        "fan",
                        [mx - 0.525 + 0.35 * k as f64, my, 1.9],
                        false,
                    );
                }
                b.put(m, "panel", "panel", [mx, my - 0.425, 0.8], false);
                b.put(m, "bench", "bench", [mx, my + 1.0, 0.0], false);
                for k in 0..4 {
                    b.put(
                        m,
                        &format!("workpiece_{}", k + 1),
                        "workpiece",
                        [mx - 0.525 + 0.35 * k as f64, my + 1.0, 0.9],
                        true,
                    );
                }
                machines.push(m);
            }
        }
        h += 1;
    }
    let mut tv = Vec::new();
    if plant {
        let res = [
            "wp", "wp", "panel", "wp", "wp", "bolts", "door", "wp", "wp", "wp", "wp", "arms",
        ];
        let u = assign(rng, machines.len(), &res);
        let m = |k: usize| machines[u[k]];
        let hall_door = assign(rng, halls.len(), &["door"])[0];
        let x = b.child(m(0), "workpiece_4");
        b.mv(x, [0.0, 0.0, 0.25]);
        tv.push(truth(
            &b,
            0,
            x,
            "A workpiece floats above the bench it should lie on. Make it rest.".into(),
        ));
        let x = b.child(m(1), "workpiece_2");
        b.mv(x, [0.25, 0.0, 0.0]);
        tv.push(truth(
            &b,
            1,
            x,
            "Two workpieces on a bench pass through each other. Separate them.".into(),
        ));
        let x = b.child(m(2), "panel");
        b.mv(x, [0.0, -0.05, 0.0]);
        tv.push(truth(
            &b,
            2,
            x,
            "A control panel has come off its machine and is held by nothing. Re-attach it.".into(),
        ));
        let x = b.child(m(3), "workpiece_3");
        b.g.params_mut(x).scale = 0.3;
        b.g.rehash(x);
        tv.push(truth(
            &b,
            3,
            x,
            "One workpiece has the wrong scale compared with the others. Restore its size.".into(),
        ));
        let src = b.child(m(4), "workpiece_2");
        let p = b.at(src);
        let x = b.copy(src, "workpiece_5", p);
        tv.push(truth(
            &b,
            4,
            x,
            "A workpiece was duplicated in place. Remove the extra one.".into(),
        ));
        let bolt = b.child(m(5), "bolt_5");
        b.g.remove(bolt);
        tv.push(truth(
            &b,
            5,
            m(5),
            "A machine's row of bolts is missing one bolt. Put it back.".into(),
        ));
        let (hn, door) = halls[hall_door];
        let d = b.at(door);
        let x = b.put(hn, "cart_1", "cart", [d.x, d.y + 0.6, 0.0], true);
        tv.push(truth(
            &b,
            6,
            x,
            "Something blocks a hall doorway. Clear it.".into(),
        ));
        let x = b.child(m(7), "workpiece_1");
        b.g.params_mut(x).material = Some("glass".into());
        b.g.rehash(x);
        tv.push(truth(
            &b,
            7,
            x,
            "One workpiece is labelled with the wrong material compared with the others. Fix it."
                .into(),
        ));
        let x = b.child(m(8), "workpiece_4");
        let p = b.at(x);
        let my = b.at(b.child(m(8), "base")).y;
        b.set_at(x, V3::new(p.x, my - 1.5, 0.0));
        tv.push(truth(
            &b,
            8,
            x,
            "A workpiece has left its machine and lies elsewhere. Put it back at its machine."
                .into(),
        ));
        let w1 = b.child(m(9), "workpiece_1");
        let p = b.at(w1);
        let x = b.copy(w1, "workpiece_5", V3::new(p.x, p.y + 0.15, p.z + 0.1));
        tv.push(truth(
            &b,
            9,
            x,
            "A workpiece stacked on another overhangs and would fall. Make the stack stable."
                .into(),
        ));
        let x = b.child(m(10), "workpiece_4");
        let hs = b.at(b.child(m(10), "housing"));
        let p = b.at(x);
        b.set_at(x, V3::new(p.x, hs.y + 0.3, hs.z + 1.6));
        tv.push(truth(
            &b,
            10,
            x,
            "A workpiece was left where no operator can reach it. Bring it back within reach."
                .into(),
        ));
        let x = b.child(m(11), "arm_r");
        b.mv(x, [0.0, 0.05, 0.0]);
        tv.push(truth(&b, 11, x, "One machine is no longer symmetric: one arm is out of line with its mirror. Restore it.".into()));
    }
    (b, tv, 2.0)
}
