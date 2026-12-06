//! `compare A with B`: dimension and structure differences between two things or groups, in
//! one world or between two revisions of a world (the earlier revision is rebuilt by replaying
//! the journal on the base).

use std::collections::BTreeMap;

use super::fmt::{kg, len, trim};
use crate::graph::derive::Derived;
use crate::graph::store::{stem, Graph, NodeId};
use crate::math::V3;

/// What is compared of one node.
#[derive(Clone, Debug, PartialEq)]
pub struct Facts {
    pub kind: String,
    pub dims: Option<V3>,
    pub world: Option<V3>,
    pub pos: V3,
    pub volume: Option<f64>,
    pub mass: f64,
    pub material: Option<String>,
    pub tris: u64,
    pub things: u64,
    /// Things below by name stem.
    pub stems: BTreeMap<String, u64>,
    pub geom: Option<u64>,
    pub children: Vec<String>,
    /// Descendants by relative path: own hash and position (containers, ≤ 5,000).
    pub desc: BTreeMap<String, (u64, V3)>,
}

pub fn facts(g: &Graph, d: &mut Derived, id: NodeId) -> Facts {
    let n = g.node(id);
    let a = d.agg(g, id).clone();
    let ge = g.geom(id);
    Facts {
        kind: n.kind.word().to_string(),
        dims: ge.map(|x| x.dims() * n.params.scale),
        world: a.bounds.map(|(lo, hi)| (hi - lo).abs()),
        pos: n.params.pose.translation,
        volume: ge.map(|x| x.volume * n.params.scale.powi(3)),
        mass: a.mass,
        material: n.params.material.clone(),
        tris: a.tris,
        things: a.things,
        stems: a.stems,
        geom: ge.map(|x| x.hash),
        children: n
            .children
            .iter()
            .filter(|&&c| g.node(c).alive)
            .map(|&c| g.node(c).name.clone())
            .collect(),
        desc: if n.kind.is_container() {
            let base = g.path(id);
            g.descendants(id)
                .into_iter()
                .filter(|&x| g.node(x).alive)
                .take(5000)
                .map(|x| {
                    let p = g.path(x);
                    let rel = p
                        .strip_prefix(&base)
                        .unwrap_or(&p)
                        .trim_start_matches('/')
                        .to_string();
                    (rel, (g.node(x).own_hash, g.node(x).params.pose.translation))
                })
                .collect()
        } else {
            BTreeMap::new()
        },
    }
}

fn dv(a: V3, b: V3) -> String {
    let d = b - a;
    format!(
        "{}x{}x{} -> {}x{}x{} m (d {},{},{})",
        trim(a.x, 3),
        trim(a.y, 3),
        trim(a.z, 3),
        trim(b.x, 3),
        trim(b.y, 3),
        trim(b.z, 3),
        trim(d.x, 4),
        trim(d.y, 4),
        trim(d.z, 4)
    )
}

/// Difference lines from `a` to `b` (empty when they agree on everything compared).
pub fn diff(a: &Facts, b: &Facts, same_place: bool) -> Vec<String> {
    let mut v = Vec::new();
    if a.kind != b.kind {
        v.push(format!("kind {} -> {}", a.kind, b.kind));
    }
    match (a.dims, b.dims) {
        (Some(x), Some(y)) if (x - y).abs().max_element() > 1e-6 => {
            v.push(format!("size {}", dv(x, y)))
        }
        (Some(_), None) | (None, Some(_)) => v.push("one has no geometry".into()),
        _ => {}
    }
    if a.dims.is_none() {
        if let (Some(x), Some(y)) = (a.world, b.world) {
            if (x - y).abs().max_element() > 1e-6 {
                v.push(format!("extent {}", dv(x, y)));
            }
        }
    }
    if a.geom.is_some() && b.geom.is_some() && a.geom != b.geom && a.dims == b.dims {
        v.push("same size, different shape".into());
    }
    if same_place && (a.pos - b.pos).length() > 1e-6 {
        let d = b.pos - a.pos;
        v.push(format!(
            "moved by ({},{},{}) m",
            trim(d.x, 4),
            trim(d.y, 4),
            trim(d.z, 4)
        ));
    }
    if (a.mass - b.mass).abs() > 1e-9 * a.mass.max(1.0) {
        v.push(format!("mass {} -> {}", kg(a.mass), kg(b.mass)));
    }
    if a.material != b.material {
        v.push(format!(
            "material {} -> {}",
            a.material.as_deref().unwrap_or("-"),
            b.material.as_deref().unwrap_or("-")
        ));
    }
    if a.tris != b.tris {
        v.push(format!("tris {} -> {}", a.tris, b.tris));
    }
    if a.things != b.things {
        v.push(format!("things {} -> {}", a.things, b.things));
    }
    let mut keys: Vec<&String> = a.stems.keys().chain(b.stems.keys()).collect();
    keys.sort();
    keys.dedup();
    let sd: Vec<String> = keys
        .into_iter()
        .filter_map(|k| {
            let (x, y) = (
                a.stems.get(k).copied().unwrap_or(0),
                b.stems.get(k).copied().unwrap_or(0),
            );
            (x != y).then(|| format!("{k} {x}->{y}"))
        })
        .collect();
    if !sd.is_empty() && a.dims.is_none() {
        v.push(format!("kinds {}", sd.join(", ")));
    }
    if same_place && !a.desc.is_empty() {
        let mut ch: Vec<String> = Vec::new();
        for (p, (h, pos)) in &a.desc {
            if let Some((h2, pos2)) = b.desc.get(p) {
                if h != h2 {
                    let d = *pos2 - *pos;
                    ch.push(if d.length() > 1e-9 {
                        format!(
                            "{p} moved ({},{},{})",
                            trim(d.x, 4),
                            trim(d.y, 4),
                            trim(d.z, 4)
                        )
                    } else {
                        format!("{p} params")
                    });
                }
            }
        }
        if !ch.is_empty() {
            let n = ch.len();
            ch.truncate(6);
            v.push(format!("changed {n}: {}", ch.join(", ")));
        }
    }
    if same_place {
        let only_a: Vec<&String> = a
            .children
            .iter()
            .filter(|c| !b.children.contains(c))
            .collect();
        let only_b: Vec<&String> = b
            .children
            .iter()
            .filter(|c| !a.children.contains(c))
            .collect();
        if !only_a.is_empty() {
            v.push(format!(
                "gone: {}",
                only_a
                    .iter()
                    .take(6)
                    .map(|s| s.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        if !only_b.is_empty() {
            v.push(format!(
                "new: {}",
                only_b
                    .iter()
                    .take(6)
                    .map(|s| s.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
    } else if a.dims.is_none() {
        // Structure of two different groups: compare child names by stem.
        let st = |c: &Vec<String>| {
            let mut m: BTreeMap<String, usize> = BTreeMap::new();
            for x in c {
                *m.entry(stem(x).to_string()).or_insert(0) += 1;
            }
            m
        };
        if st(&a.children) != st(&b.children) && sd.is_empty() {
            v.push("children differ in names".into());
        }
    }
    let _ = len;
    v
}
