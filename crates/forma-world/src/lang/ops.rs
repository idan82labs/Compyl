//! Lowered operations of a patch: the graph's own [`Op`]s plus the few a language needs that
//! the graph journal does not have yet (adding a node with its parameters, resizing a box,
//! changing a world rule). Resolved and absolute, so a journal of them replays bit for bit.
//!
//! Proposed for `graph::journal::Op` (read-only here): `Op::Add { path, kind, spec }`,
//! `Op::SetGeom { path, lo, hi }` and `Op::Rule { key, value }` with the semantics of
//! [`LOp::Add`], [`LOp::SetBox`] and [`LOp::Rule`]; until then the lang journal is the
//! source of truth for replay.

use std::collections::BTreeMap;
use std::sync::Arc;

use serde::{Deserialize, Serialize};

use crate::graph::derive::{Derived, Rules};
use crate::graph::journal::{self, arr_pose, Op, Undo};
use crate::graph::store::{Geom, Graph, Kind, NodeId, Params};
use crate::math::V3;

/// Parameters of a new node.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Spec {
    pub pose: [f64; 7],
    /// Local box `[lo; hi]` for a part with its own geometry.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lohi: Option<[f64; 6]>,
    /// Path of the part a `use` instantiates.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub role: Option<String>,
    #[serde(default = "one")]
    pub scale: f64,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub text: BTreeMap<String, String>,
    /// Paths of related nodes (relation endpoints).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub links: Vec<String>,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub library: bool,
}

fn one() -> f64 {
    1.0
}

impl Default for Spec {
    fn default() -> Self {
        Self {
            pose: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            lohi: None,
            part: None,
            material: None,
            mass: None,
            role: None,
            scale: 1.0,
            text: BTreeMap::new(),
            links: Vec::new(),
            library: false,
        }
    }
}

/// One lowered operation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "lop", rename_all = "snake_case")]
pub enum LOp {
    /// A graph journal op.
    G { op: Op },
    /// A new node.
    Add {
        path: String,
        kind: String,
        spec: Box<Spec>,
    },
    /// Replace a thing's geometry by a box (its own, overriding a use's part).
    SetBox {
        path: String,
        lo: [f64; 3],
        hi: [f64; 3],
    },
    /// A world rule (`gravity`, `reach`, `door_clear`, `contact_tol`, `seed`, ...), stored on
    /// the `rules` node and applied to the derivation rules.
    Rule { key: String, value: String },
}

impl LOp {
    pub fn path(&self) -> &str {
        match self {
            LOp::G { op } => op.path(),
            LOp::Add { path, .. } | LOp::SetBox { path, .. } => path,
            LOp::Rule { .. } => "rules",
        }
    }
}

/// How to undo one applied [`LOp`].
pub enum LUndo {
    G(Undo),
    Rules(Box<Rules>, Undo),
}

fn split(path: &str) -> (&str, &str) {
    match path.rfind('/') {
        Some(i) => (&path[..i], &path[i + 1..]),
        None => ("", path),
    }
}

fn res(g: &Graph, p: &str) -> Result<NodeId, String> {
    g.resolve(p).map_err(|m| m.text())
}

/// After a node's params changed: rehash, re-derive, and its uses when it is a part.
pub fn touch(g: &mut Graph, d: &mut Derived, id: NodeId) {
    let ob = d.bounds(id);
    g.rehash(id);
    d.changed(g, id, ob);
    if g.node(id).params.geom.is_some() && g.node(id).kind == Kind::Part {
        let uses: Vec<NodeId> = (0..g.nodes.len() as u32)
            .map(NodeId)
            .filter(|&u| g.node(u).alive && g.node(u).params.part == Some(id))
            .collect();
        for u in uses {
            let ob = d.bounds(u);
            g.rehash(u);
            d.changed(g, u, ob);
        }
    }
}

/// Applies a rule value to the derivation rules. Unknown rule keys only live on the node.
pub fn rule_into(r: &mut Rules, key: &str, value: &str) {
    let v = |s: &str| s.trim().parse::<f64>().ok();
    match key {
        "gravity" => {
            let t = value.trim().trim_start_matches('(').trim_end_matches(')');
            let p: Vec<f64> = t.split(',').filter_map(v).collect();
            let gv = if p.len() == 3 {
                V3::new(p[0], p[1], p[2])
            } else if let Some(x) = p.first() {
                V3::new(0.0, 0.0, -x.abs())
            } else {
                return;
            };
            let keep = r.clone();
            *r = Rules::from_gravity(gv);
            r.reach = keep.reach;
            r.door_clear = keep.door_clear;
            r.contact_tol = keep.contact_tol;
            r.pen_tol = keep.pen_tol;
            r.cell = keep.cell;
            r.ground = keep.ground;
        }
        "reach" => {
            if let Some(x) = v(value) {
                r.reach = x;
            }
        }
        "door_clear" => {
            if let Some(x) = v(value) {
                r.door_clear = x;
            }
        }
        "contact_tol" => {
            if let Some(x) = v(value) {
                r.contact_tol = x;
            }
        }
        _ => {}
    }
}

fn same(a: &Rules, b: &Rules) -> bool {
    a.up_axis == b.up_axis
        && a.up_sign == b.up_sign
        && a.gravity_on == b.gravity_on
        && a.ground == b.ground
        && a.contact_tol == b.contact_tol
        && a.pen_tol == b.pen_tol
        && a.reach == b.reach
        && a.door_clear == b.door_clear
        && a.cell == b.cell
}

fn rebuild(g: &Graph, d: &mut Derived, rules: Rules) {
    let counters = d.counters;
    *d = Derived::new(g, rules);
    d.refresh(g, g.root);
    d.counters = counters;
    let _ = d.take_stale();
}

/// Applies one op, keeping the memo layer in step.
pub fn apply(g: &mut Graph, d: &mut Derived, op: &LOp) -> Result<(LUndo, NodeId), String> {
    match op {
        LOp::G { op } => journal::apply(g, d, op).map(|(u, id)| (LUndo::G(u), id)),
        LOp::Add { path, kind, spec } => {
            let (dir, name) = split(path);
            let parent = res(g, dir)?;
            let kind = Kind::parse(kind).ok_or_else(|| format!("no node kind '{kind}'"))?;
            let part = match &spec.part {
                Some(p) => Some(res(g, p)?),
                None => None,
            };
            let mut links = Vec::new();
            for l in &spec.links {
                links.push(res(g, l)?);
            }
            let params = Params {
                pose: arr_pose(&spec.pose),
                scale: spec.scale,
                material: spec.material.clone(),
                mass: spec.mass,
                role: spec
                    .role
                    .as_deref()
                    .and_then(crate::surface::session::kind_from),
                geom: spec.lohi.map(|b| {
                    Arc::new(Geom::boxed(
                        V3::new(b[0], b[1], b[2]),
                        V3::new(b[3], b[4], b[5]),
                    ))
                }),
                part,
                links,
                text: spec.text.clone(),
                how: crate::types::Provenance::Exact,
            };
            let id = g.add(parent, name, kind, params)?;
            if spec.library {
                g.nodes[id.ix()].library = true;
                g.rehash(id);
            }
            if kind.is_container() {
                d.changed_container(g, parent);
            } else {
                d.changed(g, id, None);
                d.changed_container(g, parent);
            }
            Ok((LUndo::G(Undo::Added(id)), id))
        }
        LOp::SetBox { path, lo, hi } => {
            let id = res(g, path)?;
            if !g.node(id).kind.is_thing() && g.node(id).kind != Kind::Part {
                return Err(format!(
                    "{path} is a {}, not a thing",
                    g.node(id).kind.word()
                ));
            }
            let old = Box::new(g.node(id).params.clone());
            g.params_mut(id).geom = Some(Arc::new(Geom::boxed(
                V3::new(lo[0], lo[1], lo[2]),
                V3::new(hi[0], hi[1], hi[2]),
            )));
            touch(g, d, id);
            Ok((LUndo::G(Undo::Params(id, old)), id))
        }
        LOp::Rule { key, value } => {
            let rn = match g.child(g.root, "rules") {
                Some(r) => r,
                None => {
                    return Err("no rules node (add it first)".into());
                }
            };
            let old_params = Box::new(g.node(rn).params.clone());
            g.params_mut(rn).text.insert(key.clone(), value.clone());
            g.rehash(rn);
            let old_rules = Box::new(d.rules.clone());
            let mut r = d.rules.clone();
            rule_into(&mut r, key, value);
            if !same(&r, &d.rules) {
                rebuild(g, d, r);
            }
            Ok((LUndo::Rules(old_rules, Undo::Params(rn, old_params)), rn))
        }
    }
}

/// Reverts one applied op.
pub fn undo(g: &mut Graph, d: &mut Derived, u: LUndo) {
    match u {
        LUndo::G(Undo::Params(id, old)) => {
            *g.params_mut(id) = *old;
            touch(g, d, id);
        }
        LUndo::G(u) => journal::undo(g, d, u),
        LUndo::Rules(rules, Undo::Params(id, old)) => {
            *g.params_mut(id) = *old;
            g.rehash(id);
            if !same(&rules, &d.rules) {
                rebuild(g, d, *rules);
            }
        }
        LUndo::Rules(rules, u) => {
            journal::undo(g, d, u);
            if !same(&rules, &d.rules) {
                rebuild(g, d, *rules);
            }
        }
    }
}

/// Reverts one applied op in the graph only; the caller restores the memo layer from a
/// snapshot taken before the patch.
pub fn undo_graph(g: &mut Graph, d: &mut Derived, u: LUndo) {
    match u {
        LUndo::Rules(rules, Undo::Params(id, old)) => {
            *g.params_mut(id) = *old;
            g.rehash(id);
            d.rules = *rules;
        }
        LUndo::Rules(rules, u) => {
            journal::undo(g, d, u);
            d.rules = *rules;
        }
        u => undo(g, d, u),
    }
}
