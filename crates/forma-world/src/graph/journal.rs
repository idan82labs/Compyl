//! Low-level patch operations: what every edit compiles to, what the journal stores, how
//! an edit is undone (dry runs) and how a world is replayed.
//!
//! Ops are resolved (paths and absolute values, no solver calls), so replaying a journal on
//! the same base gives the same content hash bit for bit.

use serde::{Deserialize, Serialize};

use super::derive::Derived;
use super::store::{Graph, Kind, NodeId, Params};
use crate::math::{Pose, Quat, V3};
use crate::types::BodyKind;

/// One resolved change.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum Op {
    /// A copy of `from` (same kind, geometry or part, material, role, mass, scale) named by
    /// `path`, at `pose`.
    Copy {
        from: String,
        path: String,
        pose: [f64; 7],
    },
    /// An empty container.
    Group {
        path: String,
        kind: String,
    },
    Remove {
        path: String,
    },
    SetPose {
        path: String,
        pose: [f64; 7],
    },
    SetScale {
        path: String,
        scale: f64,
    },
    SetMaterial {
        path: String,
        material: Option<String>,
    },
    SetMass {
        path: String,
        mass: Option<f64>,
    },
    SetRole {
        path: String,
        role: Option<String>,
    },
    SetText {
        path: String,
        key: String,
        value: Option<String>,
    },
    Rename {
        path: String,
        name: String,
    },
}

impl Op {
    /// The path the op addresses.
    pub fn path(&self) -> &str {
        match self {
            Op::Copy { path, .. }
            | Op::Group { path, .. }
            | Op::Remove { path }
            | Op::SetPose { path, .. }
            | Op::SetScale { path, .. }
            | Op::SetMaterial { path, .. }
            | Op::SetMass { path, .. }
            | Op::SetRole { path, .. }
            | Op::SetText { path, .. }
            | Op::Rename { path, .. } => path,
        }
    }
}

pub fn pose_arr(p: &Pose) -> [f64; 7] {
    let t = p.translation;
    let q = p.rotation;
    [t.x, t.y, t.z, q.x, q.y, q.z, q.w]
}

pub fn arr_pose(a: &[f64; 7]) -> Pose {
    Pose::from_parts(
        V3::new(a[0], a[1], a[2]),
        Quat::from_xyzw(a[3], a[4], a[5], a[6]).normalize(),
    )
}

pub fn role_word(r: Option<BodyKind>) -> Option<String> {
    r.map(|k| crate::surface::session::kind_text(k).to_string())
}

/// How to undo one applied op.
#[derive(Clone, Debug)]
pub enum Undo {
    Params(NodeId, Box<Params>),
    Added(NodeId),
    Removed(Vec<NodeId>, usize),
    Renamed(NodeId, String),
}

fn split(path: &str) -> (&str, &str) {
    match path.rfind('/') {
        Some(i) => (&path[..i], &path[i + 1..]),
        None => ("", path),
    }
}

/// Applies one op, keeping the memo layer in step. Returns the undo record and the node.
pub fn apply(g: &mut Graph, d: &mut Derived, op: &Op) -> Result<(Undo, NodeId), String> {
    let res = |g: &Graph, p: &str| g.resolve(p).map_err(|m| m.text());
    match op {
        Op::Copy { from, path, pose } => {
            let src = res(g, from)?;
            let (dir, name) = split(path);
            let parent = res(g, dir)?;
            let n = g.node(src);
            let mut params = n.params.clone();
            params.pose = arr_pose(pose);
            let kind = n.kind;
            let id = g.add(parent, name, kind, params)?;
            d.changed(g, id, None);
            d.changed_container(g, parent);
            Ok((Undo::Added(id), id))
        }
        Op::Group { path, kind } => {
            let (dir, name) = split(path);
            let parent = res(g, dir)?;
            let k = Kind::parse(kind)
                .filter(|k| k.is_container())
                .unwrap_or(Kind::Group);
            let id = g.add(parent, name, k, Params::default())?;
            d.changed_container(g, parent);
            Ok((Undo::Added(id), id))
        }
        Op::Remove { path } => {
            let id = res(g, path)?;
            if id == g.root {
                return Err("the root cannot be dropped".into());
            }
            let parent = g.node(id).parent;
            let olds: Vec<(NodeId, Option<(V3, V3)>)> = std::iter::once(id)
                .chain(g.descendants(id))
                .map(|x| (x, d.bounds(x)))
                .collect();
            let at = g.index_in_parent(id);
            let ids = g.remove(id);
            for (x, ob) in olds {
                d.changed(g, x, ob);
            }
            if let Some(p) = parent {
                d.changed_container(g, p);
            }
            Ok((Undo::Removed(ids, at), id))
        }
        Op::Rename { path, name } => {
            let id = res(g, path)?;
            let old = g.node(id).name.clone();
            g.rename(id, name)?;
            let ob = d.bounds(id);
            d.changed(g, id, ob);
            if let Some(p) = g.node(id).parent {
                d.changed_container(g, p);
            }
            Ok((Undo::Renamed(id, old), id))
        }
        _ => {
            let id = res(g, op.path())?;
            let old = Box::new(g.node(id).params.clone());
            {
                let p = g.params_mut(id);
                match op {
                    Op::SetPose { pose, .. } => p.pose = arr_pose(pose),
                    Op::SetScale { scale, .. } => p.scale = *scale,
                    Op::SetMaterial { material, .. } => p.material = material.clone(),
                    Op::SetMass { mass, .. } => p.mass = *mass,
                    Op::SetRole { role, .. } => {
                        p.role = role.as_deref().and_then(crate::surface::session::kind_from)
                    }
                    Op::SetText { key, value, .. } => match value {
                        Some(v) => {
                            p.text.insert(key.clone(), v.clone());
                        }
                        None => {
                            p.text.remove(key);
                        }
                    },
                    _ => {}
                }
            }
            touch(g, d, id);
            Ok((Undo::Params(id, old), id))
        }
    }
}

/// After a node's params changed: rehash it, and if it is a part with uses, its uses too.
fn touch(g: &mut Graph, d: &mut Derived, id: NodeId) {
    let ob = d.bounds(id);
    g.rehash(id);
    d.changed(g, id, ob);
    if g.node(id).params.geom.is_some() && g.node(id).library {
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

/// Reverts one applied op.
pub fn undo(g: &mut Graph, d: &mut Derived, u: Undo) {
    match u {
        Undo::Params(id, old) => {
            *g.params_mut(id) = *old;
            touch(g, d, id);
        }
        Undo::Added(id) => {
            let parent = g.node(id).parent;
            let ob = d.bounds(id);
            g.remove(id);
            d.changed(g, id, ob);
            if let Some(p) = parent {
                d.changed_container(g, p);
            }
        }
        Undo::Removed(ids, at) => {
            g.restore(&ids, at);
            for &x in &ids {
                d.changed(g, x, None);
            }
            if let Some(p) = ids.first().and_then(|&t| g.node(t).parent) {
                d.changed_container(g, p);
            }
        }
        Undo::Renamed(id, old) => {
            let _ = g.rename(id, &old);
            let ob = d.bounds(id);
            d.changed(g, id, ob);
            if let Some(p) = g.node(id).parent {
                d.changed_container(g, p);
            }
        }
    }
}

/// Replays ops on a graph (same base) and returns the content hash.
pub fn replay(g: &mut Graph, d: &mut Derived, ops: &[Op]) -> Result<u64, String> {
    for op in ops {
        apply(g, d, op)?;
    }
    Ok(g.content_hash())
}
