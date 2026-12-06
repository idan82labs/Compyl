//! Reads a world in the plain JSON scene graph every baseline receives
//! (`forma.graph-export/1`, `bench/world/scale/SCHEMA.md`) into a graph, so lang patches run
//! on worlds the engine did not generate. Interim: the graph track's `world open <file>`
//! replaces it once merged.
//!
//! Defaults for absent fields: position (0,0,0), rotation identity, scale 1. Rotations are
//! kept exactly as written (rounded quaternions are not re-normalised), so an untouched
//! object exports byte-identical. `mass_kg` is
//! taken as declared mass. `props` and `shape` become text parameters. Library flags, uses
//! (`part`) and the world's rules (gravity, reach, door clearance, contact and penetration
//! tolerances) are kept. Containers a path implies but the file does not list are made as
//! groups. Paths are taken literally (exact child walk), never by suffix.

use std::sync::Arc;

use serde_json::Value;

use crate::graph::derive::Rules;
use crate::graph::store::{Geom, Graph, Kind, NodeId, Params};
use crate::math::{Pose, Quat, V3};

fn v3(v: Option<&Value>) -> Option<V3> {
    let a = v?.as_array()?;
    (a.len() == 3).then(|| {
        V3::new(
            a[0].as_f64().unwrap_or(0.0),
            a[1].as_f64().unwrap_or(0.0),
            a[2].as_f64().unwrap_or(0.0),
        )
    })
}

fn text(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        o => o.to_string(),
    }
}

/// The graph and rules of an exported world.
pub fn from_export(w: &Value) -> Result<(Graph, Rules), String> {
    let nodes = w
        .get("nodes")
        .and_then(Value::as_array)
        .ok_or("no 'nodes' array")?;
    let title = w.get("title").and_then(Value::as_str).unwrap_or("world");
    let mut g = Graph::new(title);
    // Parents before children: by depth, then file order.
    let mut order: Vec<usize> = (0..nodes.len()).collect();
    let path_of = |i: usize| nodes[i].get("path").and_then(Value::as_str).unwrap_or("");
    order.sort_by_key(|&i| (path_of(i).matches('/').count(), i));
    let mut parts: Vec<(NodeId, String)> = Vec::new();
    for i in order {
        let n = &nodes[i];
        let path = path_of(i);
        if path.is_empty() {
            return Err(format!("node {i} has no path"));
        }
        let (dir, name) = match path.rfind('/') {
            Some(k) => (&path[..k], &path[k + 1..]),
            None => ("", path),
        };
        // Containers the file leaves implicit (`library/products` above `library/products/cup`)
        // are made as plain groups.
        let mut parent = g.root;
        if !dir.is_empty() {
            for seg in dir.split('/') {
                parent = match g.child(parent, seg) {
                    Some(c) => c,
                    None => g.add(parent, seg, Kind::Group, Params::default())?,
                };
            }
        }
        let kind_w = n.get("kind").and_then(Value::as_str).unwrap_or("part");
        let kind = Kind::parse(kind_w).ok_or_else(|| format!("{path}: no kind '{kind_w}'"))?;
        let mut p = Params::default();
        let t = v3(n.get("position")).unwrap_or(V3::ZERO);
        let q = n
            .get("rotation_xyzw")
            .and_then(Value::as_array)
            .filter(|a| a.len() == 4)
            .map(|a| {
                Quat::from_xyzw(
                    a[0].as_f64().unwrap_or(0.0),
                    a[1].as_f64().unwrap_or(0.0),
                    a[2].as_f64().unwrap_or(0.0),
                    a[3].as_f64().unwrap_or(1.0),
                )
            })
            .unwrap_or(Quat::IDENTITY);
        p.pose = Pose::from_parts(t, q);
        p.scale = n.get("scale").and_then(Value::as_f64).unwrap_or(1.0);
        p.material = n
            .get("material")
            .and_then(Value::as_str)
            .map(str::to_string);
        p.role = n
            .get("role")
            .and_then(Value::as_str)
            .and_then(crate::surface::session::kind_from);
        if n.get("position").is_some() {
            p.mass = n.get("mass_kg").and_then(Value::as_f64);
        }
        if let (Some(lo), Some(hi)) = (v3(n.get("box_min")), v3(n.get("box_max"))) {
            p.geom = Some(Arc::new(Geom::boxed(lo, hi)));
        }
        if let Some(Value::Object(m)) = n.get("props") {
            for (k, v) in m {
                p.text.insert(k.clone(), text(v));
            }
        }
        if let Some(s) = n.get("shape") {
            p.text.insert("shape".into(), text(s));
        }
        let id = g.add(parent, name, kind, p)?;
        if n.get("library").and_then(Value::as_bool) == Some(true) {
            g.nodes[id.ix()].library = true;
        }
        if let Some(pp) = n.get("part").and_then(Value::as_str) {
            parts.push((id, pp.to_string()));
        }
    }
    for (id, pp) in parts {
        let pid = g
            .resolve(&pp)
            .map_err(|m| format!("{}: part {}", g.path(id), m.text()))?;
        g.params_mut(id).part = Some(pid);
    }
    // Library flags reach everything below a library container.
    for i in 0..g.nodes.len() {
        let id = NodeId(i as u32);
        if g.ancestors(id).iter().any(|a| g.node(*a).library) {
            g.nodes[i].library = true;
        }
    }
    for i in 0..g.nodes.len() {
        g.rehash(NodeId(i as u32));
    }
    let grav = v3(w.get("gravity")).unwrap_or(V3::new(0.0, 0.0, -crate::math::G_EARTH));
    let mut r = Rules::from_gravity(grav);
    if let Some(rl) = w.get("rules") {
        let f = |k: &str| rl.get(k).and_then(Value::as_f64);
        if let Some(x) = f("reach_m") {
            r.reach = x;
        }
        if let Some(x) = f("door_clear_m") {
            r.door_clear = x;
        }
        if let Some(x) = f("contact_tol_m") {
            r.contact_tol = x;
        }
        if let Some(x) = f("penetration_tol_m") {
            r.pen_tol = x;
        }
    }
    Ok((g, r))
}
