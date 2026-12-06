//! Loading a plain world export (`forma.graph-export/1`) into a [`Graph`]: the worlds other
//! authors write (and the baselines receive) become queryable without a `.blend`.
//!
//! Mapping: `place`/`group` → containers; `part` with `box_min`/`box_max` → a part (a
//! `library` part is hidden from counts); `use` → an instance of its `part`; `position`
//! (the part frame's origin), `rotation_xyzw`, `scale`, `role`, `material`, `mass_kg` → node
//! parameters; every `props` entry → node text (strings as written, other values as JSON).
//! `shape: "cylinder"` → a closed 24-sided prism along local z inscribed in the box (other
//! shapes: the box). Missing ancestors are created as groups.

use std::collections::BTreeMap;
use std::sync::Arc;

use serde_json::Value;

use crate::graph::derive::Rules;
use crate::graph::store::{Geom, Graph, Kind, NodeId, Params};
use crate::math::{Pose, Quat, V3};
use crate::types::{BodyKind, Provenance, TriMeshData};

fn v3(x: &Value) -> Option<V3> {
    let a = x.as_array()?;
    Some(V3::new(
        a.first()?.as_f64()?,
        a.get(1)?.as_f64()?,
        a.get(2)?.as_f64()?,
    ))
}

/// A closed prism along z inscribed in `lo..hi` (elliptic section), `n` sides; volume and
/// centroid exact for the prism.
pub fn prism_in(lo: V3, hi: V3, n: usize) -> (TriMeshData, f64, V3) {
    let c = (lo + hi) * 0.5;
    let (rx, ry) = ((hi.x - lo.x) * 0.5, (hi.y - lo.y) * 0.5);
    let mut verts = Vec::with_capacity(2 * n + 2);
    for k in 0..n {
        let a = 2.0 * std::f64::consts::PI * k as f64 / n as f64;
        verts.push(V3::new(c.x + rx * a.cos(), c.y + ry * a.sin(), lo.z));
        verts.push(V3::new(c.x + rx * a.cos(), c.y + ry * a.sin(), hi.z));
    }
    let cb = verts.len() as u32;
    verts.push(V3::new(c.x, c.y, lo.z));
    verts.push(V3::new(c.x, c.y, hi.z));
    let mut tris = Vec::with_capacity(4 * n);
    for k in 0..n as u32 {
        let j = (k + 1) % n as u32;
        let (b0, t0, b1, t1) = (2 * k, 2 * k + 1, 2 * j, 2 * j + 1);
        tris.push([b0, b1, t1]);
        tris.push([b0, t1, t0]);
        tris.push([cb, b1, b0]);
        tris.push([cb + 1, t0, t1]);
    }
    let area = 0.5 * n as f64 * rx * ry * (2.0 * std::f64::consts::PI / n as f64).sin();
    (
        TriMeshData {
            verts,
            tris,
            watertight: true,
        },
        area * (hi.z - lo.z),
        c,
    )
}

fn geom_of(n: &Value) -> Option<Geom> {
    let lo = v3(&n["box_min"])?;
    let hi = v3(&n["box_max"])?;
    Some(match n["shape"].as_str() {
        Some("cylinder") => {
            let (m, vol, c) = prism_in(lo, hi, 24);
            Geom::from_mesh(Arc::new(m), Some((vol, c, true)))
        }
        _ => Geom::boxed(lo, hi),
    })
}

fn text_of(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        o => o.to_string(),
    }
}

/// Builds a graph and its check rules from an export.
pub fn from_export(w: &Value) -> Result<(Graph, Rules), String> {
    if w["schema"].as_str() != Some("forma.graph-export/1") {
        return Err(format!(
            "not a forma.graph-export/1 world (schema {})",
            w["schema"]
        ));
    }
    let mut g = Graph::new(w["title"].as_str().unwrap_or("world"));
    let nodes = w["nodes"].as_array().ok_or("no nodes")?;
    let mut ids: BTreeMap<String, NodeId> = BTreeMap::new();
    ids.insert(String::new(), g.root);
    fn ensure(g: &mut Graph, ids: &mut BTreeMap<String, NodeId>, path: &str) -> NodeId {
        if let Some(&i) = ids.get(path) {
            return i;
        }
        let (parent, name) = match path.rsplit_once('/') {
            Some((p, n)) => (p, n),
            None => ("", path),
        };
        let pid = ensure(g, ids, parent);
        let id = g
            .add(pid, name, Kind::Group, Params::default())
            .unwrap_or_else(|_| g.child(pid, name).unwrap_or(pid));
        ids.insert(path.to_string(), id);
        id
    }
    // Containers first (file order), then parts (uses refer to them), then the rest.
    let is_part = |n: &&Value| n["kind"] == "part";
    let is_cont = |n: &&Value| n["kind"] != "part" && n["kind"] != "use";
    let mut order: Vec<&Value> = nodes.iter().filter(is_cont).collect();
    order.extend(nodes.iter().filter(is_part));
    order.extend(nodes.iter().filter(|n| !is_part(n) && !is_cont(n)));
    let mut implicit: std::collections::BTreeSet<String> = Default::default();
    for n in order {
        let path = n["path"]
            .as_str()
            .ok_or("node without path")?
            .trim_matches('/');
        if path.is_empty() {
            continue;
        }
        if let Some(&id) = ids.get(path) {
            // A container made implicitly for a child takes its own entry's texts; other
            // repeated entries keep the first.
            if implicit.remove(path) {
                if let Some(props) = n["props"].as_object() {
                    for (k, v) in props {
                        g.nodes[id.ix()].params.text.insert(k.clone(), text_of(v));
                    }
                }
            }
            continue;
        }
        let kind = Kind::parse(n["kind"].as_str().unwrap_or("group")).unwrap_or(Kind::Group);
        let mut p = Params::default();
        if let Some(t) = v3(&n["position"]) {
            let q = n["rotation_xyzw"].as_array().and_then(|a| {
                Some(
                    Quat::from_xyzw(
                        a.first()?.as_f64()?,
                        a.get(1)?.as_f64()?,
                        a.get(2)?.as_f64()?,
                        a.get(3)?.as_f64()?,
                    )
                    .normalize(),
                )
            });
            p.pose = Pose::from_parts(t, q.unwrap_or(Quat::IDENTITY));
        }
        if let Some(s) = n["scale"].as_f64() {
            p.scale = s;
        }
        p.material = n["material"].as_str().map(str::to_string);
        p.mass = n["mass_kg"].as_f64();
        if p.mass.is_some() {
            p.how = Provenance::Exact;
        }
        p.role = match n["role"].as_str() {
            Some("dynamic") => Some(BodyKind::Dynamic),
            Some("kinematic") => Some(BodyKind::Kinematic),
            Some("static") => Some(BodyKind::Static),
            _ => None,
        };
        if let Some(props) = n["props"].as_object() {
            for (k, v) in props {
                p.text.insert(k.clone(), text_of(v));
            }
        }
        if kind == Kind::Use {
            let part = n["part"]
                .as_str()
                .ok_or_else(|| format!("{path}: use without part"))?;
            p.part = Some(
                *ids.get(part.trim_matches('/'))
                    .ok_or_else(|| format!("{path}: unknown part {part}"))?,
            );
        } else if kind == Kind::Part {
            p.geom = geom_of(n).map(Arc::new);
        }
        let (parent, name) = match path.rsplit_once('/') {
            Some((pp, nm)) => (pp, nm),
            None => ("", path),
        };
        let known = ids.len();
        let pid = ensure(&mut g, &mut ids, parent);
        if ids.len() > known {
            // Containers created on the way (no entry of their own yet).
            let mut a = parent;
            loop {
                implicit.insert(a.to_string());
                match a.rsplit_once('/') {
                    Some((up, _)) if ids.len() > known => a = up,
                    _ => break,
                }
            }
        }
        let id = g.add(pid, name, kind, p)?;
        if n["library"].as_bool() == Some(true) {
            g.nodes[id.ix()].library = true;
        }
        ids.insert(path.to_string(), id);
    }
    let grav = v3(&w["gravity"]).unwrap_or(V3::new(0.0, 0.0, -crate::math::G_EARTH));
    let mut rules = Rules::from_gravity(grav);
    let r = &w["rules"];
    if let Some(x) = r["reach_m"].as_f64() {
        rules.reach = x;
    }
    if let Some(x) = r["door_clear_m"].as_f64() {
        rules.door_clear = x;
    }
    if let Some(x) = r["contact_tol_m"].as_f64() {
        rules.contact_tol = x;
    }
    if let Some(x) = r["penetration_tol_m"].as_f64() {
        rules.pen_tol = x;
    }
    Ok((g, rules))
}
