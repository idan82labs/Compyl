//! Builds a [`Graph`] from today's ingested worlds (Blender pulls, Forma scripts,
//! manifests), so the graph surface (`ask outline`, `ask find`, handles, ...) works on
//! every session, not only on generated worlds.
//!
//! Mapping (see `docs/world/graph_slice1.md` §1):
//!
//! | source                               | graph                                       |
//! |--------------------------------------|---------------------------------------------|
//! | first collection of a scene object (not the rigid-body world's) | `group`; a name `a/b/c` nests under `a/b` |
//! | bodies whose body-frame meshes hash equal (≥ 2) | one library `part` under `lib/` + a `use` each |
//! | any other body                       | a `part` with its own geometry              |
//! | body role / mass / material          | `role`, `mass` (declared or engine value), `material` |
//! | scene object parent                  | `parent` text + a link (parent edges are not containers) |
//! | camera, light                        | `camera` / `light` under `cameras` / `lights` |
//! | character                            | `actor` under `actors` (family, height, mass as text) |
//! | world rules (gravity, fps, seed)     | one `rule` node `rules`                     |
//! | session placements                   | `relation` nodes under `relations`, linked to the body |
//!
//! Node names are the scene names with whitespace replaced by `_` (the statement grammar
//! splits on spaces); the original is kept as the `object` text parameter when it differs.
//! Body poses are the engine rest poses (centre-of-mass frame), so geometry and poses agree
//! with every other tool.

use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

use super::derive::Rules;
use super::store::{Geom, Graph, Kind, NodeId, Params};
use crate::bridge::load::LoadedScene;
use crate::ingest::Ingested;
use crate::math::Pose;

fn node_name(s: &str) -> String {
    s.split_whitespace().collect::<Vec<_>>().join("_")
}

fn add_unique(g: &mut Graph, parent: NodeId, name: &str, kind: Kind, mut p: Params) -> NodeId {
    let clean = node_name(name);
    if clean != name {
        p.text.insert("object".into(), name.to_string());
    }
    let free = if g.child(parent, &clean).is_some() {
        g.free_name(parent, &clean)
    } else {
        clean
    };
    g.add(parent, &free, kind, p)
        .expect("a free name under a live parent")
}

fn container(g: &mut Graph, cache: &mut HashMap<String, NodeId>, name: &str) -> NodeId {
    if let Some(&id) = cache.get(name) {
        return id;
    }
    // A collection named `a/b/c` nests under `a/b` (how `export_blend.py` keeps paths:
    // Blender names are global, so containers carry their full path).
    let (parent, leaf) = match name.rsplit_once('/') {
        Some((p, l)) if !p.is_empty() && !l.is_empty() => (container(g, cache, p), l),
        _ => (g.root, name),
    };
    let id = add_unique(g, parent, leaf, Kind::Group, Params::default());
    cache.insert(name.to_string(), id);
    id
}

/// The graph of an ingested world. `scene` adds collections, parents and lights when the
/// source was a Blender pull; `placements` are the session's `(body, relation texts)`.
pub fn from_ingested(
    ing: &Ingested,
    scene: Option<&LoadedScene>,
    placements: &[(String, Vec<String>)],
) -> (Graph, Rules) {
    let title = match &ing.info.blender {
        Some(v) => format!("blend {v}"),
        None => ing.info.source_kind.clone(),
    };
    let mut g = Graph::new(&title);
    let root = g.root;
    let mut groups: HashMap<String, NodeId> = HashMap::new();
    // Geometry per body (body frame) and how many bodies share each shape.
    let geoms: Vec<Arc<Geom>> = ing
        .world
        .bodies
        .iter()
        .map(|b| {
            let exact = b.mass.how == crate::types::Provenance::Exact;
            Arc::new(Geom::from_mesh(
                Arc::clone(&b.mesh),
                Some((b.mass.volume, b.mass.com_local, exact)),
            ))
        })
        .collect();
    let mut shared: BTreeMap<u64, usize> = BTreeMap::new();
    for ge in &geoms {
        *shared.entry(ge.hash).or_default() += 1;
    }
    let mut lib_parts: HashMap<u64, NodeId> = HashMap::new();
    let mut by_body: HashMap<String, NodeId> = HashMap::new();
    for (k, b) in ing.world.bodies.iter().enumerate() {
        let info = ing.bodies.iter().find(|i| i.name == b.name);
        let object = info.map_or(b.name.as_str(), |i| i.object.as_str());
        let lo = scene.and_then(|s| s.object(object));
        // The first collection that is not the rigid-body world's bookkeeping collection.
        let rbw = scene
            .and_then(|s| s.meta.rigid_body_world.as_ref())
            .and_then(|r| r.collection.clone());
        let col = lo.and_then(|o| o.collections.iter().find(|c| Some(*c) != rbw.as_ref()));
        let parent = match col {
            Some(c) => container(&mut g, &mut groups, c),
            None => root,
        };
        // An object named `<collection path>/<leaf>` is that leaf in that container.
        let leaf = match col
            .and_then(|c| b.name.strip_prefix(c.as_str()))
            .and_then(|r| r.strip_prefix('/'))
        {
            Some(l) if !l.is_empty() => l.to_string(),
            _ => b.name.clone(),
        };
        let ge = Arc::clone(&geoms[k]);
        let mut p = Params {
            pose: b.rest,
            material: Some(b.material.name.clone()),
            mass: Some(b.mass.mass),
            role: Some(b.kind),
            how: b.mass.how.clone(),
            ..Default::default()
        };
        if let Some(o) = lo.and_then(|o| o.parent.clone()) {
            p.text.insert("parent".into(), o);
        }
        let kind = if shared.get(&ge.hash).copied().unwrap_or(0) >= 2 {
            let part = match lib_parts.get(&ge.hash) {
                Some(&id) => id,
                None => {
                    let lib = container(&mut g, &mut groups, "lib");
                    g.nodes[lib.ix()].library = true;
                    let base = b.name.rsplit('/').next().unwrap_or(&b.name);
                    let stem = super::store::stem(&node_name(base)).to_string();
                    let id = add_unique(
                        &mut g,
                        lib,
                        &stem,
                        Kind::Part,
                        Params {
                            geom: Some(Arc::clone(&ge)),
                            material: Some(b.material.name.clone()),
                            ..Default::default()
                        },
                    );
                    g.nodes[id.ix()].library = true;
                    lib_parts.insert(ge.hash, id);
                    id
                }
            };
            p.part = Some(part);
            Kind::Use
        } else {
            p.geom = Some(ge);
            Kind::Part
        };
        if leaf != b.name {
            p.text.insert("object".into(), b.name.clone());
        }
        let id = add_unique(&mut g, parent, &leaf, kind, p);
        by_body.insert(b.name.clone(), id);
    }
    // Parent edges as links (after every body exists).
    let ids: Vec<NodeId> = by_body.values().copied().collect();
    for id in ids {
        if let Some(pn) = g.node(id).params.text.get("parent").cloned() {
            if let Some(&pid) = by_body.get(&pn) {
                g.params_mut(id).links.push(pid);
            }
        }
    }
    let cams = &ing.info.cameras;
    if !cams.is_empty() {
        let c = container(&mut g, &mut groups, "cameras");
        for (name, pose) in cams {
            let mut p = Params {
                pose: *pose,
                ..Default::default()
            };
            if let Some(cd) = scene.and_then(|s| s.camera(name)) {
                p.text.insert("lens_mm".into(), format!("{}", cd.lens_mm));
                p.text.insert("projection".into(), cd.projection.clone());
            }
            add_unique(&mut g, c, name, Kind::Camera, p);
        }
    }
    if let Some(s) = scene {
        if !s.lights.is_empty() {
            let c = container(&mut g, &mut groups, "lights");
            for l in &s.lights {
                let mut p = Params {
                    pose: l.pose,
                    ..Default::default()
                };
                p.text.insert("type".into(), l.kind.to_lowercase());
                p.text.insert("energy_w".into(), format!("{}", l.energy));
                add_unique(&mut g, c, &l.object, Kind::Light, p);
            }
        }
    }
    if !ing.chars.is_empty() {
        let c = container(&mut g, &mut groups, "actors");
        for ch in &ing.chars {
            let mut p = Params {
                pose: Pose::IDENTITY,
                mass: Some(ch.mass),
                how: ch.mass_how.clone(),
                ..Default::default()
            };
            p.text.insert("rig".into(), ch.family.clone());
            p.text
                .insert("height_m".into(), format!("{:.2}", ch.height));
            if let Some(r) = &ch.refused {
                p.text.insert("refused".into(), r.clone());
            }
            add_unique(&mut g, c, &ch.name, Kind::Actor, p);
        }
    }
    let r = &ing.world.rules;
    let mut p = Params::default();
    p.text.insert(
        "gravity".into(),
        format!("({},{},{})", r.gravity.x, r.gravity.y, r.gravity.z),
    );
    p.text.insert("fps".into(), format!("{}", ing.world.fps));
    p.text.insert("seed".into(), format!("{}", r.seed));
    add_unique(&mut g, root, "rules", Kind::Rule, p);
    if !placements.is_empty() {
        let c = container(&mut g, &mut groups, "relations");
        for (k, (body, rels)) in placements.iter().enumerate() {
            let mut p = Params::default();
            if let Some(&b) = by_body.get(body) {
                p.links.push(b);
            }
            p.text.insert("body".into(), body.clone());
            p.text.insert("relations".into(), rels.join(" "));
            add_unique(&mut g, c, &format!("place_{}", k + 1), Kind::Relation, p);
        }
    }
    for id in (0..g.nodes.len() as u32).map(NodeId) {
        g.rehash(id);
    }
    (g, Rules::from_gravity(r.gravity))
}
