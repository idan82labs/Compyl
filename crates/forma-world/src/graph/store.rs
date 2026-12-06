//! The node store: kinds, nodes, parameters, containment and dependency edges, stable
//! hierarchical paths, globs, renames and nearest-name suggestions.
//!
//! **Path grammar** (`docs/world/graph_slice1.md` §2):
//!
//! ```text
//! path     := seg ("/" seg)*            garage/car/engine/piston_1
//! seg      := name | glob               names are the node names; '/' is never in a name
//! glob     := name with '*' (any run) or '?' (one char)        bolt_*
//! "//"     := any number of levels between two segments       car//bolt_*
//! ```
//!
//! A bare name with no `/` resolves when exactly one node anywhere has it. A path that was
//! renamed in this graph's life keeps resolving to the same node. A miss returns the nearest
//! names (siblings first, then anywhere), never a silent failure.

use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

use super::hash::{combine, Hasher64};
use crate::math::{Pose, V3};
use crate::types::{BodyKind, Provenance, TriMeshData};

/// Index of a node in its [`Graph`]. Stable for the life of the graph (removed nodes leave
/// a dead slot; ids are never reused).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct NodeId(pub u32);

impl NodeId {
    pub fn ix(self) -> usize {
        self.0 as usize
    }
}

/// Node kinds of `LANGUAGE.md` §2. The first slice builds `Place`, `Group`, `Part`, `Use`,
/// `Actor`, `Camera`, `Light`, `Rule` and `Relation`; the others are reserved so other
/// tracks (`model`: `Feature`/`Connector`; `mech`: `Mate`/`Couple`/`Drive`; `expect`;
/// `dist`) can register nodes without a contract change.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Kind {
    Place,
    Group,
    Part,
    Use,
    Feature,
    Connector,
    Mate,
    Couple,
    Drive,
    Relation,
    /// Physical state without part geometry. Rigid bodies of today's worlds carry their
    /// physical state on their `Part`/`Use` node instead (see `graph_slice1.md` §1).
    Body,
    Actor,
    Action,
    Camera,
    Light,
    Shot,
    Rule,
    Expect,
    Dist,
}

pub const KINDS: [Kind; 19] = [
    Kind::Place,
    Kind::Group,
    Kind::Part,
    Kind::Use,
    Kind::Feature,
    Kind::Connector,
    Kind::Mate,
    Kind::Couple,
    Kind::Drive,
    Kind::Relation,
    Kind::Body,
    Kind::Actor,
    Kind::Action,
    Kind::Camera,
    Kind::Light,
    Kind::Shot,
    Kind::Rule,
    Kind::Expect,
    Kind::Dist,
];

impl Kind {
    /// The word used in replies and selectors (`part`, `use`, ...).
    pub fn word(self) -> &'static str {
        match self {
            Kind::Place => "place",
            Kind::Group => "group",
            Kind::Part => "part",
            Kind::Use => "use",
            Kind::Feature => "feature",
            Kind::Connector => "connector",
            Kind::Mate => "mate",
            Kind::Couple => "couple",
            Kind::Drive => "drive",
            Kind::Relation => "relation",
            Kind::Body => "body",
            Kind::Actor => "actor",
            Kind::Action => "action",
            Kind::Camera => "camera",
            Kind::Light => "light",
            Kind::Shot => "shot",
            Kind::Rule => "rule",
            Kind::Expect => "expect",
            Kind::Dist => "dist",
        }
    }

    /// Parses a kind word or its plural (`parts`, `uses`, `bodies`).
    pub fn parse(s: &str) -> Option<Kind> {
        let s = s.to_ascii_lowercase();
        let base = s
            .strip_suffix("ies")
            .map(|b| format!("{b}y"))
            .or_else(|| s.strip_suffix('s').map(str::to_string))
            .unwrap_or_else(|| s.clone());
        KINDS
            .iter()
            .copied()
            .find(|k| k.word() == s || k.word() == base)
    }

    /// Containers hold other nodes; leaves are things.
    pub fn is_container(self) -> bool {
        matches!(self, Kind::Place | Kind::Group)
    }

    /// Kinds that are physical things with geometry (counted as "parts" in summaries).
    pub fn is_thing(self) -> bool {
        matches!(self, Kind::Part | Kind::Use | Kind::Body)
    }
}

/// Geometry of a part in its local frame (origin at the part's reference point).
#[derive(Clone, Debug)]
pub struct Geom {
    /// Triangles, when the source has them; generated worlds use boxes and leave this out.
    pub mesh: Option<Arc<TriMeshData>>,
    /// Local axis-aligned bounds.
    pub lo: V3,
    pub hi: V3,
    /// m³ (enclosed volume of a closed mesh, or the box volume).
    pub volume: f64,
    /// Local centre of mass of uniform density.
    pub com: V3,
    pub tris: u64,
    /// Exactness of `volume`/`com` (open meshes are estimated).
    pub exact: bool,
    /// Content hash (quantised to 1 µm); identical shapes share it — that is how repeated
    /// meshes become `use`s of one part.
    pub hash: u64,
}

impl Geom {
    /// An axis-aligned box spanning `lo..hi` (12 triangles), exact.
    pub fn boxed(lo: V3, hi: V3) -> Self {
        let d = hi - lo;
        let mut h = Hasher64::new();
        h.str("box");
        for v in [lo, hi] {
            h.len_q(v.x).len_q(v.y).len_q(v.z);
        }
        Self {
            mesh: None,
            lo,
            hi,
            volume: (d.x * d.y * d.z).abs(),
            com: (lo + hi) * 0.5,
            tris: 12,
            exact: true,
            hash: h.finish(),
        }
    }

    /// From a triangle mesh; `volume`/`com` from the mass module when given (exact for
    /// closed meshes), else the bounding box (estimated).
    pub fn from_mesh(mesh: Arc<TriMeshData>, volume: Option<(f64, V3, bool)>) -> Self {
        let mut h = Hasher64::new();
        h.str("mesh");
        let (mut lo, mut hi) = (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY));
        for v in &mesh.verts {
            h.len_q(v.x).len_q(v.y).len_q(v.z);
            lo = lo.min(*v);
            hi = hi.max(*v);
        }
        for t in &mesh.tris {
            h.u64(u64::from(t[0]) | (u64::from(t[1]) << 21) | (u64::from(t[2]) << 42));
        }
        if mesh.verts.is_empty() {
            lo = V3::ZERO;
            hi = V3::ZERO;
        }
        let d = hi - lo;
        let (volume, com, exact) =
            volume.unwrap_or(((d.x * d.y * d.z).abs(), (lo + hi) * 0.5, false));
        Self {
            tris: mesh.tris.len() as u64,
            mesh: Some(mesh),
            lo,
            hi,
            volume,
            com,
            exact,
            hash: h.finish(),
        }
    }

    pub fn dims(&self) -> V3 {
        self.hi - self.lo
    }
}

/// Parameters of a node. Unused fields stay at their defaults; `text` carries the
/// parameters of kinds this slice does not model in fields (relation text, rule values,
/// actor and camera facts).
#[derive(Clone, Debug)]
pub struct Params {
    /// `world_from_local` of a thing (parts, uses, cameras, lights, actors).
    pub pose: Pose,
    /// Uniform geometric scale on top of the part's geometry.
    pub scale: f64,
    pub material: Option<String>,
    /// Declared mass, kg (overrides density × volume).
    pub mass: Option<f64>,
    /// Static / dynamic / kinematic, for things.
    pub role: Option<BodyKind>,
    /// Geometry, for parts.
    pub geom: Option<Arc<Geom>>,
    /// For a `use`: the part it instantiates (instance-of edge).
    pub part: Option<NodeId>,
    /// Depends-on / relates edges (relation endpoints, a camera's subject, ...).
    pub links: Vec<NodeId>,
    pub text: BTreeMap<String, String>,
    /// Provenance class of the node's own numbers.
    pub how: Provenance,
}

impl Default for Params {
    fn default() -> Self {
        Self {
            pose: Pose::IDENTITY,
            scale: 1.0,
            material: None,
            mass: None,
            role: None,
            geom: None,
            part: None,
            links: Vec::new(),
            text: BTreeMap::new(),
            how: Provenance::Exact,
        }
    }
}

/// One node.
#[derive(Clone, Debug)]
pub struct Node {
    pub name: String,
    pub kind: Kind,
    pub parent: Option<NodeId>,
    /// Containment edges, in insertion order (the "original order" of projections).
    pub children: Vec<NodeId>,
    pub params: Params,
    /// Hash of the node's own parameters (not its children). See [`Graph::own_hash`].
    pub own_hash: u64,
    pub alive: bool,
    /// Library definitions (parts that only exist to be instantiated) are hidden from
    /// counts of things.
    pub library: bool,
}

/// A failed path resolution: what was asked, why, and the nearest names.
#[derive(Clone, Debug, PartialEq)]
pub struct Miss {
    pub path: String,
    pub why: String,
    pub nearest: Vec<String>,
}

impl Miss {
    /// One line: `no node 'car/bolt_9' (did you mean car/bolt_8, car/bolt_19?)`.
    pub fn text(&self) -> String {
        if self.nearest.is_empty() {
            format!("{} '{}'", self.why, self.path)
        } else {
            format!(
                "{} '{}' (did you mean {}?)",
                self.why,
                self.path,
                self.nearest.join(", ")
            )
        }
    }
}

/// The node store.
#[derive(Clone, Debug)]
pub struct Graph {
    pub nodes: Vec<Node>,
    pub root: NodeId,
    /// Display name of the root (file or world name).
    pub title: String,
    by_name: HashMap<String, Vec<NodeId>>,
    /// Old paths of renamed or moved nodes → node.
    renamed: HashMap<String, NodeId>,
    /// Child lookup by name: `(parent, name)` → child.
    child_ix: HashMap<(NodeId, String), NodeId>,
}

/// Name stem: the name without a trailing `_<digits>`, `.<digits>` or `<digits>` run
/// (`bolt_12` → `bolt`, `Cube.001` → `Cube`, `box7` → `box`). Peers share a stem.
pub fn stem(name: &str) -> &str {
    let t = name.trim_end_matches(|c: char| c.is_ascii_digit());
    if t.len() == name.len() || t.is_empty() {
        return name;
    }
    t.trim_end_matches(['_', '.', '-'])
}

/// Glob match with `*` and `?`, case-sensitive.
pub fn glob_match(pat: &str, s: &str) -> bool {
    let (p, t): (Vec<char>, Vec<char>) = (pat.chars().collect(), s.chars().collect());
    let (mut pi, mut ti, mut star, mut mark) = (0usize, 0usize, None, 0usize);
    while ti < t.len() {
        if pi < p.len() && (p[pi] == '?' || p[pi] == t[ti]) {
            pi += 1;
            ti += 1;
        } else if pi < p.len() && p[pi] == '*' {
            star = Some(pi);
            mark = ti;
            pi += 1;
        } else if let Some(sp) = star {
            pi = sp + 1;
            mark += 1;
            ti = mark;
        } else {
            return false;
        }
    }
    while pi < p.len() && p[pi] == '*' {
        pi += 1;
    }
    pi == p.len()
}

fn is_glob(s: &str) -> bool {
    s.contains('*') || s.contains('?')
}

/// Makes a name safe for paths (`/` → `_`, empty → `_`).
pub fn clean_name(s: &str) -> String {
    let t: String = s
        .chars()
        .map(|c| if c == '/' || c.is_control() { '_' } else { c })
        .collect();
    if t.trim().is_empty() {
        "_".into()
    } else {
        t
    }
}

impl Graph {
    /// An empty graph whose root is a `place` titled `title`.
    pub fn new(title: &str) -> Self {
        let mut g = Self {
            nodes: Vec::new(),
            root: NodeId(0),
            title: title.to_string(),
            by_name: HashMap::new(),
            renamed: HashMap::new(),
            child_ix: HashMap::new(),
        };
        g.nodes.push(Node {
            name: String::new(),
            kind: Kind::Place,
            parent: None,
            children: Vec::new(),
            params: Params::default(),
            own_hash: 0,
            alive: true,
            library: false,
        });
        g.nodes[0].own_hash = g.compute_own_hash(NodeId(0));
        g
    }

    pub fn node(&self, id: NodeId) -> &Node {
        &self.nodes[id.ix()]
    }

    /// Mutable parameters; call [`Graph::rehash`] after changing them.
    pub fn params_mut(&mut self, id: NodeId) -> &mut Params {
        &mut self.nodes[id.ix()].params
    }

    /// Live nodes (root included).
    pub fn len_alive(&self) -> usize {
        self.nodes.iter().filter(|n| n.alive).count()
    }

    pub fn child(&self, parent: NodeId, name: &str) -> Option<NodeId> {
        self.child_ix.get(&(parent, name.to_string())).copied()
    }

    /// A child by name, or a pattern member `name[k]`: the child named `<stem>_k` (or
    /// `<stem>k`) where `stem` is `name` or its singular (`bolts[7]` → `bolt_7`).
    pub fn child_or_member(&self, parent: NodeId, seg: &str) -> Option<NodeId> {
        if let Some(c) = self.child(parent, seg) {
            return Some(c);
        }
        let (base, k) = seg.strip_suffix(']')?.split_once('[')?;
        let k: u32 = k.trim().parse().ok()?;
        let sing = base.strip_suffix('s').unwrap_or(base);
        for b in [base, sing] {
            for cand in [format!("{b}_{k}"), format!("{b}{k}"), format!("{b}.{k:03}")] {
                if let Some(c) = self.child(parent, &cand) {
                    return Some(c);
                }
            }
        }
        None
    }

    /// Adds a node under `parent`. Fails when the name is taken there.
    pub fn add(
        &mut self,
        parent: NodeId,
        name: &str,
        kind: Kind,
        params: Params,
    ) -> Result<NodeId, String> {
        let name = clean_name(name);
        if !self.nodes[parent.ix()].alive {
            return Err(format!("parent {} was removed", self.path(parent)));
        }
        if self.child(parent, &name).is_some() {
            return Err(format!(
                "{} already has a child '{name}'",
                self.label(parent)
            ));
        }
        let id = NodeId(self.nodes.len() as u32);
        self.nodes.push(Node {
            name: name.clone(),
            kind,
            parent: Some(parent),
            children: Vec::new(),
            params,
            own_hash: 0,
            alive: true,
            library: false,
        });
        self.nodes[parent.ix()].children.push(id);
        self.child_ix.insert((parent, name.clone()), id);
        self.by_name.entry(name).or_default().push(id);
        self.rehash(id);
        Ok(id)
    }

    /// A unique child name under `parent` starting from `base` (`base`, `base_2`, ...).
    pub fn free_name(&self, parent: NodeId, base: &str) -> String {
        let base = clean_name(base);
        if self.child(parent, &base).is_none() {
            return base;
        }
        (2..)
            .map(|k| format!("{base}_{k}"))
            .find(|c| self.child(parent, c).is_none())
            .unwrap_or(base)
    }

    /// Position of a node among its parent's children.
    pub fn index_in_parent(&self, id: NodeId) -> usize {
        self.nodes[id.ix()]
            .parent
            .and_then(|p| self.nodes[p.ix()].children.iter().position(|c| *c == id))
            .unwrap_or(0)
    }

    /// Removes a node and its subtree. Returns the removed ids (subtree, pre-order).
    pub fn remove(&mut self, id: NodeId) -> Vec<NodeId> {
        let mut out = Vec::new();
        self.collect(id, &mut out);
        if let Some(p) = self.nodes[id.ix()].parent {
            self.nodes[p.ix()].children.retain(|c| *c != id);
            let name = self.nodes[id.ix()].name.clone();
            self.child_ix.remove(&(p, name));
        }
        for &r in &out {
            let name = self.nodes[r.ix()].name.clone();
            if let Some(v) = self.by_name.get_mut(&name) {
                v.retain(|x| *x != r);
                if v.is_empty() {
                    self.by_name.remove(&name);
                }
            }
            self.nodes[r.ix()].alive = false;
        }
        self.renamed.retain(|_, v| !out.contains(v));
        out
    }

    /// Re-attaches a removed subtree at its old place (used by journal inverses).
    pub fn restore(&mut self, ids: &[NodeId], at: usize) {
        for &r in ids {
            self.nodes[r.ix()].alive = true;
            let name = self.nodes[r.ix()].name.clone();
            self.by_name.entry(name).or_default().push(r);
        }
        if let Some(&top) = ids.first() {
            if let Some(p) = self.nodes[top.ix()].parent {
                let name = self.nodes[top.ix()].name.clone();
                let k = at.min(self.nodes[p.ix()].children.len());
                self.nodes[p.ix()].children.insert(k, top);
                self.child_ix.insert((p, name), top);
            }
        }
    }

    fn collect(&self, id: NodeId, out: &mut Vec<NodeId>) {
        out.push(id);
        for &c in &self.nodes[id.ix()].children {
            self.collect(c, out);
        }
    }

    /// Renames a node (new name within the same parent). Old paths of the node and its
    /// subtree keep resolving for the life of this graph.
    pub fn rename(&mut self, id: NodeId, new: &str) -> Result<(), String> {
        let new = clean_name(new);
        let p = self.nodes[id.ix()]
            .parent
            .ok_or_else(|| "the root cannot be renamed".to_string())?;
        if self.child(p, &new).is_some() {
            return Err(format!("{} already has a child '{new}'", self.label(p)));
        }
        let mut sub = Vec::new();
        self.collect(id, &mut sub);
        for &s in &sub {
            let old = self.path(s);
            self.renamed.insert(old, s);
        }
        let old = std::mem::replace(&mut self.nodes[id.ix()].name, new.clone());
        self.child_ix.remove(&(p, old.clone()));
        self.child_ix.insert((p, new.clone()), id);
        if let Some(v) = self.by_name.get_mut(&old) {
            v.retain(|x| *x != id);
            if v.is_empty() {
                self.by_name.remove(&old);
            }
        }
        self.by_name.entry(new).or_default().push(id);
        self.rehash(id);
        Ok(())
    }

    /// Recomputes a node's own hash after a parameter change.
    pub fn rehash(&mut self, id: NodeId) {
        let h = self.compute_own_hash(id);
        self.nodes[id.ix()].own_hash = h;
    }

    /// Hash of kind, name and parameters. Poses are quantised to 1 µm and 1e-9 in the
    /// quaternion; a `use` includes its part's geometry hash (instance-of dependency).
    pub fn compute_own_hash(&self, id: NodeId) -> u64 {
        let n = &self.nodes[id.ix()];
        let p = &n.params;
        let mut h = Hasher64::new();
        h.str(n.kind.word()).str(&n.name);
        let t = p.pose.translation;
        let q = p.pose.rotation;
        h.len_q(t.x).len_q(t.y).len_q(t.z);
        for c in [q.x, q.y, q.z, q.w] {
            h.f_q(c, 1e-9);
        }
        h.f_q(p.scale, 1e-9);
        h.str(p.material.as_deref().unwrap_or("-"));
        h.f_q(p.mass.unwrap_or(-1.0), 1e-9);
        h.u64(match p.role {
            None => 0,
            Some(BodyKind::Static) => 1,
            Some(BodyKind::Dynamic) => 2,
            Some(BodyKind::Kinematic) => 3,
        });
        if let Some(g) = &p.geom {
            h.u64(g.hash);
        }
        if let Some(pt) = p.part {
            h.u64(
                self.nodes[pt.ix()]
                    .params
                    .geom
                    .as_ref()
                    .map_or(0, |g| g.hash),
            );
        }
        for l in &p.links {
            h.u64(u64::from(l.0));
        }
        for (k, v) in &p.text {
            h.str(k).str(v);
        }
        h.str(p.how_tag());
        h.finish()
    }

    /// Full path (`garage/car/engine`); the root is `""`.
    pub fn path(&self, id: NodeId) -> String {
        let mut parts = Vec::new();
        let mut cur = Some(id);
        while let Some(c) = cur {
            let n = &self.nodes[c.ix()];
            if n.parent.is_some() {
                parts.push(n.name.as_str());
            }
            cur = n.parent;
        }
        parts.reverse();
        parts.join("/")
    }

    /// Path for replies: the root shows as its title.
    pub fn label(&self, id: NodeId) -> String {
        if id == self.root {
            self.title.clone()
        } else {
            self.path(id)
        }
    }

    /// Depth below the root (root = 0).
    pub fn depth(&self, id: NodeId) -> usize {
        let mut d = 0;
        let mut cur = self.nodes[id.ix()].parent;
        while let Some(c) = cur {
            d += 1;
            cur = self.nodes[c.ix()].parent;
        }
        d
    }

    /// Ancestors from the parent up to the root.
    pub fn ancestors(&self, id: NodeId) -> Vec<NodeId> {
        let mut v = Vec::new();
        let mut cur = self.nodes[id.ix()].parent;
        while let Some(c) = cur {
            v.push(c);
            cur = self.nodes[c.ix()].parent;
        }
        v
    }

    /// Whether `a` is `b` or an ancestor of `b`.
    pub fn contains(&self, a: NodeId, b: NodeId) -> bool {
        a == b || self.ancestors(b).contains(&a)
    }

    /// Live descendants (pre-order, `id` excluded).
    pub fn descendants(&self, id: NodeId) -> Vec<NodeId> {
        let mut v = Vec::new();
        self.collect(id, &mut v);
        v.remove(0);
        v
    }

    /// Nodes with this exact name.
    pub fn named(&self, name: &str) -> &[NodeId] {
        self.by_name.get(name).map_or(&[], Vec::as_slice)
    }

    /// Resolves one path (no globs) to one node. The root title, `""` and `/` name the root.
    pub fn resolve(&self, path: &str) -> Result<NodeId, Miss> {
        let p = path.trim().trim_matches('/');
        if p.is_empty() || p == self.title {
            return Ok(self.root);
        }
        // Allow the root title as a first segment.
        let p = p
            .strip_prefix(&format!("{}/", self.title))
            .filter(|_| !self.title.is_empty())
            .unwrap_or(p);
        let mut cur = self.root;
        let mut ok = true;
        for seg in p.split('/') {
            match self.child_or_member(cur, seg) {
                Some(c) => cur = c,
                None => {
                    ok = false;
                    break;
                }
            }
        }
        if ok {
            return Ok(cur);
        }
        if let Some(&id) = self.renamed.get(p) {
            if self.nodes[id.ix()].alive {
                return Ok(id);
            }
        }
        // Shortest unique suffix: `kitchen/chair_7` or `chair_7` names the one node whose
        // path ends with it (segment-aligned); several → ranked candidates.
        let segs: Vec<&str> = p.split('/').collect();
        let last = segs[segs.len() - 1];
        let mut cands: Vec<NodeId> = self
            .named(last)
            .iter()
            .copied()
            .filter(|&i| {
                let mut cur = Some(i);
                for s in segs.iter().rev() {
                    match cur {
                        Some(c) if c != self.root && self.nodes[c.ix()].name == *s => {
                            cur = self.nodes[c.ix()].parent;
                        }
                        _ => return false,
                    }
                }
                true
            })
            .collect();
        if cands.len() == 1 {
            return Ok(cands[0]);
        }
        if cands.len() > 1 {
            // Rank: shallower first, then pre-order.
            cands.sort_by_key(|&i| (self.depth(i), self.order_key(i)));
            let n = cands.len();
            return Err(Miss {
                path: path.to_string(),
                why: format!("{n} nodes match"),
                nearest: cands.iter().take(4).map(|&i| self.path(i)).collect(),
            });
        }
        Err(Miss {
            path: path.to_string(),
            why: "no node".into(),
            nearest: self.nearest(p),
        })
    }

    /// Nearest names for a missed path: siblings under the deepest resolvable prefix
    /// first, then unique names anywhere. Full paths are returned.
    pub fn nearest(&self, p: &str) -> Vec<String> {
        let segs: Vec<&str> = p.split('/').collect();
        let mut cur = self.root;
        let mut k = 0;
        while k + 1 < segs.len() {
            match self.child(cur, segs[k]) {
                Some(c) => {
                    cur = c;
                    k += 1;
                }
                None => break,
            }
        }
        let want = segs[k];
        let kids: Vec<&str> = self.nodes[cur.ix()]
            .children
            .iter()
            .map(|c| self.nodes[c.ix()].name.as_str())
            .collect();
        let near = crate::surface::names::suggest(want, kids.iter().copied());
        if !near.is_empty() {
            let base = self.path(cur);
            return near
                .into_iter()
                .map(|n| {
                    if base.is_empty() {
                        n
                    } else {
                        format!("{base}/{n}")
                    }
                })
                .collect();
        }
        let last = segs[segs.len() - 1];
        let mut names: Vec<&str> = self.by_name.keys().map(String::as_str).collect();
        names.sort_unstable();
        crate::surface::names::suggest(last, names.iter().copied())
            .into_iter()
            .filter_map(|n| self.named(&n).first().map(|&i| self.path(i)))
            .collect()
    }

    /// All live nodes a pattern names: exact paths, globs per segment, `//` for any depth.
    /// Results are in pre-order (deterministic).
    pub fn glob(&self, pattern: &str) -> Vec<NodeId> {
        let p = pattern.trim();
        let p = p.strip_prefix('/').unwrap_or(p);
        if !is_glob(p) && !p.contains("//") {
            return self.resolve(p).map(|i| vec![i]).unwrap_or_default();
        }
        // Split into segments; an empty segment (from `//`) means any depth.
        let segs: Vec<&str> = p.split('/').collect();
        let mut out = Vec::new();
        self.glob_from(self.root, &segs, &mut out);
        // A bare glob without `/` matches at any depth.
        if out.is_empty() && !p.contains('/') {
            for (i, n) in self.nodes.iter().enumerate() {
                if n.alive && n.parent.is_some() && glob_match(p, &n.name) {
                    out.push(NodeId(i as u32));
                }
            }
        }
        out.sort_by_key(|&i| self.order_key(i));
        out.dedup();
        out
    }

    fn glob_from(&self, at: NodeId, segs: &[&str], out: &mut Vec<NodeId>) {
        let Some((&s, rest)) = segs.split_first() else {
            out.push(at);
            return;
        };
        if s.is_empty() {
            // `//`: zero or more levels.
            self.glob_from(at, rest, out);
            for &c in &self.nodes[at.ix()].children {
                self.glob_from(c, segs, out);
            }
            return;
        }
        if is_glob(s) {
            for &c in &self.nodes[at.ix()].children {
                if glob_match(s, &self.nodes[c.ix()].name) {
                    self.glob_from(c, rest, out);
                }
            }
        } else if let Some(c) = self.child(at, s) {
            self.glob_from(c, rest, out);
        }
    }

    /// Pre-order position key: the chain of child indices from the root.
    pub fn order_key(&self, id: NodeId) -> Vec<u32> {
        let mut v = Vec::new();
        let mut cur = id;
        while let Some(p) = self.nodes[cur.ix()].parent {
            let k = self.nodes[p.ix()]
                .children
                .iter()
                .position(|c| *c == cur)
                .unwrap_or(0);
            v.push(k as u32);
            cur = p;
        }
        v.reverse();
        v
    }

    /// The geometry a thing uses: its own (`part`) or its part's (`use`).
    pub fn geom(&self, id: NodeId) -> Option<&Arc<Geom>> {
        let p = &self.nodes[id.ix()].params;
        p.geom.as_ref().or_else(|| {
            p.part
                .and_then(|pt| self.nodes[pt.ix()].params.geom.as_ref())
        })
    }

    /// World-axis bounds of a thing: the 8 corners of its scaled local box, posed
    /// (conservative for rotated meshes, exact for axis-aligned boxes).
    pub fn thing_bounds(&self, id: NodeId) -> Option<(V3, V3)> {
        let g = self.geom(id)?;
        let p = &self.nodes[id.ix()].params;
        let (lo, hi) = (g.lo * p.scale, g.hi * p.scale);
        let mut a = V3::splat(f64::INFINITY);
        let mut b = V3::splat(f64::NEG_INFINITY);
        for k in 0..8 {
            let c = V3::new(
                if k & 1 == 0 { lo.x } else { hi.x },
                if k & 2 == 0 { lo.y } else { hi.y },
                if k & 4 == 0 { lo.z } else { hi.z },
            );
            let w = p.pose.transform_point(c);
            a = a.min(w);
            b = b.max(w);
        }
        Some((a, b))
    }

    /// All edges as `(kind, from, to)`: `contains`, `instance-of`, `relates`.
    pub fn edges(&self, id: NodeId) -> Vec<(&'static str, NodeId)> {
        let n = &self.nodes[id.ix()];
        let mut v: Vec<(&'static str, NodeId)> =
            n.children.iter().map(|&c| ("contains", c)).collect();
        if let Some(p) = n.params.part {
            v.push(("instance-of", p));
        }
        for &l in &n.params.links {
            v.push(("relates", l));
        }
        v
    }

    /// Hash of the whole live graph (paths and own hashes, pre-order). Two graphs with the
    /// same content have the same value — the replay check.
    pub fn content_hash(&self) -> u64 {
        let mut h = 0u64;
        let mut stack = vec![self.root];
        while let Some(id) = stack.pop() {
            let n = &self.nodes[id.ix()];
            h = combine(h, n.own_hash);
            h = combine(h, n.children.len() as u64);
            for &c in n.children.iter().rev() {
                stack.push(c);
            }
        }
        h
    }
}

impl Params {
    pub fn how_tag(&self) -> &'static str {
        self.how.tag()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stems_and_globs() {
        assert_eq!(stem("bolt_12"), "bolt");
        assert_eq!(stem("Cube.001"), "Cube");
        assert_eq!(stem("box7"), "box");
        assert_eq!(stem("table"), "table");
        assert_eq!(stem("42"), "42");
        assert!(glob_match("bolt_*", "bolt_12"));
        assert!(glob_match("b?lt*", "bolt"));
        assert!(!glob_match("bolt_*", "nut_1"));
        assert_eq!(Kind::parse("bodies"), Some(Kind::Body));
        assert_eq!(Kind::parse("uses"), Some(Kind::Use));
        assert_eq!(Kind::parse("parts"), Some(Kind::Part));
    }
}
