//! Incremental derived data: a memoised query layer over the [`Graph`].
//!
//! Three memo tables, each entry valid until something it read changes:
//!
//! | memo | per | reads | gives |
//! |---|---|---|---|
//! | [`Local`] | thing (part/use) | its own params, things in its grid neighbourhood, its supporters' groundedness, the load resting on it, its container's extent | world bounds, mass, COM, supporters, things carried, contact findings |
//! | [`GroupMemo`] | container | its direct things | peer findings (scale, material, pattern gap, symmetry), static extent |
//! | [`Agg`] | every node | its own findings and its children's aggs | deep hash, counts, triangles, mass, COM, bounds, finding tallies, kind tallies, summary line |
//!
//! An edit calls [`Derived::changed`] with the touched node and its old bounds; that marks
//! exactly the entries that may depend on it (see the rules there) and the aggregates on the
//! path to the root. Recomputation is lazy (on the next read) and counted in [`Counters`], so
//! "cost follows consequences" is measured, not claimed.
//!
//! Geometry checks use axis-aligned bounds in the gravity frame (the dominant axis of
//! `up_of(gravity)`); they are exact for axis-aligned boxes and conservative otherwise, and
//! their findings carry `estimated` when a rotated or meshed thing is involved.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use super::hash::combine;
use super::store::{stem, Graph, Kind, NodeId};
use crate::math::{up_of, V3};
use crate::types::{BodyKind, Severity};

/// Geometric rules of the checks (from the world's `rule` node).
#[derive(Clone, Debug)]
pub struct Rules {
    /// Index of the world axis closest to up, and its sign.
    pub up_axis: usize,
    pub up_sign: f64,
    /// Support checks are skipped in zero gravity.
    pub gravity_on: bool,
    /// Up-frame height of the ground (lowest static bottom at build time).
    pub ground: f64,
    /// Gap or overlap tolerated as contact, m.
    pub contact_tol: f64,
    /// Interpenetration reported above this depth, m.
    pub pen_tol: f64,
    /// Reach height above the floor of the thing's place, m.
    pub reach: f64,
    /// Depth of a doorway's clear zone on each side, m.
    pub door_clear: f64,
    /// Grid cell, m.
    pub cell: f64,
}

impl Rules {
    pub fn from_gravity(g: V3) -> Self {
        let up = up_of(g);
        let a = up.abs();
        let axis = if a.z >= a.x && a.z >= a.y {
            2
        } else if a.y >= a.x {
            1
        } else {
            0
        };
        Self {
            up_axis: axis,
            up_sign: if up[axis] < 0.0 { -1.0 } else { 1.0 },
            gravity_on: g.length() > 1e-9,
            ground: 0.0,
            contact_tol: 0.005,
            pen_tol: 0.005,
            reach: 2.1,
            door_clear: 0.9,
            cell: 1.0,
        }
    }

    /// World → up frame (z is up).
    pub fn to_up(&self, v: V3) -> V3 {
        let (a, b) = match self.up_axis {
            0 => (1, 2),
            1 => (2, 0),
            _ => (0, 1),
        };
        V3::new(v[a], v[b] * self.up_sign, v[self.up_axis] * self.up_sign)
    }

    /// Up frame → world.
    pub fn from_up(&self, u: V3) -> V3 {
        let (a, b) = match self.up_axis {
            0 => (1, 2),
            1 => (2, 0),
            _ => (0, 1),
        };
        let mut v = V3::ZERO;
        v[a] = u.x;
        v[b] = u.y * self.up_sign;
        v[self.up_axis] = u.z * self.up_sign;
        v
    }

    fn bounds_up(&self, (lo, hi): (V3, V3)) -> (V3, V3) {
        let (a, b) = (self.to_up(lo), self.to_up(hi));
        (a.min(b), a.max(b))
    }
}

/// A diagnostic of the graph layer: stable code, severity, subject, number and limit, one
/// line, a literal fix when known.
#[derive(Clone, Debug, PartialEq)]
pub struct GFinding {
    pub code: &'static str,
    pub sev: Severity,
    pub subject: NodeId,
    pub other: Option<NodeId>,
    pub value: f64,
    pub limit: f64,
    pub unit: &'static str,
    /// Without the subject's name.
    pub msg: String,
    /// Literal command (without the tool word), e.g. `put a/b on c`.
    pub fix: Option<String>,
    pub estimated: bool,
}

/// Finding codes of this slice (all are documented in `graph_slice1.md` §3).
pub const CODES: [&str; 12] = [
    "FLOATING",
    "UNSUPPORTED",
    "OVERLAP",
    "DUPLICATE",
    "BLOCKED_DOOR",
    "OUTSIDE",
    "UNREACHABLE",
    "TOPPLE",
    "SCALE",
    "MATERIAL",
    "PATTERN_GAP",
    "ASYMMETRY",
];

/// Per-thing memo.
#[derive(Clone, Debug, Default)]
pub struct Local {
    pub valid: bool,
    /// Up-frame bounds.
    pub lo: V3,
    pub hi: V3,
    pub mass: f64,
    pub mass_est: bool,
    /// World COM.
    pub com: V3,
    pub supports: Vec<NodeId>,
    pub carried: Vec<NodeId>,
    pub findings: Vec<GFinding>,
    /// Computed at least once (a later change of `supports` cascades to dependents).
    pub ever: bool,
}

/// Per-container memo.
#[derive(Clone, Debug, Default)]
pub struct GroupMemo {
    pub valid: bool,
    pub findings: Vec<GFinding>,
    /// Up-frame bounds of the container's direct static things (its walls and floor).
    pub extent: Option<(V3, V3)>,
}

/// Per-node aggregate.
#[derive(Clone, Debug, Default)]
pub struct Agg {
    pub valid: bool,
    /// Hash of own params and all descendants (the memo key of everything below).
    pub deep: u64,
    pub things: u64,
    pub uses: u64,
    pub dynamic: u64,
    pub tris: u64,
    pub mass: f64,
    pub mass_est: bool,
    /// Σ mass · COM (world).
    pub mx: V3,
    /// Up-frame bounds of all things below; `None` when there are none.
    pub bounds: Option<(V3, V3)>,
    pub fails: u64,
    pub warns: u64,
    pub codes: BTreeMap<&'static str, u64>,
    /// Things by name stem ("kinds" in summary lines).
    pub stems: BTreeMap<String, u64>,
    /// Distinct part geometries below (exact; the set is bounded by distinct shapes).
    pub parts: u64,
    pub geoms: BTreeSet<u64>,
    /// Unique per computation (summary lines are cached by it).
    pub stamp: u64,
}

/// Recomputation counters (cumulative; diff them around an edit).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counters {
    pub local: u64,
    pub group: u64,
    pub agg: u64,
    /// Memo entries marked stale by edits.
    pub invalidated: u64,
}

impl Counters {
    pub fn total(&self) -> u64 {
        self.local + self.group + self.agg
    }
    pub fn since(&self, before: &Counters) -> Counters {
        Counters {
            local: self.local - before.local,
            group: self.group - before.group,
            agg: self.agg - before.agg,
            invalidated: self.invalidated - before.invalidated,
        }
    }
}

const BIG_CELLS: i64 = 4096;

/// Uniform grid over the up-frame plane.
#[derive(Clone, Debug, Default)]
struct Grid {
    cell: f64,
    cells: HashMap<(i64, i64), Vec<NodeId>>,
    big: Vec<NodeId>,
}

impl Grid {
    fn span(&self, lo: V3, hi: V3) -> (i64, i64, i64, i64) {
        let f = |x: f64| (x / self.cell).floor() as i64;
        (f(lo.x), f(hi.x), f(lo.y), f(hi.y))
    }
    fn insert(&mut self, id: NodeId, lo: V3, hi: V3) {
        let (x0, x1, y0, y1) = self.span(lo, hi);
        if (x1 - x0 + 1) * (y1 - y0 + 1) > BIG_CELLS {
            self.big.push(id);
            return;
        }
        for x in x0..=x1 {
            for y in y0..=y1 {
                self.cells.entry((x, y)).or_default().push(id);
            }
        }
    }
    fn remove(&mut self, id: NodeId, lo: V3, hi: V3) {
        let (x0, x1, y0, y1) = self.span(lo, hi);
        if (x1 - x0 + 1) * (y1 - y0 + 1) > BIG_CELLS {
            self.big.retain(|x| *x != id);
            return;
        }
        for x in x0..=x1 {
            for y in y0..=y1 {
                if let Some(v) = self.cells.get_mut(&(x, y)) {
                    v.retain(|i| *i != id);
                }
            }
        }
    }
    fn query(&self, lo: V3, hi: V3, out: &mut Vec<NodeId>) {
        let (x0, x1, y0, y1) = self.span(lo, hi);
        let n = (x1 - x0 + 1) * (y1 - y0 + 1);
        if n > BIG_CELLS {
            for v in self.cells.values() {
                out.extend_from_slice(v);
            }
        } else {
            for x in x0..=x1 {
                for y in y0..=y1 {
                    if let Some(v) = self.cells.get(&(x, y)) {
                        out.extend_from_slice(v);
                    }
                }
            }
        }
        out.extend_from_slice(&self.big);
        out.sort_unstable();
        out.dedup();
    }
}

/// The memo layer. Holds no reference to the graph; every call takes it.
#[derive(Clone, Debug)]
pub struct Derived {
    pub rules: Rules,
    pub counters: Counters,
    local: Vec<Local>,
    group: Vec<GroupMemo>,
    agg: Vec<Agg>,
    /// Up-frame bounds registered in the grid, per thing.
    reg: Vec<Option<(V3, V3)>>,
    grid: Grid,
    /// thing → things listing it as a supporter.
    dependents: HashMap<NodeId, Vec<NodeId>>,
    grounded: HashMap<NodeId, bool>,
    density: HashMap<String, (f64, bool)>,
    /// Summary lines by aggregate stamp.
    lines: HashMap<NodeId, (u64, String)>,
    /// Nodes whose memo entries were marked stale since the last [`Derived::take_stale`]
    /// (their stale entries still hold the values from before the edit).
    stale_log: Vec<NodeId>,
    /// Things invalidated during a read (a container's extent changed); their ancestors'
    /// aggregates are re-marked after the pass by [`Derived::refresh`].
    redo: Vec<NodeId>,
}

fn overlap1(a0: f64, a1: f64, b0: f64, b1: f64) -> f64 {
    a1.min(b1) - a0.max(b0)
}

/// Whether a node is a thing that takes part in the checks.
pub fn is_thing(g: &Graph, id: NodeId) -> bool {
    let n = g.node(id);
    n.alive && n.kind.is_thing() && !n.library && g.geom(id).is_some()
}

impl Derived {
    /// Builds the memo layer for `g` (nothing is computed until read).
    pub fn new(g: &Graph, rules: Rules) -> Self {
        let mut d = Self {
            grid: Grid {
                cell: rules.cell,
                ..Default::default()
            },
            rules,
            counters: Counters::default(),
            local: Vec::new(),
            group: Vec::new(),
            agg: Vec::new(),
            reg: Vec::new(),
            dependents: HashMap::new(),
            grounded: HashMap::new(),
            density: HashMap::new(),
            lines: HashMap::new(),
            stale_log: Vec::new(),
            redo: Vec::new(),
        };
        d.grow(g);
        let mut ground = f64::INFINITY;
        for i in 0..g.nodes.len() {
            let id = NodeId(i as u32);
            if is_thing(g, id) {
                if let Some(b) = g.thing_bounds(id) {
                    let (lo, hi) = d.rules.bounds_up(b);
                    d.grid.insert(id, lo, hi);
                    d.reg[i] = Some((lo, hi));
                    if g.node(id).params.role != Some(BodyKind::Dynamic) {
                        ground = ground.min(lo.z);
                    }
                }
            }
        }
        d.rules.ground = if ground.is_finite() { ground } else { 0.0 };
        d
    }

    fn grow(&mut self, g: &Graph) {
        let n = g.nodes.len();
        self.local.resize_with(n, Local::default);
        self.group.resize_with(n, GroupMemo::default);
        self.agg.resize_with(n, Agg::default);
        self.reg.resize(n, None);
    }

    /// Up-frame bounds of a thing as registered (current).
    pub fn bounds(&self, id: NodeId) -> Option<(V3, V3)> {
        self.reg.get(id.ix()).copied().flatten()
    }

    fn key(&self, g: &Graph, id: NodeId) -> (u64, u32) {
        let v = g
            .geom(id)
            .map_or(0.0, |ge| ge.volume * g.node(id).params.scale.powi(3));
        ((v * 1e12) as u64, id.0)
    }

    /// Marks what may depend on `id` after an edit (`id` added, removed, moved or changed).
    /// `old` is its registered bounds before the edit (from [`Derived::bounds`]).
    ///
    /// Invalidation rules for a changed thing Y and a neighbour X (X within Y's old or new
    /// bounds widened by the door zone):
    /// X is dynamic (its support/stack/topple may change) · Y is lower than X (Y may
    /// support X) · X is smaller than Y (overlaps are reported by the smaller side) · X
    /// has Y's geometry (duplicates). Then: Y's old supporters and carried things, static
    /// things depending on an invalidated thing (groundedness), the containers of every
    /// invalidated thing (peer findings) and all their ancestors (aggregates).
    pub fn changed(&mut self, g: &Graph, id: NodeId, old: Option<(V3, V3)>) {
        self.grow(g);
        let alive = is_thing(g, id);
        let new = if alive {
            g.thing_bounds(id).map(|b| self.rules.bounds_up(b))
        } else {
            None
        };
        if let Some((lo, hi)) = self.reg[id.ix()].take() {
            self.grid.remove(id, lo, hi);
        }
        if let Some((lo, hi)) = new {
            self.grid.insert(id, lo, hi);
            self.reg[id.ix()] = Some((lo, hi));
        }
        // `stale`: locals to recompute: the thing, neighbours whose pair findings or
        // supports may change, its supporters (load) and what rests on it. Groundedness
        // further up is not closed over here: a recomputed local whose supports changed
        // cascades to its dependents itself (`compute_local`), so only real changes spread.
        let mut stale: Vec<NodeId> = vec![id];
        let w = self.rules.door_clear + self.rules.contact_tol;
        let pad = V3::new(w, w, self.rules.contact_tol);
        let ykey = self.key(g, id);
        let yhash = g.geom(id).map(|x| x.hash);
        let ylo = [old, new]
            .iter()
            .flatten()
            .map(|b| b.0.z)
            .fold(f64::INFINITY, f64::min);
        let mut near = Vec::new();
        for b in [old, new].into_iter().flatten() {
            self.grid.query(b.0 - pad, b.1 + pad, &mut near);
        }
        near.sort_unstable();
        near.dedup();
        for x in near {
            if x == id {
                continue;
            }
            let n = g.node(x);
            let Some((xlo, xhi)) = self.reg[x.ix()] else {
                continue;
            };
            // The grid is 2-D (columns). Outside the padded box only a thing whose finding
            // names what is below or beside it (FLOATING, UNSUPPORTED) can depend on Y.
            let touches = [old, new].into_iter().flatten().any(|(a, b)| {
                let (a, b) = (a - pad, b + pad);
                overlap1(a.x, b.x, xlo.x, xhi.x) >= 0.0
                    && overlap1(a.y, b.y, xlo.y, xhi.y) >= 0.0
                    && overlap1(a.z, b.z, xlo.z, xhi.z) >= 0.0
            });
            if !touches {
                if self.local[x.ix()]
                    .findings
                    .iter()
                    .any(|f| f.code == "FLOATING" || f.code == "UNSUPPORTED")
                {
                    stale.push(x);
                }
                continue;
            }
            let dynamic = n.params.role == Some(BodyKind::Dynamic);
            let above = ylo < xlo.z - 1e-6;
            if dynamic
                || above
                || self.key(g, x) < ykey
                || (yhash.is_some() && g.geom(x).map(|h| h.hash) == yhash)
            {
                stale.push(x);
            }
        }
        let l = &self.local[id.ix()];
        stale.extend(l.supports.iter().copied());
        stale.extend(l.carried.iter().copied());
        if let Some(dep) = self.dependents.get(&id) {
            stale.extend(dep.iter().copied());
        }
        // Loads flow down from dynamic things to their supporters.
        let mut seen: HashSet<NodeId> = HashSet::new();
        let mut k = 0;
        while k < stale.len() {
            let x = stale[k];
            k += 1;
            if !seen.insert(x) {
                continue;
            }
            if g.node(x).alive && g.node(x).params.role == Some(BodyKind::Dynamic) {
                stale.extend(self.local[x.ix()].supports.iter().copied());
            }
        }
        let mut containers: HashSet<NodeId> = HashSet::new();
        self.stale_log.extend(seen.iter().copied());
        for &x in &seen {
            if self.local[x.ix()].valid {
                self.counters.invalidated += 1;
            }
            self.local[x.ix()].valid = false;
            self.grounded.remove(&x);
            if let Some(p) = g.node(x).parent {
                containers.insert(p);
            }
            if x == id {
                for a in g.ancestors(x) {
                    containers.insert(a);
                }
            }
        }
        let mut aggs: HashSet<NodeId> = HashSet::new();
        self.stale_log.extend(containers.iter().copied());
        for &c in &containers {
            if self.group[c.ix()].valid {
                self.counters.invalidated += 1;
            }
            self.group[c.ix()].valid = false;
        }
        for &x in seen.iter().chain(containers.iter()) {
            aggs.insert(x);
            for a in g.ancestors(x) {
                if !aggs.insert(a) {
                    // Ancestors above were inserted already by an earlier path.
                }
            }
        }
        for a in aggs {
            if self.agg[a.ix()].valid {
                self.counters.invalidated += 1;
            }
            self.agg[a.ix()].valid = false;
        }
        // The node's own params may have changed without a geometry change.
        self.agg[id.ix()].valid = false;
    }

    /// Marks a container's peer findings and the aggregates up to the root (a child was
    /// added, removed or renamed).
    pub fn changed_container(&mut self, g: &Graph, id: NodeId) {
        self.grow(g);
        self.group[id.ix()].valid = false;
        self.agg[id.ix()].valid = false;
        for a in g.ancestors(id) {
            self.agg[a.ix()].valid = false;
        }
    }

    fn density(&mut self, g: &Graph, id: NodeId) -> (f64, bool) {
        let n = g.node(id);
        let key = n
            .params
            .material
            .clone()
            .unwrap_or_else(|| format!("@{}", stem(&n.name)));
        if let Some(v) = self.density.get(&key) {
            return *v;
        }
        let m = crate::world::materials::lookup(n.params.material.as_deref(), &n.name);
        let est = !matches!(m.how, crate::types::Provenance::Exact);
        self.density.insert(key, (m.density, est));
        (m.density, est)
    }

    /// Drains the log of nodes marked stale (for consequence diffs).
    pub fn take_stale(&mut self) -> Vec<NodeId> {
        let mut v = std::mem::take(&mut self.stale_log);
        v.sort_unstable();
        v.dedup();
        v
    }

    /// Findings as last computed for a node, without recomputing (stale values after an
    /// edit — the "before" side of a consequence diff).
    pub fn peek_findings(&self, g: &Graph, id: NodeId) -> Vec<GFinding> {
        let mut v: Vec<GFinding> = self
            .local
            .get(id.ix())
            .map(|l| l.findings.clone())
            .unwrap_or_default();
        if let Some(p) = g.node(id).parent {
            if let Some(m) = self.group.get(p.ix()) {
                v.extend(m.findings.iter().filter(|f| f.subject == id).cloned());
            }
        }
        if let Some(m) = self.group.get(id.ix()) {
            v.extend(m.findings.iter().filter(|f| f.subject == id).cloned());
        }
        v
    }

    /// Things near a node (its grid neighbourhood, door zone included).
    pub fn near(&self, id: NodeId) -> Vec<NodeId> {
        let mut v = Vec::new();
        if let Some((lo, hi)) = self.bounds(id) {
            let w = self.rules.door_clear;
            self.grid
                .query(lo - V3::new(w, w, 0.01), hi + V3::new(w, w, 0.01), &mut v);
        }
        v
    }

    /// Things whose registered bounds intersect a box (up frame).
    pub fn in_box(&self, lo: V3, hi: V3) -> Vec<NodeId> {
        let mut v = Vec::new();
        self.grid.query(lo, hi, &mut v);
        v.retain(|&x| {
            self.reg[x.ix()].is_some_and(|(a, b)| {
                overlap1(lo.x, hi.x, a.x, b.x) > 0.0
                    && overlap1(lo.y, hi.y, a.y, b.y) > 0.0
                    && overlap1(lo.z, hi.z, a.z, b.z) > 0.0
            })
        });
        v
    }

    /// The per-thing memo, computed if stale.
    pub fn local(&mut self, g: &Graph, id: NodeId) -> &Local {
        self.grow(g);
        if !self.local[id.ix()].valid {
            self.compute_local(g, id);
        }
        &self.local[id.ix()]
    }

    fn base_local(&mut self, g: &Graph, id: NodeId) -> Local {
        let n = g.node(id);
        let (lo, hi) = self.reg[id.ix()].unwrap_or((V3::ZERO, V3::ZERO));
        let ge = g.geom(id);
        let (mass, mass_est, com) = match ge {
            Some(ge) => {
                let s = n.params.scale;
                let com = n.params.pose.transform_point(ge.com * s);
                match n.params.mass {
                    Some(m) => (
                        m,
                        matches!(n.params.how, crate::types::Provenance::Estimated { .. }),
                        com,
                    ),
                    None => {
                        let ge = std::sync::Arc::clone(ge);
                        let (rho, est) = self.density(g, id);
                        (rho * ge.volume * s.powi(3), est || !ge.exact, com)
                    }
                }
            }
            None => (0.0, false, V3::ZERO),
        };
        Local {
            valid: true,
            lo,
            hi,
            mass,
            mass_est,
            com,
            ..Default::default()
        }
    }

    fn on_ground(&self, lo: V3) -> bool {
        lo.z <= self.rules.ground + self.rules.contact_tol
    }

    /// Whether a thing is held up to the ground through a chain of supports.
    pub fn grounded(&mut self, g: &Graph, id: NodeId) -> bool {
        if let Some(&b) = self.grounded.get(&id) {
            return b;
        }
        let sup = self.local(g, id).supports.clone();
        let lo = self.local[id.ix()].lo;
        let b = self.on_ground(lo) || sup.iter().any(|&s| self.grounded(g, s));
        self.grounded.insert(id, b);
        b
    }

    fn compute_local(&mut self, g: &Graph, id: NodeId) {
        self.counters.local += 1;
        let mut l = self.base_local(g, id);
        let old_ever = self.local[id.ix()].ever;
        let old_ground = self.on_ground(self.local[id.ix()].lo);
        let mut old_sup = std::mem::take(&mut self.local[id.ix()].supports);
        // Old supporters no longer list us.
        for s in &old_sup {
            if let Some(v) = self.dependents.get_mut(s) {
                v.retain(|x| *x != id);
            }
        }
        l.ever = true;
        if !is_thing(g, id) {
            self.local[id.ix()] = l;
            if old_ever && !old_sup.is_empty() {
                self.cascade(g, id);
            }
            return;
        }
        let r = self.rules.clone();
        let n = g.node(id);
        let dynamic = n.params.role == Some(BodyKind::Dynamic);
        let est_self = g.geom(id).is_some_and(|x| x.mesh.is_some())
            || n.params.pose.rotation.w.abs() < 0.999_999;
        let (lo, hi) = (l.lo, l.hi);
        let w = r.door_clear;
        let mut near = Vec::new();
        self.grid.query(
            lo - V3::new(w, w, r.contact_tol),
            hi + V3::new(w, w, r.contact_tol),
            &mut near,
        );
        let my_key = self.key(g, id);
        let my_hash = g.geom(id).map(|x| x.hash);
        let mut findings = Vec::new();
        for &x in &near {
            if x == id || !is_thing(g, x) {
                continue;
            }
            let Some((xlo, xhi)) = self.reg[x.ix()] else {
                continue;
            };
            let ox = overlap1(lo.x, hi.x, xlo.x, xhi.x);
            let oy = overlap1(lo.y, hi.y, xlo.y, xhi.y);
            let oz = overlap1(lo.z, hi.z, xlo.z, xhi.z);
            let xn = g.node(x);
            let xdyn = xn.params.role == Some(BodyKind::Dynamic);
            // Doorway zones (a thing whose stem is `door` or `doorway`).
            if matches!(stem(&xn.name), "door" | "doorway") && x != id {
                let (zlo, zhi) = door_zone(xlo, xhi, w);
                let zx = overlap1(lo.x, hi.x, zlo.x, zhi.x);
                let zy = overlap1(lo.y, hi.y, zlo.y, zhi.y);
                let zz = overlap1(lo.z, hi.z, xlo.z + 0.02, xhi.z);
                if zx > 0.01 && zy > 0.01 && zz > 0.01 && ox.min(oy) < 0.01 {
                    let (d, mv) = push_out(lo, hi, zlo, zhi);
                    let mv = r.from_up(mv);
                    // Prefer a free spot in its own place (the engine searches it); a bare
                    // push out of the zone can land on something else.
                    let fix = match self.place_extent(g, id) {
                        Some((_, _, place)) => format!("put {} in {}", g.path(id), g.path(place)),
                        None => format!("move {} by {}", g.path(id), vtxt(mv)),
                    };
                    findings.push(GFinding {
                        code: "BLOCKED_DOOR",
                        sev: Severity::Fail,
                        subject: id,
                        other: Some(x),
                        value: d,
                        limit: 0.0,
                        unit: "m",
                        msg: format!("in the clear zone of {} by {} m", g.path(x), f2(d)),
                        fix: Some(fix),
                        estimated: true,
                    });
                }
            }
            if ox <= 0.0 && oy <= 0.0 && oz <= 0.0 {
                // Corners only; not in contact.
            }
            let planar = ox > 0.001 && oy > 0.001;
            // Duplicate: same geometry, same pose.
            if my_hash.is_some()
                && g.geom(x).map(|h| h.hash) == my_hash
                && (g.node(x).params.pose.translation - n.params.pose.translation).length() < 0.001
                && g.node(x)
                    .params
                    .pose
                    .rotation
                    .angle_between(n.params.pose.rotation)
                    < 0.01
                && (g.node(x).params.scale - n.params.scale).abs() < 1e-6
            {
                if x < id {
                    findings.push(GFinding {
                        code: "DUPLICATE",
                        sev: Severity::Fail,
                        subject: id,
                        other: Some(x),
                        value: 0.0,
                        limit: 0.001,
                        unit: "m",
                        msg: format!("same shape and pose as {}", g.path(x)),
                        fix: Some(format!("drop {}", g.path(id))),
                        estimated: false,
                    });
                }
                continue;
            }
            // Supporters: below with contact (any thing for dynamic X; static X also
            // counts attachment to a lower-starting static thing).
            let lower = xlo.z < lo.z - 1e-6;
            let top_contact = (xhi.z - lo.z).abs() <= r.contact_tol
                || (xhi.z > lo.z && xhi.z - lo.z <= r.pen_tol && planar);
            let side = !dynamic
                && !xdyn
                && lower
                && ox >= -r.contact_tol
                && oy >= -r.contact_tol
                && oz > 0.0
                && (ox.min(oy) <= r.contact_tol);
            if (lower && planar && top_contact) || side {
                l.supports.push(x);
            }
            // Carried: dynamic things resting on top.
            if xdyn
                && xlo.z > lo.z + 1e-6
                && planar
                && (xlo.z - hi.z).abs() <= r.pen_tol.max(r.contact_tol)
            {
                l.carried.push(x);
            }
            // Interpenetration, reported by the smaller side.
            let depth = ox.min(oy).min(oz);
            if depth > r.pen_tol && my_key < self.key(g, x) {
                let (d, mv) = push_out(lo, hi, xlo, xhi);
                let mv = r.from_up(mv);
                findings.push(GFinding {
                    code: "OVERLAP",
                    sev: Severity::Fail,
                    subject: id,
                    other: Some(x),
                    value: depth,
                    limit: r.pen_tol,
                    unit: "m",
                    msg: format!("{} m into {}", f2(depth.max(d.min(depth))), g.path(x)),
                    fix: Some(format!("move {} by {}", g.path(id), vtxt(mv))),
                    estimated: est_self || g.geom(x).is_some_and(|x| x.mesh.is_some()),
                });
            }
        }
        for &s in &l.supports {
            self.dependents.entry(s).or_default().push(id);
        }
        if r.gravity_on {
            let on_ground = self.on_ground(lo);
            if dynamic && !on_ground && l.supports.is_empty() {
                let (below, gap) = self.below(g, id, lo, hi);
                let fix = match below {
                    Some(b) => format!("put {} on {}", g.path(id), g.path(b)),
                    None => format!(
                        "move {} by {}",
                        g.path(id),
                        vtxt(r.from_up(V3::new(0.0, 0.0, -gap)))
                    ),
                };
                findings.push(GFinding {
                    code: "FLOATING",
                    sev: Severity::Fail,
                    subject: id,
                    other: below,
                    value: gap,
                    limit: r.contact_tol,
                    unit: "m",
                    msg: format!(
                        "{} m above {}",
                        f2(gap),
                        below.map_or("the ground".to_string(), |b| g.path(b))
                    ),
                    fix: Some(fix),
                    estimated: false,
                });
            }
            if !dynamic && !on_ground {
                let sup = l.supports.clone();
                // Store first so `grounded` of supporters can read us without recursion.
                self.local[id.ix()] = l.clone();
                let held = sup.iter().any(|&s| self.grounded(g, s));
                if !held {
                    let (below, gap) = self.below(g, id, lo, hi);
                    // Fix: rest on what is just below, else re-attach to the nearest
                    // static thing beside it that starts lower.
                    let fix = match below {
                        Some(b) if gap <= 0.3 => {
                            Some(format!("put {} on {}", g.path(id), g.path(b)))
                        }
                        _ => self
                            .beside(g, id, lo, hi)
                            .map(|mv| format!("move {} by {}", g.path(id), vtxt(r.from_up(mv))))
                            .or_else(|| {
                                below.map(|b| format!("put {} on {}", g.path(id), g.path(b)))
                            }),
                    };
                    findings.push(GFinding {
                        code: "UNSUPPORTED",
                        sev: Severity::Fail,
                        subject: id,
                        other: below,
                        value: gap,
                        limit: r.contact_tol,
                        unit: "m",
                        msg: format!(
                            "static, held by nothing that reaches the ground ({} m above {})",
                            f2(gap),
                            below.map_or("the ground".to_string(), |b| g.path(b))
                        ),
                        fix,
                        estimated: false,
                    });
                }
            }
            if dynamic && !l.supports.is_empty() {
                // Support rectangle and the COM of everything resting on this thing.
                let mut rlo = V3::splat(f64::INFINITY);
                let mut rhi = V3::splat(f64::NEG_INFINITY);
                for &s in &l.supports {
                    if let Some((slo, shi)) = self.reg[s.ix()] {
                        rlo = rlo.min(lo.max(slo));
                        rhi = rhi.max(hi.min(shi));
                    }
                }
                self.local[id.ix()] = l.clone();
                let (m, mx) = self.load(g, id, 0);
                if m > 0.0 {
                    let c = r.to_up(mx / m);
                    let dx = if c.x < rlo.x {
                        c.x - rlo.x
                    } else if c.x > rhi.x {
                        c.x - rhi.x
                    } else {
                        0.0
                    };
                    let dy = if c.y < rlo.y {
                        c.y - rlo.y
                    } else if c.y > rhi.y {
                        c.y - rhi.y
                    } else {
                        0.0
                    };
                    let out = (dx * dx + dy * dy).sqrt();
                    if out > 0.001 {
                        let mid = (rlo + rhi) * 0.5;
                        let mv = r.from_up(V3::new(mid.x - c.x, mid.y - c.y, 0.0));
                        findings.push(GFinding {
                            code: "TOPPLE",
                            sev: Severity::Fail,
                            subject: id,
                            other: l.supports.first().copied(),
                            value: out,
                            limit: 0.0,
                            unit: "m",
                            msg: format!(
                                "COM of it and its load is {} m outside its support",
                                f2(out)
                            ),
                            fix: Some(format!("move {} by {}", g.path(id), vtxt(mv))),
                            estimated: true,
                        });
                    }
                }
            }
            // Place-relative checks: outside its room, out of reach.
            if dynamic {
                if let Some((plo, phi, place)) = self.place_extent(g, id) {
                    let c = (lo + hi) * 0.5;
                    let m = 0.05;
                    if c.x < plo.x - m || c.x > phi.x + m || c.y < plo.y - m || c.y > phi.y + m {
                        let d = (plo.x - c.x)
                            .max(c.x - phi.x)
                            .max(plo.y - c.y)
                            .max(c.y - phi.y);
                        findings.push(GFinding {
                            code: "OUTSIDE",
                            sev: Severity::Warn,
                            subject: id,
                            other: Some(place),
                            value: d,
                            limit: m,
                            unit: "m",
                            msg: format!("{} m outside {}", f2(d), g.path(place)),
                            fix: Some(format!("put {} in {}", g.path(id), g.path(place))),
                            estimated: true,
                        });
                    }
                }
                if let Some((flo, _, place)) = self.floor_extent(g, id) {
                    let h = lo.z - flo.z;
                    // The fix returns it to its own place (nearest container with an extent).
                    let home = self.place_extent(g, id).map_or(place, |p| p.2);
                    if h > r.reach {
                        findings.push(GFinding {
                            code: "UNREACHABLE",
                            sev: Severity::Warn,
                            subject: id,
                            other: Some(place),
                            value: h,
                            limit: r.reach,
                            unit: "m",
                            msg: format!(
                                "base {} m above the floor of {} (reach {} m)",
                                f2(h),
                                g.path(place),
                                f2(r.reach)
                            ),
                            fix: Some(format!("put {} in {}", g.path(id), g.path(home))),
                            estimated: true,
                        });
                    }
                }
            }
        }
        l.findings = findings;
        l.valid = true;
        let mut new_sup = l.supports.clone();
        let new_ground = self.on_ground(l.lo);
        self.local[id.ix()] = l;
        old_sup.sort_unstable();
        new_sup.sort_unstable();
        if old_ever && (old_sup != new_sup || old_ground != new_ground) {
            self.cascade(g, id);
        }
    }

    /// `id`'s supports changed: everything resting on it, transitively, may have changed
    /// groundedness. Clears their cached groundedness and recomputes their locals (a redo
    /// pass of [`Derived::refresh`] picks them up when the current pass already went by).
    fn cascade(&mut self, g: &Graph, id: NodeId) {
        let mut st = vec![id];
        let mut seen: HashSet<NodeId> = HashSet::new();
        while let Some(x) = st.pop() {
            if !seen.insert(x) {
                continue;
            }
            self.grounded.remove(&x);
            if x != id && self.local[x.ix()].valid {
                self.local[x.ix()].valid = false;
                self.agg[x.ix()].valid = false;
                self.counters.invalidated += 1;
                self.stale_log.push(x);
                self.redo.push(x);
            }
            if let Some(dep) = self.dependents.get(&x) {
                st.extend(dep.iter().copied().filter(|&d| g.node(d).alive));
            }
        }
    }

    /// The smallest planar move (≤ 0.3 m) that brings a static thing into side contact
    /// with a static neighbour that starts lower.
    fn beside(&self, g: &Graph, id: NodeId, lo: V3, hi: V3) -> Option<V3> {
        let mut near = Vec::new();
        self.grid.query(
            lo - V3::new(0.3, 0.3, 0.0),
            hi + V3::new(0.3, 0.3, 0.0),
            &mut near,
        );
        let mut best: Option<(f64, V3)> = None;
        for x in near {
            if x == id || !is_thing(g, x) || g.node(x).params.role == Some(BodyKind::Dynamic) {
                continue;
            }
            let Some((xlo, xhi)) = self.reg[x.ix()] else {
                continue;
            };
            if xlo.z >= lo.z - 1e-6 || overlap1(lo.z, hi.z, xlo.z, xhi.z) <= 0.0 {
                continue;
            }
            let ox = overlap1(lo.x, hi.x, xlo.x, xhi.x);
            let oy = overlap1(lo.y, hi.y, xlo.y, xhi.y);
            let mv = if oy > 0.0 && ox < 0.0 {
                if xhi.x <= lo.x {
                    V3::new(xhi.x - lo.x, 0.0, 0.0)
                } else {
                    V3::new(xlo.x - hi.x, 0.0, 0.0)
                }
            } else if ox > 0.0 && oy < 0.0 {
                if xhi.y <= lo.y {
                    V3::new(0.0, xhi.y - lo.y, 0.0)
                } else {
                    V3::new(0.0, xlo.y - hi.y, 0.0)
                }
            } else {
                continue;
            };
            let d = mv.length();
            if d <= 0.3 && best.is_none_or(|b| d < b.0) {
                best = Some((d, mv));
            }
        }
        best.map(|b| b.1)
    }

    /// Highest thing below `id` within its footprint, and the gap to it (or to the ground).
    fn below(&self, g: &Graph, id: NodeId, lo: V3, hi: V3) -> (Option<NodeId>, f64) {
        let mut near = Vec::new();
        self.grid.query(lo, hi, &mut near);
        let mut best: Option<(f64, NodeId)> = None;
        for x in near {
            if x == id || !is_thing(g, x) {
                continue;
            }
            let Some((xlo, xhi)) = self.reg[x.ix()] else {
                continue;
            };
            if overlap1(lo.x, hi.x, xlo.x, xhi.x) > 0.001
                && overlap1(lo.y, hi.y, xlo.y, xhi.y) > 0.001
                && xhi.z <= lo.z + self.rules.pen_tol
                && best.is_none_or(|(z, _)| xhi.z > z)
            {
                best = Some((xhi.z, x));
            }
        }
        match best {
            Some((z, x)) => (Some(x), lo.z - z),
            None => (None, lo.z - self.rules.ground),
        }
    }

    /// Mass and Σ m·COM of a thing and everything resting on it (split between supporters).
    fn load(&mut self, g: &Graph, id: NodeId, depth: usize) -> (f64, V3) {
        let l = self.local(g, id).clone();
        let mut m = l.mass;
        let mut mx = l.com * l.mass;
        if depth < 64 {
            for c in l.carried {
                let ns = self.local(g, c).supports.len().max(1) as f64;
                let (cm, cmx) = self.load(g, c, depth + 1);
                m += cm / ns;
                mx += cmx / ns;
            }
        }
        (m, mx)
    }

    /// The nearest container above `id` that has static things (its room), with their
    /// up-frame extent.
    fn place_extent(&mut self, g: &Graph, id: NodeId) -> Option<(V3, V3, NodeId)> {
        for a in g.ancestors(id) {
            if a == g.root {
                return None;
            }
            if let Some((lo, hi)) = self.group_memo(g, a).extent {
                return Some((lo, hi, a));
            }
        }
        None
    }

    /// The ancestor (below the root) whose static extent has the largest footprint — the
    /// floor of the thing's hall, flat or storey — with its extent.
    fn floor_extent(&mut self, g: &Graph, id: NodeId) -> Option<(V3, V3, NodeId)> {
        let mut best: Option<(f64, V3, V3, NodeId)> = None;
        for a in g.ancestors(id) {
            if a == g.root {
                break;
            }
            if let Some((lo, hi)) = self.group_memo(g, a).extent {
                let area = (hi.x - lo.x) * (hi.y - lo.y);
                if best.is_none_or(|b| area > b.0) {
                    best = Some((area, lo, hi, a));
                }
            }
        }
        best.map(|b| (b.1, b.2, b.3))
    }

    /// The per-container memo, computed if stale.
    pub fn group_memo(&mut self, g: &Graph, id: NodeId) -> &GroupMemo {
        self.grow(g);
        if !self.group[id.ix()].valid {
            self.compute_group(g, id);
        }
        &self.group[id.ix()]
    }

    fn compute_group(&mut self, g: &Graph, id: NodeId) {
        self.counters.group += 1;
        let kids: Vec<NodeId> = g
            .node(id)
            .children
            .iter()
            .copied()
            .filter(|&c| is_thing(g, c))
            .collect();
        let mut extent: Option<(V3, V3)> = None;
        for &c in &kids {
            if g.node(c).params.role != Some(BodyKind::Dynamic) {
                if let Some((lo, hi)) = self.reg[c.ix()] {
                    extent = Some(match extent {
                        None => (lo, hi),
                        Some((a, b)) => (a.min(lo), b.max(hi)),
                    });
                }
            }
        }
        let old_extent = self.group[id.ix()].extent;
        let mut f = Vec::new();
        let mut by_stem: BTreeMap<&str, Vec<NodeId>> = BTreeMap::new();
        for &c in &kids {
            by_stem.entry(stem(&g.node(c).name)).or_default().push(c);
        }
        let r = self.rules.clone();
        for (st, v) in &by_stem {
            if v.len() >= 4 {
                peers_scale_material(g, &r, v, &mut f);
                self.pattern_gaps(g, id, st, v, &mut f);
            }
        }
        symmetry(g, &r, &kids, &mut f);
        if old_extent != extent {
            // Rooms changed shape: their dynamic things re-check place-relative findings.
            if old_extent.is_some() {
                for c in g.descendants(id) {
                    if g.node(c).params.role == Some(BodyKind::Dynamic) && self.local[c.ix()].valid
                    {
                        self.local[c.ix()].valid = false;
                        self.agg[c.ix()].valid = false;
                        self.counters.invalidated += 1;
                        self.stale_log.push(c);
                        self.redo.push(c);
                    }
                }
            }
        }
        self.group[id.ix()] = GroupMemo {
            valid: true,
            findings: f,
            extent,
        };
    }

    fn pattern_gaps(
        &self,
        g: &Graph,
        parent: NodeId,
        st: &str,
        v: &[NodeId],
        out: &mut Vec<GFinding>,
    ) {
        // Same geometry only.
        let h0 = g.geom(v[0]).map(|x| x.hash);
        if v.iter().any(|&x| g.geom(x).map(|y| y.hash) != h0) {
            return;
        }
        let pos: Vec<(NodeId, V3)> = v
            .iter()
            .map(|&x| (x, self.rules.to_up(g.node(x).params.pose.translation)))
            .collect();
        for ax in 0..3 {
            let (o1, o2) = match ax {
                0 => (1, 2),
                1 => (0, 2),
                _ => (0, 1),
            };
            let mut rows: BTreeMap<(i64, i64), Vec<(f64, NodeId)>> = BTreeMap::new();
            for (x, p) in &pos {
                rows.entry((
                    (p[o1] * 100.0).round() as i64,
                    (p[o2] * 100.0).round() as i64,
                ))
                .or_default()
                .push((p[ax], *x));
            }
            for row in rows.values_mut() {
                if row.len() < 3 {
                    continue;
                }
                row.sort_by(|a, b| a.0.total_cmp(&b.0));
                let mut d: Vec<f64> = row.windows(2).map(|w| w[1].0 - w[0].0).collect();
                let diffs = d.clone();
                d.sort_by(f64::total_cmp);
                let s = d[d.len() / 2];
                if s < 0.01 {
                    continue;
                }
                for (k, &dk) in diffs.iter().enumerate() {
                    if dk > 1.8 * s && dk < 2.2 * s {
                        let a = row[k].1;
                        let b = row[k + 1].1;
                        let pa = g.node(a).params.pose.translation;
                        let pb = g.node(b).params.pose.translation;
                        let at = (pa + pb) * 0.5;
                        let name = missing_name(g, parent, st, a, b);
                        out.push(GFinding {
                            code: "PATTERN_GAP",
                            sev: Severity::Warn,
                            subject: parent,
                            other: Some(a),
                            value: dk,
                            limit: s,
                            unit: "m",
                            msg: format!(
                                "{st} row spaced {} m has a {} m gap between {} and {}",
                                f2(s),
                                f2(dk),
                                g.node(a).name,
                                g.node(b).name
                            ),
                            fix: Some(format!(
                                "make {} like {} at {}",
                                join(&g.path(parent), &name),
                                g.path(a),
                                vtxt(at)
                            )),
                            estimated: false,
                        });
                    }
                }
            }
        }
    }

    /// Findings owned by a node (things: contact findings and peer findings about it;
    /// containers: findings about the container).
    pub fn findings_of(&mut self, g: &Graph, id: NodeId) -> Vec<GFinding> {
        let mut v = Vec::new();
        if is_thing(g, id) {
            v.extend(self.local(g, id).findings.iter().cloned());
        }
        if let Some(p) = g.node(id).parent {
            if g.node(id).kind.is_thing() {
                v.extend(
                    self.group_memo(g, p)
                        .findings
                        .iter()
                        .filter(|f| f.subject == id)
                        .cloned(),
                );
            }
        }
        if g.node(id).kind.is_container() {
            v.extend(
                self.group_memo(g, id)
                    .findings
                    .iter()
                    .filter(|f| f.subject == id)
                    .cloned(),
            );
        }
        v
    }

    /// The aggregate of a node, computed if stale (children first).
    pub fn agg(&mut self, g: &Graph, id: NodeId) -> &Agg {
        self.grow(g);
        if !self.agg[id.ix()].valid {
            // Iterative post-order over stale entries (deep trees must not overflow).
            let mut stack = vec![(id, false)];
            while let Some((x, done)) = stack.pop() {
                if self.agg[x.ix()].valid {
                    continue;
                }
                if done {
                    self.compute_agg(g, x);
                } else {
                    stack.push((x, true));
                    for &c in &g.node(x).children {
                        if !self.agg[c.ix()].valid {
                            stack.push((c, false));
                        }
                    }
                }
            }
        }
        &self.agg[id.ix()]
    }

    fn compute_agg(&mut self, g: &Graph, id: NodeId) {
        self.counters.agg += 1;
        let n = g.node(id);
        let mut a = Agg {
            valid: true,
            stamp: self.counters.agg,
            deep: n.own_hash,
            ..Default::default()
        };
        if is_thing(g, id) {
            let l = self.local(g, id).clone();
            a.things = 1;
            a.uses = u64::from(n.kind == Kind::Use);
            a.dynamic = u64::from(n.params.role == Some(BodyKind::Dynamic));
            a.tris = g.geom(id).map_or(0, |x| x.tris);
            a.mass = l.mass;
            a.mass_est = l.mass_est;
            a.mx = l.com * l.mass;
            a.bounds = Some((l.lo, l.hi));
            *a.stems.entry(stem(&n.name).to_string()).or_default() += 1;
            if let Some(h) = g.geom(id).map(|x| x.hash) {
                a.geoms.insert(h);
            }
        }
        for f in self.findings_of(g, id) {
            match f.sev {
                Severity::Fail => a.fails += 1,
                Severity::Warn => a.warns += 1,
                Severity::Pass => {}
            }
            *a.codes.entry(f.code).or_default() += 1;
        }
        let kids = n.children.clone();
        for c in kids {
            let ca = self.agg[c.ix()].clone();
            a.deep = combine(a.deep, ca.deep);
            a.things += ca.things;
            a.uses += ca.uses;
            a.dynamic += ca.dynamic;
            a.tris += ca.tris;
            a.mass += ca.mass;
            a.mass_est |= ca.mass_est;
            a.mx += ca.mx;
            a.fails += ca.fails;
            a.warns += ca.warns;
            for (k, v) in &ca.codes {
                *a.codes.entry(k).or_default() += v;
            }
            for (k, v) in &ca.stems {
                *a.stems.entry(k.clone()).or_default() += v;
            }
            a.bounds = match (a.bounds, ca.bounds) {
                (None, b) | (b, None) => b,
                (Some((l1, h1)), Some((l2, h2))) => Some((l1.min(l2), h1.max(h2))),
            };
            a.geoms.extend(ca.geoms.iter().copied());
        }
        a.parts = a.geoms.len() as u64;
        self.agg[id.ix()] = a;
    }

    /// The memoised summary line of a node (without salience marks), cached until its
    /// aggregate is recomputed.
    pub fn line(&mut self, g: &Graph, id: NodeId) -> String {
        let stamp = self.agg(g, id).stamp;
        if let Some((h, s)) = self.lines.get(&id) {
            if *h == stamp {
                return s.clone();
            }
        }
        let s = self.make_line(g, id);
        self.lines.insert(id, (stamp, s.clone()));
        s
    }

    fn make_line(&mut self, g: &Graph, id: NodeId) -> String {
        let a = self.agg(g, id).clone();
        let n = g.node(id);
        let name = if id == g.root {
            g.title.clone()
        } else {
            n.name.clone()
        };
        let mut s = name;
        if is_thing(g, id) {
            s.push(' ');
            match n.params.part {
                Some(p) => s.push_str(&format!("use of {}", g.node(p).name)),
                None => s.push_str(n.kind.word()),
            }
            if let Some(m) = &n.params.material {
                s.push(' ');
                s.push_str(m);
            }
            if n.params.role == Some(BodyKind::Static) {
                s.push_str(" static");
            }
            s.push_str(&format!(" {}kg", mass_txt(a.mass, a.mass_est)));
            let sup = self.local(g, id).supports.clone();
            if let Some(&f) = sup.first() {
                s.push_str(&format!(" on {}", g.node(f).name));
                if sup.len() > 1 {
                    s.push_str(&format!(" +{}", sup.len() - 1));
                }
            }
        } else {
            s.push(' ');
            s.push_str(n.kind.word());
            if a.things > 0 {
                s.push_str(&format!(" {} obj", a.things));
                s.push_str(&stems_txt(&a.stems, 3));
                if a.uses > 0 {
                    s.push_str(&format!(" {} uses of {} parts", a.uses, a.parts));
                }
                s.push_str(&format!(" {}kg", mass_txt(a.mass, a.mass_est)));
                if a.dynamic > 0 && a.dynamic < a.things {
                    s.push_str(&format!(" dyn {}", a.dynamic));
                }
            } else if !n.children.is_empty() {
                s.push_str(&format!(" {} nodes", n.children.len()));
            }
            for (k, v) in &n.params.text {
                if k.starts_with('_') {
                    continue;
                }
                s.push_str(&format!(" {k}={v}"));
            }
        }
        if a.fails + a.warns > 0 {
            s.push_str(&format!(" {}", tally(&a)));
        }
        s
    }

    /// Recomputes everything stale under `id` (used after edits so counters are exact and
    /// replies read only fresh values).
    pub fn refresh(&mut self, g: &Graph, id: NodeId) {
        for _ in 0..8 {
            let _ = self.agg(g, id);
            let redo = std::mem::take(&mut self.redo);
            if redo.is_empty() {
                return;
            }
            for c in redo {
                self.agg[c.ix()].valid = false;
                for a in g.ancestors(c) {
                    self.agg[a.ix()].valid = false;
                }
            }
        }
    }

    /// All findings in a subtree (owner order: pre-order), for selectors and FAIL lines.
    /// Uses tallies to skip clean subtrees.
    pub fn findings_under(&mut self, g: &Graph, id: NodeId, out: &mut Vec<GFinding>) {
        let a = self.agg(g, id).clone();
        if a.fails + a.warns == 0 {
            return;
        }
        out.extend(self.findings_of(g, id));
        for c in g.node(id).children.clone() {
            self.findings_under(g, c, out);
        }
    }
}

fn door_zone(lo: V3, hi: V3, w: f64) -> (V3, V3) {
    // The clear zone extends along the door's thin horizontal axis on both sides.
    let d = hi - lo;
    if d.x < d.y {
        (
            V3::new(lo.x - w, lo.y + 0.01, lo.z),
            V3::new(hi.x + w, hi.y - 0.01, hi.z),
        )
    } else {
        (
            V3::new(lo.x + 0.01, lo.y - w, lo.z),
            V3::new(hi.x - 0.01, hi.y + w, hi.z),
        )
    }
}

/// Smallest planar move that takes box a out of box b (+1 cm), and its length.
fn push_out(lo: V3, hi: V3, blo: V3, bhi: V3) -> (f64, V3) {
    let c = [
        (bhi.x - lo.x + 0.01, V3::X),
        (hi.x - blo.x + 0.01, -V3::X),
        (bhi.y - lo.y + 0.01, V3::Y),
        (hi.y - blo.y + 0.01, -V3::Y),
        (bhi.z - lo.z + 0.0, V3::Z),
    ];
    let mut best = (f64::INFINITY, V3::ZERO);
    for (d, dir) in c {
        if d > 0.0 && d < best.0 {
            best = (d, dir * d);
        }
    }
    best
}

fn peers_scale_material(g: &Graph, _r: &Rules, v: &[NodeId], out: &mut Vec<GFinding>) {
    let size = |x: NodeId| -> f64 {
        g.geom(x)
            .map_or(0.0, |ge| ge.dims().max_element() * g.node(x).params.scale)
    };
    let mut s: Vec<f64> = v.iter().map(|&x| size(x)).collect();
    s.sort_by(f64::total_cmp);
    let med = s[s.len() / 2];
    if med > 0.0 {
        for &x in v {
            let q = size(x) / med;
            if !(0.4..=2.5).contains(&q) {
                let sc = g.node(x).params.scale / q;
                out.push(GFinding {
                    code: "SCALE",
                    sev: Severity::Warn,
                    subject: x,
                    other: None,
                    value: q,
                    limit: 2.5,
                    unit: "x",
                    msg: format!("{}× the size of its {} peers", f2(q), v.len() - 1),
                    fix: Some(format!("set {} scale={}", g.path(x), num(sc))),
                    estimated: false,
                });
            }
        }
    }
    let mut mats: BTreeMap<&str, usize> = BTreeMap::new();
    for &x in v {
        *mats
            .entry(g.node(x).params.material.as_deref().unwrap_or("-"))
            .or_default() += 1;
    }
    if let Some((&m, &c)) = mats
        .iter()
        .max_by_key(|(k, c)| (**c, std::cmp::Reverse(**k)))
    {
        if c * 4 >= v.len() * 3 && c < v.len() && m != "-" {
            for &x in v {
                let mx = g.node(x).params.material.as_deref().unwrap_or("-");
                if mx != m {
                    out.push(GFinding {
                        code: "MATERIAL",
                        sev: Severity::Warn,
                        subject: x,
                        other: None,
                        value: c as f64,
                        limit: v.len() as f64,
                        unit: "",
                        msg: format!("{mx} where {c} of {} peers are {m}", v.len()),
                        fix: Some(format!("set {} material={m}", g.path(x))),
                        estimated: false,
                    });
                }
            }
        }
    }
}

fn side_pair(name: &str) -> Option<(String, bool)> {
    for (suf, left) in [
        ("_l", true),
        ("_r", false),
        ("_left", true),
        ("_right", false),
    ] {
        if let Some(b) = name.strip_suffix(suf) {
            return Some((b.to_string(), left));
        }
    }
    None
}

fn symmetry(g: &Graph, r: &Rules, kids: &[NodeId], out: &mut Vec<GFinding>) {
    let mut pairs: BTreeMap<String, (Option<NodeId>, Option<NodeId>)> = BTreeMap::new();
    for &c in kids {
        if let Some((b, left)) = side_pair(&g.node(c).name) {
            let e = pairs.entry(b).or_default();
            if left {
                e.0 = Some(c);
            } else {
                e.1 = Some(c);
            }
        }
    }
    let full: Vec<(NodeId, NodeId)> = pairs
        .values()
        .filter_map(|(a, b)| Some(((*a)?, (*b)?)))
        .collect();
    if full.len() < 2 {
        return;
    }
    let p = |x: NodeId| r.to_up(g.node(x).params.pose.translation);
    // Mirror axis: the planar axis along which pairs separate most (median).
    let mut sep = [0.0f64; 2];
    for (ax, s) in sep.iter_mut().enumerate() {
        let mut v: Vec<f64> = full
            .iter()
            .map(|&(a, b)| (p(a)[ax] - p(b)[ax]).abs())
            .collect();
        v.sort_by(f64::total_cmp);
        *s = v[v.len() / 2];
    }
    let ax = if sep[0] >= sep[1] { 0 } else { 1 };
    let mut mids: Vec<f64> = full
        .iter()
        .map(|&(a, b)| (p(a)[ax] + p(b)[ax]) * 0.5)
        .collect();
    mids.sort_by(f64::total_cmp);
    let plane = mids[mids.len() / 2];
    let oax = 1 - ax;
    for &(a, b) in &full {
        let (pa, pb) = (p(a), p(b));
        let dev = ((pa[ax] + pb[ax]) * 0.5 - plane)
            .abs()
            .max((pa[oax] - pb[oax]).abs())
            .max((pa.z - pb.z).abs());
        if dev > 0.01 {
            let mut t = pa;
            t[ax] = 2.0 * plane - pa[ax];
            let tw = r.from_up(t);
            out.push(GFinding {
                code: "ASYMMETRY",
                sev: Severity::Warn,
                subject: b,
                other: Some(a),
                value: dev,
                limit: 0.01,
                unit: "m",
                msg: format!("{} m off the mirror image of {}", f2(dev), g.node(a).name),
                fix: Some(format!("move {} to {}", g.path(b), vtxt(tw))),
                estimated: false,
            });
        }
    }
}

fn missing_name(g: &Graph, parent: NodeId, st: &str, a: NodeId, b: NodeId) -> String {
    let idx = |x: NodeId| -> Option<u64> {
        let n = &g.node(x).name;
        n.strip_prefix(st)?
            .trim_start_matches(['_', '.', '-'])
            .parse()
            .ok()
    };
    if let (Some(i), Some(j)) = (idx(a), idx(b)) {
        if i.abs_diff(j) == 2 {
            let k = i.min(j) + 1;
            let c = format!("{st}_{k}");
            if g.child(parent, &c).is_none() {
                return c;
            }
        }
    }
    g.free_name(parent, &format!("{st}_new"))
}

fn join(base: &str, name: &str) -> String {
    if base.is_empty() {
        name.to_string()
    } else {
        format!("{base}/{name}")
    }
}

/// `1.23` (≤ 2 decimals, trailing zeros removed).
pub fn f2(x: f64) -> String {
    crate::surface::reply::n(x, 2)
}

/// `1.234` (≤ 3 decimals).
pub fn num(x: f64) -> String {
    crate::surface::reply::n(x, 3)
}

/// `(x,y,z)` in metres with millimetre resolution.
pub fn vtxt(v: V3) -> String {
    format!("({},{},{})", num(v.x), num(v.y), num(v.z))
}

/// Mass with a `~` mark when estimated: `~12.4` / `12.4`.
pub fn mass_txt(m: f64, est: bool) -> String {
    format!(
        "{}{}",
        if est { "~" } else { "" },
        crate::surface::reply::sig(m)
    )
}

/// ` (chair 12, cabinet 9, +11 kinds)`.
pub fn stems_txt(stems: &BTreeMap<String, u64>, k: usize) -> String {
    if stems.is_empty() {
        return String::new();
    }
    let mut v: Vec<(&String, &u64)> = stems.iter().collect();
    v.sort_by(|a, b| b.1.cmp(a.1).then_with(|| a.0.cmp(b.0)));
    let mut s: Vec<String> = v.iter().take(k).map(|(n, c)| format!("{n} {c}")).collect();
    if v.len() > k {
        s.push(format!("+{} kinds", v.len() - k));
    }
    format!(" ({})", s.join(", "))
}

/// `FAIL 2 (FLOATING 1, OVERLAP 1) WARN 1`.
pub fn tally(a: &Agg) -> String {
    let mut s = Vec::new();
    if a.fails > 0 {
        s.push(format!("FAIL {}", a.fails));
    }
    if a.warns > 0 {
        s.push(format!("WARN {}", a.warns));
    }
    let codes: Vec<String> = a.codes.iter().map(|(k, v)| format!("{k} {v}")).collect();
    format!("{} ({})", s.join(" "), codes.join(", "))
}
