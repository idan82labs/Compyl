//! Queries that replace looking (`docs/world/LANGUAGE.md` §5; `docs/world/expect.md` §2).
//!
//! Text first, budgeted, every number with its provenance, every subject a path the agent can
//! use in its next statement. The families:
//!
//! ```text
//! ask distance A to B                      exact separation + witness points
//! ask clearance A [to B] [over <motion>]   minimum separation of sets (over a motion: sampled
//!                                          with a proven lower bound and the first contact)
//! ask angle A to B · ask aligned A to B    parallel / perpendicular / coaxial / coplanar, deviations
//! ask thickness A                          minimum wall thickness and where
//! ask mass|com|inertia|volume|size S       mass properties of a set; bounding and own-frame sizes
//! ask touching A · ask on A                contacts; what rests on A
//! ask supported A [under 40kg]             load path to the ground, share of weight per support
//! ask inside A · ask contents A            what holds A; what A holds
//! ask between A and B                      what lies between two things
//! ask in way of <door> [open=90deg]        swept door leaf, all four swings
//! ask in way of corridor from A [via B] to C width=0.9m [height=2m]
//! ask reach X by <actor> [arm=0.7m] [shoulder=1.45m] [from <region>]
//! ask uses X · ask depends X               structure and load dependents
//! ask sees <camera> · ask visible X in <camera> · ask hides X from <camera>
//! ask compare A with B · ask compare A@r3 with A
//! ```
//!
//! Every reply fits its budget (`budget=N`, default 200) and an unanswerable question names
//! the missing fact.

pub mod compare;
pub mod fmt;
pub mod import;
pub mod measure;
pub mod motion;
pub mod relate;
pub mod sets;
pub mod shape;
pub mod view;

use std::collections::HashSet;

use self::fmt::{deg, kg, len, pct, pt, trim, Prov};
use self::measure::{align, clearance, frame, mass_props, sizes, thickness, Geo};
use self::motion::{Hinge, Motion, Motions, Slide};
use self::shape::{things_of, ShapeCache};
use crate::graph::derive::{is_thing, Derived};
use crate::graph::project::{fit, short, NoSalience};
use crate::graph::select;
use crate::graph::store::{Graph, Kind, NodeId};
use crate::graph::tokens::estimate;
use crate::math::V3;

/// One line of `ask brief` that points at the set questions (a fresh agent finds them there).
pub const CARD_LINE: &str = "first: ask outliers; loads; entry; attachments budget=2000 -- whole-set check in one call; a line's `-> world ...` is its fix; ask help";

/// `ask help`: the question card.
pub const CARD: &str = "\
first: ask outliers; loads; entry; attachments budget=2000 -- one call checks the whole world: odd ones among peers, overloads, misfits for doors, loose attachments; each line ends `-> world FIX` where the fix is determinate (apply them all in one `world` call), then `conf`
set: ask outliers [SEL] [by size,units,mass,density,material,tilt,facing,reach,spacing,room,roomtype,mirror,duplicate,height] -- odd ones among peers, with conf
set: ask loads [SEL] (load on capacity_kg/max_top_load_kg) | ask attachments [SEL] (fixed_to/hangs_from/connects gaps) | ask entry [SEL] (fits a way into its room)
set: ask agg count|sum|mean|min|max|median ATTR of SEL [by kind|parent] [top K] | ask top K SEL by ATTR [asc]; ATTR: mass volume density height top size tilt x y z
one: distance A to B | clearance A | angle|aligned A to B (or to up) | thickness A | mass|com|inertia|volume|size A | touching|on|supported|inside|contents A
one: between A and B | in way of DOOR | in way of corridor from A to B width=0.9m | reach A by B | uses|depends A | sees CAM | visible|hides A in CAM | compare A with B
claims: world expect CLAIM (kept, re-checked on every edit) | ask expects [failing] | ask propose [n=N] [in SEL] | ask requirements TEXT
batch: Q1; Q2; Q3 budget=N shares N tokens; SEL: path, glob (a/*_3), //name, or selector (things where mass>5kg)";

/// Default reply budget of a query (tokens).
pub const BUDGET: usize = 200;

/// The verbs this module answers (first word of an `ask` statement; `what` is skipped).
pub const VERBS: [&str; 30] = [
    "distance",
    "clearance",
    "angle",
    "aligned",
    "thickness",
    "mass",
    "com",
    "inertia",
    "volume",
    "size",
    "touching",
    "on",
    "supported",
    "inside",
    "contents",
    "between",
    "in",
    "reach",
    "uses",
    "depends",
    "sees",
    "visible",
    "hides",
    "compare",
    "outliers",
    "attachments",
    "loads",
    "entry",
    "agg",
    "top",
];

/// A query error: stable code and one line.
#[derive(Clone, Debug, PartialEq)]
pub struct QErr(pub &'static str, pub String);

pub type QR<T> = Result<T, QErr>;

fn err<T>(code: &'static str, m: impl Into<String>) -> QR<T> {
    Err(QErr(code, m.into()))
}

/// Everything a query reads.
pub struct Cx<'a> {
    pub g: &'a Graph,
    pub d: &'a mut Derived,
    pub cache: &'a mut ShapeCache,
    pub motions: &'a Motions,
    /// Current members of handle `@qN`.
    pub handles: &'a dyn Fn(u32) -> Option<Vec<NodeId>>,
    /// The graph at an earlier revision (for `compare A@rN with ...`).
    pub at_rev: Option<&'a dyn Fn(u64) -> Option<Graph>>,
}

impl Cx<'_> {
    pub fn geo(&mut self) -> Geo<'_> {
        Geo {
            g: self.g,
            d: self.d,
            cache: self.cache,
        }
    }

    /// Resolves a path, glob or selector to nodes.
    pub fn nodes(&mut self, text: &str) -> QR<Vec<NodeId>> {
        let t = text.trim();
        if t.is_empty() {
            return err("BAD_ARG", "a path or selector is missing");
        }
        let selector = t.contains(' ')
            || select::is_selector_start(t) && !t.contains('/')
            || t.starts_with("@q");
        if selector && !(t.contains('/') && !t.contains(' ')) {
            let sel = select::parse(t).map_err(|e| QErr("BAD_SELECTOR", e))?;
            let mut c = select::Ctx {
                g: self.g,
                d: self.d,
                s: &NoSalience,
                handle: self.handles,
            };
            let v = select::eval(&mut c, &sel).map_err(|e| QErr("UNKNOWN_NAME", e))?;
            if v.is_empty() {
                return err("EMPTY", format!("nothing matches '{t}'"));
            }
            return Ok(v);
        }
        if t.contains('*') || t.contains('?') || t.contains("//") {
            // `//x` (any depth from the root): the graph's glob strips one leading '/', so
            // ask for root-level matches and `*//x` (deeper) separately.
            let v = match t.strip_prefix("//") {
                Some(rest) => {
                    let mut v = self.g.glob(rest);
                    v.retain(|&i| self.g.node(i).parent == Some(self.g.root));
                    v.extend(self.g.glob(&format!("*{t}")));
                    v.sort_by_key(|&i| self.g.order_key(i));
                    v.dedup();
                    v
                }
                None => self.g.glob(t),
            };
            if v.is_empty() {
                return err("EMPTY", format!("nothing matches '{t}'"));
            }
            return Ok(v);
        }
        self.g
            .resolve(t)
            .map(|i| vec![i])
            .map_err(|m| QErr("UNKNOWN_NAME", m.text()))
    }

    /// Things of a path/selector (containers expand to their things).
    pub fn things(&mut self, text: &str) -> QR<Vec<NodeId>> {
        let mut v = Vec::new();
        for n in self.nodes(text)? {
            v.extend(things_of(self.g, n));
        }
        v.sort();
        v.dedup();
        if v.is_empty() {
            return err(
                "NO_GEOMETRY",
                format!("'{text}' has no things with geometry"),
            );
        }
        Ok(v)
    }

    pub fn one(&mut self, text: &str) -> QR<NodeId> {
        let v = self.nodes(text)?;
        if v.len() != 1 {
            return err(
                "AMBIGUOUS",
                format!("'{text}' names {} nodes; name one", v.len()),
            );
        }
        Ok(v[0])
    }

    pub fn name(&self, id: NodeId) -> String {
        if let Some(n) = self.cache.names.borrow().get(&id) {
            return n.clone();
        }
        let n = short(self.g, id);
        self.cache.names.borrow_mut().insert(id, n.clone());
        n
    }
}

/// Splits the statement into words and `key=value` options.
pub struct Words {
    pub w: Vec<String>,
    pub kv: Vec<(String, String)>,
    pub budget: Option<usize>,
}

pub fn words(text: &str) -> Words {
    let mut w = Vec::new();
    let mut kv = Vec::new();
    let mut budget = None;
    // Keep parenthesised vectors as one word.
    let mut cur = String::new();
    let mut depth = 0i32;
    let mut raw = Vec::new();
    for ch in text.chars() {
        match ch {
            '(' => {
                depth += 1;
                cur.push(ch);
            }
            ')' => {
                depth -= 1;
                cur.push(ch);
            }
            c if c.is_whitespace() && depth <= 0 => {
                if !cur.is_empty() {
                    raw.push(std::mem::take(&mut cur));
                }
            }
            c => cur.push(c),
        }
    }
    if !cur.is_empty() {
        raw.push(cur);
    }
    for t in raw {
        if let Some(v) = t.strip_prefix("budget=") {
            budget = v.parse().ok();
        } else if let Some((k, v)) = t.split_once('=').filter(|(k, _)| {
            !k.is_empty() && k.chars().all(|c| c.is_ascii_alphabetic() || c == '_')
        }) {
            kv.push((k.to_string(), v.to_string()));
        } else {
            w.push(t);
        }
    }
    Words { w, kv, budget }
}

impl Words {
    pub fn opt(&self, k: &str) -> Option<&str> {
        self.kv.iter().find(|x| x.0 == k).map(|x| x.1.as_str())
    }
    pub fn num(&self, k: &str) -> QR<Option<f64>> {
        match self.opt(k) {
            None => Ok(None),
            Some(v) => fmt::num_unit(v).map(Some).ok_or_else(|| {
                QErr(
                    "BAD_ARG",
                    format!("{k}={v}: a number with a unit, e.g. {k}=0.9m"),
                )
            }),
        }
    }
    /// The words between `from` (exclusive) and the first of `stops`.
    pub fn span(&self, from: usize, stops: &[&str]) -> (String, usize) {
        let mut k = from;
        let mut v = Vec::new();
        while k < self.w.len() && !stops.contains(&self.w[k].as_str()) {
            v.push(self.w[k].clone());
            k += 1;
        }
        (v.join(" "), k)
    }
}

/// Whether an `ask` statement is one of these queries.
pub fn is_query(text: &str) -> bool {
    let mut it = text.split_whitespace();
    let mut w = it.next().unwrap_or("");
    if w == "what" || w == "is" {
        w = it.next().unwrap_or("");
    }
    VERBS.contains(&w) && !(w == "in" && it.next() != Some("way"))
}

/// Answers one query statement; lines fit `budget` (default [`BUDGET`]).
pub fn answer(cx: &mut Cx, text: &str) -> QR<Vec<String>> {
    let mut ws = words(text);
    if matches!(ws.w.first().map(String::as_str), Some("what" | "is")) {
        ws.w.remove(0);
    }
    let budget = ws.budget.unwrap_or(BUDGET).clamp(24, 4000);
    let verb = ws.w.first().cloned().unwrap_or_default();
    let lines = match verb.as_str() {
        "distance" | "clearance" => q_clearance(cx, &ws, verb == "distance")?,
        "angle" | "aligned" => q_align(cx, &ws)?,
        "thickness" => q_thickness(cx, &ws)?,
        "mass" | "com" | "inertia" | "volume" | "size" => q_mass(cx, &ws, &verb)?,
        "touching" => q_touching(cx, &ws)?,
        "on" => q_on(cx, &ws)?,
        "supported" => q_supported(cx, &ws)?,
        "inside" | "contents" => q_inside(cx, &ws, verb == "contents")?,
        "between" => q_between(cx, &ws)?,
        "in" => q_in_way(cx, &ws)?,
        "reach" => q_reach(cx, &ws)?,
        "uses" | "depends" => q_uses(cx, &ws, verb == "depends")?,
        "sees" | "visible" | "hides" => q_view(cx, &ws, &verb)?,
        "compare" => q_compare(cx, &ws)?,
        "outliers" => q_outliers(cx, &ws)?,
        "attachments" => q_attachments(cx, &ws)?,
        "loads" => q_loads(cx, &ws)?,
        "entry" => q_entry(cx, &ws)?,
        "agg" => q_agg(cx, &ws)?,
        "top" => q_top(cx, &ws)?,
        other => {
            return err(
                "UNKNOWN_QUERY",
                format!(
                    "'{other}'{}",
                    crate::surface::names::hint(other, VERBS.iter().copied())
                ),
            )
        }
    };
    Ok(fit(
        lines,
        budget,
        &format!("ask {} budget={}", text.trim(), budget * 2),
    ))
}

fn rest(ws: &Words, from: usize, stops: &[&str]) -> QR<(String, usize)> {
    let (s, k) = ws.span(from, stops);
    if s.is_empty() {
        return err("BAD_ARG", format!("'{}' needs a path", ws.w.join(" ")));
    }
    Ok((s, k))
}

/// A built-in motion from its text: `swing <path> [open=90deg] [axis=x|y|z] [at=(x,y,z)]`
/// (rotation about the leaf's hinge edge: by default about up through the `-` end of its
/// longest horizontal axis; with a horizontal axis, about its bottom edge, opening upwards) or `slide <path> by=(x,y,z)`. `None` when the text names no built-in.
pub fn builtin_motion(cx: &mut Cx, spec: &str) -> Option<QR<Box<dyn Motion>>> {
    let ws = words(spec);
    let w: Vec<&str> = ws.w.iter().map(String::as_str).collect();
    let kind = *w.first()?;
    if kind != "swing" && kind != "slide" {
        return None;
    }
    Some((|| {
        let p = w
            .get(1)
            .ok_or_else(|| QErr("BAD_ARG", format!("over {kind} <path>")))?;
        let id = cx.one(p)?;
        if kind == "slide" {
            let v = ws
                .opt("by")
                .and_then(fmt::vec3)
                .ok_or_else(|| QErr("BAD_ARG", "over slide <path> by=(x,y,z)".into()))?;
            return Ok(Box::new(Slide {
                nodes: things_of(cx.g, id),
                dir: v.normalize_or(V3::X),
                from: 0.0,
                to: v.length(),
                name: format!("slide {p}"),
            }) as Box<dyn Motion>);
        }
        let f =
            frame(cx.g, id).ok_or_else(|| QErr("NO_GEOMETRY", format!("{p} has no geometry")))?;
        let up = cx.d.rules.from_up(V3::Z);
        let axis = match ws.opt("axis") {
            Some("x") => V3::X,
            Some("y") => V3::Y,
            Some("z") => V3::Z,
            _ => up,
        };
        let k = (0..3)
            .filter(|&k| f.axes[k].dot(axis).abs() < 0.5)
            .max_by(|&a, &b| f.half[a].total_cmp(&f.half[b]))
            .unwrap_or(0);
        let horizontal = axis.dot(up).abs() < 0.5;
        let origin = match ws.opt("at").and_then(fmt::vec3) {
            Some(o) => o,
            None => {
                // Hinge edge: the `-` end of the longest axis across the hinge; a lid (a
                // horizontal hinge) turns about its bottom edge.
                let mut o = f.c - f.axes[k] * f.half[k];
                if horizontal {
                    let ext: f64 = (0..3).map(|j| (f.axes[j] * f.half[j]).dot(up).abs()).sum();
                    o -= up * ext;
                }
                o
            }
        };
        // A lid opens upwards: positive angles lift its free end.
        let axis = if horizontal && axis.cross(f.axes[k]).dot(up) < 0.0 {
            -axis
        } else {
            axis
        };
        let to = ws.num("open")?.unwrap_or(std::f64::consts::FRAC_PI_2);
        Ok(Box::new(Hinge {
            nodes: things_of(cx.g, id),
            origin,
            axis,
            from: 0.0,
            to,
            name: format!("swing {p}"),
        }) as Box<dyn Motion>)
    })())
}

fn motion_of(cx: &mut Cx, spec: &str, ws: &Words) -> QR<Box<dyn MotionRef>> {
    // Options written after the motion (`over swing lid open=110deg`) belong to it.
    let full = format!(
        "{spec} {}",
        ws.kv
            .iter()
            .map(|(k, v)| format!("{k}={v}"))
            .collect::<Vec<_>>()
            .join(" ")
    );
    if let Some(m) = builtin_motion(cx, &full) {
        return m.map(|b| Box::new(Owned(b)) as Box<dyn MotionRef>);
    }
    let name = spec.split_whitespace().next().unwrap_or("");
    if name.is_empty() {
        return err("BAD_ARG", "over <motion>");
    }
    match cx.motions.get(name) {
        Some(_) => Ok(Box::new(Named(name.to_string()))),
        None => err(
            "NO_MOTION",
            format!(
                "no motion '{name}' (named motions: {}; or `over swing <path>` / `over slide <path> by=(x,y,z)`)",
                if cx.motions.named.is_empty() {
                    "none — they come from mates and drives".to_string()
                } else {
                    cx.motions.named.keys().cloned().collect::<Vec<_>>().join(", ")
                }
            ),
        ),
    }
}

/// A motion owned by the query or borrowed from the registry.
trait MotionRef {
    fn get<'a>(&'a self, m: &'a Motions) -> &'a dyn Motion;
}
struct Owned(Box<dyn Motion>);
struct Named(String);
impl MotionRef for Owned {
    fn get<'a>(&'a self, _: &'a Motions) -> &'a dyn Motion {
        &*self.0
    }
}
impl MotionRef for Named {
    fn get<'a>(&'a self, m: &'a Motions) -> &'a dyn Motion {
        m.get(&self.0).expect("checked on creation")
    }
}

fn q_clearance(cx: &mut Cx, ws: &Words, distance: bool) -> QR<Vec<String>> {
    let (a_txt, k) = rest(ws, 1, &["to", "and", "over", "from"])?;
    let a = cx.things(&a_txt)?;
    let mut k = k;
    let b_txt = if matches!(ws.w.get(k).map(String::as_str), Some("to" | "and" | "from")) {
        let (s, k2) = rest(ws, k + 1, &["over"])?;
        k = k2;
        Some(s)
    } else {
        None
    };
    let b = match &b_txt {
        Some(t) => Some(cx.things(t)?),
        None if distance => return err("BAD_ARG", "distance A to B"),
        None => None,
    };
    if ws.w.get(k).map(String::as_str) == Some("over") {
        let spec = ws.w[k + 1..].join(" ");
        let mref = motion_of(cx, &spec, ws)?;
        let motions = cx.motions;
        let m = mref.get(motions);
        let b = match b {
            Some(b) => b,
            None => {
                // Everything near the moved things' sweep.
                let mut v: Vec<NodeId> = Vec::new();
                for &i in &a {
                    if let Some((lo, hi)) = shape::world_bounds(cx.d, i) {
                        let r = (hi - lo).length() * 2.0;
                        v.extend(shape::near_box(cx.d, lo, hi, r));
                    }
                }
                let aset: HashSet<NodeId> = a.iter().copied().collect();
                v.retain(|i| !aset.contains(i));
                v.sort();
                v.dedup();
                v
            }
        };
        let n = ws.num("samples")?.map_or(64, |x| x as usize);
        let tol = ws.num("tol")?.unwrap_or(1e-5);
        let mut geo = cx.geo();
        let Some(s) = motion::sweep(&mut geo, m, &a, &b, n, tol) else {
            return err("NO_GEOMETRY", "nothing to sweep against");
        };
        let unit = m.unit();
        let tv = |t: f64| {
            if unit == "deg" {
                deg(t)
            } else {
                fmt::len_stmt(t)
            }
        };
        let mut v = vec![format!(
            "clearance {} to {} over {}: min {} at {} ({} samples), {} >= {}",
            cx.name(s.a),
            cx.name(s.b),
            m.label(),
            len(s.min.dist),
            tv(s.t),
            s.samples,
            if s.proven { "proven" } else { "bound" },
            len(s.lower)
        )];
        match s.first_contact {
            Some(t) => v.push(format!(
                "first contact at {} (range {}..{}) -> limit {} <= {}",
                tv(t),
                tv(m.range().0),
                tv(m.range().1),
                m.label(),
                tv(t)
            )),
            None => v.push(format!(
                "no contact over {}..{}",
                tv(m.range().0),
                tv(m.range().1)
            )),
        }
        return Ok(v);
    }
    let skip: HashSet<NodeId> = if b.is_none() {
        let mut s = HashSet::new();
        for &i in &a {
            let tol = cx.d.rules.contact_tol;
            let pen = cx.d.rules.pen_tol;
            let mut geo = cx.geo();
            for (t, dd) in relate::touching(&mut geo, i, tol) {
                // Resting contact, not an overlap: overlaps are what the agent asks about.
                if dd >= -pen {
                    s.insert(t);
                }
            }
        }
        s
    } else {
        HashSet::new()
    };
    let mut geo = cx.geo();
    let Some(c) = clearance(&mut geo, &a, b.as_deref(), &skip) else {
        return err("NO_GEOMETRY", "nothing to measure against");
    };
    let prov = if c.sep.exact {
        Prov::Exact
    } else {
        Prov::Est("mesh penetration")
    };
    let word = if c.sep.dist < 0.0 { "overlap" } else { "gap" };
    let mut v = vec![format!(
        "{} {} to {}: {word} {} {} at {} -> {}",
        if distance { "distance" } else { "clearance" },
        cx.name(c.a),
        cx.name(c.b),
        len(c.sep.dist.abs()),
        prov.tag(),
        pt(c.sep.pa),
        pt(c.sep.pb)
    )];
    if c.sep.dist < 0.0 {
        v.push(format!(
            "separate: move {} by {}",
            cx.name(c.b),
            fmt::by(c.sep.normal * (-c.sep.dist + 1e-4))
        ));
    }
    if b.is_none() && !skip.is_empty() {
        let mut t: Vec<String> = skip.iter().map(|&i| cx.name(i)).collect();
        t.sort();
        let n = t.len();
        t.truncate(4);
        v.push(format!(
            "touching (excluded): {}{}",
            t.join(", "),
            if n > 4 {
                format!(" +{}", n - 4)
            } else {
                String::new()
            }
        ));
    }
    Ok(v)
}

fn q_align(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (a_txt, k) = rest(ws, 1, &["to", "and", "with"])?;
    let (b_txt, _) = rest(ws, k + 1, &[])?;
    let a = cx.one(&a_txt)?;
    let fa = if b_txt == "up" || b_txt == "vertical" {
        let f = frame(cx.g, a)
            .ok_or_else(|| QErr("NO_GEOMETRY", format!("{a_txt} has no geometry")))?;
        let (ax, _) = measure::principal_axis(&f);
        let up = cx.d.rules.from_up(V3::Z);
        let t = ax.dot(up).abs().min(1.0).acos();
        return Ok(vec![format!(
            "angle {} axis to vertical: {} exact (tilt from upright {})",
            cx.name(a),
            deg(t),
            deg(t.min(std::f64::consts::FRAC_PI_2 - t))
        )]);
    } else {
        frame(cx.g, a).ok_or_else(|| QErr("NO_GEOMETRY", format!("{a_txt} has no geometry")))?
    };
    let b = cx.one(&b_txt)?;
    let fb =
        frame(cx.g, b).ok_or_else(|| QErr("NO_GEOMETRY", format!("{b_txt} has no geometry")))?;
    let al = align(&fa, &fb);
    Ok(vec![
        format!(
            "{} vs {} axes: angle {} exact; parallel dev {}, perpendicular dev {}",
            cx.name(a),
            cx.name(b),
            deg(al.angle),
            deg(al.par_dev),
            deg(al.perp_dev)
        ),
        format!(
            "coaxial offset {}{}; coplanar faces: offset {} at {} between normals",
            len(al.axis_offset),
            if al.axis_offset > 1e-6 && al.par_dev < 1e-3 {
                format!(" (-> move {} by {})", cx.name(b), fmt::by(-al.coax_fix))
            } else {
                String::new()
            },
            len(al.plane_offset),
            deg(al.face_angle)
        ),
    ])
}

fn q_thickness(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (a_txt, _) = rest(ws, 1, &[])?;
    let a = cx.one(&a_txt)?;
    let n = ws.num("rays")?.map_or(2000, |x| x as usize);
    let mut geo = cx.geo();
    let t = thickness(&mut geo, a, n).map_err(|e| QErr("MISSING", e))?;
    Ok(vec![format!(
        "thickness {}: min {} {} at {} across {}{}",
        cx.name(a),
        len(t.min),
        t.prov.tag(),
        pt(t.at),
        fmt::by(t.dir),
        if t.rays > 0 {
            format!(" ({} rays, upper bound)", t.rays)
        } else {
            String::new()
        }
    )])
}

fn q_mass(cx: &mut Cx, ws: &Words, verb: &str) -> QR<Vec<String>> {
    let (a_txt, _) = rest(ws, 1, &[])?;
    let a = cx.things(&a_txt)?;
    let mut geo = cx.geo();
    let m = mass_props(&mut geo, &a);
    let who = if a.len() == 1 {
        cx.name(a[0])
    } else {
        format!("{a_txt} ({} things)", a.len())
    };
    let p = m.prov.tag();
    Ok(match verb {
        "mass" => vec![format!("mass {who}: {} {p}", kg(m.mass))],
        "com" => vec![format!("com {who}: {} {p}", pt(m.com))],
        "volume" => vec![format!(
            "volume {who}: {} m3 {}{}",
            trim(m.volume, 6),
            if m.prov.is_exact() { "exact" } else { "est" },
            if a.len() > 1 {
                " (sum; overlaps counted twice)"
            } else {
                ""
            }
        )],
        "inertia" => {
            let i = m.inertia;
            vec![
                format!(
                    "inertia {who} about com {} (kg m2, world axes) {p}:",
                    pt(m.com)
                ),
                format!(
                    "Ixx {} Iyy {} Izz {} Ixy {} Iyz {} Izx {}",
                    sig(i.x_axis.x),
                    sig(i.y_axis.y),
                    sig(i.z_axis.z),
                    sig(i.y_axis.x),
                    sig(i.z_axis.y),
                    sig(i.x_axis.z)
                ),
            ]
        }
        _ => {
            let mut geo = cx.geo();
            let Some(((lo, hi), own)) = sizes(&mut geo, &a) else {
                return err("NO_GEOMETRY", format!("{a_txt} has no geometry"));
            };
            let d = hi - lo;
            let mut v = vec![format!(
                "size {who}: world box {}x{}x{} m exact, from {} to {}",
                trim(d.x, 4),
                trim(d.y, 4),
                trim(d.z, 4),
                pt(lo),
                pt(hi)
            )];
            if let Some(o) = own {
                v.push(format!(
                    "own frame {}x{}x{} m exact",
                    trim(o.x, 4),
                    trim(o.y, 4),
                    trim(o.z, 4)
                ));
            }
            v
        }
    })
}

fn sig(x: f64) -> String {
    if x == 0.0 {
        "0".into()
    } else {
        let e = x.abs().log10().floor() as i32;
        let dec = (3 - e).clamp(0, 9) as usize;
        trim(x, dec)
    }
}

fn q_touching(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (a_txt, _) = rest(ws, 1, &[])?;
    let a = cx.one(&a_txt)?;
    let tol = ws.num("tol")?.unwrap_or(cx.d.rules.contact_tol);
    let mut geo = cx.geo();
    let t = relate::touching(&mut geo, a, tol);
    if t.is_empty() {
        return Ok(vec![format!(
            "{} touches nothing (tol {})",
            cx.name(a),
            len(tol)
        )]);
    }
    let mut v = vec![format!(
        "{} touches {} (tol {}):",
        cx.name(a),
        t.len(),
        len(tol)
    )];
    for (o, d) in t {
        v.push(format!(
            "{} {} {}",
            cx.name(o),
            if d < 0.0 { "overlap" } else { "gap" },
            len(d.abs())
        ));
    }
    Ok(v)
}

fn q_on(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (a_txt, _) = rest(ws, 1, &[])?;
    let a = cx.one(&a_txt)?;
    let mut geo = cx.geo();
    let t = relate::on_top(&mut geo, a);
    if t.is_empty() {
        return Ok(vec![format!("nothing rests on {}", cx.name(a))]);
    }
    let names: Vec<String> = t.iter().map(|&i| cx.name(i)).collect();
    Ok(vec![format!(
        "on {}: {} ({})",
        cx.name(a),
        names.join(", "),
        t.len()
    )])
}

fn q_supported(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (a_txt, _) = rest(ws, 1, &["under"])?;
    let a = cx.one(&a_txt)?;
    let extra = match ws.w.iter().position(|x| x == "under") {
        Some(k) => {
            ws.w.get(k + 1)
                .and_then(|s| fmt::num_unit(s))
                .ok_or_else(|| QErr("BAD_ARG", "under <load>, e.g. under 40kg".into()))?
        }
        None => 0.0,
    };
    let mut geo = cx.geo();
    let (steps, prov, stable) = relate::load_path(&mut geo, a, extra);
    let total = steps.first().map_or(0.0, |s| s.kg);
    let margin = relate::stability_margin(&mut geo, a, extra);
    let mut v = vec![format!(
        "{} {} {}{}: {}{}",
        cx.name(a),
        kg(total),
        prov.tag(),
        if extra > 0.0 {
            format!(" (incl. {} on top)", kg(extra))
        } else {
            String::new()
        },
        if stable { "stable" } else { "NOT stable" },
        match margin {
            Some(m) if m.is_finite() => format!(", support margin {}", len(m)),
            Some(_) => ", rests on nothing".into(),
            None => String::new(),
        }
    )];
    let maxd = steps.iter().map(|s| s.depth).max().unwrap_or(0);
    for dpt in 1..=maxd {
        let lvl: Vec<String> = steps
            .iter()
            .filter(|s| s.depth == dpt)
            .map(|s| {
                format!(
                    "{} {} ({}){}",
                    cx.name(s.node),
                    kg(s.kg),
                    pct(s.kg / total.max(1e-12)),
                    if s.ground { " ground" } else { "" }
                )
            })
            .collect();
        v.push(format!("{dpt}: {}", lvl.join(", ")));
    }
    Ok(v)
}

fn q_inside(cx: &mut Cx, ws: &Words, contents: bool) -> QR<Vec<String>> {
    let (a_txt, _) = rest(ws, 1, &[])?;
    let a = cx.one(&a_txt)?;
    let mut geo = cx.geo();
    if contents {
        let c = relate::contents(&mut geo, a);
        let names: Vec<String> = c.iter().map(|&i| cx.name(i)).collect();
        return Ok(vec![format!(
            "inside {}: {}",
            cx.name(a),
            if names.is_empty() {
                "nothing".into()
            } else {
                names.join(", ")
            }
        )]);
    }
    let (rooms, holders) = relate::containers_of(&mut geo, a);
    let mut v = Vec::new();
    v.push(format!(
        "{} is within {}",
        cx.name(a),
        if rooms.is_empty() {
            "no walled place".to_string()
        } else {
            rooms
                .iter()
                .map(|&r| cx.name(r))
                .collect::<Vec<_>>()
                .join(" < ")
        }
    ));
    for (h, f) in holders.iter().take(4) {
        v.push(format!("inside {}: {} of its points", cx.name(*h), pct(*f)));
    }
    Ok(v)
}

fn q_between(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (a_txt, k) = rest(ws, 1, &["and"])?;
    let (b_txt, _) = rest(ws, k + 1, &[])?;
    let a = cx.things(&a_txt)?;
    let b = cx.things(&b_txt)?;
    let tol = ws.num("tol")?.unwrap_or(cx.d.rules.pen_tol);
    let mut geo = cx.geo();
    let v = relate::between(&mut geo, &a, &b, tol);
    let mut out = vec![format!(
        "between {} and {}: {} thing(s) exact (convex hull of both, depth > {})",
        a_txt,
        b_txt,
        v.len(),
        len(tol)
    )];
    for (o, d) in v {
        out.push(format!("{} {} deep", cx.name(o), len(d)));
    }
    Ok(out)
}

fn q_in_way(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    // in way of <door> | in way of corridor from A [via B ...] to C width=..
    if ws.w.get(1).map(String::as_str) != Some("way")
        || ws.w.get(2).map(String::as_str) != Some("of")
    {
        return err(
            "BAD_ARG",
            "in way of <door> | in way of corridor from A to B width=0.9m",
        );
    }
    if ws.w.get(3).map(String::as_str) == Some("corridor") {
        let mut pts = Vec::new();
        let mut ends = Vec::new();
        let mut k = 4;
        while k < ws.w.len() {
            let kw = ws.w[k].as_str();
            if !matches!(kw, "from" | "via" | "to") {
                return err(
                    "BAD_ARG",
                    format!("corridor: expected from/via/to, got '{kw}'"),
                );
            }
            let (p, k2) = rest(ws, k + 1, &["from", "via", "to"])?;
            let id = cx.one(&p)?;
            // Footprint centre at the thing's base (the floor it stands on).
            let c = match cx.d.bounds(id) {
                Some((lo, hi)) => {
                    let u = (lo + hi) * 0.5;
                    cx.d.rules.from_up(V3::new(u.x, u.y, lo.z))
                }
                None => cx.g.node(id).params.pose.translation,
            };
            pts.push(c);
            if kw != "via" {
                ends.extend(things_of(cx.g, id));
            }
            k = k2;
        }
        if pts.len() < 2 {
            return err("BAD_ARG", "corridor from A to B");
        }
        let width = ws
            .num("width")?
            .ok_or_else(|| QErr("MISSING", "corridor width is missing: width=0.9m".into()))?;
        let height = ws.num("height")?.unwrap_or(2.0);
        let mut ex: HashSet<NodeId> = ends.into_iter().collect();
        // Floors under the path never obstruct; the corridor starts 2 cm above the floor.
        let mut geo = cx.geo();
        let blocks = relate::corridor(&mut geo, &pts, width, height, &ex);
        ex.clear();
        let mut v = vec![format!(
            "corridor {} wide, {} legs: {} obstruction(s) exact",
            len(width),
            pts.len() - 1,
            blocks.len()
        )];
        for b in blocks {
            v.push(format!(
                "{} {} into it -> move {} by {}",
                cx.name(b.id),
                len(b.depth),
                cx.name(b.id),
                fmt::by(b.out)
            ));
        }
        return Ok(v);
    }
    let (d_txt, _) = rest(ws, 3, &[])?;
    let door = cx.one(&d_txt)?;
    let open = ws.num("open")?.unwrap_or(std::f64::consts::FRAC_PI_2);
    let step = (2.0f64).to_radians();
    let mut geo = cx.geo();
    let Some((sw, chord)) = relate::door_swing(&mut geo, door, open, step) else {
        return err(
            "MISSING",
            format!("{d_txt}: no leaf geometry with a horizontal axis"),
        );
    };
    let clear = sw.iter().filter(|s| s.blocks.is_empty()).count();
    let mut v = vec![format!(
        "{} leaf swing to {} (4 ways: hinge -/+ end, opens -/+ side): {clear} clear, ±{} sampled",
        cx.name(door),
        deg(open),
        len(chord)
    )];
    for s in &sw {
        let tag = format!(
            "hinge {} opens {}",
            if s.hinge_plus { "+" } else { "-" },
            if s.side_plus { "+" } else { "-" }
        );
        if s.blocks.is_empty() {
            v.push(format!("{tag}: clear"));
        } else {
            let b: Vec<String> = s
                .blocks
                .iter()
                .take(3)
                .map(|b| {
                    format!(
                        "{} {} -> move by {}",
                        cx.name(b.id),
                        len(b.depth),
                        fmt::by(b.out)
                    )
                })
                .collect();
            v.push(format!("{tag}: {}", b.join("; ")));
        }
    }
    Ok(v)
}

fn q_reach(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (x_txt, k) = rest(ws, 1, &["by", "from"])?;
    let target = cx.one(&x_txt)?;
    let mut region = None;
    let mut who = String::from("a person");
    let mut k = k;
    while k < ws.w.len() {
        let kw = ws.w[k].clone();
        let (p, k2) = rest(ws, k + 1, &["by", "from"])?;
        let id = cx.one(&p)?;
        let r = relate::actor_region(cx.g, cx.d, id)
            .ok_or_else(|| QErr("MISSING", format!("{p} has no position or extent")))?;
        if kw == "by" {
            who = cx.name(id);
            if region.is_none() {
                region = Some(r);
            }
        } else {
            region = Some(r);
        }
        k = k2;
    }
    let Some((lo, hi)) = region else {
        return err(
            "MISSING",
            "a standing region is missing: reach X by <actor> | from <region>",
        );
    };
    let arm = ws.num("arm")?.unwrap_or(0.7);
    let shoulder = ws.num("shoulder")?.unwrap_or(1.45);
    let mut geo = cx.geo();
    let (m, pt_t, pt_s) = relate::reach(&mut geo, target, lo, hi, shoulder, arm)
        .ok_or_else(|| QErr("NO_GEOMETRY", format!("{x_txt} has no geometry")))?;
    let mut v = vec![format!(
        "{} {} reach {}: margin {} exact (arm {}, shoulder {})",
        who,
        if m >= 0.0 { "can" } else { "cannot" },
        cx.name(target),
        len(m),
        len(arm),
        len(shoulder)
    )];
    if m < 0.0 {
        let d = (pt_s - pt_t).normalize_or(V3::Z) * (-m + 0.005);
        v.push(format!("-> move {} by {}", cx.name(target), fmt::by(d)));
    }
    Ok(v)
}

fn q_uses(cx: &mut Cx, ws: &Words, depends: bool) -> QR<Vec<String>> {
    let k = if ws.w.get(1).map(String::as_str) == Some("on") {
        2
    } else {
        1
    };
    let (a_txt, _) = rest(ws, k, &[])?;
    let a = cx.one(&a_txt)?;
    let mut geo = cx.geo();
    let v = if depends {
        relate::depends(&mut geo, a)
    } else {
        relate::uses(cx.g, a)
    };
    let mut out = vec![format!(
        "{} {}: {}",
        if depends { "depends on" } else { "uses" },
        cx.name(a),
        v.len()
    )];
    for (n, why) in v {
        out.push(format!("{} ({why})", cx.name(n)));
    }
    Ok(out)
}

fn q_view(cx: &mut Cx, ws: &Words, verb: &str) -> QR<Vec<String>> {
    let width = ws.num("res")?.map_or(160, |x| x as u32).clamp(16, 1024);
    if verb == "sees" {
        let (c_txt, _) = rest(ws, 1, &[])?;
        let c = cx.one(&c_txt)?;
        let cam = view::camera(cx.g, c, width).map_err(|e| QErr("NOT_CAMERA", e))?;
        let mut geo = cx.geo();
        let s = view::sees(&mut geo, &cam);
        let mut v = vec![format!(
            "{} sees {} things at {}x{} px (share ±boundary/2): background {}",
            cx.name(c),
            s.shares.len(),
            cam.resolution[0],
            cam.resolution[1],
            pct(s.background)
        )];
        for (k, (id, sh)) in s.shares.iter().enumerate() {
            v.push(format!("{} {} ±{}", cx.name(*id), pct(*sh), pct(s.err[k])));
        }
        return Ok(v);
    }
    let (x_txt, k) = rest(ws, 1, &["in", "from"])?;
    let (c_txt, _) = rest(ws, k + 1, &[])?;
    let x = cx.one(&x_txt)?;
    let c = cx.one(&c_txt)?;
    let cam = view::camera(cx.g, c, width).map_err(|e| QErr("NOT_CAMERA", e))?;
    let mut geo = cx.geo();
    let vis = view::visibility(&mut geo, &cam, x);
    let mut v = vec![format!(
        "{} in {}: {} of frame ±{}, in frame {}, visible {} ({}x{} px)",
        cx.name(x),
        cx.name(c),
        pct(vis.share),
        pct(vis.err),
        pct(vis.in_frame),
        pct(vis.visible),
        cam.resolution[0],
        cam.resolution[1]
    )];
    if !vis.hidden_by.is_empty() {
        let h: Vec<String> = vis
            .hidden_by
            .iter()
            .take(if verb == "hides" { 8 } else { 3 })
            .map(|(o, f)| format!("{} {}", cx.name(*o), pct(*f)))
            .collect();
        v.push(format!("hidden by: {}", h.join(", ")));
    } else if verb == "hides" {
        v.push("hidden by nothing".into());
    }
    if vis.alone_px == 0 {
        v.push(if vis.in_frame == 0.0 {
            "out of frame".into()
        } else {
            "smaller than a pixel at this res".into()
        });
    }
    Ok(v)
}

fn q_compare(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (a_txt, k) = rest(ws, 1, &["with", "to", "and"])?;
    let (b_txt, _) = rest(ws, k + 1, &[])?;
    let split = |t: &str| -> (String, Option<u64>) {
        match t.rsplit_once("@r") {
            Some((p, r)) if r.parse::<u64>().is_ok() => (p.to_string(), r.parse().ok()),
            _ => (t.to_string(), None),
        }
    };
    let (ap, ar) = split(&a_txt);
    let (bp, br) = split(&b_txt);
    let side = |p: &str, r: Option<u64>, cx: &mut Cx| -> QR<compare::Facts> {
        match r {
            None => {
                let id = cx.one(p)?;
                Ok(compare::facts(cx.g, cx.d, id))
            }
            Some(rev) => {
                let f = cx.at_rev.ok_or_else(|| {
                    QErr(
                        "MISSING",
                        "this session cannot rebuild earlier revisions".into(),
                    )
                })?;
                let old = f(rev).ok_or_else(|| QErr("BAD_ARG", format!("no revision r{rev}")))?;
                let id = old
                    .resolve(p)
                    .map_err(|m| QErr("UNKNOWN_NAME", format!("at r{rev}: {}", m.text())))?;
                let mut d = Derived::new(&old, cx.d.rules.clone());
                Ok(compare::facts(&old, &mut d, id))
            }
        }
    };
    let fa = side(&ap, ar, cx)?;
    let fb = side(&bp, br, cx)?;
    let same = ap == bp;
    let diff = compare::diff(&fa, &fb, same);
    let mut v = vec![format!(
        "compare {a_txt} with {b_txt}: {}",
        if diff.is_empty() {
            "no difference in size, shape, mass, material, structure".to_string()
        } else {
            format!("{} difference(s)", diff.len())
        }
    )];
    v.extend(diff);
    Ok(v)
}

/// Kind check used by callers that route statements.
pub fn is_camera(g: &Graph, id: NodeId) -> bool {
    g.node(id).kind == Kind::Camera
}

/// Token size of a reply's lines (estimate used for budgets).
pub fn tokens(lines: &[String]) -> usize {
    lines.iter().map(|l| estimate(l) + 1).sum()
}

/// All live things (for references and benchmarks).
pub fn all_things(g: &Graph) -> Vec<NodeId> {
    (0..g.nodes.len() as u32)
        .map(NodeId)
        .filter(|&i| is_thing(g, i))
        .collect()
}

/// The things of the words from `from` on, or every thing of the world.
fn set_of(cx: &mut Cx, ws: &Words, from: usize, stops: &[&str]) -> QR<(Vec<NodeId>, usize)> {
    let (s, k) = ws.span(from, stops);
    if s.is_empty() {
        return Ok((things_of(cx.g, cx.g.root), k));
    }
    Ok((cx.things(&s)?, k))
}

fn q_outliers(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (ids, k) = set_of(cx, ws, 1, &["by"])?;
    let attrs = sets::parse_attrs(
        ws.w.get(k + 1)
            .map(String::as_str)
            .filter(|_| k < ws.w.len()),
    );
    if attrs.is_empty() {
        return err(
            "BAD_ARG",
            "by size,mass,material,tilt,facing,height,spacing,room,roomtype",
        );
    }
    let v = sets::outliers(cx, &ids, &attrs);
    let groups = sets::n_groups(cx.g, &ids);
    Ok(sets::outlier_lines(cx, &v, groups, ids.len()))
}

fn q_attachments(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (ids, _) = set_of(cx, ws, 1, &[])?;
    let v = sets::attachments(cx, &ids);
    let tol = cx.d.rules.contact_tol;
    // A thing with several targets (a cable's `connects`) is loose when it touches none.
    let mut by: std::collections::BTreeMap<(NodeId, &str), Vec<(NodeId, f64)>> = Default::default();
    for (i, key, t, d) in &v {
        by.entry((*i, key)).or_default().push((*t, *d));
    }
    let bad: Vec<_> = by
        .iter()
        .filter(|(_, ts)| ts.iter().all(|x| x.1 > tol))
        .collect();
    let mut l = vec![format!(
        "attachments: {} declared, {} touching none of their targets (gap > {})",
        by.len(),
        bad.len(),
        len(tol)
    )];
    for ((i, key), ts) in bad {
        let t: Vec<String> = ts
            .iter()
            .map(|(t, d)| format!("{} gap {}", cx.name(*t), len(*d)))
            .collect();
        l.push(format!(
            "{} {key}: {} conf {}",
            cx.name(*i),
            t.join(", "),
            trim(sets::calibrated("attachment"), 2)
        ));
    }
    Ok(l)
}

fn q_loads(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (ids, _) = set_of(cx, ws, 1, &[])?;
    let mut v = sets::loads(cx, &ids);
    v.sort_by(|a, b| (b.1 / b.2).total_cmp(&(a.1 / a.2)));
    let over = v.iter().filter(|x| x.1 > x.2).count();
    let mut l = vec![format!(
        "loads: {} rated things, {over} over their limit (load carried through supports)",
        v.len()
    )];
    for (t, load, lim, which, top) in v {
        // Moving the largest contributor off, when that alone brings the load under the limit:
        // onto the nearest free support within reach that can carry it.
        let fix = match top {
            Some((x, k)) if load > lim && load - k <= lim => {
                let floor = sets::floor_under(cx, x).map_or(cx.d.rules.ground, |f| f.1);
                let lim_up = floor + sets::reach_limit(cx, x);
                sets::free_spot(cx, x, lim_up, &[t])
                    .map(|(_, d)| format!(" -> world move {} by {}", cx.name(x), sets::vec_txt(d)))
            }
            _ => None,
        }
        .unwrap_or_default();
        let most = match top {
            Some((x, k)) if load > lim => format!(
                " OVER; largest share {} from {}{fix} conf {}",
                pct(k / load),
                cx.name(x),
                trim(sets::calibrated("load"), 2)
            ),
            _ if load > lim => format!(" OVER conf {}", trim(sets::calibrated("load"), 2)),
            _ => String::new(),
        };
        l.push(format!(
            "{} {which}: {} of {} ({}){most}",
            cx.name(t),
            kg(load),
            kg(lim),
            pct(load / lim.max(1e-9)),
        ));
    }
    Ok(l)
}

fn q_entry(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    let (ids, _) = set_of(cx, ws, 1, &[])?;
    let mut fits = Vec::new();
    let mut l = Vec::new();
    let mut none = 0;
    for i in ids {
        match sets::entry(cx, i) {
            None => none += 1,
            Some((ok, m, d, t)) => {
                if ok {
                    fits.push(i);
                } else {
                    l.push(format!(
                        "{} cannot pass {}: {} (short by {}) conf {}",
                        cx.name(i),
                        cx.name(d),
                        t.rsplit_once("; conf ").map_or(t.as_str(), |x| x.0),
                        len(-m),
                        t.rsplit_once("; conf ").map_or("0.5", |x| x.1)
                    ));
                }
            }
        }
    }
    l.insert(
        0,
        format!(
            "entry: {} do not fit through any way into their room, {} fit, {none} in rooms with no way found",
            l.len(),
            fits.len()
        ),
    );
    Ok(l)
}

fn q_agg(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    // agg F ATTR of SELECTOR [by kind|parent] [top K]
    let f = ws.w.get(1).cloned().unwrap_or_default();
    let a = ws.w.get(2).cloned().unwrap_or_default();
    if ws.w.get(3).map(String::as_str) != Some("of") {
        return err(
            "BAD_ARG",
            "agg count|sum|mean|min|max|median <attr> of <selector> [by kind|parent] [top K]",
        );
    }
    let (ids, k) = set_of(cx, ws, 4, &["by", "top"])?;
    let mut k = k;
    let mut by = None;
    let mut top = 12usize;
    while k < ws.w.len() {
        match ws.w[k].as_str() {
            "by" => by = ws.w.get(k + 1).map(String::as_str),
            "top" => top = ws.w.get(k + 1).and_then(|x| x.parse().ok()).unwrap_or(top),
            _ => {}
        }
        k += 2;
    }
    let mut v = sets::agg(cx, &ids, &f, &a, by).map_err(|m| QErr("BAD_ARG", m))?;
    v.sort_by(|x, y| y.2.total_cmp(&x.2));
    let n = v.len();
    let mut l = vec![format!("{f} {a}: {n} group(s) of {} things", ids.len())];
    for (g, c, x) in v.into_iter().take(top) {
        l.push(format!("{g} {} (n={c})", trim(x, 4)));
    }
    if n > top {
        l.push(format!("... {} more groups (top {})", n - top, n));
    }
    Ok(l)
}

fn q_top(cx: &mut Cx, ws: &Words) -> QR<Vec<String>> {
    // top K <selector> by <attr> [asc]
    let kk: usize =
        ws.w.get(1)
            .and_then(|x| x.parse().ok())
            .ok_or_else(|| QErr("BAD_ARG", "top K <selector> by <attr> [asc]".into()))?;
    let (ids, k) = set_of(cx, ws, 2, &["by"])?;
    let a =
        ws.w.get(k + 1)
            .cloned()
            .ok_or_else(|| QErr("BAD_ARG", "top K <selector> by <attr> [asc]".into()))?;
    let asc = ws.w.get(k + 2).map(String::as_str) == Some("asc");
    let mut v = Vec::new();
    for i in ids {
        if let Some(x) = sets::attr(cx, i, &a) {
            v.push((i, x));
        } else if !matches!(a.as_str(), "height" | "top" | "volume" | "density") {
            return err(
                "BAD_ARG",
                format!("unknown attribute '{a}' (attributes: {})", sets::ATTR_NAMES),
            );
        }
    }
    v.sort_by(|x, y| {
        if asc {
            x.1.total_cmp(&y.1)
        } else {
            y.1.total_cmp(&x.1)
        }
    });
    let mut l = vec![format!(
        "top {kk} of {} by {a}{}",
        v.len(),
        if asc { " (ascending)" } else { "" }
    )];
    for (i, x) in v.into_iter().take(kk) {
        l.push(format!("{} {}", cx.name(i), trim(x, 4)));
    }
    Ok(l)
}
