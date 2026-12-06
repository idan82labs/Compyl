//! Selectors: many nodes in a few tokens.
//!
//! ```text
//! selector := source ["in" path] ["where" cond ("and" cond)*]
//! source   := "all" | "things" | <kind plural> (parts uses groups ...) | <flag>
//!           | <path or glob> (car//bolt_*, rack_3, bolts[7]) | "@q<N>" (a handle)
//!           | "things on" <path> (resting on it)
//! cond     := key op value | flag
//! key      := kind name stem material mass size x y z height tris role finding part
//! op       := = != > < >= <=          (name/stem/material/part: = and != with globs)
//! value    := number with optional unit (kg g m cm mm, k = 1000) or a word
//! flag     := unsupported floating failing warning finding changed touched dynamic static
//! ```
//!
//! `unsupported` means FLOATING or UNSUPPORTED; `failing`/`warning` any FAIL/WARN finding.
//! Conditions on findings and flags walk only the subtrees whose tallies are non-zero, so
//! they cost what they find, not the size of the world.

use std::collections::HashSet;

use super::derive::{is_thing, Derived};
use super::project::Salience;
use super::store::{glob_match, stem, Graph, Kind, NodeId};
use crate::types::{BodyKind, Severity};

/// Where candidates come from.
#[derive(Clone, Debug, PartialEq)]
pub enum Source {
    All,
    Things,
    Kind(Kind),
    Path(String),
    Handle(u32),
    On(String),
}

#[derive(Clone, Debug, PartialEq)]
pub enum Cond {
    Cmp {
        key: String,
        op: String,
        val: String,
    },
    Flag(String),
}

/// A parsed selector.
#[derive(Clone, Debug, PartialEq)]
pub struct Selector {
    pub source: Source,
    pub scope: Option<String>,
    pub conds: Vec<Cond>,
    /// Canonical text (re-evaluated for handles).
    pub text: String,
}

pub const FLAGS: [&str; 9] = [
    "unsupported",
    "floating",
    "failing",
    "warning",
    "finding",
    "changed",
    "touched",
    "dynamic",
    "static",
];

pub const KEYS: [&str; 14] = [
    "kind", "name", "stem", "material", "mass", "size", "x", "y", "z", "height", "tris", "role",
    "finding", "part",
];

/// Whether a word starts a selector (used to route `ask` statements).
pub fn is_selector_start(w: &str) -> bool {
    w == "all"
        || w == "things"
        || w.starts_with("@q")
        || FLAGS.contains(&w)
        || w.contains('/')
        || w.contains('*')
        || w.contains('[')
        || (Kind::parse(w).is_some() && w.ends_with('s'))
}

fn ops(s: &str) -> Option<(String, String, String)> {
    for op in [">=", "<=", "!=", "=", ">", "<"] {
        if let Some(i) = s.find(op) {
            let (k, v) = (&s[..i], &s[i + op.len()..]);
            if !k.is_empty() && !v.is_empty() {
                return Some((k.to_ascii_lowercase(), op.to_string(), v.to_string()));
            }
        }
    }
    None
}

/// Parses a selector text.
pub fn parse(text: &str) -> Result<Selector, String> {
    let w: Vec<&str> = text.split_whitespace().collect();
    if w.is_empty() {
        return Err("empty selector; e.g. `parts where material=steel and mass>1kg`".into());
    }
    let mut i = 1;
    let source = match w[0] {
        "all" | "nodes" => Source::All,
        "things" if w.get(1) == Some(&"on") => {
            let t = w
                .get(2)
                .ok_or("`things on` needs a path, e.g. `things on shelf_2`")?;
            i = 3;
            Source::On((*t).to_string())
        }
        "things" => Source::Things,
        h if h.starts_with("@q") => Source::Handle(
            h[2..]
                .parse()
                .map_err(|_| format!("bad handle '{h}'; handles look like @q7"))?,
        ),
        f if FLAGS.contains(&f) => {
            i = 1;
            Source::Things
        }
        k if Kind::parse(k).is_some() && k.ends_with('s') && !k.contains('/') => {
            Source::Kind(Kind::parse(k).ok_or("kind")?)
        }
        p => Source::Path(p.to_string()),
    };
    let mut conds = Vec::new();
    if FLAGS.contains(&w[0]) {
        conds.push(Cond::Flag(w[0].to_string()));
    }
    let mut scope = None;
    if w.get(i) == Some(&"in") {
        scope = Some(
            w.get(i + 1)
                .ok_or("`in` needs a path, e.g. `things in kitchen`")?
                .to_string(),
        );
        i += 2;
    }
    if i < w.len() {
        if w[i] != "where" {
            return Err(format!(
                "expected 'where' after the source, got '{}'; e.g. `things in kitchen where mass>1kg`",
                w[i]
            ));
        }
        i += 1;
        let mut expect_cond = true;
        while i < w.len() {
            let t = w[i];
            i += 1;
            if !expect_cond {
                if t != "and" {
                    return Err(format!("expected 'and' between conditions, got '{t}'"));
                }
                expect_cond = true;
                continue;
            }
            expect_cond = false;
            if let Some((k, op, v)) = ops(t) {
                if !KEYS.contains(&k.as_str()) {
                    return Err(format!(
                        "unknown key '{k}'{}; keys: {}",
                        crate::surface::names::hint(&k, KEYS.iter().copied()),
                        KEYS.join(" ")
                    ));
                }
                conds.push(Cond::Cmp { key: k, op, val: v });
            } else if FLAGS.contains(&t) {
                conds.push(Cond::Flag(t.to_string()));
            } else {
                return Err(format!(
                    "'{t}' is not a condition{}; use key=value (keys: {}) or a flag ({})",
                    crate::surface::names::hint(t, FLAGS.iter().copied()),
                    KEYS.join(" "),
                    FLAGS.join(" ")
                ));
            }
        }
        if expect_cond {
            return Err("a condition must follow 'where'/'and'".into());
        }
    }
    Ok(Selector {
        source,
        scope,
        conds,
        text: w.join(" "),
    })
}

/// A number with an optional unit: `1kg 500g 2m 30cm 5mm 1k 2.5`.
pub fn num_unit(v: &str) -> Option<f64> {
    let units = [
        ("kg", 1.0),
        ("mm", 0.001),
        ("cm", 0.01),
        ("g", 0.001),
        ("m", 1.0),
        ("k", 1000.0),
    ];
    for (u, f) in units {
        if let Some(x) = v.strip_suffix(u) {
            if let Ok(n) = x.parse::<f64>() {
                return Some(n * f);
            }
        }
    }
    v.parse().ok()
}

fn cmp_num(x: f64, op: &str, y: f64) -> bool {
    match op {
        "=" => (x - y).abs() <= 1e-9_f64.max(y.abs() * 1e-6),
        "!=" => (x - y).abs() > 1e-9_f64.max(y.abs() * 1e-6),
        ">" => x > y,
        "<" => x < y,
        ">=" => x >= y,
        "<=" => x <= y,
        _ => false,
    }
}

fn cmp_txt(x: &str, op: &str, y: &str) -> bool {
    let m = glob_match(y, x) || x.eq_ignore_ascii_case(y);
    match op {
        "=" => m,
        "!=" => !m,
        _ => false,
    }
}

/// Context of an evaluation.
pub struct Ctx<'a> {
    pub g: &'a Graph,
    pub d: &'a mut Derived,
    pub s: &'a dyn Salience,
    /// Resolves a handle number to its current members.
    pub handle: &'a dyn Fn(u32) -> Option<Vec<NodeId>>,
}

fn needs_findings(c: &Cond) -> bool {
    match c {
        Cond::Flag(f) => matches!(
            f.as_str(),
            "unsupported" | "floating" | "failing" | "warning" | "finding"
        ),
        Cond::Cmp { key, op, .. } => key == "finding" && op == "=",
    }
}

/// Evaluates a selector; members in graph pre-order.
pub fn eval(cx: &mut Ctx, sel: &Selector) -> Result<Vec<NodeId>, String> {
    let g = cx.g;
    let scope = match &sel.scope {
        Some(p) => Some(g.resolve(p).map_err(|m| m.text())?),
        None => None,
    };
    let finding_driven = sel.conds.iter().any(needs_findings);
    let mut cands: Vec<NodeId> = match &sel.source {
        Source::Handle(h) => (cx.handle)(*h).ok_or_else(|| format!("no handle @q{h}"))?,
        Source::Path(p) => {
            let v = g.glob(p);
            if v.is_empty() {
                let miss = g.resolve(p).err().map(|m| m.text());
                return Err(miss.unwrap_or_else(|| format!("nothing matches '{p}'")));
            }
            v
        }
        Source::On(p) => {
            let t = g.resolve(p).map_err(|m| m.text())?;
            let mut near = Vec::new();
            if let Some((lo, hi)) = cx.d.bounds(t) {
                let _ = (lo, hi);
            }
            // Things resting on t are t's dependents (computed lazily from t's neighbours).
            let root = scope.unwrap_or(g.root);
            for x in things_under(g, root) {
                if cx.d.local(g, x).supports.contains(&t) {
                    near.push(x);
                }
            }
            near
        }
        _ if finding_driven => {
            let mut fs = Vec::new();
            cx.d.findings_under(g, scope.unwrap_or(g.root), &mut fs);
            let mut seen = HashSet::new();
            let mut v: Vec<NodeId> = fs
                .into_iter()
                .map(|f| f.subject)
                .filter(|x| seen.insert(*x))
                .collect();
            v.sort_by_cached_key(|&x| g.order_key(x));
            v
        }
        Source::All => {
            let root = scope.unwrap_or(g.root);
            g.descendants(root)
        }
        Source::Things => things_under(g, scope.unwrap_or(g.root)),
        Source::Kind(k) => {
            let root = scope.unwrap_or(g.root);
            g.descendants(root)
                .into_iter()
                .filter(|&x| g.node(x).kind == *k && !g.node(x).library)
                .collect()
        }
    };
    if let (Some(sc), Source::Path(_) | Source::Handle(_)) = (scope, &sel.source) {
        cands.retain(|&x| g.contains(sc, x));
    }
    if finding_driven && matches!(sel.source, Source::Kind(_)) {
        if let Source::Kind(k) = sel.source {
            cands.retain(|&x| g.node(x).kind == k);
        }
    }
    let mut out = Vec::new();
    for x in cands {
        if !g.node(x).alive {
            continue;
        }
        let mut ok = true;
        for c in &sel.conds {
            if !test(cx, x, c)? {
                ok = false;
                break;
            }
        }
        if ok {
            out.push(x);
        }
    }
    Ok(out)
}

fn things_under(g: &Graph, root: NodeId) -> Vec<NodeId> {
    g.descendants(root)
        .into_iter()
        .filter(|&x| is_thing(g, x))
        .collect()
}

fn test(cx: &mut Ctx, x: NodeId, c: &Cond) -> Result<bool, String> {
    let g = cx.g;
    let n = g.node(x);
    Ok(match c {
        Cond::Flag(f) => match f.as_str() {
            "unsupported" | "floating" => {
                let fs = cx.d.findings_of(g, x);
                fs.iter().any(|f| {
                    f.code == "FLOATING"
                        || (f.code == "UNSUPPORTED" && c != &Cond::Flag("floating".into()))
                })
            }
            "failing" => {
                cx.d.findings_of(g, x)
                    .iter()
                    .any(|f| f.sev == Severity::Fail)
            }
            "warning" => {
                cx.d.findings_of(g, x)
                    .iter()
                    .any(|f| f.sev == Severity::Warn)
            }
            "finding" => !cx.d.findings_of(g, x).is_empty(),
            "changed" => cx.s.changed(x).is_some(),
            "touched" => cx.s.touched(x),
            "dynamic" => n.params.role == Some(BodyKind::Dynamic),
            "static" => is_thing(g, x) && n.params.role != Some(BodyKind::Dynamic),
            _ => false,
        },
        Cond::Cmp { key, op, val } => {
            let num = |v: &str| {
                num_unit(v).ok_or_else(|| format!("'{v}' is not a number (units: kg g m cm mm k)"))
            };
            match key.as_str() {
                "kind" => {
                    cmp_txt(n.kind.word(), op, val)
                        || Kind::parse(val).is_some_and(|k| (k == n.kind) == (op == "="))
                }
                "name" => cmp_txt(&n.name, op, val),
                "stem" => cmp_txt(stem(&n.name), op, val),
                "material" => cmp_txt(n.params.material.as_deref().unwrap_or("-"), op, val),
                "role" => cmp_txt(
                    n.params
                        .role
                        .map_or("-", crate::surface::session::kind_text),
                    op,
                    val,
                ),
                "part" => match n.params.part {
                    Some(p) => cmp_txt(&g.node(p).name, op, val),
                    None => op == "!=",
                },
                "finding" => {
                    let fs = cx.d.findings_of(g, x);
                    let any = fs
                        .iter()
                        .any(|f| cmp_txt(f.code, "=", &val.to_ascii_uppercase()));
                    if op == "=" {
                        any
                    } else {
                        !any
                    }
                }
                "mass" => cmp_num(cx.d.agg(g, x).mass, op, num(val)?),
                "tris" => cmp_num(cx.d.agg(g, x).tris as f64, op, num(val)?),
                "size" | "x" | "y" | "z" | "height" => {
                    let Some((lo, hi)) = cx.d.agg(g, x).bounds else {
                        return Ok(false);
                    };
                    let c = cx.d.rules.from_up((lo + hi) * 0.5);
                    let v = match key.as_str() {
                        "size" => (hi - lo).max_element(),
                        "x" => c.x,
                        "y" => c.y,
                        "z" => c.z,
                        _ => lo.z,
                    };
                    cmp_num(v, op, num(val)?)
                }
                _ => false,
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses() {
        let s = parse("parts where material=steel and mass>1kg").expect("parse");
        assert_eq!(s.source, Source::Kind(Kind::Part));
        assert_eq!(s.conds.len(), 2);
        let s = parse("things on shelf_2").expect("parse");
        assert_eq!(s.source, Source::On("shelf_2".into()));
        let s = parse("unsupported").expect("parse");
        assert_eq!(s.conds, vec![Cond::Flag("unsupported".into())]);
        let s = parse("@q7 where tris>1k").expect("parse");
        assert_eq!(s.source, Source::Handle(7));
        assert!(parse("things where colour=red").is_err());
        assert_eq!(num_unit("1k"), Some(1000.0));
        assert_eq!(num_unit("500g"), Some(0.5));
    }
}
