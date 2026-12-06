//! Forma-Pipe: Declarative pipeline modeling dialect (`name = prim(...) | op(...)`).
//!
//! Grammar overview:
//!   stmt  := ID '=' expr | expr
//!   expr  := pipe_item ('|' pipe_item)*
//!   item  := call | ID | scalar_expr | tuple | list
//!   call  := ID '(' [arg (',' arg)*] ')'
//!   arg   := [ID '='] expr

use forma_core::boolean::BoolOp;
use forma_core::math::{Aabb, Vec3};
use forma_core::model::{self as fm, Connector, Mat3, RelationRec};
use forma_core::selector::{EdgeSelector, FaceSelector};
use forma_core::{PolyMesh, Scene};
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::PI;

#[derive(Default, Clone)]
struct ArgNames {
    pos: Vec<Option<String>>,
    kw: HashMap<String, String>,
}

type ParsedCallArgs = (Vec<Val>, HashMap<String, Val>, ArgNames);

#[derive(Debug, Clone, PartialEq)]
enum Tok {
    Ident(String),
    Num(f64),
    Str(String),
    LParen,
    RParen,
    LBracket,
    RBracket,
    Comma,
    Eq,
    Pipe,
    Plus,
    Minus,
    Star,
    Slash,
    /// `.` between names: `part.connector`.
    Dot,
    /// `..` in ranges: `40mm..55mm`.
    DotDot,
    /// A number with a unit suffix written without a space: `46mm`, `150ml`.
    NumUnit(f64, String),
    Newline,
    Eof,
}

impl Tok {
    fn describe(&self) -> String {
        match self {
            Tok::Ident(s) => format!("identifier '{s}'"),
            Tok::Num(v) => format!("number '{v}'"),
            Tok::Str(s) => format!("string \"{s}\""),
            Tok::LParen => "'('".into(),
            Tok::RParen => "')'".into(),
            Tok::LBracket => "'['".into(),
            Tok::RBracket => "']'".into(),
            Tok::Comma => "','".into(),
            Tok::Eq => "'='".into(),
            Tok::Pipe => "'|'".into(),
            Tok::Plus => "'+'".into(),
            Tok::Minus => "'-'".into(),
            Tok::Star => "'*'".into(),
            Tok::Slash => "'/'".into(),
            Tok::Dot => "'.'".into(),
            Tok::DotDot => "'..'".into(),
            Tok::NumUnit(v, u) => format!("number '{v}{u}'"),
            Tok::Newline => "end of line".into(),
            Tok::Eof => "end of input".into(),
        }
    }
}

fn tokenize(src: &str) -> Result<Vec<(Tok, usize)>, String> {
    let mut out = Vec::new();
    let chars: Vec<char> = src.chars().collect();
    let mut i = 0;
    let mut line = 1usize;
    let mut depth = 0i32;

    while i < chars.len() {
        let c = chars[i];
        if c == ' ' || c == '\t' || c == '\r' {
            i += 1;
            continue;
        }
        if c == '\\' && i + 1 < chars.len() && chars[i + 1] == '\n' {
            i += 2;
            line += 1;
            continue;
        }
        if c == '#' || (c == '/' && i + 1 < chars.len() && chars[i + 1] == '/') {
            while i < chars.len() && chars[i] != '\n' {
                i += 1;
            }
            continue;
        }
        if c == '\n' {
            line += 1;
            i += 1;
            if depth == 0 {
                // Consume the entire contiguous run of whitespace/newlines/comments in O(N) total
                // time; if the next real character is '|', suppress the newline (multi-line pipe).
                while i < chars.len() {
                    if chars[i] == '\n' {
                        line += 1;
                        i += 1;
                    } else if chars[i] == ' ' || chars[i] == '\t' || chars[i] == '\r' {
                        i += 1;
                    } else if chars[i] == '#'
                        || (chars[i] == '/' && i + 1 < chars.len() && chars[i + 1] == '/')
                    {
                        while i < chars.len() && chars[i] != '\n' {
                            i += 1;
                        }
                    } else {
                        break;
                    }
                }
                if i < chars.len() && chars[i] == '|' {
                    continue;
                }
                out.push((Tok::Newline, line));
            }
            continue;
        }
        match c {
            '(' => { depth += 1; out.push((Tok::LParen, line)); i += 1; }
            ')' => { depth -= 1; out.push((Tok::RParen, line)); i += 1; }
            '[' => { depth += 1; out.push((Tok::LBracket, line)); i += 1; }
            ']' => { depth -= 1; out.push((Tok::RBracket, line)); i += 1; }
            ',' => { out.push((Tok::Comma, line)); i += 1; }
            '=' => { out.push((Tok::Eq, line)); i += 1; }
            '|' => { out.push((Tok::Pipe, line)); i += 1; }
            '+' => { out.push((Tok::Plus, line)); i += 1; }
            '-' => { out.push((Tok::Minus, line)); i += 1; }
            '*' => { out.push((Tok::Star, line)); i += 1; }
            '/' => { out.push((Tok::Slash, line)); i += 1; }
            ';' => { out.push((Tok::Newline, line)); i += 1; }
            '.' if i + 1 < chars.len() && chars[i + 1] == '.' => { out.push((Tok::DotDot, line)); i += 2; }
            '.' if i + 1 < chars.len() && (chars[i + 1].is_ascii_alphabetic() || chars[i + 1] == '_' || chars[i + 1] == '+' || chars[i + 1] == '-') => {
                out.push((Tok::Dot, line));
                i += 1;
                // Connector names may be signed axes: part.+x, part.-y
                if chars[i] == '+' || chars[i] == '-' {
                    let st = i;
                    i += 1;
                    while i < chars.len() && (chars[i].is_ascii_alphanumeric() || chars[i] == '_') {
                        i += 1;
                    }
                    let name: String = chars[st..i].iter().collect();
                    out.push((Tok::Ident(name), line));
                }
            }
            '"' | '\'' => {
                let q = c;
                i += 1;
                let mut s = String::new();
                while i < chars.len() && chars[i] != q {
                    s.push(chars[i]);
                    i += 1;
                }
                if i >= chars.len() {
                    return Err(format!("line {line}: unterminated string literal"));
                }
                i += 1;
                out.push((Tok::Str(s), line));
            }
            c if c.is_ascii_digit() || (c == '.' && i + 1 < chars.len() && chars[i + 1].is_ascii_digit()) => {
                let start = i;
                while i < chars.len()
                    && (chars[i].is_ascii_digit()
                        || (chars[i] == '.' && !(i + 1 < chars.len() && chars[i + 1] == '.'))
                        || ((chars[i] == 'e' || chars[i] == 'E')
                            && i + 1 < chars.len()
                            && (chars[i + 1].is_ascii_digit() || chars[i + 1] == '+' || chars[i + 1] == '-'))
                        || ((chars[i] == '+' || chars[i] == '-')
                            && i > start
                            && (chars[i - 1] == 'e' || chars[i - 1] == 'E')))
                {
                    i += 1;
                }
                let s: String = chars[start..i].iter().collect();
                let v: f64 = s.parse().map_err(|_| format!("line {line}: invalid number '{s}'; fix: write numbers like 12, 0.5, 1e-3 or 46mm"))?;
                // Unit suffix written directly after the number: 46mm, 0.2in, 150ml.
                if i < chars.len() && chars[i].is_ascii_alphabetic() {
                    let st = i;
                    let mut j = i;
                    while j < chars.len() && (chars[j].is_ascii_alphanumeric() || chars[j] == '_') {
                        j += 1;
                    }
                    let suf: String = chars[st..j].iter().collect();
                    if unit_factor(&suf).is_some() {
                        i = j;
                        out.push((Tok::NumUnit(v, suf), line));
                        continue;
                    }
                    return Err(format!(
                        "line {line}: unknown unit '{suf}' after {s}; fix: use one of mm, cm, m, um, in, ft (lengths) or ml, l (volumes), or put a space/operator between the number and a name"
                    ));
                }
                out.push((Tok::Num(v), line));
            }
            c if c.is_ascii_alphabetic() || c == '_' => {
                let start = i;
                while i < chars.len() && (chars[i].is_ascii_alphanumeric() || chars[i] == '_') {
                    i += 1;
                }
                let s: String = chars[start..i].iter().collect();
                out.push((Tok::Ident(s), line));
            }
            _ => return Err(format!("line {line}: unexpected character '{c}'; fix: comments start with # or //, strings use quotes")),
        }
    }
    out.push((Tok::Eof, line));
    Ok(out)
}

/// Metres per unit for length suffixes; cubic metres per unit for volume suffixes (negative
/// marker: volumes are returned as `-(m³ per unit)`).
fn unit_factor(u: &str) -> Option<f64> {
    Some(match u {
        "m" => 1.0,
        "cm" => 0.01,
        "mm" => 0.001,
        "um" => 1e-6,
        "in" => 0.0254,
        "ft" => 0.3048,
        "ml" => -1e-6,
        "l" | "L" => -1e-3,
        _ => return None,
    })
}

#[derive(Debug, Clone)]
enum Val {
    Num(f64),
    Bool(bool),
    Str(String),
    List(Vec<Val>),
    Mesh(PolyMesh),
}

impl Val {
    /// Short description of what a value is, for error messages.
    fn kind(&self) -> String {
        match self {
            Val::Num(n) => format!("number {n}"),
            Val::Bool(b) => format!("bool {b}"),
            Val::Str(s) => format!("string \"{s}\""),
            Val::List(v) => format!("list of {}", v.len()),
            Val::Mesh(_) => "mesh".into(),
        }
    }
    fn as_num(&self, ctx: &str) -> Result<f64, String> {
        match self {
            Val::Num(n) => Ok(*n),
            Val::Mesh(_) => Err(format!("{ctx}: expected number, got a mesh; fix: pass a number here (a part name stands for its mesh)")),
            other => Err(format!("{ctx}: expected number, got {}; fix: pass a single number", other.kind())),
        }
    }
    fn as_bool(&self, ctx: &str) -> Result<bool, String> {
        match self {
            Val::Bool(b) => Ok(*b),
            Val::Num(n) => Ok(*n != 0.0),
            _ => Err(format!("{ctx}: expected bool")),
        }
    }
    fn as_str(&self, ctx: &str) -> Result<&str, String> {
        match self {
            Val::Str(s) => Ok(s.as_str()),
            _ => Err(format!("{ctx}: expected string")),
        }
    }
    fn as_vec3(&self, ctx: &str) -> Result<Vec3, String> {
        match self {
            Val::List(v) if v.len() == 3 => Ok(Vec3::new(
                v[0].as_num(ctx)?,
                v[1].as_num(ctx)?,
                v[2].as_num(ctx)?,
            )),
            other => Err(format!(
                "{ctx}: expected 3-tuple (x, y, z), got {}; fix: write (x, y, z)",
                other.kind()
            )),
        }
    }
    fn as_rgba(&self, ctx: &str) -> Result<[f32; 4], String> {
        match self {
            Val::List(v) if v.len() == 3 => Ok([
                v[0].as_num(ctx)? as f32,
                v[1].as_num(ctx)? as f32,
                v[2].as_num(ctx)? as f32,
                1.0,
            ]),
            Val::List(v) if v.len() == 4 => Ok([
                v[0].as_num(ctx)? as f32,
                v[1].as_num(ctx)? as f32,
                v[2].as_num(ctx)? as f32,
                v[3].as_num(ctx)? as f32,
            ]),
            _ => Err(format!("{ctx}: expected RGB (r, g, b) or RGBA (r, g, b, a) tuple")),
        }
    }
    fn as_vec3_list(&self, ctx: &str) -> Result<Vec<Vec3>, String> {
        match self {
            Val::List(v) if v.len() == 3 && matches!(v[0], Val::Num(_)) => {
                Ok(vec![self.as_vec3(ctx)?])
            }
            Val::List(items) => {
                let mut out = Vec::with_capacity(items.len());
                for it in items {
                    out.push(it.as_vec3(ctx)?);
                }
                Ok(out)
            }
            _ => Err(format!("{ctx}: expected (x,y,z) or [(x,y,z), ...]")),
        }
    }
    fn as_vec2_list(&self, ctx: &str) -> Result<Vec<(f64, f64)>, String> {
        match self {
            Val::List(items) => {
                let mut out = Vec::with_capacity(items.len());
                for it in items {
                    match it {
                        Val::List(p) if p.len() == 2 => {
                            out.push((p[0].as_num(ctx)?, p[1].as_num(ctx)?));
                        }
                        _ => return Err(format!("{ctx}: expected list of (a, b) pairs")),
                    }
                }
                Ok(out)
            }
            _ => Err(format!("{ctx}: expected list of (a, b) pairs")),
        }
    }
    fn as_mesh(&self, ctx: &str) -> Result<PolyMesh, String> {
        match self {
            Val::Mesh(m) => Ok(m.clone()),
            other => Err(format!(
                "{ctx}: expected mesh, got {}; fix: pass a part or a shape expression",
                other.kind()
            )),
        }
    }
}

const MAX_PARSE_DEPTH: usize = 128;
const MAX_BATCH_POINTS: usize = 512;
const MAX_COMP_ITERS: usize = 512;
const MAX_TOTAL_COMP_STEPS: usize = 65_536;
const MAX_MACRO_DEPTH: usize = 16;
/// Total macro calls per evaluation. Was 2,048, which a 32-point profile macro called from a
/// 10-section loft already exceeds; the real guard is the work budget below.
const MAX_MACRO_CALLS: usize = 200_000;
/// Total atoms evaluated per program run: bounds runaway macros/comprehensions (exponential
/// fan-out) with a clear error instead of a fixed call count.
const MAX_WORK_STEPS: usize = 20_000_000;

/// Count-like arguments (segs, levels, n, degree) must be whole non-negative integers.
fn whole_count(v: f64, ctx: &str) -> Result<usize, String> {
    if v.is_finite() && v >= 0.0 && v.fract() == 0.0 && v <= 1.0e9 {
        Ok(v as usize)
    } else {
        Err(format!("{ctx}: count arguments (segs, levels, n, degree) must be whole numbers >= 0 (got {v})"))
    }
}

/// Whole signed integer helper for `range(start, stop, step)` bounds.
fn whole_int(v: f64, ctx: &str) -> Result<i64, String> {
    if v.is_finite() && v.fract() == 0.0 && v.abs() <= 1.0e9 {
        Ok(v as i64)
    } else {
        Err(format!("{ctx}: range bounds/step must be finite whole integers (got {v})"))
    }
}

fn check_finite(v: f64, ctx: &str) -> Result<f64, String> {
    if v.is_finite() {
        Ok(v)
    } else {
        Err(format!("{ctx}: non-finite numeric result ({v})"))
    }
}

fn edit_distance(a: &str, b: &str) -> usize {
    let ab: Vec<char> = a.chars().collect();
    let bb: Vec<char> = b.chars().collect();
    let mut prev: Vec<usize> = (0..=bb.len()).collect();
    let mut curr = vec![0usize; bb.len() + 1];
    for (i, &ca) in ab.iter().enumerate() {
        curr[0] = i + 1;
        for (j, &cb) in bb.iter().enumerate() {
            let cost = usize::from(ca != cb);
            curr[j + 1] = (prev[j + 1] + 1).min(curr[j] + 1).min(prev[j] + cost);
        }
        std::mem::swap(&mut prev, &mut curr);
    }
    prev[bb.len()]
}

fn check_allowed_kwargs(kw: &HashMap<String, Val>, allowed: &[&str], ctx: &str) -> Result<(), String> {
    if kw.is_empty() {
        return Ok(());
    }
    let mut unknown: Vec<&str> = kw
        .keys()
        .map(|k| k.as_str())
        .filter(|k| !allowed.contains(k))
        .collect();
    if unknown.is_empty() {
        return Ok(());
    }
    unknown.sort_unstable();
    let first = unknown[0];
    let suggestion = allowed
        .iter()
        .map(|&cand| (edit_distance(first, cand), cand))
        .filter(|&(d, _)| d <= 2)
        .min_by_key(|&(d, _)| d)
        .map(|(_, cand)| format!(" — did you mean '{cand}'?"))
        .unwrap_or_default();
    if allowed.is_empty() {
        Err(format!("{ctx}: unknown keyword argument '{first}' (accepts positional arguments only)"))
    } else {
        Err(format!(
            "{ctx}: unknown keyword argument '{first}'{suggestion} (valid: {})",
            allowed.join(", ")
        ))
    }
}

fn warn_if_clamped(scene: &mut Scene, op: &str, param: &str, requested: usize, lo: usize, hi: usize) {
    if requested < lo || requested > hi {
        let clamped = requested.clamp(lo, hi);
        scene.push_warning(format!(
            "{op}: {param}={requested} clamped to {clamped} (supported range {lo}..={hi})"
        ));
    }
}

/// Closed 2D profiles (counter-clockwise, centred on the origin or `at=(x, y)`), for
/// `extrude2d`, `loft` sections and `revolve`.
fn profile_builtin(
    name: &str,
    pos: &[Val],
    kw: &HashMap<String, Val>,
    ctx: &str,
) -> Result<Vec<(f64, f64)>, String> {
    let num = |idx: usize, keys: &[&str], def: Option<f64>| -> Result<f64, String> {
        for &k in keys {
            if let Some(v) = kw.get(k) {
                return v.as_num(ctx);
            }
        }
        match (pos.get(idx), def) {
            (Some(v), _) => v.as_num(ctx),
            (None, Some(d)) => Ok(d),
            (None, None) => Err(format!(
                "{ctx}: missing argument '{}'; fix: {}",
                keys[0],
                profile_usage(name)
            )),
        }
    };
    let count = |v: f64, lo: usize, hi: usize| -> Result<usize, String> {
        let n = whole_count(v, ctx)?;
        if n < lo || n > hi {
            return Err(format!(
                "{ctx}: segment count {n} outside {lo}..{hi}; fix: pick a count in {lo}..{hi}"
            ));
        }
        Ok(n)
    };
    let positive = |v: f64, what: &str| -> Result<f64, String> {
        if v > 0.0 && v.is_finite() {
            Ok(v)
        } else {
            Err(format!(
                "{ctx}: {what} must be > 0, got {v}; fix: {}",
                profile_usage(name)
            ))
        }
    };
    let tau = std::f64::consts::TAU;
    let mut pts: Vec<(f64, f64)> = Vec::new();
    match name {
        "circle" | "ellipse" => {
            let (rx, ry, si) = if name == "circle" {
                let r = positive(num(0, &["r"], None)?, "r")?;
                (r, r, 1)
            } else {
                (
                    positive(num(0, &["rx"], None)?, "rx")?,
                    positive(num(1, &["ry"], None)?, "ry")?,
                    2,
                )
            };
            let n = count(num(si, &["segs", "segments"], Some(48.0))?, 3, 512)?;
            for i in 0..n {
                let a = tau * i as f64 / n as f64;
                pts.push((rx * a.cos(), ry * a.sin()));
            }
        }
        "rrect" => {
            let w = positive(num(0, &["w"], None)?, "w")?;
            let d = positive(num(1, &["d"], None)?, "d")?;
            let r = num(2, &["r"], Some(0.0))?;
            let n = count(num(3, &["segs", "segments"], Some(8.0))?, 1, 128)?;
            if r < 0.0 || r > 0.5 * w.min(d) + 1e-12 {
                return Err(format!("{ctx}: corner r={r} does not fit a {w}×{d} rectangle (max {}); fix: use r ≤ {}", 0.5 * w.min(d), 0.5 * w.min(d)));
            }
            let (hx, hy) = (0.5 * w - r, 0.5 * d - r);
            for (cx, cy, a0) in [
                (hx, -hy, -90.0f64),
                (hx, hy, 0.0),
                (-hx, hy, 90.0),
                (-hx, -hy, 180.0),
            ] {
                if r <= 1e-12 {
                    pts.push((cx, cy));
                    continue;
                }
                for j in 0..=n {
                    let a = (a0 + 90.0 * j as f64 / n as f64).to_radians();
                    pts.push((cx + r * a.cos(), cy + r * a.sin()));
                }
            }
        }
        "ngon" => {
            let n_sides = whole_count(num(0, &["n"], None)?, ctx)?;
            if !(3..=64).contains(&n_sides) {
                return Err(format!("{ctx}: n={n_sides} sides; fix: use 3..64 sides"));
            }
            let half = std::f64::consts::PI / n_sides as f64;
            // Circumradius R, or `flat=` (distance across flats).
            let big_r = if let Some(f) = kw.get("flat") {
                positive(f.as_num(ctx)?, "flat")? / (2.0 * half.cos())
            } else {
                positive(num(1, &["R"], None)?, "R")?
            };
            let rc = num(2, &["r"], Some(0.0))?;
            let segs = count(num(3, &["segs", "segments"], Some(6.0))?, 1, 64)?;
            // Default: a flat faces +x (start = 180°/n); start=0 puts a vertex on +x.
            let start = kw
                .get("start")
                .map(|v| v.as_num(ctx))
                .transpose()?
                .unwrap_or(180.0 / n_sides as f64)
                .to_radians();
            // The corner arc's centre sits rc / cos(π/n) inside the vertex along its ray; it fits
            // while that centre stays on the near side of the polygon centre (rc ≤ inradius).
            let fit = big_r * half.cos();
            if rc < 0.0 || rc > fit {
                return Err(format!("{ctx}: corner r={rc} too large for this polygon; fix: use r ≤ {fit:.6} (the inradius)"));
            }
            for k in 0..n_sides {
                let th = start + 2.0 * half * k as f64;
                if rc <= 1e-12 {
                    pts.push((big_r * th.cos(), big_r * th.sin()));
                    continue;
                }
                let d = big_r - rc / half.cos();
                let (cx, cy) = (d * th.cos(), d * th.sin());
                for j in 0..=segs {
                    let a = th - half + 2.0 * half * j as f64 / segs as f64;
                    pts.push((cx + rc * a.cos(), cy + rc * a.sin()));
                }
            }
        }
        "squircle" => {
            let w = positive(num(0, &["w"], None)?, "w")?;
            let d = positive(num(1, &["d"], None)?, "d")?;
            let e = num(2, &["n"], Some(4.0))?;
            if !(1.0..=40.0).contains(&e) {
                return Err(format!("{ctx}: exponent n={e}; fix: use n in 1..40 (2 = ellipse, 4 = squircle, larger = boxier)"));
            }
            let n = count(num(3, &["segs", "segments"], Some(64.0))?, 8, 512)?;
            for i in 0..n {
                let t = tau * i as f64 / n as f64;
                let (c, s) = (t.cos(), t.sin());
                let px = 0.5 * w * c.signum() * c.abs().powf(2.0 / e);
                let py = 0.5 * d * s.signum() * s.abs().powf(2.0 / e);
                pts.push((px, py));
            }
        }
        _ => unreachable!(),
    }
    // Drop consecutive duplicates (arcs of adjacent corners meeting at a tangent point).
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(pts.len());
    for p in pts {
        if out
            .last()
            .is_none_or(|q: &(f64, f64)| (q.0 - p.0).hypot(q.1 - p.1) > 1e-9)
        {
            out.push(p);
        }
    }
    if out.len() > 2 {
        let (f, l) = (out[0], out[out.len() - 1]);
        if (f.0 - l.0).hypot(f.1 - l.1) <= 1e-9 {
            out.pop();
        }
    }
    if let Some(at) = kw.get("at") {
        let (ax, ay) = match at {
            Val::List(v) if v.len() == 2 || v.len() == 3 => (v[0].as_num(ctx)?, v[1].as_num(ctx)?),
            other => return Err(format!("{ctx}: at= got {}; fix: at=(x, y)", other.kind())),
        };
        for p in &mut out {
            p.0 += ax;
            p.1 += ay;
        }
    }
    Ok(out)
}

fn profile_usage(name: &str) -> &'static str {
    match name {
        "circle" => "circle(r, segs=48)",
        "ellipse" => "ellipse(rx, ry, segs=48)",
        "rrect" => "rrect(w, d, r=0, segs=8) — rounded rectangle",
        "ngon" => {
            "ngon(n, R, r=0, segs=6, start=180/n) or ngon(n, flat=across_flats, r=corner_radius)"
        }
        _ => "squircle(w, d, n=4, segs=64)",
    }
}

fn relation(
    kind: &str,
    conn_a: &str,
    part_b: &str,
    conn_b: &str,
    params: &[(&str, f64)],
    contact: &str,
    line: usize,
) -> RelationRec {
    RelationRec {
        kind: kind.to_string(),
        part_a: String::new(),
        connector_a: conn_a.to_string(),
        part_b: part_b.to_string(),
        connector_b: conn_b.to_string(),
        params: params.iter().map(|(k, v)| (k.to_string(), *v)).collect(),
        free_axis: None,
        free_kind: None,
        range: None,
        contact: contact.to_string(),
        line,
    }
}

/// Number of edge-connected face shells.
fn shell_count(m: &PolyMesh) -> usize {
    let mut parent: Vec<usize> = (0..m.verts.len()).collect();
    fn find(p: &mut [usize], mut x: usize) -> usize {
        while p[x] != x {
            p[x] = p[p[x]];
            x = p[x];
        }
        x
    }
    let mut used = vec![false; m.verts.len()];
    for f in &m.faces {
        for w in 0..f.verts.len() {
            let (a, b) = (f.verts[w], f.verts[(w + 1) % f.verts.len()]);
            used[a] = true;
            let (ra, rb) = (find(&mut parent, a), find(&mut parent, b));
            if ra != rb {
                parent[ra] = rb;
            }
        }
    }
    (0..m.verts.len())
        .filter(|&v| used[v] && find(&mut parent, v) == v)
        .count()
}

/// Maximum number of positional arguments each function accepts.
fn max_call_positional(name: &str) -> Option<usize> {
    Some(match name {
        "sqrt" | "sin" | "cos" | "tan" | "asin" | "acos" | "atan" | "abs" | "deg" | "rad" => 1,
        "sind" | "cosd" | "tand" | "len" => 1,
        "atan2" => 2,
        "polar" => 3,
        "circle" => 2,
        "ellipse" => 3,
        "rrect" => 4,
        "ngon" => 4,
        "squircle" => 4,
        "bezier" => 2,
        "nurbs" | "bspline" => 3,
        "clearance" | "section" => 2,
        "features" | "facts" => 1,
        "checkpoint" | "rollback" | "del" | "remove" | "units" | "unit" => 1,
        "undo" => 0,
        "box" => 3,
        "cyl" | "cylinder" | "prism" => 4,
        "cone" | "frustum" => 4,
        "sphere" => 2,
        "torus" => 3,
        "revolve" => 2,
        "arc_tube" => 7,
        "tube" => 3,
        "extrude2d" => 3,
        "pipe" | "hollow_cyl" => 5,
        "loft" => 3,
        "sheet" => 3,
        "thread" | "helix" => 5,
        "sweep" => 2,
        "text3d" | "text" => 3,
        "gear" => 5,
        "load" | "import" => 2,
        _ => return None,
    })
}

/// Most positional arguments each pipeline op reads (not counting the piped mesh).
fn max_pipe_positional(op_name: &str) -> Option<usize> {
    Some(match op_name {
        "add" | "union" | "cut" | "sub" | "diff" | "intersect" => 1,
        "bevel" | "fillet" => 3,
        "shell" | "extrude" | "subsurf" | "subdiv" => 2,
        "inset" => 3,
        "move" | "translate" | "rot" | "rotate" | "scale" => 3,
        "color" => 4,
        "align_z0" => 1,
        "align" => 3,
        "on" | "place_on" => 2,
        "attach" | "flush" | "hinge" | "slide" | "through" => 2,
        "coaxial" | "onto" => 1,
        "connector" => 3,
        "finish" => 1,
        "capacity" => 2,
        "mat" | "material" => 5,
        "mirror" => 2,
        "pattern_linear" | "array" | "pattern_radial" | "radial" => 3,
        "decimate" | "lod" | "remesh" | "group" => 1,
        "flat" => 0,
        "smooth" | "unwrap" | "uv" => 2,
        "solidify" | "deform" | "bisect" => 3,
        _ => return None,
    })
}

fn check_positional_count(n: usize, max: Option<usize>, allowed_kw: Option<&[&str]>, ctx: &str) -> Result<(), String> {
    let Some(max) = max else { return Ok(()) };
    if n <= max {
        return Ok(());
    }
    let kws = match allowed_kw {
        Some(k) if !k.is_empty() => format!("; keywords: {}", k.join(", ")),
        _ => String::new(),
    };
    Err(format!(
        "{ctx}: takes at most {max} positional argument(s), got {n}{kws}"
    ))
}

const CALL_NAMES: &[&str] = &[
    "box",
    "cyl",
    "cylinder",
    "prism",
    "cone",
    "frustum",
    "sphere",
    "torus",
    "revolve",
    "arc_tube",
    "tube",
    "extrude2d",
    "pipe",
    "hollow_cyl",
    "loft",
    "sheet",
    "thread",
    "helix",
    "sweep",
    "text3d",
    "text",
    "gear",
    "load",
    "import",
    "bezier",
    "nurbs",
    "bspline",
    "clearance",
    "section",
    "features",
    "facts",
    "checkpoint",
    "rollback",
    "undo",
    "units",
    "unit",
    "del",
    "remove",
    "group",
    "inst",
    "instance",
    "sqrt",
    "sin",
    "cos",
    "tan",
    "asin",
    "acos",
    "atan",
    "atan2",
    "abs",
    "deg",
    "rad",
    "sind",
    "cosd",
    "tand",
    "len",
    "min",
    "max",
    "sum",
    "polar",
    "circle",
    "ellipse",
    "rrect",
    "ngon",
    "squircle",
];

const PIPE_OP_NAMES: &[&str] = &[
    "add",
    "union",
    "cut",
    "sub",
    "diff",
    "intersect",
    "bevel",
    "fillet",
    "shell",
    "extrude",
    "inset",
    "subsurf",
    "subdiv",
    "move",
    "translate",
    "rot",
    "rotate",
    "scale",
    "align_z0",
    "align",
    "on",
    "place_on",
    "mat",
    "material",
    "color",
    "mirror",
    "pattern_linear",
    "array",
    "pattern_radial",
    "radial",
    "decimate",
    "lod",
    "smooth",
    "flat",
    "solidify",
    "deform",
    "unwrap",
    "uv",
    "remesh",
    "bisect",
    "group",
    "attach",
    "flush",
    "coaxial",
    "through",
    "hinge",
    "slide",
    "onto",
    "connector",
    "finish",
    "capacity",
];

/// " — did you mean 'x'?" for the closest known name, plus the full list of accepted names.
fn unknown_name_hint(name: &str, known: &[&str]) -> String {
    let lower = name.to_lowercase();
    let best = known.iter().map(|k| (edit_distance(&lower, k), *k)).min();
    let suggestion = match best {
        Some((d, k)) if d <= 2.max(name.len() / 3) => format!(" (did you mean '{k}'?)"),
        _ => String::new(),
    };
    format!("{suggestion}; accepted: {}", known.join(", "))
}

/// Append a compact 1-line usage signature when a progressive-topic op fails so agents can self-correct without an extra `inspect(topic=...)` turn.
fn attach_topic_usage_hint(name: &str, err: String) -> String {
    if let Some(usage) = crate::op_usage_hint(name) {
        if !err.contains("usage:") {
            return format!("{err} (usage: {usage})");
        }
    }
    err
}

fn is_reserved_constant(name: &str) -> bool {
    matches!(name, "true" | "True" | "false" | "False" | "pi" | "PI")
}

fn is_bare_selector_kw(id: &str) -> bool {
    matches!(
        id,
        "vertical"
            | "horizontal"
            | "top_rim"
            | "bottom_rim"
            | "outer_rim"
            | "rim"
            | "sharp"
            | "boundary"
            | "all"
            | "top"
            | "bottom"
            | "front"
            | "back"
            | "left"
            | "right"
            | "sides"
            | "side"
            | "x"
            | "y"
            | "z"
            | "min"
            | "center"
            | "mid"
            | "max"
    )
}

fn is_builtin_name(name: &str) -> bool {
    CALL_NAMES.contains(&name)
        || PIPE_OP_NAMES.contains(&name)
        || matches!(name, "def" | "for" | "in" | "range")
        || is_reserved_constant(name)
}

fn allowed_call_kwargs(name: &str) -> Option<&'static [&'static str]> {
    Some(match name {
        "sqrt" | "sin" | "cos" | "tan" | "asin" | "acos" | "atan" | "abs" | "deg" | "rad" => &["x"],
        "sind" | "cosd" | "tand" => &["deg", "x"],
        "len" => &["x", "list"],
        "min" | "max" | "sum" => &[],
        "polar" => &["r", "deg", "z"],
        "circle" => &["r", "segs", "segments", "at"],
        "ellipse" => &["rx", "ry", "segs", "segments", "at"],
        "rrect" => &["w", "d", "r", "segs", "segments", "at"],
        "ngon" => &["n", "R", "r", "segs", "segments", "start", "flat", "at"],
        "squircle" => &["w", "d", "n", "segs", "segments", "at"],
        "atan2" => &["y", "x"],
        "bezier" => &["points", "pts", "segs", "segments"],
        "nurbs" | "bspline" => &[
            "points", "pts", "degree", "deg", "segs", "segments", "weights",
        ],
        "clearance" => &["a", "b"],
        "section" => &["part", "p", "z"],
        "features" | "facts" => &["part", "p"],
        "checkpoint" | "rollback" | "del" | "remove" => &["name", "tag"],
        "group" => &["path", "name", "parts", "children"],
        "inst" | "instance" => &[
            "part", "mesh", "proto", "at", "pos", "rot", "rotate", "scale", "group", "parent",
            "name",
        ],
        "units" | "unit" => &["name", "unit"],
        "undo" => &[],
        "box" => &[
            "sx", "x", "w", "width", "sy", "y", "d", "depth", "sz", "z", "h", "height", "rot",
            "rotate", "at", "center", "z0",
        ],
        "cyl" | "cylinder" | "prism" => &[
            "r", "radius", "h", "height", "len", "length", "segs", "segments", "sides", "axis",
            "rot", "rotate", "at", "center", "z0",
        ],
        "cone" | "frustum" => &[
            "r0", "r_bot", "r_bottom", "r1", "r_top", "h", "height", "segs", "segments", "axis",
            "rot", "rotate", "at", "center", "z0",
        ],
        "sphere" => &[
            "r", "radius", "segs", "segments", "rot", "rotate", "at", "center", "z0",
        ],
        "torus" => &[
            "R", "major", "r", "minor", "segs", "segments", "rot", "rotate", "at", "center", "z0",
        ],
        "revolve" => &[
            "profile", "points", "pts", "segs", "segments", "rot", "rotate", "at", "center", "z0",
        ],
        "arc_tube" => &[
            "center",
            "at",
            "rx",
            "r_x",
            "rz",
            "r_z",
            "start",
            "start_deg",
            "a0",
            "end",
            "end_deg",
            "a1",
            "r",
            "tube_r",
            "radius",
            "segs",
            "segments",
            "arc_segs",
            "rot",
            "rotate",
            "z0",
        ],
        "tube" => &[
            "points", "pts", "r", "radius", "segs", "segments", "closed", "rot", "rotate", "at",
            "center", "z0",
        ],
        "extrude2d" => &[
            "points", "pts", "z0", "z1", "holes", "plane", "rot", "rotate", "at", "center",
        ],
        "pipe" | "hollow_cyl" => &[
            "r_out", "ro", "outer", "r", "r_in", "ri", "inner", "h", "height", "len", "length",
            "segs", "segments", "axis", "rot", "rotate", "at", "center", "z0",
        ],
        "loft" => &[
            "sections",
            "profiles",
            "segs",
            "segments",
            "thickness",
            "t",
            "wall",
            "align",
            "smooth",
            "steps",
            "rot",
            "rotate",
            "at",
            "center",
            "z0",
        ],
        "sheet" => &[
            "rows",
            "grid",
            "points",
            "pts",
            "thickness",
            "t",
            "wall",
            "wrap_u",
            "closed",
            "rot",
            "rotate",
            "at",
            "center",
            "z0",
        ],
        "thread" | "helix" => &[
            "r_minor", "r_min", "r_in", "r0", "r", "r_major", "r_maj", "r_out", "r1", "pitch", "p",
            "turns", "n", "segs", "segments", "rot", "rotate", "at", "center", "z0",
        ],
        "sweep" => &[
            "profile",
            "path",
            "closed",
            "scale_end",
            "taper",
            "twist",
            "twist_deg",
            "rot",
            "rotate",
            "at",
            "center",
            "z0",
        ],
        "text3d" | "text" => &[
            "text", "size", "h", "height", "depth", "d", "t", "rot", "rotate", "at", "center", "z0",
        ],
        "gear" => &[
            "teeth",
            "z",
            "n",
            "module",
            "m",
            "h",
            "height",
            "pressure_angle",
            "pa",
            "bore",
            "bore_r",
            "rot",
            "rotate",
            "at",
            "center",
            "z0",
        ],
        "load" | "import" => &["path", "file", "yup", "rot", "rotate", "at", "center", "z0"],
        _ => return None,
    })
}

fn allowed_pipe_kwargs(op_name: &str) -> Option<&'static [&'static str]> {
    Some(match op_name {
        "add" | "union" | "cut" | "sub" | "diff" | "intersect" => &["other", "at"],
        "bevel" | "fillet" => &["edges", "w", "width", "r", "radius", "segs", "segments"],
        "shell" => &["t", "thickness", "wall", "open_top"],
        "extrude" => &["faces", "dist", "d"],
        "inset" => &["faces", "amt", "amount", "depth"],
        "subsurf" | "subdiv" => &["levels", "level", "n", "crease"],
        "move" | "translate" | "rot" | "rotate" | "scale" | "align_z0" | "flat" => &[],
        "color" => &["alpha", "opacity", "a", "faces", "tag"],
        "align" => &["axis", "mode", "val", "to"],
        "on" | "place_on" => &["base", "gap"],
        "attach" => &["to", "at", "gap", "spin"],
        "flush" => &["to", "gap"],
        "coaxial" => &["to", "at", "along"],
        "through" => &["to", "depth"],
        "hinge" => &["at", "range", "angle"],
        "slide" => &["at", "range", "pos"],
        "onto" => &["to", "az", "z", "gap", "at"],
        "connector" => &["name", "at", "axis", "ref"],
        "capacity" => &["volume", "fill"],
        "mat" | "material" => &[
            "name",
            "color",
            "metallic",
            "m",
            "roughness",
            "r",
            "alpha",
            "opacity",
            "a",
            "emissive",
            "emissive_strength",
            "transmission",
            "ior",
            "double_sided",
            "faces",
            "tag",
        ],
        "mirror" => &["axis", "union"],
        "pattern_linear" | "array" => &["count", "n", "step", "union"],
        "pattern_radial" | "radial" => &["count", "n", "r", "radius", "axis", "union"],
        "decimate" | "lod" => &["ratio", "faces", "target_faces"],
        "smooth" => &["angle", "weighted"],
        "solidify" => &["t", "thickness", "offset", "open_top"],
        "deform" => &["mode", "axis", "path", "corners", "angle", "factor", "subdivs"],
        "unwrap" | "uv" => &["angle", "margin"],
        "remesh" => &["voxel_size", "size"],
        "bisect" => &["normal", "offset", "clear_inner"],
        "group" => &["path", "name"],
        _ => return None,
    })
}

#[derive(Clone)]
struct MacroParam {
    name: String,
    default_range: Option<(usize, usize)>,
}

/// What the statement being evaluated says about its part beyond the mesh: rigid frame,
/// connectors (in the mesh's current coordinates), relations, finish, capacity.
struct StmtMeta {
    line: usize,
    frame_r: Mat3,
    frame_t: Vec3,
    connectors: BTreeMap<String, Connector>,
    relations: Vec<RelationRec>,
    finish: Option<fm::FinishSpec>,
    capacity: Option<fm::CapacityRec>,
}

impl StmtMeta {
    fn new(line: usize) -> Self {
        Self {
            line,
            frame_r: fm::IDENTITY,
            frame_t: Vec3::ZERO,
            connectors: BTreeMap::new(),
            relations: Vec::new(),
            finish: None,
            capacity: None,
        }
    }
}

#[derive(Clone)]
struct MacroDef {
    params: Vec<MacroParam>,
    body_start: usize,
    body_end: usize,
}

struct Parser<'a> {
    toks: Vec<(Tok, usize)>,
    pos: usize,
    depth: usize,
    stmts: usize,
    comp_steps: usize,
    macro_depth: usize,
    macro_calls: usize,
    work_steps: usize,
    macro_stack: Vec<String>,
    scene: &'a mut Scene,
    vars: HashMap<String, Val>,
    macros: HashMap<String, MacroDef>,
    last_stmt_bare_selector: Option<(usize, String, String)>,
    pending_group: Option<String>,
    meta: Option<StmtMeta>,
    pipe_names: ArgNames,
    incr: Option<IncrRun>,
}

/// Per-run plan for incremental evaluation: which statements to evaluate, the cached values
/// of the ones that are reused, and the values captured from the ones evaluated.
struct IncrRun {
    dirty: Vec<bool>,
    restore: Vec<Vec<(String, Val)>>,
    defines: Vec<Vec<String>>,
    captured: Vec<Vec<(String, Val)>>,
    idx: usize,
}

impl<'a> Parser<'a> {
    fn enter(&mut self) -> Result<(), String> {
        self.depth += 1;
        if self.depth > MAX_PARSE_DEPTH {
            return Err(format!("line {}: expression nesting exceeds limit ({MAX_PARSE_DEPTH}); fix: split the expression into named steps", self.line()));
        }
        Ok(())
    }
    fn leave(&mut self) {
        self.depth = self.depth.saturating_sub(1);
    }
    fn peek(&self) -> &Tok {
        &self.toks[self.pos].0
    }
    fn line(&self) -> usize {
        self.toks[self.pos].1
    }
    fn bump(&mut self) -> Tok {
        let t = self.toks[self.pos].0.clone();
        if self.pos + 1 < self.toks.len() {
            self.pos += 1;
        }
        t
    }
    fn expect(&mut self, expected: &Tok) -> Result<(), String> {
        if self.peek() == expected {
            self.bump();
            Ok(())
        } else {
            Err(format!("line {}: expected {}, got {}", self.line(), expected.describe(), self.peek().describe()))
        }
    }

    fn run(&mut self) -> Result<(), String> {
        while !matches!(self.peek(), Tok::Eof) {
            while matches!(self.peek(), Tok::Newline) {
                self.bump();
            }
            if matches!(self.peek(), Tok::Eof) {
                break;
            }
            self.stmts += 1;
            let max_stmts = self.scene.max_statements;
            if max_stmts > 0 && self.stmts > max_stmts {
                return Err(format!("script exceeds maximum statement limit ({max_stmts})"));
            }
            if let Some(run) = self.incr.as_mut() {
                let k = run.idx;
                run.idx += 1;
                if k < run.dirty.len() && !run.dirty[k] {
                    for (name, v) in run.restore[k].clone() {
                        self.vars.insert(name, v);
                    }
                    while !matches!(self.peek(), Tok::Newline | Tok::Eof) {
                        self.bump();
                    }
                    continue;
                }
                self.parse_stmt()?;
                if !matches!(self.peek(), Tok::Newline | Tok::Eof) {
                    return Err(format!(
                        "line {}: unexpected {} after the statement; fix: one statement per line",
                        self.line(),
                        self.peek().describe()
                    ));
                }
                if let Some(run) = self.incr.as_mut() {
                    if k < run.captured.len() {
                        run.captured[k] = run.defines[k].iter().filter_map(|d| self.vars.get(d).map(|v| (d.clone(), v.clone()))).collect();
                    }
                }
                continue;
            }
            self.parse_stmt()?;
            while matches!(self.peek(), Tok::Newline) {
                self.bump();
            }
        }
        if let Some((line, name, sel)) = self.last_stmt_bare_selector.take() {
            let fallback = self.scene.last_part_name().unwrap_or("none").to_string();
            if self.scene.strict_manifold {
                return Err(format!(
                    "line {line}: '{name} = {sel}' evaluates to selector keyword '{sel}', not a part (no part '{name}' was created; export would fall back to '{fallback}')"
                ));
            }
            self.scene.push_warning(format!(
                "line {line}: '{name} = {sel}' evaluates to selector keyword '{sel}', not a part; exporting '{fallback}'"
            ));
        }
        Ok(())
    }

    fn parse_stmt(&mut self) -> Result<(), String> {
        let stmt_line = self.line();
        self.last_stmt_bare_selector = None;
        self.pending_group = None;
        // Check `def name(p1, p2=default) = expr`
        if matches!(self.peek(), Tok::Ident(s) if s == "def")
            && !matches!(self.toks.get(self.pos + 1).map(|t| &t.0), Some(Tok::Eq))
        {
            return self.parse_def_stmt();
        }
        // `param NAME = expr [in lo..hi]`
        if matches!(self.peek(), Tok::Ident(s) if s == "param")
            && matches!(
                self.toks.get(self.pos + 1).map(|t| &t.0),
                Some(Tok::Ident(_))
            )
            && matches!(self.toks.get(self.pos + 2).map(|t| &t.0), Some(Tok::Eq))
        {
            return self.parse_param_stmt();
        }
        // Check `ID = expr`
        if let Tok::Ident(name) = self.peek().clone() {
            if self.pos + 1 < self.toks.len() && matches!(self.toks[self.pos + 1].0, Tok::Eq) {
                if is_reserved_constant(&name) {
                    return Err(format!(
                        "line {stmt_line}: cannot assign to built-in constant '{name}'"
                    ));
                }
                self.bump(); // ident
                self.bump(); // '='
                let rhs_start = self.pos;
                self.meta = Some(StmtMeta::new(stmt_line));
                let val = self.parse_pipe();
                let meta = self.meta.take();
                let val = val?;
                let rhs_end = self.pos;
                if rhs_end == rhs_start + 1 {
                    if let Tok::Ident(ref rhs_id) = self.toks[rhs_start].0 {
                        if is_bare_selector_kw(rhs_id)
                            && matches!(&val, Val::Str(s) if s == rhs_id)
                        {
                            self.last_stmt_bare_selector =
                                Some((stmt_line, name.clone(), rhs_id.clone()));
                        }
                    }
                }
                let stored_val = match val {
                    Val::Mesh(m) => {
                        if !name.starts_with('_') {
                            self.scene
                                .set_part(name.clone(), m)
                                .map_err(|e| format!("line {stmt_line}: {e}"))?;
                            if let Some(grp) = self.pending_group.take() {
                                self.scene
                                    .set_part_group(&name, grp)
                                    .map_err(|e| format!("line {stmt_line}: {e}"))?;
                            }
                            if let Some(meta) = meta {
                                self.record_part(&name, meta);
                            }
                            // Keep Parser::vars synced with the winding-corrected mesh stored in Scene.
                            Val::Mesh(
                                (**self
                                    .scene
                                    .get_part(&name)
                                    .map_err(|e| format!("line {stmt_line}: {e}"))?)
                                .clone(),
                            )
                        } else {
                            Val::Mesh(m)
                        }
                    }
                    Val::Num(n) => {
                        if !name.starts_with('_') && n.is_finite() {
                            self.scene.set_scalar(name.clone(), n);
                        }
                        Val::Num(n)
                    }
                    other => other,
                };
                self.vars.insert(name, stored_val);
                return Ok(());
            }
        }
        let val = self.parse_pipe()?;
        // If a standalone expression evaluates to a mesh and scene has no parts yet, keep it as "result"
        if let Val::Mesh(m) = val {
            if self.scene.part_names().is_empty() {
                self.scene
                    .set_part("result", m)
                    .map_err(|e| format!("line {stmt_line}: {e}"))?;
            }
        }
        Ok(())
    }

    fn parse_param_stmt(&mut self) -> Result<(), String> {
        let line = self.line();
        self.bump(); // 'param'
        let Tok::Ident(name) = self.bump() else {
            unreachable!()
        };
        self.bump(); // '='
        if is_reserved_constant(&name) || is_builtin_name(&name) {
            return Err(format!(
                "line {line}: param '{name}' shadows a built-in name; fix: choose another name"
            ));
        }
        let unit = match self.peek() {
            Tok::NumUnit(_, u) => u.clone(),
            _ => self.scene.unit.symbol().to_string(),
        };
        let ctx = format!("line {line}: param {name}");
        let value = self.parse_add()?.as_num(&ctx)?;
        let range = if matches!(self.peek(), Tok::Ident(s) if s == "in") {
            self.bump();
            let lo = self.parse_add()?.as_num(&ctx)?;
            if !matches!(self.peek(), Tok::DotDot) {
                return Err(format!("{ctx}: expected '..' in the range, got {}; fix: param {name} = {value} in lo..hi", self.peek().describe()));
            }
            self.bump();
            let hi = self.parse_add()?.as_num(&ctx)?;
            if lo > hi {
                return Err(format!(
                    "{ctx}: range {lo}..{hi} is reversed; fix: write the smaller bound first"
                ));
            }
            if value < lo - 1e-12 || value > hi + 1e-12 {
                return Err(format!("{ctx}: {value} is outside its range {lo}..{hi}; fix: choose a value in {lo}..{hi} or widen the range"));
            }
            Some((lo, hi))
        } else {
            None
        };
        if !matches!(self.peek(), Tok::Newline | Tok::Eof) {
            return Err(format!(
                "{ctx}: unexpected {} after the value; fix: param {name} = value [in lo..hi]",
                self.peek().describe()
            ));
        }
        self.scene.set_scalar(name.clone(), value);
        self.scene.model.params.insert(
            name.clone(),
            fm::ParamRec {
                value,
                unit,
                range,
                line,
            },
        );
        self.vars.insert(name, Val::Num(value));
        Ok(())
    }

    /// Stores what a part statement said about its part (frame, parent, connectors,
    /// relations, finish, capacity). Connectors are kept in world coordinates.
    fn record_part(&mut self, name: &str, meta: StmtMeta) {
        let Ok(mesh) = self.scene.get_part(name) else {
            return;
        };
        let bb = mesh.aabb();
        let mut connectors = if bb.is_valid() {
            fm::auto_connectors(bb.min, bb.max)
        } else {
            BTreeMap::new()
        };
        connectors.extend(meta.connectors);
        let model = &mut self.scene.model;
        model.forget_part(name);
        let parent = meta
            .relations
            .iter()
            .map(|r| r.part_b.clone())
            .find(|p| p != name);
        for mut r in meta.relations {
            r.part_a = name.to_string();
            model.relations.push(r);
        }
        if let Some(c) = meta.capacity {
            model.capacities.insert(name.to_string(), c);
        }
        model.parts.insert(
            name.to_string(),
            fm::PartInfo {
                parent,
                frame_t: meta.frame_t.to_array(),
                frame_r: meta.frame_r,
                finish: meta.finish,
                connectors,
                line: meta.line,
            },
        );
    }

    /// True while evaluating the top-level pipe chain of a part statement (not an argument,
    /// macro body or parenthesised sub-expression), where frames and relations are recorded.
    fn recording(&self) -> bool {
        self.depth == 1 && self.meta.is_some()
    }

    /// Applies `v -> m·v + t` to the mesh and, at statement level, to the frame and connectors.
    fn rigid(&mut self, mesh: &mut PolyMesh, m: &Mat3, t: Vec3) {
        for v in &mut mesh.verts {
            *v = v.mul_mat3(m) + t;
        }
        self.note_rigid(m, t);
    }

    fn note_rigid(&mut self, m: &Mat3, t: Vec3) {
        if !self.recording() {
            return;
        }
        if let Some(meta) = self.meta.as_mut() {
            meta.frame_r = fm::mat_mul(m, &meta.frame_r);
            meta.frame_t = meta.frame_t.mul_mat3(m) + t;
            for c in meta.connectors.values_mut() {
                *c = c.moved(m, t);
            }
        }
    }

    /// A connector of the part being built: declared on this statement, else automatic.
    fn own_connector(&self, mesh: &PolyMesh, name: &str, ctx: &str) -> Result<Connector, String> {
        if let Some(c) = self.meta.as_ref().and_then(|m| m.connectors.get(name)) {
            return Ok(c.clone());
        }
        let bb = mesh.aabb();
        let auto = fm::auto_connectors(bb.min, bb.max);
        auto.get(name).cloned().ok_or_else(|| {
            let mut names: Vec<String> = auto.keys().cloned().collect();
            if let Some(m) = &self.meta {
                names.extend(m.connectors.keys().cloned());
            }
            format!("{ctx}: this part has no connector '{name}'; fix: use one of {} or declare it with | connector(\"{name}\", at=(x, y, z), axis=(0, 0, 1))", names.join(", "))
        })
    }

    /// `part.conn` (or a bare part) named by argument `idx`: the part's name and the connector.
    fn target_ref(
        &self,
        pos: &[Val],
        kw: &HashMap<String, Val>,
        idx: usize,
        key: &str,
        default_conn: &str,
        ctx: &str,
    ) -> Result<(String, String, Connector), String> {
        let v = kw.get(key).or_else(|| pos.get(idx)).ok_or(format!(
            "{ctx}: missing target; fix: name the part to relate to, e.g. base.top"
        ))?;
        let (part, conn) = match v {
            Val::Str(st) => match st.split_once('.') {
                Some((p, c)) => (p.to_string(), c.to_string()),
                None => (st.clone(), default_conn.to_string()),
            },
            Val::Mesh(_) => {
                let n = self
                    .pipe_names
                    .kw
                    .get(key)
                    .cloned()
                    .or_else(|| self.pipe_names.pos.get(idx).cloned().flatten());
                match n {
                    Some(n) => (n, default_conn.to_string()),
                    None => return Err(format!("{ctx}: the target must be a named part; fix: define it first (base = ...) and write base or base.top")),
                }
            }
            other => {
                return Err(format!(
                    "{ctx}: target got {}; fix: write part or part.connector",
                    other.kind()
                ))
            }
        };
        let mesh = self.scene.get_part(&part).map_err(|_| {
            format!("{ctx}: no part '{part}' yet; fix: define '{part}' on an earlier line")
        })?;
        let stored = self
            .scene
            .model
            .parts
            .get(&part)
            .and_then(|pi| pi.connectors.get(&conn).cloned());
        let c = match stored {
            Some(c) => c,
            None => {
                let bb = mesh.aabb();
                let auto = fm::auto_connectors(bb.min, bb.max);
                match auto.get(&conn) {
                    Some(c) => c.clone(),
                    None => {
                        let mut names: Vec<String> = auto.keys().cloned().collect();
                        if let Some(pi) = self.scene.model.parts.get(&part) {
                            names = pi.connectors.keys().cloned().collect();
                        }
                        return Err(format!(
                            "{ctx}: part '{part}' has no connector '{conn}'; fix: use one of {}",
                            names.join(", ")
                        ));
                    }
                }
            }
        };
        Ok((part, conn, c))
    }

    fn push_relation(&mut self, r: RelationRec) {
        if self.recording() {
            if let Some(m) = self.meta.as_mut() {
                m.relations.push(r);
            }
        }
    }

    fn parse_def_stmt(&mut self) -> Result<(), String> {
        let def_line = self.line();
        self.bump(); // 'def'
        let macro_name = match self.bump() {
            Tok::Ident(s) => s,
            other => {
                return Err(format!(
                    "line {def_line}: expected macro name after 'def', got {}",
                    other.describe()
                ))
            }
        };
        if is_builtin_name(&macro_name) {
            return Err(format!("line {def_line}: cannot redefine built-in '{macro_name}'"));
        }
        self.expect(&Tok::LParen)?;
        let mut params: Vec<MacroParam> = Vec::new();
        let mut seen_default = false;
        while !matches!(self.peek(), Tok::RParen | Tok::Eof) {
            let p_line = self.line();
            let pname = match self.bump() {
                Tok::Ident(s) => s,
                other => {
                    return Err(format!(
                        "line {p_line}: expected parameter name in macro '{macro_name}', got {}",
                        other.describe()
                    ))
                }
            };
            if params.iter().any(|p| p.name == pname) {
                return Err(format!(
                    "line {p_line}: duplicate parameter '{pname}' in macro '{macro_name}'"
                ));
            }
            let default_range = if matches!(self.peek(), Tok::Eq) {
                self.bump(); // '='
                let d_start = self.pos;
                let mut p_depth = 0usize;
                let mut b_depth = 0usize;
                while !matches!(self.peek(), Tok::Eof) {
                    if p_depth == 0 && b_depth == 0 && matches!(self.peek(), Tok::Comma | Tok::RParen) {
                        break;
                    }
                    match self.peek() {
                        Tok::LParen => p_depth += 1,
                        Tok::RParen => p_depth = p_depth.saturating_sub(1),
                        Tok::LBracket => b_depth += 1,
                        Tok::RBracket => b_depth = b_depth.saturating_sub(1),
                        _ => {}
                    }
                    self.bump();
                }
                let d_end = self.pos;
                if d_start == d_end {
                    return Err(format!(
                        "line {p_line}: missing default expression for parameter '{pname}' in macro '{macro_name}'"
                    ));
                }
                seen_default = true;
                Some((d_start, d_end))
            } else {
                if seen_default {
                    return Err(format!(
                        "line {p_line}: non-default parameter '{pname}' follows default parameter in macro '{macro_name}'"
                    ));
                }
                None
            };
            params.push(MacroParam {
                name: pname,
                default_range,
            });
            if matches!(self.peek(), Tok::Comma) {
                self.bump();
            } else {
                break;
            }
        }
        self.expect(&Tok::RParen)?;
        self.expect(&Tok::Eq)?;
        let body_start = self.pos;
        let mut p_depth = 0usize;
        let mut b_depth = 0usize;
        while !matches!(self.peek(), Tok::Newline | Tok::Eof) {
            match self.peek() {
                Tok::LParen => p_depth += 1,
                Tok::RParen => {
                    if p_depth == 0 {
                        return Err(format!("line {}: unmatched ')' in macro '{macro_name}'", self.line()));
                    }
                    p_depth -= 1;
                }
                Tok::LBracket => b_depth += 1,
                Tok::RBracket => {
                    if b_depth == 0 {
                        return Err(format!("line {}: unmatched ']' in macro '{macro_name}'", self.line()));
                    }
                    b_depth -= 1;
                }
                _ => {}
            }
            self.bump();
        }
        if p_depth != 0 || b_depth != 0 {
            return Err(format!("line {def_line}: unclosed delimiter in macro '{macro_name}'"));
        }
        let body_end = self.pos;
        if body_start == body_end {
            return Err(format!("line {def_line}: macro '{macro_name}' requires a body expression after '='"));
        }
        self.macros.insert(
            macro_name,
            MacroDef {
                params,
                body_start,
                body_end,
            },
        );
        Ok(())
    }

    fn parse_pipe(&mut self) -> Result<Val, String> {
        self.enter()?;
        let res = (|| {
            let mut cur = self.parse_add()?;
            while matches!(self.peek(), Tok::Pipe) {
                self.bump();
                let line = self.line();
                let op_name = match self.bump() {
                    Tok::Ident(s) => s,
                    other => {
                        return Err(format!(
                            "line {line}: expected op name after '|', got {}",
                            other.describe()
                        ))
                    }
                };
                let (pos_args, kw_args, names) = self.parse_call_args_named()?;
                self.pipe_names = names;
                let base = cur.as_mesh(&format!("line {line}: pipe into '{op_name}'"))?;
                let next_mesh = self.apply_pipe_op(base, &op_name, pos_args, kw_args, line)?;
                cur = Val::Mesh(next_mesh);
            }
            Ok(cur)
        })();
        self.leave();
        res
    }

    fn parse_add(&mut self) -> Result<Val, String> {
        let mut lhs = self.parse_mul()?;
        while matches!(self.peek(), Tok::Plus | Tok::Minus) {
            let line = self.line();
            let op = self.bump();
            let rhs = self.parse_mul()?;
            let ctx = format!("line {line}: arithmetic");
            if let (Val::List(a), Val::List(b)) = (&lhs, &rhs) {
                if op == Tok::Plus {
                    let mut v = a.clone();
                    v.extend(b.iter().cloned());
                    lhs = Val::List(v);
                    continue;
                }
                return Err(format!("{ctx}: '-' between two lists; fix: lists join with '+', subtract numbers element-wise with [a[i] - b[i] for i in range(len(a))]"));
            }
            if matches!(lhs, Val::List(_)) || matches!(rhs, Val::List(_)) {
                return Err(format!(
                    "{ctx}: cannot {} {} and {}; fix: '+' joins two lists ([..] + [..]); wrap a single item as [item]",
                    if op == Tok::Plus { "add" } else { "subtract" },
                    lhs.kind(),
                    rhs.kind()
                ));
            }
            let a = lhs.as_num(&ctx)?;
            let b = rhs.as_num(&ctx)?;
            let r = if op == Tok::Plus { a + b } else { a - b };
            lhs = Val::Num(check_finite(r, &ctx)?);
        }
        Ok(lhs)
    }

    fn parse_mul(&mut self) -> Result<Val, String> {
        let mut lhs = self.parse_unary()?;
        while matches!(self.peek(), Tok::Star | Tok::Slash) {
            let line = self.line();
            let op = self.bump();
            let rhs = self.parse_unary()?;
            let ctx = format!("line {line}: arithmetic");
            let a = lhs.as_num(&ctx)?;
            let b = rhs.as_num(&ctx)?;
            let r = if op == Tok::Star { a * b } else { a / b };
            lhs = Val::Num(check_finite(r, &ctx)?);
        }
        Ok(lhs)
    }

    fn parse_unary(&mut self) -> Result<Val, String> {
        self.enter()?;
        let res = if matches!(self.peek(), Tok::Minus) {
            let line = self.line();
            self.bump();
            let v = self.parse_unary()?;
            Ok(Val::Num(-v.as_num(&format!("line {line}: unary '-'"))?))
        } else if matches!(self.peek(), Tok::Plus) {
            self.bump();
            self.parse_unary()
        } else {
            self.parse_postfix()
        };
        self.leave();
        res
    }

    /// An atom followed by any number of `[index]` subscripts (negative counts from the end).
    fn parse_postfix(&mut self) -> Result<Val, String> {
        let mut v = self.parse_atom()?;
        while matches!(self.peek(), Tok::LBracket) {
            let line = self.line();
            self.bump();
            let idx = self.parse_pipe()?;
            self.expect(&Tok::RBracket)?;
            let ctx = format!("line {line}: index");
            let Val::List(items) = &v else {
                return Err(format!(
                    "{ctx}: cannot index {}; fix: only lists and tuples take [i]",
                    v.kind()
                ));
            };
            let i = whole_int(idx.as_num(&ctx)?, &ctx)?;
            let n = items.len() as i64;
            let k = if i < 0 { n + i } else { i };
            if k < 0 || k >= n {
                return Err(format!("{ctx}: index {i} out of range for a list of {n}; fix: use 0..{} or negative from the end", n - 1));
            }
            v = items[k as usize].clone();
        }
        Ok(v)
    }

    fn work(&mut self) -> Result<(), String> {
        self.work_steps += 1;
        if self.work_steps > MAX_WORK_STEPS {
            return Err(format!(
                "line {}: evaluation budget exceeded ({MAX_WORK_STEPS} steps){}; fix: a macro or comprehension repeats far too often — build the list once and reuse it, or reduce list sizes",
                self.line(),
                self.macro_stack.last().map(|m| format!(" inside macro '{m}'")).unwrap_or_default()
            ));
        }
        Ok(())
    }

    fn parse_atom(&mut self) -> Result<Val, String> {
        let line = self.line();
        self.work()?;
        match self.bump() {
            Tok::Num(n) => Ok(Val::Num(n)),
            Tok::NumUnit(n, u) => {
                let f = unit_factor(&u).unwrap_or(1.0);
                let m = self.scene.unit.meters_per_unit();
                if f < 0.0 {
                    Ok(Val::Num(n * (-f) / (m * m * m)))
                } else {
                    Ok(Val::Num(n * f / m))
                }
            }
            Tok::Str(s) => Ok(Val::Str(s)),
            Tok::LParen => {
                if matches!(self.peek(), Tok::RParen) {
                    self.bump();
                    return Ok(Val::List(Vec::new()));
                }
                let first = self.parse_pipe()?;
                if matches!(self.peek(), Tok::Comma) {
                    let mut items = vec![first];
                    while matches!(self.peek(), Tok::Comma) {
                        self.bump();
                        if matches!(self.peek(), Tok::RParen) {
                            break;
                        }
                        items.push(self.parse_pipe()?);
                    }
                    self.expect(&Tok::RParen)?;
                    Ok(Val::List(items))
                } else {
                    self.expect(&Tok::RParen)?;
                    Ok(first)
                }
            }
            Tok::LBracket => {
                if let Some(for_pos) = self.find_list_comp_for() {
                    return self.parse_list_comp(self.pos, for_pos, line);
                }
                let mut items = Vec::new();
                while !matches!(self.peek(), Tok::RBracket | Tok::Eof) {
                    items.push(self.parse_pipe()?);
                    if matches!(self.peek(), Tok::Comma) {
                        self.bump();
                    } else {
                        break;
                    }
                }
                self.expect(&Tok::RBracket)?;
                Ok(Val::List(items))
            }
            Tok::Ident(id) => {
                if matches!(self.peek(), Tok::Dot) {
                    self.bump();
                    let conn = match self.bump() {
                        Tok::Ident(c) => c,
                        other => return Err(format!("line {line}: expected a connector name after '{id}.', got {}; fix: write part.connector, e.g. boiler.top", other.describe())),
                    };
                    return Ok(Val::Str(format!("{id}.{conn}")));
                }
                if matches!(self.peek(), Tok::LParen) {
                    let (pos_args, kw_args, arg_names) = self.parse_call_args_named()?;
                    return self.eval_call(&id, pos_args, kw_args, &arg_names, line);
                }
                match id.as_str() {
                    "true" | "True" => Ok(Val::Bool(true)),
                    "false" | "False" => Ok(Val::Bool(false)),
                    "pi" | "PI" => Ok(Val::Num(PI)),
                    _ => {
                        if let Some(v) = self.vars.get(&id) {
                            Ok(v.clone())
                        } else if let Ok(m) = self.scene.get_part(&id) {
                            Ok(Val::Mesh((**m).clone()))
                        } else if is_bare_selector_kw(id.as_str()) {
                            Ok(Val::Str(id))
                        } else {
                            let mut candidates: Vec<String> = self.vars.keys().cloned().collect();
                            for p in self.scene.part_names() {
                                if !self.vars.contains_key(&p) {
                                    candidates.push(p);
                                }
                            }
                            let lower = id.to_lowercase();
                            let best = candidates
                                .iter()
                                .map(|k| (edit_distance(&lower, &k.to_lowercase()), k.as_str()))
                                .min();
                            let hint = match best {
                                Some((d, k)) if d <= 2.max(id.len() / 3) => {
                                    format!(" (did you mean '{k}'?)")
                                }
                                _ => String::new(),
                            };
                            Err(format!("line {line}: unknown identifier '{id}'{hint}; fix: define it on an earlier line (name = ...) or check the spelling"))
                        }
                    }
                }
            }
            other => Err(format!("line {line}: unexpected {}", other.describe())),
        }
    }

    /// Look ahead from just after `[` for a top-level `for` keyword before any depth-0 `,` or `]`.
    fn find_list_comp_for(&self) -> Option<usize> {
        let mut k = self.pos;
        let mut p_depth = 0usize;
        let mut b_depth = 0usize;
        while k < self.toks.len() {
            match &self.toks[k].0 {
                Tok::Eof => return None,
                Tok::LParen => p_depth += 1,
                Tok::RParen => p_depth = p_depth.saturating_sub(1),
                Tok::LBracket => b_depth += 1,
                Tok::RBracket => {
                    if b_depth == 0 && p_depth == 0 {
                        return None;
                    }
                    b_depth = b_depth.saturating_sub(1);
                }
                Tok::Comma if p_depth == 0 && b_depth == 0 => return None,
                Tok::Ident(s) if p_depth == 0 && b_depth == 0 && s == "for" => return Some(k),
                _ => {}
            }
            k += 1;
        }
        None
    }

    fn parse_list_comp(&mut self, body_start: usize, for_pos: usize, line: usize) -> Result<Val, String> {
        let ctx = format!("line {line}: list comprehension");
        if body_start == for_pos {
            return Err(format!("{ctx}: missing expression before 'for'"));
        }
        self.pos = for_pos + 1; // past 'for'
        let var_name = match self.bump() {
            Tok::Ident(s) if !matches!(s.as_str(), "for" | "in" | "def") => s,
            other => {
                return Err(format!(
                    "{ctx}: expected loop variable name after 'for', got {}",
                    other.describe()
                ))
            }
        };
        match self.bump() {
            Tok::Ident(ref s) if s == "in" => {}
            other => return Err(format!("{ctx}: expected 'in' after '{var_name}', got {}", other.describe())),
        }
        match self.bump() {
            Tok::Ident(ref s) if s == "range" => {}
            other => return Err(format!("{ctx}: expected 'range(...)' after 'in', got {}", other.describe())),
        }
        let (r_pos, r_kw) = self.parse_call_args()?;
        if !r_kw.is_empty() {
            return Err(format!("{ctx}: range() accepts positional arguments only"));
        }
        let (start, stop, step) = match r_pos.len() {
            1 => (0i64, whole_int(r_pos[0].as_num(&ctx)?, &ctx)?, 1i64),
            2 => (
                whole_int(r_pos[0].as_num(&ctx)?, &ctx)?,
                whole_int(r_pos[1].as_num(&ctx)?, &ctx)?,
                1i64,
            ),
            3 => (
                whole_int(r_pos[0].as_num(&ctx)?, &ctx)?,
                whole_int(r_pos[1].as_num(&ctx)?, &ctx)?,
                whole_int(r_pos[2].as_num(&ctx)?, &ctx)?,
            ),
            n => return Err(format!("{ctx}: range() takes 1 to 3 arguments, got {n}")),
        };
        if step == 0 {
            return Err(format!("{ctx}: range() step must not be 0"));
        }
        self.expect(&Tok::RBracket)?;
        let after_bracket = self.pos;

        let count_i64: i64 = if step > 0 {
            if stop <= start {
                0
            } else {
                (stop - start + step - 1) / step
            }
        } else if stop >= start {
            0
        } else {
            (start - stop + (-step) - 1) / (-step)
        };
        if count_i64 as usize > MAX_COMP_ITERS {
            return Err(format!(
                "{ctx}: range count ({count_i64}) exceeds limit ({MAX_COMP_ITERS}); fix: use fewer points (curves rarely need more than 128) or split the list"
            ));
        }
        let count = count_i64 as usize;

        let prev_var = self.vars.get(&var_name).cloned();
        let eval_res: Result<Vec<Val>, String> = (|| {
            let mut out = Vec::with_capacity(count);
            for idx in 0..count {
                self.comp_steps += 1;
                if self.comp_steps > MAX_TOTAL_COMP_STEPS {
                    return Err(format!(
                        "{ctx}: total list comprehension iterations exceed limit ({MAX_TOTAL_COMP_STEPS}); fix: build repeated lists once into a variable instead of inside another comprehension or macro"
                    ));
                }
                let cur_val = start + (idx as i64) * step;
                self.vars.insert(var_name.clone(), Val::Num(cur_val as f64));
                self.pos = body_start;
                let item = self.parse_pipe()?;
                if self.pos != for_pos {
                    return Err(format!(
                        "line {}: unexpected {} before 'for' in list comprehension",
                        self.line(),
                        self.peek().describe()
                    ));
                }
                out.push(item);
            }
            Ok(out)
        })();

        match prev_var {
            Some(v) => {
                self.vars.insert(var_name, v);
            }
            None => {
                self.vars.remove(&var_name);
            }
        }
        self.pos = after_bracket;
        Ok(Val::List(eval_res?))
    }

    fn eval_macro_call(
        &mut self,
        name: &str,
        mdef: MacroDef,
        pos: Vec<Val>,
        kw: HashMap<String, Val>,
        line: usize,
    ) -> Result<Val, String> {
        let ctx = format!("line {line}: {name}()");
        if self.macro_depth >= MAX_MACRO_DEPTH {
            return Err(format!(
                "{ctx}: macro call depth exceeds limit ({MAX_MACRO_DEPTH}) (chain: {}); fix: a macro calls itself (directly or through others) — macros cannot recurse, use a list comprehension instead",
                self.macro_stack.join(" -> ")
            ));
        }
        self.macro_calls += 1;
        if self.macro_calls > MAX_MACRO_CALLS {
            return Err(format!("{ctx}: more than {MAX_MACRO_CALLS} macro calls in one run; fix: compute the repeated value once into a variable and reuse it"));
        }
        if pos.len() > mdef.params.len() {
            return Err(format!(
                "{ctx}: takes at most {} positional argument(s), got {}",
                mdef.params.len(),
                pos.len()
            ));
        }
        let param_names: Vec<&str> = mdef.params.iter().map(|p| p.name.as_str()).collect();
        check_allowed_kwargs(&kw, &param_names, &ctx)?;
        for (i, p) in mdef.params.iter().enumerate() {
            if i < pos.len() && kw.contains_key(&p.name) {
                return Err(format!(
                    "{ctx}: parameter '{}' passed both positionally and by keyword",
                    p.name
                ));
            }
        }

        let saved_pos = self.pos;
        self.macro_depth += 1;
        self.macro_stack.push(name.to_string());
        let mut shadowed: Vec<(String, Option<Val>)> = Vec::with_capacity(mdef.params.len());

        let result: Result<Val, String> = (|| {
            for (i, param) in mdef.params.iter().enumerate() {
                let val = if i < pos.len() {
                    pos[i].clone()
                } else if let Some(v) = kw.get(&param.name) {
                    v.clone()
                } else if let Some((d_start, d_end)) = param.default_range {
                    self.pos = d_start;
                    let v = self.parse_pipe()?;
                    if self.pos != d_end {
                        return Err(format!(
                            "line {}: unexpected {} in default value for parameter '{}'",
                            self.line(),
                            self.peek().describe(),
                            param.name
                        ));
                    }
                    v
                } else {
                    return Err(format!("{ctx}: missing required argument '{}'", param.name));
                };
                let old = self.vars.insert(param.name.clone(), val);
                shadowed.push((param.name.clone(), old));
            }
            self.pos = mdef.body_start;
            let val = self.parse_pipe()?;
            if self.pos != mdef.body_end {
                return Err(format!(
                    "line {}: unexpected {} in body of macro '{name}'",
                    self.line(),
                    self.peek().describe()
                ));
            }
            Ok(val)
        })();

        for (pname, old) in shadowed.into_iter().rev() {
            match old {
                Some(v) => {
                    self.vars.insert(pname, v);
                }
                None => {
                    self.vars.remove(&pname);
                }
            }
        }
        self.pos = saved_pos;
        self.macro_depth = self.macro_depth.saturating_sub(1);
        self.macro_stack.pop();
        result
    }

    fn parse_call_args(&mut self) -> Result<(Vec<Val>, HashMap<String, Val>), String> {
        let (pos, kw, _) = self.parse_call_args_named()?;
        Ok((pos, kw))
    }

    fn parse_call_args_named(&mut self) -> Result<ParsedCallArgs, String> {
        self.expect(&Tok::LParen)?;
        let mut pos_args = Vec::new();
        let mut kw_args = HashMap::new();
        let mut names = ArgNames::default();
        while !matches!(self.peek(), Tok::RParen | Tok::Eof) {
            if let Tok::Ident(k) = self.peek().clone() {
                if self.pos + 1 < self.toks.len() && matches!(self.toks[self.pos + 1].0, Tok::Eq) {
                    self.bump();
                    self.bump();
                    let arg_start = self.pos;
                    let v = self.parse_pipe()?;
                    if self.pos == arg_start + 1 {
                        if let Tok::Ident(ref id) = self.toks[arg_start].0 {
                            names.kw.insert(k.clone(), id.clone());
                        }
                    }
                    kw_args.insert(k, v);
                } else {
                    let arg_start = self.pos;
                    let v = self.parse_pipe()?;
                    let arg_name = if self.pos == arg_start + 1 {
                        if let Tok::Ident(ref id) = self.toks[arg_start].0 {
                            Some(id.clone())
                        } else {
                            None
                        }
                    } else {
                        None
                    };
                    pos_args.push(v);
                    names.pos.push(arg_name);
                }
            } else {
                let arg_start = self.pos;
                let v = self.parse_pipe()?;
                let arg_name = if self.pos == arg_start + 1 {
                    if let Tok::Ident(ref id) = self.toks[arg_start].0 {
                        Some(id.clone())
                    } else {
                        None
                    }
                } else {
                    None
                };
                pos_args.push(v);
                names.pos.push(arg_name);
            }
            if matches!(self.peek(), Tok::Comma) {
                self.bump();
            } else {
                break;
            }
        }
        self.expect(&Tok::RParen)?;
        Ok((pos_args, kw_args, names))
    }

    fn eval_call(
        &mut self,
        name: &str,
        pos: Vec<Val>,
        kw: HashMap<String, Val>,
        arg_names: &ArgNames,
        line: usize,
    ) -> Result<Val, String> {
        self.eval_call_inner(name, pos, kw, arg_names, line)
            .map_err(|err| attach_topic_usage_hint(name, err))
    }

    fn eval_call_inner(
        &mut self,
        name: &str,
        pos: Vec<Val>,
        kw: HashMap<String, Val>,
        arg_names: &ArgNames,
        line: usize,
    ) -> Result<Val, String> {
        if let Some(mdef) = self.macros.get(name).cloned() {
            return self.eval_macro_call(name, mdef, pos, kw, line);
        }
        let ctx = format!("line {line}: {name}()");
        if let Some(allowed) = allowed_call_kwargs(name) {
            check_allowed_kwargs(&kw, allowed, &ctx)?;
        }
        check_positional_count(pos.len(), max_call_positional(name), allowed_call_kwargs(name), &ctx)?;
        let get_num_any = |idx: usize, keys: &[&str], def: Option<f64>| -> Result<f64, String> {
            for &k in keys {
                if let Some(v) = kw.get(k) {
                    return v.as_num(&ctx);
                }
            }
            if idx < pos.len() {
                pos[idx].as_num(&ctx)
            } else if let Some(d) = def {
                Ok(d)
            } else {
                Err(format!("{ctx}: missing argument '{}' (pos {idx})", keys[0]))
            }
        };
        let get_num = |idx: usize, key: &str, def: Option<f64>| -> Result<f64, String> {
            get_num_any(idx, &[key], def)
        };

        // Math helpers & spatial inspection queries
        match name {
            "sqrt" => return Ok(Val::Num(check_finite(get_num(0, "x", None)?.sqrt(), "sqrt")?)),
            "sin" => return Ok(Val::Num(check_finite(get_num(0, "x", None)?.sin(), "sin")?)),
            "cos" => return Ok(Val::Num(check_finite(get_num(0, "x", None)?.cos(), "cos")?)),
            "tan" => return Ok(Val::Num(check_finite(get_num(0, "x", None)?.tan(), "tan")?)),
            "asin" => return Ok(Val::Num(check_finite(get_num(0, "x", None)?.asin(), "asin")?)),
            "acos" => return Ok(Val::Num(check_finite(get_num(0, "x", None)?.acos(), "acos")?)),
            "atan" => return Ok(Val::Num(check_finite(get_num(0, "x", None)?.atan(), "atan")?)),
            "atan2" => {
                let y = get_num(0, "y", None)?;
                let x = get_num(1, "x", None)?;
                return Ok(Val::Num(check_finite(y.atan2(x), "atan2")?));
            }
            "abs" => return Ok(Val::Num(get_num(0, "x", None)?.abs())),
            "sind" => {
                return Ok(Val::Num(
                    get_num_any(0, &["deg", "x"], None)?.to_radians().sin(),
                ))
            }
            "cosd" => {
                return Ok(Val::Num(
                    get_num_any(0, &["deg", "x"], None)?.to_radians().cos(),
                ))
            }
            "tand" => {
                return Ok(Val::Num(check_finite(
                    get_num_any(0, &["deg", "x"], None)?.to_radians().tan(),
                    "tand",
                )?))
            }
            "len" => {
                let v = kw
                    .get("x")
                    .or_else(|| kw.get("list"))
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing list; fix: len(xs)"))?;
                return match v {
                    Val::List(items) => Ok(Val::Num(items.len() as f64)),
                    Val::Str(st) => Ok(Val::Num(st.chars().count() as f64)),
                    other => Err(format!(
                        "{ctx}: len of {}; fix: len() takes a list",
                        other.kind()
                    )),
                };
            }
            "min" | "max" | "sum" => {
                let items: Vec<Val> = match pos.as_slice() {
                    [Val::List(xs)] => xs.clone(),
                    _ => pos.clone(),
                };
                if items.is_empty() && name != "sum" {
                    return Err(format!(
                        "{ctx}: needs at least one number; fix: {name}(a, b, ...) or {name}(list)"
                    ));
                }
                let mut acc = match name {
                    "min" => f64::INFINITY,
                    "max" => f64::NEG_INFINITY,
                    _ => 0.0,
                };
                for it in &items {
                    let x = it.as_num(&ctx)?;
                    acc = match name {
                        "min" => acc.min(x),
                        "max" => acc.max(x),
                        _ => acc + x,
                    };
                }
                return Ok(Val::Num(acc));
            }
            "polar" => {
                let r = get_num(0, "r", None)?;
                let a = get_num(1, "deg", None)?.to_radians();
                let mut v = vec![Val::Num(r * a.cos()), Val::Num(r * a.sin())];
                if kw.contains_key("z") || pos.len() > 2 {
                    v.push(Val::Num(get_num(2, "z", None)?));
                }
                return Ok(Val::List(v));
            }
            "circle" | "ellipse" | "rrect" | "ngon" | "squircle" => {
                let pts = profile_builtin(name, &pos, &kw, &ctx)?;
                return Ok(Val::List(
                    pts.into_iter()
                        .map(|(x, y)| Val::List(vec![Val::Num(x), Val::Num(y)]))
                        .collect(),
                ));
            }
            "deg" => return Ok(Val::Num(get_num(0, "x", None)?.to_degrees())),
            "rad" => return Ok(Val::Num(get_num(0, "x", None)?.to_radians())),
            "bezier" => {
                let ctrl = kw.get("points").or_else(|| kw.get("pts")).or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing control points"))?.as_vec3_list(&ctx)?;
                let segs = whole_count(get_num_any(1, &["segs", "segments"], Some(24.0))?, &ctx)?;
                warn_if_clamped(self.scene, "bezier", "segs", segs, 4, 128);
                let pts = forma_core::curves::eval_bezier_3d(&ctrl, segs).map_err(|e| format!("{ctx}: {e}"))?;
                return Ok(Val::List(pts.into_iter().map(|p| Val::List(vec![Val::Num(p.x), Val::Num(p.y), Val::Num(p.z)])).collect()));
            }
            "nurbs" | "bspline" => {
                let ctrl = kw.get("points").or_else(|| kw.get("pts")).or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing control points"))?.as_vec3_list(&ctx)?;
                let degree = whole_count(get_num_any(1, &["degree", "deg"], Some(3.0))?, &ctx)?;
                let segs = whole_count(get_num_any(2, &["segs", "segments"], Some(32.0))?, &ctx)?;
                warn_if_clamped(self.scene, "nurbs", "segs", segs, 4, 128);
                let weights: Option<Vec<f64>> = kw.get("weights").map(|v| match v {
                    Val::List(items) => items.iter().map(|it| it.as_num(&ctx)).collect::<Result<Vec<_>, _>>(),
                    _ => Err(format!("{ctx}: weights must be list of numbers")),
                }).transpose()?;
                let pts = forma_core::curves::eval_nurbs_3d(&ctrl, weights.as_deref(), degree, segs)
                    .map_err(|e| format!("{ctx}: {e}"))?;
                return Ok(Val::List(pts.into_iter().map(|p| Val::List(vec![Val::Num(p.x), Val::Num(p.y), Val::Num(p.z)])).collect()));
            }
            "clearance" => {
                let (ma, a_name) = if let Some(v) = pos.first() {
                    (v.as_mesh(&ctx)?, arg_names.pos.first().and_then(|o| o.as_deref()).unwrap_or("a"))
                } else if let Some(v) = kw.get("a") {
                    (v.as_mesh(&ctx)?, arg_names.kw.get("a").map(String::as_str).unwrap_or("a"))
                } else {
                    return Err(format!("{ctx}: missing part a"));
                };
                let (mb, b_name) = if let Some(v) = pos.get(1) {
                    (v.as_mesh(&ctx)?, arg_names.pos.get(1).and_then(|o| o.as_deref()).unwrap_or("b"))
                } else if let Some(v) = kw.get("b") {
                    (v.as_mesh(&ctx)?, arg_names.kw.get("b").map(String::as_str).unwrap_or("b"))
                } else {
                    return Err(format!("{ctx}: missing part b"));
                };
                let rep = forma_core::spatial::clearance(&ma, &mb);
                self.scene.push_note(rep.summary(a_name, b_name));
                return Ok(Val::Num(rep.min_distance));
            }
            "section" => {
                let (m, part_name) = if let Some(v) = pos.first() {
                    (v.as_mesh(&ctx)?, arg_names.pos.first().and_then(|o| o.as_deref()).unwrap_or("part"))
                } else if let Some(v) = kw.get("part") {
                    (v.as_mesh(&ctx)?, arg_names.kw.get("part").map(String::as_str).unwrap_or("part"))
                } else if let Some(v) = kw.get("p") {
                    (v.as_mesh(&ctx)?, arg_names.kw.get("p").map(String::as_str).unwrap_or("part"))
                } else {
                    return Err(format!("{ctx}: missing part"));
                };
                let z = get_num(1, "z", Some(0.0))?;
                let rep = forma_core::spatial::section_z(&m, z);
                self.scene.push_note(rep.summary(part_name));
                return Ok(Val::Num(rep.area));
            }
            "features" | "facts" => {
                let (val, part_name) = if let Some(v) = pos.first() {
                    (v, arg_names.pos.first().and_then(|o| o.as_deref()))
                } else if let Some(v) = kw.get("part") {
                    (v, arg_names.kw.get("part").map(String::as_str))
                } else if let Some(v) = kw.get("p") {
                    (v, arg_names.kw.get("p").map(String::as_str))
                } else {
                    return Err(format!("{ctx}: missing part"));
                };
                if let Some(name) = part_name {
                    if let Ok((_, rep)) = self.scene.features(Some(name)) {
                        let count = (rep.planes.len() + rep.cylinders.len()) as f64;
                        let summary = rep.summary(name, self.scene.unit);
                        self.scene.push_note(summary);
                        return Ok(Val::Num(count));
                    }
                }
                let m = val.as_mesh(&ctx)?;
                let rep = forma_core::features::extract_features(&m);
                let count = (rep.planes.len() + rep.cylinders.len()) as f64;
                self.scene.push_note(rep.summary(part_name.unwrap_or("part"), self.scene.unit));
                return Ok(Val::Num(count));
            }
            "checkpoint" => {
                let tag = pos.first().or_else(|| kw.get("name")).or_else(|| kw.get("tag")).ok_or(format!("{ctx}: missing tag"))?.as_str(&ctx)?;
                self.scene.checkpoint(tag);
                return Ok(Val::Bool(true));
            }
            "rollback" => {
                let tag = pos.first().or_else(|| kw.get("name")).or_else(|| kw.get("tag")).ok_or(format!("{ctx}: missing tag"))?.as_str(&ctx)?;
                self.scene.rollback(tag).map_err(|e| format!("{ctx}: {e}"))?;
                self.vars.clear();
                for (k, &v) in self.scene.scalars() {
                    self.vars.insert(k.clone(), Val::Num(v));
                }
                return Ok(Val::Bool(true));
            }
            "units" | "unit" => {
                let name = pos.first().or_else(|| kw.get("unit")).or_else(|| kw.get("name")).ok_or(format!("{ctx}: missing unit name (m, cm, mm, um, in, ft)"))?.as_str(&ctx)?;
                self.scene.unit = forma_core::Unit::parse(name).map_err(|e| format!("{ctx}: {e}"))?;
                return Ok(Val::Bool(true));
            }
            "undo" => {
                self.scene.undo().map_err(|e| format!("{ctx}: {e}"))?;
                self.vars.clear();
                for (k, &v) in self.scene.scalars() {
                    self.vars.insert(k.clone(), Val::Num(v));
                }
                return Ok(Val::Bool(true));
            }
            "del" | "remove" => {
                let target = pos
                    .first()
                    .or_else(|| kw.get("name"))
                    .or_else(|| kw.get("tag"))
                    .ok_or(format!("{ctx}: missing part name"))?
                    .as_str(&ctx)?;
                self.scene.remove_part(target).map_err(|e| format!("{ctx}: {e}"))?;
                self.vars.remove(target);
                return Ok(Val::Bool(true));
            }
            "group" => {
                let path = pos
                    .first()
                    .or_else(|| kw.get("path"))
                    .or_else(|| kw.get("name"))
                    .ok_or(format!("{ctx}: missing group path (e.g. group(\"pavilion/drum\", [\"a\", \"b\"]))"))?
                    .as_str(&ctx)?
                    .to_string();
                let parts_val = kw
                    .get("parts")
                    .or_else(|| kw.get("children"))
                    .or_else(|| pos.get(1))
                    .ok_or(format!("{ctx}: missing parts list (e.g. [\"a\", \"b\"])"))?;
                let mut count = 0usize;
                match parts_val {
                    Val::Str(s) => {
                        self.scene.set_part_group(s, &path).map_err(|e| format!("{ctx}: {e}"))?;
                        count += 1;
                    }
                    Val::List(items) => {
                        for it in items {
                            let pname = it.as_str(&ctx)?;
                            self.scene.set_part_group(pname, &path).map_err(|e| format!("{ctx}: {e}"))?;
                            count += 1;
                        }
                    }
                    _ => return Err(format!("{ctx}: parts must be a part name string or list of part name strings")),
                }
                return Ok(Val::Num(count as f64));
            }
            "inst" | "instance" => {
                let proto = kw
                    .get("part")
                    .or_else(|| kw.get("mesh"))
                    .or_else(|| kw.get("proto"))
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing prototype mesh"))?
                    .as_mesh(&ctx)?;
                let at_val = kw
                    .get("at")
                    .or_else(|| kw.get("pos"))
                    .or_else(|| pos.get(1))
                    .ok_or(format!("{ctx}: missing at=(x,y,z) or at=[(x,y,z), ...]"))?;
                let positions: Vec<Vec3> = if let Ok(v) = at_val.as_vec3(&ctx) {
                    vec![v]
                } else {
                    at_val.as_vec3_list(&ctx)?
                };
                let n = positions.len();
                if n == 0 {
                    return Err(format!("{ctx}: at list must not be empty"));
                }
                let rots: Vec<Vec3> = if let Some(rv) = kw.get("rot").or_else(|| kw.get("rotate")).or_else(|| pos.get(2)) {
                    if let Ok(v) = rv.as_vec3(&ctx) {
                        vec![v; n]
                    } else {
                        let list = rv.as_vec3_list(&ctx)?;
                        if list.len() == 1 {
                            vec![list[0]; n]
                        } else if list.len() == n {
                            list
                        } else {
                            return Err(format!("{ctx}: rot list length ({}) must match at length ({n})", list.len()));
                        }
                    }
                } else {
                    vec![Vec3::ZERO; n]
                };
                let parse_scale_item = |v: &Val| -> Result<Vec3, String> {
                    if let Ok(s) = v.as_num(&ctx) {
                        if !s.is_finite() || s <= 1e-9 {
                            return Err(format!("{ctx}: scale must be positive (got {s})"));
                        }
                        Ok(Vec3::splat(s))
                    } else {
                        let sv = v.as_vec3(&ctx)?;
                        if sv.x <= 1e-9 || sv.y <= 1e-9 || sv.z <= 1e-9 {
                            return Err(format!("{ctx}: scale components must be positive"));
                        }
                        Ok(sv)
                    }
                };
                let scales: Vec<Vec3> = if let Some(sv) = kw.get("scale").or_else(|| pos.get(3)) {
                    if let Ok(one) = parse_scale_item(sv) {
                        vec![one; n]
                    } else if let Val::List(items) = sv {
                        let mut out = Vec::with_capacity(items.len());
                        for it in items {
                            out.push(parse_scale_item(it)?);
                        }
                        if out.len() == 1 {
                            vec![out[0]; n]
                        } else if out.len() == n {
                            out
                        } else {
                            return Err(format!("{ctx}: scale list length ({}) must match at length ({n})", out.len()));
                        }
                    } else {
                        return Err(format!("{ctx}: invalid scale value"));
                    }
                } else {
                    vec![Vec3::new(1.0, 1.0, 1.0); n]
                };
                let grp = kw
                    .get("group")
                    .or_else(|| kw.get("parent"))
                    .map(|v| v.as_str(&ctx).map(str::to_string))
                    .transpose()?;
                let default_name = arg_names
                    .pos
                    .first()
                    .and_then(|o| o.as_deref())
                    .or_else(|| arg_names.kw.get("part").map(String::as_str))
                    .or_else(|| arg_names.kw.get("proto").map(String::as_str))
                    .map(|s| s.trim_start_matches('_'))
                    .filter(|s| !s.is_empty())
                    .unwrap_or("inst");
                let inst_name = kw
                    .get("name")
                    .map(|v| v.as_str(&ctx))
                    .transpose()?
                    .unwrap_or(default_name)
                    .to_string();
                let transforms: Vec<forma_core::instancing::Trs> = (0..n)
                    .map(|i| {
                        forma_core::instancing::Trs::from_translation_rot_deg_scale(
                            positions[i],
                            rots[i],
                            scales[i],
                        )
                    })
                    .collect();
                let added = self
                    .scene
                    .add_instances(inst_name, proto, transforms, grp)
                    .map_err(|e| format!("{ctx}: {e}"))?;
                return Ok(Val::Num(added as f64));
            }
            // Functional call equivalents of pipeline ops: e.g. cut(base, cyl(...)), bevel(nut, top_rim, 0.1)
            "add" | "union" | "cut" | "sub" | "diff" | "intersect" | "bevel" | "shell"
            | "extrude" | "inset" | "subsurf" | "subdiv" | "move" | "translate" | "rot"
            | "rotate" | "scale" | "align_z0" | "align" | "on" | "place_on" | "mirror"
            | "pattern_linear" | "pattern_radial" | "array" | "radial"
            | "mat" | "material" | "color"
            | "decimate" | "lod" | "smooth" | "flat" | "solidify" | "deform"
            | "unwrap" | "uv" | "remesh" | "bisect" => {
                if pos.is_empty() {
                    return Err(format!("{ctx}: requires target mesh as first argument (or use `mesh | {name}(...)`)"));
                }
                let mut rest = pos;
                let base = rest.remove(0).as_mesh(&ctx)?;
                let out = self.apply_pipe_op(base, name, rest, kw, line)?;
                return Ok(Val::Mesh(out));
            }
            _ => {}
        }

        let op_id = self.scene.next_op();
        let mut mesh = match name {
            "box" => {
                let sx = get_num_any(0, &["sx", "x", "w", "width"], None)?;
                let sy = get_num_any(1, &["sy", "y", "d", "depth"], Some(sx))?;
                let sz = get_num_any(2, &["sz", "z", "h", "height"], Some(sy))?;
                if !sx.is_finite() || !sy.is_finite() || !sz.is_finite() || sx <= 1e-9 || sy <= 1e-9 || sz <= 1e-9 {
                    return Err(format!("{ctx}: box requires positive dimensions (sx={sx}, sy={sy}, sz={sz})"));
                }
                forma_core::primitives::make_box(sx, sy, sz, op_id)
            }
            "cyl" | "cylinder" | "prism" => {
                let r = get_num_any(0, &["r", "radius"], None)?;
                let h = get_num_any(1, &["h", "height", "len", "length"], None)?;
                if !r.is_finite() || !h.is_finite() || r <= 1e-9 || h <= 1e-9 {
                    return Err(format!("{ctx}: cyl requires positive radius and height (r={r}, h={h})"));
                }
                let segs = whole_count(get_num_any(2, &["segs", "segments", "sides"], Some(32.0))?, &ctx)?;
                warn_if_clamped(self.scene, "cyl", "segs", segs, 3, 128);
                let mut m = forma_core::primitives::make_cylinder(r, h, segs, op_id);
                let axis = kw
                    .get("axis")
                    .or_else(|| pos.get(3))
                    .and_then(|v| v.as_str(&ctx).ok())
                    .unwrap_or("z");
                match axis.to_lowercase().as_str() {
                    "x" => m.rotate_deg(0.0, 90.0, 0.0),
                    "y" => m.rotate_deg(90.0, 0.0, 0.0),
                    _ => {}
                }
                m
            }
            "cone" | "frustum" => {
                let r0 = get_num_any(0, &["r0", "r_bot", "r_bottom"], None)?;
                let r1 = get_num_any(1, &["r1", "r_top"], None)?;
                let h = get_num_any(2, &["h", "height"], None)?;
                if !h.is_finite() || h <= 1e-9 || !r0.is_finite() || !r1.is_finite() || r0 < 0.0 || r1 < 0.0 || r0.max(r1) <= 1e-9 {
                    return Err(format!("{ctx}: cone requires positive height and at least one positive radius (r0={r0}, r1={r1}, h={h})"));
                }
                let segs = whole_count(get_num_any(3, &["segs", "segments"], Some(32.0))?, &ctx)?;
                warn_if_clamped(self.scene, "cone", "segs", segs, 3, 128);
                let mut m = forma_core::primitives::make_cone(r0, r1, h, segs, op_id);
                if let Some(ax) = kw.get("axis").and_then(|v| v.as_str(&ctx).ok()) {
                    match ax.to_lowercase().as_str() {
                        "x" => m.rotate_deg(0.0, 90.0, 0.0),
                        "y" => m.rotate_deg(90.0, 0.0, 0.0),
                        _ => {}
                    }
                }
                m
            }
            "sphere" => {
                let r = get_num_any(0, &["r", "radius"], None)?;
                if !r.is_finite() || r <= 1e-9 {
                    return Err(format!("{ctx}: sphere requires positive radius (r={r})"));
                }
                let segs = whole_count(get_num_any(1, &["segs", "segments"], Some(32.0))?, &ctx)?;
                warn_if_clamped(self.scene, "sphere", "segs", segs, 4, 96);
                forma_core::primitives::make_sphere(r, segs, (segs / 2).max(12), op_id)
            }
            "torus" => {
                let maj = get_num_any(0, &["R", "major"], None)?;
                let min = get_num_any(1, &["r", "minor"], None)?;
                if !maj.is_finite() || !min.is_finite() || maj <= 1e-9 || min <= 1e-9 {
                    return Err(format!("{ctx}: torus requires positive major and minor radii (R={maj}, r={min})"));
                }
                let segs = whole_count(get_num_any(2, &["segs", "segments"], Some(32.0))?, &ctx)?;
                warn_if_clamped(self.scene, "torus", "segs", segs, 6, 96);
                forma_core::primitives::make_torus(maj, min, segs, (segs / 2).max(12), op_id)
            }
            "revolve" => {
                let prof_val = kw
                    .get("profile")
                    .or_else(|| kw.get("points"))
                    .or_else(|| kw.get("pts"))
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing profile list"))?;
                let prof = prof_val.as_vec2_list(&ctx)?;
                let segs = whole_count(get_num_any(1, &["segs", "segments"], Some(32.0))?, &ctx)?;
                warn_if_clamped(self.scene, "revolve", "segs", segs, 6, 128);
                forma_core::primitives::make_revolve(&prof, segs, op_id).map_err(|e| format!("{ctx}: {e}"))?
            }
            "arc_tube" => {
                let center = if let Some(v) = kw.get("center").or_else(|| kw.get("at")).or_else(|| pos.first()) {
                    v.as_vec3(&ctx)?
                } else {
                    Vec3::ZERO
                };
                let rx = get_num_any(1, &["rx", "r_x"], None)?;
                let rz = get_num_any(2, &["rz", "r_z"], Some(rx))?;
                let start = get_num_any(3, &["start", "start_deg", "a0"], Some(-90.0))?;
                let end = get_num_any(4, &["end", "end_deg", "a1"], Some(90.0))?;
                let r = get_num_any(5, &["r", "tube_r", "radius"], Some(0.08))?;
                let segs = whole_count(get_num_any(6, &["segs", "segments", "arc_segs"], Some(16.0))?, &ctx)?;
                warn_if_clamped(self.scene, "arc_tube", "segs", segs, 4, 128);
                forma_core::primitives::make_arc_tube(center, rx, rz, start, end, r, segs, 12, op_id)
                    .map_err(|e| format!("{ctx}: {e}"))?
            }
            "tube" => {
                let pts = kw
                    .get("points")
                    .or_else(|| kw.get("pts"))
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing points"))?
                    .as_vec3_list(&ctx)?;
                let r = get_num_any(1, &["r", "radius"], Some(0.08))?;
                let segs = whole_count(get_num_any(2, &["segs", "segments"], Some(12.0))?, &ctx)?;
                warn_if_clamped(self.scene, "tube", "segs", segs, 6, 64);
                let closed = kw.get("closed").map(|v| v.as_bool(&ctx)).transpose()?.unwrap_or(false);
                forma_core::primitives::make_tube(&pts, r, segs, closed, op_id).map_err(|e| format!("{ctx}: {e}"))?
            }
            "extrude2d" => {
                let pts = kw
                    .get("points")
                    .or_else(|| kw.get("pts"))
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing points"))?
                    .as_vec2_list(&ctx)?;
                let z0 = get_num(1, "z0", Some(0.0))?;
                let z1 = get_num(2, "z1", Some(1.0))?;
                let mut m2 = if let Some(holes_v) = kw.get("holes") {
                    let mut holes: Vec<Vec<(f64, f64)>> = Vec::new();
                    if let Val::List(items) = holes_v {
                        for h in items {
                            holes.push(h.as_vec2_list(&ctx)?);
                        }
                    } else {
                        return Err(format!("{ctx}: holes must be list of 2D polygons"));
                    }
                    forma_core::curves::make_extrude_2d_with_holes(&pts, &holes, z0, z1, op_id)
                        .map_err(|e| format!("{ctx}: {e}"))?
                } else {
                    forma_core::primitives::make_extrude_2d(&pts, z0, z1, op_id)
                        .map_err(|e| format!("{ctx}: {e}"))?
                };
                // The profile lies in `plane`; the extrusion runs along the remaining axis
                // from z0 to z1 (xz: profile (x, z), extruded along +y; yz: profile (y, z), along +x).
                if let Some(pl) = kw.get("plane") {
                    let pl = pl.as_str(&ctx)?.to_lowercase();
                    match pl.as_str() {
                        "xy" => {}
                        "xz" => {
                            for v in &mut m2.verts {
                                *v = Vec3::new(v.x, v.z, v.y);
                            }
                            m2.flip_winding();
                        }
                        "yz" => {
                            for v in &mut m2.verts {
                                *v = Vec3::new(v.z, v.x, v.y);
                            }
                        }
                        other => return Err(format!("{ctx}: plane=\"{other}\"; fix: plane=\"xy\", \"xz\" (profile (x,z), depth along y) or \"yz\" (profile (y,z), depth along x)")),
                    }
                }
                m2
            }
            "pipe" | "hollow_cyl" => {
                let r_out = get_num_any(0, &["r_out", "ro", "outer", "r"], None)?;
                let r_in = get_num_any(1, &["r_in", "ri", "inner"], None)?;
                let h = get_num_any(2, &["h", "height", "len", "length"], None)?;
                let segs = whole_count(get_num_any(3, &["segs", "segments"], Some(32.0))?, &ctx)?;
                warn_if_clamped(self.scene, "pipe", "segs", segs, 6, 128);
                let mut m = forma_core::primitives::make_pipe(r_out, r_in, h, segs, op_id)
                    .map_err(|e| format!("{ctx}: {e}"))?;
                let axis = kw
                    .get("axis")
                    .or_else(|| pos.get(4))
                    .and_then(|v| v.as_str(&ctx).ok())
                    .unwrap_or("z");
                match axis.to_lowercase().as_str() {
                    "x" => m.rotate_deg(0.0, 90.0, 0.0),
                    "y" => m.rotate_deg(90.0, 0.0, 0.0),
                    _ => {}
                }
                m
            }
            "loft" => {
                let secs_val = kw
                    .get("sections")
                    .or_else(|| kw.get("profiles"))
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing sections [(z, [(x,y),...]), ...]"))?;
                let mut sections: Vec<(f64, Vec<(f64, f64)>)> = Vec::new();
                if let Val::List(items) = secs_val {
                    for it in items {
                        if let Val::List(pair) = it {
                            if pair.len() == 2 {
                                let z = pair[0].as_num(&ctx)?;
                                let poly = pair[1].as_vec2_list(&ctx)?;
                                sections.push((z, poly));
                                continue;
                            }
                        }
                        return Err(format!("{ctx}: each loft section must be (z, [(x,y), ...])"));
                    }
                } else {
                    return Err(format!("{ctx}: sections must be a list"));
                }
                let segs = whole_count(get_num_any(1, &["segs", "segments"], Some(24.0))?, &ctx)?;
                let thickness = get_num_any(2, &["thickness", "t", "wall"], Some(0.0))?;
                let align = kw
                    .get("align")
                    .map(|v| v.as_bool(&ctx))
                    .transpose()?
                    .unwrap_or(true);
                warn_if_clamped(self.scene, "loft", "segs", segs, 8, 128);
                let smooth = match kw.get("smooth") {
                    None | Some(Val::Bool(false)) => forma_core::primitives::LoftSmooth::Linear,
                    Some(Val::Bool(true)) => forma_core::primitives::LoftSmooth::C1,
                    Some(Val::Str(st)) => match st.to_lowercase().as_str() {
                        "linear" | "none" | "c0" => forma_core::primitives::LoftSmooth::Linear,
                        "c1" => forma_core::primitives::LoftSmooth::C1,
                        "c2" => forma_core::primitives::LoftSmooth::C2,
                        other => return Err(format!("{ctx}: smooth=\"{other}\" is not a smoothness; fix: smooth=true, \"c1\" (through the sections, no overshoot control) or \"c2\" (curvature-continuous)")),
                    },
                    Some(other) => return Err(format!("{ctx}: smooth= got {}; fix: smooth=true, \"c1\" or \"c2\"", other.kind())),
                };
                let steps = whole_count(
                    kw.get("steps")
                        .map(|v| v.as_num(&ctx))
                        .transpose()?
                        .unwrap_or(6.0),
                    &ctx,
                )?;
                if steps > 64 {
                    return Err(format!("{ctx}: steps={steps} is too many rings between sections; fix: use steps up to 64"));
                }
                forma_core::primitives::make_loft_smooth(
                    &sections, segs, thickness, align, smooth, steps, op_id,
                )
                .map_err(|e| format!("{ctx}: {e}"))?
            }
            "sheet" => {
                let rows_val = kw
                    .get("rows")
                    .or_else(|| kw.get("grid"))
                    .or_else(|| kw.get("points"))
                    .or_else(|| kw.get("pts"))
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing 3D point grid [[(x,y,z),...], ...]"))?;
                let mut grid: Vec<Vec<Vec3>> = Vec::new();
                if let Val::List(row_vals) = rows_val {
                    for rv in row_vals {
                        grid.push(rv.as_vec3_list(&ctx)?);
                    }
                } else {
                    return Err(format!("{ctx}: rows must be a list of 3D point lists"));
                }
                let thickness = get_num_any(1, &["thickness", "t", "wall"], Some(0.02))?;
                let wrap_u = kw
                    .get("wrap_u")
                    .or_else(|| kw.get("closed"))
                    .or_else(|| pos.get(2))
                    .map(|v| v.as_bool(&ctx))
                    .transpose()?
                    .unwrap_or(false);
                forma_core::primitives::make_sheet(&grid, thickness, wrap_u, op_id)
                    .map_err(|e| format!("{ctx}: {e}"))?
            }
            "thread" | "helix" => {
                let r_min = get_num_any(0, &["r_minor", "r_min", "r_in", "r0", "r"], None)?;
                let r_maj = get_num_any(1, &["r_major", "r_maj", "r_out", "r1"], Some(r_min * 1.15))?;
                let pitch = get_num_any(2, &["pitch", "p"], Some(r_min * 0.3))?;
                let turns = get_num_any(3, &["turns", "n"], Some(4.0))?;
                let segs = whole_count(get_num_any(4, &["segs", "segments"], Some(28.0))?, &ctx)?;
                warn_if_clamped(self.scene, "thread", "segs", segs, 12, 96);
                forma_core::primitives::make_thread(r_min, r_maj, pitch, turns, segs, op_id)
                    .map_err(|e| format!("{ctx}: {e}"))?
            }
            "sweep" => {
                let prof = kw
                    .get("profile")
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing 2D profile"))?
                    .as_vec2_list(&ctx)?;
                let path = kw
                    .get("path")
                    .or_else(|| pos.get(1))
                    .ok_or(format!("{ctx}: missing 3D path"))?
                    .as_vec3_list(&ctx)?;
                let closed = kw.get("closed").map(|v| v.as_bool(&ctx)).transpose()?.unwrap_or(false);
                let scale_end = kw.get("scale_end").or_else(|| kw.get("taper")).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(1.0);
                let twist_deg = kw.get("twist").or_else(|| kw.get("twist_deg")).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(0.0);
                if (scale_end - 1.0).abs() > 1e-6 || twist_deg.abs() > 1e-6 {
                    forma_core::curves::make_sweep_advanced(&prof, &path, scale_end, twist_deg, closed, op_id)
                        .map_err(|e| format!("{ctx}: {e}"))?
                } else {
                    forma_core::primitives::make_sweep(&prof, &path, closed, op_id)
                        .map_err(|e| format!("{ctx}: {e}"))?
                }
            }
            "text3d" | "text" => {
                let txt = kw
                    .get("text")
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing text string"))?
                    .as_str(&ctx)?;
                let h = get_num_any(1, &["size", "h", "height"], Some(0.5))?;
                let d = get_num_any(2, &["depth", "d", "t"], Some(0.1))?;
                forma_core::primitives::make_text_3d(txt, h, d, op_id)
                    .map_err(|e| format!("{ctx}: {e}"))?
            }
            "gear" => {
                let teeth = whole_count(get_num_any(0, &["teeth", "z", "n"], None)?, &ctx)?;
                let module = get_num_any(1, &["module", "m"], Some(1.0))?;
                let h = get_num_any(2, &["h", "height"], Some(1.0))?;
                let pa = get_num_any(3, &["pressure_angle", "pa"], Some(20.0))?;
                let bore = get_num_any(4, &["bore", "bore_r"], Some(0.0))?;
                forma_core::primitives::make_gear(teeth, module, h, pa, bore, op_id)
                    .map_err(|e| format!("{ctx}: {e}"))?
            }
            "load" | "import" => {
                let path_or_key = kw
                    .get("path")
                    .or_else(|| kw.get("file"))
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing path/asset string"))?
                    .as_str(&ctx)?;
                let yup = kw
                    .get("yup")
                    .or_else(|| pos.get(1))
                    .map(|v| v.as_bool(&ctx))
                    .transpose()?;
                self.scene
                    .load_asset_mesh_with_opts(path_or_key, yup)
                    .map_err(|e| format!("{ctx}: {e}"))?
            }
            _ => {
                let mut known: Vec<&str> = CALL_NAMES.to_vec();
                known.extend_from_slice(PIPE_OP_NAMES);
                return Err(format!("{ctx}: unknown function '{name}'{}", unknown_name_hint(name, &known)));
            }
        };

        // Optional placement kwargs common to all primitives: rot=, at= (single OR multi-point!), z0=
        if let Some(rot) = kw.get("rot").or_else(|| kw.get("rotate")) {
            let rv = rot.as_vec3(&ctx)?;
            mesh.rotate_deg(rv.x, rv.y, rv.z);
        }
        if name != "arc_tube" {
            if let Some(at) = kw.get("at").or_else(|| kw.get("center")) {
                let pts = at.as_vec3_list(&ctx)?;
                if pts.len() > MAX_BATCH_POINTS {
                    return Err(format!("{ctx}: at=[...] count {} exceeds limit ({MAX_BATCH_POINTS}); fix: pattern fewer copies or merge them into one part", pts.len()));
                }
                if pts.len() == 1 {
                    mesh.translate(pts[0]);
                } else if pts.len() > 1 {
                    let base = mesh;
                    let base_bb = base.aabb();
                    let mut combined = PolyMesh::new();
                    let mut inst_bbs: Vec<Aabb> = Vec::with_capacity(pts.len());
                    for p in pts {
                        let mut inst = base.clone();
                        inst.translate(p);
                        let ibb = if base_bb.is_valid() {
                            Aabb {
                                min: base_bb.min + p,
                                max: base_bb.max + p,
                            }
                        } else {
                            inst.aabb()
                        };
                        if combined.faces.is_empty() {
                            combined = inst;
                        } else if inst_bbs.iter().any(|b| b.overlaps(&ibb, 1e-5)) {
                            combined = forma_core::boolean::boolean_op(&combined, &inst, BoolOp::Union, None, op_id)
                                .map_err(|e| format!("{ctx}: {e}"))?;
                        } else {
                            combined.append_mesh(&inst);
                        }
                        if self.scene.max_faces_per_part > 0 && combined.faces.len() > self.scene.max_faces_per_part {
                            return Err(format!(
                                "{ctx}: at=[...] exceeded face limit ({} > {})",
                                combined.faces.len(),
                                self.scene.max_faces_per_part
                            ));
                        }
                        inst_bbs.push(ibb);
                    }
                    mesh = combined;
                }
            }
        }
        if name != "extrude2d" {
            if let Some(z0v) = kw.get("z0") {
                let z0 = z0v.as_num(&ctx)?;
                let bb = mesh.aabb();
                if bb.is_valid() {
                    mesh.translate(Vec3::new(0.0, 0.0, z0 - bb.min.z));
                }
            }
        }
        Ok(Val::Mesh(mesh))
    }

    fn apply_pipe_op(
        &mut self,
        mesh: PolyMesh,
        op_name: &str,
        pos: Vec<Val>,
        kw: HashMap<String, Val>,
        line: usize,
    ) -> Result<PolyMesh, String> {
        self.apply_pipe_op_inner(mesh, op_name, pos, kw, line)
            .map_err(|err| attach_topic_usage_hint(op_name, err))
    }

    fn apply_pipe_op_inner(
        &mut self,
        mut mesh: PolyMesh,
        op_name: &str,
        pos: Vec<Val>,
        kw: HashMap<String, Val>,
        line: usize,
    ) -> Result<PolyMesh, String> {
        let ctx = format!("line {line}: | {op_name}()");
        if let Some(allowed) = allowed_pipe_kwargs(op_name) {
            check_allowed_kwargs(&kw, allowed, &ctx)?;
        }
        check_positional_count(pos.len(), max_pipe_positional(op_name), allowed_pipe_kwargs(op_name), &ctx)?;
        let op_id = self.scene.next_op();
        match op_name {
            "add" | "union" | "cut" | "sub" | "diff" | "intersect" => {
                let kind = match op_name {
                    "add" | "union" => BoolOp::Union,
                    "intersect" => BoolOp::Intersect,
                    _ => BoolOp::Difference,
                };
                let other_mesh = pos
                    .first()
                    .or_else(|| kw.get("other"))
                    .ok_or(format!("{ctx}: missing operand"))?
                    .as_mesh(&ctx)?;
                let placements = if let Some(at) = kw.get("at") {
                    let pts = at.as_vec3_list(&ctx)?;
                    if pts.len() > MAX_BATCH_POINTS {
                        return Err(format!("{ctx}: at=[...] count {} exceeds limit ({MAX_BATCH_POINTS}); fix: pattern fewer copies or merge them into one part", pts.len()));
                    }
                    pts
                } else {
                    vec![Vec3::ZERO]
                };
                if placements.len() > 1 {
                    let tools: Vec<PolyMesh> = placements
                        .into_iter()
                        .map(|p| {
                            let mut inst = other_mesh.clone();
                            if p.len_sq() > 1e-12 {
                                inst.translate(p);
                            }
                            inst
                        })
                        .collect();
                    mesh = forma_core::boolean::boolean_batch(&mesh, &tools, kind, None, op_id)
                        .map_err(|e| format!("{ctx}: {e}"))?;
                } else if let Some(&p) = placements.first() {
                    let mut inst = other_mesh;
                    if p.len_sq() > 1e-12 {
                        inst.translate(p);
                    }
                    let before_v = mesh.signed_volume();
                    let shells_before = if kind == BoolOp::Union {
                        shell_count(&mesh)
                    } else {
                        0
                    };
                    let (ba, bb) = (mesh.aabb(), inst.aabb());
                    let tool_v = inst.signed_volume();
                    mesh = forma_core::boolean::boolean_op(&mesh, &inst, kind, None, op_id)
                        .map_err(|e| format!("{ctx}: {e}"))?;
                    let after_v = mesh.signed_volume();
                    let tol = 1e-9 * before_v.abs().max(tool_v.abs()).max(1e-12);
                    let span = |b: &forma_core::math::Aabb| {
                        format!(
                            "x {:.4}..{:.4} y {:.4}..{:.4} z {:.4}..{:.4}",
                            b.min.x, b.max.x, b.min.y, b.max.y, b.min.z, b.max.z
                        )
                    };
                    match kind {
                        BoolOp::Difference if (after_v - before_v).abs() <= tol => {
                            self.scene.push_warning(format!(
                                "line {line}: | {op_name}() removed nothing — the cutter ({}) does not reach the part ({}); fix: move or rotate the cutter into the part",
                                span(&bb),
                                span(&ba)
                            ));
                        }
                        BoolOp::Union if shell_count(&mesh) > shells_before => {
                            self.scene.push_warning(format!(
                                "line {line}: | {op_name}() joins pieces that do not touch ({} and {}); the part is now in separate pieces; fix: move the added piece until it overlaps the part slightly",
                                span(&ba),
                                span(&bb)
                            ));
                        }
                        BoolOp::Intersect if after_v.abs() <= tol => {
                            self.scene.push_warning(format!("line {line}: | intersect() left nothing — the shapes do not overlap; fix: check both positions"));
                        }
                        _ => {}
                    }
                }
                Ok(mesh)
            }
            "fillet" => {
                // A true rounded fillet: never falls back to a chamfer. Defaults: sharp edges, 6 segments.
                let sel_s = kw
                    .get("edges")
                    .or_else(|| pos.first())
                    .map(|v| v.as_str(&ctx))
                    .transpose()?
                    .unwrap_or("sharp");
                let sel = EdgeSelector::parse_simple(sel_s).map_err(|e| format!("{ctx}: {e}"))?;
                let r = kw
                    .get("r")
                    .or_else(|| kw.get("radius"))
                    .or_else(|| kw.get("w"))
                    .or_else(|| kw.get("width"))
                    .or_else(|| pos.get(1))
                    .ok_or(format!("{ctx}: missing radius; fix: | fillet(\"sharp\", r=0.5) — edges then radius"))?
                    .as_num(&ctx)?;
                let segs = whole_count(
                    kw.get("segs")
                        .or_else(|| kw.get("segments"))
                        .or_else(|| pos.get(2))
                        .map(|v| v.as_num(&ctx))
                        .transpose()?
                        .unwrap_or(6.0),
                    &ctx,
                )?;
                if segs < 2 {
                    return Err(format!("{ctx}: segs={segs} would be a chamfer; fix: use segs ≥ 2, or | bevel(edges, w) for a chamfer"));
                }
                let (out, warn) =
                    forma_core::ops::bevel_edges_with_warning(&mesh, &sel, r, segs, op_id)
                        .map_err(|e| format!("{ctx}: {e}"))?;
                if let Some(msg) = warn {
                    if msg.contains("chamfer") {
                        return Err(format!("{ctx}: could not round these edges ({msg}); fix: fillet fewer edges or a smaller radius"));
                    }
                    self.scene.push_warning(msg);
                }
                Ok(out)
            }
            "bevel" => {
                let sel_s = kw
                    .get("edges")
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing edges selector"))?
                    .as_str(&ctx)?;
                let sel = EdgeSelector::parse_simple(sel_s).map_err(|e| format!("{ctx}: {e}"))?;
                let w = kw
                    .get("w")
                    .or_else(|| kw.get("width"))
                    .or_else(|| kw.get("r"))
                    .or_else(|| kw.get("radius"))
                    .or_else(|| pos.get(1))
                    .ok_or(format!("{ctx}: missing width"))?
                    .as_num(&ctx)?;
                let segs = whole_count(
                    kw.get("segs")
                        .or_else(|| kw.get("segments"))
                        .or_else(|| pos.get(2))
                        .map(|v| v.as_num(&ctx))
                        .transpose()?
                        .unwrap_or(1.0),
                    &ctx,
                )?;
                let (out, warn) = forma_core::ops::bevel_edges_with_warning(&mesh, &sel, w, segs, op_id)
                    .map_err(|e| format!("{ctx}: {e}"))?;
                if let Some(msg) = warn {
                    self.scene.push_warning(msg);
                }
                Ok(out)
            }
            "shell" => {
                let t = kw
                    .get("t")
                    .or_else(|| kw.get("thickness"))
                    .or_else(|| kw.get("wall"))
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing thickness"))?
                    .as_num(&ctx)?;
                let open_top = kw.get("open_top").or_else(|| pos.get(1)).map(|v| v.as_bool(&ctx)).transpose()?.unwrap_or(true);
                forma_core::ops::shell_solid(&mesh, t, open_top, op_id).map_err(|e| format!("{ctx}: {e}"))
            }
            "extrude" => {
                let sel_s = kw.get("faces").or_else(|| pos.first()).ok_or(format!("{ctx}: missing faces selector"))?.as_str(&ctx)?;
                let sel = FaceSelector::parse_simple(sel_s).map_err(|e| format!("{ctx}: {e}"))?;
                let dist = kw.get("dist").or_else(|| kw.get("d")).or_else(|| pos.get(1)).ok_or(format!("{ctx}: missing dist"))?.as_num(&ctx)?;
                forma_core::ops::extrude_faces(&mesh, &sel, dist, None, op_id).map_err(|e| format!("{ctx}: {e}"))
            }
            "inset" => {
                let sel_s = kw.get("faces").or_else(|| pos.first()).ok_or(format!("{ctx}: missing faces selector"))?.as_str(&ctx)?;
                let sel = FaceSelector::parse_simple(sel_s).map_err(|e| format!("{ctx}: {e}"))?;
                let amt = kw.get("amt").or_else(|| kw.get("amount")).or_else(|| pos.get(1)).ok_or(format!("{ctx}: missing amount"))?.as_num(&ctx)?;
                let depth = kw.get("depth").or_else(|| pos.get(2)).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(0.0);
                forma_core::ops::inset_faces(&mesh, &sel, amt, depth, op_id).map_err(|e| format!("{ctx}: {e}"))
            }
            "subsurf" | "subdiv" => {
                let lv = kw
                    .get("levels")
                    .or_else(|| kw.get("level"))
                    .or_else(|| kw.get("n"))
                    .or_else(|| pos.first())
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(1.0);
                let lv = whole_count(lv, &ctx)?;
                warn_if_clamped(self.scene, "subsurf", "levels", lv, 0, 4);
                let crease_deg = if let Some(cv) = kw.get("crease").or_else(|| pos.get(1)) {
                    match cv {
                        Val::Bool(true) => Some(55.0),
                        Val::Bool(false) => None,
                        Val::Num(deg) if deg.is_finite() && *deg > 0.0 => Some(*deg),
                        Val::Num(deg) if deg.is_finite() && *deg <= 0.0 => None,
                        _ => {
                            return Err(format!(
                                "{ctx}: invalid crease value (expected bool or finite angle in degrees)"
                            ))
                        }
                    }
                } else {
                    None
                };
                let eff_lv = lv.min(4);
                if self.scene.max_faces_per_part > 0 && eff_lv > 0 {
                    let corners: usize = mesh.faces.iter().map(|f| f.verts.len()).sum();
                    let est_faces = corners.saturating_mul(4usize.saturating_pow((eff_lv - 1) as u32));
                    if est_faces > self.scene.max_faces_per_part {
                        return Err(format!(
                            "{ctx}: subsurf({lv}) would produce ~{est_faces} faces, exceeding max_faces_per_part ({})",
                            self.scene.max_faces_per_part
                        ));
                    }
                }
                Ok(forma_core::ops::subsurf_catmull_clark_creased(
                    &mesh, lv, crease_deg, op_id,
                ))
            }
            "move" | "translate" => {
                let v = if pos.len() == 1 {
                    pos[0].as_vec3(&ctx)?
                } else {
                    Vec3::new(
                        pos.first()
                            .map(|v| v.as_num(&ctx))
                            .transpose()?
                            .unwrap_or(0.0),
                        pos.get(1)
                            .map(|v| v.as_num(&ctx))
                            .transpose()?
                            .unwrap_or(0.0),
                        pos.get(2)
                            .map(|v| v.as_num(&ctx))
                            .transpose()?
                            .unwrap_or(0.0),
                    )
                };
                mesh.translate(v);
                self.note_rigid(&fm::IDENTITY, v);
                Ok(mesh)
            }
            "rot" | "rotate" => {
                let rx = pos
                    .first()
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                let ry = pos
                    .get(1)
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                let rz = pos
                    .get(2)
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                mesh.rotate_deg(rx, ry, rz);
                self.note_rigid(&Vec3::euler_xyz_deg_matrix(rx, ry, rz), Vec3::ZERO);
                Ok(mesh)
            }
            "scale" => {
                let sx = pos
                    .first()
                    .ok_or(format!("{ctx}: missing scale"))?
                    .as_num(&ctx)?;
                let sy = pos
                    .get(1)
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(sx);
                let sz = pos
                    .get(2)
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(sy);
                if !sx.is_finite()
                    || !sy.is_finite()
                    || !sz.is_finite()
                    || sx.abs() <= 1e-9
                    || sy.abs() <= 1e-9
                    || sz.abs() <= 1e-9
                {
                    return Err(format!(
                        "{ctx}: scale requires non-zero finite axes (sx={sx}, sy={sy}, sz={sz})"
                    ));
                }
                mesh.scale(Vec3::new(sx, sy, sz));
                Ok(mesh)
            }
            "align_z0" => {
                let z = pos
                    .first()
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                let bb = mesh.aabb();
                if bb.is_valid() {
                    mesh.translate(Vec3::new(0.0, 0.0, z - bb.min.z));
                }
                Ok(mesh)
            }
            "align" => {
                let ax = kw
                    .get("axis")
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing axis"))?
                    .as_str(&ctx)?
                    .chars()
                    .next()
                    .unwrap_or('z');
                let mode = kw
                    .get("mode")
                    .or_else(|| pos.get(1))
                    .map(|v| v.as_str(&ctx))
                    .transpose()?
                    .unwrap_or("min");
                let val = kw
                    .get("val")
                    .or_else(|| kw.get("to"))
                    .or_else(|| pos.get(2))
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                forma_core::spatial::align_mesh(&mut mesh, ax, mode, val)
                    .map_err(|e| format!("{ctx}: {e}"))?;
                Ok(mesh)
            }
            "on" | "place_on" => {
                let gap = kw
                    .get("gap")
                    .or_else(|| pos.get(1))
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                let first = pos.first().or_else(|| kw.get("base")).ok_or(format!(
                    "{ctx}: missing base part; fix: | on(base) or | on(base.top, gap=0)"
                ))?;
                if let Val::Str(_) = first {
                    // Connector form: own `bottom` centre onto the target connector (translation only).
                    let (part, conn, c) = self.target_ref(&pos, &kw, 0, "base", "top", &ctx)?;
                    let own = self.own_connector(&mesh, "bottom", &ctx)?;
                    let t = c.o() + c.a() * gap - own.o();
                    self.rigid(&mut mesh, &fm::IDENTITY, t);
                    self.push_relation(relation(
                        "on",
                        "bottom",
                        &part,
                        &conn,
                        &[("gap", gap)],
                        "touch",
                        line,
                    ));
                    return Ok(mesh);
                }
                let base = first.as_mesh(&ctx)?;
                let before = mesh.aabb().min.z;
                forma_core::spatial::place_on_mesh(&mut mesh, &base, gap);
                let dz = mesh.aabb().min.z - before;
                self.note_rigid(&fm::IDENTITY, Vec3::new(0.0, 0.0, dz));
                if let Some(Some(part)) = self
                    .pipe_names
                    .pos
                    .first()
                    .cloned()
                    .or_else(|| Some(self.pipe_names.kw.get("base").cloned()))
                {
                    if self.scene.get_part(&part).is_ok() {
                        self.push_relation(relation(
                            "on",
                            "bottom",
                            &part,
                            "top",
                            &[("gap", gap)],
                            "touch",
                            line,
                        ));
                    }
                }
                Ok(mesh)
            }
            "attach" => {
                // Own connector `at` faces the target connector: axes opposite, references
                // aligned (then turned by `spin`), origins coincide (+ gap along the target axis).
                let (part, conn, c) = self.target_ref(&pos, &kw, 0, "to", "top", &ctx)?;
                let at = kw
                    .get("at")
                    .map(|v| v.as_str(&ctx).map(str::to_string))
                    .transpose()?
                    .unwrap_or_else(|| "bottom".into());
                let gap = kw
                    .get("gap")
                    .or_else(|| pos.get(1))
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                let spin = kw
                    .get("spin")
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                let own = self.own_connector(&mesh, &at, &ctx)?;
                let r_to = c.r().mul_mat3(&fm::rot_axis_deg(c.a(), spin));
                let m = fm::rot_align(own.a(), own.r(), -c.a(), r_to);
                let o = own.o().mul_mat3(&m);
                let t = c.o() + c.a() * gap - o;
                self.rigid(&mut mesh, &m, t);
                self.push_relation(relation(
                    "attach",
                    &at,
                    &part,
                    &conn,
                    &[("gap", gap), ("spin", spin)],
                    "touch",
                    line,
                ));
                Ok(mesh)
            }
            "flush" => {
                // Slide along the target connector's axis until the part rests on its plane.
                let (part, conn, c) = self.target_ref(&pos, &kw, 0, "to", "top", &ctx)?;
                let gap = kw
                    .get("gap")
                    .or_else(|| pos.get(1))
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                let a = c.a();
                let lo = mesh
                    .verts
                    .iter()
                    .map(|v| v.dot(a))
                    .fold(f64::INFINITY, f64::min);
                let t = a * (c.o().dot(a) + gap - lo);
                self.rigid(&mut mesh, &fm::IDENTITY, t);
                let own = ["bottom", "top", "+x", "-x", "+y", "-y"]
                    .into_iter()
                    .min_by(|x, y| {
                        let d = |n: &str| {
                            fm::auto_connectors(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0))[n]
                                .a()
                                .dot(a)
                        };
                        d(x).total_cmp(&d(y))
                    })
                    .unwrap_or("bottom");
                self.push_relation(relation(
                    "flush",
                    own,
                    &part,
                    &conn,
                    &[("gap", gap)],
                    "touch",
                    line,
                ));
                Ok(mesh)
            }
            "coaxial" => {
                // Own vertical axis onto the target axis (rotating if they differ); free to turn
                // about it and slide along it. `along=` fixes the axial offset of the own axis base.
                let (part, conn, c) = self.target_ref(&pos, &kw, 0, "to", "axis", &ctx)?;
                let at = kw
                    .get("at")
                    .map(|v| v.as_str(&ctx).map(str::to_string))
                    .transpose()?
                    .unwrap_or_else(|| "axis".into());
                let own = self.own_connector(&mesh, &at, &ctx)?;
                let m = fm::rot_between(own.a(), c.a());
                let o = own.o().mul_mat3(&m);
                let a = c.a();
                let d = c.o() - o;
                let mut t = d - a * d.dot(a);
                let mut params = vec![];
                if let Some(al) = kw.get("along").map(|v| v.as_num(&ctx)).transpose()? {
                    t += a * (d.dot(a) + al);
                    params.push(("along", al));
                }
                self.rigid(&mut mesh, &m, t);
                let mut r = relation("coaxial", &at, &part, &conn, &params, "free", line);
                r.free_axis = Some((c.origin, c.axis));
                r.free_kind = Some("rotate+slide".into());
                self.push_relation(r);
                Ok(mesh)
            }
            "through" => {
                // Declares an intended overlap (a spout through a wall, a shaft through a bore).
                let (part, conn, _) = self.target_ref(&pos, &kw, 0, "to", "center", &ctx)?;
                let depth = kw
                    .get("depth")
                    .or_else(|| pos.get(1))
                    .map(|v| v.as_num(&ctx))
                    .transpose()?;
                let params: Vec<(&str, f64)> =
                    depth.map(|d| vec![("depth", d)]).unwrap_or_default();
                self.push_relation(relation(
                    "through", "center", &part, &conn, &params, "through", line,
                ));
                Ok(mesh)
            }
            "hinge" | "slide" => {
                // Leaves one degree of freedom about/along the named connector's axis.
                let (part, conn, c) = self.target_ref(&pos, &kw, 0, "at", "axis", &ctx)?;
                let range = match kw.get("range").or_else(|| pos.get(1)) {
                    None => None,
                    Some(Val::List(v)) if v.len() == 2 => {
                        let (lo, hi) = (v[0].as_num(&ctx)?, v[1].as_num(&ctx)?);
                        if lo > hi {
                            return Err(format!("{ctx}: range ({lo}, {hi}) is reversed; fix: write (smaller, larger)"));
                        }
                        Some((lo, hi))
                    }
                    Some(other) => {
                        return Err(format!(
                            "{ctx}: range got {}; fix: range=(0, 110)",
                            other.kind()
                        ))
                    }
                };
                let at_v = kw
                    .get("angle")
                    .or_else(|| kw.get("pos"))
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                if op_name == "hinge" {
                    if at_v != 0.0 {
                        let m = fm::rot_axis_deg(c.a(), at_v);
                        let t = c.o() - c.o().mul_mat3(&m);
                        self.rigid(&mut mesh, &m, t);
                    }
                } else if at_v != 0.0 {
                    self.rigid(&mut mesh, &fm::IDENTITY, c.a() * at_v);
                }
                let mut r = relation(
                    op_name,
                    "",
                    &part,
                    &conn,
                    &[(if op_name == "hinge" { "angle" } else { "pos" }, at_v)],
                    "touch",
                    line,
                );
                r.free_axis = Some((c.origin, c.axis));
                r.free_kind = Some(
                    if op_name == "hinge" {
                        "rotate"
                    } else {
                        "slide"
                    }
                    .into(),
                );
                r.range = range;
                self.push_relation(r);
                Ok(mesh)
            }
            "onto" => {
                // Attach to the target's outer surface: a ray from the target's vertical axis at
                // height z, azimuth az (degrees from +x) finds the surface; the part is turned by
                // az about z and its `at` connector (default -x, the side facing the body) placed there.
                let (part, _, c) = self.target_ref(&pos, &kw, 0, "to", "axis", &ctx)?;
                let az = kw
                    .get("az")
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                let gap = kw
                    .get("gap")
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0);
                let at = kw
                    .get("at")
                    .map(|v| v.as_str(&ctx).map(str::to_string))
                    .transpose()?
                    .unwrap_or_else(|| "-x".into());
                let m = fm::rot_axis_deg(Vec3::Z, az);
                let own = self.own_connector(&mesh, &at, &ctx)?;
                let o = own.o().mul_mat3(&m);
                let z = kw
                    .get("z")
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(o.z);
                let dir = Vec3::new(az.to_radians().cos(), az.to_radians().sin(), 0.0);
                let start = Vec3::new(c.o().x, c.o().y, z);
                let target_mesh = std::sync::Arc::clone(
                    self.scene
                        .get_part(&part)
                        .map_err(|e| format!("{ctx}: {e}"))?,
                );
                let (hit, n) = fm::ray_far_hit(&target_mesh, start, dir).ok_or(format!(
                    "{ctx}: no surface of '{part}' at height {z} toward az={az}; fix: choose z within the part's height"
                ))?;
                let t = hit + n * gap - o;
                self.rigid(&mut mesh, &m, t);
                self.push_relation(relation(
                    "on_surface",
                    &at,
                    &part,
                    "surface",
                    &[("az", az), ("z", z), ("gap", gap)],
                    "touch",
                    line,
                ));
                Ok(mesh)
            }
            "connector" => {
                let cname = kw.get("name").or_else(|| pos.first()).ok_or(format!("{ctx}: missing name; fix: | connector(\"spout_tip\", at=(x, y, z), axis=(0, 0, 1))"))?.as_str(&ctx)?.to_string();
                let at = kw
                    .get("at")
                    .or_else(|| pos.get(1))
                    .ok_or(format!("{ctx}: missing at=(x, y, z)"))?
                    .as_vec3(&ctx)?;
                let axis = kw
                    .get("axis")
                    .or_else(|| pos.get(2))
                    .map(|v| v.as_vec3(&ctx))
                    .transpose()?
                    .unwrap_or(Vec3::Z);
                let refd = kw
                    .get("ref")
                    .map(|v| v.as_vec3(&ctx))
                    .transpose()?
                    .unwrap_or(Vec3::X);
                if axis.len() < 1e-12 {
                    return Err(format!(
                        "{ctx}: axis is zero; fix: give a direction like (0, 0, 1)"
                    ));
                }
                if !self.recording() {
                    return Err(format!("{ctx}: connectors belong to a part; fix: put | connector(...) in the part's own line, not inside an argument"));
                }
                if let Some(m) = self.meta.as_mut() {
                    m.connectors
                        .insert(cname, Connector::new(at, axis, refd, "user"));
                }
                Ok(mesh)
            }
            "finish" => {
                let fname = kw
                    .get("name")
                    .or_else(|| pos.first())
                    .ok_or(format!(
                        "{ctx}: missing finish name; fix: | finish(\"cast_aluminium\", wear=0.2)"
                    ))?
                    .as_str(&ctx)?
                    .to_string();
                let Some(f) = forma_core::finishes::find(&fname) else {
                    let names: Vec<&str> = forma_core::finishes::FINISHES
                        .iter()
                        .map(|f| f.name)
                        .collect();
                    return Err(format!(
                        "{ctx}: no finish '{fname}'{}; fix: use one of {}",
                        unknown_name_hint(&fname, &names)
                            .split(';')
                            .next()
                            .unwrap_or(""),
                        names.join(", ")
                    ));
                };
                let knob_names = forma_core::finishes::knob_names(f);
                let mut knobs = BTreeMap::new();
                let mut seed = 1u64;
                let mut tint: Option<[f32; 3]> = None;
                for (k, v) in &kw {
                    match k.as_str() {
                        "name" => {}
                        "seed" => seed = whole_count(v.as_num(&ctx)?, &ctx)? as u64,
                        "color" => {
                            if !f.tintable {
                                return Err(format!("{ctx}: {} has its own colour; fix: drop color= or choose a tintable finish (painted_metal, abs_matte, abs_gloss, glazed_ceramic, rubber)", f.name));
                            }
                            let c = v.as_rgba(&ctx)?;
                            tint = Some([c[0], c[1], c[2]]);
                        }
                        kn if knob_names.contains(&kn) => {
                            let x = v.as_num(&ctx)?;
                            if !(0.0..=1.0).contains(&x) {
                                return Err(format!("{ctx}: {kn}={x}; fix: knobs run 0..1 (0 = none, 1 = strongest)"));
                            }
                            knobs.insert(kn.to_string(), x);
                        }
                        other => {
                            return Err(format!(
                                "{ctx}: {} has no knob '{other}'; fix: use {}, seed or color",
                                f.name,
                                knob_names.join(", ")
                            ))
                        }
                    }
                }
                if !self.recording() {
                    return Err(format!("{ctx}: a finish belongs to a whole part; fix: put | finish(...) at the end of the part's own line"));
                }
                let (col, metallic, rough, _why) =
                    forma_core::finishes::constant_approx(f, &knobs, tint);
                let mat = forma_core::Material {
                    name: format!("finish:{}", f.name),
                    color: [
                        col[0],
                        col[1],
                        col[2],
                        if f.transmission > 0.5 { 0.25 } else { 1.0 },
                    ],
                    metallic,
                    roughness: rough,
                    emissive: [0.0; 3],
                    emissive_strength: 1.0,
                    transmission: f.transmission,
                    ior: f.ior,
                    double_sided: false,
                };
                mesh.assign_material(mat, None);
                if let Some(m) = self.meta.as_mut() {
                    m.finish = Some(fm::FinishSpec { name: f.name.to_string(), knobs, seed, color: tint });
                }
                Ok(mesh)
            }
            "capacity" => {
                let vol = kw
                    .get("volume")
                    .or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing volume; fix: | capacity(150ml)"))?
                    .as_num(&ctx)?;
                let fill_z = kw
                    .get("fill")
                    .or_else(|| pos.get(1))
                    .map(|v| v.as_num(&ctx))
                    .transpose()?;
                if vol <= 0.0 {
                    return Err(format!(
                        "{ctx}: capacity {vol} must be > 0; fix: write it with a unit, e.g. 150ml"
                    ));
                }
                if !self.recording() {
                    return Err(format!("{ctx}: capacity belongs to a part; fix: put it on the container's own line"));
                }
                if let Some(m) = self.meta.as_mut() {
                    m.capacity = Some(fm::CapacityRec {
                        volume: vol,
                        fill_z,
                        line,
                    });
                }
                Ok(mesh)
            }
            "mat" | "material" => {
                let mname = kw
                    .get("name")
                    .or_else(|| pos.first())
                    .map(|v| v.as_str(&ctx))
                    .transpose()?
                    .unwrap_or("mat")
                    .to_string();
                let mut rgba = if let Some(cv) = kw.get("color").or_else(|| pos.get(1)) {
                    cv.as_rgba(&ctx)?
                } else {
                    [0.78, 0.80, 0.84, 1.0]
                };
                let metallic = kw
                    .get("metallic")
                    .or_else(|| kw.get("m"))
                    .or_else(|| pos.get(2))
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0) as f32;
                let roughness = kw
                    .get("roughness")
                    .or_else(|| kw.get("r"))
                    .or_else(|| pos.get(3))
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.5) as f32;
                if let Some(av) = kw
                    .get("alpha")
                    .or_else(|| kw.get("opacity"))
                    .or_else(|| kw.get("a"))
                    .or_else(|| pos.get(4))
                {
                    rgba[3] = av.as_num(&ctx)? as f32;
                }
                rgba = [
                    rgba[0].clamp(0.0, 1.0),
                    rgba[1].clamp(0.0, 1.0),
                    rgba[2].clamp(0.0, 1.0),
                    rgba[3].clamp(0.0, 1.0),
                ];
                let emissive = if let Some(ev) = kw.get("emissive") {
                    let v = ev.as_vec3(&ctx)?;
                    [
                        (v.x as f32).clamp(0.0, 1.0),
                        (v.y as f32).clamp(0.0, 1.0),
                        (v.z as f32).clamp(0.0, 1.0),
                    ]
                } else {
                    [0.0, 0.0, 0.0]
                };
                let emissive_strength = kw
                    .get("emissive_strength")
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(1.0) as f32;
                let transmission = kw
                    .get("transmission")
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(0.0) as f32;
                let ior = kw
                    .get("ior")
                    .map(|v| v.as_num(&ctx))
                    .transpose()?
                    .unwrap_or(1.5) as f32;
                let double_sided = kw
                    .get("double_sided")
                    .map(|v| v.as_bool(&ctx))
                    .transpose()?
                    .unwrap_or(false);
                let tag_filter = kw.get("faces").or_else(|| kw.get("tag")).map(|v| v.as_str(&ctx)).transpose()?;
                let mat = forma_core::Material {
                    name: mname,
                    color: rgba,
                    metallic: metallic.clamp(0.0, 1.0),
                    roughness: roughness.clamp(0.0, 1.0),
                    emissive,
                    emissive_strength: emissive_strength.max(0.0),
                    transmission: transmission.clamp(0.0, 1.0),
                    ior: ior.clamp(1.0, 3.0),
                    double_sided,
                };
                mesh.assign_material(mat, tag_filter);
                Ok(mesh)
            }
            "color" => {
                let mut rgba = if pos.len() == 1 {
                    pos[0].as_rgba(&ctx)?
                } else {
                    let r = pos.first().ok_or(format!("{ctx}: missing r"))?.as_num(&ctx)? as f32;
                    let g = pos.get(1).ok_or(format!("{ctx}: missing g"))?.as_num(&ctx)? as f32;
                    let b = pos.get(2).ok_or(format!("{ctx}: missing b"))?.as_num(&ctx)? as f32;
                    let a = pos.get(3).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(1.0) as f32;
                    [r, g, b, a]
                };
                if let Some(av) = kw.get("alpha").or_else(|| kw.get("opacity")).or_else(|| kw.get("a")) {
                    rgba[3] = av.as_num(&ctx)? as f32;
                }
                rgba = [
                    rgba[0].clamp(0.0, 1.0),
                    rgba[1].clamp(0.0, 1.0),
                    rgba[2].clamp(0.0, 1.0),
                    rgba[3].clamp(0.0, 1.0),
                ];
                let tag_filter = kw.get("faces").or_else(|| kw.get("tag")).map(|v| v.as_str(&ctx)).transpose()?;
                let name = if rgba[3] < 1.0 - 1e-4 {
                    format!("rgba_{:.2}_{:.2}_{:.2}_{:.2}", rgba[0], rgba[1], rgba[2], rgba[3])
                } else {
                    format!("rgb_{:.2}_{:.2}_{:.2}", rgba[0], rgba[1], rgba[2])
                };
                let mat = forma_core::Material {
                    name,
                    color: rgba,
                    metallic: 0.0,
                    roughness: 0.5,
                    ..Default::default()
                };
                mesh.assign_material(mat, tag_filter);
                Ok(mesh)
            }
            "mirror" => {
                let ax = pos.first().or_else(|| kw.get("axis")).ok_or(format!("{ctx}: missing axis"))?.as_str(&ctx)?.chars().next().unwrap_or('x');
                let u = kw.get("union").or_else(|| pos.get(1)).map(|v| v.as_bool(&ctx)).transpose()?.unwrap_or(true);
                forma_core::ops::mirror_mesh(&mesh, ax, u, op_id).map_err(|e| format!("{ctx}: {e}"))
            }
            "pattern_linear" | "array" => {
                let cnt = whole_count(kw.get("count").or_else(|| kw.get("n")).or_else(|| pos.first()).ok_or(format!("{ctx}: missing count"))?.as_num(&ctx)?, &ctx)?;
                let step = kw.get("step").or_else(|| pos.get(1)).ok_or(format!("{ctx}: missing step (dx,dy,dz)"))?.as_vec3(&ctx)?;
                let u = kw.get("union").or_else(|| pos.get(2)).map(|v| v.as_bool(&ctx)).transpose()?.unwrap_or(true);
                forma_core::ops::array_linear_bounded(&mesh, cnt, step, u, self.scene.max_faces_per_part, op_id).map_err(|e| format!("{ctx}: {e}"))
            }
            "pattern_radial" | "radial" => {
                let cnt = whole_count(kw.get("count").or_else(|| kw.get("n")).or_else(|| pos.first()).ok_or(format!("{ctx}: missing count"))?.as_num(&ctx)?, &ctx)?;
                let (pos_r, pos_u) = match pos.get(1) {
                    Some(Val::Bool(_)) => (None, pos.get(1)),
                    Some(_) => (pos.get(1), pos.get(2)),
                    None => (None, None),
                };
                let radius = kw.get("r").or_else(|| kw.get("radius")).or(pos_r).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(0.0);
                let axis = match kw.get("axis") {
                    Some(v) => v.as_str(&ctx)?.chars().next().unwrap_or('z'),
                    None => 'z',
                };
                let u = kw.get("union").or(pos_u).map(|v| v.as_bool(&ctx)).transpose()?.unwrap_or(true);
                forma_core::ops::array_radial_ex_bounded(&mesh, cnt, radius, axis, u, self.scene.max_faces_per_part, op_id).map_err(|e| format!("{ctx}: {e}"))
            }
            "decimate" | "lod" => {
                let ratio = kw.get("ratio").or_else(|| pos.first()).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(0.5);
                let target_faces = kw.get("faces").or_else(|| kw.get("target_faces")).map(|v| v.as_num(&ctx)).transpose()?.map(|x| x.max(4.0) as usize);
                forma_core::ops::decimate_mesh(&mesh, ratio, target_faces, op_id).map_err(|e| format!("{ctx}: {e}"))
            }
            "smooth" => {
                let angle = kw.get("angle").or_else(|| pos.first()).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(35.0);
                let weighted = kw.get("weighted").or_else(|| pos.get(1)).map(|v| v.as_bool(&ctx)).transpose()?.unwrap_or(true);
                mesh.smooth_angle_deg = Some(angle.clamp(0.0, 180.0));
                mesh.weighted_normals = weighted;
                Ok(mesh)
            }
            "flat" => {
                mesh.smooth_angle_deg = None;
                mesh.weighted_normals = false;
                Ok(mesh)
            }
            "solidify" => {
                let t = kw.get("t").or_else(|| kw.get("thickness")).or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing thickness"))?.as_num(&ctx)?;
                let offset = kw.get("offset").or_else(|| pos.get(1)).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(-1.0);
                let open_top = kw.get("open_top").or_else(|| pos.get(2)).map(|v| v.as_bool(&ctx)).transpose()?.unwrap_or(false);
                forma_core::deform::solidify_mesh(&mesh, t, offset, open_top, op_id).map_err(|e| format!("{ctx}: {e}"))
            }
            "deform" => {
                let mode = kw.get("mode").or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing deform mode (bend|twist|taper|curve|lattice)"))?.as_str(&ctx)?;
                match mode.to_lowercase().as_str() {
                    "curve" => {
                        let path = kw.get("path").or_else(|| pos.get(1))
                            .ok_or(format!("{ctx}: deform('curve') missing path=[(x,y,z),...]"))?.as_vec3_list(&ctx)?;
                        let axis = kw.get("axis").or_else(|| pos.get(2))
                            .and_then(|v| v.as_str(&ctx).ok()).and_then(|s| s.chars().next()).unwrap_or('z');
                        forma_core::deform::deform_curve(&mesh, &path, axis, op_id).map_err(|e| format!("{ctx}: {e}"))
                    }
                    "lattice" => {
                        let pts = kw.get("corners").or_else(|| pos.get(1))
                            .ok_or(format!("{ctx}: deform('lattice') missing 8 corner points"))?.as_vec3_list(&ctx)?;
                        let corners: [Vec3; 8] = pts.try_into().map_err(|pts: Vec<Vec3>| {
                            format!("{ctx}: deform('lattice') requires exactly 8 corner points, got {}", pts.len())
                        })?;
                        forma_core::deform::deform_lattice(&mesh, &corners, op_id).map_err(|e| format!("{ctx}: {e}"))
                    }
                    _ => {
                        let axis = kw.get("axis").or_else(|| pos.get(1))
                            .and_then(|v| v.as_str(&ctx).ok()).and_then(|s| s.chars().next()).unwrap_or('z');
                        let angle = kw.get("angle").or_else(|| pos.get(2)).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(45.0);
                        let factor = kw.get("factor").or_else(|| pos.get(2)).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(0.5);
                        let subdivs = whole_count(kw.get("subdivs").map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(0.0), &ctx)?;
                        forma_core::deform::deform_simple(&mesh, mode, axis, angle, factor, subdivs, op_id)
                            .map_err(|e| format!("{ctx}: {e}"))
                    }
                }
            }
            "unwrap" | "uv" => {
                let angle = kw.get("angle").or_else(|| pos.first()).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(45.0);
                let margin = kw.get("margin").or_else(|| pos.get(1)).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(0.01) as f32;
                let stats = forma_core::uv::unwrap_lscm(&mut mesh, angle, margin).map_err(|e| format!("{ctx}: {e}"))?;
                self.scene.push_note(format!(
                    "uv: charts={} util={:.1}% stretch={:.3} inv={}",
                    stats.charts, stats.utilization * 100.0, stats.mean_stretch, stats.inverted_tris
                ));
                Ok(mesh)
            }
            "remesh" => {
                let vs = kw.get("voxel_size").or_else(|| kw.get("size")).or_else(|| pos.first())
                    .map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(0.0);
                forma_core::remesh::remesh_voxel(&mesh, vs, op_id).map_err(|e| format!("{ctx}: {e}"))
            }
            "bisect" => {
                let n = kw.get("normal").or_else(|| pos.first())
                    .map(|v| v.as_vec3(&ctx)).transpose()?.unwrap_or(Vec3::Z);
                let offset = kw.get("offset").or_else(|| pos.get(1)).map(|v| v.as_num(&ctx)).transpose()?.unwrap_or(0.0);
                let clear_inner = kw.get("clear_inner").or_else(|| pos.get(2)).map(|v| v.as_bool(&ctx)).transpose()?.unwrap_or(false);
                forma_core::remesh::bisect_mesh(&mesh, n, offset, clear_inner, op_id).map_err(|e| format!("{ctx}: {e}"))
            }
            "group" => {
                let path = kw.get("path").or_else(|| kw.get("name")).or_else(|| pos.first())
                    .ok_or(format!("{ctx}: missing group path (e.g. | group(\"pavilion/drum\"))"))?.as_str(&ctx)?;
                self.pending_group = Some(path.to_string());
                Ok(mesh)
            }
            _ => Err(format!("{ctx}: unknown pipeline op '{op_name}'{}", unknown_name_hint(op_name, PIPE_OP_NAMES))),
        }
    }
}

pub fn eval_pipe(scene: &mut Scene, src: &str) -> Result<(), String> {
    let toks = tokenize(src)?;
    let mut vars = HashMap::new();
    for (k, &v) in scene.scalars() {
        vars.insert(k.clone(), Val::Num(v));
    }
    let mut p = Parser {
        toks,
        pos: 0,
        depth: 0,
        stmts: 0,
        comp_steps: 0,
        macro_depth: 0,
        macro_calls: 0,
        work_steps: 0,
        macro_stack: Vec::new(),
        scene,
        vars,
        macros: HashMap::new(),
        last_stmt_bare_selector: None,
        pending_group: None,
        meta: None,
        pipe_names: ArgNames::default(),
        incr: None,
    };
    p.run()
}

/// One statement of a program as the incremental evaluator sees it.
struct StmtInfo {
    text: String,
    key: String,
    defines: Vec<String>,
    is_def: bool,
    reads: Vec<String>,
}

fn split_statements(toks: &[(Tok, usize)]) -> Vec<StmtInfo> {
    let mut out = Vec::new();
    let mut i = 0;
    let mut seen: HashMap<String, usize> = HashMap::new();
    while i < toks.len() {
        while i < toks.len() && matches!(toks[i].0, Tok::Newline) {
            i += 1;
        }
        if i >= toks.len() || matches!(toks[i].0, Tok::Eof) {
            break;
        }
        let st = i;
        while i < toks.len() && !matches!(toks[i].0, Tok::Newline | Tok::Eof) {
            i += 1;
        }
        let body = &toks[st..i];
        let text = format!("{:?}", body.iter().map(|t| &t.0).collect::<Vec<_>>());
        let (defines, is_def, skip) = match body {
            [(Tok::Ident(d), _), (Tok::Ident(n), _), ..] if d == "def" => (vec![n.clone()], true, 2),
            [(Tok::Ident(pk), _), (Tok::Ident(n), _), (Tok::Eq, _), ..] if pk == "param" => (vec![n.clone()], false, 3),
            [(Tok::Ident(n), _), (Tok::Eq, _), ..] => (vec![n.clone()], false, 2),
            _ => (vec![], false, 0),
        };
        let mut reads: Vec<String> = body[skip.min(body.len())..]
            .iter()
            .filter_map(|t| if let Tok::Ident(n) = &t.0 { Some(n.clone()) } else { None })
            .collect();
        reads.sort();
        reads.dedup();
        let base = defines.first().cloned().unwrap_or_else(|| format!("~{text}"));
        let k = seen.entry(base.clone()).or_insert(0);
        let key = format!("{base}#{k}");
        *k += 1;
        out.push(StmtInfo { text, key, defines, is_def, reads });
    }
    out
}

/// Values a program's statements produced, kept between runs so that an edited program
/// re-evaluates only the statements whose inputs changed.
#[derive(Default, Clone)]
pub struct ProgramCache {
    stmts: Vec<CachedStmt>,
}

#[derive(Clone)]
struct CachedStmt {
    key: String,
    text: String,
    /// (name read, key of the statement that defined it at that point)
    deps: Vec<(String, Option<String>)>,
    vals: Vec<(String, Val)>,
}

impl ProgramCache {
    pub fn is_empty(&self) -> bool {
        self.stmts.is_empty()
    }
}

/// What an incremental run did.
#[derive(Debug, Default, Clone)]
pub struct IncrStats {
    pub statements: usize,
    /// Statements evaluated (changed, or depending on a change). `def` lines are re-registered
    /// every run and are not counted.
    pub evaluated: usize,
    pub reused: usize,
    pub evaluated_names: Vec<String>,
    pub removed_parts: Vec<String>,
}

/// Evaluates `src` against a scene that holds the result of the previous run recorded in
/// `cache`, re-evaluating only statements that changed or read something that changed.
/// With an empty cache every statement is evaluated. The cache is updated only on success.
pub fn eval_pipe_incremental(scene: &mut Scene, src: &str, cache: &mut ProgramCache) -> Result<IncrStats, String> {
    let toks = tokenize(src)?;
    let infos = split_statements(&toks);
    let old: HashMap<&str, &CachedStmt> = cache.stmts.iter().map(|c| (c.key.as_str(), c)).collect();
    let n = infos.len();
    let mut dirty = vec![false; n];
    let mut deps_all: Vec<Vec<(String, Option<String>)>> = Vec::with_capacity(n);
    let mut last_def: HashMap<String, usize> = HashMap::new();
    let mut barrier_dirty = false;
    for (i, info) in infos.iter().enumerate() {
        let deps: Vec<(String, Option<String>)> =
            info.reads.iter().map(|r| (r.clone(), last_def.get(r).map(|&j| infos[j].key.clone()))).collect();
        let dep_dirty = info.reads.iter().any(|r| last_def.get(r).is_some_and(|&j| dirty[j]));
        let same = old.get(info.key.as_str()).is_some_and(|c| c.text == info.text && c.deps == deps);
        let barrier = info.defines.is_empty();
        dirty[i] = !same || dep_dirty || barrier_dirty || (barrier && dirty[..i].iter().any(|&d| d));
        if barrier && dirty[i] {
            barrier_dirty = true;
        }
        for d in &info.defines {
            last_def.insert(d.clone(), i);
        }
        deps_all.push(deps);
    }
    // Parts defined by the previous version and by no statement now are removed.
    let now_defined: std::collections::HashSet<&str> = infos.iter().flat_map(|i| i.defines.iter().map(String::as_str)).collect();
    let mut removed = Vec::new();
    for c in &cache.stmts {
        for (name, v) in &c.vals {
            if matches!(v, Val::Mesh(_)) && !now_defined.contains(name.as_str()) && scene.get_part(name).is_ok() && !removed.contains(name) {
                scene.remove_part(name).map_err(|e| e.to_string())?;
                removed.push(name.clone());
            }
            if !now_defined.contains(name.as_str()) {
                scene.model.params.remove(name);
            }
        }
    }
    let restore: Vec<Vec<(String, Val)>> = infos
        .iter()
        .enumerate()
        .map(|(i, info)| if dirty[i] || info.is_def { vec![] } else { old.get(info.key.as_str()).map(|c| c.vals.clone()).unwrap_or_default() })
        .collect();
    let mut vars = HashMap::new();
    for (k, &v) in scene.scalars() {
        vars.insert(k.clone(), Val::Num(v));
    }
    let mut p = Parser {
        toks,
        pos: 0,
        depth: 0,
        stmts: 0,
        comp_steps: 0,
        macro_depth: 0,
        macro_calls: 0,
        work_steps: 0,
        macro_stack: Vec::new(),
        scene,
        vars,
        macros: HashMap::new(),
        last_stmt_bare_selector: None,
        pending_group: None,
        meta: None,
        pipe_names: ArgNames::default(),
        incr: Some(IncrRun {
            // `def` lines only register token ranges: always re-run, cheap, not counted.
            dirty: dirty.iter().zip(&infos).map(|(&d, i)| d || i.is_def).collect(),
            restore,
            defines: infos.iter().map(|i| i.defines.clone()).collect(),
            captured: vec![vec![]; n],
            idx: 0,
        }),
    };
    p.run()?;
    let run = p.incr.take().expect("incremental plan");
    let mut stats = IncrStats { statements: n, removed_parts: removed, ..Default::default() };
    let mut new_cache = Vec::with_capacity(n);
    for (i, info) in infos.into_iter().enumerate() {
        let vals = if dirty[i] || info.is_def {
            if dirty[i] && !info.is_def {
                stats.evaluated += 1;
                stats.evaluated_names.extend(info.defines.iter().cloned());
            }
            run.captured[i].clone()
        } else {
            stats.reused += 1;
            run.restore[i].clone()
        };
        new_cache.push(CachedStmt { key: info.key, text: info.text, deps: deps_all[i].clone(), vals });
    }
    cache.stmts = new_cache;
    Ok(stats)
}
