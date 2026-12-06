//! The claim grammar of `expect` statements (`docs/world/LANGUAGE.md` §6;
//! `docs/world/expect.md` §3).
//!
//! ```text
//! expect <S> clear [of <S2>] [within <len>] [over <motion>]   no interpenetration
//! expect gap <A> to <B> <op> <len>                             separation bound (also `clearance`)
//! expect <A> gap <op> <len>                                    to the nearest other thing
//! expect <A> travel <op> <len> over <motion>                   displacement over a motion
//! expect <A> : <B> = <p> : <q> over <motion>                   travel ratio
//! expect <A> stable [under <kg>]                               rests within its supports (with a load on top)
//! expect <B> on <A>  ·  expect <A> supports <B>                support relation
//! expect <actor> can reach <X> [arm=<len>] [shoulder=<len>]    reach
//! expect [camera] <cam> sees <X> >= <N>% [of frame]            screen share
//! expect <A> fits through <O>                                  passes an opening
//! expect <A> mass <op> <kg>  ·  expect <A> size|height|width|depth <op> <len|(x,y,z)>
//! expect <C> has <N> <stem>  ·  expect every <sel> has <N> <stem>       counts against a spec
//! expect <A> symmetric [about x|y|z]                           mirror pairs in a group
//! expect <A> coaxial <B> [within <len>]  ·  expect <A> aligned <B> [within <angle>]
//! expect <A> same as <B>  ·  expect <A> inside <B>  ·  expect <A> unchanged
//! expect <sel> spaced <len> [within <len>]                     equal spacing (pattern)
//! expect <doors> doorway clear                                 nothing in a door's clear zone
//! expect <sel> top <op> <len>                                  top above the floor beneath (reach)
//! expect [every] <C> uniform material                          one material per kind in a group
//! ```
//!
//! `<op>` is one of `<= >= < > =` (`=` takes `within`, default 1 % or 0.1 mm). Subjects are
//! paths, globs or selectors; a selector subject applies the claim to every member.

use crate::math::V3;
use crate::query::fmt::{deg, len_stmt, num_unit, trim, vec3};

/// Comparison operator with its tolerance for `=`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Op {
    Le,
    Ge,
    Lt,
    Gt,
    Eq(f64),
}

impl Op {
    pub fn word(&self) -> &'static str {
        match self {
            Op::Le => "<=",
            Op::Ge => ">=",
            Op::Lt => "<",
            Op::Gt => ">",
            Op::Eq(_) => "=",
        }
    }
    /// Signed margin of `value` against `limit` (positive = holds).
    pub fn margin(&self, value: f64, limit: f64) -> f64 {
        match self {
            Op::Le | Op::Lt => limit - value,
            Op::Ge | Op::Gt => value - limit,
            Op::Eq(tol) => tol - (value - limit).abs(),
        }
    }
    pub fn holds(&self, value: f64, limit: f64) -> bool {
        match self {
            Op::Lt => value < limit,
            Op::Gt => value > limit,
            _ => self.margin(value, limit) >= -1e-12,
        }
    }
}

/// Which size is bounded.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SizeKey {
    All,
    Height,
    Width,
    Depth,
}

/// A parsed claim. Paths and selectors are kept as text (resolved at each evaluation, so a
/// selector picks up new members).
#[derive(Clone, Debug, PartialEq)]
pub enum Claim {
    Clear {
        s: String,
        of: Option<String>,
        tol: f64,
        over: Option<String>,
    },
    Gap {
        a: String,
        b: Option<String>,
        op: Op,
        limit: f64,
    },
    Travel {
        a: String,
        op: Op,
        limit: f64,
        over: String,
    },
    Ratio {
        a: String,
        b: String,
        p: f64,
        q: f64,
        tol: f64,
        over: String,
    },
    Stable {
        a: String,
        load: f64,
    },
    On {
        b: String,
        a: String,
    },
    Reach {
        who: String,
        x: String,
        arm: f64,
        shoulder: f64,
    },
    Sees {
        cam: String,
        x: String,
        op: Op,
        frac: f64,
    },
    Fits {
        a: String,
        opening: String,
    },
    Mass {
        a: String,
        op: Op,
        kg: f64,
    },
    Size {
        a: String,
        key: SizeKey,
        op: Op,
        v: V3,
    },
    Count {
        c: String,
        every: bool,
        n: usize,
        stem: String,
    },
    Symmetric {
        a: String,
        axis: Option<usize>,
        tol: f64,
    },
    Coaxial {
        a: String,
        b: String,
        tol: f64,
    },
    Aligned {
        a: String,
        b: String,
        tol: f64,
    },
    Same {
        a: String,
        b: String,
    },
    Inside {
        a: String,
        b: String,
    },
    Unchanged {
        a: String,
    },
    Spaced {
        s: String,
        pitch: f64,
        tol: f64,
    },
    /// Nothing stands in a door's clear zone (the world's door clearance on both sides).
    DoorClear {
        s: String,
    },
    /// Top of each member above the floor beneath it.
    Top {
        s: String,
        op: Op,
        limit: f64,
    },
    /// Things of one kind (stem) in a container share a material.
    Uniform {
        c: String,
        every: bool,
    },
}

fn op_of(w: &str) -> Option<Op> {
    Some(match w {
        "<=" | "=<" | "≤" => Op::Le,
        ">=" | "=>" | "≥" => Op::Ge,
        "<" => Op::Lt,
        ">" => Op::Gt,
        "=" | "==" => Op::Eq(f64::NAN),
        _ => return None,
    })
}

/// Splits `text` into words, keeping `( ... )` together.
fn toks(text: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut depth = 0;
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
                    out.push(std::mem::take(&mut cur));
                }
            }
            c => cur.push(c),
        }
    }
    if !cur.is_empty() {
        out.push(cur);
    }
    // Split glued operators: `gap<=0.8mm` → `gap <= 0.8mm`.
    let mut v = Vec::new();
    for t in out {
        let mut done = false;
        for op in ["<=", ">=", "=<", "=>"] {
            if let Some(i) = t.find(op) {
                if i > 0 || t.len() > op.len() {
                    let (a, b) = (&t[..i], &t[i + op.len()..]);
                    if !a.is_empty() {
                        v.push(a.to_string());
                    }
                    v.push(op.to_string());
                    if !b.is_empty() {
                        v.push(b.to_string());
                    }
                    done = true;
                    break;
                }
            }
        }
        if !done {
            v.push(t);
        }
    }
    v
}

fn find(w: &[String], key: &str) -> Option<usize> {
    w.iter().position(|x| x == key)
}

fn num(s: &str, what: &str) -> Result<f64, String> {
    num_unit(s).ok_or_else(|| format!("'{s}' is not a {what} (a number with a unit, e.g. 0.8mm)"))
}

/// `within <x>` anywhere in the words (removed from them).
fn take_within(w: &mut Vec<String>) -> Result<Option<f64>, String> {
    match find(w, "within") {
        Some(k) => {
            let v = w
                .get(k + 1)
                .ok_or("within needs a value, e.g. within 0.1mm")?
                .clone();
            w.drain(k..k + 2);
            Ok(Some(num(&v, "tolerance")?))
        }
        None => Ok(None),
    }
}

fn take_over(w: &mut Vec<String>) -> Option<String> {
    let k = find(w, "over")?;
    let v = w[k + 1..].join(" ");
    w.truncate(k);
    Some(v)
}

fn take_kv(w: &mut Vec<String>, key: &str) -> Result<Option<f64>, String> {
    let pre = format!("{key}=");
    match w.iter().position(|x| x.starts_with(&pre)) {
        Some(k) => {
            let v = w.remove(k);
            Ok(Some(num(&v[pre.len()..], key)?))
        }
        None => Ok(None),
    }
}

/// The tolerance of `=` when none is written: 1 % of the limit, at least 0.1 mm.
pub fn default_tol(limit: f64) -> f64 {
    (limit.abs() * 0.01).max(1e-4)
}

fn eq_tol(op: Op, limit: f64, within: Option<f64>) -> Op {
    match op {
        Op::Eq(_) => Op::Eq(within.unwrap_or(default_tol(limit))),
        o => o,
    }
}

const FORMS: &str = "clear, gap, travel, ratio (A : B = 1 : 2), stable, on, supports, can reach, sees, fits through, mass, size/height/width/depth, has N <kind>, symmetric, coaxial, aligned, same as, inside, unchanged, spaced, doorway clear, top <= <len>, uniform material";

/// Parses a claim (the text after `expect`).
pub fn parse(text: &str) -> Result<Claim, String> {
    let mut w = toks(text.trim());
    if w.is_empty() {
        return Err(format!("empty claim; forms: {FORMS}"));
    }
    let within = take_within(&mut w)?;
    let over = take_over(&mut w);
    // Leading keywords.
    match w[0].as_str() {
        "gap" | "clearance" => {
            // gap A to B op L
            let t =
                find(&w, "to").ok_or("gap <A> to <B> <op> <len>, e.g. gap door to frame >= 2mm")?;
            let k = w
                .iter()
                .position(|x| op_of(x).is_some())
                .ok_or("gap <A> to <B> <op> <len>: the comparison is missing (<=, >=, =)")?;
            let limit = num(
                w.get(k + 1)
                    .ok_or("a length is missing after the comparison")?,
                "length",
            )?;
            let op = eq_tol(op_of(&w[k]).ok_or("op")?, limit, within);
            return Ok(Claim::Gap {
                a: w[1..t].join(" "),
                b: Some(w[t + 1..k].join(" ")),
                op,
                limit,
            });
        }
        "every" if find(&w, "uniform").is_some() => {
            let u = find(&w, "uniform").ok_or("uniform")?;
            return Ok(Claim::Uniform {
                c: w[1..u].join(" "),
                every: true,
            });
        }
        "every" => {
            let h = find(&w, "has").ok_or("every <selector> has <N> <kind>")?;
            let n: usize = w
                .get(h + 1)
                .and_then(|x| x.parse().ok())
                .ok_or("has <N> <kind>: N is a whole number")?;
            let stem = w.get(h + 2).ok_or("has <N> <kind>: the kind is missing")?;
            return Ok(Claim::Count {
                c: w[1..h].join(" "),
                every: true,
                n,
                stem: singular(stem),
            });
        }
        "camera" => {
            w.remove(0);
        }
        _ => {}
    }
    // Ratio: A : B = p : q
    if let Some(c) = find(&w, ":") {
        let e = find(&w, "=").ok_or("ratio: A : B = p : q")?;
        let p = num(w.get(e + 1).ok_or("ratio p")?, "number")?;
        let q = num(w.get(e + 3).ok_or("ratio q")?, "number")?;
        return Ok(Claim::Ratio {
            a: w[..c].join(" "),
            b: w[c + 1..e].join(" "),
            p,
            q,
            tol: within.unwrap_or(0.01),
            over: over.ok_or("a ratio holds over a motion: ... over <motion>")?,
        });
    }
    // Find the verb word (first keyword after the subject).
    let verbs = [
        "clear",
        "gap",
        "clearance",
        "travel",
        "stable",
        "on",
        "supports",
        "can",
        "sees",
        "fits",
        "mass",
        "size",
        "height",
        "width",
        "depth",
        "has",
        "symmetric",
        "coaxial",
        "aligned",
        "same",
        "inside",
        "unchanged",
        "spaced",
        "doorway",
        "top",
        "uniform",
    ];
    let k = w
        .iter()
        .enumerate()
        .skip(1)
        // `things on <path>` is a selector source, not the `on` claim.
        .find(|(k, x)| verbs.contains(&x.as_str()) && !(x.as_str() == "on" && w[k - 1] == "things"))
        .map(|(k, _)| k)
        .ok_or_else(|| format!("no claim word in '{text}'; forms: {FORMS}"))?;
    let subj = w[..k].join(" ");
    let rest: Vec<String> = w[k + 1..].to_vec();
    let cmp = |rest: &[String], what: &str| -> Result<(Op, String), String> {
        let o = rest
            .first()
            .and_then(|x| op_of(x))
            .ok_or_else(|| format!("{what} needs a comparison (<=, >=, =) and a value"))?;
        let v = rest
            .get(1)
            .ok_or_else(|| format!("{what}: the value is missing"))?
            .clone();
        Ok((o, v))
    };
    match w[k].as_str() {
        "clear" => {
            let of = if rest.first().map(String::as_str) == Some("of") {
                Some(rest[1..].join(" "))
            } else {
                None
            };
            Ok(Claim::Clear {
                s: subj,
                of,
                tol: within.unwrap_or(2e-4),
                over,
            })
        }
        "gap" | "clearance" => {
            let (o, v) = cmp(&rest, "gap")?;
            let limit = num(&v, "length")?;
            Ok(Claim::Gap {
                a: subj,
                b: None,
                op: eq_tol(o, limit, within),
                limit,
            })
        }
        "travel" => {
            let (o, v) = cmp(&rest, "travel")?;
            let limit = num(&v, "length")?;
            Ok(Claim::Travel {
                a: subj,
                op: eq_tol(o, limit, within),
                limit,
                over: over.ok_or("travel is measured over a motion: ... over <motion>")?,
            })
        }
        "stable" => {
            let load = if rest.first().map(String::as_str) == Some("under") {
                num(rest.get(1).ok_or("stable under <load>")?, "load")?
            } else {
                0.0
            };
            Ok(Claim::Stable { a: subj, load })
        }
        "on" => Ok(Claim::On {
            b: subj,
            a: rest.join(" "),
        }),
        "supports" => Ok(Claim::On {
            b: rest.join(" "),
            a: subj,
        }),
        "can" => {
            let mut r = rest;
            let arm = take_kv(&mut r, "arm")?.unwrap_or(0.7);
            let shoulder = take_kv(&mut r, "shoulder")?.unwrap_or(1.45);
            if r.first().map(String::as_str) != Some("reach") {
                return Err("<actor> can reach <thing>".into());
            }
            Ok(Claim::Reach {
                who: subj,
                x: r[1..].join(" "),
                arm,
                shoulder,
            })
        }
        "sees" => {
            let o = rest
                .iter()
                .position(|x| op_of(x).is_some())
                .ok_or("sees <thing> >= <N>% [of frame]")?;
            let frac = num(
                rest.get(o + 1).ok_or("sees: the share is missing")?,
                "share",
            )?;
            let op = op_of(&rest[o]).ok_or("op")?;
            Ok(Claim::Sees {
                cam: subj,
                x: rest[..o].join(" "),
                op: eq_tol(op, frac, within),
                frac,
            })
        }
        "fits" => {
            if rest.first().map(String::as_str) != Some("through") {
                return Err("<thing> fits through <opening>".into());
            }
            Ok(Claim::Fits {
                a: subj,
                opening: rest[1..].join(" "),
            })
        }
        "mass" => {
            let (o, v) = cmp(&rest, "mass")?;
            let kg = num(&v, "mass")?;
            Ok(Claim::Mass {
                a: subj,
                op: eq_tol(o, kg, within),
                kg,
            })
        }
        "size" | "height" | "width" | "depth" => {
            let (o, v) = cmp(&rest, "size")?;
            let key = match w[k].as_str() {
                "height" => SizeKey::Height,
                "width" => SizeKey::Width,
                "depth" => SizeKey::Depth,
                _ => SizeKey::All,
            };
            let vv = if key == SizeKey::All {
                vec3(&v).ok_or("size <op> (x,y,z) with units")?
            } else {
                V3::splat(num(&v, "length")?)
            };
            let lim = if key == SizeKey::All {
                vv.max_element()
            } else {
                vv.x
            };
            Ok(Claim::Size {
                a: subj,
                key,
                op: eq_tol(o, lim, within),
                v: vv,
            })
        }
        "has" => {
            let n: usize = rest
                .first()
                .and_then(|x| x.parse().ok())
                .ok_or("has <N> <kind>: N is a whole number")?;
            let stem = rest.get(1).ok_or("has <N> <kind>: the kind is missing")?;
            Ok(Claim::Count {
                c: subj,
                every: false,
                n,
                stem: singular(stem),
            })
        }
        "symmetric" => {
            let axis = match (
                rest.first().map(String::as_str),
                rest.get(1).map(String::as_str),
            ) {
                (Some("about"), Some("x")) => Some(0),
                (Some("about"), Some("y")) => Some(1),
                (Some("about"), Some("z")) => Some(2),
                (None, _) => None,
                _ => return Err("symmetric [about x|y|z]".into()),
            };
            Ok(Claim::Symmetric {
                a: subj,
                axis,
                tol: within.unwrap_or(1e-3),
            })
        }
        "coaxial" => Ok(Claim::Coaxial {
            a: subj,
            b: rest.join(" "),
            tol: within.unwrap_or(1e-4),
        }),
        "aligned" => Ok(Claim::Aligned {
            a: subj,
            b: rest.join(" "),
            tol: within.unwrap_or(0.5f64.to_radians()),
        }),
        "same" => {
            if rest.first().map(String::as_str) != Some("as") {
                return Err("<A> same as <B>".into());
            }
            Ok(Claim::Same {
                a: subj,
                b: rest[1..].join(" "),
            })
        }
        "inside" => Ok(Claim::Inside {
            a: subj,
            b: rest.join(" "),
        }),
        "unchanged" => Ok(Claim::Unchanged { a: subj }),
        "spaced" => Ok(Claim::Spaced {
            s: subj,
            pitch: num(rest.first().ok_or("spaced <pitch>")?, "length")?,
            tol: within.unwrap_or(1e-3),
        }),
        "doorway" => {
            if rest.first().map(String::as_str) != Some("clear") {
                return Err("<doors> doorway clear".into());
            }
            Ok(Claim::DoorClear { s: subj })
        }
        "top" => {
            let (o, v) = cmp(&rest, "top")?;
            let limit = num(&v, "length")?;
            Ok(Claim::Top {
                s: subj,
                op: eq_tol(o, limit, within),
                limit,
            })
        }
        "uniform" => {
            if rest.first().map(String::as_str) != Some("material") {
                return Err("<group> uniform material".into());
            }
            Ok(Claim::Uniform {
                c: subj,
                every: false,
            })
        }
        other => Err(format!("unknown claim word '{other}'; forms: {FORMS}")),
    }
}

/// The plural of a stem for `n` (`stool` → `stools`; one stays singular).
pub fn plural(stem: &str, n: usize) -> String {
    if n == 1 || stem.ends_with('s') {
        return stem.to_string();
    }
    if let Some(b) = stem.strip_suffix('y') {
        if !b.ends_with(['a', 'e', 'o', 'u']) {
            return format!("{b}ies");
        }
    }
    format!("{stem}s")
}

/// Plural kind words to their stem (`stools` → `stool`, `shelves` → `shelf`).
pub fn singular(s: &str) -> String {
    if let Some(b) = s.strip_suffix("ves") {
        return format!("{b}f");
    }
    if let Some(b) = s.strip_suffix("ies") {
        return format!("{b}y");
    }
    if s.ends_with("ss") {
        return s.to_string();
    }
    s.strip_suffix('s').unwrap_or(s).to_string()
}

/// `<op> <value>`, with `within` only when the tolerance is not the default for `limit`.
fn opv(op: Op, v: String, limit: f64) -> String {
    match op {
        Op::Eq(t) if t.is_finite() && (t - default_tol(limit)).abs() > 1e-15 => {
            format!("= {v} within {}", len_stmt(t))
        }
        o => format!("{} {v}", o.word()),
    }
}

/// Canonical text of a claim (parse → print → parse is the identity).
pub fn print(c: &Claim) -> String {
    match c {
        Claim::Clear { s, of, tol, over } => {
            let mut t = format!("{s} clear");
            if let Some(o) = of {
                t += &format!(" of {o}");
            }
            if (*tol - 2e-4).abs() > 1e-12 {
                t += &format!(" within {}", len_stmt(*tol));
            }
            if let Some(m) = over {
                t += &format!(" over {m}");
            }
            t
        }
        Claim::Gap {
            a,
            b: Some(b),
            op,
            limit,
        } => format!("gap {a} to {b} {}", opv(*op, len_stmt(*limit), *limit)),
        Claim::Gap {
            a,
            b: None,
            op,
            limit,
        } => format!("{a} gap {}", opv(*op, len_stmt(*limit), *limit)),
        Claim::Travel { a, op, limit, over } => {
            format!(
                "{a} travel {} over {over}",
                opv(*op, len_stmt(*limit), *limit)
            )
        }
        Claim::Ratio {
            a,
            b,
            p,
            q,
            tol,
            over,
        } => format!(
            "{a} : {b} = {} : {}{} over {over}",
            trim(*p, 6),
            trim(*q, 6),
            if (*tol - 0.01).abs() > 1e-12 {
                format!(" within {}", trim(*tol, 6))
            } else {
                String::new()
            }
        ),
        Claim::Stable { a, load } => {
            if *load > 0.0 {
                format!("{a} stable under {}kg", trim(*load, 3))
            } else {
                format!("{a} stable")
            }
        }
        Claim::On { b, a } => format!("{b} on {a}"),
        Claim::Reach {
            who,
            x,
            arm,
            shoulder,
        } => {
            let mut t = format!("{who} can reach {x}");
            if (*arm - 0.7).abs() > 1e-12 {
                t += &format!(" arm={}", len_stmt(*arm));
            }
            if (*shoulder - 1.45).abs() > 1e-12 {
                t += &format!(" shoulder={}", len_stmt(*shoulder));
            }
            t
        }
        Claim::Sees { cam, x, op, frac } => format!(
            "{cam} sees {x} {}",
            match op {
                Op::Eq(t) => format!(
                    "= {}% within {}%",
                    trim(frac * 100.0, 3),
                    trim(t * 100.0, 3)
                ),
                o => format!("{} {}%", o.word(), trim(frac * 100.0, 3)),
            }
        ),
        Claim::Fits { a, opening } => format!("{a} fits through {opening}"),
        Claim::Mass { a, op, kg } => format!(
            "{a} mass {}",
            match op {
                Op::Eq(t) if (t - default_tol(*kg)).abs() > 1e-15 => {
                    format!("= {}kg within {}kg", trim(*kg, 4), trim(*t, 4))
                }
                o => format!("{} {}kg", o.word(), trim(*kg, 4)),
            }
        ),
        Claim::Size { a, key, op, v } => match key {
            SizeKey::All => {
                let mut t = format!(
                    "{a} size {} ({},{},{})",
                    op.word(),
                    len_stmt(v.x),
                    len_stmt(v.y),
                    len_stmt(v.z)
                );
                if let Op::Eq(tol) = op {
                    if (tol - default_tol(v.max_element())).abs() > 1e-15 {
                        t.push_str(&format!(" within {}", len_stmt(*tol)));
                    }
                }
                t
            }
            k => format!(
                "{a} {} {}",
                match k {
                    SizeKey::Height => "height",
                    SizeKey::Width => "width",
                    _ => "depth",
                },
                opv(*op, len_stmt(v.x), v.x)
            ),
        },
        Claim::Count { c, every, n, stem } => {
            let pl = plural(stem, *n);
            if *every {
                format!("every {c} has {n} {pl}")
            } else {
                format!("{c} has {n} {pl}")
            }
        }
        Claim::Symmetric { a, axis, tol } => {
            let mut t = format!("{a} symmetric");
            if let Some(k) = axis {
                t += &format!(" about {}", ["x", "y", "z"][*k]);
            }
            if (*tol - 1e-3).abs() > 1e-12 {
                t += &format!(" within {}", len_stmt(*tol));
            }
            t
        }
        Claim::Coaxial { a, b, tol } => {
            let mut t = format!("{a} coaxial {b}");
            if (*tol - 1e-4).abs() > 1e-12 {
                t += &format!(" within {}", len_stmt(*tol));
            }
            t
        }
        Claim::Aligned { a, b, tol } => {
            let mut t = format!("{a} aligned {b}");
            if (*tol - 0.5f64.to_radians()).abs() > 1e-12 {
                t += &format!(" within {}", deg(*tol));
            }
            t
        }
        Claim::Same { a, b } => format!("{a} same as {b}"),
        Claim::Inside { a, b } => format!("{a} inside {b}"),
        Claim::Unchanged { a } => format!("{a} unchanged"),
        Claim::DoorClear { s } => format!("{s} doorway clear"),
        Claim::Top { s, op, limit } => format!("{s} top {}", opv(*op, len_stmt(*limit), *limit)),
        Claim::Uniform { c, every } => {
            if *every {
                format!("every {c} uniform material")
            } else {
                format!("{c} uniform material")
            }
        }
        Claim::Spaced { s, pitch, tol } => {
            let mut t = format!("{s} spaced {}", len_stmt(*pitch));
            if (*tol - 1e-3).abs() > 1e-12 {
                t += &format!(" within {}", len_stmt(*tol));
            }
            t
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip() {
        let cases = [
            "engine clear",
            "engine/valve_* clear of engine/piston_* over crank",
            "door_fl gap <= 0.8mm",
            "gap door to frame >= 2mm",
            "shelf stable under 40kg",
            "book_* on wall_shelf",
            "mechanic can reach bench/vise",
            "camera hero sees engine >= 30% of frame",
            "sofa fits through door",
            "chair mass <= 8kg",
            "table height = 740mm within 5mm",
            "kitchen has 4 chairs",
            "every apt_*/kitchen has 3 stools",
            "rack/bay_1 symmetric about x",
            "shaft coaxial bearing within 0.05mm",
            "beam aligned rail",
            "chair_2 same as chair_1",
            "book_1 inside cabinet",
            "lib unchanged",
            "box_* spaced 0.42m",
            "cam : crank = 1 : 2 over crank",
            "piston_1 travel = 86mm over crank",
            "frame size <= (1m,0.6m,2m)",
            "//door doorway clear",
            "things where stem=lamp top <= 2.1m",
            "every groups uniform material",
            "kitchen uniform material",
        ];
        for c in cases {
            let a = parse(c).unwrap_or_else(|e| panic!("{c}: {e}"));
            let p = print(&a);
            let b = parse(&p).unwrap_or_else(|e| panic!("{c} -> {p}: {e}"));
            assert_eq!(a, b, "{c} -> {p}");
            assert_eq!(print(&b), p);
        }
        assert!(parse("door gap 0.8mm").is_err());
        assert!(parse("chair wobbles").is_err());
    }
}
