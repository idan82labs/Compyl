//! Assemblies in the one language: lang statements that author a mechanism are translated
//! into the mech track's text form (`assembly::text`, `forma.assembly/1`) and built by its
//! own builder (`assembly::answer::build`). Statement shapes, units, errors, budgets and the
//! dry-run rule are lang's; the meaning is the mech track's.
//!
//! ```text
//! make engine : assembly frames=1..97 fps=24 ground=block      assembly NAME / frames / ground
//! set engine bore=80mm firing_order=(1,3,4,2)                  param bore=80 firing_order=1,3,4,2
//! make block : block_i bore=80mm at=(0,0,120)mm turn_z=90deg   part block = block_i bore=80 at 0,0,120 turn z 90
//! mate block.deck to head.deck fixed limits=-40..40deg         mate … limits -40deg..40deg
//! couple camshaft to crankshaft chain 1:2                      (same)
//! cam valve_1 on camshaft.lobe_1 face bucket_1.face roller=4mm  cam … roller 4mm
//! drive crankshaft speed=7.5deg/frame                          drive crankshaft at 7.5 deg/frame
//! spring s_1 from head.seat_1 to retainer_1.seat               (same)
//! chain timing on crank_sprocket, cam_sprocket pitch=9.525mm   chain … pitch 9.525mm
//! fasten head to block with 5 x M10x190 on bolt_*              fasten … with 5 x M10x190 bolt on bolt_*
//! expect piston_1 travel=86mm | expect dof 1 | expect clear     expect piston_1 travel 86mm …
//! for k in 1..4                                                 pattern k = 1..4 … end
//!   make rod_{k} : con_rod l=140mm
//! ```
//!
//! Every dimensional value carries its unit (lang's rule); the mech text's bare-millimetre
//! numbers are what the translation writes.

use super::ast::{Assign, Stmt, Target, Value};
use super::errors::LangError;
use super::units::{self, Dim};

/// Heads that, inside an assembly, are mechanism statements.
pub const ASM_HEADS: [&str; 8] = [
    "mate",
    "couple",
    "cam",
    "drive",
    "spring",
    "chain",
    "expect",
    "connector",
];

/// Generator parameters that take plain numbers (the mech text's list, plus `_ratio`).
const UNITLESS: &[&str] = &[
    "cyl",
    "teeth",
    "internal",
    "outer",
    "coils",
    "key",
    "rings",
    "pressure_angle",
    "duration",
    "in_centre",
    "ex_centre",
    "count",
];

fn err(code: &'static str, head: &str, msg: impl Into<String>) -> LangError {
    LangError::new(code, head, msg)
}

/// Whether `w` names a standard part generator of the mech track.
pub fn is_generator(w: &str) -> bool {
    crate::assembly::parts::generator(w).is_some()
}

/// A number for the mech text: lengths in mm, angles in degrees, plain numbers as written.
fn mech_num(x: f64) -> String {
    let r = (x * 1e9).round() / 1e9;
    units::num(r)
}

/// A value as the mech text writes it: a length as bare millimetres, an angle as `Ndeg`.
/// `want` is the dimension the slot takes (`None`: plain number).
fn value(v: &Value, key: &str, want: Option<Dim>, head: &str) -> Result<String, LangError> {
    match (v, want) {
        (Value::Num(x), None) => Ok(mech_num(*x)),
        (Value::Num(x), Some(d)) => {
            let u = if d == Dim::ANGLE { "deg" } else { "mm" };
            Err(err(
                "UNIT",
                head,
                format!("{key}={} needs a unit ({u})", units::num(*x)),
            )
            .subst(
                format!("{key}={}", units::num(*x)),
                format!("{key}={}{u}", units::num(*x)),
            ))
        }
        (Value::Qty { .. }, want) => {
            let (si, d) = v
                .si()
                .ok_or_else(|| err("UNIT", head, format!("{key}: unknown unit")))?;
            match (d, want) {
                (Dim::LENGTH, Some(Dim::LENGTH) | None) => Ok(mech_num(si * 1000.0)),
                (Dim::ANGLE, Some(Dim::ANGLE) | None) => {
                    Ok(format!("{}deg", mech_num(si.to_degrees())))
                }
                (d, _) => Err(err(
                    "DIM",
                    head,
                    format!(
                        "{key} takes {}, not {}",
                        dim_word(want),
                        units::article(&d.word())
                    ),
                )),
            }
        }
        (Value::Word(w), _) => Ok(w.clone()),
        (Value::Vec { items, .. }, _) => {
            let xs: Result<Vec<String>, LangError> =
                items.iter().map(|i| value(i, key, None, head)).collect();
            Ok(xs?.join(","))
        }
        (other, _) => Ok(other.print()),
    }
}

fn dim_word(d: Option<Dim>) -> String {
    d.map_or_else(|| "a number".into(), |d| units::article(&d.word()))
}

/// A vector `(x,y,z)mm` as `x,y,z` millimetres.
fn vec_mm(v: &Value, key: &str, head: &str) -> Result<String, LangError> {
    let (xs, d) = v.si_vec().ok_or_else(|| {
        err(
            "VALUE",
            head,
            format!("{key} takes (x,y,z) with a unit, e.g. {key}=(0,0,120)mm"),
        )
    })?;
    if d != Dim::LENGTH || xs.len() != 3 {
        return Err(err(
            "UNIT",
            head,
            format!("{key} takes three lengths, e.g. {key}=(0,0,120)mm"),
        ));
    }
    Ok(xs
        .iter()
        .map(|x| mech_num(x * 1000.0))
        .collect::<Vec<_>>()
        .join(","))
}

/// `make engine : assembly frames=1..97 fps=24 ground=block` → header lines.
pub fn assembly_lines(name: &str, args: &[Assign]) -> Result<Vec<String>, LangError> {
    let head = "make";
    let mut l = vec![format!("assembly {name}")];
    let mut frames = None;
    let mut fps = None;
    for a in args {
        match a.key.as_str() {
            "frames" => match &a.val {
                Value::Range(lo, hi) => {
                    frames = Some(format!("{} {}", lo.print(), hi.print()));
                }
                _ => {
                    return Err(err(
                        "VALUE",
                        head,
                        "frames takes a range, e.g. frames=1..97",
                    ))
                }
            },
            "fps" => fps = Some(value(&a.val, "fps", None, head)?),
            "ground" => {
                let w = a
                    .val
                    .word()
                    .ok_or_else(|| err("VALUE", head, "ground takes a part name"))?;
                l.push(format!("ground {w}"));
            }
            k => {
                return Err(err(
                    "UNKNOWN_KEY",
                    head,
                    format!("an assembly takes frames= fps= ground=, not '{k}'"),
                ))
            }
        }
    }
    if let Some(f) = frames {
        let mut s = format!("frames {f}");
        if let Some(p) = fps {
            s.push_str(&format!(" fps {p}"));
        }
        l.insert(1, s);
    } else if fps.is_some() {
        return Err(err(
            "VALUE",
            head,
            "fps goes with frames, e.g. frames=1..97 fps=24",
        ));
    }
    Ok(l)
}

/// `set engine bore=80mm …` on an assembly: its design values (`param`) or its header keys.
pub fn set_lines(assigns: &[Assign]) -> Result<(Vec<String>, Vec<String>), LangError> {
    let head = "set";
    let mut params = Vec::new();
    let mut header = Vec::new();
    for a in assigns {
        match a.key.as_str() {
            "ground" => header.push(format!(
                "ground {}",
                a.val
                    .word()
                    .ok_or_else(|| err("VALUE", head, "ground takes a part name"))?
            )),
            k => {
                let unitless = UNITLESS.contains(&k) || k.ends_with("_ratio");
                let v = match &a.val {
                    Value::Vec { .. } => value(&a.val, k, None, head)?,
                    Value::Num(_) if !unitless => {
                        // Plain lists aside, a design value is a length or an angle.
                        value(&a.val, k, Some(Dim::LENGTH), head)?
                    }
                    v => value(v, k, if unitless { None } else { Some(Dim::LENGTH) }, head)
                        .or_else(|_| value(v, k, Some(Dim::ANGLE), head))?,
                };
                params.push(format!("{k}={v}"));
            }
        }
    }
    Ok((header, params))
}

/// `make block : block_i bore=80mm at=(0,0,120)mm turn_z=90deg finish=steel` → a part line.
pub fn part_line(
    inst: &str,
    gen: &str,
    args: &[Assign],
    words: &[String],
    head: &str,
) -> Result<String, LangError> {
    if let Some(w) = words.first() {
        return Err(err(
            "PARSE",
            head,
            format!("unexpected '{w}' after the part kind; parameters are key=value"),
        ));
    }
    let g = crate::assembly::parts::generator(gen)
        .ok_or_else(|| err("UNKNOWN_NAME", head, format!("no standard part '{gen}'")))?;
    let mut s = format!("part {inst} = {gen}");
    let mut tail = String::new();
    for a in args {
        let k = a.key.as_str();
        match k {
            "at" => tail.push_str(&format!(" at {}", vec_mm(&a.val, "at", head)?)),
            "finish" => tail.push_str(&format!(
                " finish {}",
                a.val
                    .word()
                    .ok_or_else(|| err("VALUE", head, "finish takes a name"))?
            )),
            "yaw" | "turn_z" | "turn_x" | "turn_y" => {
                let ax = match k {
                    "turn_x" => "x",
                    "turn_y" => "y",
                    _ => "z",
                };
                let v = value(&a.val, k, Some(Dim::ANGLE), head)?;
                tail.push_str(&format!(" turn {ax} {}", v.trim_end_matches("deg")));
            }
            _ => {
                if !g.params.iter().any(|p| p.0 == k) {
                    let names: Vec<&str> = g.params.iter().map(|p| p.0).collect();
                    let near = super::errors::nearest(k, names.iter().copied());
                    return Err(err(
                        "UNKNOWN_KEY",
                        head,
                        format!("{gen} takes {}, not '{k}'", names.join(" ")),
                    )
                    .near(near));
                }
                let v = match &a.val {
                    Value::Vec { .. } => format!("[{}]", value(&a.val, k, None, head)?),
                    v if UNITLESS.contains(&k) => value(v, k, None, head)?,
                    v => value(v, k, Some(Dim::LENGTH), head).or_else(|e| match v {
                        Value::Qty { .. } => value(v, k, Some(Dim::ANGLE), head),
                        _ => Err(e),
                    })?,
                };
                s.push_str(&format!(" {k}={v}"));
            }
        }
    }
    s.push_str(&tail);
    Ok(s)
}

/// `fasten head to block with 5 x M10x190 on bolt_*` → the mech text's fasten line.
pub fn fasten_line(
    a: &str,
    b: &str,
    n: u32,
    part: &str,
    on: Option<&str>,
) -> Result<String, LangError> {
    let on = on.ok_or_else(|| {
        err(
            "VALUE",
            "fasten",
            format!("where do the bolts go? e.g. fasten {a} to {b} with {n} x {part} on bolt_*"),
        )
    })?;
    Ok(format!("fasten {a} to {b} with {n} x {part} bolt on {on}"))
}

/// Strips an assembly prefix (`engine/rod_1.big` → `rod_1.big`).
fn local<'a>(w: &'a str, asm: &str) -> &'a str {
    w.strip_prefix(asm)
        .and_then(|r| r.strip_prefix('/'))
        .unwrap_or(w)
}

/// One mechanism head (`mate couple cam drive spring chain expect`) → its mech text line.
/// Options are `key=value` with units; the line keeps the head's word order.
pub fn head_line(head: &str, rest: &str, asm: &str) -> Result<String, LangError> {
    if head == "connector" {
        return connector_line(rest, asm);
    }
    let toks: Vec<String> = rest
        .split_whitespace()
        .map(|t| local(t, asm).to_string())
        .collect();
    let mut out: Vec<String> = vec![head.to_string()];
    // The joint kind decides what `limits`/`init` measure.
    let linear = head == "mate"
        && toks
            .iter()
            .any(|t| matches!(t.as_str(), "prismatic" | "slider"));
    for t in &toks {
        let Some((k, v)) = t.split_once('=') else {
            // `expect camshaft : crankshaft = 1 : 2` keeps its own `=`.
            if t == "as" {
                return Err(err("PARSE", head, "a mate is named with name=NAME"));
            }
            out.push(t.clone());
            continue;
        };
        if k.is_empty() || v.is_empty() {
            out.push(t.clone());
            continue;
        }
        let want = match (head, k) {
            ("mate", "lead")
            | ("cam", "roller")
            | ("chain", "pitch")
            | ("expect", "tol")
            | ("expect", "travel")
            | ("expect", "clear") => Some(Dim::LENGTH),
            ("mate", "limits") | ("mate", "init") => {
                Some(if linear { Dim::LENGTH } else { Dim::ANGLE })
            }
            ("expect", "opens") => Some(Dim::ANGLE),
            ("drive", "speed") | ("drive", "from") => None,
            ("mate", "name") => None,
            _ => return Err(err("UNKNOWN_KEY", head, format!("{head} takes no '{k}='"))),
        };
        let conv = |s: &str| -> Result<String, LangError> {
            let lx = super::lex::lex(s, 1, 1).map_err(|e| err("VALUE", head, e.msg))?;
            let val = match lx.first().map(|l| &l.tok) {
                Some(super::lex::Tok::Num { n, unit: None }) => Value::Num(*n),
                Some(super::lex::Tok::Num { n, unit: Some(u) }) => Value::Qty {
                    n: *n,
                    unit: u.clone(),
                },
                _ => Value::Word(s.to_string()),
            };
            let mut r = value(&val, k, want, head)?;
            // Lengths are written as bare mm in the mech text; angles keep `deg`.
            if want == Some(Dim::LENGTH) {
                r.push_str("mm");
            }
            Ok(r)
        };
        match (head, k) {
            ("mate", "name") => out.push(format!("as {v}")),
            ("mate", "limits") => {
                let (a, b) = v.split_once("..").ok_or_else(|| {
                    err(
                        "VALUE",
                        head,
                        "limits takes a range, e.g. limits=-40..40deg",
                    )
                })?;
                // `-40..40deg`: the unit written once applies to both ends.
                let unit: String = b
                    .chars()
                    .skip_while(|c| c.is_ascii_digit() || *c == '.' || *c == '-')
                    .collect();
                let a2 = if a.chars().last().is_some_and(|c| c.is_ascii_digit()) {
                    format!("{a}{unit}")
                } else {
                    a.to_string()
                };
                out.push(format!("limits {}..{}", conv(&a2)?, conv(b)?));
            }
            ("drive", "speed") => {
                let (n, per) = v.split_once('/').ok_or_else(|| {
                    err("VALUE", head, "speed takes a rate, e.g. speed=7.5deg/frame")
                })?;
                let num: String = n
                    .chars()
                    .take_while(|c| c.is_ascii_digit() || *c == '.' || *c == '-')
                    .collect();
                let u = &n[num.len()..];
                if per != "frame" || !matches!(u, "deg" | "mm") {
                    return Err(err(
                        "UNIT",
                        head,
                        "speed is per frame: speed=7.5deg/frame or speed=2mm/frame",
                    ));
                }
                out.push(format!("at {num} {u}/frame"));
            }
            ("drive", "from") => out.push(format!("from {v}")),
            ("expect", "travel" | "opens") => out.push(format!("{k} {}", conv(v)?)),
            ("expect", "clear") => {
                out.push(format!("clear {}", conv(v)?));
            }
            _ => out.push(format!("{k} {}", conv(v)?)),
        }
    }
    // `expect clear=0.2mm` is `expect clear 0.2mm`: drop a doubled word.
    Ok(out.join(" "))
}

/// `connector base.pivot at=(0,0,0)mm axis=z ref=x` → `connector base.pivot at 0,0,0 axis z ref x`
/// (axis and ref: `x y z -x …` or a direction `(a,b,c)`).
fn connector_line(rest: &str, asm: &str) -> Result<String, LangError> {
    let head = "connector";
    let (p, rest) = super::parse::split_first_word(rest.trim());
    let mut out = format!("connector {}", local(p, asm));
    let assigns = super::parse::parse_assigns(rest)?;
    for a in &assigns {
        match a.key.as_str() {
            "at" => out.push_str(&format!(" at {}", vec_mm(&a.val, "at", head)?)),
            "axis" | "ref" => {
                let v = match &a.val {
                    Value::Word(w) => w.clone(),
                    v => value(v, &a.key, None, head)?,
                };
                out.push_str(&format!(" {} {v}", a.key));
            }
            k => {
                return Err(err(
                    "UNKNOWN_KEY",
                    head,
                    format!("connector takes at= axis= ref=, not '{k}'"),
                ))
            }
        }
    }
    Ok(out)
}

/// Expands `for k in 1..4 [name=(a,b,c,d)]` blocks: the indented lines below are written once
/// per value, with `{k}`, `{k+1}`, `{k-1}` and `{name}` replaced. Blocks may nest.
pub fn expand_for(text: &str) -> Result<String, LangError> {
    let lines: Vec<&str> = text.lines().collect();
    let mut out = Vec::new();
    expand_block(&lines, 0, &mut out)?;
    Ok(out.join("\n"))
}

fn indent(l: &str) -> usize {
    l.chars().take_while(|c| *c == ' ' || *c == '\t').count()
}

fn expand_block(lines: &[&str], _depth: usize, out: &mut Vec<String>) -> Result<(), LangError> {
    let mut i = 0;
    while i < lines.len() {
        let l = lines[i];
        let t = l.trim_start();
        if let Some(rest) = t.strip_prefix("for ") {
            let ind = indent(l);
            let mut body = Vec::new();
            let mut j = i + 1;
            while j < lines.len() && (lines[j].trim().is_empty() || indent(lines[j]) > ind) {
                body.push(lines[j]);
                j += 1;
            }
            let w: Vec<&str> = rest.split_whitespace().collect();
            let usage = "for k in 1..4 (the lines below, indented, repeat)";
            if w.len() < 3 || w[1] != "in" {
                return Err(err("PARSE", "for", format!("expected {usage}")));
            }
            let var = w[0];
            let (a, b) = w[2]
                .split_once("..")
                .and_then(|(a, b)| Some((a.parse::<i64>().ok()?, b.parse::<i64>().ok()?)))
                .ok_or_else(|| {
                    err(
                        "VALUE",
                        "for",
                        format!("'{}' is not a range; {usage}", w[2]),
                    )
                })?;
            if b < a || b - a >= super::session::MAX_EXPAND as i64 {
                return Err(err(
                    "RANGE",
                    "for",
                    format!(
                        "{}..{} repeats {} times; at most {}",
                        a,
                        b,
                        b - a + 1,
                        super::session::MAX_EXPAND
                    ),
                ));
            }
            let mut lists: Vec<(String, Vec<String>)> = Vec::new();
            for x in &w[3..] {
                let Some((k, v)) = x.split_once('=') else {
                    return Err(err("PARSE", "for", format!("'{x}' is not name=(a,b,…)")));
                };
                let vals: Vec<String> = v
                    .trim_start_matches('(')
                    .trim_end_matches(')')
                    .split(',')
                    .map(|s| s.trim().to_string())
                    .collect();
                if vals.len() as i64 != b - a + 1 {
                    return Err(err(
                        "VALUE",
                        "for",
                        format!("{k} has {} values for {} repeats", vals.len(), b - a + 1),
                    ));
                }
                lists.push((k.to_string(), vals));
            }
            if body.iter().all(|l| l.trim().is_empty()) {
                return Err(err("PARSE", "for", format!("nothing to repeat; {usage}")));
            }
            // The body, dedented to the `for` line's level.
            let bind = body
                .iter()
                .filter(|l| !l.trim().is_empty())
                .map(|l| indent(l))
                .min()
                .unwrap_or(0);
            for (n, k) in (a..=b).enumerate() {
                let sub: Vec<String> = body
                    .iter()
                    .map(|l| {
                        let mut s = format!(
                            "{}{}",
                            " ".repeat(ind),
                            l.get(bind.min(l.len())..).unwrap_or("")
                        );
                        s = s
                            .replace(&format!("{{{var}}}"), &k.to_string())
                            .replace(&format!("{{{var}+1}}"), &(k + 1).to_string())
                            .replace(&format!("{{{var}-1}}"), &(k - 1).to_string());
                        for (name, vals) in &lists {
                            s = s.replace(&format!("{{{name}}}"), &vals[n]);
                        }
                        s
                    })
                    .collect();
                let refs: Vec<&str> = sub.iter().map(String::as_str).collect();
                expand_block(&refs, 0, out)?;
            }
            i = j;
            continue;
        }
        out.push(l.to_string());
        i += 1;
    }
    Ok(())
}

/// Whether a statement could be a mechanism statement (decided with the assembly context).
pub fn candidate(st: &Stmt) -> bool {
    match st {
        Stmt::Make { .. } | Stmt::Fasten { .. } => true,
        Stmt::Set {
            target: Target::Path { .. },
            ..
        } => true,
        Stmt::Drop {
            target: Target::Path { .. },
        } => true,
        Stmt::Head { head, .. } => ASM_HEADS.contains(&head.as_str()),
        _ => false,
    }
}
