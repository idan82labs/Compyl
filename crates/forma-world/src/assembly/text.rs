//! The agent's text form of an assembly. One statement per line; `#` starts a comment.
//! Lengths are millimetres unless a unit is written (`mm`, `m`), angles degrees (`deg`,
//! `rad`). Names refer to connectors that standard parts already carry, so an agent picks
//! names instead of writing coordinates.
//!
//! ```text
//! assembly NAME                    frames 1 97 [fps 24]          ground INST
//! part INST = GENERATOR k=v … [list=[a,b,…]] [finish NAME] [at x,y,z] [turn x|y|z DEG]
//! connector INST.NAME at x,y,z [axis x|-y|a,b,c] [ref …]
//! mate A.CONN to B.CONN KIND [lead L] [limits LO..HI] [init V] [as NAME]
//!      KIND: fixed revolute prismatic cylindrical screw ball universal planar pin_slot
//! couple A to B gear [ZA:ZB] [internal] [carrier C] | chain|belt R1:R2 | crossed belt R1:R2
//!             | rack R | screw L | linear K | geneva N          (A, B: part or mate names)
//! cam FOLLOWER on CAM.SECTION face FOLLOWER.CONN [roller R]
//! drive X at V deg/frame|mm/frame [from V]
//! spring INST from A.CONN to B.CONN            chain NAME on W1, W2 [pitch P]
//! fasten A to B with N x M10x40 bolt on GLOB   (bolts at A's connectors matching GLOB)
//! pattern k = 1..4 [phase=[0,180,180,0]] … end   ({k}, {phase} substituted in the block)
//! param bore=80 stroke=86 firing_order=1,3,4,2   (named design values; bare lengths in mm)
//! expect X travel 86mm [tol 0.1mm] | expect A : B = 1 : 2 | expect clear [0.2mm]
//!        | expect M opens 110deg | expect dof 1
//! ```
//! Errors name the line, the construct and what to change.

use std::collections::BTreeMap;

use super::parts::{generator, make_part};
use super::{
    AsmError, Assembly, ConnRef, Connector, CoordRef, Coupling, Drive, Expect, Follower, MateKind,
    Member, Motion, PartSource,
};
use crate::math::{Pose, Quat, V3};

/// Parameters that carry no length unit.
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

fn err(line: usize, construct: &str, msg: impl Into<String>, fix: impl Into<String>) -> AsmError {
    AsmError::new(
        "PARSE",
        format!("line {line} ({construct}): {}", msg.into()),
        fix,
    )
}

/// A number with an optional unit: returns SI (m or rad) given the default for bare numbers.
fn num(s: &str, default_scale: f64) -> Option<f64> {
    let s = s.trim().trim_end_matches(',');
    for (suf, k) in [
        ("mm", 1e-3),
        ("cm", 1e-2),
        ("deg", std::f64::consts::PI / 180.0),
        ("rad", 1.0),
        ("m", 1.0),
        ("°", std::f64::consts::PI / 180.0),
    ] {
        if let Some(x) = s.strip_suffix(suf) {
            return x.trim().parse::<f64>().ok().map(|v| v * k);
        }
    }
    s.parse::<f64>().ok().map(|v| v * default_scale)
}

fn list(s: &str) -> Option<Vec<f64>> {
    let t = s.trim().strip_prefix('[')?.strip_suffix(']')?;
    if t.trim().is_empty() {
        return Some(Vec::new());
    }
    t.split(',').map(|x| x.trim().parse::<f64>().ok()).collect()
}

fn vec3(s: &str, scale: f64) -> Option<V3> {
    let p: Vec<f64> = s
        .split(',')
        .map(|x| num(x, scale))
        .collect::<Option<Vec<_>>>()?;
    (p.len() == 3).then(|| V3::new(p[0], p[1], p[2]))
}

fn dir(s: &str) -> Option<V3> {
    match s {
        "x" | "+x" => Some(V3::X),
        "-x" => Some(-V3::X),
        "y" | "+y" => Some(V3::Y),
        "-y" => Some(-V3::Y),
        "z" | "+z" => Some(V3::Z),
        "-z" => Some(-V3::Z),
        _ => vec3(s, 1.0).map(|v| v.normalize_or(V3::Z)),
    }
}

fn kind(word: &str, lead: Option<f64>) -> Option<MateKind> {
    Some(match word {
        "fixed" => MateKind::Fixed,
        "revolute" | "hinge" => MateKind::Revolute,
        "prismatic" | "slider" => MateKind::Prismatic,
        "cylindrical" => MateKind::Cylindrical,
        "screw" => MateKind::Screw {
            lead: lead.unwrap_or(0.001),
        },
        "ball" => MateKind::Ball,
        "universal" => MateKind::Universal,
        "planar" => MateKind::Planar,
        "pin_slot" => MateKind::PinSlot,
        _ => return None,
    })
}

/// Expands `let`, `pattern … end`, comments and blank lines into (original line, text).
fn expand(src: &str) -> Result<Vec<(usize, String)>, AsmError> {
    let lines: Vec<&str> = src.lines().collect();
    let mut vars: BTreeMap<String, String> = BTreeMap::new();
    let mut out = Vec::new();
    let mut i = 0;
    let subst = |s: &str, vars: &BTreeMap<String, String>| -> String {
        let mut t = s.to_string();
        for (k, v) in vars.iter().rev() {
            t = t.replace(&format!("${k}"), v);
        }
        t
    };
    while i < lines.len() {
        let ln = i + 1;
        let raw = lines[i].split('#').next().unwrap_or("").trim();
        i += 1;
        if raw.is_empty() {
            continue;
        }
        let line = subst(raw, &vars);
        if let Some(rest) = line.strip_prefix("let ") {
            let Some((k, v)) = rest.split_once('=') else {
                return Err(err(
                    ln,
                    "let",
                    "expected `let NAME = VALUE`",
                    "write e.g. `let bore = 80mm` and use it as $bore",
                ));
            };
            vars.insert(k.trim().to_string(), v.trim().to_string());
            continue;
        }
        if let Some(rest) = line.strip_prefix("pattern ") {
            // pattern k = 1..4 [phase=[..]]
            let mut toks = rest.split_whitespace();
            let var = toks.next().unwrap_or("k").to_string();
            let _eq = toks.next();
            let range = toks.next().unwrap_or("");
            let Some((a, b)) = range
                .split_once("..")
                .and_then(|(a, b)| Some((a.parse::<i64>().ok()?, b.parse::<i64>().ok()?)))
            else {
                return Err(err(
                    ln,
                    "pattern",
                    format!("bad range '{range}'"),
                    "write `pattern k = 1..4` (inclusive)",
                ));
            };
            let mut extra: Vec<(String, Vec<String>)> = Vec::new();
            for t in toks {
                if let Some((k, v)) = t.split_once('=') {
                    let vals: Vec<String> = v
                        .trim_start_matches('[')
                        .trim_end_matches(']')
                        .split(',')
                        .map(|x| x.trim().to_string())
                        .collect();
                    if vals.len() as i64 != b - a + 1 {
                        return Err(err(
                            ln,
                            "pattern",
                            format!("{k} has {} values for {} copies", vals.len(), b - a + 1),
                            format!("give exactly {} values", b - a + 1),
                        ));
                    }
                    extra.push((k.to_string(), vals));
                }
            }
            let mut body = Vec::new();
            let start = ln;
            loop {
                if i >= lines.len() {
                    return Err(err(
                        start,
                        "pattern",
                        "no `end`",
                        "close the pattern block with a line `end`",
                    ));
                }
                let l = lines[i].split('#').next().unwrap_or("").trim().to_string();
                i += 1;
                if l == "end" {
                    break;
                }
                if !l.is_empty() {
                    body.push((i, l));
                }
            }
            for (n, k) in (a..=b).enumerate() {
                for (bl, l) in &body {
                    let mut t = subst(l, &vars).replace(&format!("{{{var}}}"), &k.to_string());
                    t = t
                        .replace(&format!("{{{var}+1}}"), &(k + 1).to_string())
                        .replace(&format!("{{{var}-1}}"), &(k - 1).to_string());
                    for (name, vals) in &extra {
                        t = t.replace(&format!("{{{name}}}"), &vals[n]);
                    }
                    out.push((*bl, t));
                }
            }
            continue;
        }
        out.push((ln, line));
    }
    Ok(out)
}

/// Parses the text form into an assembly (unsolved; see [`super::answer::build`]).
pub fn parse(src: &str) -> Result<Assembly, Vec<AsmError>> {
    let lines = expand(src).map_err(|e| vec![e])?;
    let mut asm = Assembly::new("assembly");
    asm.fps = 24.0;
    asm.frames = [1, 1];
    let mut errs = Vec::new();
    let mut parts_by_src: BTreeMap<String, usize> = BTreeMap::new();
    let mut deferred: Vec<(usize, String)> = Vec::new();
    // pass 1: parts and grounding (so later lines may refer to any part)
    for (ln, l) in &lines {
        let w: Vec<&str> = l.split_whitespace().collect();
        let r = match w[0] {
            "assembly" => {
                asm.name = w.get(1).unwrap_or(&"assembly").to_string();
                Ok(())
            }
            "units" => Ok(()),
            "frames" => (|| {
                let a = w.get(1)?.parse::<i32>().ok()?;
                let b = w.get(2)?.parse::<i32>().ok()?;
                asm.frames = [a, b];
                if let Some(i) = w.iter().position(|x| *x == "fps") {
                    asm.fps = w.get(i + 1)?.parse().ok()?;
                }
                Some(())
            })()
            .ok_or_else(|| {
                err(
                    *ln,
                    "frames",
                    "expected `frames FIRST LAST [fps N]`",
                    "e.g. `frames 1 97 fps 24`",
                )
            }),
            "ground" => {
                asm.ground = w.get(1).unwrap_or(&"").to_string();
                Ok(())
            }
            "param" => param_line(&mut asm, *ln, &w),
            "part" => part_line(&mut asm, &mut parts_by_src, *ln, l),
            _ => {
                deferred.push((*ln, l.clone()));
                Ok(())
            }
        };
        if let Err(e) = r {
            errs.push(e);
        }
    }
    if asm.ground.is_empty() {
        if let Some(i) = asm.instances.first() {
            asm.ground = i.name.clone();
        }
    }
    // pass 2: connectors, fasteners and springs (they add instances/connectors), then mates,
    // then couplings, drives, members and expectations
    for phase in 0..3 {
        for (ln, l) in &deferred {
            let w: Vec<&str> = l.split_whitespace().collect();
            let p = match w[0] {
                "connector" | "fasten" | "spring" => 0,
                "mate" => 1,
                _ => 2,
            };
            if p != phase {
                continue;
            }
            let r = match w[0] {
                "connector" => connector_line(&mut asm, *ln, &w),
                "fasten" => fasten_line(&mut asm, &mut parts_by_src, *ln, &w),
                "spring" => spring_line(&mut asm, *ln, &w),
                "mate" => mate_line(&mut asm, *ln, &w),
                "couple" => couple_line(&mut asm, *ln, &w),
                "cam" => cam_line(&mut asm, *ln, &w),
                "drive" => drive_line(&mut asm, *ln, &w),
                "chain" => chain_line(&mut asm, *ln, &w),
                "expect" => expect_line(&mut asm, *ln, &w),
                other => Err(err(*ln, other, format!("unknown statement '{other}'"), "statements: assembly frames ground param part connector mate couple cam drive spring chain fasten pattern let expect")),
            };
            if let Err(e) = r {
                errs.push(e);
            }
        }
    }
    if errs.is_empty() {
        Ok(asm)
    } else {
        Err(errs)
    }
}

/// `param bore=80 stroke=86 firing_order=1,3,4,2`: declared numbers (bare lengths in mm,
/// comma lists unitless) carried to exports and the manifest.
fn param_line(asm: &mut Assembly, ln: usize, w: &[&str]) -> Result<(), AsmError> {
    if w.len() < 2 {
        return Err(err(
            ln,
            "param",
            "expected `param NAME=VALUE …`",
            "e.g. `param bore=80 crank_radius=43 firing_order=1,3,4,2`",
        ));
    }
    for t in &w[1..] {
        let Some((k, v)) = t.split_once('=') else {
            return Err(err(
                ln,
                "param",
                format!("'{t}' is not NAME=VALUE"),
                "write e.g. `stroke=86` (mm) or `firing_order=1,3,4,2`",
            ));
        };
        if v.contains(',') {
            let xs: Option<Vec<f64>> = v.split(',').map(|x| x.trim().parse().ok()).collect();
            let Some(xs) = xs else {
                return Err(err(
                    ln,
                    "param",
                    format!("'{v}' is not a list of numbers"),
                    "write numbers separated by commas without spaces",
                ));
            };
            asm.param_lists.insert(k.to_string(), xs);
        } else {
            let scale = if UNITLESS.contains(&k) || k.ends_with("_ratio") {
                1.0
            } else {
                1e-3
            };
            let Some(x) = num(v, scale) else {
                return Err(err(
                    ln,
                    "param",
                    format!("'{v}' is not a number"),
                    "bare numbers are mm; add deg, rad, m or cm for other units",
                ));
            };
            asm.params.insert(k.to_string(), x);
        }
    }
    Ok(())
}

fn part_line(
    asm: &mut Assembly,
    by_src: &mut BTreeMap<String, usize>,
    ln: usize,
    l: &str,
) -> Result<(), AsmError> {
    let Some((lhs, rhs)) = l.strip_prefix("part ").and_then(|r| r.split_once('=')) else {
        return Err(err(
            ln,
            "part",
            "expected `part NAME = GENERATOR k=v …`",
            "e.g. `part crank = crankshaft_i r=43 pitch=92`",
        ));
    };
    let inst = lhs.trim().to_string();
    if asm.instance_index(&inst).is_some() {
        return Err(err(
            ln,
            "part",
            format!("'{inst}' is already declared"),
            "give each part a new name",
        ));
    }
    // split on spaces outside brackets
    let mut toks: Vec<String> = Vec::new();
    let mut cur = String::new();
    let mut depth = 0;
    for ch in rhs.trim().chars() {
        match ch {
            '[' => depth += 1,
            ']' => depth -= 1,
            _ => {}
        }
        if ch.is_whitespace() && depth == 0 {
            if !cur.is_empty() {
                toks.push(std::mem::take(&mut cur));
            }
        } else {
            cur.push(ch);
        }
    }
    if !cur.is_empty() {
        toks.push(cur);
    }
    let gen_name = toks.first().cloned().unwrap_or_default();
    let Some(g) = generator(&gen_name) else {
        return Err(err(
            ln,
            "part",
            format!("no standard part '{gen_name}'"),
            format!("use one of: {}", super::parts::all_names().join(", ")),
        ));
    };
    let mut src = PartSource {
        generator: gen_name.clone(),
        params: BTreeMap::new(),
        lists: BTreeMap::new(),
    };
    let mut finish = None;
    let mut at = V3::ZERO;
    let mut rot = Quat::IDENTITY;
    let mut i = 1;
    while i < toks.len() {
        let t = &toks[i];
        match t.as_str() {
            "finish" => {
                finish = toks.get(i + 1).cloned();
                i += 2;
                continue;
            }
            "at" => {
                at = toks
                    .get(i + 1)
                    .and_then(|s| vec3(s, 1e-3))
                    .ok_or_else(|| err(ln, "part", "bad `at`", "write `at x,y,z` in mm"))?;
                i += 2;
                continue;
            }
            "turn" => {
                let ax = toks
                    .get(i + 1)
                    .and_then(|s| dir(s))
                    .ok_or_else(|| err(ln, "part", "bad `turn` axis", "write `turn z 90`"))?;
                let a = toks
                    .get(i + 2)
                    .and_then(|s| num(s, std::f64::consts::PI / 180.0))
                    .ok_or_else(|| err(ln, "part", "bad `turn` angle", "write `turn z 90`"))?;
                rot = Quat::from_axis_angle(ax, a) * rot;
                i += 3;
                continue;
            }
            _ => {}
        }
        let Some((k, v)) = t.split_once('=') else {
            return Err(err(
                ln,
                "part",
                format!("'{t}' is not k=v"),
                format!(
                    "parameters of {}: {}",
                    g.name,
                    g.params.iter().map(|p| p.0).collect::<Vec<_>>().join(", ")
                ),
            ));
        };
        if v.starts_with('[') {
            let vals = list(v)
                .ok_or_else(|| err(ln, "part", format!("bad list for {k}"), "write k=[a,b,c]"))?;
            src.lists.insert(k.to_string(), vals);
        } else {
            let scale = if UNITLESS.contains(&k) { 1.0 } else { 1e-3 };
            let x = if UNITLESS.contains(&k) {
                v.trim_end_matches("deg").parse::<f64>().ok()
            } else {
                num(v, scale)
            };
            let x = x.ok_or_else(|| {
                err(
                    ln,
                    "part",
                    format!("{k}={v} is not a number"),
                    "write e.g. bore=80 (mm) or bore=0.08m",
                )
            })?;
            src.params.insert(k.to_string(), x);
        }
        i += 1;
    }
    let key = serde_json::to_string(&src).unwrap_or_default();
    let pi = match by_src.get(&key) {
        Some(&p) => p,
        None => {
            let part = make_part(&format!("{gen_name}#{}", by_src.len() + 1), src)
                .map_err(|e| err(ln, "part", e.message, e.fix))?;
            let p = asm.add_part(part);
            by_src.insert(key, p);
            p
        }
    };
    let ii = asm.add_instance(&inst, pi, Pose::from_parts(at, rot));
    asm.instances[ii].finish = finish;
    Ok(())
}

fn conn_ref(asm: &Assembly, ln: usize, construct: &str, s: &str) -> Result<ConnRef, AsmError> {
    let Some((i, c)) = s.split_once('.') else {
        return Err(err(
            ln,
            construct,
            format!("'{s}' is not PART.CONNECTOR"),
            "write e.g. crank.pin_1",
        ));
    };
    let r = ConnRef::new(i, c);
    asm.connector(&r)
        .map_err(|e| err(ln, construct, e.message, e.fix))?;
    Ok(r)
}

fn connector_line(asm: &mut Assembly, ln: usize, w: &[&str]) -> Result<(), AsmError> {
    let name = w.get(1).copied().unwrap_or("");
    let Some((inst, cn)) = name.split_once('.') else {
        return Err(err(
            ln,
            "connector",
            format!("'{name}' is not PART.NAME"),
            "write `connector base.pivot at 0,0,10 axis z`",
        ));
    };
    if asm.instance_index(inst).is_none() {
        return Err(err(
            ln,
            "connector",
            format!("no part '{inst}'"),
            "declare the part first",
        ));
    }
    let mut o = V3::ZERO;
    let mut ax = V3::Z;
    let mut rf = None;
    let mut i = 2;
    while i + 1 < w.len() {
        match w[i] {
            "at" => {
                o = vec3(w[i + 1], 1e-3)
                    .ok_or_else(|| err(ln, "connector", "bad position", "write at x,y,z (mm)"))?
            }
            "axis" => {
                ax = dir(w[i + 1])
                    .ok_or_else(|| err(ln, "connector", "bad axis", "write axis x|-y|z or a,b,c"))?
            }
            "ref" => {
                rf = Some(
                    dir(w[i + 1])
                        .ok_or_else(|| err(ln, "connector", "bad ref", "write ref x|y|z"))?,
                )
            }
            other => {
                return Err(err(
                    ln,
                    "connector",
                    format!("unexpected '{other}'"),
                    "connector P.N at x,y,z axis z ref x",
                ))
            }
        }
        i += 2;
    }
    let rf = rf.unwrap_or_else(|| {
        if ax.cross(V3::X).length() > 1e-6 {
            V3::X
        } else {
            V3::Z
        }
    });
    asm.add_connector(inst, Connector::new(cn, o, ax, rf));
    Ok(())
}

fn mate_line(asm: &mut Assembly, ln: usize, w: &[&str]) -> Result<(), AsmError> {
    // mate A.c to B.c KIND [lead L] [limits a..b] [init v] [as NAME]
    if w.len() < 5 || w[2] != "to" {
        return Err(err(
            ln,
            "mate",
            "expected `mate A.CONN to B.CONN KIND`",
            "e.g. `mate rod_1.big to crank.pin_1 revolute`",
        ));
    }
    let a = conn_ref(asm, ln, "mate", w[1])?;
    let b = conn_ref(asm, ln, "mate", w[3])?;
    let mut lead = None;
    let mut limits = None;
    let mut init = Vec::new();
    let mut name = None;
    let mut i = 5;
    while i < w.len() {
        match w[i] {
            "lead" => lead = w.get(i + 1).and_then(|s| num(s, 1e-3)),
            "limits" => {
                limits = w
                    .get(i + 1)
                    .and_then(|s| s.split_once(".."))
                    .and_then(|(x, y)| {
                        let sc = if matches!(w[4], "prismatic" | "slider") {
                            1e-3
                        } else {
                            std::f64::consts::PI / 180.0
                        };
                        Some([num(x, sc)?, num(y, sc)?])
                    })
            }
            "init" => {
                let sc = if matches!(w[4], "prismatic" | "slider") {
                    1e-3
                } else {
                    std::f64::consts::PI / 180.0
                };
                init = w.get(i + 1).and_then(|s| num(s, sc)).into_iter().collect();
            }
            "as" => name = w.get(i + 1).map(|s| s.to_string()),
            other => {
                return Err(err(
                    ln,
                    "mate",
                    format!("unexpected '{other}'"),
                    "options: lead L, limits LO..HI, init V, as NAME",
                ))
            }
        }
        i += 2;
    }
    let k = kind(w[4], lead).ok_or_else(|| err(ln, "mate", format!("unknown mate kind '{}'", w[4]), "use fixed, revolute, prismatic, cylindrical, screw, ball, universal, planar or pin_slot"))?;
    let nm = asm.mate(k, &a.text(), &b.text());
    let mi = asm.mate_index(&nm).expect("just added");
    if let Some(n) = name {
        asm.mates[mi].name = n;
    }
    asm.mates[mi].limits = limits;
    asm.mates[mi].initial = init;
    Ok(())
}

/// A coordinate from a mate name or a part name (the part's one moving mate).
pub fn coord_ref(asm: &Assembly, s: &str) -> Result<CoordRef, String> {
    if asm.mate_index(s).is_some() {
        return Ok(CoordRef::mate(s));
    }
    if asm.instance_index(s).is_none() {
        return Err(format!("'{s}' is neither a part nor a mate"));
    }
    let moving: Vec<&super::Mate> = asm
        .mates
        .iter()
        .filter(|m| !matches!(m.kind, MateKind::Fixed) && (m.a.instance == s || m.b.instance == s))
        .collect();
    // prefer the mate that holds the part to its support (the part as `b`, or to the ground)
    let pick: Vec<&&super::Mate> = moving
        .iter()
        .filter(|m| m.b.instance == s && !matches!(m.kind, MateKind::Ball | MateKind::Planar))
        .collect();
    let pick: Vec<&&super::Mate> = if pick.len() == 1 {
        pick
    } else {
        moving
            .iter()
            .filter(|m| m.a.instance == asm.ground || m.b.instance == asm.ground)
            .collect()
    };
    match pick.as_slice() {
        [m] => Ok(CoordRef::mate(&m.name)),
        _ => Err(format!(
            "part '{s}' has {} moving mates ({}); name the mate",
            moving.len(),
            moving
                .iter()
                .map(|m| m.name.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        )),
    }
}

fn ratio(s: &str) -> Option<(f64, f64)> {
    let (a, b) = s.split_once(':')?;
    Some((a.trim().parse().ok()?, b.trim().parse().ok()?))
}

fn couple_line(asm: &mut Assembly, ln: usize, w: &[&str]) -> Result<(), AsmError> {
    // couple A to B KIND …
    if w.len() < 5 || w[2] != "to" {
        return Err(err(
            ln,
            "couple",
            "expected `couple A to B KIND …`",
            "e.g. `couple camshaft to crankshaft chain 1:2`",
        ));
    }
    let a = coord_ref(asm, w[1])
        .map_err(|m| err(ln, "couple", m, "name the mate with `as` and use it here"))?;
    let b = coord_ref(asm, w[3])
        .map_err(|m| err(ln, "couple", m, "name the mate with `as` and use it here"))?;
    let rest = &w[4..];
    let c = match rest[0] {
        "gear" => {
            let teeth = rest.get(1).and_then(|s| ratio(s)).or_else(|| {
                // relation hints: both parts expose teeth
                let t = |n: &str| {
                    asm.instance_index(n)
                        .and_then(|i| asm.parts[asm.instances[i].part].hints.get("teeth").copied())
                };
                Some((t(w[1])?, t(w[3])?))
            });
            let Some((za, zb)) = teeth else {
                return Err(err(
                    ln,
                    "couple",
                    "gear needs tooth counts",
                    "write `gear 20:40` or use spur_gear parts (they expose teeth)",
                ));
            };
            let carrier = rest
                .iter()
                .position(|x| *x == "carrier")
                .and_then(|i| rest.get(i + 1))
                .map(|n| coord_ref(asm, n))
                .transpose()
                .map_err(|m| err(ln, "couple", m, "name the carrier mate"))?;
            // gear A to B: A drives B; the row is written as B's coordinate against A's
            Coupling::Gear {
                a,
                b,
                ratio: None,
                teeth: Some([za, zb]),
                internal: rest.contains(&"internal"),
                carrier,
            }
        }
        "chain" | "belt" | "crossed" => {
            let crossed = rest[0] == "crossed";
            let r = rest.iter().find_map(|s| ratio(s)).ok_or_else(|| {
                err(
                    ln,
                    "couple",
                    "missing ratio",
                    "write e.g. `chain 1:2` (A turns 1 while B turns 2)",
                )
            })?;
            // A : B = r.0 : r.1 in turns → B's radius : A's radius = r.0 : r.1
            Coupling::Belt {
                a: b,
                b: a,
                r1: r.0,
                r2: r.1,
                crossed,
            }
        }
        "rack" => Coupling::Rack {
            a,
            b,
            pitch_radius: rest
                .get(1)
                .and_then(|s| num(s, 1e-3))
                .ok_or_else(|| err(ln, "couple", "missing pitch radius", "write `rack 20` (mm)"))?,
        },
        "screw" => Coupling::Screw {
            a,
            b,
            lead: rest.get(1).and_then(|s| num(s, 1e-3)).ok_or_else(|| {
                err(
                    ln,
                    "couple",
                    "missing lead",
                    "write `screw 2` (mm per turn)",
                )
            })?,
        },
        "linear" => Coupling::Linear {
            a,
            b,
            k: rest
                .get(1)
                .and_then(|s| s.parse().ok())
                .ok_or_else(|| err(ln, "couple", "missing factor", "write `linear 0.5`"))?,
        },
        "geneva" => Coupling::Geneva {
            a,
            b,
            n: rest
                .get(1)
                .and_then(|s| s.parse().ok())
                .ok_or_else(|| err(ln, "couple", "missing slot count", "write `geneva 4`"))?,
        },
        other => {
            return Err(err(
                ln,
                "couple",
                format!("unknown coupling '{other}'"),
                "use gear, chain, belt, crossed belt, rack, screw, linear or geneva",
            ))
        }
    };
    asm.couplings.push(c);
    Ok(())
}

fn cam_line(asm: &mut Assembly, ln: usize, w: &[&str]) -> Result<(), AsmError> {
    // cam FOLLOWER on CAM.SECTION face FOLLOWER.CONN [roller R]
    if w.len() < 6 || w[2] != "on" || w[4] != "face" {
        return Err(err(
            ln,
            "cam",
            "expected `cam FOLLOWER on CAM.SECTION face PART.CONN`",
            "e.g. `cam valve_in_1 on camshaft.lobe_in_1 face bucket_in_1.face`",
        ));
    }
    let section = conn_ref(asm, ln, "cam", w[3])?;
    let face = conn_ref(asm, ln, "cam", w[5])?;
    let follower =
        coord_ref(asm, w[1]).map_err(|m| err(ln, "cam", m, "name the follower's sliding mate"))?;
    let cam =
        coord_ref(asm, &section.instance).map_err(|m| err(ln, "cam", m, "name the cam's mate"))?;
    let kind = match w.iter().position(|x| *x == "roller") {
        Some(i) => Follower::Roller {
            radius: w
                .get(i + 1)
                .and_then(|s| num(s, 1e-3))
                .ok_or_else(|| err(ln, "cam", "missing roller radius", "write `roller 8`"))?,
        },
        None => Follower::Flat,
    };
    asm.couplings.push(Coupling::Cam {
        cam,
        follower,
        section,
        face,
        kind,
    });
    Ok(())
}

fn drive_line(asm: &mut Assembly, ln: usize, w: &[&str]) -> Result<(), AsmError> {
    // drive X at V deg/frame [from V]
    if w.len() < 5 || w[2] != "at" {
        return Err(err(
            ln,
            "drive",
            "expected `drive PART at V deg/frame`",
            "e.g. `drive crankshaft at 7.5 deg/frame`",
        ));
    }
    let c = coord_ref(asm, w[1]).map_err(|m| err(ln, "drive", m, "name the mate to drive"))?;
    let scale = if w[4].starts_with("mm") {
        1e-3
    } else {
        std::f64::consts::PI / 180.0
    };
    let v = w[3].parse::<f64>().map_err(|_| {
        err(
            ln,
            "drive",
            format!("'{}' is not a number", w[3]),
            "e.g. 7.5",
        )
    })? * scale;
    let start = w
        .iter()
        .position(|x| *x == "from")
        .and_then(|i| w.get(i + 1))
        .and_then(|s| num(s, scale))
        .unwrap_or(0.0);
    asm.drives.push(Drive {
        coord: c,
        motion: Motion::Constant {
            start,
            per_frame: v,
        },
    });
    Ok(())
}

fn spring_line(asm: &mut Assembly, ln: usize, w: &[&str]) -> Result<(), AsmError> {
    // spring INST from A.c to B.c
    if w.len() < 6 || w[2] != "from" || w[4] != "to" {
        return Err(err(
            ln,
            "spring",
            "expected `spring PART from A.CONN to B.CONN`",
            "e.g. `spring spring_in_1 from head.spring_in_1 to retainer_in_1.seat`",
        ));
    }
    if asm.instance_index(w[1]).is_none() {
        return Err(err(
            ln,
            "spring",
            format!("no part '{}'", w[1]),
            "declare it with `part NAME = spring …`",
        ));
    }
    let seat = conn_ref(asm, ln, "spring", w[3])?;
    let end = conn_ref(asm, ln, "spring", w[5])?;
    // the spring rides on its seat's body
    asm.mate(MateKind::Fixed, &seat.text(), &format!("{}.seat", w[1]));
    asm.members.push(Member::Spring {
        instance: w[1].to_string(),
        seat,
        end,
    });
    Ok(())
}

fn chain_line(asm: &mut Assembly, ln: usize, w: &[&str]) -> Result<(), AsmError> {
    // chain NAME on W1, W2 [pitch P]
    if w.len() < 4 || w[2] != "on" {
        return Err(err(
            ln,
            "chain",
            "expected `chain NAME on SPROCKET, SPROCKET`",
            "e.g. `chain timing on crank_sprocket, cam_sprocket`",
        ));
    }
    let mut wheels = Vec::new();
    let mut pitch = 0.009525;
    let mut i = 3;
    while i < w.len() {
        if w[i] == "pitch" {
            pitch = w.get(i + 1).and_then(|s| num(s, 1e-3)).unwrap_or(pitch);
            i += 2;
            continue;
        }
        for n in w[i].split(',').filter(|s| !s.is_empty()) {
            if asm.instance_index(n).is_none() {
                return Err(err(
                    ln,
                    "chain",
                    format!("no part '{n}'"),
                    "list sprocket parts",
                ));
            }
            wheels.push(n.to_string());
        }
        i += 1;
    }
    if wheels.len() < 2 {
        return Err(err(
            ln,
            "chain",
            "a chain needs two or more sprockets",
            "list them after `on`",
        ));
    }
    asm.members.push(Member::Chain {
        wheels,
        links: vec![w[1].to_string()],
        pitch,
    });
    Ok(())
}

fn fasten_line(
    asm: &mut Assembly,
    by_src: &mut BTreeMap<String, usize>,
    ln: usize,
    w: &[&str],
) -> Result<(), AsmError> {
    // fasten A to B with N x M10x40 bolt on GLOB
    let usage = "e.g. `fasten head to block with 5 x M10x90 bolt on bolt_*`";
    let (Some(iw), Some(io)) = (
        w.iter().position(|x| *x == "with"),
        w.iter().position(|x| *x == "on"),
    ) else {
        return Err(err(
            ln,
            "fasten",
            "expected `fasten A to B with N x M<d>x<l> bolt on GLOB`",
            usage,
        ));
    };
    if w.len() < 6 || w[2] != "to" || io + 1 >= w.len() || iw + 2 > io {
        return Err(err(
            ln,
            "fasten",
            "expected `fasten A to B with N x M<d>x<l> bolt on GLOB`",
            usage,
        ));
    }
    let (a, glob) = (w[1], w[io + 1]);
    let n: usize = w[iw + 1]
        .trim_end_matches(['x', '×'])
        .parse()
        .map_err(|_| {
            err(
                ln,
                "fasten",
                format!("'{}' is not a count", w[iw + 1]),
                usage,
            )
        })?;
    let spec = w[iw + 1..io]
        .iter()
        .find(|t| t.starts_with('M'))
        .map(|t| t.trim_start_matches('M'))
        .unwrap_or("");
    let Some((d, l)) = spec
        .split_once('x')
        .and_then(|(d, l)| Some((d.parse::<f64>().ok()?, l.parse::<f64>().ok()?)))
    else {
        return Err(err(
            ln,
            "fasten",
            format!("'{spec}' is not M<d>x<l>"),
            usage,
        ));
    };
    let Some(ai) = asm.instance_index(a) else {
        return Err(err(
            ln,
            "fasten",
            format!("no part '{a}'"),
            "declare it first",
        ));
    };
    if asm.instance_index(w[3]).is_none() {
        return Err(err(
            ln,
            "fasten",
            format!("no part '{}'", w[3]),
            "declare it first",
        ));
    }
    let prefix = glob.trim_end_matches('*');
    let mut names: Vec<String> = asm.parts[asm.instances[ai].part]
        .connectors
        .iter()
        .map(|c| c.name.clone())
        .chain(
            asm.connectors
                .iter()
                .filter(|c| c.instance == a)
                .map(|c| c.connector.name.clone()),
        )
        .filter(|c| {
            if glob.ends_with('*') {
                c.starts_with(prefix)
            } else {
                c == glob
            }
        })
        .collect();
    names.sort_by_key(|s| (s.len(), s.clone()));
    if names.len() != n {
        return Err(err(
            ln,
            "fasten",
            format!(
                "{a} has {} connectors matching '{glob}', not {n}",
                names.len()
            ),
            format!("write {} x, or choose another pattern", names.len()),
        ));
    }
    let src = PartSource {
        generator: "hex_bolt".into(),
        params: [("d".to_string(), d * 1e-3), ("l".to_string(), l * 1e-3)]
            .into_iter()
            .collect(),
        lists: BTreeMap::new(),
    };
    let key = serde_json::to_string(&src).unwrap_or_default();
    let pi = match by_src.get(&key) {
        Some(&p) => p,
        None => {
            let part = make_part(&format!("M{d}x{l}"), src)
                .map_err(|e| err(ln, "fasten", e.message, e.fix))?;
            let p = asm.add_part(part);
            by_src.insert(key, p);
            p
        }
    };
    for c in names {
        let bn = format!("{a}_{c}_bolt");
        asm.add_instance(&bn, pi, Pose::IDENTITY);
        asm.mate(MateKind::Fixed, &format!("{a}.{c}"), &format!("{bn}.seat"));
    }
    Ok(())
}

fn expect_line(asm: &mut Assembly, ln: usize, w: &[&str]) -> Result<(), AsmError> {
    let e = match (w.get(1), w.get(2)) {
        (Some(&"clear"), _) => Expect::Clear {
            min: w.get(2).and_then(|s| num(s, 1e-3)).unwrap_or(0.0),
        },
        (Some(&"dof"), Some(n)) => Expect::Dof {
            n: n.parse().map_err(|_| {
                err(
                    ln,
                    "expect",
                    "dof needs a whole number",
                    "e.g. `expect dof 1`",
                )
            })?,
        },
        (Some(x), Some(&"travel")) => {
            let v = w.get(3).and_then(|s| num(s, 1e-3)).ok_or_else(|| {
                err(
                    ln,
                    "expect",
                    "missing travel",
                    "e.g. `expect piston_1 travel 86mm`",
                )
            })?;
            let tol = w
                .iter()
                .position(|t| *t == "tol")
                .and_then(|i| w.get(i + 1))
                .and_then(|s| num(s, 1e-3))
                .unwrap_or(0.1e-3);
            Expect::Travel {
                instance: x.to_string(),
                value: v,
                tol,
            }
        }
        (Some(x), Some(&"opens")) => Expect::Opens {
            mate: x.to_string(),
            value: w
                .get(3)
                .and_then(|s| num(s, std::f64::consts::PI / 180.0))
                .ok_or_else(|| {
                    err(
                        ln,
                        "expect",
                        "missing angle",
                        "e.g. `expect lid opens 110deg`",
                    )
                })?,
        },
        (Some(x), Some(&":")) => {
            // expect A : B = n : d
            let (b, n, d) = (w.get(3), w.get(5), w.get(7));
            match (b, n, d) {
                (Some(b), Some(n), Some(d)) => Expect::Ratio {
                    a: x.to_string(),
                    b: b.to_string(),
                    num: n.parse().unwrap_or(f64::NAN),
                    den: d.parse().unwrap_or(f64::NAN),
                    signed: false,
                },
                _ => {
                    return Err(err(
                        ln,
                        "expect",
                        "expected `expect A : B = 1 : 2`",
                        "turns of A : turns of B",
                    ))
                }
            }
        }
        _ => {
            return Err(err(
                ln,
                "expect",
                "unknown expectation",
                "forms: X travel 86mm | A : B = 1 : 2 | clear [0.2mm] | M opens 110deg | dof N",
            ))
        }
    };
    asm.expects.push(e);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_a_slider_crank_and_reports_located_errors() {
        let src = "assembly sc\nframes 1 49\npart base = plate x=20 y=20 z=5\nground base\n\
                   part crank = link l=40\npart rod = link l=120\npart slider = plate x=30 y=20 z=10\n\
                   connector base.pivot at 0,0,0 axis z\nconnector base.rail at 0,0,0 axis x ref z\n\
                   connector slider.pin at 0,0,0 axis z\nconnector slider.rail at 0,0,0 axis x ref z\n\
                   mate base.pivot to crank.a revolute as crank\nmate crank.b to rod.a revolute\n\
                   mate rod.b to slider.pin revolute\nmate base.rail to slider.rail prismatic\n\
                   drive crank at 7.5 deg/frame\nexpect slider travel 80mm\n";
        let a = parse(src).expect("parses");
        assert_eq!(a.instances.len(), 4);
        assert_eq!(a.mates.len(), 4);
        assert_eq!(a.drives.len(), 1);
        let bad = "part a = plate x=1 y=1 z=1\nmate a.nope to a.x revolute\n";
        let e = parse(bad).expect_err("fails");
        assert!(
            e[0].message.starts_with("line 2 (mate)"),
            "{}",
            e[0].message
        );
    }
}
