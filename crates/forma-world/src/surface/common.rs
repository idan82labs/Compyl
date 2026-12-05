//! Helpers shared by the `world` and `ask` tools: name resolution, headers, the static check
//! with literal fix commands, relation arguments.

use serde_json::{json, Value};

use super::names;
use super::parse::{Call, ParseError, Val};
use super::reply::{n, sig, tag, v3c, Out};
use crate::ingest::{Ingested, Source};
use crate::math::V3;
use crate::oracle::statics::{analyze, findings_for, StaticAnalysis, StaticParams};
use crate::relations::{Axis, Relation};
use crate::types::{BodyKind, Finding, Provenance, Severity};
use crate::WorldError;

/// A call-ending error: code, lines, JSON.
#[derive(Clone, Debug)]
pub struct Err {
    pub code: String,
    pub lines: Vec<String>,
    pub json: Value,
}

pub type R<T> = std::result::Result<T, Err>;

impl Err {
    pub fn new(code: &str, msg: impl Into<String>) -> Self {
        let m = msg.into();
        Self {
            code: code.into(),
            json: json!({"message": m}),
            lines: vec![m],
        }
    }

    /// A parse error with a caret under the column and one valid example.
    pub fn parse(tool: &str, text: &str, e: &ParseError) -> Self {
        // Show the line that holds the error.
        let mut line_start = 0usize;
        let chars: Vec<char> = text.chars().collect();
        for (i, c) in chars.iter().enumerate() {
            if i >= e.at {
                break;
            }
            if *c == '\n' {
                line_start = i + 1;
            }
        }
        let line: String = chars[line_start..]
            .iter()
            .take_while(|c| **c != '\n')
            .collect();
        let col = e.at.saturating_sub(line_start);
        let prefix = format!("{tool} ");
        Self {
            code: "PARSE".into(),
            json: json!({"message": e.msg, "col": e.at + 1, "example": e.example}),
            lines: vec![
                format!("col {}: {}", e.at + 1, e.msg),
                format!("{prefix}{line}"),
                format!("{}^", " ".repeat(prefix.chars().count() + col)),
                format!("example: {}", e.example),
            ],
        }
    }
}

impl From<WorldError> for Err {
    fn from(e: WorldError) -> Self {
        let code = match &e {
            WorldError::Invalid(_) => "INVALID",
            WorldError::NotFound(_) => "NOT_FOUND",
            WorldError::Io(_) => "IO",
            WorldError::Json(_) => "JSON",
            WorldError::Blender(_) => "BLENDER",
            WorldError::Unsupported(_) => "UNSUPPORTED",
        };
        Err::new(code, e.to_string())
    }
}

pub fn put_err(out: &mut Out, e: Err) {
    out.fail(&e.code, e.lines, e.json);
}

/// Every name the agent can refer to: bodies, characters, cameras.
pub fn all_names(ing: &Ingested) -> Vec<&str> {
    let mut v: Vec<&str> = ing.world.bodies.iter().map(|b| b.name.as_str()).collect();
    v.extend(ing.chars.iter().map(|c| c.name.as_str()));
    v.extend(ing.info.cameras.iter().map(|c| c.0.as_str()));
    v
}

/// Index of a body, or an `UNKNOWN_NAME` error with suggestions.
pub fn body(ing: &Ingested, name: &str) -> R<usize> {
    if let Some(i) = ing.body_index(name) {
        return Ok(i);
    }
    let what = if ing.char_info(name).is_some() {
        format!("'{name}' is a character, not a rigid body")
    } else if ing.info.cameras.iter().any(|c| c.0 == name) {
        format!("'{name}' is a camera, not a rigid body")
    } else {
        format!(
            "no body named '{name}'{}",
            names::hint(name, ing.world.bodies.iter().map(|b| b.name.as_str()))
        )
    };
    Err(Err::new("UNKNOWN_NAME", what))
}

pub fn unknown_name(ing: &Ingested, name: &str) -> Err {
    Err::new(
        "UNKNOWN_NAME",
        format!(
            "no body, character or camera named '{name}'{}",
            names::hint(name, all_names(ing))
        ),
    )
}

pub fn kind_word(k: BodyKind) -> &'static str {
    super::session::kind_text(k)
}

/// Provenance of a body's mass: declared values are exact as given; otherwise the density
/// comes from the material table (estimated) or the volume is a fallback (estimated).
pub fn mass_how(ing: &Ingested, i: usize) -> Provenance {
    let b = &ing.world.bodies[i];
    if ing.bodies[i].mass != Source::Inferred {
        return match &b.mass.how {
            Provenance::Estimated { reason } if reason == "DECLARED_MASS_NO_VOLUME" => {
                b.mass.how.clone()
            }
            _ => Provenance::Exact,
        };
    }
    match &b.mass.how {
        Provenance::Exact => Provenance::Estimated {
            reason: format!("DENSITY_{}", b.material.name.to_ascii_uppercase()),
        },
        other => other.clone(),
    }
}

/// `WORLD r3 shot.blend blender=5.3 fps=24 frames=1-48 g=(0,0,-9.81) bodies=… chars=1`.
pub fn full_header(ing: &Ingested, rev: u64, file: &str, seed: u64) -> (String, Value) {
    let w = &ing.world;
    let count = |k: BodyKind| w.bodies.iter().filter(|b| b.kind == k).count();
    let (st, dy, ki) = (
        count(BodyKind::Static),
        count(BodyKind::Dynamic),
        count(BodyKind::Kinematic),
    );
    let guessed = ing
        .report
        .findings
        .iter()
        .filter(|f| f.code == "ROLE_GUESSED")
        .count();
    let mut kinds = format!("static {st}, dynamic {dy}");
    if ki > 0 {
        kinds.push_str(&format!(", kinematic {ki}"));
    }
    if guessed > 0 {
        kinds.push_str(&format!(", guessed {guessed}"));
    }
    let mut h = format!("WORLD r{rev} {file}");
    if let Some(b) = &ing.info.blender {
        h.push_str(&format!(" blender={b}"));
    }
    h.push_str(&format!(" fps={}", n(ing.info.fps, 3)));
    if ing.info.frame_end > ing.info.frame_start {
        h.push_str(&format!(
            " frames={}-{}",
            ing.info.frame_start, ing.info.frame_end
        ));
    }
    if (ing.info.bu_to_m - 1.0).abs() > 1e-12 {
        h.push_str(&format!(" unit={}m", n(ing.info.bu_to_m, 6)));
    }
    h.push_str(&format!(
        " g={} bodies={} ({kinds}) chars={}",
        v3c(w.rules.gravity, 2),
        w.bodies.len(),
        ing.chars.iter().filter(|c| c.built.is_some()).count()
    ));
    if seed != 0 {
        h.push_str(&format!(" seed={seed}"));
    }
    let j = json!({
        "revision": rev, "file": file, "blender": ing.info.blender, "fps": ing.info.fps,
        "frames": [ing.info.frame_start, ing.info.frame_end], "unit_m": ing.info.bu_to_m,
        "gravity": [w.rules.gravity.x, w.rules.gravity.y, w.rules.gravity.z],
        "bodies": {"total": w.bodies.len(), "static": st, "dynamic": dy, "kinematic": ki, "guessed": guessed},
        "characters": ing.chars.iter().map(char_json).collect::<Vec<_>>(),
        "seed": seed,
    });
    (h, j)
}

pub fn char_line(c: &crate::ingest::CharInfo) -> String {
    match c.built {
        Some(_) => format!(
            "{} rig={} conf={} H={} m mass={} kg{} roles {}/{}",
            c.name,
            c.family.to_ascii_lowercase(),
            n(c.confidence, 2),
            n(c.height, 2),
            sig(c.mass),
            if c.mass_src == Source::Override {
                ""
            } else {
                tag(&c.mass_how)
            },
            c.roles_mapped,
            c.roles_required
        ),
        None => format!(
            "{} rig={} not a character ({})",
            c.name,
            c.family.to_ascii_lowercase(),
            if c.refused.is_some() {
                "refused, see RIG_REFUSED"
            } else {
                "roles missing, see RIG_UNMAPPED"
            }
        ),
    }
}

pub fn char_json(c: &crate::ingest::CharInfo) -> Value {
    json!({
        "name": c.name, "rig": c.family, "confidence": c.confidence, "built": c.built.is_some(),
        "height_m": c.height, "mass_kg": c.mass, "mass_how": super::reply::how_json(&c.mass_how),
        "roles": [c.roles_mapped, c.roles_required], "skins": c.skins, "refused": c.refused,
    })
}

/// The best body to stand `i` on when its support is wrong: its current supporter, else
/// the body under it, else the largest static body below its base.
pub fn support_target(ing: &Ingested, a: &StaticAnalysis, i: usize) -> Option<String> {
    let w = &ing.world;
    if let Some(s) = a.body(i) {
        if let Some(&j) = s.supporters.first() {
            return Some(w.bodies[j].name.clone());
        }
        if let Some((_, Some(j))) = s.gap {
            if w.bodies[j].kind == BodyKind::Static {
                return Some(w.bodies[j].name.clone());
            }
        }
    }
    let up = crate::math::up_of(w.rules.gravity);
    let base =
        crate::world::world_aabb(&w.bodies[i]).map_or(0.0, |(lo, hi)| lo.dot(up).min(hi.dot(up)));
    w.bodies
        .iter()
        .enumerate()
        .filter(|(j, b)| *j != i && b.kind == BodyKind::Static)
        .filter_map(|(_, b)| {
            let (lo, hi) = crate::world::world_aabb(b)?;
            let top = lo.dot(up).max(hi.dot(up));
            let d = hi - lo;
            let area = (d - up * d.dot(up)).length_squared();
            (top <= base + 0.05).then_some((area, b.name.clone()))
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .map(|x| x.1)
}

/// The static oracle over the whole world, with each finding's fix turned into a literal
/// command (the engine's numeric advice stays in the message).
pub fn static_findings(ing: &Ingested, only: Option<usize>) -> (Vec<Finding>, StaticAnalysis) {
    let w = &ing.world;
    let p = StaticParams::default();
    let a = analyze(w, &p);
    let mut out = Vec::new();
    for s in &a.bodies {
        if only.is_some_and(|i| i != s.body) {
            continue;
        }
        let mut s = s.clone();
        s.penetrations.retain(|pe| {
            !(w.bodies[pe.other].kind == BodyKind::Dynamic
                && pe.other < s.body
                && a.body(pe.other).is_some())
        });
        for mut f in findings_for(w, &s, &a.frame, &p) {
            let name = w.bodies[s.body].name.clone();
            if let Some(adv) = f.fix.take() {
                f.message = format!("{} ({adv})", f.message);
            }
            f.fix = match f.code.as_str() {
                "SLIDES" => {
                    // Pair friction is sqrt(μa μb); the body needs μa ≥ tan²θ / μb.
                    let mu_a = w.bodies[s.body].material.friction;
                    let mu_pair = f.limit.max(1e-9);
                    let mu_b = mu_pair * mu_pair / mu_a.max(1e-9);
                    let need = f.value * f.value / mu_b.max(1e-9);
                    Some(format!(
                        "world set {name}.friction={}",
                        n((need * 100.0).ceil() / 100.0 + 0.01, 2)
                    ))
                }
                "STATIC_UNDETERMINED" => Some("ask settle(seeds=64)".into()),
                _ => Some(match support_target(ing, &a, s.body) {
                    Some(t) => format!("world place {name} on({t})"),
                    None => "ask affordances()".into(),
                }),
            };
            out.push(f);
        }
    }
    (out, a)
}

/// Rewrites the dynamic oracle's prose fixes into commands.
pub fn sim_fix(ing: &Ingested, a: &StaticAnalysis, f: &mut Finding) {
    if f.subject.is_empty() {
        return;
    }
    if let Some(i) = ing.body_index(&f.subject) {
        f.fix = Some(match f.code.as_str() {
            "SIM_SLIDES" => format!("ask slide({})", f.subject),
            "SIM_CHAOTIC" => format!("ask stable({})", f.subject),
            _ => match support_target(ing, a, i) {
                Some(t) => format!("world place {} on({t})", f.subject),
                None => format!("ask stable({})", f.subject),
            },
        });
    }
}

pub fn count_sev(fs: &[Finding], s: Severity) -> usize {
    fs.iter().filter(|f| f.severity == s).count()
}

// --------------------------------------------------------------------------------------
// Relations
// --------------------------------------------------------------------------------------

pub const RELATIONS: [&str; 7] = ["on", "in", "against", "near", "facing", "aligned", "beside"];

fn num_arg(c: &Call, key: &str, pos: usize, default: f64) -> R<f64> {
    let a = c
        .kw(key)
        .or_else(|| c.positional().get(pos).copied())
        .map(|a| (a.val.clone(), a.at));
    match a {
        None => Ok(default),
        Some((Val::Num(x), _)) => Ok(x),
        Some((v, at)) => Err(Err::new(
            "BAD_ARG",
            format!(
                "col {}: {}: '{key}' must be a number, got {}",
                at + 1,
                c.name,
                v.text()
            ),
        )),
    }
}

/// A relation call → engine relation, with the target resolved to a body.
pub fn relation(ing: &Ingested, c: &Call) -> R<Relation> {
    let name = c.name.to_ascii_lowercase();
    if !RELATIONS.contains(&name.as_str()) {
        return Err(Err::new(
            "UNKNOWN_RELATION",
            format!(
                "col {}: unknown relation '{}'{}; relations: on in against near facing aligned beside",
                c.at + 1,
                c.name,
                names::hint(&c.name, RELATIONS)
            ),
        ));
    }
    let target = c
        .args
        .first()
        .filter(|a| a.key.is_none())
        .and_then(|a| a.val.as_name().map(|s| (s.to_string(), a.at)))
        .ok_or_else(|| {
            Err::new(
                "BAD_ARG",
                format!(
                    "col {}: {}(…) needs a target body first, e.g. {}(table)",
                    c.at + 1,
                    c.name,
                    name
                ),
            )
        })?;
    let t = ing.world.bodies[body(ing, &target.0).map_err(|mut e| {
        if let Some(l) = e.lines.first_mut() {
            *l = format!("col {}: {l}", target.1 + 1);
        }
        e
    })?]
    .name
    .clone();
    Ok(match name.as_str() {
        "on" => Relation::On(t),
        "in" => Relation::In(t),
        "against" => Relation::Against {
            target: t,
            margin: num_arg(c, "margin", 1, 0.0)?,
        },
        "near" => {
            let pos = c.positional().len();
            let (min, max) = if pos >= 3 || c.kw("min").is_some() {
                (num_arg(c, "min", 1, 0.0)?, num_arg(c, "max", 2, 0.5)?)
            } else {
                (0.0, num_arg(c, "max", 1, 0.5)?)
            };
            if !(min >= 0.0 && max >= min) {
                return Err(Err::new(
                    "BAD_ARG",
                    format!("col {}: near needs 0 ≤ min ≤ max (metres)", c.at + 1),
                ));
            }
            Relation::Near {
                target: t,
                min,
                max,
            }
        }
        "facing" => Relation::Facing {
            target: t,
            offset: num_arg(c, "offset", 1, 0.0)?.to_radians(),
        },
        "aligned" => {
            let axis = c
                .kw("axis")
                .or_else(|| c.positional().get(1).copied())
                .and_then(|a| a.val.as_name().map(str::to_ascii_lowercase));
            Relation::Aligned {
                target: t,
                axis: if axis.as_deref() == Some("y") {
                    Axis::Y
                } else {
                    Axis::X
                },
            }
        }
        _ => Relation::Beside {
            target: t,
            max_gap: num_arg(c, "gap", 1, 0.1)?,
        },
    })
}

/// Relation as the agent writes it (canonical, re-parsable).
pub fn relation_text(r: &Relation) -> String {
    match r {
        Relation::On(t) => format!("on({t})"),
        Relation::In(t) => format!("in({t})"),
        Relation::Against { target, margin } => {
            if *margin == 0.0 {
                format!("against({target})")
            } else {
                format!("against({target}, {})", n(*margin, 4))
            }
        }
        Relation::Near { target, min, max } => {
            if *min == 0.0 {
                format!("near({target}, {})", n(*max, 4))
            } else {
                format!("near({target}, {}, {})", n(*min, 4), n(*max, 4))
            }
        }
        Relation::Facing { target, offset } => {
            if *offset == 0.0 {
                format!("facing({target})")
            } else {
                format!("facing({target}, {})", n(offset.to_degrees(), 2))
            }
        }
        Relation::Aligned { target, axis } => format!(
            "aligned({target}, {})",
            if *axis == Axis::Y { "y" } else { "x" }
        ),
        Relation::Beside { target, max_gap } => format!("beside({target}, {})", n(*max_gap, 4)),
    }
}

/// Quote a name for a command when it has characters the grammar splits on.
pub fn qname(s: &str) -> String {
    if s.chars()
        .all(|c| c.is_alphanumeric() || matches!(c, '_' | '.' | ':' | '#' | '/' | '-'))
        && s.chars()
            .next()
            .is_some_and(|c| c.is_alphabetic() || c == '_')
    {
        s.to_string()
    } else {
        format!("\"{s}\"")
    }
}

pub fn up(ing: &Ingested) -> V3 {
    crate::math::up_of(ing.world.rules.gravity)
}
