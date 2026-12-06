//! The `ask` tool: read-only questions, answered in order. Each maps to one engine call.

use std::sync::Arc;

use serde_json::{json, Value};

use super::common::{
    body, count_sev, mass_how, relation, relation_text, sim_fix, static_findings, unknown_name, up,
    Err, R,
};
use super::names;
use super::parse::{parse_ask, Call, Val};
use super::reply::{how_json, n, sig, tag, v3, v3j, Answer, Out};
use super::session::Session;
use crate::ingest::Ingested;
use crate::math::{Pose, V3};
use crate::oracle::affordance::{affordances, AffordanceParams, SurfaceKind};
use crate::oracle::dynamic::{stable_with, StableOptions};
use crate::oracle::sight::{body_obb, fits, line_of_sight, Opening};
use crate::oracle::statics::StaticAnalysis;
use crate::oracle::{self, BodyGeo, Frame};
use crate::relations::{self, mesh_distance, Relation, RelationParams};
use crate::sim::{self, EnsembleOptions, InitialVelocity, PredictedKind, SettleOptions, Verdict};
use crate::types::{BodyKind, Finding, Severity};
use crate::world::materials;

/// Every query, for did-you-mean and the spec.
pub const QUERIES: [&str; 23] = [
    "mass",
    "com",
    "inertia",
    "dims",
    "where",
    "distance",
    "supports",
    "stable",
    "tip",
    "slide",
    "settle",
    "drop",
    "predict",
    "los",
    "fits",
    "affordances",
    "relations",
    "findings",
    "materials",
    "help",
    "contacts",
    "volume",
    "lint",
];

/// Answer lines shown per query before `… +N more`.
const MAX_ANSWER_LINES: usize = 10;

struct Cx {
    ing: Arc<Ingested>,
    seed: u64,
    placements: Vec<(String, Vec<String>)>,
    statics: Option<(Vec<Finding>, StaticAnalysis)>,
    uncapped: bool,
}

impl Cx {
    fn statics(&mut self) -> &(Vec<Finding>, StaticAnalysis) {
        let ing = &self.ing;
        self.statics
            .get_or_insert_with(|| static_findings(ing, None))
    }
}

/// Runs an `ask` text. Returns the output and whether it must be rendered uncapped.
pub fn run(s: &mut Session, text: &str) -> (Out, bool) {
    if let Some(r) = crate::assets::surface::ask(s, text) {
        return r; // CONTRACT CHANGE (assets)
    }
    // CONTRACT CHANGE (mech): `assembly …` queries on a solved assembly.
    if let Some(q) = text.trim_start().strip_prefix("assembly ") {
        return (
            crate::assembly::surface::ask(&s.dir, q, s.state.revision),
            false,
        );
    }
    // CONTRACT CHANGE (model): `look …` and `critique` on a model (.fp) session.
    if crate::model::surface::is_model(s) {
        if let Some(r) = crate::model::surface::ask(s, text) {
            return r;
        }
    }
    // Graph statements (`outline`, `find ...`, `@q3`, `brief`): budgeted by the graph.
    if crate::graph::surface::is_graph_text(text) {
        return (crate::graph::surface::ask(s, text), true);
    }
    let (text, budget) = crate::graph::tokens::split_budget(text);
    let mut out = Out::new("ask");
    out.budget = budget;
    out.header = format!("ASK r{} seed={}", s.state.revision, s.seed());
    let calls = match parse_ask(text) {
        Ok(c) => c,
        Err(e) => {
            super::common::put_err(&mut out, Err::parse("ask", text, &e));
            return (out, false);
        }
    };
    let ing = match s.ingested() {
        Ok(i) => i,
        Err(e) => {
            super::common::put_err(&mut out, Err::from(e));
            return (out, false);
        }
    };
    out.header_json = json!({"revision": s.state.revision, "seed": s.seed()});
    let mut cx = Cx {
        ing,
        seed: s.seed(),
        placements: s
            .state
            .placements
            .iter()
            .map(|p| (p.body.clone(), p.relations.clone()))
            .collect(),
        statics: None,
        uncapped: false,
    };
    for c in &calls {
        let r = if c.name == "lint" {
            lint(s, &mut cx, c, &mut out)
        } else {
            one(&mut cx, c, &mut out)
        };
        if let Err(e) = r {
            let q = c.text();
            out.answer(Answer {
                lines: vec![format!(
                    "{q}: ERR {} {}",
                    e.code,
                    e.lines.first().cloned().unwrap_or_default()
                )],
                json: json!({"query": q, "error": {"code": e.code, "detail": e.json}}),
                more: None,
            });
            out.failed = true;
        }
    }
    let unc = cx.uncapped;
    (out, unc)
}

fn arg_name(c: &Call, k: usize, what: &str) -> R<String> {
    c.positional()
        .get(k)
        .and_then(|a| a.val.as_name().map(str::to_string))
        .ok_or_else(|| {
            Err::new(
                "BAD_ARG",
                format!("col {}: {}(…) needs {what}", c.at + 1, c.name),
            )
        })
}

fn arg_num(c: &Call, key: &str, default: Option<f64>) -> R<Option<f64>> {
    match c.kw(key) {
        None => Ok(default),
        Some(a) => match &a.val {
            Val::Num(x) if x.is_finite() => Ok(Some(*x)),
            v => Err(Err::new(
                "BAD_ARG",
                format!("col {}: {key} must be a number, got {}", a.at + 1, v.text()),
            )),
        },
    }
}

fn arg_vec(c: &Call, key: &str) -> R<Option<V3>> {
    match c.kw(key) {
        None => Ok(None),
        Some(a) => match &a.val {
            Val::Tuple(v) if v.len() == 3 => Ok(Some(V3::new(v[0], v[1], v[2]))),
            v => Err(Err::new(
                "BAD_ARG",
                format!(
                    "col {}: {key} must be a vector like (1,0,0), got {}",
                    a.at + 1,
                    v.text()
                ),
            )),
        },
    }
}

fn check_keys(c: &Call, allowed: &[&str]) -> R<()> {
    for a in &c.args {
        if let Some(k) = &a.key {
            if !allowed.contains(&k.as_str()) {
                return Err(Err::new(
                    "BAD_ARG",
                    format!(
                        "col {}: {}(…) has no '{k}='{}{}",
                        a.at + 1,
                        c.name,
                        names::hint(k, allowed.iter().copied()),
                        if allowed.is_empty() {
                            String::new()
                        } else {
                            format!("; keys: {}", allowed.join(" "))
                        }
                    ),
                ));
            }
        }
    }
    Ok(())
}

fn body_of(cx: &Cx, c: &Call, k: usize) -> R<usize> {
    let name = arg_name(c, k, "a body name")?;
    body(&cx.ing, &name).map_err(|mut e| {
        if let Some(l) = e.lines.first_mut() {
            let at = c.positional().get(k).map_or(c.at, |a| a.at);
            *l = format!("col {}: {l}", at + 1);
        }
        e
    })
}

fn push(out: &mut Out, q: &str, lines: Vec<String>, json: Value) {
    let mut j = json;
    if let Value::Object(m) = &mut j {
        m.insert("query".into(), Value::String(q.to_string()));
    }
    let (lines, more) = if lines.len() > MAX_ANSWER_LINES {
        let extra = lines.len() - (MAX_ANSWER_LINES - 1);
        let mut l: Vec<String> = lines.into_iter().take(MAX_ANSWER_LINES - 1).collect();
        l.push(format!("… +{extra} more (--json has all)"));
        (l, None)
    } else {
        (lines, None)
    };
    out.answer(Answer {
        lines,
        json: j,
        more,
    });
}

/// `lint(character[, frames=(a,b)])`: the motion lint (imported profile) on the character's
/// animation as Blender evaluates it in the session's current file.
fn lint(s: &mut Session, cx: &mut Cx, c: &Call, out: &mut Out) -> R<()> {
    use crate::lint::import::{clip_from_armature_poses, ArmaturePoses};
    use crate::lint::{lint_clip, report_json, Header, LintOptions, SourceMode, LINT_VERSION};
    check_keys(c, &["frames"])?;
    let q = c.text();
    let ing = Arc::clone(&cx.ing);
    let name = arg_name(c, 0, "a character name")?;
    let Some(info) = ing.char_info(&name) else {
        let all: Vec<&str> = ing.chars.iter().map(|c| c.name.as_str()).collect();
        return Err(Err::new(
            "UNKNOWN_NAME",
            format!(
                "col {}: no character named '{name}'{}; characters: {}",
                c.at + 1,
                names::hint(&name, all.iter().copied()),
                if all.is_empty() {
                    "none".to_string()
                } else {
                    all.join(", ")
                }
            ),
        ));
    };
    let Some(ci) = info.built else {
        return Err(Err::new(
            "CHAR_NOT_BUILT",
            format!(
                "{name} could not be built: {}",
                info.refused
                    .clone()
                    .unwrap_or_else(|| "unknown reason".into())
            ),
        ));
    };
    let ch = &ing.world.characters[ci];
    let (f0, f1) = match c.kw("frames") {
        None => (ing.info.frame_start, ing.info.frame_end),
        Some(a) => match &a.val {
            Val::Tuple(v) if v.len() == 2 && v[0] <= v[1] => {
                (v[0].round() as i32, v[1].round() as i32)
            }
            v => {
                return Err(Err::new(
                    "BAD_ARG",
                    format!(
                        "col {}: frames must be a range like (1,48), got {}",
                        a.at + 1,
                        v.text()
                    ),
                ))
            }
        },
    };
    let ls = s
        .pull_samples(
            "check/lint",
            json!({"frames": [f0, f1], "objects": [name], "armatures": true}),
        )
        .map_err(Err::from)?;
    let no_samples = || {
        Err::new(
            "NO_ANIMATION",
            format!("{name}: Blender returned no samples"),
        )
    };
    let bs = ls
        .bone_samples
        .iter()
        .find(|b| b.object == name)
        .ok_or_else(no_samples)?;
    let tr = ls.object_samples.as_ref().ok_or_else(no_samples)?;
    let oi = tr
        .names
        .iter()
        .position(|x| *x == name)
        .ok_or_else(no_samples)?;
    if bs.frames.len() < 3 || tr.frames.len() != bs.frames.len() {
        return Err(Err::new(
            "NO_ANIMATION",
            format!(
                "{name}: {} sampled frames; the lint needs 3",
                bs.frames.len()
            ),
        ));
    }
    let src = ArmaturePoses {
        fps: ing.world.fps,
        frame_start: bs.frames[0],
        object: tr.frames.iter().map(|fr| fr[oi]).collect(),
        bones: bs.bones.clone(),
        armature_from_bone: bs.armature_from_bone.clone(),
    };
    let clip = clip_from_armature_poses(ch, &src).map_err(Err::from)?;
    let opts = LintOptions {
        source: SourceMode::Imported,
        ..Default::default()
    };
    let rep = lint_clip(&ing.world, ch, &clip, &opts);
    let header = Header::for_clip(&name, &ing.world, &clip, &opts);
    let nf = count_sev(&rep.findings, Severity::Fail);
    let nw = count_sev(&rep.findings, Severity::Warn);
    for f in &rep.findings {
        out.finding(f);
    }
    // Findings are listed in full, like `findings()`.
    cx.uncapped = true;
    push(
        out,
        &q,
        vec![format!(
            "{q} f{}-f{} lint v{LINT_VERSION} imported: {nf} FAIL, {nw} WARN, score {}",
            bs.frames[0],
            bs.frames[bs.frames.len() - 1],
            n(crate::lint::score(&rep), 2)
        )],
        report_json(&rep, &header),
    );
    Ok(())
}

fn one(cx: &mut Cx, c: &Call, out: &mut Out) -> R<()> {
    let q = c.text();
    let ing = Arc::clone(&cx.ing);
    let w = &ing.world;
    match c.name.as_str() {
        "mass" => {
            check_keys(c, &[])?;
            let name = arg_name(c, 0, "a body or character name")?;
            if let Some(ch) = ing.char_info(&name) {
                push(
                    out,
                    &q,
                    vec![format!("{q} {} kg{}", sig(ch.mass), tag(&ch.mass_how))],
                    json!({"value": ch.mass, "unit": "kg", "how": how_json(&ch.mass_how)}),
                );
                return Ok(());
            }
            let i = body_of(cx, c, 0)?;
            let h = mass_how(&ing, i);
            let m = w.bodies[i].mass.mass;
            push(
                out,
                &q,
                vec![format!("{q} {} kg{}", sig(m), tag(&h))],
                json!({"value": m, "unit": "kg", "how": how_json(&h)}),
            );
        }
        "volume" => {
            let i = body_of(cx, c, 0)?;
            let b = &w.bodies[i];
            push(
                out,
                &q,
                vec![format!("{q} {} m³{}", sig(b.mass.volume), tag(&b.mass.how))],
                json!({"value": b.mass.volume, "unit": "m3", "how": how_json(&b.mass.how)}),
            );
        }
        "com" => {
            let i = body_of(cx, c, 0)?;
            let a = oracle::com(w, &w.bodies[i].name).map_err(Err::from)?;
            push(
                out,
                &q,
                vec![format!("{q} {} m{}", v3(a.value), tag(&a.how))],
                json!({"value": v3j(a.value), "unit": "m", "how": how_json(&a.how)}),
            );
        }
        "inertia" => {
            let i = body_of(cx, c, 0)?;
            let a = oracle::inertia(w, &w.bodies[i].name).map_err(Err::from)?;
            let (pm, _) = crate::world::mass::principal_axes(w.bodies[i].mass.inertia_local);
            let h = mass_how(&ing, i);
            push(
                out,
                &q,
                vec![format!(
                    "{q} about COM, world axes: Ixx {} Iyy {} Izz {} kg·m²; principal {}, {}, {} kg·m²{}",
                    sig(a.value.x_axis.x),
                    sig(a.value.y_axis.y),
                    sig(a.value.z_axis.z),
                    sig(pm.x),
                    sig(pm.y),
                    sig(pm.z),
                    tag(&h)
                )],
                json!({"world": [[a.value.x_axis.x, a.value.y_axis.x, a.value.z_axis.x],
                                 [a.value.x_axis.y, a.value.y_axis.y, a.value.z_axis.y],
                                 [a.value.x_axis.z, a.value.y_axis.z, a.value.z_axis.z]],
                       "principal": v3j(pm), "unit": "kg*m2", "how": how_json(&h)}),
            );
        }
        "dims" => {
            let i = body_of(cx, c, 0)?;
            let b = &w.bodies[i];
            let d = crate::world::world_aabb(b).map_or(V3::ZERO, |(lo, hi)| hi - lo);
            let (o, _) = body_obb(w, &b.name).map_err(Err::from)?;
            push(
                out,
                &q,
                vec![format!(
                    "{q} world box {}×{}×{} m (x×y×z); oriented {}×{}×{} m",
                    n(d.x, 3),
                    n(d.y, 3),
                    n(d.z, 3),
                    n(o[0], 3),
                    n(o[1], 3),
                    n(o[2], 3)
                )],
                json!({"box_m": v3j(d), "oriented_m": o}),
            );
        }
        "where" => {
            let name = arg_name(c, 0, "a body, character or camera")?;
            if let Some(cam) = ing.info.cameras.iter().find(|x| x.0 == name) {
                let fwd = cam.1.rotation * V3::NEG_Z;
                push(
                    out,
                    &q,
                    vec![format!(
                        "{q} camera at {} m looking {}",
                        v3(cam.1.translation),
                        oracle::dir_text(fwd)
                    )],
                    json!({"at_m": v3j(cam.1.translation), "forward": v3j(fwd)}),
                );
                return Ok(());
            }
            if let Some(ci) = ing.char_info(&name) {
                if let Some(k) = ci.built {
                    let ch = &w.characters[k];
                    push(
                        out,
                        &q,
                        vec![format!(
                            "{q} character root {} m facing {}",
                            v3(ch.root_rest.translation),
                            oracle::dir_text(ch.root_rest.rotation * ch.forward)
                        )],
                        json!({"root_m": v3j(ch.root_rest.translation)}),
                    );
                    return Ok(());
                }
            }
            if ing.body_index(&name).is_none() {
                return Err(unknown_name(&ing, &name));
            }
            let i = body_of(cx, c, 0)?;
            let b = &w.bodies[i];
            let com = crate::world::world_com(b);
            let upv = up(&ing);
            let base = crate::world::posed_vertices(&b.mesh, &b.rest)
                .iter()
                .map(|v| v.dot(upv))
                .fold(f64::INFINITY, f64::min);
            let fr = Frame::of(w);
            let yaw = relations::yaw_of(&fr, &b.rest).to_degrees();
            let on = supporters(cx, i);
            push(
                out,
                &q,
                vec![format!(
                    "{q} com {} m, base at {} m, yaw {}°{}",
                    v3(com),
                    n(base, 3),
                    n(yaw, 1),
                    if on.is_empty() {
                        String::new()
                    } else {
                        format!(", on {}", on.join(", "))
                    }
                )],
                json!({"com_m": v3j(com), "base_m": base, "yaw_deg": yaw, "on": on}),
            );
        }
        "distance" => {
            let i = body_of(cx, c, 0)?;
            let j = body_of(cx, c, 1)?;
            let (ga, gb) = (
                BodyGeo::new(&w.bodies[i], w.bodies[i].rest),
                BodyGeo::new(&w.bodies[j], w.bodies[j].rest),
            );
            let d = mesh_distance(&ga, &gb).map(|x| x.0);
            let cc = (crate::world::world_com(&w.bodies[i])
                - crate::world::world_com(&w.bodies[j]))
            .length();
            let first = match d {
                Some(d) if d <= 1e-6 => "touching or overlapping".to_string(),
                Some(d) => format!("{} m apart (surfaces)", n(d, 3)),
                None => "surface distance unavailable".to_string(),
            };
            push(
                out,
                &q,
                vec![format!("{q} {first}, {} m between COMs", n(cc, 3))],
                json!({"surface_m": d, "com_m": cc}),
            );
        }
        "supports" => {
            let i = body_of(cx, c, 0)?;
            let on = supporters(cx, i);
            let name = w.bodies[i].name.clone();
            let carries: Vec<String> = {
                let (_, a) = cx.statics();
                a.bodies
                    .iter()
                    .filter(|s| s.supporters.contains(&i))
                    .map(|s| w.bodies[s.body].name.clone())
                    .collect()
            };
            let first = if w.bodies[i].kind != BodyKind::Dynamic {
                format!("{} (fixed)", super::common::kind_word(w.bodies[i].kind))
            } else if on.is_empty() {
                "rests on nothing".to_string()
            } else {
                format!("rests on {}", on.join(", "))
            };
            let _ = name;
            push(
                out,
                &q,
                vec![format!(
                    "{q} {first}{}",
                    if carries.is_empty() {
                        String::new()
                    } else {
                        format!("; carries {}", carries.join(", "))
                    }
                )],
                json!({"on": on, "carries": carries}),
            );
        }
        "stable" => stable(cx, c, out)?,
        "tip" | "slide" => {
            let i = body_of(cx, c, 0)?;
            if w.bodies[i].kind != BodyKind::Dynamic {
                push(
                    out,
                    &q,
                    vec![format!(
                        "{q} {} body: does not move",
                        super::common::kind_word(w.bodies[i].kind)
                    )],
                    json!({"moves": false}),
                );
                return Ok(());
            }
            let st = cx.statics().1.body(i).cloned();
            let Some(st) = st else {
                return Err(Err::new("NO_DATA", format!("{q}: no static analysis")));
            };
            let on: Vec<String> = st
                .supporters
                .iter()
                .map(|&j| w.bodies[j].name.clone())
                .collect();
            if c.name == "tip" {
                let line = match (st.tip_angle, st.margin) {
                    (Some(t), Some(m)) if m >= 0.0 => format!(
                        "{q} tips over after {}° of tilt; COM {} cm inside its support on {}{}",
                        n(t.to_degrees(), 1),
                        n(m * 100.0, 1),
                        on.join(", "),
                        tag(&st.how)
                    ),
                    (_, Some(m)) => format!(
                        "{q} already tips: COM {} cm outside its support{}",
                        n(-m * 100.0, 1),
                        tag(&st.how)
                    ),
                    _ => format!("{q} not resting on anything"),
                };
                push(
                    out,
                    &q,
                    vec![line],
                    json!({"tip_deg": st.tip_angle.map(f64::to_degrees), "margin_m": st.margin, "on": on, "how": how_json(&st.how)}),
                );
            } else {
                let line = match st.mu {
                    Some(mu) => {
                        format!(
                            "{q} pair μ {} on {}: holds up to {}° slope; support now tilted {}° [estimated]",
                            n(mu, 2),
                            on.join(", "),
                            n(mu.atan().to_degrees(), 1),
                            n(st.slope.to_degrees(), 1)
                        )
                    }
                    None => format!("{q} not resting on anything"),
                };
                push(
                    out,
                    &q,
                    vec![line],
                    json!({"mu": st.mu, "max_slope_deg": st.mu.map(|m| m.atan().to_degrees()),
                           "slope_deg": st.slope.to_degrees(), "on": on,
                           "how": {"tag": "estimated", "reason": "MATERIAL_TABLE"}}),
                );
            }
        }
        "settle" => settle(cx, c, out)?,
        "drop" => {
            check_keys(c, &["z", "h"])?;
            let i = body_of(cx, c, 0)?;
            let b = &w.bodies[i];
            let upv = up(&ing);
            let base = crate::world::posed_vertices(&b.mesh, &b.rest)
                .iter()
                .map(|v| v.dot(upv))
                .fold(f64::INFINITY, f64::min);
            let h = match (arg_num(c, "z", None)?, arg_num(c, "h", None)?) {
                (Some(z), _) => z - base,
                (None, Some(h)) => h,
                (None, None) => 1.0,
            };
            if h < 0.0 {
                return Err(Err::new(
                    "BAD_ARG",
                    format!(
                        "{q}: z={} is below the body's base at {} m",
                        n(h + base, 3),
                        n(base, 3)
                    ),
                ));
            }
            let opts = SettleOptions {
                seed: cx.seed,
                ..SettleOptions::default()
            };
            let r = sim::drop(w, &b.name, h, &opts).map_err(Err::from)?;
            let me = r.settle.body(&b.name);
            let contact = r.first_contact.as_ref().map(|e| {
                let other = if e.a == b.name { &e.b } else { &e.a };
                format!(
                    "first hits {other} at {} s, {} N·s",
                    n(e.t, 3),
                    sig(e.impulse)
                )
            });
            let end = me.map(|m| {
                format!(
                    "then {} {} m from where it was placed",
                    m.verdict.tag(),
                    n(m.disp, 3)
                )
            });
            push(
                out,
                &q,
                vec![format!(
                    "{q} from {} m above its place: free fall {} s; {}; {} [simulated]",
                    n(h, 3),
                    r.free_fall_time.map_or("-".into(), |t| n(t, 3)),
                    contact.unwrap_or_else(|| "hits nothing".into()),
                    end.unwrap_or_default()
                )],
                json!({"height_m": h, "free_fall_s": r.free_fall_time,
                       "first_contact": r.first_contact.as_ref().map(|e| json!({"t": e.t, "a": e.a, "b": e.b, "impulse": e.impulse})),
                       "verdict": me.map(|m| m.verdict.tag()), "disp_m": me.map(|m| m.disp),
                       "how": how_json(&r.settle.how)}),
            );
        }
        "predict" => {
            check_keys(c, &["v", "w", "t"])?;
            let i = body_of(cx, c, 0)?;
            let name = w.bodies[i].name.clone();
            let t = arg_num(c, "t", Some(2.0))?.unwrap_or(2.0);
            if !(t > 0.0 && t <= 60.0) {
                return Err(Err::new("BAD_ARG", format!("{q}: t must be in (0, 60] s")));
            }
            let v = arg_vec(c, "v")?.unwrap_or(V3::ZERO);
            let av = arg_vec(c, "w")?.unwrap_or(V3::ZERO);
            let opts = SettleOptions {
                seed: cx.seed,
                initial: vec![InitialVelocity {
                    body: name.clone(),
                    linvel: v,
                    angvel: av,
                }],
                ..SettleOptions::default()
            };
            let ev = sim::predict(w, t, &opts).map_err(Err::from)?;
            let mine: Vec<_> = ev.iter().filter(|e| e.body == name || matches!(&e.kind, PredictedKind::ContactBegins { other, .. } | PredictedKind::ContactEnds { other } if *other == name)).collect();
            let mut lines = vec![format!(
                "{q} {} events for {name} in {} s ({} in the scene) [simulated]",
                mine.len(),
                n(t, 2),
                ev.len()
            )];
            for e in &mine {
                let what = match &e.kind {
                    PredictedKind::ContactBegins { other, impulse } => {
                        let o = if e.body == name { other } else { &e.body };
                        format!("hits {o} ({} N·s)", sig(*impulse))
                    }
                    PredictedKind::ContactEnds { other } => {
                        let o = if e.body == name { other } else { &e.body };
                        format!("leaves {o}")
                    }
                    PredictedKind::StartsMoving => "starts moving".into(),
                    PredictedKind::Tips => "tips past 0.1 rad".into(),
                    PredictedKind::Falls => "falls off its support".into(),
                    PredictedKind::ComesToRest => "comes to rest".into(),
                };
                lines.push(format!("t={} s f{} {what}", n(e.t, 3), e.frame));
            }
            let js: Vec<Value> = ev
                .iter()
                .map(|e| json!({"t": e.t, "frame": e.frame, "body": e.body, "kind": format!("{:?}", e.kind)}))
                .collect();
            push(
                out,
                &q,
                lines,
                json!({"events": js, "how": {"tag": "simulated", "seed": cx.seed}}),
            );
        }
        "los" => {
            let a = arg_name(c, 0, "two names: los(a, b)")?;
            let b = arg_name(c, 1, "two names: los(a, b)")?;
            let (pa, ia) = point_of(cx, &a)?;
            let (pb, ib) = point_of(cx, &b)?;
            let mut ignore: Vec<&str> = Vec::new();
            if ia {
                ignore.push(a.as_str());
            }
            if ib {
                ignore.push(b.as_str());
            }
            let s = line_of_sight(w, pa, pb, &ignore);
            let line = if s.clear {
                format!("{q} clear over {} m{}", n(s.distance, 3), tag(&s.how))
            } else {
                format!(
                    "{q} blocked by {} at {} m, {} m from {a}{}",
                    s.blocker.clone().unwrap_or_default(),
                    s.hit.map_or("-".into(), v3),
                    n(s.distance, 3),
                    tag(&s.how)
                )
            };
            push(
                out,
                &q,
                vec![line],
                json!({"clear": s.clear, "blocker": s.blocker, "hit_m": s.hit.map(v3j), "distance_m": s.distance, "how": how_json(&s.how)}),
            );
        }
        "fits" => {
            check_keys(c, &["box", "hole"])?;
            let i = body_of(cx, c, 0)?;
            let name = w.bodies[i].name.clone();
            let (opening, what) = if let Some(v) = arg_vec(c, "box")? {
                (
                    Opening::Box {
                        min: V3::ZERO,
                        max: v.abs(),
                    },
                    format!("box {}×{}×{} m", n(v.x, 3), n(v.y, 3), n(v.z, 3)),
                )
            } else if let Some(a) = c.kw("hole") {
                let Val::Tuple(t) = &a.val else {
                    return Err(Err::new(
                        "BAD_ARG",
                        format!("col {}: hole=(width,height) in metres", a.at + 1),
                    ));
                };
                if t.len() != 2 {
                    return Err(Err::new(
                        "BAD_ARG",
                        format!("col {}: hole=(width,height) in metres", a.at + 1),
                    ));
                }
                (
                    Opening::Aperture {
                        center: V3::ZERO,
                        normal: V3::Y,
                        width_axis: V3::X,
                        width: t[0],
                        height: t[1],
                    },
                    format!("hole {}×{} m", n(t[0], 3), n(t[1], 3)),
                )
            } else {
                let j = body_of(cx, c, 1)?;
                let (lo, hi) =
                    crate::world::world_aabb(&w.bodies[j]).unwrap_or((V3::ZERO, V3::ZERO));
                (
                    Opening::Box { min: lo, max: hi },
                    format!("the bounding box of {}", w.bodies[j].name),
                )
            };
            let f = fits(w, &name, &opening).map_err(Err::from)?;
            push(
                out,
                &q,
                vec![format!(
                    "{q} {} {what}: clearance {} m (body {}×{}×{} m){}",
                    if f.fits { "fits" } else { "does not fit" },
                    n(f.clearance, 3),
                    n(f.body_dims[0], 3),
                    n(f.body_dims[1], 3),
                    n(f.body_dims[2], 3),
                    tag(&f.how)
                )],
                json!({"fits": f.fits, "clearance_m": f.clearance, "body_m": f.body_dims, "how": how_json(&f.how)}),
            );
        }
        "affordances" => {
            check_keys(c, &["kind"])?;
            let kind = match c
                .kw("kind")
                .and_then(|a| a.val.as_name().map(str::to_ascii_lowercase))
            {
                None => None,
                Some(k) => Some(match k.as_str() {
                    "floor" => SurfaceKind::Floor,
                    "step" | "stairs" => SurfaceKind::Step,
                    "seat" => SurfaceKind::Seat,
                    "table" | "tabletop" => SurfaceKind::Tabletop,
                    "other" => SurfaceKind::Other,
                    other => {
                        return Err(Err::new(
                            "BAD_ARG",
                            format!(
                            "{q}: unknown kind '{other}'{}; kinds: floor step seat tabletop other",
                            names::hint(other, ["floor", "step", "seat", "tabletop", "other"])
                        ),
                        ))
                    }
                }),
            };
            let af = affordances(w, &AffordanceParams::default());
            let mut lines = Vec::new();
            let mut js = Vec::new();
            for s in af
                .surfaces
                .iter()
                .filter(|s| kind.is_none_or(|k| s.kind == k))
            {
                lines.push(format!(
                    "{} {} top at {} m, {}×{} m, free {} m²{}",
                    format!("{:?}", s.kind).to_ascii_lowercase(),
                    s.body,
                    n(s.height, 3),
                    n(s.size.0, 2),
                    n(s.size.1, 2),
                    n(s.free_area, 2),
                    tag(&s.free_how)
                ));
                js.push(json!({"kind": format!("{:?}", s.kind).to_ascii_lowercase(), "body": s.body,
                               "height_m": s.height, "size_m": [s.size.0, s.size.1], "area_m2": s.area,
                               "free_m2": s.free_area, "centroid_m": v3j(s.centroid)}));
            }
            if kind.is_none_or(|k| k == SurfaceKind::Step) {
                for st in &af.stairs {
                    lines.push(format!(
                        "stairs {} steps, riser {} m, tread {} m, up {}",
                        st.steps.len(),
                        n(st.riser, 3),
                        n(st.tread, 3),
                        oracle::dir_text(st.direction)
                    ));
                }
            }
            let mut all = vec![format!("{q} {} surfaces", lines.len())];
            all.extend(lines);
            push(out, &q, all, json!({"surfaces": js}));
        }
        "relations" => {
            let i = body_of(cx, c, 0)?;
            let name = w.bodies[i].name.clone();
            let geo = oracle::WorldGeo::new(w);
            let p = RelationParams::default();
            let mut parts = Vec::new();
            let mut js = Vec::new();
            if let Some((_, rels)) = cx.placements.iter().find(|(b, _)| *b == name) {
                for t in rels {
                    let calls = parse_ask(t).map_err(|e| Err::new("PARSE", e.to_string()))?;
                    for rc in &calls {
                        let r = relation(&ing, rc)?;
                        let e = relations::eval(w, &geo, i, &r, &p).map_err(Err::from)?;
                        parts.push(format!(
                            "{} {} (placed)",
                            relation_text(&r),
                            if e.ok { "holds" } else { "FAILS" }
                        ));
                        js.push(json!({"relation": relation_text(&r), "holds": e.ok, "value": e.value, "unit": e.unit, "placed": true}));
                    }
                }
            }
            for (j, other) in w.bodies.iter().enumerate() {
                if j == i {
                    continue;
                }
                for r in [
                    Relation::On(other.name.clone()),
                    Relation::In(other.name.clone()),
                    Relation::Beside {
                        target: other.name.clone(),
                        max_gap: 0.1,
                    },
                ] {
                    if let Ok(e) = relations::eval(w, &geo, i, &r, &p) {
                        if e.ok {
                            let rt = relation_text(&r);
                            if !parts.iter().any(|x| x.starts_with(&rt)) {
                                parts.push(format!("{rt} holds"));
                                js.push(json!({"relation": rt, "holds": true, "value": e.value, "unit": e.unit, "placed": false}));
                            }
                        }
                    }
                }
            }
            let line = if parts.is_empty() {
                format!("{q} none of on/in/beside(0.1 m) hold")
            } else {
                format!("{q} {}", parts.join("; "))
            };
            push(out, &q, vec![line], json!({"relations": js}));
        }
        "findings" => {
            check_keys(c, &[])?;
            cx.uncapped = true;
            let mut all: Vec<Finding> = ing.report.findings.clone();
            all.extend(cx.statics().0.clone());
            let nf = count_sev(&all, Severity::Fail);
            let nw = count_sev(&all, Severity::Warn);
            for f in &all {
                out.finding(f);
            }
            push(
                out,
                &q,
                vec![format!("{q} {nf} FAIL, {nw} WARN")],
                json!({"fails": nf, "warns": nw}),
            );
        }
        "materials" => {
            let mut lines = vec![format!("{q} name density kg/m³, μ, e [estimated]")];
            let mut row = Vec::new();
            let mut js = Vec::new();
            for m in materials::names() {
                if let Some(pm) = materials::find(m) {
                    row.push(format!(
                        "{} {} {} {}",
                        pm.name,
                        n(pm.density, 0),
                        n(pm.friction, 2),
                        n(pm.restitution, 2)
                    ));
                    js.push(json!({"name": pm.name, "density": pm.density, "friction": pm.friction, "restitution": pm.restitution}));
                }
            }
            for ch in row.chunks(6) {
                lines.push(ch.join(" · "));
            }
            push(out, &q, lines, json!({"materials": js}));
        }
        "help" => {
            push(
                out,
                &q,
                vec![format!(
                    "{q} queries: {}; full reference: forma-world spec",
                    QUERIES[..19].join(" ")
                )],
                json!({"queries": QUERIES}),
            );
        }
        "contacts" => {
            let i = body_of(cx, c, 0)?;
            let st = cx.statics().1.body(i).cloned();
            let lines = match st {
                Some(s) => {
                    let mut l = vec![format!("{q} {} supports{}", s.contacts.len(), tag(&s.how))];
                    for ct in &s.contacts {
                        l.push(format!(
                            "{}: {} points, area {} m², normal {}",
                            w.bodies[ct.other].name,
                            ct.points.len(),
                            sig(ct.area),
                            oracle::dir_text(ct.normal)
                        ));
                    }
                    l
                }
                None => vec![format!("{q} not a dynamic body")],
            };
            push(out, &q, lines, json!({}));
        }
        other => {
            return Err(Err::new(
                "UNKNOWN_QUERY",
                format!(
                    "col {}: no query '{other}'{}; queries: {}",
                    c.at + 1,
                    names::hint(other, QUERIES),
                    QUERIES[..19].join(" ")
                ),
            ))
        }
    }
    Ok(())
}

fn supporters(cx: &mut Cx, i: usize) -> Vec<String> {
    let ing = Arc::clone(&cx.ing);
    cx.statics()
        .1
        .body(i)
        .map(|s| {
            s.supporters
                .iter()
                .map(|&j| ing.world.bodies[j].name.clone())
                .collect()
        })
        .unwrap_or_default()
}

/// A point for line of sight: body COM, camera position, or a character's eye height
/// (estimated as 93 % of standing height above the root). Second value: is it a body.
fn point_of(cx: &Cx, name: &str) -> R<(V3, bool)> {
    let ing = &cx.ing;
    if let Some(i) = ing.body_index(name) {
        return Ok((crate::world::world_com(&ing.world.bodies[i]), true));
    }
    if let Some(cam) = ing.info.cameras.iter().find(|c| c.0 == name) {
        return Ok((cam.1.translation, false));
    }
    if let Some(ci) = ing.char_info(name) {
        if let Some(k) = ci.built {
            let ch = &ing.world.characters[k];
            let root: Pose = ch.root_rest;
            return Ok((root.translation + up(ing) * 0.93 * ch.height, false));
        }
    }
    Err(unknown_name(ing, name))
}

fn stable(cx: &mut Cx, c: &Call, out: &mut Out) -> R<()> {
    check_keys(c, &["seeds"])?;
    let q = c.text();
    let ing = Arc::clone(&cx.ing);
    let w = &ing.world;
    let names_pos: Vec<String> = c
        .positional()
        .iter()
        .filter_map(|a| a.val.as_name().map(str::to_string))
        .collect();
    let sim = names_pos.iter().any(|s| s == "sim") || c.kw("seeds").is_some();
    let target = names_pos.iter().find(|s| *s != "sim").cloned();
    let only = match &target {
        Some(t) => Some(body(&ing, t)?),
        None => None,
    };
    let ndyn = w
        .bodies
        .iter()
        .filter(|b| b.kind == BodyKind::Dynamic)
        .count();
    if !sim {
        let fs: Vec<Finding> = cx
            .statics()
            .0
            .iter()
            .filter(|f| only.is_none_or(|i| f.subject == w.bodies[i].name))
            .cloned()
            .collect();
        for f in &fs {
            out.finding(f);
        }
        let nf = count_sev(&fs, Severity::Fail);
        let nw = count_sev(&fs, Severity::Warn);
        let line = match only {
            Some(i) => {
                let b = &w.bodies[i];
                if b.kind != BodyKind::Dynamic {
                    format!(
                        "{q} {} body: does not move",
                        super::common::kind_word(b.kind)
                    )
                } else {
                    let st = cx.statics().1.body(i).cloned();
                    match st {
                        Some(s) if nf == 0 => match (s.margin, s.tip_angle) {
                            (Some(m), Some(t)) => format!(
                                "{q} rests on {}: margin {} cm, tips after {}°{}",
                                s.supporters
                                    .iter()
                                    .map(|&j| w.bodies[j].name.as_str())
                                    .collect::<Vec<_>>()
                                    .join(", "),
                                n(m * 100.0, 1),
                                n(t.to_degrees(), 1),
                                tag(&s.how)
                            ),
                            _ => format!("{q} {nw} WARN"),
                        },
                        _ => format!("{q} not stable: {nf} FAIL, {nw} WARN"),
                    }
                }
            }
            None if nf + nw == 0 => format!("{q} all {ndyn} dynamic bodies at rest (static check)"),
            None => format!("{q} {nf} FAIL, {nw} WARN over {ndyn} dynamic bodies (static check)"),
        };
        out.answer(Answer::one(
            line,
            json!({"query": q, "mode": "static", "fails": nf, "warns": nw, "dynamic": ndyn}),
        ));
        return Ok(());
    }
    let seeds = arg_num(c, "seeds", Some(64.0))?.unwrap_or(64.0);
    if !((1.0..=4096.0).contains(&seeds) && seeds.fract() == 0.0) {
        return Err(Err::new(
            "BAD_ARG",
            format!("{q}: seeds must be a whole number in 1..4096"),
        ));
    }
    let mut opts = StableOptions::for_world(w);
    opts.settle.seed = cx.seed;
    opts.ensemble.seed = cx.seed;
    opts.ensemble.n = seeds as usize;
    let r = stable_with(w, &opts).map_err(Err::from)?;
    cx.statics();
    let Some((_, a)) = cx.statics.as_ref() else {
        return Err(Err::new("NO_DATA", "static analysis unavailable"));
    };
    let mut fs: Vec<Finding> = r
        .report
        .findings
        .iter()
        .filter(|f| only.is_none_or(|i| f.subject == w.bodies[i].name))
        .cloned()
        .collect();
    for f in &mut fs {
        sim_fix(&ing, a, f);
        out.finding(f);
    }
    let rests = r
        .ensemble
        .bodies
        .iter()
        .filter(|b| only.is_none_or(|i| b.name == w.bodies[i].name))
        .filter(|b| b.majority == Verdict::Rests && !b.mixed)
        .count();
    let total = r
        .ensemble
        .bodies
        .iter()
        .filter(|b| only.is_none_or(|i| b.name == w.bodies[i].name))
        .count();
    out.answer(Answer::one(
        format!(
            "{q} {rests}/{total} dynamic bodies rest in all {} seeds [simulated]",
            r.ensemble.n
        ),
        json!({"query": q, "mode": "simulated", "seeds": r.ensemble.n, "rest": rests, "total": total,
               "how": how_json(&r.ensemble.how)}),
    ));
    Ok(())
}

fn settle(cx: &mut Cx, c: &Call, out: &mut Out) -> R<()> {
    check_keys(c, &["seeds", "t"])?;
    let q = c.text();
    let ing = Arc::clone(&cx.ing);
    let w = &ing.world;
    cx.statics();
    let Some((_, a)) = cx.statics.as_ref() else {
        return Err(Err::new("NO_DATA", "static analysis unavailable"));
    };
    let tmax = arg_num(c, "t", Some(10.0))?.unwrap_or(10.0);
    if let Some(seeds) = arg_num(c, "seeds", None)? {
        if !((1.0..=4096.0).contains(&seeds) && seeds.fract() == 0.0) {
            return Err(Err::new(
                "BAD_ARG",
                format!("{q}: seeds must be a whole number in 1..4096"),
            ));
        }
        let mut eo = EnsembleOptions {
            n: seeds as usize,
            seed: cx.seed,
            ..EnsembleOptions::default()
        };
        eo.settle.max_time = tmax.min(eo.settle.max_time.max(tmax));
        let r = sim::ensemble(w, &eo).map_err(Err::from)?;
        let mut lines = Vec::new();
        let mut all_rest = 0usize;
        for b in &r.bodies {
            if b.majority == Verdict::Rests && !b.mixed {
                all_rest += 1;
                continue;
            }
            let split: Vec<String> = Verdict::ALL
                .iter()
                .filter(|v| b.count(**v) > 0)
                .map(|v| format!("{} {}/{}", v.tag(), b.count(*v), r.n))
                .collect();
            lines.push(format!(
                "{}: {}, mean move {} m [simulated]",
                b.name,
                split.join(", "),
                n(b.mean_disp, 3)
            ));
            let fix = match super::common::support_target(
                &ing,
                a,
                ing.body_index(&b.name).unwrap_or(0),
            ) {
                Some(t) => format!("world place {} on({t})", b.name),
                None => format!("ask stable({})", b.name),
            };
            out.finding(&Finding {
                code: b.majority.code().unwrap_or("SIM_CHAOTIC").into(),
                severity: if b.majority == Verdict::Rests {
                    Severity::Warn
                } else {
                    b.majority.severity()
                },
                subject: b.name.clone(),
                frames: None,
                value: b.prob(b.majority),
                limit: 0.0,
                unit: "p",
                message: format!(
                    "{} in {}/{} seeds",
                    b.majority.tag(),
                    b.count(b.majority),
                    r.n
                ),
                fix: Some(fix),
                how: r.how.clone(),
            });
        }
        let mut all = vec![format!(
            "{q} {all_rest}/{} dynamic bodies rest in all {} seeds [simulated]",
            r.bodies.len(),
            r.n
        )];
        all.extend(lines);
        let js: Vec<Value> = r
            .bodies
            .iter()
            .map(|b| json!({"body": b.name, "counts": b.counts, "majority": b.majority.tag(), "mixed": b.mixed, "mean_disp_m": b.mean_disp}))
            .collect();
        push(out, &q, all, json!({"bodies": js, "how": how_json(&r.how)}));
        return Ok(());
    }
    let opts = SettleOptions {
        seed: cx.seed,
        max_time: tmax,
        ..SettleOptions::default()
    };
    let r = sim::settle(w, &opts).map_err(Err::from)?;
    let mut lines = Vec::new();
    for b in &r.bodies {
        if b.verdict != Verdict::Rests {
            lines.push(format!(
                "{} {} (moved {} m, tilt {}°{}) [simulated]",
                b.name,
                b.verdict.tag(),
                n(b.disp, 3),
                n(b.tilt.to_degrees(), 1),
                b.onset_frame
                    .map_or(String::new(), |f| format!(", from f{f}"))
            ));
        }
    }
    let mut fs = r.report().findings;
    for f in &mut fs {
        sim_fix(&ing, a, f);
        out.finding(f);
    }
    let rest = r
        .bodies
        .iter()
        .filter(|b| b.verdict == Verdict::Rests)
        .count();
    let mut all = vec![format!(
        "{q} {rest}/{} dynamic bodies rest after {} s [simulated]",
        r.bodies.len(),
        n(r.t_end, 2)
    )];
    all.extend(lines);
    let js: Vec<Value> = r
        .bodies
        .iter()
        .map(|b| json!({"body": b.name, "verdict": b.verdict.tag(), "disp_m": b.disp, "final_m": v3j(b.final_pose.translation)}))
        .collect();
    push(out, &q, all, json!({"bodies": js, "how": how_json(&r.how)}));
    Ok(())
}
