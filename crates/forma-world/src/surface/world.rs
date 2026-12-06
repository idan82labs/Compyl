//! The `world` tool: open, show, set, place, check.

use std::path::Path;

use serde_json::{json, Value};

use super::common::{
    body, char_json, char_line, count_sev, full_header, kind_word, mass_how, put_err, qname,
    relation, relation_text, static_findings, unknown_name, Err, R,
};
use super::names;
use super::parse::{parse_ask, parse_world, Assign, Call, Val, WorldCmd};
use super::reply::{n, sig, tag, v3, v3j, Answer, Out};
use super::session::{kind_from, pose_rec, PlacementRec, PushRec, Session, WriteBack};
use crate::ingest::{parse_role, role_name, Ingested, Source};
use crate::math::{up_of, V3};
use crate::relations::{self, Relation};
use crate::types::{BodyKind, ColliderShape, Finding, Provenance, Severity};
use crate::world::materials;

pub fn run(s: &mut Session, text: &str) -> Out {
    if let Some(p) = text.trim_start().strip_prefix("assemble ") {
        return crate::assembly::surface::world_assemble(&s.dir, p, s.state.revision);
    }
    let mut out = Out::new("world");
    // CONTRACT CHANGE (model): `world edit <edits>` changes a model (.fp) program in place.
    if let Some(edits) = text.trim_start().strip_prefix("edit") {
        if edits.starts_with(char::is_whitespace) || edits.is_empty() {
            crate::model::surface::world_edit(s, edits.trim(), &mut out);
            out.header = format!("WORLD r{}", s.state.revision);
            return out;
        }
    }
    let cmds = match parse_world(text) {
        Ok(c) => c,
        Err(e) => {
            // CONTRACT CHANGE (lang): a text the old grammar rejects may be a lang patch
            // that maps onto these forms (`put x on y`, `set x mass=2kg`, `rule …`).
            // CONTRACT CHANGE (lang): mechanism statements in lang build the session's
            // assembly (the same file `world assemble` keeps), then report as it does.
            let cur = std::fs::read_to_string(s.dir.join(crate::assembly::surface::SIDE_FILE)).ok();
            match crate::lang::compat::session_assembly(text, cur.as_deref()) {
                Some(Ok(asm)) => {
                    let f = s.dir.join("lang_assembly.asm");
                    if std::fs::write(&f, asm).is_ok() {
                        let p = f.to_string_lossy().to_string();
                        return crate::assembly::surface::world_assemble(
                            &s.dir,
                            &p,
                            s.state.revision,
                        );
                    }
                }
                Some(Err(lines)) => {
                    out.header = format!("WORLD r{}", s.state.revision);
                    put_err(&mut out, Err::new("LANG", lines.join(" | ")));
                    return out;
                }
                None => {}
            }
            match crate::lang::compat::session_text(text) {
                Some(Ok(old)) if parse_world(&old).is_ok() => return run(s, &old),
                Some(Err(m)) => {
                    out.header = format!("WORLD r{}", s.state.revision);
                    put_err(&mut out, Err::new("NOT_AVAILABLE", m));
                    return out;
                }
                _ => {}
            }
            out.header = format!("WORLD r{}", s.state.revision);
            put_err(&mut out, Err::parse("world", text, &e));
            return out;
        }
    };
    let mut full = false;
    for c in cmds {
        let r = match &c {
            WorldCmd::Open { path, .. } => {
                full = true;
                open(s, path, &mut out)
            }
            WorldCmd::Show { name, .. } => {
                full |= name.is_none();
                show(s, name.as_deref(), &mut out)
            }
            WorldCmd::Set(a) => set(s, a, &mut out),
            WorldCmd::Place { body, rels, .. } => place(s, body, rels, &mut out),
            WorldCmd::Check => check(s, &mut out),
        };
        if let Err(e) = r {
            put_err(&mut out, e);
            break;
        }
    }
    let rev = s.state.revision;
    out.header = format!("WORLD r{rev}");
    if s.state.source.is_some() {
        let file = s
            .state
            .source
            .as_ref()
            .map(|x| x.name.clone())
            .unwrap_or_default();
        let seed = s.seed();
        if let Ok(ing) = s.ingested() {
            let (h, j) = full_header(&ing, rev, &file, seed);
            if full {
                out.header = h;
                out.sub = ing.chars.iter().map(char_line).collect();
            }
            out.header_json = j;
        }
    }
    out
}

fn ingested(s: &mut Session) -> R<std::sync::Arc<Ingested>> {
    s.ingested().map_err(Err::from)
}

fn open(s: &mut Session, path: &str, out: &mut Out) -> R<()> {
    s.open_source(Path::new(path)).map_err(|e| {
        let mut x = Err::from(e);
        x.code = "OPEN_FAILED".into();
        x
    })?;
    let ing = ingested(s)?;
    // CONTRACT CHANGE (model): a model's parts are one rigid assembly, not loose bodies;
    // its checks are `ask critique`, so the loose-body static findings are not shown.
    if crate::model::surface::is_model(s) {
        crate::model::surface::opened(s);
        return Ok(());
    }
    for f in &ing.report.findings {
        out.finding(f);
    }
    let (fs, _) = static_findings(&ing, None);
    for f in &fs {
        out.finding(f);
    }
    Ok(())
}

fn dims(ing: &Ingested, i: usize) -> V3 {
    crate::world::world_aabb(&ing.world.bodies[i]).map_or(V3::ZERO, |(lo, hi)| hi - lo)
}

fn collider_word(c: &ColliderShape) -> String {
    match c {
        ColliderShape::Box { .. } => "box".into(),
        ColliderShape::Sphere { .. } => "sphere".into(),
        ColliderShape::Capsule { .. } => "capsule".into(),
        ColliderShape::Convex { points } => format!("convex({} pts)", points.len()),
        ColliderShape::TriMesh => "trimesh".into(),
        ColliderShape::Compound(v) => format!("compound({})", v.len()),
    }
}

fn body_line(ing: &Ingested, i: usize) -> (String, Value) {
    let b = &ing.world.bodies[i];
    let d = dims(ing, i);
    let com = crate::world::world_com(b);
    let mh = mass_how(ing, i);
    // A static body never moves: its mass does not enter any answer.
    let mass = if b.kind == BodyKind::Static {
        String::new()
    } else {
        format!(" {} kg{}", sig(b.mass.mass), tag(&mh))
    };
    (
        format!(
            "{} {} {}{} {}×{}×{} m com {}",
            b.name,
            kind_word(b.kind),
            b.material.name,
            mass,
            n(d.x, 3),
            n(d.y, 3),
            n(d.z, 3),
            v3(com)
        ),
        json!({
            "name": b.name, "role": kind_word(b.kind), "role_source": ing.bodies[i].role.tag(),
            "material": b.material.name, "mass_kg": b.mass.mass,
            "mass_how": super::reply::how_json(&mh), "size_m": v3j(d), "com_m": v3j(com),
        }),
    )
}

fn show(s: &mut Session, name: Option<&str>, out: &mut Out) -> R<()> {
    let ing = ingested(s)?;
    let Some(name) = name.filter(|x| *x != "all") else {
        let mut lines = Vec::new();
        let mut js = Vec::new();
        for i in 0..ing.world.bodies.len() {
            let (l, j) = body_line(&ing, i);
            lines.push(l);
            js.push(j);
        }
        for c in &ing.info.cameras {
            lines.push(format!("{} camera at {}", c.0, v3(c.1.translation)));
        }
        out.answer(Answer {
            lines,
            json: json!({"bodies": js, "characters": ing.chars.iter().map(char_json).collect::<Vec<_>>()}),
            more: Some("world show all".into()),
        });
        return Ok(());
    };
    if let Some(i) = ing.body_index(name) {
        let b = &ing.world.bodies[i];
        let info = &ing.bodies[i];
        let mh = mass_how(&ing, i);
        let d = dims(&ing, i);
        let (_, a) = static_findings(&ing, Some(i));
        let on: Vec<String> = a
            .body(i)
            .map(|s| {
                s.supporters
                    .iter()
                    .map(|&j| ing.world.bodies[j].name.clone())
                    .collect()
            })
            .unwrap_or_default();
        let placed = s.state.placements.iter().find(|p| p.body == name);
        let mut lines = vec![
            format!(
                "{}: {} ({}: {}) · {} ({}) {} kg/m³ μ {} e {}{}",
                b.name,
                kind_word(b.kind),
                info.role.tag(),
                info.role_rule,
                b.material.name,
                if info.material == Source::Override {
                    "set"
                } else {
                    "table"
                },
                n(b.material.density, 1),
                n(b.material.friction, 3),
                n(b.material.restitution, 3),
                tag(&b.material.how)
            ),
            format!(
                "mass {} kg{} ({}) · volume {} m³{} · com {}{}",
                sig(b.mass.mass),
                tag(&mh),
                info.mass.tag(),
                sig(b.mass.volume),
                match &info.mesh_issue {
                    Some(m) =>
                        format!(" [estimated: {}]", m.to_ascii_lowercase().replace('_', " ")),
                    None => " (watertight)".into(),
                },
                v3(crate::world::world_com(b)),
                tag(&b.mass.how)
            ),
            format!(
                "size {}×{}×{} m (world box) · collider {} · {}",
                n(d.x, 3),
                n(d.y, 3),
                n(d.z, 3),
                collider_word(&b.collider),
                if on.is_empty() {
                    if b.kind == BodyKind::Dynamic {
                        "no support".to_string()
                    } else {
                        "fixed".to_string()
                    }
                } else {
                    format!("rests on {}", on.join(", "))
                }
            ),
        ];
        if let Some(p) = placed {
            lines.push(format!(
                "placed r{}: {} ({})",
                p.revision,
                p.relations.join(" "),
                if p.written == "blend" {
                    "written to working copy"
                } else {
                    "session only"
                }
            ));
        }
        let (_, j) = body_line(&ing, i);
        out.answer(Answer {
            lines,
            json: j,
            more: None,
        });
        return Ok(());
    }
    if let Some(c) = ing.char_info(name) {
        out.answer(Answer::one(
            format!(
                "{} · skins {}",
                char_line(c),
                if c.skins.is_empty() {
                    "none".to_string()
                } else {
                    c.skins.join(", ")
                }
            ),
            char_json(c),
        ));
        return Ok(());
    }
    if let Some(c) = ing.info.cameras.iter().find(|c| c.0 == name) {
        out.answer(Answer::one(
            format!("{} camera at {}", c.0, v3(c.1.translation)),
            json!({"camera": c.0, "at_m": v3j(c.1.translation)}),
        ));
        return Ok(());
    }
    Err(unknown_name(&ing, name))
}

const BODY_FIELDS: [&str; 5] = ["mass", "material", "role", "friction", "restitution"];

fn want_num(a: &Assign, what: &str, ok: impl Fn(f64) -> bool) -> R<f64> {
    match &a.val {
        Val::Num(x) if x.is_finite() && ok(*x) => Ok(*x),
        v => Err(Err::new(
            "BAD_VALUE",
            format!(
                "col {}: {} must be {what}, got {}",
                a.at + 1,
                a.key,
                v.text()
            ),
        )),
    }
}

fn is_auto(a: &Assign) -> bool {
    matches!(&a.val, Val::Name(s) if s == "auto")
}

fn set(s: &mut Session, assigns: &[Assign], out: &mut Out) -> R<()> {
    let ing = ingested(s)?;
    let mut lines = Vec::new();
    let mut js = Vec::new();
    for a in assigns {
        let key = a.key.as_str();
        let line = match key {
            "gravity" | "g" => {
                let old = ing.world.rules.gravity;
                let g = if is_auto(a) {
                    None
                } else {
                    Some(match &a.val {
                        Val::Num(m) if m.is_finite() && *m >= 0.0 => -up_of(old) * *m,
                        Val::Tuple(v) if v.len() == 3 && v.iter().all(|x| x.is_finite()) => {
                            V3::new(v[0], v[1], v[2])
                        }
                        v => {
                            return Err(Err::new(
                                "BAD_VALUE",
                                format!(
                                    "col {}: gravity is a magnitude in m/s² (gravity=1.62) or a vector (gravity=(0,0,-3.7)), got {}",
                                    a.at + 1,
                                    v.text()
                                ),
                            ))
                        }
                    })
                };
                s.state.gravity = g.map(|v| [v.x, v.y, v.z]);
                format!(
                    "gravity={} m/s² (was {})",
                    g.map_or("auto".to_string(), |v| super::reply::v3c(v, 3)),
                    super::reply::v3c(old, 3)
                )
            }
            "fps" => {
                if is_auto(a) {
                    s.state.fps = None;
                    "fps=auto".to_string()
                } else {
                    let f = want_num(a, "a positive number", |x| x > 0.0)?;
                    s.state.fps = Some(f);
                    format!("fps={} (was {})", n(f, 3), n(ing.info.fps, 3))
                }
            }
            "seed" => {
                let x = want_num(a, "a whole number ≥ 0", |x| x >= 0.0 && x.fract() == 0.0)?;
                let old = s.state.seed;
                s.state.seed = x as u64;
                format!("seed={} (was {old})", x as u64)
            }
            _ => set_target(s, &ing, a)?,
        };
        js.push(json!({"key": a.key, "value": a.val.text()}));
        lines.push(format!("set {line}"));
    }
    s.bump();
    out.answer(Answer {
        lines,
        json: json!({"set": js}),
        more: None,
    });
    let ing = ingested(s)?;
    for f in ing
        .report
        .findings
        .iter()
        .filter(|f| f.code == "OVERRIDE_UNKNOWN")
    {
        out.finding(f);
    }
    let (fs, _) = static_findings(&ing, None);
    for f in &fs {
        out.finding(f);
    }
    Ok(())
}

fn set_target(s: &mut Session, ing: &Ingested, a: &Assign) -> R<String> {
    let key = a.key.as_str();
    // Character bone pins: `<armature>.bone.<Role>=<bone>`.
    if let Some(pos) = key.find(".bone.") {
        let (who, role_s) = (&key[..pos], &key[pos + 6..]);
        if ing.char_info(who).is_none() {
            return Err(Err::new(
                "UNKNOWN_NAME",
                format!(
                    "col {}: no armature named '{who}'{}",
                    a.at + 1,
                    names::hint(who, ing.chars.iter().map(|c| c.name.as_str()))
                ),
            ));
        }
        let role = parse_role(role_s).ok_or_else(|| {
            let all: Vec<String> = crate::ingest::ALL_ROLES
                .iter()
                .map(|r| role_name(*r))
                .collect();
            Err::new(
                "BAD_VALUE",
                format!(
                    "col {}: unknown role '{role_s}'{}",
                    a.at + 1,
                    names::hint(role_s, all.iter().map(String::as_str))
                ),
            )
        })?;
        let e = s.state.chars.entry(who.to_string()).or_default();
        if is_auto(a) {
            e.bones.remove(&role_name(role));
            return Ok(format!("{who}.bone.{}=auto", role_name(role)));
        }
        let bone = a.val.as_name().ok_or_else(|| {
            Err::new(
                "BAD_VALUE",
                format!("col {}: a bone name is expected", a.at + 1),
            )
        })?;
        e.bones.insert(role_name(role), bone.to_string());
        return Ok(format!("{who}.bone.{}={bone}", role_name(role)));
    }
    let Some((who, field)) = key.rsplit_once('.') else {
        return Err(Err::new(
            "UNKNOWN_SETTING",
            format!(
                "col {}: unknown setting '{key}'{}; settings: gravity fps seed <body>.mass|material|role|friction|restitution <armature>.mass|bone.<Role>",
                a.at + 1,
                names::hint(key, ["gravity", "fps", "seed"])
            ),
        ));
    };
    if let Some(c) = ing.char_info(who) {
        if field != "mass" {
            return Err(Err::new(
                "UNKNOWN_SETTING",
                format!("col {}: characters take .mass or .bone.<Role>", a.at + 1),
            ));
        }
        let e = s.state.chars.entry(who.to_string()).or_default();
        if is_auto(a) {
            e.mass = None;
            return Ok(format!("{who}.mass=auto"));
        }
        let m = want_num(a, "a mass in kg > 0", |x| x > 0.0)?;
        e.mass = Some(m);
        return Ok(format!(
            "{who}.mass={} kg (was {} kg{})",
            n(m, 3),
            sig(c.mass),
            tag(&c.mass_how)
        ));
    }
    let i = body(ing, who).map_err(|mut e| {
        if let Some(l) = e.lines.first_mut() {
            *l = format!("col {}: {l}", a.at + 1);
        }
        e
    })?;
    if !BODY_FIELDS.contains(&field) {
        return Err(Err::new(
            "UNKNOWN_SETTING",
            format!(
                "col {}: '{field}' is not a body setting{}; use mass material role friction restitution",
                a.at + 1,
                names::hint(field, BODY_FIELDS)
            ),
        ));
    }
    let b = &ing.world.bodies[i];
    let e = s.state.bodies.entry(b.name.clone()).or_default();
    let auto = is_auto(a);
    let text = match field {
        "mass" => {
            let old = format!("{} kg{}", sig(b.mass.mass), tag(&mass_how(ing, i)));
            e.mass = if auto {
                None
            } else {
                Some(want_num(a, "a mass in kg > 0", |x| x > 0.0)?)
            };
            format!(
                "{who}.mass={} (was {old})",
                e.mass.map_or("auto".into(), |m| format!("{} kg", n(m, 4)))
            )
        }
        "material" => {
            let old = b.material.name.clone();
            if auto {
                e.material = None;
            } else {
                let m = a.val.as_name().unwrap_or_default().to_string();
                let found = materials::find(&m).ok_or_else(|| {
                    Err::new(
                        "BAD_VALUE",
                        format!(
                            "col {}: unknown material '{m}'{} (ask materials() lists them)",
                            a.at + 1,
                            names::hint(&m, materials::names())
                        ),
                    )
                })?;
                e.material = Some(found.name);
            }
            format!(
                "{who}.material={} (was {old})",
                e.material.clone().unwrap_or_else(|| "auto".into())
            )
        }
        "role" => {
            let old = kind_word(b.kind);
            if auto {
                e.role = None;
            } else {
                let r = a.val.as_name().and_then(kind_from).ok_or_else(|| {
                    Err::new(
                        "BAD_VALUE",
                        format!(
                            "col {}: role is static, dynamic or kinematic, got {}",
                            a.at + 1,
                            a.val.text()
                        ),
                    )
                })?;
                e.role = Some(kind_word(r).into());
            }
            format!(
                "{who}.role={} (was {old})",
                e.role.clone().unwrap_or_else(|| "auto".into())
            )
        }
        "friction" => {
            let old = n(b.material.friction, 3);
            e.friction = if auto {
                None
            } else {
                Some(want_num(a, "a friction coefficient ≥ 0", |x| x >= 0.0)?)
            };
            format!(
                "{who}.friction={} (was {old})",
                e.friction.map_or("auto".into(), |x| n(x, 3))
            )
        }
        _ => {
            let old = n(b.material.restitution, 3);
            e.restitution = if auto {
                None
            } else {
                Some(want_num(a, "a restitution in 0..1", |x| {
                    (0.0..=1.0).contains(&x)
                })?)
            };
            format!(
                "{who}.restitution={} (was {old})",
                e.restitution.map_or("auto".into(), |x| n(x, 3))
            )
        }
    };
    if *e == super::session::BodyOvRec::default() {
        s.state.bodies.remove(&b.name);
    }
    Ok(text)
}

fn place(s: &mut Session, name: &str, calls: &[Call], out: &mut Out) -> R<()> {
    let ing = ingested(s)?;
    let i = body(&ing, name)?;
    let bname = ing.world.bodies[i].name.clone();
    let mut rels: Vec<Relation> = Vec::new();
    for c in calls {
        let r = relation(&ing, c)?;
        if r.target() == bname {
            return Err(Err::new(
                "BAD_ARG",
                format!("col {}: {} relates {bname} to itself", c.at + 1, c.name),
            ));
        }
        rels.push(r);
    }
    let rel_text: Vec<String> = rels.iter().map(relation_text).collect();
    let seed = s.seed();
    let placement = match relations::place(&ing.world, &bname, &rels, seed) {
        Ok(p) => p,
        Err(e) => {
            let msg = e.to_string();
            let reason = msg
                .split_once(": ")
                .map_or(msg.as_str(), |x| x.1)
                .to_string();
            let fix = rels
                .iter()
                .find(|r| r.is_hard())
                .map_or("ask affordances()".to_string(), |r| {
                    format!("ask fits({}, {})", qname(&bname), qname(r.target()))
                });
            return Err(Err {
                code: "PLACE_REFUSED".into(),
                lines: vec![format!("{bname} {}: {reason} -> {fix}", rel_text.join(" "))],
                json: json!({"body": bname, "relations": rel_text, "reason": reason, "fix": fix}),
            });
        }
    };
    let info = &ing.bodies[i];
    let obj_pose = info.object_pose(&placement.pose);
    s.state.placements.retain(|p| p.body != bname);
    s.bump();
    let rev = s.state.revision;
    let wb = s.write_pose(&info.object, obj_pose);
    let mut written_id = None;
    let (written, wline) = match wb {
        Ok(WriteBack::Written {
            push_id,
            pos_err,
            rot_err,
        }) => {
            if pos_err > 1e-3 || rot_err > 1e-3 {
                out.finding(&Finding {
                    code: "PLACE_WRITE_DRIFT".into(),
                    severity: Severity::Warn,
                    subject: bname.clone(),
                    frames: None,
                    value: pos_err * 1000.0,
                    limit: 1.0,
                    unit: "mm",
                    message: format!(
                        "re-pulled pose differs by {} mm / {}°",
                        n(pos_err * 1000.0, 2),
                        n(rot_err.to_degrees(), 3)
                    ),
                    fix: None,
                    how: Provenance::Exact,
                });
            }
            if !push_id.is_empty() {
                written_id = Some(push_id.clone());
                s.record_push(PushRec {
                    id: push_id.clone(),
                    tool: "world".into(),
                    what: format!("place {bname} {}", rel_text.join(" ")),
                    revision: rev,
                    parts: vec![("undo".into(), push_id.clone())],
                    ..Default::default()
                });
            }
            (
                "blend",
                format!(
                    "written to the working copy ({push_id}, re-pulled Δ {} mm)",
                    n(pos_err * 1000.0, 2)
                ),
            )
        }
        Ok(WriteBack::SessionOnly(why)) => ("session", format!("kept in the session only: {why}")),
        Err(e) => {
            out.finding(&Finding {
                code: "PLACE_NOT_WRITTEN".into(),
                severity: Severity::Warn,
                subject: bname.clone(),
                frames: None,
                value: 0.0,
                limit: 0.0,
                unit: "",
                message: format!("kept in the session; writing to the working copy failed: {e}"),
                fix: None,
                how: Provenance::Exact,
            });
            ("session", "kept in the session only".to_string())
        }
    };
    s.state.placements.push(PlacementRec {
        body: bname.clone(),
        relations: rel_text.clone(),
        object_pose: pose_rec(&obj_pose),
        revision: rev,
        seed,
        written: written.into(),
        push_id: written_id,
    });
    s.invalidate();
    let ing = ingested(s)?;
    let held = placement
        .report
        .findings
        .iter()
        .filter(|f| f.severity == Severity::Pass)
        .count();
    for f in &placement.report.findings {
        if f.severity == Severity::Warn {
            let mut f = f.clone();
            f.code = format!("{}_UNMET", f.code);
            out.finding(&f);
        }
    }
    let (fs, a) = static_findings(&ing, None);
    for f in &fs {
        out.finding(f);
    }
    let j = ing.body_index(&bname).unwrap_or(i);
    let b = &ing.world.bodies[j];
    let com = crate::world::world_com(b);
    let fr = crate::oracle::Frame::of(&ing.world);
    let yaw = relations::yaw_of(&fr, &b.rest).to_degrees();
    let on: Vec<String> = a
        .body(j)
        .map(|s| {
            s.supporters
                .iter()
                .map(|&k| ing.world.bodies[k].name.clone())
                .collect()
        })
        .unwrap_or_default();
    out.answer(Answer {
        lines: vec![
            format!(
                "placed {bname} com {} yaw {}°{}; {}/{} relations hold: {}",
                v3(com),
                n(yaw, 1),
                if on.is_empty() {
                    String::new()
                } else {
                    format!(" on {}", on.join(", "))
                },
                held,
                rels.len(),
                rel_text.join(" ")
            ),
            wline,
        ],
        json: json!({
            "body": bname, "com_m": v3j(com), "yaw_deg": yaw, "relations": rel_text,
            "held": held, "samples": placement.samples_tried, "written": written,
            "object_pose": pose_rec(&obj_pose),
        }),
        more: None,
    });
    Ok(())
}

fn check(s: &mut Session, out: &mut Out) -> R<()> {
    let ing = ingested(s)?;
    let mut nrel = 0usize;
    let mut fails = 0usize;
    let mut all: Vec<Finding> = Vec::new();
    for p in &s.state.placements {
        let Some(_) = ing.body_index(&p.body) else {
            continue;
        };
        let calls = match parse_ask(&p.relations.join(" ")) {
            Ok(c) => c,
            Err(_) => continue,
        };
        let mut rels = Vec::new();
        for c in &calls {
            if let Ok(r) = relation(&ing, c) {
                rels.push(r);
            }
        }
        nrel += rels.len();
        let rep = relations::check(&ing.world, &p.body, &rels).map_err(Err::from)?;
        for f in rep.findings {
            if f.severity == Severity::Fail {
                fails += 1;
                let mut f = f.clone();
                f.fix = Some(format!(
                    "world place {} {}",
                    qname(&p.body),
                    p.relations.join(" ")
                ));
                all.push(f);
            }
        }
    }
    let (fs, _) = static_findings(&ing, None);
    all.extend(fs);
    for f in &all {
        out.finding(f);
    }
    let ndyn = ing
        .world
        .bodies
        .iter()
        .filter(|b| b.kind == BodyKind::Dynamic)
        .count();
    let nf = count_sev(&all, Severity::Fail);
    let nw = count_sev(&all, Severity::Warn);
    let line = if nf + nw == 0 {
        format!("check clean: {nrel} placed relations hold, {ndyn} dynamic bodies at rest")
    } else {
        format!(
            "check: {nf} FAIL, {nw} WARN ({}/{nrel} placed relations hold, {ndyn} dynamic bodies)",
            nrel - fails
        )
    };
    out.answer(Answer::one(
        line,
        json!({"relations": nrel, "relations_failed": fails, "dynamic": ndyn, "fails": nf, "warns": nw}),
    ));
    Ok(())
}
