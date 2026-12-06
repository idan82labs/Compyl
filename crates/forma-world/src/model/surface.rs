//! The agent-facing verbs for model sessions (a `.fp` program opened with `world open`):
//! `world edit …`, `ask look …`, `ask critique`, and `shot` (preview / final).

use std::sync::Arc;

use forma_core::math::Vec3;
use serde_json::json;

use super::{critics, evaluate, look, preview, studio, EvalInfo, Model};
use crate::surface::reply::{Answer, Out};
use crate::surface::session::{Session, WORK_SCRIPT};

/// The program before the last `world edit`, kept for `look delta` in a new process.
const BEFORE_SCRIPT: &str = "work.before.fp";

/// Whether the session holds a kernel program.
pub fn is_model(s: &Session) -> bool {
    s.state.source.as_ref().is_some_and(|x| x.kind == "script")
}

fn file(s: &Session) -> String {
    s.state
        .source
        .as_ref()
        .map(|x| x.name.clone())
        .unwrap_or_default()
}

fn gravity(s: &mut Session) -> Vec3 {
    match s.ingested() {
        Ok(i) => {
            let g = i.world.rules.gravity;
            Vec3::new(g.x, g.y, g.z)
        }
        Err(_) => Vec3::new(0.0, 0.0, -9.80665),
    }
}

fn load(s: &mut Session, keep_before: bool, g: Vec3) -> Result<(Arc<Model>, EvalInfo), String> {
    if !is_model(s) {
        return Err("this session holds no model; open one with: world open <file.fp>".into());
    }
    let src = std::fs::read_to_string(s.dir.join(WORK_SCRIPT))
        .map_err(|e| format!("reading the program: {e}"))?;
    evaluate(&s.dir, &src, g, keep_before)
}

/// A program was (re)opened: an earlier `world edit`'s before-version no longer applies.
pub fn opened(s: &Session) {
    let _ = std::fs::remove_file(s.dir.join(BEFORE_SCRIPT));
}

/// One-minute load average, for timings.
pub fn load_avg() -> f64 {
    std::fs::read_to_string("/proc/loadavg")
        .ok()
        .and_then(|t| t.split_whitespace().next().and_then(|x| x.parse().ok()))
        .unwrap_or(-1.0)
}

/// `world edit <edits>`: applies delta edits to the session's working program and
/// re-evaluates what changed.
pub fn world_edit(s: &mut Session, edits: &str, out: &mut Out) {
    if !is_model(s) {
        out.fail(
            "NOT_AVAILABLE",
            vec!["world edit changes a model program; open one with: world open <file.fp>".into()],
            json!({}),
        );
        return;
    }
    let path = s.dir.join(WORK_SCRIPT);
    let src = match std::fs::read_to_string(&path) {
        Ok(t) => t,
        Err(e) => {
            out.fail("IO", vec![format!("reading the program: {e}")], json!({}));
            return;
        }
    };
    // Evaluate the current text first so the edit is incremental in a warm process.
    let g = Vec3::new(0.0, 0.0, -9.80665);
    let _ = evaluate(&s.dir, &src, g, false);
    let (new_src, sum) = match forma_lang::edit::apply_edits(&src, edits) {
        Ok(x) => x,
        Err(e) => {
            out.fail("EDIT", vec![e], json!({}));
            return;
        }
    };
    match evaluate(&s.dir, &new_src, g, true) {
        Ok((m, info)) => {
            // The previous program stays on disk, so `look delta` works in a cold process too.
            let _ = std::fs::write(s.dir.join(BEFORE_SCRIPT), &src);
            if let Err(e) = std::fs::write(&path, &new_src) {
                out.fail("IO", vec![format!("writing the program: {e}")], json!({}));
                return;
            }
            s.bump();
            let mut line = format!(
                "edited: {} replaced, {} added, {} dropped; evaluated {} of {} statements ({}) in {} ms",
                list(&sum.replaced),
                list(&sum.appended),
                list(&sum.dropped),
                info.evaluated,
                info.statements,
                info.evaluated_names.join(" "),
                super::num(info.ms)
            );
            if !info.incremental {
                line.push_str(" (cold: whole program)");
            }
            if !info.removed.is_empty() {
                line.push_str(&format!("; removed parts {}", info.removed.join(" ")));
            }
            let mut lines = vec![line];
            lines.extend(m.warnings.iter().map(|w| format!("WARN {w}")));
            out.answer(Answer {
                lines,
                json: json!({"replaced": sum.replaced, "appended": sum.appended, "dropped": sum.dropped,
                             "evaluated": info.evaluated, "statements": info.statements,
                             "evaluated_names": info.evaluated_names, "ms": info.ms,
                             "incremental": info.incremental, "edit_chars": edits.chars().count(),
                             "program_chars": new_src.chars().count()}),
                more: Some("ask look".into()),
            });
        }
        Err(e) => out.fail(
            "SCRIPT",
            vec![e, "the program is unchanged".into()],
            json!({}),
        ),
    }
}

fn list(v: &[String]) -> String {
    if v.is_empty() {
        "-".into()
    } else {
        v.join(" ")
    }
}

/// `ask look …` and `ask critique` on a model session; `None` for other questions.
pub fn ask(s: &mut Session, text: &str) -> Option<(Out, bool)> {
    let t = text.trim();
    let word: String = t
        .chars()
        .take_while(|c| c.is_ascii_alphanumeric() || *c == '_')
        .collect();
    if word != "look" && word != "critique" {
        return None;
    }
    let mut out = Out::new("ask");
    out.header = format!("ASK r{}", s.state.revision);
    let g = if word == "critique" {
        gravity(s)
    } else {
        Vec3::new(0.0, 0.0, -9.80665)
    };
    let (m, _) = match load(s, false, g) {
        Ok(x) => x,
        Err(e) => {
            out.fail("SCRIPT", vec![e], json!({}));
            return Some((out, false));
        }
    };
    let args: Vec<&str> = t[word.len()..]
        .trim()
        .trim_start_matches('(')
        .trim_end_matches(')')
        .split(|c: char| c.is_whitespace() || c == ',')
        .filter(|x| !x.is_empty())
        .collect();
    let rev = s.state.revision;
    if word == "critique" {
        let fs = critics::run(&m);
        let fails = fs
            .iter()
            .filter(|f| f.severity == crate::types::Severity::Fail)
            .count();
        let warns = fs.len() - fails;
        for f in &fs {
            out.finding(f);
        }
        out.answer(Answer::one(
            format!(
                "critique: {fails} fail, {warns} warn over {} parts (G geometry, P physics)",
                m.parts.len()
            ),
            json!({"fail": fails, "warn": warns}),
        ));
        return Some((out, true));
    }
    let res: Result<(Vec<String>, serde_json::Value), String> = match args.first().copied() {
        None => Ok(look::sketch(&m, &file(s), rev)),
        Some("part") => match args.get(1) {
            Some(n) => m.part(n).map(|p| look::part_detail(&m, &p.mesh, n)).ok_or(format!("no part '{n}'; parts: {}", names(&m))),
            None => Err("look part <name>".into()),
        },
        Some("section") => {
            let mut part = None;
            let mut plane = None;
            for a in &args[1..] {
                if let Some((k, v)) = a.split_once('=') {
                    if let ("x" | "y" | "z", Ok(x)) = (k, v.parse::<f64>()) {
                        plane = Some((k.chars().next().unwrap_or('z'), x));
                    }
                } else {
                    part = Some(a.to_string());
                }
            }
            match plane {
                Some((ax, at)) => Ok(look::section_text(&m, part.as_deref(), ax, at)),
                None => Err("look section [part] z=<height> (or x= / y=)".into()),
            }
        }
        Some("dist") => match (args.get(1), args.get(2)) {
            (Some(a), Some(b)) => look::dist_text(&m, a, b),
            _ => Err("look dist <part> <part>".into()),
        },
        Some("image") | Some("delta") => {
            let view = args.get(1).copied().unwrap_or("hero");
            if preview::view_angles(view).is_none() {
                Err(format!("unknown view '{view}'; views: hero front right back left top low"))
            } else {
                let t0 = std::time::Instant::now();
                let delta = args[0] == "delta";
                let before = super::before(&s.dir).or_else(|| {
                    // Cold process: rebuild the previous program kept by `world edit`.
                    let src = std::fs::read_to_string(s.dir.join(BEFORE_SCRIPT)).ok()?;
                    evaluate(&s.dir.join(BEFORE_SCRIPT), &src, g, false).ok().map(|(b, _)| b)
                });
                let img = if delta {
                    match before {
                        Some(b) => Ok(preview::delta_sheet(&b, &m, view, 640, 480)),
                        None => Err("no earlier version: look delta compares with the program before the last world edit; use look image".to_string()),
                    }
                } else {
                    let mut im = preview::render(&m, view, 960, 720, None);
                    preview::label(&mut im, &m);
                    Ok(im)
                };
                img.and_then(|im| {
                    let p = s.dir.join("renders").join(format!("look_{}_r{rev}_{view}.png", if delta { "delta" } else { "image" }));
                    preview::write_png(&im, &p).map_err(|e| e.to_string())?;
                    let secs = t0.elapsed().as_secs_f64();
                    let la = load_avg();
                    out.images.push(p.to_string_lossy().to_string());
                    Ok((
                        vec![format!("{} {}x{} in {} s (load {}): {}", if delta { "delta sheet" } else { "preview" }, im.w, im.h, super::num(secs), super::num(la), p.display())],
                        json!({"png": p, "seconds": secs, "load": la, "renderer": "in-process raster (no shadows, reflections or texture)", "how": "exact geometry, estimated look"}),
                    ))
                })
            }
        }
        Some(other) => Err(format!("unknown look '{other}'; look | look part <name> | look section [part] z=<h> | look dist <a> <b> | look image [view] | look delta [view]")),
    };
    match res {
        Ok((lines, j)) => {
            out.answer(Answer {
                lines,
                json: j,
                more: None,
            });
            Some((out, true))
        }
        Err(e) => {
            out.fail("BAD_ARG", vec![e], json!({}));
            Some((out, false))
        }
    }
}

fn names(m: &Model) -> String {
    m.parts
        .iter()
        .map(|p| p.name.as_str())
        .collect::<Vec<_>>()
        .join(", ")
}

/// `shot` on a model session: `preview [view]` (in-process, seconds) or
/// `final [view] [spp=N] [res=WxH]` (Cycles in the product studio).
pub fn shot(s: &mut Session, text: &str) -> Out {
    let mut out = Out::new("shot");
    out.header = format!("SHOT r{}", s.state.revision);
    let t = text.to_ascii_lowercase();
    let view = ["hero", "front", "right", "back", "left", "top", "low"]
        .into_iter()
        .find(|v| t.contains(v))
        .unwrap_or("hero");
    let num_after = |key: &str| -> Option<u32> {
        t.split(key).nth(1).and_then(|r| {
            r.chars()
                .take_while(|c| c.is_ascii_digit())
                .collect::<String>()
                .parse()
                .ok()
        })
    };
    let (m, _) = match load(s, false, Vec3::new(0.0, 0.0, -9.80665)) {
        Ok(x) => x,
        Err(e) => {
            out.fail("SCRIPT", vec![e], json!({}));
            return out;
        }
    };
    let rev = s.state.revision;
    if t.contains("final") {
        if !s.blender_available() {
            out.fail("NO_BLENDER", vec!["Blender is not available (set FORMA_BLENDER or FORMA_BLENDER_PY); shot preview works without it".into()], json!({}));
            return out;
        }
        let spp = num_after("spp=").unwrap_or(192).clamp(1, 4096);
        let (w, h) = t
            .split("res=")
            .nth(1)
            .and_then(|r| {
                let r: String = r
                    .chars()
                    .take_while(|c| c.is_ascii_digit() || *c == 'x')
                    .collect();
                let (a, b) = r.split_once('x')?;
                Some((a.parse().ok()?, b.parse().ok()?))
            })
            .unwrap_or((1280u32, 720u32));
        let la = load_avg();
        match studio::render_final(
            &s.dir,
            &m,
            view,
            spp,
            [w.min(1280), h.min(720)],
            &format!("r{rev}"),
        ) {
            Ok(f) => {
                out.images.push(f.png.to_string_lossy().to_string());
                out.answer(Answer::one(
                    format!("final {view} {}x{} {spp} spp: {} (build {} s, render {} s, load {})", w.min(1280), h.min(720), f.png.display(), super::num(f.build_seconds), super::num(f.seconds), super::num(la)),
                    json!({"png": f.png, "blend": f.blend, "seconds": f.seconds, "build_seconds": f.build_seconds, "load": la, "renderer": "cycles", "studio": "bench/world/modeling/studio_shot.py rig"}),
                ));
            }
            Err(e) => out.fail("RENDER", vec![e], json!({})),
        }
        return out;
    }
    let t0 = std::time::Instant::now();
    let mut im = preview::render(&m, view, 960, 720, None);
    preview::label(&mut im, &m);
    let p = s
        .dir
        .join("renders")
        .join(format!("preview_r{rev}_{view}.png"));
    if let Err(e) = preview::write_png(&im, &p) {
        out.fail("IO", vec![e.to_string()], json!({}));
        return out;
    }
    let secs = t0.elapsed().as_secs_f64();
    let la = load_avg();
    out.images.push(p.to_string_lossy().to_string());
    out.answer(Answer::one(
        format!(
            "preview {view} 960x720 in {} s (load {}): {} — shot final {view} renders it in Cycles",
            super::num(secs),
            super::num(la),
            p.display()
        ),
        json!({"png": p, "seconds": secs, "load": la, "renderer": "in-process raster"}),
    ));
    out
}
