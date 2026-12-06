//! Agent surface for figures (LANGUAGE.md §4–§5): one statement creates a figure, one query
//! reads it.
//!
//! ```text
//! world make ann : person female age=34 height=1.68m mass=62kg
//! world make ann : person female wearing "jeans, t-shirt, sneakers" hair=short_curly
//! ask ann
//! ```
//!
//! A person is clothed by default (underwear, socks, t-shirt, trousers, sneakers);
//! `wearing=none` is the explicit opt-in to no garments.
//!
//! The session keeps only the canonical statement (`<session>/figures/<name>.spec`); a figure
//! is rebuilt from it on demand (deterministic: same statement → identical figure).

use std::fs;
use std::path::{Path, PathBuf};

use serde_json::json;

use forma_figure::figure::Prep;
use forma_figure::FigureSpec;

use crate::surface::reply::{Answer, Out};
use crate::surface::session::Session;

fn spec_path(dir: &Path, name: &str) -> PathBuf {
    dir.join("figures").join(format!("{name}.spec"))
}

fn valid_name(n: &str) -> bool {
    !n.is_empty()
        && n.len() <= 40
        && n.chars()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
        && n.chars().next().is_some_and(|c| c.is_ascii_lowercase())
}

/// Is `text` a figure statement (`make <name> : ...`)?
pub fn is_make(text: &str) -> bool {
    text.trim_start().starts_with("make ")
}

fn err(out: &mut Out, code: &str, line: String) {
    out.fail(code, vec![line.clone()], json!({"error": line}));
}

/// `make <name> : person <spec>`.
pub fn make(s: &mut Session, text: &str) -> Out {
    let mut out = Out::new("world");
    out.header = format!("WORLD r{}", s.state.revision);
    let body = text.trim_start().trim_start_matches("make").trim();
    let Some((name, spec)) = body.split_once(':') else {
        err(&mut out, "PARSE", "ERR PARSE expected `make <name> : person <female|male> ...` -> world make ann : person female age=34 height=1.68m".into());
        return out;
    };
    let name = name.trim();
    if !valid_name(name) {
        err(&mut out, "PARSE", format!("ERR PARSE name '{name}': lowercase letters, digits, _ -> world make ann : person female"));
        return out;
    }
    let spec_text = spec.trim().trim_start_matches("person").trim();
    let spec = match FigureSpec::parse(spec_text) {
        Ok(x) => x,
        Err(e) => {
            err(&mut out, "PARSE", e.to_string());
            return out;
        }
    };
    let prep = match Prep::load_default() {
        Ok(p) => p,
        Err(e) => {
            err(&mut out, "NOT_AVAILABLE", format!("{e}"));
            return out;
        }
    };
    let person = match forma_figure::person::Person::make(&prep, &spec) {
        Ok(p) => p,
        Err(e) => {
            err(&mut out, "SPEC", e.to_string());
            return out;
        }
    };
    let fig = &person.figure;
    let wears: Vec<&str> = person.worn.iter().map(|w| w.mesh.name.as_str()).collect();
    let made_ms: f64 = person.timing.iter().sum();
    let p = spec_path(&s.dir, name);
    if let Some(parent) = p.parent() {
        if let Err(e) = fs::create_dir_all(parent) {
            err(&mut out, "IO", format!("ERR IO {e}"));
            return out;
        }
    }
    if let Err(e) = fs::write(&p, spec.statement()) {
        err(&mut out, "IO", format!("ERR IO {e}"));
        return out;
    }
    s.bump();
    out.header = format!("WORLD r{}", s.state.revision);
    let a = &fig.anthro;
    let worst = fig
        .solve
        .residuals
        .iter()
        .map(|r| r.rel().abs())
        .fold(0.0, f64::max);
    out.answer(Answer::one(
        format!(
            " MADE {name} person {} {:.0}y {:.3}m {:.1}kg worst target {:.2}% rig {} bones; wears {}; hair {}{}; {:.0}ms -> ask {name}",
            fig.targets.sex.word(),
            fig.targets.age,
            a.stature,
            a.mass,
            100.0 * worst,
            fig.skeleton.bones.len(),
            if wears.is_empty() { "nothing".to_string() } else { wears.join(" ") },
            person.hair_spec.style.word(),
            match person.hair_spec.beard {
                forma_figure::hair::Beard::None => String::new(),
                b => format!(" {}_beard", b.word()),
            },
            made_ms
        ),
        json!({"made": name, "statement": spec.statement(), "stature_m": a.stature, "mass_kg": a.mass, "wearing": wears, "hair": person.hair_spec.style.word()}),
    ));
    out
}

/// Names of the figures in this session.
pub fn names(dir: &Path) -> Vec<String> {
    let mut v: Vec<String> = fs::read_dir(dir.join("figures"))
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| {
            e.file_name()
                .to_str()
                .and_then(|n| n.strip_suffix(".spec"))
                .map(str::to_string)
        })
        .collect();
    v.sort();
    v
}

/// `ask <name>` for a figure: its measurements (≤ 300 tokens). `None` if `text` does not name
/// a figure of this session.
pub fn ask(s: &Session, text: &str) -> Option<Out> {
    let q = text.trim();
    let name = q.strip_prefix("figure ").unwrap_or(q).trim();
    let stmt = fs::read_to_string(spec_path(&s.dir, name)).ok()?;
    let mut out = Out::new("ask");
    out.header = format!("ASK r{}", s.state.revision);
    let built = FigureSpec::parse(&stmt)
        .map_err(|e| e.to_string())
        .and_then(|spec| {
            let prep = Prep::load_default().map_err(|e| e.to_string())?;
            forma_figure::build(&prep, &spec).map_err(|e| e.to_string())
        });
    match built {
        Ok(f) => {
            let defects = f.defects().len();
            let text = forma_figure::report::brief(&f, name, defects);
            out.answer(Answer {
                lines: text.lines().map(str::to_string).collect(),
                json: json!({"figure": name, "statement": stmt, "stature_m": f.anthro.stature, "mass_kg": f.anthro.mass, "defects": defects}),
                more: None,
            });
        }
        Err(e) => err(&mut out, "SPEC", e),
    }
    Some(out)
}
