//! Agent surface for assemblies: `world assemble FILE.asm` builds an assembly from its text
//! form (solve, mobility, members, sweep, expectations) and answers in one header line plus
//! FAIL/WARN lines; `ask assembly QUESTION` answers [`answer::ask`] questions about it.
//!
//! The text is copied into the session directory (`assembly.asm`) so a later call — or a
//! later process — finds it; the built result is cached per process, keyed by the session
//! directory and the text's hash.

use std::path::Path;
use std::sync::{Arc, Mutex};

use serde_json::json;

use super::answer::{self, BuildOpts, Built};
use crate::bridge::sha256::sha256_hex;
use crate::surface::reply::{Answer, Out};

/// Name of the copy of the assembly text in the session directory.
pub const SIDE_FILE: &str = "assembly.asm";

type Cached = (String, Arc<Built>);
static CACHE: Mutex<Option<Cached>> = Mutex::new(None);

fn key(dir: &Path, text: &str) -> String {
    format!("{}|{}", dir.display(), sha256_hex(text.as_bytes()))
}

fn build(dir: &Path, text: &str) -> Result<Arc<Built>, Vec<String>> {
    let k = key(dir, text);
    if let Ok(g) = CACHE.lock() {
        if let Some((ck, b)) = g.as_ref() {
            if *ck == k {
                return Ok(Arc::clone(b));
            }
        }
    }
    let b = answer::build(text, &BuildOpts::default()).map_err(|es| {
        es.iter()
            .map(|e| format!("{} → {}", e.message, e.fix))
            .collect::<Vec<_>>()
    })?;
    let b = Arc::new(b);
    if let Ok(mut g) = CACHE.lock() {
        *g = Some((k, Arc::clone(&b)));
    }
    Ok(b)
}

/// `world assemble PATH`: reads PATH (a `.asm` text file), builds, keeps a copy in the
/// session directory and reports.
pub fn world_assemble(dir: &Path, path: &str, revision: u64) -> Out {
    let mut out = Out::new("world");
    out.header = format!("WORLD r{revision}");
    let p = path.trim().trim_matches('"').trim_matches('\'');
    let text = match std::fs::read_to_string(p) {
        Ok(t) => t,
        Err(e) => {
            out.fail(
                "OPEN_FAILED",
                vec![format!("assemble: cannot read {p}: {e}")],
                json!({"path": p}),
            );
            return out;
        }
    };
    let b = match build(dir, &text) {
        Ok(b) => b,
        Err(lines) => {
            out.fail("ASM_PARSE", lines, json!({"path": p}));
            return out;
        }
    };
    let _ = std::fs::write(dir.join(SIDE_FILE), &text);
    let rep = answer::report(&b);
    out.header = format!(
        "WORLD r{revision} {}",
        rep.first().cloned().unwrap_or_default()
    );
    out.header_json = json!({
        "revision": revision,
        "assembly": b.asm.name,
        "parts": b.asm.instances.len() + b.tracks.chains.iter().map(|c| c.links.len()).sum::<usize>(),
        "mates": b.asm.mates.len(),
        "dof": b.mobility.dof,
        "text_chars": b.text_chars,
        "seconds_solve": b.seconds_solve,
        "seconds_sweep": b.seconds_sweep,
    });
    for f in &b.findings {
        out.finding(f);
    }
    out
}

/// `ask assembly QUESTION` against the session's assembly.
pub fn ask(dir: &Path, q: &str, revision: u64) -> Out {
    let mut out = Out::new("ask");
    out.header = format!("ASK r{revision} assembly");
    let text = match std::fs::read_to_string(dir.join(SIDE_FILE)) {
        Ok(t) => t,
        Err(_) => {
            out.fail(
                "NO_ASSEMBLY",
                vec!["no assembly in this session → world assemble FILE.asm".into()],
                json!({}),
            );
            return out;
        }
    };
    let b = match build(dir, &text) {
        Ok(b) => b,
        Err(lines) => {
            out.fail("ASM_PARSE", lines, json!({}));
            return out;
        }
    };
    match answer::ask(&b, q.trim()) {
        Ok(lines) => out.answer(Answer {
            json: json!({"question": q.trim(), "lines": lines}),
            lines,
            more: None,
        }),
        Err(e) => out.fail("ASM_ASK", vec![e], json!({"question": q.trim()})),
    }
    out
}
