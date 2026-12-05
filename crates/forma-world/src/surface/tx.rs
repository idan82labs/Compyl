//! The `tx` tool: the session's change list, revert, checkpoints.
//!
//! `tx list` · `tx revert <id|last>` · `tx checkpoint <name>` · `tx restore <name>`.
//!
//! The change list joins the session's own records (every write made by `world place`, `act`
//! and `shot`, each a group of bridge pushes) with whatever else the file's two logs hold:
//! the bridge revert log (`undo.list`) and the know-how ledger (`preflight.pushes`).

use std::collections::BTreeSet;

use serde_json::{json, Value};

use super::common::{put_err, Err, R};
use super::names;
use super::reply::{Answer, Line, Out};
use super::session::{CheckpointRec, PushRec, Session, SessionState, WORK_BLEND, WORK_SCRIPT};
use crate::types::{Provenance, Severity};

const EXAMPLE: &str = "tx revert last";

/// Checks the syntax of a `tx` text without a session (used by the SPEC test).
pub fn check_syntax(text: &str) -> Result<(), String> {
    let t = text.trim();
    let (verb, arg) = t.split_once(' ').unwrap_or((t, ""));
    match (verb, arg.trim().is_empty()) {
        ("list", true) => Ok(()),
        ("revert" | "checkpoint" | "restore", false) => Ok(()),
        _ => Err(format!("not a tx command: {t}")),
    }
}

pub fn run(s: &mut Session, text: &str) -> Out {
    let mut out = Out::new("tx");
    out.more_findings = "tx list".into();
    let t = text.trim();
    let (verb, arg) = match t.split_once(char::is_whitespace) {
        Some((v, a)) => (v, a.trim()),
        None => (t, ""),
    };
    let r = match verb {
        "list" | "" => list(s, &mut out),
        "revert" => revert(s, arg, &mut out),
        "checkpoint" => checkpoint(s, arg, &mut out),
        "restore" => restore(s, arg, &mut out),
        other => Err(Err::new(
            "PARSE",
            format!(
                "unknown tx command '{other}'{}; commands: list, revert <id|last>, checkpoint <name>, restore <name>; example: {EXAMPLE}",
                names::hint(other, ["list", "revert", "checkpoint", "restore"])
            ),
        )),
    };
    if out.header.is_empty() {
        out.header = format!("TX r{}", s.state.revision);
    }
    if let Err(e) = r {
        put_err(&mut out, e);
    }
    out
}

/// Pushes the file's logs hold: `(log, push_id, kind)`, oldest first per log. `None` when
/// no Blender working copy can be asked.
fn file_logs(s: &mut Session) -> R<Option<Vec<(String, String, String)>>> {
    if s.state.source.as_ref().map(|x| x.kind.as_str()) != Some("blend") || !s.blender_available() {
        return Ok(None);
    }
    let w = s.worker()?;
    let mut v = Vec::new();
    let u = w.undo_list()?;
    for p in u.data["pushes"].as_array().into_iter().flatten() {
        v.push((
            "undo".to_string(),
            p["push_id"].as_str().unwrap_or("").to_string(),
            p["kind"].as_str().unwrap_or("").to_string(),
        ));
    }
    let k = w.knowhow_list()?;
    for p in k.data["pushes"].as_array().into_iter().flatten() {
        v.push((
            "knowhow".to_string(),
            p["push_id"].as_str().unwrap_or("").to_string(),
            p["kind"].as_str().unwrap_or("").to_string(),
        ));
    }
    Ok(Some(v))
}

fn rec_json(r: &PushRec, present: Option<bool>) -> Value {
    json!({"id": r.id, "seq": r.seq, "tool": r.tool, "what": r.what, "revision": r.revision,
           "parts": r.parts.iter().map(|(l, p)| json!({"log": l, "push_id": p})).collect::<Vec<_>>(),
           "in_file": present})
}

fn list(s: &mut Session, out: &mut Out) -> R<()> {
    let logs = file_logs(s)?;
    let in_file: Option<BTreeSet<String>> = logs
        .as_ref()
        .map(|v| v.iter().map(|(_, id, _)| id.clone()).collect());
    let mut recs: Vec<PushRec> = s.state.pushes.clone();
    recs.sort_by_key(|r| std::cmp::Reverse(r.seq));
    let mut lines = Vec::new();
    let mut js = Vec::new();
    let ours: BTreeSet<String> = recs
        .iter()
        .flat_map(|r| r.parts.iter().map(|p| p.1.clone()))
        .collect();
    for r in &recs {
        let present = in_file
            .as_ref()
            .map(|f| r.parts.iter().all(|(_, p)| f.contains(p)));
        let gone = if present == Some(false) {
            " (no longer in the file)"
        } else {
            ""
        };
        lines.push(format!(
            "{} #{} {} {} r{}{gone}",
            r.id, r.seq, r.tool, r.what, r.revision
        ));
        js.push(rec_json(r, present));
    }
    // Entries in the file's logs that this session did not make, newest first per log.
    if let Some(v) = &logs {
        for (log, id, kind) in v.iter().rev() {
            if ours.contains(id) || id.is_empty() {
                continue;
            }
            let src = if log == "undo" { "bridge" } else { "know-how" };
            lines.push(format!("{id} {src} {kind} (not made in this session)"));
            js.push(json!({"id": id, "log": log, "kind": kind, "foreign": true}));
        }
    }
    let n = lines.len();
    out.header = format!(
        "TX r{} {n} change{} (newest first){}",
        s.state.revision,
        if n == 1 { "" } else { "s" },
        if logs.is_none() {
            "; file logs not read (no Blender working copy)"
        } else {
            ""
        }
    );
    if !s.state.checkpoints.is_empty() {
        let cps: Vec<String> = s
            .state
            .checkpoints
            .iter()
            .map(|(k, c)| format!("{k} (r{})", c.revision))
            .collect();
        out.sub.push(format!("checkpoints: {}", cps.join(", ")));
    }
    out.answer(Answer {
        lines,
        json: json!({"changes": js,
                     "checkpoints": s.state.checkpoints.keys().collect::<Vec<_>>()}),
        more: None,
    });
    Ok(())
}

fn revert_one(s: &mut Session, log: &str, id: &str) -> R<Value> {
    let w = s.worker()?;
    let r = if log == "knowhow" {
        w.knowhow_revert(id)?
    } else {
        w.revert(id)?
    };
    Ok(r.data)
}

fn revert(s: &mut Session, arg: &str, out: &mut Out) -> R<()> {
    if arg.is_empty() {
        return Err(Err::new(
            "PARSE",
            format!("tx revert needs an id or 'last'; example: {EXAMPLE}"),
        ));
    }
    let rec: Option<PushRec> = if arg == "last" {
        s.state.pushes.iter().max_by_key(|r| r.seq).cloned()
    } else {
        let key = arg.trim_start_matches('#');
        s.state
            .pushes
            .iter()
            .find(|r| r.id == arg || r.parts.iter().any(|p| p.1 == arg) || r.seq.to_string() == key)
            .cloned()
            .or_else(|| {
                // A unique prefix of an id (at least 4 characters).
                let m: Vec<&PushRec> = s
                    .state
                    .pushes
                    .iter()
                    .filter(|r| arg.len() >= 4 && r.id.starts_with(arg))
                    .collect();
                (m.len() == 1).then(|| m[0].clone())
            })
    };
    if s.state.source.as_ref().map(|x| x.kind.as_str()) != Some("blend") {
        return Err(Err::new(
            "NOTHING_TO_REVERT",
            "only Blender working copies hold pushes; use tx restore <checkpoint>",
        ));
    }
    if !s.blender_available() {
        return Err(Err::new(
            "NO_BLENDER",
            "Blender is not available (set FORMA_BLENDER or FORMA_BLENDER_PY)",
        ));
    }
    let Some(rec) = rec else {
        if arg == "last" {
            return Err(Err::new("NOTHING_TO_REVERT", "this session made no change"));
        }
        // A push this session did not make: look it up in the file's logs.
        let logs = file_logs(s)?.unwrap_or_default();
        let Some((log, id, kind)) = logs.into_iter().find(|(_, id, _)| id == arg) else {
            let known: Vec<String> = s.state.pushes.iter().map(|r| r.id.clone()).collect();
            return Err(Err::new(
                "UNKNOWN_PUSH",
                format!(
                    "no change '{arg}'{}; see tx list",
                    names::hint(arg, known.iter().map(String::as_str))
                ),
            ));
        };
        let data = revert_one(s, &log, &id)?;
        s.save_work()?;
        s.bump();
        out.pushes.push(id.clone());
        out.header = format!(
            "TX r{} reverted {id} ({kind}, not made in this session)",
            s.state.revision
        );
        out.header_json = json!({"reverted": id, "log": log, "result": data});
        return Ok(());
    };
    let later: Vec<String> = s
        .state
        .pushes
        .iter()
        .filter(|r| r.seq > rec.seq)
        .map(|r| r.id.clone())
        .collect();
    let mut results = Vec::new();
    for (log, id) in rec.parts.iter().rev() {
        match revert_one(s, log, id) {
            Ok(d) => results.push(json!({"push_id": id, "result": d})),
            Err(e) if e.code == "NOT_FOUND" || e.code == "UNKNOWN_PUSH" => {
                results.push(json!({"push_id": id, "missing": true}));
            }
            Err(e) => {
                let _ = s.save_work();
                return Err(e);
            }
        }
    }
    s.save_work()?;
    s.state.pushes.retain(|r| r.id != rec.id);
    s.state
        .placements
        .retain(|p| p.push_id.as_deref() != Some(rec.id.as_str()));
    s.bump();
    out.pushes.push(rec.id.clone());
    out.header = format!(
        "TX r{} reverted {} #{} {} {}",
        s.state.revision, rec.id, rec.seq, rec.tool, rec.what
    );
    if !later.is_empty() {
        out.findings.push(Line {
            sev: Severity::Warn,
            code: "REVERT_OUT_OF_ORDER".into(),
            subject: rec.id.clone(),
            message: format!(
                "later changes exist ({}); they were made on top of it",
                later.join(", ")
            ),
            fix: Some("tx revert last, repeatedly, to unwind in order".into()),
            how: Provenance::Exact,
            value: later.len() as f64,
            limit: 0.0,
            unit: String::new(),
        });
    }
    out.header_json = json!({"reverted": rec.id, "parts": results});
    Ok(())
}

fn check_name(name: &str) -> R<()> {
    if name.is_empty()
        || name.len() > 64
        || !name
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-')
    {
        return Err(Err::new(
            "BAD_ARG",
            format!("checkpoint names are 1-64 letters, digits, '_' or '-'; got '{name}'"),
        ));
    }
    Ok(())
}

/// The working copy file of this session, relative to its directory, if any.
fn work_file(s: &Session) -> Option<&'static str> {
    match s.state.source.as_ref().map(|x| x.kind.as_str()) {
        Some("blend") => Some(WORK_BLEND),
        Some("script") => Some(WORK_SCRIPT),
        _ => None,
    }
}

fn checkpoint(s: &mut Session, name: &str, out: &mut Out) -> R<()> {
    check_name(name)?;
    let file = match work_file(s) {
        Some(w) => {
            let ext = if w == WORK_BLEND { "blend" } else { "fp" };
            let rel = format!("tx/{name}.{ext}");
            std::fs::create_dir_all(s.dir.join("tx")).map_err(|e| Err::new("IO", e.to_string()))?;
            std::fs::copy(s.dir.join(w), s.dir.join(&rel))
                .map_err(|e| Err::new("IO", format!("copy working copy: {e}")))?;
            Some(rel)
        }
        None => None,
    };
    let mut st = s.state.clone();
    st.checkpoints.clear();
    let replaced = s.state.checkpoints.contains_key(name);
    s.state.checkpoints.insert(
        name.to_string(),
        CheckpointRec {
            file: file.clone(),
            revision: s.state.revision,
            state: serde_json::to_value(&st).map_err(|e| Err::new("JSON", e.to_string()))?,
        },
    );
    out.header = format!(
        "TX r{} checkpoint {name}{}{}",
        s.state.revision,
        if replaced { " (replaced)" } else { "" },
        file.as_ref()
            .map_or(String::new(), |f| format!(" file {f}"))
    );
    out.header_json = json!({"checkpoint": name, "file": file, "revision": s.state.revision});
    Ok(())
}

fn restore(s: &mut Session, name: &str, out: &mut Out) -> R<()> {
    let Some(cp) = s.state.checkpoints.get(name).cloned() else {
        let known: Vec<&str> = s.state.checkpoints.keys().map(String::as_str).collect();
        let h = names::hint(name, known.iter().copied());
        return Err(Err::new(
            "UNKNOWN_CHECKPOINT",
            format!(
                "no checkpoint '{name}'{h}; checkpoints: {}",
                if known.is_empty() {
                    "none".to_string()
                } else {
                    known.join(", ")
                }
            ),
        ));
    };
    let old: SessionState =
        serde_json::from_value(cp.state.clone()).map_err(|e| Err::new("JSON", e.to_string()))?;
    if let (Some(f), Some(w)) = (&cp.file, work_file(s)) {
        std::fs::copy(s.dir.join(f), s.dir.join(w))
            .map_err(|e| Err::new("IO", format!("restore working copy: {e}")))?;
    }
    let keep_cps = std::mem::take(&mut s.state.checkpoints);
    let calls = s.state.calls;
    let rev = s.state.revision;
    let seq = s.state.push_seq;
    s.state = old;
    s.state.push_seq = seq;
    s.state.checkpoints = keep_cps;
    s.state.calls = calls;
    s.state.revision = rev;
    s.reopen();
    s.bump();
    out.header = format!(
        "TX r{} restored {name} (taken at r{})",
        s.state.revision, cp.revision
    );
    out.header_json = json!({"restored": name, "from_revision": cp.revision});
    Ok(())
}
