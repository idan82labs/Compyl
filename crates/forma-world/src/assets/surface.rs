//! Agent surface of the asset library, reached through the `world` and `ask` tools.
//!
//! ```text
//! world assets ingest [threads=4] [force]           measure every pinned model
//! ask assets "office chair" where height<1.2m and mass<20kg
//! ```
//!
//! Paths: cache `$FORMA_ASSET_CACHE` (default `~/.cache/forma-assets`), pinned list
//! `$FORMA_ASSET_LOCK` (default `bench/world/assets/assets.lock.json` found upward from the
//! working directory), library `$FORMA_ASSET_LIB` (default `<cache>/library`).

use std::path::{Path, PathBuf};

use serde_json::json;

use super::ingest;
use crate::surface::reply::{Answer, Out};
use crate::surface::Session;

/// Cache folder.
pub fn cache_dir() -> PathBuf {
    std::env::var_os("FORMA_ASSET_CACHE")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            std::env::var_os("HOME")
                .map(PathBuf::from)
                .unwrap_or_default()
                .join(".cache/forma-assets")
        })
}

/// Library folder (sidecars).
pub fn lib_dir() -> PathBuf {
    std::env::var_os("FORMA_ASSET_LIB")
        .map(PathBuf::from)
        .unwrap_or_else(|| cache_dir().join("library"))
}

/// Pinned list.
pub fn lock_path() -> PathBuf {
    if let Some(p) = std::env::var_os("FORMA_ASSET_LOCK") {
        return PathBuf::from(p);
    }
    let mut d = std::env::current_dir().unwrap_or_default();
    loop {
        let p = d.join("bench/world/assets/assets.lock.json");
        if p.exists() {
            return p;
        }
        if !d.pop() {
            return PathBuf::from("bench/world/assets/assets.lock.json");
        }
    }
}

fn kv<'a>(words: &'a [&'a str], key: &str) -> Option<&'a str> {
    words
        .iter()
        .find_map(|w| w.strip_prefix(key).and_then(|r| r.strip_prefix('=')))
}

fn ingest_cmd(words: &[&str], out: &mut Out) {
    let threads = kv(words, "threads")
        .and_then(|t| t.parse().ok())
        .unwrap_or(4usize);
    let force = words.contains(&"force");
    let lock = lock_path();
    let (cache, lib) = (cache_dir(), lib_dir());
    let entries = match ingest::read_lock(&lock) {
        Ok(e) => e,
        Err(e) => {
            out.fail(
                "LOCK_UNREADABLE",
                vec![format!("{}: {e}", lock.display())],
                json!({"lock": lock.display().to_string()}),
            );
            return;
        }
    };
    let only = kv(words, "only");
    let entries: Vec<_> = entries
        .into_iter()
        .filter(|e| only.is_none_or(|o| e.id.contains(o)))
        .collect();
    let t0 = std::time::Instant::now();
    match ingest::ingest_all(&cache, &lib, &entries, threads, force) {
        Ok(rows) => {
            let ok = rows.iter().filter(|r| r.ok).count();
            let cached = rows.iter().filter(|r| r.cached).count();
            let failed: Vec<&ingest::IngestRow> = rows.iter().filter(|r| !r.ok).collect();
            let _ = std::fs::write(
                lib.join("ingest_rows.json"),
                serde_json::to_string_pretty(&rows).unwrap_or_default(),
            );
            let mut lines = vec![format!(
                "assets ingest: {} models, {ok} ok ({cached} cached), {} failed in {:.1} s -> {}",
                rows.len(),
                failed.len(),
                t0.elapsed().as_secs_f64(),
                lib.display()
            )];
            for f in failed.iter().take(5) {
                lines.push(format!(
                    "  {}: {}",
                    f.id,
                    f.error.clone().unwrap_or_default()
                ));
            }
            out.answer(Answer {
                lines,
                json: json!({"models": rows.len(), "ok": ok, "cached": cached,
                             "failed": failed.len(), "library": lib.display().to_string()}),
                more: None,
            });
            if !failed.is_empty() {
                out.failed = true;
            }
        }
        Err(e) => out.fail("INGEST_FAILED", vec![e.to_string()], json!({})),
    }
}

/// `world assets …` commands. `None` when the text is not an asset command.
pub fn world(_s: &mut Session, text: &str) -> Option<Out> {
    let t = text.trim();
    let rest = t.strip_prefix("assets ")?;
    let words: Vec<&str> = rest.split_whitespace().collect();
    let mut out = Out::new("world");
    out.header = "WORLD assets".into();
    match words.first().copied() {
        Some("ingest") => ingest_cmd(&words[1..], &mut out),
        _ => out.fail(
            "PARSE",
            vec!["expected: world assets ingest [threads=N] [force] [only=ID]".into()],
            json!({}),
        ),
    }
    Some(out)
}

/// Placeholder so callers can link; filled by the catalogue.
pub fn library_exists() -> bool {
    Path::new(&lib_dir()).exists()
}
