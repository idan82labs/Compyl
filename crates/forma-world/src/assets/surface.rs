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

/// `world assets …`, `world room …`, `world add …`, `world scatter …`, `world drop …`.
/// `None` when the text is not an asset command.
pub fn world(s: &mut Session, text: &str) -> Option<Out> {
    let t = text.trim();
    let first = t.split_whitespace().next().unwrap_or("");
    if matches!(
        first,
        "room" | "add" | "scatter" | "drop" | "render" | "save"
    ) {
        return Some(scene_cmds(s, t));
    }
    let rest = t.strip_prefix("assets ")?;
    let words: Vec<&str> = rest.split_whitespace().collect();
    let mut out = Out::new("world");
    out.header = "WORLD assets".into();
    match words.first().copied() {
        Some("ingest") => ingest_cmd(&words[1..], &mut out),
        Some("front") => front_cmd(&words[1..], &mut out),
        Some("rescale") => rescale_cmd(&mut out),
        Some("planted") => planted_cmd(&mut out),
        _ => out.fail(
            "PARSE",
            vec!["expected: world assets ingest [threads=N] [force] [only=ID] | assets front [threads=N]".into()],
            json!({}),
        ),
    }
    Some(out)
}

/// `assets front [threads=N]`: shape-only front direction of every library asset, written to
/// `<cache>/front.json`, outside the library folder (the same finder ingest records in
/// `frame.front_measured`).
fn front_cmd(words: &[&str], out: &mut Out) {
    let threads = kv(words, "threads")
        .and_then(|t| t.parse().ok())
        .unwrap_or(4usize)
        .max(1);
    let lib = lib_dir();
    let mut ids: Vec<String> = std::fs::read_dir(&lib)
        .map(|d| {
            d.filter_map(|e| e.ok())
                .filter_map(|e| {
                    let n = e.file_name().to_string_lossy().to_string();
                    n.strip_suffix(".mesh").map(str::to_string)
                })
                .collect()
        })
        .unwrap_or_default();
    ids.sort();
    let t0 = std::time::Instant::now();
    let chunks: Vec<Vec<String>> = (0..threads)
        .map(|t| ids.iter().skip(t).step_by(threads).cloned().collect())
        .collect();
    let mut rows: Vec<(String, super::front::FrontRec)> = std::thread::scope(|sc| {
        let hs: Vec<_> = chunks
            .iter()
            .map(|c| {
                let lib = lib.clone();
                sc.spawn(move || {
                    let mut l = super::scene::Library::open(&lib);
                    c.iter()
                        .filter_map(|id| {
                            let g = l.geom(id).ok()?;
                            let mut f = super::front::front(&g.grid);
                            let (v2, conf) = super::front::front_v2(&g.grid, &g.rec.category);
                            f.how = format!("v1 {} | v2 {} {} ({})", f.dir, v2.dir, conf, v2.how);
                            Some((id.clone(), f))
                        })
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        hs.into_iter()
            .flat_map(|h| h.join().unwrap_or_default())
            .collect()
    });
    rows.sort_by(|a, b| a.0.cmp(&b.0));
    let map: serde_json::Map<String, serde_json::Value> = rows
        .iter()
        .map(|(k, v)| (k.clone(), serde_json::to_value(v).unwrap_or_default()))
        .collect();
    let path = cache_dir().join("front.json");
    let _ = std::fs::write(
        &path,
        serde_json::to_string_pretty(&map).unwrap_or_default(),
    );
    out.answer(Answer {
        lines: vec![format!(
            "assets front: {} assets in {:.1} s -> {}",
            rows.len(),
            t0.elapsed().as_secs_f64(),
            path.display()
        )],
        json: json!({"assets": rows.len(), "path": path.display().to_string()}),
        more: None,
    });
}

/// `assets rescale`: the scale verdict recomputed from the sidecars and the lock (names,
/// tags, listings), written to `<cache>/scale_verdicts.json` (outside the library folder);
/// sidecars are not touched (ingest records the same verdict).
fn rescale_cmd(out: &mut Out) {
    let lib = lib_dir();
    let entries = match ingest::read_lock(&lock_path()) {
        Ok(e) => e,
        Err(e) => {
            out.fail("LOCK_UNREADABLE", vec![e.to_string()], json!({}));
            return;
        }
    };
    let mut map = serde_json::Map::new();
    for e in entries.iter().filter(|e| e.kind == "model") {
        let Ok(r) = super::record::read(&lib.join(format!("{}.json", e.id))) else {
            continue;
        };
        let listing = e
            .listing_dims_m
            .as_ref()
            .map(|l| [l.length, l.width, l.height]);
        let v = super::facts::scale(&e.category, &e.name, &e.tags, &r.dims, listing, &r.surfaces);
        map.insert(e.id.clone(), serde_json::to_value(v).unwrap_or_default());
    }
    let path = cache_dir().join("scale_verdicts.json");
    let _ = std::fs::write(
        &path,
        serde_json::to_string_pretty(&map).unwrap_or_default(),
    );
    out.answer(Answer {
        lines: vec![format!(
            "assets rescale: {} verdicts -> {}",
            map.len(),
            path.display()
        )],
        json: json!({"n": map.len()}),
        more: None,
    });
}

/// `assets planted`: scale-verdict recall on planted errors. Every asset whose own verdict
/// is `ok` is re-judged as if its file were mis-authored by a factor (unit errors and two
/// non-unit ones): geometry, parts and surface heights scaled; name, tags and listing kept
/// (they describe the real object). Written to `<cache>/planted.json`.
fn planted_cmd(out: &mut Out) {
    const FACTORS: &[f64] = &[
        100.0,
        0.01,
        1000.0,
        0.001,
        10.0,
        0.1,
        2.54,
        1.0 / 2.54,
        25.4,
        0.3048,
        1.0 / 0.3048,
        2.0,
        0.5,
    ];
    let lib = lib_dir();
    let entries = match ingest::read_lock(&lock_path()) {
        Ok(e) => e,
        Err(e) => {
            out.fail("LOCK_UNREADABLE", vec![e.to_string()], json!({}));
            return;
        }
    };
    let mut rows = Vec::new();
    for e in entries.iter().filter(|e| e.kind == "model") {
        let Ok(r) = super::record::read(&lib.join(format!("{}.json", e.id))) else {
            continue;
        };
        if r.scale.verdict != "ok" {
            continue;
        }
        let listing = e
            .listing_dims_m
            .as_ref()
            .map(|l| [l.length, l.width, l.height]);
        for &f in FACTORS {
            let mut d = r.dims.clone();
            d.aabb = d.aabb.map(|x| x * f);
            d.obb = d.obb.map(|x| x * f);
            d.parts = d.parts.iter().map(|p| p.map(|x| x * f)).collect();
            let mut surf = r.surfaces.clone();
            for s in &mut surf {
                s.height *= f;
            }
            let v = super::facts::scale(&e.category, &e.name, &e.tags, &d, listing, &surf);
            let named = v.likely_factor.as_ref().map(|x| x.0);
            rows.push(json!({
                "id": e.id, "category": e.category, "source": e.source, "planted": f,
                "verdict": v.verdict, "factor": named,
                "factor_right": named.map(|g| (g * f - 1.0).abs() < 0.02),
                "kinds": v.evidence.iter().filter(|x| x.off > 1.5).map(|x| x.kind.clone()).collect::<Vec<_>>(),
            }));
        }
    }
    let path = cache_dir().join("planted.json");
    let _ = std::fs::write(
        &path,
        serde_json::to_string_pretty(&rows).unwrap_or_default(),
    );
    out.answer(Answer {
        lines: vec![format!(
            "assets planted: {} cases -> {}",
            rows.len(),
            path.display()
        )],
        json: json!({"n": rows.len()}),
        more: None,
    });
}

/// Loads the catalogue of the library folder.
pub fn catalog() -> crate::Result<super::catalog::Catalog> {
    super::catalog::Catalog::load(Path::new(&lib_dir()))
}

/// `ask assets …`. `None` when the text is not an asset query.
pub fn ask(s: &mut Session, text: &str) -> Option<(Out, bool)> {
    let t = text.trim();
    // Several searches in one call: `assets a; assets b` (each answer keeps its own budget).
    let parts: Vec<&str> = t
        .split(';')
        .map(str::trim)
        .filter(|x| !x.is_empty())
        .collect();
    if parts.len() > 1 && parts.iter().all(|p| p.starts_with("assets")) {
        let mut merged: Option<Out> = None;
        for p in parts {
            let (o, _) = ask_one(s, p)?;
            match merged.as_mut() {
                None => merged = Some(o),
                Some(m) => {
                    m.answers.extend(o.answers);
                    if o.error.is_some() && m.error.is_none() {
                        m.error = o.error;
                    }
                }
            }
        }
        return merged.map(|o| (o, false));
    }
    ask_one(s, t)
}

fn ask_one(_s: &mut Session, text: &str) -> Option<(Out, bool)> {
    let t = text.trim();
    let rest = t.strip_prefix("assets")?;
    if !(rest.is_empty() || rest.starts_with([' ', '('])) {
        return None;
    }
    let rest = rest
        .trim()
        .trim_start_matches('(')
        .trim_end_matches(')')
        .trim();
    let mut out = Out::new("ask");
    out.header = "ASK assets".into();
    let cat = match catalog() {
        Ok(c) => c,
        Err(e) => {
            out.fail(
                "NO_LIBRARY",
                vec![format!("{e}"), "-> world assets ingest".into()],
                json!({}),
            );
            return Some((out, false));
        }
    };
    if rest == "categories" {
        let m = super::catalog::categories(&cat);
        let line = m
            .iter()
            .map(|(k, v)| format!("{k} {v}"))
            .collect::<Vec<_>>()
            .join(", ");
        out.answer(Answer::one(
            format!(
                "{} assets in {} categories: {line}",
                cat.entries.len(),
                m.len()
            ),
            json!(m),
        ));
        return Some((out, false));
    }
    match super::catalog::parse(rest) {
        Ok(q) => {
            let (lines, ids) = super::catalog::reply(&cat, &q, rest);
            out.answer(Answer {
                lines,
                json: json!({"ids": ids}),
                more: None,
            });
        }
        Err(e) => out.fail(
            "PARSE",
            vec![
                e,
                "example: ask assets \"office chair\" where height<1.2m and mass<20kg".into(),
            ],
            json!({}),
        ),
    }
    Some((out, false))
}

// --------------------------------------------------------------------------------------
// Scene statements
// --------------------------------------------------------------------------------------

/// Parses a length with unit (`0.6m`, `60cm`, `600mm`; bare numbers are metres).
pub fn length(s: &str) -> Option<f64> {
    let s = s.trim().to_ascii_lowercase();
    let (num, k) = if let Some(x) = s.strip_suffix("mm") {
        (x, 1e-3)
    } else if let Some(x) = s.strip_suffix("cm") {
        (x, 1e-2)
    } else if let Some(x) = s.strip_suffix('m') {
        (x, 1.0)
    } else {
        (s.as_str(), 1.0)
    };
    num.parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .map(|v| v * k)
}

/// Splits on whitespace but keeps `"quoted words"` together (quotes kept).
pub fn tokens(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut q = false;
    for c in s.chars() {
        if c == '"' {
            q = !q;
            cur.push(c);
        } else if c.is_whitespace() && !q {
            if !cur.is_empty() {
                out.push(std::mem::take(&mut cur));
            }
        } else {
            cur.push(c);
        }
    }
    if !cur.is_empty() {
        out.push(cur);
    }
    out
}

/// Resolves an asset word: an id, or a `"query"` (top result).
pub fn resolve_asset(word: &str) -> std::result::Result<(String, Option<String>), String> {
    let cat = catalog().map_err(|e| format!("no library: {e}"))?;
    if let Some(q) = word.strip_prefix('"').and_then(|w| w.strip_suffix('"')) {
        let parsed = super::catalog::parse(&format!("\"{q}\""))?;
        let hits = cat.search(&parsed);
        let (i, _) = hits
            .first()
            .ok_or_else(|| format!("no asset matches \"{q}\" (ask assets categories)"))?;
        return Ok((cat.entries[*i].id.clone(), Some(q.to_string())));
    }
    if let Some(e) = cat.get(word) {
        return Ok((e.id.clone(), None));
    }
    let near: Vec<&str> = cat
        .entries
        .iter()
        .filter(|e| e.id.contains(word))
        .map(|e| e.id.as_str())
        .take(5)
        .collect();
    Err(format!(
        "unknown asset '{word}'{}",
        if near.is_empty() {
            "; quote words to search: \"office chair\"".to_string()
        } else {
            format!("; close: {}", near.join(" "))
        }
    ))
}

/// Parses relation words into a spec.
pub fn parse_spec(words: &[String]) -> std::result::Result<super::place::Spec, String> {
    let mut sp = super::place::Spec::default();
    let mut i = 0;
    let next = |i: &mut usize, what: &str| -> std::result::Result<String, String> {
        *i += 1;
        words
            .get(*i)
            .cloned()
            .ok_or_else(|| format!("'{what}' needs a target"))
    };
    while i < words.len() {
        let w = words[i].as_str();
        match w {
            "on" => sp.on = Some(next(&mut i, "on")?),
            "inside" | "in" => sp.inside = Some(next(&mut i, "inside")?),
            "against" => sp.against = Some(next(&mut i, "against")?),
            "facing" => sp.facing = Some(next(&mut i, "facing")?),
            "near" => {
                let t = next(&mut i, "near")?;
                sp.near = Some((t, 10.0));
            }
            "centred" | "centered" | "centre" | "center" => sp.centred = true,
            _ => {
                if let Some((k, v)) = w.split_once('=') {
                    match k {
                        "gap" => sp.gap = length(v).ok_or(format!("bad gap '{v}'"))?,
                        "max" => {
                            let m = length(v).ok_or(format!("bad max '{v}'"))?;
                            if let Some(n) = sp.near.as_mut() {
                                n.1 = m;
                            }
                        }
                        "row" => {
                            let n: usize = v.parse().map_err(|_| format!("bad row '{v}'"))?;
                            sp.row = Some((n.clamp(1, 50), sp.row.map_or(0.0, |r| r.1)));
                        }
                        "spacing" => {
                            let d = length(v).ok_or(format!("bad spacing '{v}'"))?;
                            sp.row = Some((sp.row.map_or(1, |r| r.0), d));
                        }
                        "pose" => sp.pose = Some(v.to_string()),
                        "seed" => sp.seed = v.parse().map_err(|_| format!("bad seed '{v}'"))?,
                        _ => return Err(format!("unknown option '{k}'")),
                    }
                } else {
                    return Err(format!(
                        "unknown word '{w}'; relations: on inside against facing near centred \
                         row=N spacing=D gap=D pose=P seed=N"
                    ));
                }
            }
        }
        i += 1;
    }
    if sp.on.is_some() && sp.inside.is_some() {
        return Err("use either 'on' or 'inside'".into());
    }
    Ok(sp)
}

fn mm(x: f64) -> String {
    format!("{:.1}mm", x * 1000.0)
}

fn placed_line(p: &super::place::Placed) -> String {
    let t = p.pose.translation;
    let mut s = format!(
        "+{} {} at ({:.2},{:.2},{:.2}) settled drift {} pen {} gap {}",
        p.name,
        p.asset,
        t.x,
        t.y,
        t.z,
        mm(p.drift),
        mm(p.penetration),
        mm(p.support_gap)
    );
    if p.rest != "default" {
        s.push_str(&format!(
            " WARN resting on {} (as authored it tips)",
            p.rest
        ));
    }
    for n in &p.notes {
        if n.starts_with("MOVED") {
            s.push_str(&format!(" WARN {n}"));
        }
    }
    s
}

fn scene_cmds(s: &mut Session, text: &str) -> Out {
    use super::place;
    use super::scene::{Door, Library, Room, Scene};
    let mut out = Out::new("world");
    let dir = s.dir.clone();
    let mut scene = match Scene::load(&dir) {
        Ok(x) => x,
        Err(e) => {
            out.header = "WORLD room".into();
            out.fail("SCENE_UNREADABLE", vec![e.to_string()], json!({}));
            return out;
        }
    };
    let mut lib = Library::open(&lib_dir());
    let mut lines: Vec<String> = Vec::new();
    let mut err: Option<(String, String, f64, f64)> = None;
    for stmt in text.split(';').map(str::trim).filter(|x| !x.is_empty()) {
        let w = tokens(stmt);
        let verb = w.first().map(String::as_str).unwrap_or("");
        let r: std::result::Result<(), (String, String, f64, f64)> = (|| match verb {
            "room" => {
                if w.get(1).map(String::as_str) == Some("show") {
                    lines.extend(show(&scene, &mut lib));
                    return Ok(());
                }
                if w.get(1).map(String::as_str) == Some("check") {
                    let checks = place::check_scene(&scene, &mut lib)
                        .map_err(|e| ("CHECK_FAILED".to_string(), e.to_string(), 0.0, 0.0))?;
                    let bad: Vec<&place::Check> = checks
                        .iter()
                        .filter(|c| {
                            c.penetration > place::PEN_TOL
                                || !c.supported
                                || !c.relation_violations.is_empty()
                        })
                        .collect();
                    let mx =
                        |f: &dyn Fn(&place::Check) -> f64| checks.iter().map(f).fold(0.0, f64::max);
                    lines.push(format!(
                        "check {} items: {} bad, max pen {}, max |gap| {}, max drift {}, max wall-gap err {}",
                        checks.len(),
                        bad.len(),
                        mm(mx(&|c| c.penetration)),
                        mm(mx(&|c| c.support_gap.abs())),
                        mm(mx(&|c| c.drift)),
                        mm(mx(&|c| c.wall_gap_err.unwrap_or(0.0)))
                    ));
                    for c in bad.iter().take(8) {
                        lines.push(format!(
                            " FAIL {} pen {} with {} gap {} supported {}{}",
                            c.name,
                            mm(c.penetration),
                            c.with,
                            mm(c.support_gap),
                            c.supported,
                            if c.relation_violations.is_empty() {
                                String::new()
                            } else {
                                format!(" {}", c.relation_violations.join("; "))
                            }
                        ));
                    }
                    let _ = std::fs::write(
                        dir.join("asset_scene_check.json"),
                        serde_json::to_string_pretty(&checks).unwrap_or_default(),
                    );
                    return Ok(());
                }
                let dims = w.get(1).ok_or((
                    "PARSE".into(),
                    "room WxD[m] [h=2.7m] [door=s[:offset[:width]]]".into(),
                    0.0,
                    0.0,
                ))?;
                let (a, b) = dims.trim_end_matches('m').split_once('x').ok_or((
                    "PARSE".into(),
                    format!("room size '{dims}' should look like 4x5m"),
                    0.0,
                    0.0,
                ))?;
                let (wd, dp) = (length(a), length(b));
                let (Some(wd), Some(dp)) = (wd, dp) else {
                    return Err(("PARSE".into(), format!("bad room size '{dims}'"), 0.0, 0.0));
                };
                let mut room = Room {
                    w: wd,
                    d: dp,
                    h: 2.7,
                    doors: Vec::new(),
                };
                for o in &w[2..] {
                    if let Some(v) = o.strip_prefix("h=") {
                        room.h = length(v).ok_or((
                            "PARSE".into(),
                            format!("bad height {v}"),
                            0.0,
                            0.0,
                        ))?;
                    } else if let Some(v) = o.strip_prefix("door=") {
                        let mut it = v.split(':');
                        let wall = it.next().unwrap_or("s").to_string();
                        if !matches!(wall.as_str(), "n" | "e" | "s" | "w") {
                            return Err((
                                "PARSE".into(),
                                format!("door wall '{wall}' must be n, e, s or w"),
                                0.0,
                                0.0,
                            ));
                        }
                        let offset = it.next().and_then(length).unwrap_or(0.0);
                        let width = it.next().and_then(length).unwrap_or(0.9);
                        room.doors.push(Door {
                            wall,
                            offset,
                            width,
                            height: 2.05,
                        });
                    } else {
                        return Err((
                            "PARSE".into(),
                            format!("unknown room option '{o}'"),
                            0.0,
                            0.0,
                        ));
                    }
                }
                lines.push(format!(
                    "room {}x{} m h {} m, {} door(s); floor, wall_n wall_e wall_s wall_w",
                    room.w,
                    room.d,
                    room.h,
                    room.doors.len()
                ));
                scene.room = Some(room);
                scene.rev += 1;
                Ok(())
            }
            "add" => {
                let as_at = w.iter().position(|x| x == "as").ok_or((
                    "PARSE".into(),
                    "add <asset|\"query\"> as <name> [on T] [against T] [facing T] …".into(),
                    0.0,
                    0.0,
                ))?;
                let aw = w[1..as_at].join(" ");
                let name = w.get(as_at + 1).cloned().ok_or((
                    "PARSE".into(),
                    "missing name after 'as'".into(),
                    0.0,
                    0.0,
                ))?;
                let (asset, q) =
                    resolve_asset(&aw).map_err(|e| ("UNKNOWN_ASSET".to_string(), e, 0.0, 0.0))?;
                let spec =
                    parse_spec(&w[as_at + 2..]).map_err(|e| ("PARSE".to_string(), e, 0.0, 0.0))?;
                let placed = place::add(&mut scene, &mut lib, &asset, &name, &spec, stmt)
                    .map_err(|r| (r.code, r.message, r.need, r.have))?;
                if let Some(q) = q {
                    lines.push(format!("\"{q}\" -> {asset}"));
                }
                lines.extend(placed.iter().map(placed_line));
                Ok(())
            }
            "scatter" => {
                let n: usize = w.get(1).and_then(|x| x.parse().ok()).ok_or((
                    "PARSE".into(),
                    "scatter <N> <asset|\"query\"> on <target> [as prefix] [seed=N]".into(),
                    0.0,
                    0.0,
                ))?;
                let what = w.get(2).cloned().unwrap_or_default();
                let inside = w.iter().any(|x| x == "inside");
                let on = w
                    .iter()
                    .position(|x| x == "on" || x == "inside")
                    .and_then(|i| w.get(i + 1))
                    .cloned()
                    .ok_or((
                        "PARSE".into(),
                        "scatter needs 'on <target>' or 'inside <target>'".into(),
                        0.0,
                        0.0,
                    ))?;
                let prefix = w
                    .iter()
                    .position(|x| x == "as")
                    .and_then(|i| w.get(i + 1))
                    .cloned()
                    .unwrap_or_else(|| "item".into());
                let seed = w
                    .iter()
                    .find_map(|x| x.strip_prefix("seed="))
                    .and_then(|x| x.parse().ok())
                    .unwrap_or(0u64);
                let pool: Vec<String> =
                    if let Some(q) = what.strip_prefix('"').and_then(|x| x.strip_suffix('"')) {
                        let cat = catalog()
                            .map_err(|e| ("NO_LIBRARY".to_string(), e.to_string(), 0.0, 0.0))?;
                        let parsed = super::catalog::parse(&format!("\"{q}\""))
                            .map_err(|e| ("PARSE".to_string(), e, 0.0, 0.0))?;
                        cat.search(&parsed)
                            .iter()
                            .take(5)
                            .map(|(i, _)| cat.entries[*i].id.clone())
                            .collect()
                    } else {
                        vec![
                            resolve_asset(&what)
                                .map_err(|e| ("UNKNOWN_ASSET".to_string(), e, 0.0, 0.0))?
                                .0,
                        ]
                    };
                if pool.is_empty() {
                    return Err((
                        "UNKNOWN_ASSET".into(),
                        format!("nothing matches {what}"),
                        0.0,
                        0.0,
                    ));
                }
                let placed = place::scatter(
                    &mut scene, &mut lib, &pool, n, &on, inside, &prefix, seed, stmt,
                )
                .map_err(|r| (r.code, r.message, r.need, r.have))?;
                let worst_pen = placed.iter().map(|p| p.penetration).fold(0.0, f64::max);
                let worst_drift = placed.iter().map(|p| p.drift).fold(0.0, f64::max);
                lines.push(format!(
                    "+{} x{} on {on} seed={seed} from {} asset(s): max pen {} max drift {}",
                    prefix,
                    placed.len(),
                    pool.len(),
                    mm(worst_pen),
                    mm(worst_drift)
                ));
                Ok(())
            }
            "render" | "save" => {
                let outp = w.get(1).cloned().ok_or((
                    "PARSE".into(),
                    format!("{verb} <file> [hdri=ID] [samples=N]"),
                    0.0,
                    0.0,
                ))?;
                let opt = |k: &str| w.iter().find_map(|x| x.strip_prefix(k).map(str::to_string));
                let r = render_scene(
                    &dir,
                    &scene,
                    &mut lib,
                    &outp,
                    verb == "render",
                    opt("hdri=").as_deref(),
                    opt("samples=").and_then(|x| x.parse().ok()).unwrap_or(64),
                    opt("width=").and_then(|x| x.parse().ok()).unwrap_or(960),
                    opt("focus=").as_deref(),
                )
                .map_err(|e| ("BLENDER".to_string(), e, 0.0, 0.0))?;
                lines.push(r);
                Ok(())
            }
            "drop" => {
                let name = w.get(1).cloned().unwrap_or_default();
                let before = scene.items.len();
                scene
                    .items
                    .retain(|i| i.name != name && !i.name.starts_with(&format!("{name}_")));
                if scene.items.len() == before {
                    return Err((
                        "UNKNOWN_TARGET".into(),
                        format!("no item '{name}'"),
                        0.0,
                        0.0,
                    ));
                }
                scene.rev += 1;
                lines.push(format!("-{name} ({} removed)", before - scene.items.len()));
                Ok(())
            }
            v => Err(("PARSE".into(), format!("unknown verb '{v}'"), 0.0, 0.0)),
        })();
        if let Err(e) = r {
            err = Some(e);
            break;
        }
    }
    out.header = format!("WORLD room r{}", scene.rev);
    match err {
        Some((code, msg, need, have)) => {
            out.fail(&code, vec![msg], json!({"need": need, "have": have}));
        }
        None => {
            if let Err(e) = scene.save(&dir) {
                out.fail("SAVE_FAILED", vec![e.to_string()], json!({}));
            }
        }
    }
    if !lines.is_empty() {
        out.answer(Answer {
            json: json!({"lines": lines}),
            lines,
            more: None,
        });
    }
    out
}

/// One line per item: name, asset, size, position, support.
pub fn show(scene: &super::scene::Scene, lib: &mut super::scene::Library) -> Vec<String> {
    let mut v = Vec::new();
    if let Some(r) = &scene.room {
        v.push(format!(
            "room {}x{}x{} m, {} items",
            r.w,
            r.d,
            r.h,
            scene.items.len()
        ));
    }
    for it in &scene.items {
        let t = it.pose();
        let dims = lib
            .record(&it.asset)
            .map(|r| r.dims.obb)
            .unwrap_or([0.0; 3]);
        v.push(format!(
            "{} {} {:.2}x{:.2}x{:.2}m at ({:.2},{:.2},{:.2})",
            it.name,
            it.asset,
            dims[0],
            dims[1],
            dims[2],
            t.translation.x,
            t.translation.y,
            t.translation.z
        ));
    }
    v
}

/// First pinned entry of a kind whose category or id contains one of `keys`.
fn pick_entry(kind: &str, keys: &[&str]) -> Option<ingest::LockEntry> {
    let entries = ingest::read_lock(&lock_path()).ok()?;
    keys.iter().find_map(|k| {
        entries
            .iter()
            .find(|e| e.kind == kind && (e.category.contains(k) || e.id.contains(k)))
            .cloned()
    })
}

/// The JSON the bridge's `assets.build` takes for a scene.
pub fn build_args(
    scene: &super::scene::Scene,
    lib: &mut super::scene::Library,
    out_blend: Option<&str>,
) -> std::result::Result<serde_json::Value, String> {
    let cache = cache_dir();
    let mut statics = Vec::new();
    let bodies = match &scene.room {
        Some(r) => super::scene::room_bodies(r),
        None => vec![super::body::static_box(
            "floor",
            crate::math::V3::new(-5.0, -5.0, -0.1),
            crate::math::V3::new(5.0, 5.0, 0.0),
            "wood",
        )],
    };
    for b in &bodies {
        let (lo, hi) = crate::world::world_aabb(b).ok_or("empty room body")?;
        statics.push(
            json!({"name": b.name, "lo": [lo.x, lo.y, lo.z], "hi": [hi.x, hi.y, hi.z],
                            "material": if b.name == "floor" { "floor" } else { "wall" }}),
        );
    }
    let mut items = Vec::new();
    for it in &scene.items {
        let rec = lib.record(&it.asset).map_err(|e| e.to_string())?;
        let path = cache.join("models").join(&rec.id).join(&rec.main);
        items.push(json!({
            "name": it.name, "asset": rec.id, "path": path.display().to_string(),
            "up": rec.frame.up_from, "offset": rec.frame.offset, "pose": it.pose,
        }));
    }
    let mut mats = serde_json::Map::new();
    if let Some(e) = pick_entry("material", &["floor", "wood"]) {
        mats.insert(
            "floor".into(),
            json!(cache.join("materials").join(&e.id).display().to_string()),
        );
    }
    if let Some(e) = pick_entry("material", &["plaster", "paint", "concrete"]) {
        mats.insert(
            "wall".into(),
            json!(cache.join("materials").join(&e.id).display().to_string()),
        );
    }
    let mut v = json!({"statics": statics, "items": items, "materials": mats});
    if let Some(o) = out_blend {
        v["out_blend"] = json!(o);
    }
    Ok(v)
}

#[expect(clippy::too_many_arguments, reason = "one statement maps to one call")]
fn render_scene(
    dir: &Path,
    scene: &super::scene::Scene,
    lib: &mut super::scene::Library,
    out: &str,
    render: bool,
    hdri: Option<&str>,
    samples: u32,
    width: u32,
    focus: Option<&str>,
) -> std::result::Result<String, String> {
    use crate::bridge::worker::{Worker, WorkerConfig};
    let cache = cache_dir();
    let mut cfg = WorkerConfig::from_env(dir).map_err(|e| e.to_string())?;
    cfg.read_roots.push(cache.clone());
    cfg.call_timeout = std::time::Duration::from_secs(3600);
    let mut w = Worker::start(cfg).map_err(|e| format!("{e:?}"))?;
    let blend = if render {
        dir.join("asset_scene.blend")
    } else {
        dir.join(out)
    };
    let args = build_args(scene, lib, Some(&blend.display().to_string()))?;
    let t0 = std::time::Instant::now();
    w.call("assets.build", args).map_err(|e| format!("{e:?}"))?;
    if !render {
        return Ok(format!(
            "saved {} ({} items)",
            blend.display(),
            scene.items.len()
        ));
    }
    let h = match hdri {
        Some(id) => ingest::read_lock(&lock_path()).ok().and_then(|es| {
            es.into_iter()
                .find(|e| e.kind == "hdri" && e.id.contains(id))
        }),
        None => pick_entry("hdri", &["indoor"]),
    };
    let mut rargs = json!({"out": dir.join(out).display().to_string(), "samples": samples,
                           "width": width, "height": width * 2 / 3});
    if let Some(e) = &h {
        rargs["hdri"] = json!(cache
            .join("hdris")
            .join(&e.id)
            .join(&e.main)
            .display()
            .to_string());
    }
    if let Some(f) = focus {
        // Camera in front of the item (its front is local -Y), 35 mm lens.
        let it = scene
            .item(f)
            .ok_or_else(|| format!("focus: no item '{f}'"))?;
        let rec = lib.record(&it.asset).map_err(|e| e.to_string())?;
        let p = it.pose();
        let d = rec.dims.aabb;
        let size = d[0].max(d[1]).max(d[2]);
        // Look down at about 35° on the item's upper part, so what stands on it is framed.
        let c = p.transform_point(crate::math::V3::new(0.0, 0.0, d[2] * 0.8));
        let front = p.rotation * crate::math::V3::new(0.0, -1.0, 0.0);
        let dist = size * 1.6 + 0.3;
        let (s35, c35) = 35f64.to_radians().sin_cos();
        let loc = c + front * (dist * c35) + crate::math::V3::new(0.0, 0.0, dist * s35);
        rargs["camera"] =
            json!({"loc": [loc.x, loc.y, loc.z], "target": [c.x, c.y, c.z], "lens": 35.0});
        rargs["cutaway"] = json!(false);
    }
    let rep = w
        .call("assets.render", rargs)
        .map_err(|e| format!("{e:?}"))?;
    let _ = rep;
    Ok(format!(
        "rendered {} (Cycles CPU, {samples} spp, hdri {}) in {:.0} s",
        dir.join(out).display(),
        h.map_or("none".into(), |e| e.id),
        t0.elapsed().as_secs_f64()
    ))
}
