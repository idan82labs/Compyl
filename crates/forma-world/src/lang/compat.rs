//! Compatibility with the `world` forms that existed before this language.
//!
//! * **Blender-backed sessions** (`docs/world/SPEC.md`: `open show set place check`): those
//!   texts are parsed by the old grammar first and answered exactly as before. A text the
//!   old grammar rejects but that is a lang patch is translated here to the old forms where
//!   the session can carry it (`put`, `set` of physical keys, `rule`), and refused precisely
//!   otherwise.
//! * **Graph worlds** (`graph::session`: `set move put make…like…at drop rename goal dry`):
//!   the graph session's own entry is unchanged; through [`super::LangSession`] the forms
//!   with no lang statement (`move rename goal dry`, `make … like … at`) are delegated to it
//!   unchanged, and the others are lang statements (mapping table in `docs/world/lang.md`).

use super::ast::{Assign, Stmt, Target, Value};
use super::parse;
use super::units::{self, Dim};

/// For a text the old `world` grammar rejected: `None` when it is not a lang patch either
/// (the old error stands), `Some(Ok(old_text))` when it translates to old forms, or
/// `Some(Err(message))` when it is lang the session cannot carry yet.
pub fn session_text(text: &str) -> Option<Result<String, String>> {
    let (p, errs) = parse::parse_patch(text);
    if !errs.is_empty() || p.stmts.is_empty() {
        return None;
    }
    let mut out = Vec::new();
    for st in &p.stmts {
        match translate(&st.stmt) {
            Ok(t) => out.push(t),
            Err(m) => return Some(Err(m)),
        }
    }
    Some(Ok(out.join("; ")))
}

fn num_si(v: &Value, want: Dim) -> Result<String, String> {
    match v.si() {
        Some((x, d)) if d == want => Ok(units::num(x)),
        Some((_, d)) => Err(format!("expected a {}, got a {}", want.word(), d.word())),
        None => Err(format!("expected a number, got '{}'", v.print())),
    }
}

fn translate(s: &Stmt) -> Result<String, String> {
    let na = |what: &str| {
        Err(format!(
            "'{what}' needs a world-graph session; on a .blend session use put, set mass/material/role/friction/restitution, or rule"
        ))
    };
    match s {
        Stmt::Put {
            target: Target::Path { path, .. },
            rel,
            other,
            args,
            ..
        } => {
            let gap = args
                .iter()
                .find(|a| a.key == "gap")
                .map(|a| num_si(&a.val, Dim::LENGTH))
                .transpose()?;
            let call = match (rel.as_str(), gap) {
                ("on", _) => format!("on({other})"),
                ("in", _) => format!("in({other})"),
                ("against", g) => format!("against({other}, {})", g.unwrap_or_else(|| "0".into())),
                ("beside", g) => format!("beside({other}, {})", g.unwrap_or_else(|| "0.05".into())),
                ("near", g) => format!("near({other}, {})", g.unwrap_or_else(|| "0.2".into())),
                ("facing", _) => format!("facing({other}, 0)"),
                (r, _) => return na(&format!("put … {r}")),
            };
            Ok(format!("place {path} {call}"))
        }
        Stmt::Set {
            target: Target::Path { path, .. },
            assigns,
        } => {
            let mut v = Vec::new();
            for a in assigns {
                v.push(set_one(path, a)?);
            }
            Ok(format!("set {}", v.join(" ")))
        }
        Stmt::Rule { assigns } => {
            let mut v = Vec::new();
            for a in assigns {
                v.push(match a.key.as_str() {
                    "gravity" => match &a.val {
                        Value::Vec { .. } => {
                            let (xs, d) = a.val.si_vec().ok_or("gravity=(x,y,z)m/s2")?;
                            if d != Dim::ACCEL || xs.len() != 3 {
                                return Err("gravity takes m/s2".into());
                            }
                            format!(
                                "gravity=({},{},{})",
                                units::num(xs[0]),
                                units::num(xs[1]),
                                units::num(xs[2])
                            )
                        }
                        v => format!("gravity={}", num_si(v, Dim::ACCEL)?),
                    },
                    "seed" | "fps" => format!("{}={}", a.key, num_si(&a.val, Dim::NONE)?),
                    k => return na(&format!("rule {k}")),
                });
            }
            Ok(format!("set {}", v.join(" ")))
        }
        other => na(other.head()),
    }
}

fn set_one(path: &str, a: &Assign) -> Result<String, String> {
    if a.dist {
        return Err("distributions need a world-graph session".into());
    }
    let v = match a.key.as_str() {
        "mass" => match a.val.word() {
            Some("auto") => "auto".to_string(),
            _ => num_si(&a.val, Dim::MASS)?,
        },
        "friction" | "restitution" => num_si(&a.val, Dim::NONE)?,
        "material" | "role" => a.val.word().ok_or("a word")?.to_string(),
        k => {
            return Err(format!(
                "set {k} needs a world-graph session; on a .blend session: mass material role friction restitution"
            ))
        }
    };
    Ok(format!("{path}.{}={v}", a.key))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn translations() {
        assert_eq!(
            session_text("put mug on table")
                .and_then(Result::ok)
                .as_deref(),
            Some("place mug on(table)")
        );
        assert_eq!(
            session_text("set mug mass=350g material=ceramic")
                .and_then(Result::ok)
                .as_deref(),
            Some("set mug.mass=0.35 mug.material=ceramic")
        );
        assert_eq!(
            session_text("rule gravity=1.62m/s2 seed=7")
                .and_then(Result::ok)
                .as_deref(),
            Some("set gravity=1.62 seed=7")
        );
        assert!(matches!(session_text("drop mug"), Some(Err(_))));
        assert!(session_text("open x.blend").is_none());
    }
}
