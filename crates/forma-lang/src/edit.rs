//! Delta edits of a program: change one parameter or one part without resending the program.
//!
//! Edit lines (one per line, `#` / `//` comments ignored):
//! - `set NAME = expr` — new value for a `param` (its `in lo..hi` range is kept) or the
//!   right-hand side of the statement that defines `NAME`.
//! - `NAME = ...`, `param NAME = ...`, `def NAME(...) = ...` — replaces the statement that
//!   defines `NAME` in place (the last one if several do), or appends it when nothing does.
//! - `drop NAME` — removes every statement that defines `NAME`.
//!
//! Statements are located by their source lines (a statement may continue over lines that
//! start with `|` or sit inside brackets).

/// A program's statements as source line ranges, with the name each one defines.
struct Span {
    first: usize,
    last: usize,
    defines: Option<String>,
}

/// Lines of `src` grouped into statements (0-based, inclusive), following the same rules as
/// the tokenizer: open brackets and lines starting with `|` continue a statement.
fn statement_spans(lines: &[&str]) -> Vec<Span> {
    let mut out: Vec<Span> = Vec::new();
    let mut depth: i64 = 0;
    for (i, raw) in lines.iter().enumerate() {
        let code = strip_comment(raw);
        let t = code.trim();
        if t.is_empty() {
            continue;
        }
        let continues = depth > 0 || t.starts_with('|');
        match (continues, out.last_mut()) {
            (true, Some(last)) => last.last = i,
            _ => out.push(Span {
                first: i,
                last: i,
                defines: defined_name(t),
            }),
        }
        for c in code.chars() {
            match c {
                '(' | '[' => depth += 1,
                ')' | ']' => depth -= 1,
                _ => {}
            }
        }
        if depth < 0 {
            depth = 0;
        }
    }
    out
}

fn strip_comment(line: &str) -> String {
    let mut out = String::new();
    let mut in_str: Option<char> = None;
    let cs: Vec<char> = line.chars().collect();
    let mut i = 0;
    while i < cs.len() {
        let c = cs[i];
        if let Some(q) = in_str {
            if c == q {
                in_str = None;
            }
        } else if c == '"' || c == '\'' {
            in_str = Some(c);
        } else if c == '#' || (c == '/' && cs.get(i + 1) == Some(&'/')) {
            break;
        }
        out.push(c);
        i += 1;
    }
    out
}

/// The name a statement's first line defines (`x = `, `param x = `, `def x(`).
fn defined_name(t: &str) -> Option<String> {
    let word = |s: &str| -> Option<(String, String)> {
        let s = s.trim_start();
        let n: String = s
            .chars()
            .take_while(|c| c.is_ascii_alphanumeric() || *c == '_')
            .collect();
        if n.is_empty() || n.chars().next().is_some_and(|c| c.is_ascii_digit()) {
            return None;
        }
        Some((n.clone(), s[n.len()..].to_string()))
    };
    let (first, rest) = word(t)?;
    if first == "def" || first == "param" {
        let (n, rest2) = word(&rest)?;
        let r = rest2.trim_start();
        if (first == "def" && r.starts_with('(')) || (first == "param" && r.starts_with('=')) {
            return Some(n);
        }
        return None;
    }
    let r = rest.trim_start();
    (r.starts_with('=') && !r.starts_with("==")).then_some(first)
}

/// What an edit did, for the reply.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct EditSummary {
    pub replaced: Vec<String>,
    pub appended: Vec<String>,
    pub dropped: Vec<String>,
}

/// Applies edit lines to `src` and returns the new program.
pub fn apply_edits(src: &str, edits: &str) -> Result<(String, EditSummary), String> {
    let mut lines: Vec<String> = src.lines().map(str::to_string).collect();
    let mut sum = EditSummary::default();
    // Edits may themselves span lines (a replacement part with `|` continuations).
    let edit_lines: Vec<&str> = edits.lines().collect();
    let edit_spans = statement_spans(&edit_lines);
    for es in &edit_spans {
        let text: Vec<&str> = edit_lines[es.first..=es.last].to_vec();
        let head = strip_comment(text[0]);
        let t = head.trim();
        let line_no = es.first + 1;
        let refs: Vec<&str> = lines.iter().map(String::as_str).collect();
        let spans = statement_spans(&refs);
        let find_last = |name: &str| {
            spans
                .iter()
                .rev()
                .find(|s| s.defines.as_deref() == Some(name))
                .map(|s| (s.first, s.last))
        };
        if let Some(rest) = t.strip_prefix("set ") {
            let (name, expr) = rest.split_once('=').ok_or(format!(
                "edit line {line_no}: 'set' needs '='; fix: set NAME = value"
            ))?;
            let name = name.trim();
            let expr = expr.trim();
            if text.len() > 1 || expr.is_empty() {
                return Err(format!(
                    "edit line {line_no}: set takes one value on one line; fix: set {name} = value"
                ));
            }
            let (a, b) = find_last(name).ok_or(format!(
                "edit line {line_no}: nothing defines '{name}'; fix: add it with `param {name} = {expr}` or `{name} = ...`"
            ))?;
            let first = strip_comment(&lines[a]);
            let is_param = first.trim_start().starts_with("param");
            let keep_range = if is_param {
                // ` in lo..hi` after the value, if present.
                let joined = first.clone();
                joined
                    .find(" in ")
                    .map(|k| joined[k..].trim_end().to_string())
            } else {
                None
            };
            if b > a && !is_param {
                // Multi-line definition: replace its right-hand side entirely.
                lines.drain(a + 1..=b);
            }
            let lead = if is_param {
                format!("param {name} = ")
            } else {
                format!("{name} = ")
            };
            lines[a] = format!("{lead}{expr}{}", keep_range.unwrap_or_default());
            sum.replaced.push(name.to_string());
            continue;
        }
        if let Some(rest) = t.strip_prefix("drop ") {
            let name = rest.trim();
            let targets: Vec<(usize, usize)> = spans
                .iter()
                .filter(|s| s.defines.as_deref() == Some(name))
                .map(|s| (s.first, s.last))
                .collect();
            if targets.is_empty() {
                return Err(format!("edit line {line_no}: nothing defines '{name}'; fix: check the name (look lists the parts)"));
            }
            for (a, b) in targets.into_iter().rev() {
                lines.drain(a..=b);
            }
            sum.dropped.push(name.to_string());
            continue;
        }
        let Some(name) = es.defines.clone() else {
            return Err(format!(
                "edit line {line_no}: '{t}' is not an edit; fix: use `set NAME = value`, `NAME = ...` (replace or add a part) or `drop NAME`"
            ));
        };
        let new_lines: Vec<String> = text.iter().map(|s| s.to_string()).collect();
        match find_last(&name) {
            Some((a, b)) => {
                lines.splice(a..=b, new_lines);
                sum.replaced.push(name);
            }
            None => {
                lines.extend(new_lines);
                sum.appended.push(name);
            }
        }
    }
    let mut out = lines.join("\n");
    out.push('\n');
    Ok((out, sum))
}

#[cfg(test)]
mod tests {
    use super::*;

    const SRC: &str = "units(\"mm\")\nparam d = 90mm in 70mm..120mm\nbody = cyl(d / 2, 80)\n  | shell(2)\nlid = cyl(d / 2, 3) | on(body)\n";

    #[test]
    fn set_keeps_param_range() {
        let (out, s) = apply_edits(SRC, "set d = 95mm").unwrap();
        assert!(out.contains("param d = 95mm in 70mm..120mm"), "{out}");
        assert_eq!(s.replaced, vec!["d"]);
    }

    #[test]
    fn replace_multiline_part_and_append_and_drop() {
        let (out, s) = apply_edits(
            SRC,
            "body = cyl(d / 2, 90)\n  | shell(3)\nknob = sphere(5) | on(lid)\ndrop lid",
        )
        .unwrap();
        assert!(
            out.contains("body = cyl(d / 2, 90)\n  | shell(3)\n"),
            "{out}"
        );
        assert!(!out.contains("shell(2)"));
        assert!(!out.contains("lid = "), "{out}");
        assert!(out.trim_end().ends_with("knob = sphere(5) | on(lid)"));
        assert_eq!(
            (s.replaced.len(), s.appended.len(), s.dropped.len()),
            (1, 1, 1)
        );
    }

    #[test]
    fn bad_edits_say_how() {
        let e = apply_edits(SRC, "set nothing = 3").unwrap_err();
        assert!(e.contains("fix:"), "{e}");
        let e = apply_edits(SRC, "box(1,1,1)").unwrap_err();
        assert!(e.contains("fix:"), "{e}");
    }
}
