//! The token estimator every graph budget uses.
//!
//! The agent's own tokenizer is not available offline. Budgets are enforced against
//! [`estimate`], a deterministic piece count designed to be an **upper bound** of the public
//! `o200k_base` and `cl100k_base` tokenizers on graph replies: words, digit groups of three
//! (how both split numbers), every punctuation mark and every non-ASCII character counted on
//! their own. `graph_slice1.md` §4 gives the calibration against both tokenizers on the
//! benchmark's replies (ratio, worst case). The surface's older `approx_tokens` (chars / 4)
//! under-counts these replies by about 2× and is not used for budgets.

/// Estimated tokens of `s` (upper bound of o200k/cl100k on graph replies; see module docs).
pub fn estimate(s: &str) -> usize {
    let c: Vec<char> = s.chars().collect();
    let mut n = 0usize;
    let mut i = 0usize;
    while i < c.len() {
        let ch = c[i];
        if ch.is_ascii_alphabetic() {
            let st = i;
            let mut upper = 0usize;
            while i < c.len() && c[i].is_ascii_alphabetic() {
                if c[i].is_ascii_uppercase() {
                    upper += 1;
                }
                i += 1;
            }
            let len = i - st;
            n += if upper > 1 {
                // Upper-case codes (`UNSUPPORTED`) split into short pieces.
                1 + len / 3
            } else {
                1 + len.saturating_sub(1) / 6
            };
        } else if ch.is_ascii_digit() {
            let st = i;
            while i < c.len() && c[i].is_ascii_digit() {
                i += 1;
            }
            n += (i - st).div_ceil(3);
        } else if ch == ' ' {
            let st = i;
            while i < c.len() && c[i] == ' ' {
                i += 1;
            }
            // A single space joins the next word or mark, but not a number (both
            // tokenizers split digits without the space); a run is a piece.
            if i - st > 1 || (i < c.len() && c[i].is_ascii_digit()) {
                n += 1;
            }
        } else if ch.is_ascii() {
            n += 1;
            i += 1;
        } else {
            n += 2;
            i += 1;
        }
    }
    n
}

/// Splits a trailing ` budget=N` word off a tool text: `("mass(cup)", Some(80))` for
/// `mass(cup) budget=80`. Texts without it come back unchanged with `None`.
pub fn split_budget(text: &str) -> (&str, Option<usize>) {
    let t = text.trim_end();
    let (head, last) = match t.rfind(char::is_whitespace) {
        Some(i) => (&t[..i], &t[i + 1..]),
        None => ("", t),
    };
    match last
        .strip_prefix("budget=")
        .and_then(|v| v.parse::<usize>().ok())
    {
        Some(b) => (head.trim_end(), Some(b)),
        None => (text, None),
    }
}

/// Keeps `lines` (the first is the header, always kept) within `budget` estimated tokens
/// once joined with newlines plus a final newline; a cut ends with `cut(k)`, the number of
/// lines dropped, when it fits.
pub fn fit_lines(lines: Vec<String>, budget: usize, cut: impl Fn(usize) -> String) -> Vec<String> {
    let total: usize = lines.iter().map(|l| estimate(l) + 1).sum();
    if total <= budget || lines.is_empty() {
        return lines;
    }
    let mut out = Vec::new();
    let mut used = 0usize;
    let n = lines.len();
    for (k, l) in lines.into_iter().enumerate() {
        let c = estimate(&l) + 1;
        let tail = estimate(&cut(n - k)) + 1;
        if k > 0 && used + c + tail > budget {
            let t = cut(n - k);
            if used + estimate(&t) < budget {
                out.push(t);
            }
            break;
        }
        used += c;
        out.push(l);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn budget_split_and_fit() {
        assert_eq!(split_budget("mass(cup) budget=80"), ("mass(cup)", Some(80)));
        assert_eq!(split_budget("mass(cup)"), ("mass(cup)", None));
        let lines: Vec<String> = (0..50)
            .map(|k| format!(" line number {k} of many"))
            .collect();
        let v = fit_lines(lines, 60, |k| format!(" ...{k} more"));
        let text = format!("{}\n", v.join("\n"));
        assert!(estimate(&text) <= 60, "{text}");
        assert!(v.last().is_some_and(|l| l.contains("more")));
    }

    #[test]
    fn pieces() {
        assert_eq!(estimate(""), 0);
        assert_eq!(estimate("chair_12"), 3);
        assert_eq!(estimate("1234567"), 3);
        assert!(estimate("UNSUPPORTED") >= 4);
        assert_eq!(estimate("a\nb"), 3);
        // o200k and cl100k split the space off a number.
        assert_eq!(estimate(" 135"), 2);
        assert_eq!(estimate(" box"), 1);
    }
}
