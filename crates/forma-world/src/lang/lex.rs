//! Statement splitting and the lexer, with line/column spans.
//!
//! A patch is split into statements at `;` and newlines outside quotes and parentheses.
//! `#` starting a token comments out the rest of its line. A line that starts with
//! whitespace right after a `make` line belongs to that `make` (form statements of a part,
//! LANGUAGE.md §4) and is kept as one of its children.

/// Where something is in the agent's text: 1-based line and column, length in characters.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Span {
    pub line: u32,
    pub col: u32,
    pub len: u32,
}

/// One raw statement: its text, where it starts, and its continuation lines.
#[derive(Clone, Debug, PartialEq)]
pub struct Raw {
    pub text: String,
    pub line: u32,
    pub col: u32,
    pub children: Vec<(u32, String)>,
}

/// Removes a `#` comment: a `#` at the start of a token (line start or after whitespace),
/// outside quotes.
fn strip_comment(line: &str) -> &str {
    let mut quote: Option<char> = None;
    let mut prev_ws = true;
    for (i, c) in line.char_indices() {
        match quote {
            Some(q) => {
                if c == q {
                    quote = None;
                }
            }
            None => {
                if c == '"' {
                    quote = Some(c);
                } else if c == '#' && prev_ws {
                    return &line[..i];
                }
            }
        }
        prev_ws = c.is_whitespace() || c == ';';
    }
    line
}

/// Splits a patch into statements (see module docs).
pub fn split(text: &str) -> Vec<Raw> {
    let mut out: Vec<Raw> = Vec::new();
    let mut last_make = false;
    let mut make_indent = 0usize;
    for (li, full) in text.split('\n').enumerate() {
        let line_no = li as u32 + 1;
        let line = strip_comment(full.trim_end_matches('\r'));
        if line.trim().is_empty() {
            continue;
        }
        let ind = line.len() - line.trim_start().len();
        // Lines indented under a `make` belong to it (a `make` among them too: a scope block).
        if ind > make_indent && last_make {
            if let Some(m) = out.last_mut() {
                for piece in split_line(line) {
                    m.children.push((line_no, piece.1.trim().to_string()));
                }
                continue;
            }
        }
        for (col, piece) in split_line(line) {
            let t = piece.trim();
            if t.is_empty() {
                continue;
            }
            let lead = piece.len() - piece.trim_start().len();
            last_make = t.starts_with("make ") || t == "make";
            make_indent = ind;
            out.push(Raw {
                text: t.to_string(),
                line: line_no,
                col: (col + lead) as u32 + 1,
                children: Vec::new(),
            });
        }
    }
    out
}

/// Pieces of one line split at `;` outside quotes and parentheses: `(char column, text)`.
fn split_line(line: &str) -> Vec<(usize, String)> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut start = 0usize;
    let mut quote = false;
    let mut depth = 0i32;
    for (k, c) in line.chars().enumerate() {
        if quote {
            cur.push(c);
            if c == '"' {
                quote = false;
            }
            continue;
        }
        match c {
            '"' => {
                quote = true;
                cur.push(c);
            }
            '(' => {
                depth += 1;
                cur.push(c);
            }
            ')' => {
                depth -= 1;
                cur.push(c);
            }
            ';' if depth <= 0 => {
                out.push((start, std::mem::take(&mut cur)));
                start = k + 1;
            }
            _ => cur.push(c),
        }
    }
    out.push((start, cur));
    out
}

/// A token.
#[derive(Clone, Debug, PartialEq)]
pub enum Tok {
    /// Names, paths, globs, keywords, handles: `kitchen/chair_*`, `@q7`, `bolts[3]`.
    Word(String),
    /// A number with an optional glued unit, as written (`75`, `75cm`, `9.81m/s2`).
    Num {
        n: f64,
        unit: Option<String>,
    },
    Str(String),
    /// `= ~ : , ( ) > < >= <= != == & && | += ..`
    Sym(&'static str),
}

/// A token with its span (1-based column within the statement's line).
#[derive(Clone, Debug, PartialEq)]
pub struct Lexed {
    pub tok: Tok,
    pub span: Span,
    /// The exact source text.
    pub raw: String,
    /// No whitespace before it.
    pub glued: bool,
}

/// A lexing error: column and message.
#[derive(Clone, Debug, PartialEq)]
pub struct LexError {
    pub col: u32,
    pub msg: String,
}

pub fn word_char(c: char) -> bool {
    c.is_alphanumeric()
        || matches!(
            c,
            '_' | '.' | '/' | '*' | '?' | '[' | ']' | '-' | '@' | '\''
        )
}

fn word_start(c: char) -> bool {
    c.is_alphabetic() || matches!(c, '_' | '/' | '*' | '?' | '@' | '.')
}

const SYMS: [&str; 16] = [
    ">=", "<=", "!=", "==", "&&", "+=", "=", "~", ":", ",", "(", ")", ">", "<", "&", "|",
];

/// Lexes one statement. `line`/`col0` place it in the patch.
pub fn lex(src: &str, line: u32, col0: u32) -> Result<Vec<Lexed>, LexError> {
    let cs: Vec<char> = src.chars().collect();
    let mut out = Vec::new();
    let mut i = 0usize;
    let mut glued = false;
    let span = |a: usize, b: usize| Span {
        line,
        col: col0 + a as u32,
        len: (b - a) as u32,
    };
    while i < cs.len() {
        let c = cs[i];
        if c.is_whitespace() {
            glued = false;
            i += 1;
            continue;
        }
        let a = i;
        // `40x30x20cm`: an `x` glued between numbers separates sizes.
        let after_num = glued
            && matches!(
                out.last(),
                Some(Lexed {
                    tok: Tok::Num { unit: None, .. },
                    ..
                })
            );
        let tok = if c == '.' && cs.get(i + 1) == Some(&'.') {
            i += 2;
            Tok::Sym("..")
        } else if c == 'x'
            && after_num
            && cs
                .get(i + 1)
                .is_some_and(|n| n.is_ascii_digit() || *n == '.')
        {
            i += 1;
            Tok::Word("x".into())
        } else if c == '"' {
            i += 1;
            let s0 = i;
            while i < cs.len() && cs[i] != '"' {
                i += 1;
            }
            if i >= cs.len() {
                return Err(LexError {
                    col: col0 + a as u32,
                    msg: "unterminated string (missing \")".into(),
                });
            }
            let s: String = cs[s0..i].iter().collect();
            i += 1;
            Tok::Str(s)
        } else if c.is_ascii_digit()
            || ((c == '-' || c == '+' || c == '.')
                && cs.get(i + 1).is_some_and(|n| n.is_ascii_digit())
                && !(c == '.' && i > 0 && word_char(cs[i - 1]) && glued))
        {
            if c == '-' || c == '+' {
                i += 1;
            }
            while i < cs.len() && (cs[i].is_ascii_digit() || cs[i] == '.') {
                // `40..60deg` is a range: stop at `..`.
                if cs[i] == '.' && cs.get(i + 1) == Some(&'.') {
                    break;
                }
                i += 1;
            }
            if i < cs.len()
                && (cs[i] == 'e' || cs[i] == 'E')
                && cs.get(i + 1).is_some_and(|n| {
                    n.is_ascii_digit()
                        || ((*n == '-' || *n == '+')
                            && cs.get(i + 2).is_some_and(char::is_ascii_digit))
                })
            {
                i += 2;
                while i < cs.len() && cs[i].is_ascii_digit() {
                    i += 1;
                }
            }
            let num: String = cs[a..i].iter().collect();
            // `40x30…`: the number ends before a glued size separator.
            if cs.get(i) == Some(&'x')
                && cs
                    .get(i + 1)
                    .is_some_and(|n| n.is_ascii_digit() || *n == '.')
            {
                let n: f64 = num.parse().map_err(|_| LexError {
                    col: col0 + a as u32,
                    msg: format!("'{num}' is not a number"),
                })?;
                out.push(Lexed {
                    tok: Tok::Num { n, unit: None },
                    span: span(a, i),
                    raw: num,
                    glued,
                });
                glued = true;
                continue;
            }
            let u0 = i;
            while i < cs.len() && (super::units::unit_char(cs[i]) || cs[i] == '_') {
                i += 1;
            }
            let suffix: String = cs[u0..i].iter().collect();
            // A name that starts with digits (`3d_print`, `2nd`) stays a word when it has
            // an underscore or continues with word characters a unit never has.
            if suffix.contains('_')
                || (i < cs.len() && word_char(cs[i]) && cs[i] != '.' && cs[i] != '-')
            {
                while i < cs.len() && word_char(cs[i]) {
                    i += 1;
                }
                Tok::Word(cs[a..i].iter().collect())
            } else {
                let n: f64 = num.parse().map_err(|_| LexError {
                    col: col0 + a as u32,
                    msg: format!("'{num}' is not a number"),
                })?;
                Tok::Num {
                    n,
                    unit: (!suffix.is_empty()).then_some(suffix),
                }
            }
        } else if word_start(c) || c.is_alphanumeric() {
            while i < cs.len() && word_char(cs[i]) {
                i += 1;
            }
            // A trailing `.` is punctuation, not part of the name.
            while i > a + 1 && cs[i - 1] == '.' {
                i -= 1;
            }
            Tok::Word(cs[a..i].iter().collect())
        } else {
            let rest: String = cs[i..cs.len().min(i + 2)].iter().collect();
            match SYMS.iter().find(|s| rest.starts_with(**s)) {
                Some(s) => {
                    i += s.chars().count();
                    Tok::Sym(s)
                }
                None => {
                    return Err(LexError {
                        col: col0 + a as u32,
                        msg: format!("unexpected character '{c}'"),
                    })
                }
            }
        };
        out.push(Lexed {
            tok,
            span: span(a, i),
            raw: cs[a..i].iter().collect(),
            glued,
        });
        glued = true;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splits_and_lexes() {
        let r =
            split("set a h=1m; put a on b # c\nmake r : rod\n  hole x d=2mm ; round all\ndrop a");
        assert_eq!(r.len(), 4);
        assert_eq!(r[2].children.len(), 2);
        assert_eq!(r[3].line, 4);
        let t = lex("set k/c_* h=75cm d~normal(1m,2mm)", 1, 1).expect("lex");
        assert!(matches!(&t[2].tok, Tok::Word(w) if w == "h"));
        assert!(matches!(&t[4].tok, Tok::Num { n, unit: Some(u) } if *n == 75.0 && u == "cm"));
        let t = lex("x=-40..40deg 3d_box 12m2 1e-3", 1, 1).expect("lex");
        assert!(matches!(&t[2].tok, Tok::Num { n, .. } if *n == -40.0));
        assert!(matches!(&t[4].tok, Tok::Num { n, unit: Some(u) } if *n == 40.0 && u == "deg"));
        assert!(matches!(&t[5].tok, Tok::Word(w) if w == "3d_box"));
        assert!(matches!(&t[6].tok, Tok::Num { unit: Some(u), .. } if u == "m2"));
    }
}
