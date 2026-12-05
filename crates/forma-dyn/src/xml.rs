//! A minimal XML reader for MJCF and URDF: elements, attributes, comments, processing
//! instructions, CDATA and the five predefined entities. Text content is kept but not
//! interpreted. No DTDs, no namespaces (a prefix stays part of the name).

use crate::{DynError, Result};

/// One XML element.
#[derive(Clone, Debug, Default)]
pub struct Element {
    pub name: String,
    pub attrs: Vec<(String, String)>,
    pub children: Vec<Element>,
    pub text: String,
    /// 1-based source line of the opening tag.
    pub line: usize,
}

impl Element {
    pub fn attr(&self, key: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    pub fn children_named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Element> + 'a {
        self.children.iter().filter(move |c| c.name == name)
    }
}

struct Parser<'a> {
    s: &'a [u8],
    i: usize,
    line: usize,
    file: &'a str,
}

/// Parse a document and return its root element.
pub fn parse(text: &str, file: &str) -> Result<Element> {
    let mut p = Parser {
        s: text.as_bytes(),
        i: 0,
        line: 1,
        file,
    };
    p.skip_misc()?;
    if p.i >= p.s.len() {
        return Err(p.err("empty document"));
    }
    let root = p.element()?;
    p.skip_misc()?;
    if p.i < p.s.len() {
        return Err(p.err("content after the root element"));
    }
    Ok(root)
}

impl Parser<'_> {
    fn err(&self, msg: &str) -> DynError {
        DynError::Parse(format!("{}:{}: {}", self.file, self.line, msg))
    }

    fn peek(&self) -> Option<u8> {
        self.s.get(self.i).copied()
    }

    fn starts(&self, pat: &str) -> bool {
        self.s[self.i..].starts_with(pat.as_bytes())
    }

    fn bump(&mut self) {
        if self.s[self.i] == b'\n' {
            self.line += 1;
        }
        self.i += 1;
    }

    fn skip_ws(&mut self) {
        while let Some(c) = self.peek() {
            if c.is_ascii_whitespace() {
                self.bump();
            } else {
                break;
            }
        }
    }

    fn skip_until(&mut self, pat: &str) -> Result<()> {
        while self.i < self.s.len() {
            if self.starts(pat) {
                for _ in 0..pat.len() {
                    self.bump();
                }
                return Ok(());
            }
            self.bump();
        }
        Err(self.err(&format!("unterminated construct, expected '{pat}'")))
    }

    /// Skip whitespace, comments, processing instructions and a DOCTYPE.
    fn skip_misc(&mut self) -> Result<()> {
        loop {
            self.skip_ws();
            if self.starts("<!--") {
                self.skip_until("-->")?;
            } else if self.starts("<?") {
                self.skip_until("?>")?;
            } else if self.starts("<!DOCTYPE") {
                self.skip_until(">")?;
            } else {
                return Ok(());
            }
        }
    }

    fn name(&mut self) -> Result<String> {
        let start = self.i;
        while let Some(c) = self.peek() {
            if c.is_ascii_alphanumeric() || matches!(c, b'_' | b'-' | b'.' | b':') {
                self.bump();
            } else {
                break;
            }
        }
        if start == self.i {
            return Err(self.err("expected a name"));
        }
        Ok(String::from_utf8_lossy(&self.s[start..self.i]).into_owned())
    }

    fn element(&mut self) -> Result<Element> {
        if self.peek() != Some(b'<') {
            return Err(self.err("expected '<'"));
        }
        let line = self.line;
        self.bump();
        let name = self.name()?;
        let mut el = Element {
            name,
            line,
            ..Default::default()
        };
        loop {
            self.skip_ws();
            match self.peek() {
                Some(b'/') => {
                    self.bump();
                    if self.peek() != Some(b'>') {
                        return Err(self.err("expected '>' after '/'"));
                    }
                    self.bump();
                    return Ok(el);
                }
                Some(b'>') => {
                    self.bump();
                    break;
                }
                Some(_) => {
                    let key = self.name()?;
                    self.skip_ws();
                    if self.peek() != Some(b'=') {
                        return Err(self.err(&format!("attribute '{key}' without a value")));
                    }
                    self.bump();
                    self.skip_ws();
                    let q = self.peek().ok_or_else(|| self.err("unexpected end"))?;
                    if q != b'"' && q != b'\'' {
                        return Err(self.err("attribute value must be quoted"));
                    }
                    self.bump();
                    let start = self.i;
                    while self.peek().is_some_and(|c| c != q) {
                        self.bump();
                    }
                    if self.peek().is_none() {
                        return Err(self.err("unterminated attribute value"));
                    }
                    let raw = String::from_utf8_lossy(&self.s[start..self.i]).into_owned();
                    self.bump();
                    if el.attrs.iter().any(|(k, _)| *k == key) {
                        return Err(self.err(&format!("duplicate attribute '{key}'")));
                    }
                    el.attrs.push((key, unescape(&raw)));
                }
                None => return Err(self.err("unexpected end inside a tag")),
            }
        }
        // content
        loop {
            if self.i >= self.s.len() {
                return Err(self.err(&format!("element <{}> is not closed", el.name)));
            }
            if self.starts("<!--") {
                self.skip_until("-->")?;
            } else if self.starts("<![CDATA[") {
                let start = self.i + 9;
                self.skip_until("]]>")?;
                el.text
                    .push_str(&String::from_utf8_lossy(&self.s[start..self.i - 3]));
            } else if self.starts("<?") {
                self.skip_until("?>")?;
            } else if self.starts("</") {
                self.bump();
                self.bump();
                let close = self.name()?;
                if close != el.name {
                    return Err(self.err(&format!(
                        "closing tag </{close}> does not match <{}>",
                        el.name
                    )));
                }
                self.skip_ws();
                if self.peek() != Some(b'>') {
                    return Err(self.err("expected '>'"));
                }
                self.bump();
                return Ok(el);
            } else if self.peek() == Some(b'<') {
                let child = self.element()?;
                el.children.push(child);
            } else {
                let start = self.i;
                while self.peek().is_some_and(|c| c != b'<') {
                    self.bump();
                }
                el.text
                    .push_str(&unescape(&String::from_utf8_lossy(&self.s[start..self.i])));
            }
        }
    }
}

fn unescape(s: &str) -> String {
    if !s.contains('&') {
        return s.to_string();
    }
    s.replace("&lt;", "<")
        .replace("&gt;", ">")
        .replace("&quot;", "\"")
        .replace("&apos;", "'")
        .replace("&amp;", "&")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_nested_elements_and_comments() {
        let doc = "<?xml version=\"1.0\"?>\n<!-- c -->\n<a x='1' y=\"a&amp;b\"><b/><!--x--><c z=\"2\">t</c></a>";
        let r = parse(doc, "t").expect("parse");
        assert_eq!(r.name, "a");
        assert_eq!(r.attr("y"), Some("a&b"));
        assert_eq!(r.children.len(), 2);
        assert_eq!(r.children[1].text, "t");
        assert_eq!(r.children[1].line, 3);
    }

    #[test]
    fn rejects_mismatched_tags() {
        assert!(parse("<a><b></a>", "t").is_err());
    }
}
