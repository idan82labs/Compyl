//! Requirements from prose.
use super::session::Candidate;
use crate::query::Cx;

pub fn from_prose(_cx: &mut Cx, _text: &str) -> (Vec<Candidate>, Vec<String>) {
    (Vec::new(), Vec::new())
}
