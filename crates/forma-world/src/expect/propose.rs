//! Inference of candidate expectations.
use super::session::Candidate;
use super::Expectations;
use crate::query::Cx;

pub fn propose(_cx: &mut Cx, _ex: &Expectations, _n: usize) -> Vec<Candidate> {
    Vec::new()
}
