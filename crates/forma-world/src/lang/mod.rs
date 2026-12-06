//! The write side of the World Graph language (`docs/world/LANGUAGE.md` §4, §7–§9;
//! `docs/world/lang.md`): one small grammar for making and changing worlds, patches applied
//! atomically against a graph session, and the consequence diff as the reply.
//!
//! Modules:
//! - [`units`]: the unit table, compound units, dimensions, SI conversion.
//! - [`lex`]: statement splitting (`;`, new lines, comments, indented children) and tokens.
//! - [`ast`]: statements, values, selectors, and the canonical printer.
//! - [`parse`]: the hand-written parser with repairs.
//! - [`errors`]: errors that carry a corrected statement (≤ 60 tokens).
//! - [`keys`]: parameter keys, their dimensions and typical values.

pub mod ast;
pub mod errors;
pub mod keys;
pub mod lex;
pub mod parse;
pub mod units;
