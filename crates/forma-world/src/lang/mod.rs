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
//! - [`arch`]: archetypes and the defaults `make` picks.
//! - [`ops`]: lowered operations (graph ops + add/resize/rule), apply, undo, replay.
//! - [`place`]: placement (on, in, free spots, moves that carry what rests on a thing).
//! - [`session`]: [`LangSession`]: patches applied atomically, guards, dry runs, journal.
//! - [`diff`]: the consequence diff.
//! - [`registry`]: pass-through heads and the expectation hook other tracks fill.

pub mod arch;
pub mod asm;
pub mod ast;
pub mod card;
pub mod compat;
pub mod corpus;
pub mod diff;
pub mod errors;
pub mod import;
pub mod keys;
pub mod lex;
pub mod ops;
pub mod parse;
pub mod place;
pub mod registry;
pub mod session;
pub mod units;

pub use registry::{ExpectLine, ExpectLines, ExpectReport, Head, HeadCx, PatchView, Registry};
pub use session::{LEntry, LangSession};
