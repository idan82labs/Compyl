//! The World Graph, first slice (read side). See `docs/world/LANGUAGE.md` §2–§7 and
//! `docs/world/graph_slice1.md`.
//!
//! The world is held as a named, typed node store ([`store::Graph`]) with stable
//! hierarchical paths. Everything derived from it — bounds, counts, triangles, mass and
//! centre of mass, support and contact, open findings and the one-line summary of every node
//! — lives in a memoised layer ([`derive::Derived`]) keyed by node content hashes, so an edit
//! recomputes only what depends on it ([`derive::Counters`] proves it). Text is a projection
//! of the graph with a depth and a token budget ([`project`]); selectors address many nodes
//! in a few tokens and return handles ([`select`]); a [`session::GraphSession`] adds the
//! agent's revisions, journal (replayable), handles and salience memory, and answers the
//! `ask` / `world` texts of graph worlds ([`session::GraphSession::call`]).
//!
//! Modules:
//! - [`hash`]: stable 64-bit content hashing.
//! - [`store`]: node kinds, nodes, parameters, paths, globs, renames, suggestions.
//! - [`derive`]: memoised aggregates, support graph, findings, summary lines, counters.
//! - [`tokens`]: the token estimator every budget uses.
//! - [`project`]: `outline`, `tree`, `where is`, budget enforcement, salience.
//! - [`select`]: the selector grammar and evaluation.
//! - [`journal`]: low-level patch operations, inverses and replay.
//! - [`session`]: the graph session (revisions, journal, handles, looks, `brief`,
//!   `changed since`, dry runs) and its text tools.
//! - [`from_world`]: building a graph from today's world model (an ingested session world,
//!   with the `.blend` collection and parent hierarchy).
//! - [`gen`]: seeded benchmark worlds with planted defects (T28/T29).
//! - [`bench`]: the scripted reference agent and the T28/T29 measurements.
//! - [`surface`]: the `ask` verbs of graph queries inside an ordinary agent session.

pub mod bench;
pub mod derive;
pub mod from_world;
pub mod gen;
pub mod hash;
pub mod journal;
pub mod project;
pub mod select;
pub mod session;
pub mod store;
pub mod surface;
pub mod tokens;

pub use derive::{Counters, Derived, GFinding};

pub use store::{Graph, Kind, Node, NodeId, Params};
