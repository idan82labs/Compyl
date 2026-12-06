//! The registry other tracks fill: pass-through heads (`mate couple drive` — mech;
//! `expect` — expect; `profile sweep boss hole round split extrude` — model) and the
//! expectation lines of the consequence diff.
//!
//! Until a track registers a handler, its heads parse and are refused with a precise
//! `NOT_AVAILABLE` error naming the track — never a silent no-op.
//!
//! ```ignore
//! let mut s = LangSession::new(graph, rules);
//! s.reg.register("expect", Box::new(MyExpect::default()));      // a Head
//! s.reg.report(Box::new(MyExpectReport::default()));            // an ExpectReport
//! ```

use std::collections::BTreeMap;

use super::errors::LangError;
use super::ops::LOp;
use crate::graph::derive::Derived;
use crate::graph::store::{Graph, NodeId};

/// What a head handler sees when it lowers a statement.
pub struct HeadCx<'a> {
    pub g: &'a Graph,
    pub d: &'a mut Derived,
    /// The part a form statement belongs to (`make rod : …` followed by indented `hole …`),
    /// or `None` for a top-level statement. The part is made in the same patch, so it is
    /// named by path (it exists when the returned ops are applied, not while lowering).
    pub subject: Option<String>,
    /// The session revision the patch will create.
    pub rev: u64,
}

/// A statement head filled by another track. `lower` turns the text after the head word
/// into ops on the live graph (applied atomically with the rest of the patch) and may
/// return one short line for the consequence diff.
pub trait Head: Send {
    fn lower(
        &mut self,
        head: &str,
        rest: &str,
        cx: &mut HeadCx,
    ) -> Result<(Vec<LOp>, Option<String>), LangError>;
}

/// One expectation line for the consequence diff, with its salience (higher first; a
/// violated expectation should use ≥ 90 so it comes right after new FAIL findings).
#[derive(Clone, Debug, PartialEq)]
pub struct ExpectLine {
    pub salience: u32,
    pub text: String,
}

/// What the expect track contributes to a patch reply.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ExpectLines {
    /// Truth changes only (`WARN expect clear: … -> lift <= 8.4 mm`).
    pub lines: Vec<ExpectLine>,
    /// Expectations that hold after the patch.
    pub holding: usize,
    /// Expectations re-evaluated for this patch (the incremental-checking counter).
    pub rechecked: usize,
}

/// What the patch did, for an [`ExpectReport`].
pub struct PatchView<'a> {
    pub g: &'a Graph,
    pub d: &'a mut Derived,
    /// Nodes whose own parameters changed, were added, or were removed (dead ids).
    pub changed: &'a [NodeId],
    /// Nodes whose derived data was recomputed (`Derived::take_stale`).
    pub stale: &'a [NodeId],
    /// Revision after the patch (unchanged for a dry run).
    pub rev: u64,
    pub dry: bool,
}

/// The expect track's hook into the consequence diff. Called after every applied or
/// dry-run patch, before the reply is fitted to the budget.
pub trait ExpectReport: Send {
    fn after_patch(&mut self, v: &mut PatchView) -> ExpectLines;
}

/// A reserved head: its owning track, and its handler once registered.
type Slot = (&'static str, Option<Box<dyn Head>>);

/// Heads, their owning track, and handlers once registered.
pub struct Registry {
    heads: BTreeMap<String, Slot>,
    reports: Vec<Box<dyn ExpectReport>>,
}

/// Reserved heads and the track that fills each.
pub const OWNERS: [(&str, &str); 15] = [
    ("mate", "mech"),
    ("couple", "mech"),
    ("drive", "mech"),
    ("expect", "expect"),
    ("profile", "model"),
    ("sweep", "model"),
    ("boss", "model"),
    ("hole", "model"),
    ("round", "model"),
    ("split", "model"),
    ("extrude", "model"),
    ("cam", "mech"),
    ("spring", "mech"),
    ("chain", "mech"),
    ("connector", "mech"),
];

impl Default for Registry {
    fn default() -> Self {
        Self {
            heads: OWNERS
                .iter()
                .map(|(h, t)| ((*h).to_string(), (*t, None)))
                .collect(),
            reports: Vec::new(),
        }
    }
}

impl Registry {
    /// Registers a handler for a reserved head (or a new one, owned by `other`).
    pub fn register(&mut self, head: &str, h: Box<dyn Head>) {
        let owner = self.heads.get(head).map_or("other", |x| x.0);
        self.heads.insert(head.to_string(), (owner, Some(h)));
    }

    /// Adds an expectation reporter.
    pub fn report(&mut self, r: Box<dyn ExpectReport>) {
        self.reports.push(r);
    }

    pub fn is_head(&self, head: &str) -> bool {
        self.heads.contains_key(head)
    }

    /// Lowers a pass-through statement, or refuses it precisely.
    pub fn lower(
        &mut self,
        head: &str,
        rest: &str,
        cx: &mut HeadCx,
    ) -> Result<(Vec<LOp>, Option<String>), LangError> {
        match self.heads.get_mut(head) {
            Some((_, Some(h))) => h.lower(head, rest, cx),
            Some((owner, None)) => Err(LangError::new(
                "NOT_AVAILABLE",
                head,
                format!(
                    "'{head}' statements come with the {owner} track, not in this build yet; nothing applied"
                ),
            )),
            None => Err(LangError::new("UNKNOWN_HEAD", head, format!("no verb '{head}'"))),
        }
    }

    /// Runs every expectation reporter.
    pub fn expectations(&mut self, v: &mut PatchView) -> ExpectLines {
        let mut out = ExpectLines::default();
        for r in &mut self.reports {
            let l = r.after_patch(v);
            out.lines.extend(l.lines);
            out.holding += l.holding;
            out.rechecked += l.rechecked;
        }
        out.lines.sort_by_key(|b| std::cmp::Reverse(b.salience));
        out
    }
}
