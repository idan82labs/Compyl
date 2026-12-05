//! The agent surface: a persistent [`Session`] and the tools an agent calls.
//!
//! One entry point, [`call`]: `call(&mut session, "world", "open shot.blend")` returns a
//! [`Reply`] with compact text (the product: header line, FAIL lines, WARN lines, answers;
//! silent when clean), the same content as JSON, and an ok flag. The CLI
//! (`forma-world <tool> <text…>`) and the MCP server are thin shells around it.
//!
//! Tools: `world` (open, show, set, place, check), `ask` (read-only questions), `act`
//! (character actions and prop simulation, written to the working copy and read back),
//! `shot` (camera, light, preflight, proof and final renders) and `tx` (change list,
//! revert, checkpoints). The agent-facing reference is `docs/world/SPEC.md` ([`SPEC`]); a
//! test parses every example in it. [`crate::mcp`] serves the same tools over MCP.

pub mod names;
pub mod parse;
pub mod reply;
pub mod session;

pub mod act;
mod ask;
mod common;
pub mod shot;
pub mod tx;
mod world;

use std::time::Instant;

use serde_json::json;

pub use ask::QUERIES;
pub use reply::Reply;
pub use session::Session;

/// The agent-facing reference (`forma-world spec`).
pub const SPEC: &str = include_str!("../../../../docs/world/SPEC.md");

/// Tools available now, and tools reserved for later tracks.
pub const TOOLS: [&str; 5] = ["world", "ask", "act", "shot", "tx"];
pub const RESERVED_TOOLS: [&str; 0] = [];

/// Approximate token count used for budgets: characters / 4, rounded up.
pub fn approx_tokens(s: &str) -> usize {
    s.chars().count().div_ceil(4)
}

/// Runs one tool call against the session, saves the session and appends to its log.
pub fn call(s: &mut Session, tool: &str, text: &str) -> Reply {
    let t0 = Instant::now();
    let (out, uncapped) = match tool {
        "world" => (world::run(s, text), false),
        "ask" => ask::run(s, text),
        "act" => act::run(s, text),
        "tx" => (tx::run(s, text), false),
        "shot" => (shot::run(s, text), false),
        t => {
            let mut o = reply::Out::new(t);
            o.header = format!("{} r{}", t.to_ascii_uppercase(), s.state.revision);
            if RESERVED_TOOLS.contains(&t) {
                o.fail(
                    "NOT_AVAILABLE",
                    vec![format!(
                        "the '{t}' tool is not in this build yet; tools: {}",
                        TOOLS.join(", ")
                    )],
                    json!({}),
                );
            } else {
                o.fail(
                    "UNKNOWN_TOOL",
                    vec![format!(
                        "no tool '{t}'{}; tools: {}",
                        names::hint(t, TOOLS.iter().chain(RESERVED_TOOLS.iter()).copied()),
                        TOOLS.join(", ")
                    )],
                    json!({}),
                );
            }
            (o, false)
        }
    };
    let reply = out.render(uncapped);
    s.state.calls += 1;
    let dur = t0.elapsed().as_secs_f64() * 1000.0;
    // The session directory may be unusable (read-only, deleted); the reply still stands.
    let _ = s.save();
    let _ = s.log(&json!({
        "tool": tool,
        "text": text,
        "revision": s.state.revision,
        "duration_ms": (dur * 1000.0).round() / 1000.0,
        "ok": reply.ok,
        "codes": out.codes(),
        "push_ids": out.pushes,
        "tokens": approx_tokens(&reply.text),
    }));
    reply
}
