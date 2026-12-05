//! `forma-world mcp`: the five agent tools over MCP (JSON-RPC 2.0, one message per line on
//! stdio).
//!
//! Tools `world`, `ask`, `act`, `shot`, `tx` each take `{text, session?, seed?, json?}` and
//! return the same reply text as the CLI (or its JSON with `json: true`), plus the absolute
//! paths of any images a call produced (`shot render(proof)`). `forma-world spec` is served
//! as the resource `forma-world://spec` and the prompt `forma-world-spec`.
//!
//! Sessions stay open between calls (one Blender worker per session), keyed by directory.
//! Session resolution matches the CLI: the `session` argument, else the server's
//! `--session`, else `world open <file>` picks `.forma-world/<stem>/` under the server's
//! working directory, else the current session there.

use std::collections::BTreeMap;
use std::io::{BufRead, Write};
use std::path::{Path, PathBuf};

use serde_json::{json, Value};

use crate::surface::{self, Session, SPEC, TOOLS};

pub const PROTOCOL_VERSION: &str = "2025-06-18";
pub const SPEC_URI: &str = "forma-world://spec";
pub const SPEC_PROMPT: &str = "forma-world-spec";

/// Tool descriptions (their total is budgeted: see `tests/mcp_server.rs`).
pub const DESCRIPTIONS: [(&str, &str); 5] = [
    (
        "world",
        "Open a .blend (edits go to a working copy; the file is never changed), show, set \
         mass/material/role/gravity, place by relation (place mug on(table) near(lamp, 0.2)), \
         check. Replies: header, FAIL/WARN lines with literal `->` fix commands. Read resource \
         forma-world://spec first.",
    ),
    (
        "ask",
        "Read-only physics questions: mass(x) dims(x) where(x) stable() stable(sim, seeds=32) \
         settle() drop(x, z=1.5) predict(x, v=(2,0,0), t=2) los(cam, x) fits(x, shelf) \
         affordances(kind=seat).",
    ),
    (
        "act",
        "Character actions, planned, physics-linted, written and verified in Blender: \
         `hero: walk(to=chair) > sit(on=chair) > reach(R, mug)`; `props: simulate(t=5)`. \
         Options seed= n= variation= dry force. A clip with FAIL findings is not written \
         without force.",
    ),
    (
        "shot",
        "Camera and render: preflight; fix; frame(hero, medium); light(three_point); check; \
         render(proof) (contact sheet + coverage/exposure; image paths returned); \
         render(preview, frame=12); render(final, frames=1-48); status. renderer=auto|engine|blender \
         (auto: path-tracing engine where present unless it would approximate the look).",
    ),
    (
        "tx",
        "Every write is undoable: list; revert <id|last>; checkpoint <name>; restore <name>.",
    ),
];

/// Server options.
#[derive(Clone, Debug, Default)]
pub struct Options {
    /// Working directory for session resolution.
    pub cwd: PathBuf,
    /// Session used when a call names none (`forma-world mcp --session DIR`).
    pub session: Option<PathBuf>,
}

pub struct Server {
    opts: Options,
    sessions: BTreeMap<PathBuf, Session>,
}

fn input_schema() -> Value {
    json!({
        "type": "object",
        "properties": {
            "text": {"type": "string", "description": "The tool text, as in the spec."},
            "session": {"type": "string", "description": "Session directory (default: the last world open)."},
            "seed": {"type": "integer", "minimum": 0},
            "json": {"type": "boolean", "description": "Reply as JSON."}
        },
        "required": ["text"]
    })
}

/// The `tools/list` result.
pub fn tools() -> Value {
    Value::Array(
        DESCRIPTIONS
            .iter()
            .map(|(name, d)| json!({"name": name, "description": d, "inputSchema": input_schema()}))
            .collect(),
    )
}

impl Server {
    pub fn new(opts: Options) -> Self {
        Self {
            opts,
            sessions: BTreeMap::new(),
        }
    }

    /// Serves until `input` ends, then closes every session.
    pub fn serve(&mut self, input: impl BufRead, mut output: impl Write) -> std::io::Result<()> {
        for line in input.lines() {
            let line = line?;
            if line.trim().is_empty() {
                continue;
            }
            if let Some(resp) = self.handle_line(&line) {
                writeln!(output, "{resp}")?;
                output.flush()?;
            }
        }
        self.close();
        Ok(())
    }

    pub fn close(&mut self) {
        for s in self.sessions.values_mut() {
            s.close();
        }
        self.sessions.clear();
    }

    /// One JSON-RPC message in, at most one response out (none for notifications).
    pub fn handle_line(&mut self, line: &str) -> Option<Value> {
        let msg: Value = match serde_json::from_str(line) {
            Ok(v) => v,
            Err(e) => return Some(rpc_error(Value::Null, -32700, &format!("parse error: {e}"))),
        };
        if let Some(batch) = msg.as_array() {
            let out: Vec<Value> = batch.iter().filter_map(|m| self.handle(m)).collect();
            return (!out.is_empty()).then_some(Value::Array(out));
        }
        self.handle(&msg)
    }

    fn handle(&mut self, msg: &Value) -> Option<Value> {
        let id = msg.get("id").cloned();
        let method = msg["method"].as_str().unwrap_or("");
        let params = msg.get("params").cloned().unwrap_or(Value::Null);
        let result = match method {
            "initialize" => Ok(json!({
                "protocolVersion": params["protocolVersion"].as_str().unwrap_or(PROTOCOL_VERSION),
                "capabilities": {"tools": {}, "resources": {}, "prompts": {}},
                "serverInfo": {"name": "forma-world", "version": env!("CARGO_PKG_VERSION")},
                "instructions": "Physics for a Blender scene. Read resource forma-world://spec (or prompt forma-world-spec) before the first call."
            })),
            "ping" => Ok(json!({})),
            "tools/list" => Ok(json!({"tools": tools()})),
            "tools/call" => self.call_tool(&params),
            "resources/list" => Ok(json!({"resources": [{
                "uri": SPEC_URI, "name": "spec", "mimeType": "text/markdown",
                "description": "forma-world agent reference (forma-world spec)"
            }]})),
            "resources/read" => match params["uri"].as_str() {
                Some(SPEC_URI) => Ok(json!({"contents": [{
                    "uri": SPEC_URI, "mimeType": "text/markdown", "text": SPEC
                }]})),
                other => Err((
                    -32602,
                    format!("unknown resource {other:?}; resources: {SPEC_URI}"),
                )),
            },
            "prompts/list" => Ok(json!({"prompts": [{
                "name": SPEC_PROMPT,
                "description": "Load the forma-world agent reference."
            }]})),
            "prompts/get" => match params["name"].as_str() {
                Some(SPEC_PROMPT) => Ok(json!({
                    "description": "forma-world agent reference",
                    "messages": [{"role": "user", "content": {"type": "text", "text": SPEC}}]
                })),
                other => Err((
                    -32602,
                    format!("unknown prompt {other:?}; prompts: {SPEC_PROMPT}"),
                )),
            },
            m if m.starts_with("notifications/") => return None,
            m => Err((-32601, format!("method not found: {m}"))),
        };
        let id = id?;
        Some(match result {
            Ok(r) => json!({"jsonrpc": "2.0", "id": id, "result": r}),
            Err((code, m)) => rpc_error(id, code, &m),
        })
    }

    fn call_tool(&mut self, params: &Value) -> Result<Value, (i64, String)> {
        let name = params["name"].as_str().unwrap_or("");
        if !TOOLS.contains(&name) {
            return Err((
                -32602,
                format!("unknown tool '{name}'; tools: {}", TOOLS.join(", ")),
            ));
        }
        let args = &params["arguments"];
        let Some(text) = args["text"].as_str() else {
            return Ok(tool_error("ERR BAD_ARG missing 'text' (string)"));
        };
        let seed = match &args["seed"] {
            Value::Null => None,
            v => match v.as_u64() {
                Some(n) => Some(n),
                None => return Ok(tool_error("ERR BAD_ARG 'seed' needs a whole number ≥ 0")),
            },
        };
        let as_json = args["json"].as_bool().unwrap_or(false);
        let explicit = args["session"]
            .as_str()
            .map(PathBuf::from)
            .or_else(|| self.opts.session.clone());
        let dir = match Session::resolve_dir(name, text, explicit.as_deref(), &self.opts.cwd) {
            Ok(d) => d,
            Err(e) => return Ok(tool_error(&format!("ERR NO_SESSION {e}"))),
        };
        let s = match self.session(&dir) {
            Ok(s) => s,
            Err(e) => return Ok(tool_error(&format!("ERR SESSION {}: {e}", dir.display()))),
        };
        s.seed_override = seed;
        let reply = surface::call(s, name, text);
        if reply.ok && name == "world" && explicit.is_none() {
            let _ = Session::set_current(&self.opts.cwd, &dir);
        }
        let images: Vec<String> = reply.json["images"]
            .as_array()
            .into_iter()
            .flatten()
            .filter_map(Value::as_str)
            .map(|p| absolute(&dir, p))
            .collect();
        let body = if as_json {
            let mut j = reply.json.clone();
            j["text"] = Value::String(reply.text.clone());
            j.to_string()
        } else {
            reply.text.clone()
        };
        let mut content = vec![json!({"type": "text", "text": body})];
        if !images.is_empty() {
            content
                .push(json!({"type": "text", "text": format!("images:\n{}", images.join("\n"))}));
        }
        Ok(json!({"content": content, "isError": !reply.ok}))
    }

    fn session(&mut self, dir: &Path) -> crate::Result<&mut Session> {
        if !self.sessions.contains_key(dir) {
            let s = Session::load(dir)?;
            self.sessions.insert(dir.to_path_buf(), s);
        }
        Ok(self.sessions.get_mut(dir).expect("inserted"))
    }
}

fn absolute(dir: &Path, p: &str) -> String {
    let p = Path::new(p);
    if p.is_absolute() {
        p.display().to_string()
    } else {
        dir.join(p).display().to_string()
    }
}

fn tool_error(text: &str) -> Value {
    json!({"content": [{"type": "text", "text": format!("{text}\n")}], "isError": true})
}

fn rpc_error(id: Value, code: i64, message: &str) -> Value {
    json!({"jsonrpc": "2.0", "id": id, "error": {"code": code, "message": message}})
}
