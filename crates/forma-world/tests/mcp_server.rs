//! `forma-world mcp` over a pipe: initialize, tools/list (exactly five tools, descriptions
//! within budget), the spec as a resource and a prompt, one call per tool, error shapes,
//! byte-identical replies to the CLI, and (with Blender) proof image paths.

mod act_common;
mod surface_common;

use std::io::{BufRead, BufReader, Write};
use std::path::Path;
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};

use forma_world::mcp::DESCRIPTIONS;
use forma_world::surface::{approx_tokens, SPEC};
use serde_json::{json, Value};

const BIN: &str = env!("CARGO_BIN_EXE_forma-world");

struct Pipe {
    child: Child,
    tx: ChildStdin,
    rx: BufReader<ChildStdout>,
    next: u64,
}

impl Pipe {
    fn start(cwd: &Path) -> Self {
        let mut child = Command::new(BIN)
            .arg("mcp")
            .current_dir(cwd)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .expect("spawn forma-world mcp");
        let tx = child.stdin.take().expect("stdin");
        let rx = BufReader::new(child.stdout.take().expect("stdout"));
        Self {
            child,
            tx,
            rx,
            next: 1,
        }
    }

    fn send(&mut self, v: &Value) {
        writeln!(self.tx, "{v}").expect("write");
        self.tx.flush().expect("flush");
    }

    fn rpc(&mut self, method: &str, params: Value) -> Value {
        let id = self.next;
        self.next += 1;
        self.send(&json!({"jsonrpc": "2.0", "id": id, "method": method, "params": params}));
        let mut line = String::new();
        self.rx.read_line(&mut line).expect("read");
        let v: Value = serde_json::from_str(&line).unwrap_or_else(|e| panic!("{e}: {line}"));
        assert_eq!(v["id"], json!(id), "{v}");
        v
    }

    fn call(&mut self, tool: &str, args: Value) -> (String, bool, Value) {
        let v = self.rpc("tools/call", json!({"name": tool, "arguments": args}));
        let r = &v["result"];
        let text = r["content"][0]["text"].as_str().unwrap_or("").to_string();
        (text, r["isError"].as_bool().unwrap_or(true), r.clone())
    }

    fn finish(mut self) {
        drop(self.tx);
        let st = self.child.wait().expect("wait");
        assert!(st.success());
    }
}

fn cli(cwd: &Path, args: &[&str]) -> String {
    let o = Command::new(BIN)
        .args(args)
        .current_dir(cwd)
        .output()
        .expect("run cli");
    String::from_utf8(o.stdout).expect("utf8")
}

#[test]
fn mcp_over_a_pipe() {
    let root = surface_common::tmp("mcp_pipe");
    let (objs, rigs) = surface_common::room14();
    let pull =
        surface_common::write_pull(&root.join("scene"), &objs, &rigs, surface_common::G, 24.0);
    let mut p = Pipe::start(&root);

    let init = p.rpc(
        "initialize",
        json!({"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "t", "version": "0"}}),
    );
    assert_eq!(init["result"]["serverInfo"]["name"], "forma-world");
    assert!(init["result"]["capabilities"]["tools"].is_object());
    p.send(&json!({"jsonrpc": "2.0", "method": "notifications/initialized"}));

    // Exactly five tools, each {text, session?, seed?, json?}; descriptions within budget.
    let list = p.rpc("tools/list", json!({}));
    let tools = list["result"]["tools"].as_array().expect("tools");
    let names: Vec<&str> = tools.iter().map(|t| t["name"].as_str().unwrap()).collect();
    assert_eq!(names, ["world", "ask", "act", "shot", "tx"]);
    for t in tools {
        let props = t["inputSchema"]["properties"].as_object().expect("props");
        let keys: Vec<&str> = props.keys().map(String::as_str).collect();
        assert_eq!(keys.len(), 4, "{keys:?}");
        for k in ["text", "session", "seed", "json"] {
            assert!(props.contains_key(k), "{k}");
        }
        assert_eq!(t["inputSchema"]["required"], json!(["text"]));
    }
    let desc: usize = DESCRIPTIONS.iter().map(|(_, d)| approx_tokens(d)).sum();
    let listed = approx_tokens(&list["result"].to_string());
    println!("MCP: tool descriptions {desc} tokens; whole tools/list {listed} tokens");
    assert!(desc <= 400, "tool descriptions cost {desc} tokens");

    // The spec as a resource and as a prompt.
    let rl = p.rpc("resources/list", json!({}));
    let uri = rl["result"]["resources"][0]["uri"]
        .as_str()
        .expect("uri")
        .to_string();
    let rr = p.rpc("resources/read", json!({"uri": uri}));
    assert_eq!(rr["result"]["contents"][0]["text"], SPEC);
    let pl = p.rpc("prompts/list", json!({}));
    let pname = pl["result"]["prompts"][0]["name"]
        .as_str()
        .expect("name")
        .to_string();
    let pg = p.rpc("prompts/get", json!({"name": pname}));
    assert_eq!(pg["result"]["messages"][0]["content"]["text"], SPEC);
    let bad = p.rpc("resources/read", json!({"uri": "file:///etc/passwd"}));
    assert!(bad["error"]["code"].is_i64(), "{bad}");

    // One call per tool. No session given: `world open` names it, later calls follow it.
    let (t, err, _) = p.call("world", json!({"text": format!("open {}", pull.display())}));
    assert!(!err, "{t}");
    assert!(t.starts_with("WORLD r1 "), "{t}");
    let (t, err, _) = p.call("ask", json!({"text": "mass(mug)"}));
    assert!(!err, "{t}");
    assert!(t.starts_with("ASK r1"), "{t}");
    let (act_mcp, err, _) = p.call(
        "act",
        json!({"text": "hero: walk(to=chair) n=2 dry", "seed": 5}),
    );
    assert!(!err, "{act_mcp}");
    assert!(act_mcp.starts_with("ACT hero r1 "), "{act_mcp}");
    assert!(act_mcp.contains(" seed=5 "), "{act_mcp}");
    let (t, err, _) = p.call("shot", json!({"text": "status"}));
    assert!(err);
    assert!(t.contains("ERR UNKNOWN_JOB "), "{t}");
    let (t, err, _) = p.call("tx", json!({"text": "list"}));
    assert!(!err, "{t}");
    assert!(t.starts_with("TX r1 0 changes"), "{t}");
    let (t, _, _) = p.call("tx", json!({"text": "list", "json": true}));
    let j: Value = serde_json::from_str(&t).expect("json reply");
    assert!(j["text"].as_str().unwrap().starts_with("TX r1"), "{j}");

    // Errors: unknown tool (protocol error), missing text and a bad seed (tool errors).
    let u = p.rpc(
        "tools/call",
        json!({"name": "render", "arguments": {"text": "x"}}),
    );
    assert!(
        u["error"]["message"]
            .as_str()
            .unwrap()
            .contains("tools: world"),
        "{u}"
    );
    let (t, err, _) = p.call("ask", json!({}));
    assert!(err && t.contains("ERR BAD_ARG"), "{t}");
    let (t, err, _) = p.call("ask", json!({"text": "mass(mug)", "seed": -1}));
    assert!(err && t.contains("ERR BAD_ARG"), "{t}");
    let m = p.rpc("no/such", json!({}));
    assert_eq!(m["error"]["code"], -32601);
    p.finish();

    // The log has one line per tool call.
    let sess = root.join(".forma-world").join("scene");
    let log = std::fs::read_to_string(sess.join("log.jsonl")).expect("log");
    let tools_logged: Vec<String> = log
        .lines()
        .map(|l| {
            serde_json::from_str::<Value>(l).expect("json")["tool"]
                .as_str()
                .unwrap()
                .to_string()
        })
        .collect();
    for t in ["world", "ask", "act", "shot", "tx"] {
        assert!(tools_logged.iter().any(|x| x == t), "{t} not logged");
    }

    // Same bytes as the CLI for the same inputs and seed.
    let root2 = surface_common::tmp("mcp_pipe_cli");
    let pull2 =
        surface_common::write_pull(&root2.join("scene"), &objs, &rigs, surface_common::G, 24.0);
    cli(&root2, &["world", "open", &pull2.display().to_string()]);
    cli(&root2, &["ask", "mass(mug)"]);
    let act_cli = cli(
        &root2,
        &[
            "act",
            "hero:",
            "walk(to=chair)",
            "n=2",
            "dry",
            "--seed",
            "5",
        ],
    );
    assert_eq!(act_cli, act_mcp);
}

#[test]
fn mcp_proof_returns_image_paths() {
    if act_common::skip("mcp_proof_returns_image_paths") {
        return;
    }
    let (d, blend) = act_common::job("mcp_proof", "surface_room");
    let original = act_common::sha(&blend);
    let sess = d.join("session").display().to_string();
    let mut p = Pipe::start(&d);
    p.rpc("initialize", json!({"protocolVersion": "2025-06-18"}));
    let (t, err, _) = p.call(
        "world",
        json!({"text": format!("open {}", blend.display()), "session": sess}),
    );
    assert!(!err, "{t}");
    let (t, err, r) = p.call("shot", json!({"text": "render(proof)", "session": sess}));
    println!("{t}");
    assert!(!err, "{t}");
    assert!(t.contains(" proof renders/proof/proof_sheet.png ("), "{t}");
    let images = r["content"][1]["text"].as_str().expect("images block");
    let paths: Vec<&str> = images.lines().skip(1).collect();
    assert!(!paths.is_empty(), "{images}");
    for i in paths {
        assert!(Path::new(i).is_absolute() && Path::new(i).exists(), "{i}");
    }
    p.finish();
    assert_eq!(act_common::sha(&blend), original);
}

#[test]
fn skill_budget_and_commands() {
    let skill =
        std::fs::read_to_string(act_common::repo().join("docs/world/SKILL.md")).expect("SKILL.md");
    let n = approx_tokens(&skill);
    println!("SKILL.md: {n} tokens");
    assert!(n <= 500, "SKILL.md is {n} tokens");
    for t in [
        "world open",
        "act ",
        "shot render(proof)",
        "tx revert last",
        "forma-world mcp",
    ] {
        assert!(skill.contains(t), "{t}");
    }
}
