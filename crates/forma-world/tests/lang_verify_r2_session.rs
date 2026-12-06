//! Round 2: the card-only session written by a fresh reader that saw only the card of
//! 8e0fdf5 (bench/world/lang/verify/agent200_r2.txt, 200 lines, empty world). Each line is
//! sent once in order (`ask …` to ask, `world? …` to the dry-run tool, anything else —
//! including `confirm` — to `world`). On an error with `try:` the fix is resent once. Output:
//! target/lang_verify/agent_r2.out.jsonl (analysed in VERIFY.md, Round 2 §6).

use forma_world::graph::derive::Rules;
use forma_world::graph::store::Graph;
use forma_world::lang::LangSession;
use forma_world::math::V3;
use serde_json::json;

fn send(s: &mut LangSession, t: &str) -> (bool, String) {
    let t = t.trim();
    let r = if let Some(rest) = t.strip_prefix("ask ") {
        s.call("ask", rest)
    } else if let Some(rest) = t.strip_prefix("world? ") {
        s.call("world?", rest)
    } else {
        s.call("world", t)
    };
    (r.ok, r.text)
}

fn try_of(reply: &str) -> Option<String> {
    let line = reply.lines().find(|l| l.starts_with("ERR "))?;
    let i = line.find("; try: ")?;
    let rest = &line[i + 7..];
    let end = rest.find(" (near: ").unwrap_or(rest.len());
    Some(rest[..end].trim_end_matches('…').to_string())
}

#[test]
fn agent_r2_session() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let src = std::fs::read_to_string(root.join("bench/world/lang/verify/agent200_r2.txt"))
        .expect("corpus");
    let mut s = LangSession::new(
        Graph::new("world"),
        Rules::from_gravity(V3::new(0.0, 0.0, -9.81)),
    );
    let mut out = String::new();
    for l in src.lines().filter(|l| !l.trim().is_empty()) {
        let parses = l.starts_with("ask ")
            || l.trim() == "confirm"
            || forma_world::lang::parse::parse_patch(l.strip_prefix("world? ").unwrap_or(l))
                .1
                .is_empty();
        let h0 = s.gs.g.content_hash();
        let (ok, t) = send(&mut s, l);
        let mut o = json!({"text": l, "parses": parses, "ok": ok, "reply": t, "changed": s.gs.g.content_hash() != h0});
        if !ok {
            if let Some(f) = try_of(&t) {
                let h1 = s.gs.g.content_hash();
                let (tok, trep) = send(&mut s, &f);
                o["try"] = json!(f);
                o["try_ok"] = json!(tok);
                o["try_reply"] = json!(trep);
                o["try_changed"] = json!(s.gs.g.content_hash() != h1);
            }
        }
        out.push_str(&o.to_string());
        out.push('\n');
    }
    let d = root.join("target/lang_verify");
    std::fs::create_dir_all(&d).expect("dir");
    std::fs::write(d.join("agent_r2.out.jsonl"), out).expect("write");
}
