//! The `forma-world` command line as a library function, so another binary can serve exactly
//! the same tools, reply text and exit codes. `src/main.rs` is one call to [`run`].
//!
//! ```text
//! forma-world <tool> <text…> [--session DIR] [--json] [--seed N]
//! forma-world spec
//! forma-world mcp [--session DIR]
//! ```
//!
//! `<tool>` is `world`, `ask`, `act`, `shot` or `tx`. The text is every other argument
//! joined by spaces. Without `--session`, `world open <file>` uses
//! `.forma-world/<file stem>/` under the current directory and every later call uses the
//! session named in `.forma-world/CURRENT`. `mcp` serves the same tools over MCP on stdio.
//!
//! Exit codes: 0 ok, 1 the reply reports an error, 2 usage error.
//!
//! CONTRACT CHANGE (studio): moved here from `src/main.rs`. Only the program name became a
//! parameter, and the running executable is registered as the one that runs
//! `__render-final` ([`crate::surface::shot::set_background_exe`]).

use std::path::PathBuf;
use std::process::ExitCode;

use crate::surface::{self, Session};

fn usage(prog: &str) -> String {
    format!(
        "usage: {prog} <world|ask|act|shot|tx> <text…> [--session DIR] [--json] [--seed N]\n       {prog} spec\n       {prog} mcp [--session DIR]\n"
    )
}

struct Args {
    tool: String,
    text: String,
    session: Option<PathBuf>,
    json: bool,
    seed: Option<u64>,
}

fn parse_args(argv: &[String]) -> Result<Args, String> {
    let mut words = Vec::new();
    let mut session = None;
    let mut json = false;
    let mut seed = None;
    let mut i = 0;
    while i < argv.len() {
        let a = &argv[i];
        let (flag, inline) = match a.split_once('=') {
            Some((f, v)) if f.starts_with("--") => (f, Some(v.to_string())),
            _ => (a.as_str(), None),
        };
        let mut value = |name: &str| -> Result<String, String> {
            if let Some(v) = inline.clone() {
                return Ok(v);
            }
            i += 1;
            argv.get(i)
                .cloned()
                .ok_or_else(|| format!("{name} needs a value"))
        };
        match flag {
            "--json" => json = true,
            "--session" => session = Some(PathBuf::from(value("--session")?)),
            "--seed" => {
                let v = value("--seed")?;
                seed = Some(
                    v.parse::<u64>()
                        .map_err(|_| format!("--seed needs a whole number, got '{v}'"))?,
                );
            }
            "-h" | "--help" => return Err(String::new()),
            _ => words.push(a.clone()),
        }
        i += 1;
    }
    if words.is_empty() {
        return Err(String::new());
    }
    let tool = words.remove(0);
    Ok(Args {
        tool,
        text: words.join(" "),
        session,
        json,
        seed,
    })
}

/// Runs the command line `argv` (without the program name) as program `prog`.
pub fn run(prog: &str, argv: &[String]) -> ExitCode {
    if let Ok(exe) = std::env::current_exe() {
        surface::shot::set_background_exe(exe);
    }
    let args = match parse_args(argv) {
        Ok(a) => a,
        Err(e) => {
            if !e.is_empty() {
                eprintln!("{prog}: {e}");
            }
            eprint!("{}", usage(prog));
            return ExitCode::from(2);
        }
    };
    if args.tool == "__render-final" {
        return render_final(prog, &argv[1..]);
    }
    if args.tool == "spec" {
        print!("{}", surface::SPEC);
        return ExitCode::SUCCESS;
    }
    if args.tool == "--version" || args.tool == "version" {
        println!("{prog} {}", env!("CARGO_PKG_VERSION"));
        return ExitCode::SUCCESS;
    }
    let cwd = match std::env::current_dir() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{prog}: current directory: {e}");
            return ExitCode::from(2);
        }
    };
    if args.tool == "mcp" {
        let mut server = crate::mcp::Server::new(crate::mcp::Options {
            cwd: cwd.clone(),
            session: args
                .session
                .map(|p| if p.is_relative() { cwd.join(p) } else { p }),
        });
        let stdin = std::io::stdin();
        return match server.serve(stdin.lock(), std::io::stdout().lock()) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("{prog} mcp: {e}");
                ExitCode::from(1)
            }
        };
    }
    let dir = match Session::resolve_dir(&args.tool, &args.text, args.session.as_deref(), &cwd) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("{prog}: {e}");
            return ExitCode::from(2);
        }
    };
    let mut s = match Session::load(&dir) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("{prog}: session {}: {e}", dir.display());
            return ExitCode::from(2);
        }
    };
    s.seed_override = args.seed;
    let reply = surface::call(&mut s, &args.tool, &args.text);
    s.close();
    if reply.ok && args.tool == "world" && args.session.is_none() {
        let _ = Session::set_current(&cwd, &dir);
    }
    if args.json {
        let mut j = reply.json.clone();
        j["text"] = serde_json::Value::String(reply.text.clone());
        println!("{j}");
    } else {
        print!("{}", reply.text);
    }
    if reply.ok {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(1)
    }
}

/// Background half of `shot render(final)`: `__render-final <session> <frames> <preset>
/// <container>`. Renders to the end, then removes the session's lock file.
fn render_final(prog: &str, a: &[String]) -> ExitCode {
    let [dir, frames, preset, container] = a else {
        eprintln!("{prog}: __render-final needs <session> <frames> <preset> <container>");
        return ExitCode::from(2);
    };
    let dir = PathBuf::from(dir);
    let _ = std::fs::write(
        dir.join("renders").join("final.lock"),
        std::process::id().to_string(),
    );
    let req = surface::shot::FinalRequest {
        frames: frames.clone(),
        preset: preset.clone(),
        container: container.clone(),
        out: "renders/final".into(),
        budget_s: surface::shot::FINAL_BUDGET_S,
    };
    let r = surface::shot::run_final_job(&dir, &req);
    let _ = std::fs::remove_file(dir.join("renders").join("final.lock"));
    match r {
        Ok(d) => {
            println!("{d}");
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("{prog}: final render: {e}");
            ExitCode::from(1)
        }
    }
}
