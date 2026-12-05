//! `forma-world` command line.
//!
//! ```text
//! forma-world <tool> <text…> [--session DIR] [--json] [--seed N]
//! forma-world spec
//! ```
//!
//! `<tool>` is `world` or `ask` (`act`, `shot`, `tx` are reserved). The text is every other
//! argument joined by spaces. Without `--session`, `world open <file>` uses
//! `.forma-world/<file stem>/` under the current directory and every later call uses the
//! session named in `.forma-world/CURRENT`.
//!
//! Exit codes: 0 ok, 1 the reply reports an error, 2 usage error.

use std::path::{Path, PathBuf};
use std::process::ExitCode;

use forma_world::surface::{self, parse, Session};

const USAGE: &str = "usage: forma-world <world|ask> <text…> [--session DIR] [--json] [--seed N]\n       forma-world spec\n";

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

/// The session directory for this call.
fn session_dir(a: &Args, cwd: &Path) -> Result<PathBuf, String> {
    if let Some(s) = &a.session {
        return Ok(s.clone());
    }
    if a.tool == "world" {
        if let Ok(cmds) = parse::parse_world(&a.text) {
            if let Some(parse::WorldCmd::Open { path, .. }) = cmds.first() {
                return Ok(Session::default_dir(cwd, Path::new(path)));
            }
        }
    }
    Session::current_dir(cwd).ok_or_else(|| {
        "no session: start with `forma-world world open <file.blend>` or pass --session DIR"
            .to_string()
    })
}

fn main() -> ExitCode {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    let args = match parse_args(&argv) {
        Ok(a) => a,
        Err(e) => {
            if !e.is_empty() {
                eprintln!("forma-world: {e}");
            }
            eprint!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    if args.tool == "spec" {
        print!("{}", surface::SPEC);
        return ExitCode::SUCCESS;
    }
    if args.tool == "--version" || args.tool == "version" {
        println!("forma-world {}", env!("CARGO_PKG_VERSION"));
        return ExitCode::SUCCESS;
    }
    let cwd = match std::env::current_dir() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("forma-world: current directory: {e}");
            return ExitCode::from(2);
        }
    };
    let dir = match session_dir(&args, &cwd) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("forma-world: {e}");
            return ExitCode::from(2);
        }
    };
    let mut s = match Session::load(&dir) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("forma-world: session {}: {e}", dir.display());
            return ExitCode::from(2);
        }
    };
    s.seed_override = args.seed;
    let reply = surface::call(&mut s, &args.tool, &args.text);
    s.close();
    if reply.ok && args.tool == "world" && args.session.is_none() {
        let dir = if dir.is_absolute() {
            dir
        } else {
            cwd.join(dir)
        };
        let _ = Session::set_current(&cwd, &dir);
    }
    if args.json {
        println!("{}", reply.json);
    } else {
        print!("{}", reply.text);
    }
    if reply.ok {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(1)
    }
}
