//! `forma-studio`: `forma-world` with the engine renderer, plus `doctor`.

use std::process::ExitCode;

const PROG: &str = "forma-studio";

fn doctor(args: &[String]) -> ExitCode {
    let json = args.iter().any(|a| a == "--json");
    let quick = args.iter().any(|a| a == "--no-bench");
    if let Some(bad) = args.iter().find(|a| *a != "--json" && *a != "--no-bench") {
        eprintln!("{PROG} doctor: unknown option '{bad}' (options: --json, --no-bench)");
        return ExitCode::from(2);
    }
    let r = forma_studio::doctor::report(if quick {
        0.0
    } else {
        forma_studio::doctor::BENCH_S
    });
    if json {
        println!("{r}");
    } else {
        print!("{}", forma_studio::doctor::text(&r));
    }
    ExitCode::SUCCESS
}

fn main() -> ExitCode {
    let argv: Vec<String> = std::env::args().skip(1).collect();
    match argv.first().map(String::as_str) {
        Some("doctor") => return doctor(&argv[1..]),
        Some("__engine-final") => {
            let Some(dir) = argv.get(1) else {
                eprintln!("{PROG} __engine-final: needs a session directory");
                return ExitCode::from(2);
            };
            forma_studio::register();
            return match forma_studio::job::run_background(std::path::Path::new(dir)) {
                Ok(_) => ExitCode::SUCCESS,
                Err(forma_world::surface::shot::RenderError::NotAvailable(m)) => {
                    eprintln!("{PROG} __engine-final: {m}");
                    ExitCode::from(1)
                }
                Err(forma_world::surface::shot::RenderError::Failed(e)) => {
                    eprintln!("{PROG} __engine-final: {} {}", e.code, e.lines.join("; "));
                    ExitCode::from(1)
                }
            };
        }
        _ => {}
    }
    forma_studio::register();
    let code = forma_world::cli::run(PROG, &argv);
    if argv.is_empty() || matches!(argv[0].as_str(), "-h" | "--help") {
        eprintln!("       {PROG} doctor [--json] [--no-bench]");
    }
    code
}
