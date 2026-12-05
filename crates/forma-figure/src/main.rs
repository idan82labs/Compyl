//! `forma-figure`: build a figure from a statement and print its report.
//!
//! ```text
//! forma-figure make "female age=34 height=1.68m mass=62kg"
//! ```

use std::process::ExitCode;

use forma_figure::figure::Prep;
use forma_figure::FigureSpec;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(cmd) = args.first() else {
        eprintln!("usage: forma-figure make \"<statement>\"");
        return ExitCode::from(2);
    };
    match cmd.as_str() {
        "make" => {
            let text = args[1..].join(" ");
            let spec = match FigureSpec::parse(&text) {
                Ok(s) => s,
                Err(e) => {
                    eprintln!("{e}");
                    return ExitCode::from(1);
                }
            };
            let prep = match Prep::load_default() {
                Ok(p) => p,
                Err(e) => {
                    eprintln!("{e}");
                    return ExitCode::from(1);
                }
            };
            match forma_figure::build(&prep, &spec) {
                Ok(f) => {
                    println!("{:#?}", f.anthro);
                    println!("{:#?}", f.solve);
                    println!("build {:.1} ms", f.build_ms);
                    ExitCode::SUCCESS
                }
                Err(e) => {
                    eprintln!("{e}");
                    ExitCode::from(1)
                }
            }
        }
        "pop" => {
            // forma-figure pop <n> <seed>: sampled survey-like population, residual summary.
            let n: usize = args.get(1).and_then(|x| x.parse().ok()).unwrap_or(20);
            let seed: u64 = args.get(2).and_then(|x| x.parse().ok()).unwrap_or(1);
            let prep = match Prep::load_default() {
                Ok(p) => p,
                Err(e) => {
                    eprintln!("{e}");
                    return ExitCode::from(1);
                }
            };
            for i in 0..n {
                let sex = if i % 2 == 0 { "male" } else { "female" };
                let text = format!("{sex} vary=1 seed={}", seed * 1000 + i as u64);
                let spec = match FigureSpec::parse(&text) {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("{e}");
                        return ExitCode::from(1);
                    }
                };
                match forma_figure::build(&prep, &spec) {
                    Ok(f) => {
                        let r: Vec<String> = f
                            .solve
                            .residuals
                            .iter()
                            .map(|r| format!("{} {:+.2}%", r.name, 100.0 * r.rel()))
                            .collect();
                        println!(
                            "{text}: {:.3}m {:.1}kg {:.0}ms it={} bound={:?} | {}",
                            f.targets.stature,
                            f.targets.mass,
                            f.build_ms,
                            f.solve.iterations,
                            f.solve.at_bound,
                            r.join(" ")
                        );
                    }
                    Err(e) => println!("{text}: {e}"),
                }
            }
            ExitCode::SUCCESS
        }
        _ => {
            eprintln!("unknown command {cmd}");
            ExitCode::from(2)
        }
    }
}
