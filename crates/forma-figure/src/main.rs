//! `forma-figure`: build a figure from a statement and print its report.
//!
//! ```text
//! forma-figure make "female age=34 height=1.68m mass=62kg"
//! forma-figure person <out_dir> <name> <map_size> "<statement>"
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
                    let defects = f.defects();
                    print!("{}", forma_figure::report::brief(&f, "fig", defects.len()));
                    for d in &defects {
                        println!(" DEFECT {} {}", d.code, d.message);
                    }
                    if let Ok(dir) = std::env::var("FORMA_FIGURE_OUT") {
                        let dir = std::path::PathBuf::from(dir);
                        let _ = std::fs::create_dir_all(&dir);
                        let r = forma_figure::export::write_obj(
                            &dir.join("figure.obj"),
                            &f.positions,
                            &f.quads,
                            &f.uvs,
                            &f.quad_uv,
                        )
                        .and_then(|_| {
                            forma_figure::export::write_exchange(
                                &dir.join("figure.json"),
                                &f,
                                "fig",
                            )
                        });
                        if let Err(e) = r {
                            eprintln!("{e}");
                            return ExitCode::from(1);
                        }
                    }
                    if std::env::var("FORMA_FIGURE_QUALITY").is_ok() {
                        for s in forma_figure::quality::measure_all(&f) {
                            println!(
                                " {} {} {:>5.0}deg dV {:+.2}% pen {:.1}mm twist {} valid {} {}",
                                s.motion.code(),
                                s.method.code(),
                                s.angle,
                                s.dvol_pct,
                                s.penetration * 1e3,
                                s.twist_area.map_or("-".into(), |a| format!("{a:.3}")),
                                s.valid,
                                if s.passes() { "PASS" } else { "FAIL" }
                            );
                        }
                    }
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
        "person" => {
            // forma-figure person <out_dir> <name> <map_size> <statement…>: the whole person
            // (garments, hair, skin maps, eyes, mouth, expressions) as a forma-figure/2 file.
            if args.len() < 5 {
                eprintln!("usage: forma-figure person <out_dir> <name> <map_size> \"<statement>\"");
                return ExitCode::from(2);
            }
            let text = args[4..].join(" ");
            let size: usize = args[3].parse().unwrap_or(2048);
            let spec = match FigureSpec::parse(&text) {
                Ok(s) => s,
                Err(e) => {
                    println!("{e}");
                    return ExitCode::from(1);
                }
            };
            let prep = match Prep::load_default() {
                Ok(p) => p,
                Err(e) => {
                    println!("{e}");
                    return ExitCode::from(1);
                }
            };
            let t = std::time::Instant::now();
            match forma_figure::person::Person::make(&prep, &spec) {
                Ok(p) => {
                    let made = t.elapsed().as_secs_f64() * 1e3;
                    let t2 = std::time::Instant::now();
                    match forma_figure::export::write_person(
                        std::path::Path::new(&args[1]),
                        &p,
                        &args[2],
                        size,
                    ) {
                        Ok(files) => {
                            println!(
                                "OK person {:.0} ms (body {:.0}, garments {:.0}, hair {:.0}, rest {:.0}); export {:.0} ms; {} garments, {} hair strands, skin melanin {:.3}, iris {}",
                                made, p.timing[0], p.timing[1], p.timing[2], p.timing[3],
                                t2.elapsed().as_secs_f64() * 1e3, p.worn.len(), p.hair.strands.len(), p.skin.melanin, p.iris
                            );
                            for f in files {
                                println!("  {}", f.display());
                            }
                            ExitCode::SUCCESS
                        }
                        Err(e) => {
                            println!("{e}");
                            ExitCode::from(1)
                        }
                    }
                }
                Err(e) => {
                    println!("{e}");
                    ExitCode::from(1)
                }
            }
        }
        _ => {
            eprintln!("unknown command {cmd}");
            ExitCode::from(2)
        }
    }
}
