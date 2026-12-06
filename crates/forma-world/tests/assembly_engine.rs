//! The engine archetype built from its text form only (bench/world/modeling/assemblies/
//! engine_i4.asm): it parses, closes at every frame, has one degree of freedom, meets its
//! expectations, and the piston law, cam ratio and valve events hold. The full sweep runs in
//! `assembly_engine_sweep` (slow; prints its cost).

use forma_world::assembly::answer::{self, BuildOpts};

const SRC: &str = include_str!("../../../bench/world/modeling/assemblies/engine_i4.asm");

#[test]
fn engine_text_builds_and_moves() {
    let b = match answer::build(
        SRC,
        &BuildOpts {
            sweep: false,
            ..BuildOpts::default()
        },
    ) {
        Ok(b) => b,
        Err(es) => {
            for e in &es {
                println!("{} {} → {}", e.code, e.message, e.fix);
            }
            panic!("{} errors", es.len());
        }
    };
    for l in answer::report(&b) {
        println!("{l}");
    }
    for q in [
        "dof",
        "ratio camshaft crankshaft",
        "travel piston_1",
        "timing",
        "moves camshaft",
        "torque",
        "torque rpm 3000",
    ] {
        match answer::ask(&b, q) {
            Ok(l) => {
                println!("> {q}");
                for x in l {
                    println!("  {x}");
                }
            }
            Err(e) => println!("> {q}: ERROR {e}"),
        }
    }
    println!(
        "text {} chars ≈ {} tokens; solve {:.2} s",
        b.text_chars,
        b.text_chars.div_ceil(4),
        b.seconds_solve
    );
    assert!(b.solved.complete);
    assert_eq!(b.mobility.dof, 1);
    let fails: Vec<_> = b
        .findings
        .iter()
        .filter(|f| f.severity == forma_world::types::Severity::Fail)
        .collect();
    assert!(fails.is_empty(), "{} failures", fails.len());
}

// Marked by the lead at merge, not by the builder. The range-of-motion sweep on the full
// inline four did not finish: stopped after 100 min (debug) and 50 min (release) at load ~20.
// Cost is in mesh distance at every substep with a whole-radius movement bound. The engine's
// clearance verdict today comes from the external checker, not from this sweep.
#[test]
#[ignore = "measured: full-engine interference sweep does not finish (>50 min release); unmet target, mech slice 2 item 1"]
fn engine_sweep() {
    let t0 = std::time::Instant::now();
    let b = answer::build(SRC, &BuildOpts::default())
        .map_err(|e| {
            format!(
                "{:?}",
                e.iter().map(|x| x.message.clone()).collect::<Vec<_>>()
            )
        })
        .expect("builds");
    for l in answer::report(&b) {
        println!("{l}");
    }
    if let Ok(l) = answer::ask(&b, "clearance 30") {
        for x in l {
            println!("  {x}");
        }
    }
    let s = b.sweep.as_ref().expect("sweep");
    println!(
        "sweep: {} bodies, {} pairs, {} static, {} skipped, {} narrow, {} evaluations, {} substeps, {:.1} s (build total {:.1} s)",
        s.bodies, s.pairs_total, s.pairs_static, s.pairs_skipped, s.pairs_narrow, s.evaluations, s.substeps, s.seconds, t0.elapsed().as_secs_f64()
    );
    assert!(s.contacts.is_empty(), "{} contacts", s.contacts.len());
}

/// Token cost of the text form and of each answer (characters / 4, the surface's budget
/// measure). Budgets fixed before the run: ≤ 30 tokens per `part` line, ≤ 60 per `mate`
/// line; a pattern block costs the same whatever its count.
#[test]
fn engine_text_and_reply_tokens() {
    use forma_world::surface::approx_tokens;
    let mut worst_part = 0;
    let mut worst_mate = 0;
    let (mut parts, mut mates) = (0, 0);
    for l in SRC.lines().map(str::trim) {
        if l.starts_with("part ") {
            parts += 1;
            worst_part = worst_part.max(approx_tokens(l));
        } else if l.starts_with("mate ") {
            mates += 1;
            worst_mate = worst_mate.max(approx_tokens(l));
        }
    }
    let b = answer::build(
        SRC,
        &BuildOpts {
            sweep: false,
            ..BuildOpts::default()
        },
    )
    .expect("builds");
    println!(
        "text: {} chars ≈ {} tokens, {} lines; {} part lines (worst {} tokens), {} mate lines (worst {} tokens); {} part instances, {} mates after patterns",
        SRC.chars().count(),
        approx_tokens(SRC),
        SRC.lines().count(),
        parts,
        worst_part,
        mates,
        worst_mate,
        b.asm.instances.len() + b.tracks.chains.iter().map(|c| c.links.len()).sum::<usize>(),
        b.asm.mates.len()
    );
    let rep = answer::report(&b).join("\n");
    println!(
        "reply 'world assemble' (without sweep lines): {} tokens",
        approx_tokens(&rep)
    );
    for q in [
        "dof",
        "moves camshaft",
        "ratio camshaft crankshaft",
        "travel piston_1",
        "travel valve_in_1",
        "timing",
        "torque rpm 3000",
        "findings",
    ] {
        let a = answer::ask(&b, q).expect("answer").join("\n");
        println!("reply 'ask assembly {q}': {} tokens", approx_tokens(&a));
    }
    assert!(worst_part <= 30, "part line {worst_part} tokens");
    assert!(worst_mate <= 60, "mate line {worst_mate} tokens");
}
