//! Stop-gap written by the lead for the held-out mechanism trial: the tool surface has
//! `world assemble` and `ask assembly …` but no export, and `world assemble` always runs the
//! interference sweep. This example builds an assembly text without the sweep, prints the
//! report and the answers to any questions, and (with an output directory) bakes and pushes
//! it to `NAME.blend` + `NAME.glb` with the checker manifest `assembly.json`.
//!
//! usage: asm_export FILE.asm [--out DIR --name NAME] [--ask "QUESTION"]...

use std::path::PathBuf;

use forma_world::assembly::answer::{self, BuildOpts};
use forma_world::assembly::export;
use forma_world::bridge::assembly::{push, write_package};
use forma_world::bridge::worker::Worker;
use serde_json::json;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut file = None;
    let mut out: Option<PathBuf> = None;
    let mut name = "model".to_string();
    let mut asks = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--out" => {
                i += 1;
                out = args.get(i).map(PathBuf::from);
            }
            "--name" => {
                i += 1;
                name = args.get(i).cloned().unwrap_or(name);
            }
            "--ask" => {
                i += 1;
                asks.extend(args.get(i).cloned());
            }
            a => file = Some(a.to_string()),
        }
        i += 1;
    }
    let Some(file) = file else {
        eprintln!("usage: asm_export FILE.asm [--out DIR --name NAME] [--ask \"QUESTION\"]...");
        std::process::exit(2);
    };
    let text = match std::fs::read_to_string(&file) {
        Ok(t) => t,
        Err(e) => {
            println!("FAIL OPEN_FAILED cannot read {file}: {e}");
            std::process::exit(1);
        }
    };
    let opts = BuildOpts {
        sweep: false,
        ..BuildOpts::default()
    };
    let b = match answer::build(&text, &opts) {
        Ok(b) => b,
        Err(es) => {
            for e in es {
                println!("FAIL {} {} → {}", e.code, e.message, e.fix);
            }
            std::process::exit(1);
        }
    };
    for l in answer::report(&b) {
        println!("{l}");
    }
    for q in &asks {
        println!("ASK {q}");
        match answer::ask(&b, q) {
            Ok(lines) => lines.iter().for_each(|l| println!("  {l}")),
            Err(e) => println!("  FAIL {e}"),
        }
    }
    let Some(dir) = out else { return };
    std::fs::create_dir_all(&dir).expect("output directory");
    let baked = export::bake(&b);
    let man = export::manifest(&b, &baked);
    write_package(&dir.join("pkg"), &baked, Some(&man)).expect("package");
    std::fs::copy(dir.join("pkg/assembly.json"), dir.join("assembly.json")).expect("manifest");
    let mut w = Worker::from_env(&dir).expect("Blender worker (set FORMA_BLENDER_PY)");
    let r = push(
        &mut w,
        "pkg",
        json!({"empty_scene": true, "blend": format!("{name}.blend"), "glb": format!("{name}.glb")}),
    );
    match r {
        Ok(r) => println!(
            "EXPORT {}/{name}.blend {name}.glb assembly.json: objects {} moving {} triangles {} (unique {})",
            dir.display(),
            r.data["objects"],
            r.data["moving"],
            baked.triangles(),
            baked.triangles_unique()
        ),
        Err(e) => {
            println!("FAIL EXPORT {e}");
            std::process::exit(1);
        }
    }
}
