//! Verifier's T32-like growth test on a world of its own design (not the builder's district):
//! an office campus of 13 x 10 offices, each one room 8 m x 6 m with desks and chairs placed by
//! `pattern … grid`, two shelves of books (`count=` on a thing), lamps put on desks, a cabinet,
//! a plant and crates. Then 10 global edits. Writes, to LANG_VERIFY_OUT (default
//! target/lang_verify/t32v/): the patches, every reply, and the engine's JSON export after the
//! build and after each edit, for the independent check `bench/world/lang/verify/t32v_check.py`.

use forma_world::graph::bench::export_json;
use forma_world::graph::derive::Rules;
use forma_world::graph::store::Graph;
use forma_world::lang::LangSession;
use forma_world::math::V3;

fn office(k: usize, x: f64, y: f64) -> String {
    let o = format!("campus/o_{k}/room");
    let mut p = vec![
        format!("make campus/o_{k} : group"),
        format!("make {o} : room 8m x 6m at=({x}m,{y}m,0m)"),
        format!("make {o}/desk : desk at=({}m,{}m,0m)", x + 1.5, y + 1.5),
        format!("pattern {o}/desk grid 3 x 2 step=2.2m"),
        format!("make {o}/chair : chair at=({}m,{}m,0m)", x + 1.5, y + 2.4),
        format!("pattern {o}/chair grid 3 x 2 step=2.2m"),
        format!("make {o}/shelf : shelf at=({}m,{}m,0m)", x + 7.2, y + 5.5),
        format!("make {o}/shelf2 : shelf at=({}m,{}m,0m)", x + 6.1, y + 5.5),
        format!("make {o}/shelf/books : books count=4 varied seed={k}"),
        format!(
            "make {o}/shelf2/books : books count=4 varied seed={}",
            k + 100
        ),
        format!(
            "make {o}/cabinet : cabinet at=({}m,{}m,0m)",
            x + 0.6,
            y + 5.5
        ),
        format!("make {o}/plant : plant at=({}m,{}m,0m)", x + 7.4, y + 0.8),
        format!("make {o}/crate : crate at=({}m,{}m,0m)", x + 4.0, y + 5.5),
        format!("pattern {o}/crate grid 2 x 1 step=60cm"),
    ];
    // `pattern` keeps the source's name and numbers the new members 1..5.
    for (d, desk) in ["desk", "desk_1", "desk_2", "desk_3", "desk_4", "desk_5"]
        .iter()
        .enumerate()
    {
        p.push(format!("make {o}/lamp_{} : lamp", d + 1));
        p.push(format!("put {o}/lamp_{} on {o}/{desk}", d + 1));
    }
    p.join("\n")
}

#[test]
fn verifier_t32_campus() {
    let out = std::env::var("LANG_VERIFY_OUT")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|_| {
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/lang_verify")
        })
        .join("t32v");
    std::fs::create_dir_all(&out).expect("dir");
    let mut s = LangSession::new(
        Graph::new("world"),
        Rules::from_gravity(V3::new(0.0, 0.0, -9.81)),
    );
    let mut patches = vec!["make campus : place; rule seed=11".to_string()];
    for k in 0..130 {
        let (x, y) = ((k % 13) as f64 * 10.0, (k / 13) as f64 * 8.0);
        patches.push(office(k + 1, x, y));
    }
    let edits = [
        "set lamps material=steel",
        "set desks height=72cm",
        "set things in campus where stem=book material=leather",
        "drop things on campus/o_3/room/shelf",
        "make each/rug : rug 2m x 1.5m for each rooms where area>=40m2",
        "set chairs in campus where x>50m material=pine",
        "set crates role=static",
        "set plants scale=1.3",
        "set cabinets material=steel",
        "rule door_clear=1m",
    ];
    let mut log = String::new();
    let t0 = std::time::Instant::now();
    for p in &patches {
        let r = s.call("world", p);
        log.push_str(&format!(
            ">>> {}\nok={}\n{}\n",
            p.replace('\n', "; "),
            r.ok,
            r.text
        ));
        assert!(r.ok, "{p}\n{}", r.text);
    }
    let build_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let a0 = s.gs.d.agg(&s.gs.g, s.gs.g.root).clone();
    log.push_str(&format!(
        "BUILD fails={} warns={} things={} build_ms={build_ms:.0}\n",
        a0.fails, a0.warns, a0.things
    ));
    std::fs::write(
        out.join("export_0.json"),
        export_json(&mut s.gs).to_string(),
    )
    .expect("w");
    for (i, e) in edits.iter().enumerate() {
        let r = s.call("world", e);
        log.push_str(&format!(">>> EDIT {e}\nok={}\n{}\n", r.ok, r.text));
        std::fs::write(
            out.join(format!("export_{}.json", i + 1)),
            export_json(&mut s.gs).to_string(),
        )
        .expect("w");
    }
    let a = s.gs.d.agg(&s.gs.g, s.gs.g.root).clone();
    log.push_str(&format!(
        "FINAL fails={} warns={} things={} build_ms={build_ms:.0}\n",
        a.fails, a.warns, a.things
    ));
    std::fs::write(out.join("log.txt"), log).expect("w");
    let p: Vec<String> = patches
        .iter()
        .cloned()
        .chain(edits.iter().map(|e| e.to_string()))
        .collect();
    std::fs::write(
        out.join("patches.json"),
        serde_json::to_string(&p).expect("json"),
    )
    .expect("w");
}
