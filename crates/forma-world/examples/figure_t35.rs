//! T35 evidence: 200 seeded figures against the ANSUR II survey, rig validity, build time,
//! segment masses against de Leva, deformation at the standard poses.
//!
//! ```text
//! cargo run --release -p forma-world --example figure_t35 -- <out_dir> [n]
//! ```
//!
//! Writes `<out_dir>/t35.md`, `<out_dir>/anthropometry.csv`, `<out_dir>/deformation.csv`,
//! and OBJ exports of eight sampled people (for the independent referee and pictures).

use std::fmt::Write as _;
use std::fs;
use std::path::PathBuf;
use std::time::Instant;

use forma_figure::figure::{Figure, Prep};
use forma_figure::quality::{self, Method};
use forma_figure::segments::{self, Segment};
use forma_figure::FigureSpec;

fn pct(v: &mut [f64], p: f64) -> f64 {
    v.sort_by(f64::total_cmp);
    if v.is_empty() {
        return f64::NAN;
    }
    let i = ((v.len() - 1) as f64 * p).round() as usize;
    v[i]
}

/// ANSUR II column → values (metres or kg).
fn survey(path: &PathBuf, col: &str) -> Vec<f64> {
    let Ok(bytes) = fs::read(path) else {
        return Vec::new();
    };
    // The male file is not valid UTF-8 (Latin-1 bytes in free-text columns).
    let text = String::from_utf8_lossy(&bytes);
    let mut lines = text.lines();
    let head: Vec<&str> = lines.next().unwrap_or("").split(',').collect();
    let Some(k) = head.iter().position(|h| *h == col) else {
        return Vec::new();
    };
    let scale = if col == "weightkg" { 0.1 } else { 1e-3 };
    lines
        .filter_map(|l| l.split(',').nth(k).and_then(|x| x.parse::<f64>().ok()))
        .map(|x| x * scale)
        .collect()
}

fn walk_world() -> forma_world::types::World {
    use forma_world::math::{Pose, Quat, V3};
    use forma_world::types::{
        Body, BodyKind, ColliderShape, MassProps, PhysMaterial, Provenance, TriMeshData, World,
        WorldRules,
    };
    let half = V3::new(10.0, 10.0, 0.1);
    let verts: Vec<V3> = (0..8)
        .map(|i| {
            V3::new(
                if i & 1 == 0 { -half.x } else { half.x },
                if i & 2 == 0 { -half.y } else { half.y },
                if i & 4 == 0 { -half.z } else { half.z },
            )
        })
        .collect();
    let tris = vec![
        [0, 2, 1],
        [1, 2, 3],
        [4, 5, 6],
        [5, 7, 6],
        [0, 1, 4],
        [1, 5, 4],
        [2, 6, 3],
        [3, 6, 7],
        [0, 4, 2],
        [2, 4, 6],
        [1, 3, 5],
        [3, 7, 5],
    ];
    let est = || Provenance::Estimated {
        reason: "T35".into(),
    };
    World {
        rules: WorldRules::default(),
        bodies: vec![Body {
            name: "floor".into(),
            kind: BodyKind::Static,
            mesh: std::sync::Arc::new(TriMeshData {
                verts,
                tris,
                watertight: true,
            }),
            rest: Pose::from_parts(V3::new(0.0, 0.0, -0.1), Quat::IDENTITY),
            collider: ColliderShape::Box { half },
            mass: MassProps {
                mass: 0.0,
                volume: 8.0 * half.x * half.y * half.z,
                com_local: V3::ZERO,
                inertia_local: forma_world::math::M3::IDENTITY,
                how: est(),
            },
            material: PhysMaterial {
                name: "wood".into(),
                density: 600.0,
                friction: 0.6,
                restitution: 0.2,
                how: est(),
            },
            notes: vec![],
        }],
        characters: vec![],
        fps: 24.0,
        frame_start: 1,
    }
}

fn dims(f: &Figure) -> [f64; 7] {
    let a = &f.anthro;
    [
        a.stature,
        a.mass,
        a.biacromial,
        a.hip_breadth,
        a.crotch_height,
        a.acromion_radiale,
        a.foot_length,
    ]
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let out = PathBuf::from(
        args.first()
            .cloned()
            .unwrap_or_else(|| "docs/world/evidence/figures".into()),
    );
    let n: usize = args.get(1).and_then(|x| x.parse().ok()).unwrap_or(200);
    fs::create_dir_all(&out).expect("out dir");
    let t_load = Instant::now();
    let prep = Prep::load_default().expect("assets: run bench/world/figures/fetch_assets.sh");
    let load_ms = t_load.elapsed().as_secs_f64() * 1e3;
    let names = [
        "stature",
        "mass",
        "shoulders",
        "hips",
        "legs",
        "arms",
        "feet",
    ];
    let cols = [
        "stature",
        "weightkg",
        "biacromialbreadth",
        "hipbreadth",
        "crotchheight",
        "acromionradialelength",
        "footlength",
    ];
    let mut csv = String::from("seed,sex,iterations,build_ms,defects,extrapolated");
    for nm in names {
        let _ = write!(csv, ",{nm}_req,{nm}_got,{nm}_rel");
    }
    csv.push('\n');
    let mut rel: Vec<Vec<f64>> = vec![Vec::new(); 7];
    let mut got: [[Vec<f64>; 7]; 2] = Default::default();
    let mut times = Vec::new();
    let mut defects_total = 0usize;
    let mut defect_codes: Vec<String> = Vec::new();
    let mut extrap = 0usize;
    let mut seg_frac: [[f64; 14]; 2] = [[0.0; 14]; 2];
    let mut seg_n = [0usize; 2];
    let mut com_ratio: [Vec<f64>; 2] = Default::default();
    let mut samples: Vec<Figure> = Vec::new();
    for i in 0..n {
        let male = i % 2 == 0;
        let stmt = format!(
            "{} vary=1 seed={}",
            if male { "male" } else { "female" },
            1000 + i
        );
        let spec = FigureSpec::parse(&stmt).expect("spec");
        let f = match forma_figure::build(&prep, &spec) {
            Ok(f) => f,
            Err(e) => {
                println!("{stmt}: {e}");
                continue;
            }
        };
        let d = f.defects();
        defects_total += d.len();
        for x in &d {
            defect_codes.push(format!("{stmt}: {} {}", x.code, x.message));
        }
        if !f.solve.extrapolated.is_empty() {
            extrap += 1;
        }
        times.push(f.build_ms);
        let t = &f.targets;
        let req = [
            t.stature,
            t.mass,
            t.shoulders,
            t.hips,
            t.legs,
            t.arms,
            t.feet,
        ];
        let g = dims(&f);
        let _ = write!(
            csv,
            "{},{},{},{:.1},{},{}",
            1000 + i,
            if male { "m" } else { "f" },
            f.solve.iterations,
            f.build_ms,
            d.len(),
            f.solve.extrapolated.join("+")
        );
        let sx = usize::from(!male);
        for k in 0..7 {
            let r = (g[k] - req[k]) / req[k];
            rel[k].push(r.abs());
            got[sx][k].push(g[k]);
            let _ = write!(csv, ",{:.5},{:.5},{:.5}", req[k], g[k], r);
        }
        csv.push('\n');
        for (j, s) in segments::ALL.iter().enumerate() {
            let m: f64 = f
                .mass
                .segments
                .iter()
                .filter(|x| x.segment == *s)
                .map(|x| x.mass)
                .sum();
            seg_frac[sx][j] += m / f.anthro.mass;
        }
        seg_n[sx] += 1;
        com_ratio[sx].push(f.anthro.com_height / f.anthro.stature);
        if i < 8 {
            samples.push(f);
        }
    }
    fs::write(out.join("anthropometry.csv"), &csv).expect("csv");

    let mut md = String::new();
    let _ = writeln!(
        md,
        "# T35 figures — measured (generated by `cargo run --release -p forma-world --example figure_t35`)\n"
    );
    let _ = writeln!(
        md,
        "Machine: {} logical CPUs, release build, asset load {load_ms:.0} ms (once per process, excluded from build time).\n",
        std::thread::available_parallelism().map(|x| x.get()).unwrap_or(0)
    );
    let _ = writeln!(
        md,
        "## Requested vs realised ({} figures, half male, `vary=1`, seeds 1000–{})\n",
        times.len(),
        1000 + n - 1
    );
    let _ = writeln!(
        md,
        "Gates: stature ≤ 1 %, mass ≤ 3 %, others ≤ 3 % (|realised − requested| / requested).\n"
    );
    let _ = writeln!(md, "| dimension | median | p95 | max | over gate | gate |");
    let _ = writeln!(md, "|---|---|---|---|---|---|");
    for k in 0..7 {
        let gate = if k == 0 { 0.01 } else { 0.03 };
        let over = rel[k].iter().filter(|x| **x > gate).count();
        let mut v = rel[k].clone();
        let _ = writeln!(
            md,
            "| {} | {:.3} % | {:.3} % | {:.3} % | {over} | {} % |",
            names[k],
            100.0 * pct(&mut v.clone(), 0.5),
            100.0 * pct(&mut v.clone(), 0.95),
            100.0 * pct(&mut v, 1.0),
            gate * 100.0
        );
    }
    let _ = writeln!(md, "\nFigures that used extrapolated targets (beyond the asset range, flagged in their report): {extrap} of {}.\n", times.len());

    let root = std::env::var("FORMA_FIGURE_ASSETS")
        .map(PathBuf::from)
        .unwrap_or_else(|_| {
            PathBuf::from(std::env::var("HOME").unwrap_or_default()).join(".cache/forma-figure")
        });
    let _ = writeln!(
        md,
        "## Population spread against ANSUR II (realised values; survey percentiles 5 / 50 / 95)\n"
    );
    let _ = writeln!(
        md,
        "| sex | dimension | figures p5 | p50 | p95 | survey p5 | p50 | p95 |"
    );
    let _ = writeln!(md, "|---|---|---|---|---|---|---|---|");
    for (sx, file, word) in [
        (0usize, "ANSUR_II_MALE_Public.csv", "male"),
        (1, "ANSUR_II_FEMALE_Public.csv", "female"),
    ] {
        for k in 0..7 {
            let mut s = survey(&root.join("ansur2").join(file), cols[k]);
            let mut g = got[sx][k].clone();
            let unit = if k == 1 { 1.0 } else { 100.0 };
            let u = if k == 1 { "kg" } else { "cm" };
            let _ = writeln!(
                md,
                "| {word} | {} ({u}) | {:.1} | {:.1} | {:.1} | {:.1} | {:.1} | {:.1} |",
                names[k],
                unit * pct(&mut g.clone(), 0.05),
                unit * pct(&mut g.clone(), 0.5),
                unit * pct(&mut g, 0.95),
                unit * pct(&mut s.clone(), 0.05),
                unit * pct(&mut s.clone(), 0.5),
                unit * pct(&mut s, 0.95)
            );
        }
    }

    let _ = writeln!(md, "\n## Rig validity over the {} figures\n", times.len());
    let _ = writeln!(md, "Defects: {defects_total}.");
    for c in defect_codes.iter().take(20) {
        let _ = writeln!(md, "- {c}");
    }
    let mut t = times.clone();
    let _ = writeln!(
        md,
        "\n## Build time (base density, single thread)\n\nmedian {:.0} ms, p95 {:.0} ms, max {:.0} ms (gate < 200 ms).\n",
        pct(&mut t.clone(), 0.5),
        pct(&mut t.clone(), 0.95),
        pct(&mut t, 1.0)
    );

    let _ = writeln!(
        md,
        "## Segment masses against de Leva (1996), mean fraction of body mass\n"
    );
    let _ = writeln!(md, "Measured: voxelised volume (6 mm) × Dempster densities, segments by dominant skin weight cut at joint-centre planes. Gate stated before measuring: within ±30 % (relative) of de Leva for each segment.\n");
    let _ = writeln!(
        md,
        "| segment | male ours | male de Leva | ratio | female ours | female de Leva | ratio |"
    );
    let _ = writeln!(md, "|---|---|---|---|---|---|---|");
    for (j, s) in segments::ALL.iter().enumerate() {
        if matches!(
            s,
            Segment::UpperArmR
                | Segment::ForearmR
                | Segment::HandR
                | Segment::ThighR
                | Segment::ShankR
                | Segment::FootR
        ) {
            continue;
        }
        let m = seg_frac[0][j] / seg_n[0].max(1) as f64;
        let f = seg_frac[1][j] / seg_n[1].max(1) as f64;
        let (dm, df) = (
            s.de_leva_mass_fraction(true),
            s.de_leva_mass_fraction(false),
        );
        let _ = writeln!(
            md,
            "| {} | {:.2} % | {:.2} % | {:.2} | {:.2} % | {:.2} % | {:.2} |",
            s.code(),
            100.0 * m,
            100.0 * dm,
            m / dm,
            100.0 * f,
            100.0 * df,
            f / df
        );
    }
    let mut cm = com_ratio[0].clone();
    let mut cf = com_ratio[1].clone();
    let _ = writeln!(
        md,
        "\nWhole-body COM height / stature: male median {:.3}, female median {:.3} (literature for standing adults ≈ 0.55–0.57).\n",
        pct(&mut cm, 0.5),
        pct(&mut cf, 0.5)
    );

    // Deformation on three figures.
    let mut dcsv = String::from(
        "figure,motion,method,angle_deg,dvol_pct,penetration_mm,twist_area,valid,pass\n",
    );
    let _ = writeln!(md, "## Deformation at the standard poses (left side)\n");
    let _ = writeln!(md, "Gates (stated before measuring, `quality.rs`): |ΔV| ≤ 10 % of the adjacent segments; penetration ≤ 25 mm at elbow/knee ≥ 120°, ≤ 10 mm elsewhere; twist area ≥ 85 %.\n");
    let _ = writeln!(
        md,
        "| figure | method | poses | pass | worst ΔV % | worst pen mm (pose) | worst twist area |"
    );
    let _ = writeln!(md, "|---|---|---|---|---|---|---|");
    for (who, stmt) in [
        ("short", "female age=40 height=1.52m seed=11"),
        ("tall", "male age=28 height=1.95m seed=12"),
        ("heavy", "male age=45 height=1.75m mass=115kg seed=13"),
    ] {
        let f = forma_figure::build(&prep, &FigureSpec::parse(stmt).expect("spec")).expect("build");
        let all = quality::measure_all(&f);
        for method in [Method::Lbs, Method::Dqs] {
            let s: Vec<&quality::Sample> = all.iter().filter(|x| x.method == method).collect();
            let pass = s.iter().filter(|x| x.passes()).count();
            let wv =
                s.iter()
                    .map(|x| x.dvol_pct)
                    .fold(0.0f64, |a, b| if b.abs() > a.abs() { b } else { a });
            let wp = s
                .iter()
                .max_by(|a, b| a.penetration.total_cmp(&b.penetration));
            let wt = s.iter().filter_map(|x| x.twist_area).fold(1.0f64, f64::min);
            let _ = writeln!(
                md,
                "| {who} | {} | {} | {pass} | {wv:+.2} | {} | {wt:.3} |",
                method.code(),
                s.len(),
                wp.map_or("-".into(), |x| format!(
                    "{:.1} ({} {:.0}°)",
                    x.penetration * 1e3,
                    x.motion.code(),
                    x.angle
                ))
            );
        }
        for x in &all {
            let _ = writeln!(
                dcsv,
                "{who},{},{},{:.0},{:.3},{:.2},{},{},{}",
                x.motion.code(),
                x.method.code(),
                x.angle,
                x.dvol_pct,
                x.penetration * 1e3,
                x.twist_area.map_or(String::new(), |a| format!("{a:.4}")),
                x.valid,
                x.passes()
            );
        }
        let rest_contacts = quality::rest_contacts(&f.positions, &f.tris());
        let _ = writeln!(md, "| {who} | rest | – | – | – | {rest_contacts} skin vertices already in contact at rest (asset creases, excluded) | – |");
    }
    fs::write(out.join("deformation.csv"), dcsv).expect("csv");

    // Walk planning over sampled figures: how often the planner keeps the pelvis up.
    let n_walk = n.min(40);
    let flat = walk_world();
    let facing_x = forma_world::math::Pose::from_parts(
        forma_world::math::V3::ZERO,
        forma_world::math::Quat::from_rotation_z(std::f64::consts::FRAC_PI_2),
    );
    let mut ok = 0usize;
    let mut collapsed = Vec::new();
    let mut errors = 0usize;
    for i in 0..n_walk {
        let stmt = format!(
            "{} vary=1 seed={}",
            if i % 2 == 0 { "male" } else { "female" },
            1000 + i
        );
        let Ok(fc) = forma_world::figure::make(&prep, "w", &stmt, facing_x) else {
            errors += 1;
            continue;
        };
        let ch = &fc.character;
        let acts = [forma_world::motion::Action::Walk {
            to: forma_world::motion::Target::Point(forma_world::math::V3::new(6.0, 0.0, 0.0)),
            speed: forma_world::motion::Speed::Auto,
        }];
        match forma_world::motion::plan(
            &flat,
            ch,
            &acts,
            &forma_world::motion::PlanOptions::default(),
        ) {
            Ok(p) => {
                let h = ch
                    .skeleton
                    .joint(forma_world::skeleton::Role::Hips)
                    .expect("hips");
                let rest = ch.skeleton.fk(&ch.skeleton.rest_frame(ch.root_rest))[h]
                    .translation
                    .z;
                let low = p
                    .clip
                    .frames
                    .iter()
                    .map(|f| ch.skeleton.fk(f)[h].translation.z)
                    .fold(f64::INFINITY, f64::min);
                if low / rest >= 0.6 {
                    ok += 1;
                } else {
                    collapsed.push(format!(
                        "{stmt} ({:.2} m, {:.0} y; min pelvis {:.2} of rest)",
                        fc.figure.anthro.stature,
                        fc.figure.targets.age,
                        low / rest
                    ));
                }
            }
            Err(_) => errors += 1,
        }
    }
    let _ = writeln!(
        md,
        "\n## Walk planning (6 m flat) over the first {n_walk} figures\n"
    );
    let _ = writeln!(md, "Pelvis kept above 60 % of its rest height: {ok}; collapsed (planner output with the pelvis near the floor, not flagged by the motion lint): {}; plan errors: {errors}.\n", collapsed.len());
    for c in &collapsed {
        let _ = writeln!(md, "- {c}");
    }

    // Exports of eight sampled people.
    let ex = out.join("samples");
    fs::create_dir_all(&ex).expect("samples dir");
    for (i, f) in samples.iter().enumerate() {
        let name = format!("person_{i}");
        forma_figure::export::write_obj(
            &ex.join(format!("{name}.obj")),
            &f.positions,
            &f.quads,
            &f.uvs,
            &f.quad_uv,
        )
        .expect("obj");
        let _ = fs::write(
            ex.join(format!("{name}.txt")),
            forma_figure::report::brief(f, &name, 0),
        );
    }
    fs::write(out.join("t35.md"), &md).expect("md");
    print!("{md}");
}
