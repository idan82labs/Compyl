//! `soft2-bench`: run a standard scenario, time it, check it, optionally write OBJ frames.
//!
//! ```text
//! soft2-bench <scene> [--n N] [--frames F] [--threads T] [--substeps S] [--no-self]
//!             [--fabric NAME] [--f32] [--obj DIR] [--every K] [--quiet]
//! scenes: drape_sphere drape_box tablecloth flag hanging_sign stack box_on_held_cloth
//!         cloth_dragged rope_lifts_mass
//! ```
use forma_soft::material::Fabric;
use forma_soft::metrics;
use forma_soft::real::Real;
use forma_soft::scenes::{self, Scene};
use std::io::Write;
use std::time::Instant;

struct Args {
    scene: String,
    n: usize,
    frames: usize,
    threads: usize,
    substeps: Option<usize>,
    self_col: bool,
    fabric: String,
    f32: bool,
    obj: Option<String>,
    every: usize,
    quiet: bool,
    check: bool,
    /// Global Newton solve (4 substeps, broad phase every substep, tol 1e-5 m/s, contact and
    /// limits inside the solve, joint rigid bodies) instead of the XPBD preview.
    newton: bool,
}

fn parse() -> Args {
    let mut a = Args {
        scene: "drape_sphere".into(),
        n: 141,
        frames: 90,
        threads: 0,
        substeps: None,
        self_col: true,
        fabric: "cotton".into(),
        f32: false,
        obj: None,
        every: 1,
        quiet: false,
        check: false,
        newton: false,
    };
    let v: Vec<String> = std::env::args().skip(1).collect();
    let mut i = 0;
    while i < v.len() {
        let next = |i: usize| v.get(i + 1).cloned().unwrap_or_default();
        match v[i].as_str() {
            "--n" => {
                a.n = next(i).parse().unwrap_or(a.n);
                i += 1;
            }
            "--frames" => {
                a.frames = next(i).parse().unwrap_or(a.frames);
                i += 1;
            }
            "--threads" => {
                a.threads = next(i).parse().unwrap_or(0);
                i += 1;
            }
            "--substeps" => {
                a.substeps = next(i).parse().ok();
                i += 1;
            }
            "--fabric" => {
                a.fabric = next(i);
                i += 1;
            }
            "--obj" => {
                a.obj = Some(next(i));
                i += 1;
            }
            "--every" => {
                a.every = next(i).parse().unwrap_or(1);
                i += 1;
            }
            "--no-self" => a.self_col = false,
            "--f32" => a.f32 = true,
            "--quiet" => a.quiet = true,
            "--check" => a.check = true,
            "--newton" => a.newton = true,
            s => a.scene = s.into(),
        }
        i += 1;
    }
    a
}

fn build<R: Real>(a: &Args) -> Option<Scene<R>> {
    let fab = Fabric::by_name(&a.fabric)?;
    let s = match a.scene.as_str() {
        "drape_sphere" => scenes::drape_sphere(a.n, &fab, a.self_col),
        "drape_box" => scenes::drape_box(a.n, &fab, a.self_col),
        "tablecloth" => scenes::tablecloth(a.n, &fab, a.self_col),
        "flag" => scenes::flag(a.n, &fab),
        "hanging_sign" => scenes::hanging_sign(a.n.min(64)),
        "stack" => scenes::stack(a.n, &fab),
        "box_on_held_cloth" => scenes::box_on_held_cloth(a.n, &fab),
        "cloth_dragged" => scenes::cloth_dragged(a.n, &fab),
        "rope_lifts_mass" => scenes::rope_lifts_mass(a.n.min(64)),
        _ => return None,
    };
    Some(s)
}

fn write_obj<R: Real>(dir: &str, frame: usize, s: &Scene<R>) -> std::io::Result<()> {
    std::fs::create_dir_all(dir)?;
    let mut f = std::io::BufWriter::new(std::fs::File::create(format!("{dir}/f{frame:04}.obj"))?);
    let m = &s.world.model;
    for i in 0..m.n() {
        let p = m.x.get(i);
        writeln!(
            f,
            "v {:.6} {:.6} {:.6}",
            p.x.to_f64(),
            p.y.to_f64(),
            p.z.to_f64()
        )?;
    }
    for o in &m.objects {
        writeln!(f, "o {}", o.name)?;
        for t in &m.tris[o.tris.clone()] {
            writeln!(f, "f {} {} {}", t[0] + 1, t[1] + 1, t[2] + 1)?;
        }
        if o.tris.is_empty() {
            for e in &m.edges[o.edges.clone()] {
                writeln!(f, "l {} {}", e[0] + 1, e[1] + 1)?;
            }
        }
    }
    // rigid bodies as poses: "# body name px py pz qw qx qy qz"
    for b in &s.rigid.bodies {
        let p = b.pose.p;
        let q = b.pose.q;
        writeln!(
            f,
            "# body {} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6}",
            b.name,
            p.x.to_f64(),
            p.y.to_f64(),
            p.z.to_f64(),
            q.w.to_f64(),
            q.v.x.to_f64(),
            q.v.y.to_f64(),
            q.v.z.to_f64()
        )?;
    }
    Ok(())
}

fn run<R: Real>(a: &Args) {
    let Some(mut s) = build::<R>(a) else {
        eprintln!("unknown scene or fabric");
        std::process::exit(2);
    };
    if a.newton {
        s.world.params.solver =
            forma_soft::world::Solver::Newton(forma_soft::newton::NewtonOptions {
                tol: std::env::var("NEWTON_TOL")
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(1e-5),
                self_budget: std::env::var("SELF_BUDGET").is_ok(),
                accel_tol: std::env::var("ACCEL_TOL")
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(0.0),
                max_iters: std::env::var("NEWTON_MAXIT")
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(50),
                // diagnostics overrides
                friction_eps_v: std::env::var("FRIC_EPS")
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(1e-4),
                hessian: match std::env::var("HESSIAN").as_deref() {
                    Ok("gn") => forma_soft::newton::MembraneHessian::GaussNewton,
                    Ok("projected") => forma_soft::newton::MembraneHessian::Projected,
                    Ok("kinetic") => forma_soft::newton::MembraneHessian::Kinetic,
                    Ok("exact") => forma_soft::newton::MembraneHessian::Exact,
                    _ => forma_soft::newton::MembraneHessian::GaussNewton,
                },
                barrier_scale: std::env::var("KAPPA")
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(1.0),
                contact_dhat: std::env::var("DHAT")
                    .ok()
                    .and_then(|v| v.parse().ok())
                    .unwrap_or(1e-3),
                obstacles: std::env::var("OBS_OUT").is_err(),
                limits: std::env::var("NO_LIMITS").is_err(),
                self_contact: std::env::var("SELF_OUT").is_err(),
                ..Default::default()
            });
        if std::env::var("NO_FRICTION").is_ok() {
            for o in &mut s.world.obstacles {
                o.mu_k = R::ZERO;
                o.mu_s = R::ZERO;
            }
            for c in &mut s.world.model.contact {
                c.mu_k = R::ZERO;
                c.mu_s = R::ZERO;
            }
        }
        s.world.params.substeps = 4;
        s.world.params.broad_every = 1;
        s.world.params.joint_rigid = true;
    }
    if let Some(ss) = a.substeps {
        s.world.params.substeps = ss;
    }
    if std::env::var("FROZEN").is_ok_and(|v| v == "0") {
        s.world.params.frozen_gradients = false;
    }
    let nv = s.world.model.n();
    println!(
        "scene={} real={} vertices={} tris={} substeps={} self={} threads={}",
        s.name,
        R::NAME,
        nv,
        s.world.model.tris.len(),
        s.world.params.substeps,
        s.world.params.self_collision,
        rayon_threads()
    );
    let mut times = Vec::new();
    for f in 0..a.frames {
        if let Some(d) = &a.obj {
            if f % a.every == 0 {
                if let Err(e) = write_obj(d, f, &s) {
                    eprintln!("obj: {e}");
                }
            }
        }
        let t = Instant::now();
        let (it0, so0) = (
            s.world.newton.stats.newton_iters,
            s.world.newton.stats.solves,
        );
        s.step();
        let (fit, fso) = (
            s.world.newton.stats.newton_iters - it0,
            s.world.newton.stats.solves - so0,
        );
        let ms = t.elapsed().as_secs_f64() * 1e3;
        times.push(ms);
        if !a.quiet {
            let si = if a.check {
                let pos: Vec<_> = (0..nv)
                    .map(|i| s.world.model.x.get(i).cast::<f64>())
                    .collect();
                metrics::self_intersections(&pos, &s.world.model.tris, &s.world.model.edges) as i64
            } else {
                -1
            };
            println!(
                "frame {f} ms={ms:.2} vmax={:.4} contacts={} pairs={} margin_use={:.2} self_x={si} newton_iters={fit} solves={fso} residual_a={:.3e}",
                s.world.max_speed(),
                s.world.last_contacts,
                s.world.selfcol.pairs.len(),
                s.world.selfcol.stats.margin_use,
                s.world.newton.stats.last_residual_a
            );
        }
    }
    if let Some(d) = &a.obj {
        let _ = write_obj(d, a.frames, &s);
    }
    let pos: Vec<_> = (0..nv)
        .map(|i| s.world.model.x.get(i).cast::<f64>())
        .collect();
    if let Ok(path) = std::env::var("DUMP_POS") {
        let mut t = String::new();
        for p in &pos {
            t += &format!("{:.17e} {:.17e} {:.17e}\n", p.x, p.y, p.z);
        }
        std::fs::write(path, t).expect("dump positions");
    }
    let selfx = metrics::self_intersections(&pos, &s.world.model.tris, &s.world.model.edges);
    let obs = metrics::obstacle_penetrations(&s.world.model.positions(), &s.world.obstacles, 0.0);
    let rig = metrics::rigid_penetrations(&s.world.model.positions(), &s.rigid, 0.0);
    let mut sorted = times.clone();
    sorted.sort_by(|x, y| x.partial_cmp(y).unwrap_or(std::cmp::Ordering::Equal));
    let mean = times.iter().sum::<f64>() / times.len().max(1) as f64;
    let p = &s.world.profile;
    let tot = p.total().max(1e-12);
    println!(
        "summary scene={} vertices={nv} frames={} mean_ms={mean:.2} median_ms={:.2} max_ms={:.2} \
         self_intersections={selfx} obstacle_penetrations={obs} rigid_penetrations={rig} vmax_end={:.5} max_margin_use={:.2} \
         frozen_particles={} freeze_substeps={} newton_iters={} solves={} iters_per_solve={:.2} unconverged={} filtered_iters={} shifted={} kinetic_retries={} ccd_limited={} budget_limited={} self_infeasible={} self_thinned={} selfcol_overflow={}",
        s.name,
        a.frames,
        sorted.get(sorted.len() / 2).copied().unwrap_or(0.0),
        sorted.last().copied().unwrap_or(0.0),
        s.world.max_speed(),
        s.world.max_margin_use,
        s.world.frozen_particles,
        s.world.freeze_substeps,
        s.world.newton.stats.newton_iters,
        s.world.newton.stats.solves,
        s.world.newton.stats.newton_iters as f64 / s.world.newton.stats.solves.max(1) as f64,
        s.world.newton.stats.unconverged,
        s.world.newton.stats.filtered_iters,
        s.world.newton.stats.shifted_factorisations,
        s.world.newton.stats.kinetic_retries,
        s.world.newton.stats.ccd_limited,
        s.world.newton.stats.budget_limited,
        s.world.newton.stats.self_infeasible,
        s.world.newton.stats.self_thinned,
        s.world.selfcol.stats.overflow
    );
    println!(
        "profile_pct predict={:.1} broad={:.1} membrane={:.1} bending={:.1} other={:.1} obstacles={:.1} rigid={:.1} self={:.1} velocity={:.1}",
        100.0 * p.predict / tot,
        100.0 * p.broad / tot,
        100.0 * p.membrane / tot,
        100.0 * p.bending / tot,
        100.0 * p.other_elastic / tot,
        100.0 * p.obstacles / tot,
        100.0 * p.rigid / tot,
        100.0 * p.self_contact / tot,
        100.0 * p.velocity / tot
    );
}

fn rayon_threads() -> usize {
    rayon::current_num_threads()
}

#[cfg(feature = "gpu")]
fn gpu_bench(a: &Args) {
    use forma_soft::gpu::{GpuObstacles, GpuSoft};
    let fab = Fabric::by_name(&a.fabric).unwrap_or_else(Fabric::cotton);
    let mut s = scenes::drape_sphere::<f32>(a.n, &fab, false);
    s.world.params.air_density = 0.0;
    if let Some(ss) = a.substeps {
        s.world.params.substeps = ss;
    }
    let obs = GpuObstacles {
        sphere: Some(([0.0, 0.0, 0.3], 0.3, 0.4, 0.3)),
        plane: Some((0.0, 0.5, 0.4)),
    };
    let allow_sw = std::env::var("FORMA_SOFT_ALLOW_SOFTWARE_GPU").is_ok();
    let mut g = match GpuSoft::new(&s.world.model, &s.world.params, obs, allow_sw) {
        Ok(g) => g,
        Err(e) => {
            eprintln!(
                "gpu: {e} (set FORMA_SOFT_ALLOW_SOFTWARE_GPU=1 to accept a software adapter)"
            );
            std::process::exit(2);
        }
    };
    let nv = s.world.model.n();
    println!(
        "gpu adapter={} backend={} type={} vertices={nv} substeps={} colours(m/h/d)={}/{}/{}",
        g.info.name,
        g.info.backend,
        g.info.device_type,
        s.world.params.substeps,
        s.world.model.membranes.colors.len(),
        s.world.model.hinges.colors.len(),
        s.world.model.dists.colors.len()
    );
    // warm-up frame (pipeline compile), then timed frames with a sync at the end
    let _ = g.step(1.0 / 30.0);
    let _ = g.positions();
    let t = Instant::now();
    for _ in 0..a.frames {
        if let Err(e) = g.step(1.0 / 30.0) {
            eprintln!("gpu: {e}");
            std::process::exit(2);
        }
    }
    let _ = g.positions();
    let ms = t.elapsed().as_secs_f64() * 1e3 / a.frames as f64;
    let vi = nv as f64 * s.world.params.substeps as f64 * 30.0;
    println!(
        "gpu summary vertices={nv} frames={} ms_per_frame={ms:.2} vertex_substeps_per_s={:.3e}",
        a.frames,
        vi * (1000.0 / 30.0) / ms
    );
}

fn main() {
    let a = parse();
    if a.scene == "gpu" {
        #[cfg(feature = "gpu")]
        {
            gpu_bench(&a);
            return;
        }
        #[cfg(not(feature = "gpu"))]
        {
            eprintln!("build with --features gpu");
            std::process::exit(2);
        }
    }
    let pool = rayon::ThreadPoolBuilder::new()
        .num_threads(a.threads)
        .build();
    let go = || {
        if a.f32 {
            run::<f32>(&a)
        } else {
            run::<f64>(&a)
        }
    };
    match pool {
        Ok(p) => p.install(go),
        Err(_) => go(),
    }
}
