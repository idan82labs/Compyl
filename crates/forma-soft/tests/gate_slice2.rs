//! Slice-2 gates set by the lead (tolerances stated before the runs):
//! * box on held cloth with the joint rigid–cloth solve, 60 s, at box : cloth mass ratios
//!   1:1, 100:1, 10,000:1: total energy (cloth and box) never rises by more than 1e-9 J in a
//!   frame (the brief's energy bound), the box stays above the cloth's pinned corners minus 1 m,
//!   and everything is finite;
//! * garments on a walking skinned figure (skirt and loose shirt): 0 crossings and 0 cloth
//!   vertices more than 1 mm inside the body in every frame, and at rest (< 1 mm/s) at the end.
use forma_soft::coupling::NoRigid;
use forma_soft::garment::{tube_garment, BodyAttach, SkinnedBody, WalkingFigure};
use forma_soft::material::Fabric;
use forma_soft::metrics;
use forma_soft::model::{ClothOptions, SceneBuilder};
use forma_soft::newton::NewtonOptions;
use forma_soft::scenes;
use forma_soft::world::{SleepParams, Solver};
use forma_soft::{Params, SoftWorld};

fn newton() -> Solver {
    Solver::Newton(NewtonOptions {
        tol: 1e-5,
        ..Default::default()
    })
}

fn box_ratio(ratio: f64) -> (f64, f64, bool) {
    let mut s = scenes::box_on_held_cloth::<f64>(41, &Fabric::cotton());
    let cloth_mass: f64 = s.world.model.mass.iter().sum();
    {
        let b = &mut s.rigid.bodies[0];
        let k = ratio * cloth_mass / b.mass;
        b.inertia = b.inertia * k;
        b.mass *= k;
    }
    s.world.params.solver = newton();
    s.world.params.substeps = 4;
    s.world.params.broad_every = 1;
    s.world.params.joint_rigid = true;
    let g = s.world.params.gravity;
    let energy = |s: &scenes::Scene<f64>| {
        let b = &s.rigid.bodies[0];
        let pe = -b.mass * (g[0] * b.pose.p.x + g[1] * b.pose.p.y + g[2] * b.pose.p.z);
        s.world.energy().total() + b.kinetic_energy() + pe
    };
    let mut prev = energy(&s);
    let mut worst: f64 = 0.0;
    let mut lowest = f64::MAX;
    for _ in 0..(60.0 / s.dt).round() as usize {
        s.step();
        let e = energy(&s);
        worst = worst.max(e - prev);
        prev = e;
        lowest = lowest.min(s.rigid.bodies[0].pose.p.z);
    }
    (worst, lowest, prev.is_finite())
}

#[test]
fn gate_coupling_box_on_held_cloth_60s_mass_ratios() {
    let ratios = [1.0, 100.0, 10_000.0];
    let res: Vec<_> = std::thread::scope(|sc| {
        let hs: Vec<_> = ratios
            .iter()
            .map(|&r| sc.spawn(move || box_ratio(r)))
            .collect();
        hs.into_iter().map(|h| h.join().expect("run")).collect()
    });
    let mut failures = Vec::new();
    for (r, (rise, lowest, finite)) in ratios.iter().zip(res) {
        println!("ratio {r}: largest one-frame energy rise {rise:.3e} J, lowest box z {lowest:.4} m, finite {finite}");
        if rise > 1e-9 || lowest < 0.0 || !finite {
            failures.push(format!(
                "ratio {r}: rise {rise:.3e} J, lowest z {lowest:.4}"
            ));
        }
    }
    assert!(failures.is_empty(), "mass-ratio gate not met: {failures:?}");
}

#[test]
fn gate_garments_walking_figure() {
    let dt = 1.0 / 30.0;
    let fig = WalkingFigure::new(0.35, 1.0, 3.0);
    let pos0 = fig.positions(0.0);
    let skirt = tube_garment(0.175, 0.95, 0.32, 0.55, 48, 16);
    let shirt = tube_garment(0.19, 1.38, 0.24, 0.85, 48, 20);
    let mut b = SceneBuilder::new();
    let opts = |name: &str| ClothOptions {
        name: name.into(),
        long_range: None,
        ..Default::default()
    };
    let s0 = b.add_cloth(&skirt, &Fabric::cotton(), &opts("skirt"));
    let s1 = b.add_cloth(&shirt, &Fabric::wool(), &opts("shirt"));
    let nearest = |p: [f64; 3]| {
        (0..pos0.len())
            .min_by(|&i, &j| {
                let d = |k: usize| {
                    (p[0] - pos0[k][0]).powi(2)
                        + (p[1] - pos0[k][1]).powi(2)
                        + (p[2] - pos0[k][2]).powi(2)
                };
                d(i).total_cmp(&d(j))
            })
            .unwrap_or(0)
    };
    let mut attach = Vec::new();
    for (base, mesh) in [(s0, &skirt), (s1, &shirt)] {
        for i in 0..48 {
            let p = mesh.pos[i];
            let k = nearest(p);
            b.pin(base + i);
            attach.push(BodyAttach {
                particle: (base + i) as u32,
                body: 0,
                vertex: k as u32,
                offset: [p[0] - pos0[k][0], p[1] - pos0[k][1], p[2] - pos0[k][2]],
            });
        }
    }
    let mut w: SoftWorld<f64> = SoftWorld::new(
        b.build(),
        Params {
            substeps: 4,
            broad_every: 1,
            self_collision: true,
            air_density: 0.0,
            sleep: Some(SleepParams::default()),
            solver: newton(),
            ..Default::default()
        },
    );
    w.skinned.push(SkinnedBody::new(
        "body",
        fig.tris.clone(),
        pos0.clone(),
        0.4,
    ));
    w.body_attach = attach;
    let (mut worst_x, mut worst_pen) = (0usize, 0usize);
    for f in 0..240 {
        w.skinned[0].set_frame(&fig.positions((f + 1) as f64 * dt), dt);
        w.step(dt, &mut NoRigid);
        let pos = w.model.positions();
        worst_x = worst_x.max(metrics::self_intersections(
            &pos,
            &w.model.tris,
            &w.model.edges,
        ));
        worst_pen = worst_pen.max(
            pos.iter()
                .filter(|p| w.skinned[0].signed_distance(**p) < -1e-3)
                .count(),
        );
    }
    let v = w.max_speed();
    println!("garments: worst crossings {worst_x}, worst body penetrations > 1 mm {worst_pen}, final speed {v:.3e} m/s, asleep {}/{}", w.is_asleep(0), w.is_asleep(1));
    assert!(
        worst_x == 0 && worst_pen == 0 && v < 1e-3,
        "garment gate not met: crossings {worst_x}, penetrations {worst_pen}, final speed {v:.3e}"
    );
}
