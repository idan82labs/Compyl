//! Scene gates from the brief (tolerances are the brief's unless marked "stated here"):
//! * collision: zero penetration (0 edge–triangle crossings, 0 obstacle penetrations) on the
//!   sphere drape at 41² checked after every substep, and at 141² (20k vertices) checked after
//!   every frame; the five-sheet stack with 0 crossings;
//! * coupling: box resting on a held cloth, cloth dragged by a moving body, rope lifting a mass;
//! * rest: cloth on a box at rest by 6 s, box on held cloth by 3 s, tablecloth by 4 s
//!   ("at rest" = every particle and dynamic body slower than 1 mm/s), staying at rest for 10 s,
//!   and waking when touched;
//! * speed: 20,000-vertex drape with self-collision ≤ 40 ms per 1/30 s frame on this machine's
//!   cores.
//!
//! Unmet gates fail here with their measured numbers (docs/world/soft2_gates.md).
use forma_soft::coupling::NoRigid;
use forma_soft::material::Fabric;
use forma_soft::metrics;
use forma_soft::scenes::{self, Scene};
use forma_soft::V3;

fn positions(s: &Scene<f64>) -> Vec<V3<f64>> {
    (0..s.world.model.n())
        .map(|i| s.world.model.x.get(i))
        .collect()
}

fn crossings(s: &Scene<f64>) -> usize {
    metrics::self_intersections(&positions(s), &s.world.model.tris, &s.world.model.edges)
}

fn penetrations(s: &Scene<f64>) -> (usize, usize) {
    let p = s.world.model.positions();
    (
        metrics::obstacle_penetrations(&p, &s.world.obstacles, 0.0),
        metrics::rigid_penetrations(&p, &s.rigid, 0.0),
    )
}

fn speed(s: &Scene<f64>) -> f64 {
    let b = s
        .rigid
        .bodies
        .iter()
        .filter(|b| !b.kinematic)
        .map(|b| b.pose.v.norm())
        .fold(0.0, f64::max);
    s.world.max_speed().max(b)
}

#[test]
fn gate_zero_penetration_sphere_drape_41_every_substep() {
    let mut s = scenes::drape_sphere::<f64>(41, &Fabric::cotton(), true);
    let ns = s.world.params.substeps;
    let h = s.dt / ns as f64;
    s.world.params.substeps = 1;
    let (mut worst_x, mut worst_o) = (0usize, 0usize);
    for _ in 0..(ns * 60) {
        s.world.step(h, &mut NoRigid);
        worst_x = worst_x.max(crossings(&s));
        worst_o = worst_o.max(penetrations(&s).0);
    }
    println!("41² every substep: worst crossings {worst_x}, worst obstacle penetrations {worst_o}");
    assert!(
        worst_x == 0 && worst_o == 0,
        "crossings {worst_x}, obstacle penetrations {worst_o}"
    );
}

#[test]
fn gate_zero_penetration_sphere_drape_20k_every_frame() {
    let mut s = scenes::drape_sphere::<f64>(141, &Fabric::cotton(), true);
    let (mut worst_x, mut worst_o) = (0usize, 0usize);
    for _ in 0..60 {
        s.step();
        worst_x = worst_x.max(crossings(&s));
        worst_o = worst_o.max(penetrations(&s).0);
    }
    println!(
        "20k ({} vertices) every frame: worst crossings {worst_x}, worst obstacle penetrations {worst_o}",
        s.world.model.n()
    );
    assert!(
        worst_x == 0 && worst_o == 0,
        "crossings {worst_x}, obstacle penetrations {worst_o}"
    );
}

#[test]
fn gate_five_sheet_stack_zero_crossings() {
    let mut s = scenes::stack::<f64>(31, &Fabric::cotton());
    let (mut worst_x, mut worst_o, mut worst_r) = (0usize, 0usize, 0usize);
    for _ in 0..120 {
        s.step();
        worst_x = worst_x.max(crossings(&s));
        let (o, r) = penetrations(&s);
        worst_o = worst_o.max(o);
        worst_r = worst_r.max(r);
    }
    let v = speed(&s);
    println!("stack 5 × 31², 4 s: worst crossings {worst_x}, obstacle {worst_o}, rigid {worst_r}, final speed {v:.3e} m/s");
    assert!(
        worst_x == 0 && worst_o == 0 && worst_r == 0 && v.is_finite(),
        "crossings {worst_x}, obstacle {worst_o}, rigid {worst_r}"
    );
}

/// Rest gate: at rest by `stated` s and sustained from then on, at rest for the next 10 s, and
/// a 0.5 m/s poke of the middle particle wakes the object.
fn rest_gate(name: &str, mut s: Scene<f64>, stated: f64) {
    let frames = (stated / s.dt).round() as usize;
    let mut rest_from: Option<usize> = None;
    for f in 0..frames {
        s.step();
        if speed(&s) < 1e-3 {
            rest_from.get_or_insert(f);
        } else {
            rest_from = None;
        }
    }
    let at_stated = speed(&s);
    let mut worst: f64 = 0.0;
    for _ in 0..(10.0 / s.dt).round() as usize {
        s.step();
        worst = worst.max(speed(&s));
    }
    let mid = s.world.model.n() / 2;
    s.world.poke(mid, V3::new(0.0, 0.0, 0.5));
    s.step();
    let woke = !s.world.is_asleep(s.world.model.object_of[mid] as usize) && speed(&s) > 1e-3;
    println!(
        "{name}: speed at {stated} s {at_stated:.3e} m/s (at rest since {}), max over next 10 s {worst:.3e} m/s, woke when touched {woke}",
        rest_from
            .map(|f| format!("{:.2} s", (f + 1) as f64 * s.dt))
            .unwrap_or("never".into())
    );
    assert!(
        at_stated < 1e-3 && worst < 1e-3 && woke,
        "{name}: at {stated} s {at_stated:.3e} m/s, next 10 s max {worst:.3e} m/s, woke {woke}"
    );
}

#[test]
fn gate_rest_cloth_on_box_by_6s() {
    rest_gate(
        "drape_box 49²",
        scenes::drape_box(49, &Fabric::cotton(), true),
        6.0,
    );
}

#[test]
fn gate_rest_box_on_held_cloth_by_3s() {
    rest_gate(
        "box_on_held_cloth 41²",
        scenes::box_on_held_cloth(41, &Fabric::cotton()),
        3.0,
    );
}

#[test]
fn gate_rest_tablecloth_by_4s() {
    rest_gate(
        "tablecloth 73×57",
        scenes::tablecloth(73, &Fabric::cotton(), true),
        4.0,
    );
}

/// Coupling, stated here (the brief names the scene, not a number): the 0.3 kg box stays
/// supported by the held cloth (never below the cloth, never below 0.5 m) with finite
/// state and no rigid penetration over 10 s.
#[test]
fn gate_coupling_box_on_held_cloth_supported() {
    let mut s = scenes::box_on_held_cloth::<f64>(41, &Fabric::cotton());
    let mut lowest = f64::MAX;
    let mut worst_r = 0usize;
    let mut worst_v: f64 = 0.0;
    for _ in 0..300 {
        s.step();
        lowest = lowest.min(s.rigid.bodies[0].pose.p.z);
        worst_r = worst_r.max(penetrations(&s).1);
        worst_v = worst_v.max(speed(&s));
    }
    println!("box on held cloth, 10 s: lowest box z {lowest:.4} m, worst rigid penetrations {worst_r}, max speed {worst_v:.3e} m/s");
    assert!(
        lowest.is_finite() && lowest > 0.5 && worst_r == 0 && worst_v < 10.0,
        "lowest z {lowest:.4}, rigid penetrations {worst_r}, max speed {worst_v:.3e}"
    );
}

/// Coupling, stated here: while the bar moves (0.5 m/s, first 2 s) the cloth's mean x
/// velocity at 1.5 s is within 2 % of the bar's; 0 obstacle and rigid penetrations every frame.
#[test]
fn gate_coupling_cloth_dragged_follows() {
    let mut s = scenes::cloth_dragged::<f64>(41, &Fabric::cotton());
    let mut worst = (0usize, 0usize);
    let mut vx = 0.0;
    for f in 0..90 {
        s.step();
        let (o, r) = penetrations(&s);
        worst = (worst.0.max(o), worst.1.max(r));
        if f == 44 {
            let n = s.world.model.n();
            vx = (0..n).map(|i| s.world.model.v[i].x).sum::<f64>() / n as f64;
        }
    }
    println!(
        "dragged cloth: mean vx at 1.5 s {vx:.4} m/s (bar 0.5), penetrations obstacle {} rigid {}",
        worst.0, worst.1
    );
    assert!(
        ((vx - 0.5) / 0.5).abs() <= 0.02 && worst == (0, 0),
        "vx {vx:.4}, penetrations {worst:?}"
    );
}

/// Coupling, stated here: the rope's top rises at 0.2 m/s; at 4 s the 1 kg mass is off the
/// ground and rising at 0.2 m/s within 1 %.
#[test]
fn gate_coupling_rope_lifts_mass() {
    let mut s = scenes::rope_lifts_mass::<f64>(41);
    for _ in 0..120 {
        s.step();
    }
    let b = &s.rigid.bodies[0];
    println!(
        "rope lifts mass: at 4 s z {:.4} m, vz {:.5} m/s",
        b.pose.p.z, b.pose.v.z
    );
    assert!(
        b.pose.p.z > 0.06 && ((b.pose.v.z - 0.2) / 0.2).abs() <= 0.01,
        "z {:.4}, vz {:.5}",
        b.pose.p.z,
        b.pose.v.z
    );
}

#[test]
fn gate_speed_20k_drape_with_self_collision_40ms() {
    let mut s = scenes::drape_sphere::<f64>(141, &Fabric::cotton(), true);
    let mut ms = Vec::new();
    for _ in 0..30 {
        let t = std::time::Instant::now();
        s.step();
        ms.push(1e3 * t.elapsed().as_secs_f64());
    }
    let mean = ms.iter().sum::<f64>() / ms.len() as f64;
    println!(
        "20k drape with self-collision: mean {mean:.1} ms per frame over 30 frames, {} threads",
        rayon::current_num_threads()
    );
    assert!(mean <= 40.0, "mean {mean:.1} ms per frame > 40 ms");
}
