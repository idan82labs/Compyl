//! T23c — range-of-motion sweep on seeded mechanisms with known contacts.
//!
//! Family A (crank pin vs stop): a disc of radius rp whose centre circles the origin at
//! radius r meets a fixed block whose face is at distance r + rp − d along direction φ0:
//! deepest interference d at crank angle φ0 (or clearance c when the face is at r + rp + c).
//! Family B (piston vs head): a centred slider-crank whose crown meets a fixed plate at top
//! dead centre, with the crank phase seeded so TDC falls between frames.
//!
//! Fixed before the run: interference 0.05–5 mm and near misses 0.2–2 mm, 7.5° per frame;
//! every interference must be found (tolerance 0.025 mm), no interference finding in any
//! near-miss case or on any other pair; depth and clearance error ≤ 0.01 mm; crank-angle
//! error of the deepest point ≤ 0.5°.

use std::f64::consts::{PI, TAU};

use forma_world::assembly::kin::{self, Model};
use forma_world::assembly::parts::std_part;
use forma_world::assembly::sweep::{sweep_assembly, SweepOpts};
use forma_world::assembly::{Assembly, Connector, CoordRef, Drive, MateKind, Motion};
use forma_world::math::{Pose, Quat, V3};

const STEP_DEG: f64 = 7.5;

struct Lcg(u64);
impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
}

fn base(name: &str) -> Assembly {
    let mut a = Assembly::new(name);
    let p = a.add_part(
        std_part("ground", "plate", &[("x", 0.02), ("y", 0.02), ("z", 0.005)]).expect("plate"),
    );
    // the ground body sits out of the way; its connectors are placed in world terms below
    a.add_instance("ground", p, Pose::from_translation(V3::new(-0.3, 0.0, 0.0)));
    a.ground = "ground".into();
    a
}

fn ground_conn(a: &mut Assembly, name: &str, o: V3, axis: V3, refd: V3) {
    a.add_connector(
        "ground",
        Connector::new(name, o + V3::new(0.3, 0.0, 0.0), axis, refd),
    );
}

/// A fixed block (0.05 m cube) whose face nearest the origin is the plane n·x = dist.
fn stop(a: &mut Assembly, phi: f64, dist: f64) {
    let p = a.add_part(
        std_part("stop", "plate", &[("x", 0.05), ("y", 0.05), ("z", 0.05)]).expect("plate"),
    );
    let n = V3::new(phi.cos(), phi.sin(), 0.0);
    let at = Pose::from_parts(n * (dist + 0.025), Quat::from_rotation_z(phi));
    a.add_instance("stop", p, at);
    a.add_connector("stop", Connector::new("base", V3::ZERO, V3::Z, V3::X));
    ground_conn(
        a,
        "stop",
        at.translation,
        at.rotation * V3::Z,
        at.rotation * V3::X,
    );
    a.mate(MateKind::Fixed, "ground.stop", "stop.base");
}

fn drive(a: &mut Assembly, mate: &str, start_deg: f64) {
    a.drives.push(Drive {
        coord: CoordRef::mate(mate),
        motion: Motion::Constant {
            start: start_deg.to_radians(),
            per_frame: STEP_DEG.to_radians(),
        },
    });
    a.frames = [1, 49];
}

fn family_a(r: f64, rp: f64, phi: f64, gap: f64, start_deg: f64) -> Assembly {
    let mut a = base("pin_vs_stop");
    ground_conn(&mut a, "axis", V3::ZERO, V3::Z, V3::X);
    let p = a
        .add_part(std_part("pin", "disc", &[("r", rp), ("t", 0.01), ("tol", 1e-7)]).expect("disc"));
    a.add_instance("pin", p, Pose::from_translation(V3::new(r, 0.0, 0.0)));
    a.add_connector(
        "pin",
        Connector::new("pivot", V3::new(-r, 0.0, 0.0), V3::Z, V3::X),
    );
    let m = a.mate(MateKind::Revolute, "ground.axis", "pin.pivot");
    stop(&mut a, phi, r + rp + gap);
    drive(&mut a, &m, start_deg);
    a
}

fn family_b(r: f64, l: f64, gap: f64, start_deg: f64) -> Assembly {
    let mut a = base("piston_vs_head");
    ground_conn(&mut a, "axis", V3::ZERO, V3::Z, V3::X);
    ground_conn(&mut a, "rail", V3::ZERO, V3::X, V3::Z);
    let link = |a: &mut Assembly, nm: &str, len: f64, at: Pose| {
        let p = a.add_part(
            std_part(&format!("link{len}"), "link", &[("l", len), ("tol", 1e-4)]).expect("link"),
        );
        a.add_instance(nm, p, at);
    };
    link(&mut a, "crank", r, Pose::IDENTITY);
    link(
        &mut a,
        "rod",
        l,
        Pose::from_translation(V3::new(r, 0.0, 0.012)),
    );
    a.add_connector(
        "rod",
        Connector::new("a_low", V3::new(0.0, 0.0, -0.012), V3::Z, V3::X),
    );
    a.add_connector(
        "rod",
        Connector::new("b_low", V3::new(l, 0.0, -0.012), V3::Z, V3::X),
    );
    let sp = a.add_part(
        std_part("piston", "plate", &[("x", 0.03), ("y", 0.03), ("z", 0.01)]).expect("plate"),
    );
    a.add_instance(
        "piston",
        sp,
        Pose::from_translation(V3::new(r + l + 0.015, 0.0, 0.0)),
    );
    a.add_connector(
        "piston",
        Connector::new("pin", V3::new(-0.015, 0.0, 0.0), V3::Z, V3::X),
    );
    a.add_connector("piston", Connector::new("rail", V3::ZERO, V3::X, V3::Z));
    let m = a.mate(MateKind::Revolute, "ground.axis", "crank.a");
    a.mate(MateKind::Revolute, "crank.b", "rod.a_low");
    a.mate(MateKind::Revolute, "rod.b_low", "piston.pin");
    a.mate(MateKind::Prismatic, "ground.rail", "piston.rail");
    // crown at TDC: x = r + l + 0.015 (+ half the plate, 0.015) → head face beyond it by gap
    stop(&mut a, 0.0, r + l + 0.03 + gap);
    drive(&mut a, &m, start_deg);
    a
}

struct Tally {
    cases: usize,
    found: usize,
    false_alarms: usize,
    worst_depth_err: f64,
    worst_clear_err: f64,
    worst_angle_err: f64,
    seconds: f64,
    evaluations: usize,
}

fn run(asm: &Assembly, gap: f64, want_angle: f64, t: &mut Tally, family: &str) {
    let (model, st) = Model::build(asm).expect("build");
    let s = kin::run_motion(asm, &model, &st);
    assert!(s.complete, "{family}: motion incomplete");
    let opts = SweepOpts {
        tol: 0.025e-3,
        ..SweepOpts::default()
    };
    let rep = sweep_assembly(asm, &model, &s, None, &opts);
    t.cases += 1;
    t.seconds += rep.seconds;
    t.evaluations += rep.evaluations;
    let on_stop = |a: &str, b: &str| a == "stop" || b == "stop";
    let others = rep
        .contacts
        .iter()
        .filter(|c| !on_stop(&c.a, &c.b) && c.depth > opts.tol)
        .count();
    t.false_alarms += others;
    let hit = rep
        .contacts
        .iter()
        .find(|c| on_stop(&c.a, &c.b) && c.depth > opts.tol);
    if gap < 0.0 {
        let d = -gap;
        match hit {
            Some(c) => {
                t.found += 1;
                t.worst_depth_err = t.worst_depth_err.max((c.depth - d).abs());
                let ang = kin::drive_values(asm, c.frame)[0];
                let mut e = (ang - want_angle).rem_euclid(TAU);
                if e > PI {
                    e -= TAU;
                }
                t.worst_angle_err = t.worst_angle_err.max(e.abs());
                if (c.depth - d).abs() > 0.01e-3 || e.abs() > 0.5f64.to_radians() {
                    println!(
                        "  {family}: d {:.4} mm found {:.4} mm at {:.3}°, want {:.3}°",
                        d * 1e3,
                        c.depth * 1e3,
                        ang.to_degrees(),
                        want_angle.to_degrees()
                    );
                }
            }
            None => println!("  {family}: MISSED interference {:.4} mm", d * 1e3),
        }
    } else {
        if hit.is_some() {
            t.false_alarms += 1;
            println!("  {family}: FALSE ALARM at clearance {:.3} mm", gap * 1e3);
        }
        let c = rep.clearances.iter().find(|c| on_stop(&c.a, &c.b));
        match c {
            Some(c) => t.worst_clear_err = t.worst_clear_err.max((c.min - gap).abs()),
            None => {
                t.worst_clear_err = f64::INFINITY;
                println!("  {family}: near miss {:.3} mm not reported", gap * 1e3);
            }
        }
    }
}

#[test]
fn t23c_sweep_seeded() {
    let mut rng = Lcg(0x05ee_d23c);
    let mut ti = Tally {
        cases: 0,
        found: 0,
        false_alarms: 0,
        worst_depth_err: 0.0,
        worst_clear_err: 0.0,
        worst_angle_err: 0.0,
        seconds: 0.0,
        evaluations: 0,
    };
    let mut tn = Tally {
        cases: 0,
        found: 0,
        false_alarms: 0,
        worst_depth_err: 0.0,
        worst_clear_err: 0.0,
        worst_angle_err: 0.0,
        seconds: 0.0,
        evaluations: 0,
    };
    let n = 20;
    for k in 0..n {
        // family A
        let (r, rp) = (0.03 + 0.02 * rng.next(), 0.008 + 0.01 * rng.next());
        let phi = TAU * rng.next();
        let start = STEP_DEG * rng.next();
        let d = 0.05e-3 + (5e-3 - 0.05e-3) * (k as f64 / (n - 1) as f64);
        run(&family_a(r, rp, phi, -d, start), -d, phi, &mut ti, "A");
        let c = 0.2e-3 + 1.8e-3 * rng.next();
        run(&family_a(r, rp, phi, c, start), c, phi, &mut tn, "A");
        // family B
        let (r, l) = (0.035 + 0.01 * rng.next(), 0.12 + 0.03 * rng.next());
        let start = STEP_DEG * rng.next();
        let d = 0.05e-3 + (5e-3 - 0.05e-3) * rng.next();
        run(&family_b(r, l, -d, start), -d, 0.0, &mut ti, "B");
        let c = 0.2e-3 + 1.8e-3 * rng.next();
        run(&family_b(r, l, c, start), c, 0.0, &mut tn, "B");
    }
    println!(
        "T23c interference: {} cases, detected {} ({:.0} %), false alarms {}, worst depth error {:.2e} mm, worst crank-angle error {:.2e}°, {:.2} s, {} evaluations",
        ti.cases, ti.found, 100.0 * ti.found as f64 / ti.cases as f64, ti.false_alarms, ti.worst_depth_err * 1e3, ti.worst_angle_err.to_degrees(), ti.seconds, ti.evaluations
    );
    println!(
        "T23c near misses: {} cases, false alarms {}, worst clearance error {:.2e} mm, {:.2} s, {} evaluations",
        tn.cases, tn.false_alarms, tn.worst_clear_err * 1e3, tn.seconds, tn.evaluations
    );
    assert_eq!(ti.found, ti.cases);
    assert_eq!(ti.false_alarms + tn.false_alarms, 0);
    assert!(ti.worst_depth_err <= 0.01e-3);
    assert!(tn.worst_clear_err <= 0.01e-3);
    assert!(ti.worst_angle_err <= 0.5f64.to_radians());
}

#[test]
fn t23c_sweep_deterministic() {
    let a = family_a(0.04, 0.012, 1.0, -1e-3, 3.0);
    let (model, st) = Model::build(&a).expect("build");
    let s = kin::run_motion(&a, &model, &st);
    let r1 = sweep_assembly(&a, &model, &s, None, &SweepOpts::default());
    let r2 = sweep_assembly(&a, &model, &s, None, &SweepOpts::default());
    let key = |r: &forma_world::assembly::sweep::SweepReport| {
        format!(
            "{:?} {:?}",
            r.contacts
                .iter()
                .map(|c| (c.depth.to_bits(), c.frame.to_bits()))
                .collect::<Vec<_>>(),
            r.clearances
                .iter()
                .map(|c| c.min.to_bits())
                .collect::<Vec<_>>()
        )
    };
    assert_eq!(key(&r1), key(&r2));
}
