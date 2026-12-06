//! T23 — mechanism truth: every frame of the solved motion against closed forms.
//!
//! Tolerances fixed before results were seen: positions ≤ 1e-6 m, ratios ≤ 1e-9, at every
//! frame; closure residual ≤ 1e-9 (m or rad). Each test prints its worst error so the
//! report can quote measured numbers (`cargo test --test assembly_t23 -- --nocapture`).

use std::f64::consts::{PI, TAU};

use forma_world::assembly::kin::{self, Model};
use forma_world::assembly::parts::std_part;
use forma_world::assembly::{
    Assembly, Connector, CoordRef, Coupling, Drive, Follower, MateKind, Motion,
};
use forma_world::math::{Pose, Quat, V3};

const POS_TOL: f64 = 1e-6;
const RATIO_TOL: f64 = 1e-9;

fn ground(asm: &mut Assembly) {
    let p = asm.add_part(
        std_part("ground", "plate", &[("x", 0.02), ("y", 0.02), ("z", 0.005)]).expect("plate"),
    );
    asm.add_instance("ground", p, Pose::IDENTITY);
    asm.ground = "ground".into();
}

fn anchor(asm: &mut Assembly, inst: &str, name: &str, o: V3, axis: V3, refd: V3) {
    asm.add_connector(inst, Connector::new(name, o, axis, refd));
}

fn link(asm: &mut Assembly, name: &str, l: f64) -> usize {
    let p = asm.add_part(
        std_part(
            &format!("link_{}", (l * 1e6).round()),
            "link",
            &[("l", l), ("tol", 1e-3)],
        )
        .expect("link"),
    );
    asm.add_instance(name, p, Pose::IDENTITY)
}

fn drive(asm: &mut Assembly, mate: &str, start: f64, per_frame: f64, frames: i32) {
    asm.drives.push(Drive {
        coord: CoordRef::mate(mate),
        motion: Motion::Constant { start, per_frame },
    });
    asm.frames = [1, frames];
}

fn solve(asm: &Assembly) -> (Model, kin::Solved) {
    let (m, st) = Model::build(asm).expect("build");
    let s = kin::run_motion(asm, &m, &st);
    for f in &s.findings {
        println!("  finding {} {}", f.code, f.message);
    }
    (m, s)
}

fn pos(asm: &Assembly, s: &kin::Solved, fi: usize, inst: &str, local: V3) -> V3 {
    let i = asm.instance_index(inst).expect("instance");
    s.poses[fi][i].transform_point(local)
}

fn worst_residual(s: &kin::Solved) -> f64 {
    s.residual.iter().cloned().fold(0.0, f64::max)
}

#[test]
fn t23_slider_crank() {
    for (r, l, e) in [(0.043, 0.140, 0.0), (0.05, 0.12, 0.012)] {
        let mut asm = Assembly::new("slider_crank");
        ground(&mut asm);
        anchor(&mut asm, "ground", "pivot", V3::ZERO, V3::Z, V3::X);
        anchor(
            &mut asm,
            "ground",
            "rail",
            V3::new(0.0, e, 0.0),
            V3::X,
            V3::Z,
        );
        link(&mut asm, "crank", r);
        link(&mut asm, "rod", l);
        let sp = asm.add_part(
            std_part("slider", "plate", &[("x", 0.03), ("y", 0.02), ("z", 0.01)]).expect("p"),
        );
        asm.add_instance("slider", sp, Pose::from_translation(V3::new(r + l, e, 0.0)));
        anchor(&mut asm, "slider", "pin", V3::ZERO, V3::Z, V3::X);
        anchor(&mut asm, "slider", "rail", V3::ZERO, V3::X, V3::Z);
        let m0 = asm.mate(MateKind::Revolute, "ground.pivot", "crank.a");
        asm.mate(MateKind::Revolute, "crank.b", "rod.a");
        asm.mate(MateKind::Revolute, "rod.b", "slider.pin");
        asm.mate(MateKind::Prismatic, "ground.rail", "slider.rail");
        // 720° over 97 frames, as in the engine ask, then a second turn backwards
        drive(&mut asm, &m0, 0.0, 7.5f64.to_radians(), 97);
        let (_m, s) = solve(&asm);
        assert!(s.complete, "motion incomplete");
        let mut worst = 0.0f64;
        for (fi, dv) in s.drive_values.iter().enumerate() {
            let th = dv[0];
            let x = r * th.cos() + (l * l - (r * th.sin() - e).powi(2)).sqrt();
            let p = pos(&asm, &s, fi, "slider", V3::ZERO);
            worst = worst.max((p.x - x).abs()).max((p.y - e).abs());
        }
        println!(
            "slider-crank r={r} l={l} e={e}: worst {worst:.3e} m, residual {:.3e}",
            worst_residual(&s)
        );
        assert!(worst <= POS_TOL, "slider-crank error {worst}");
        assert!(worst_residual(&s) <= 1e-9);
    }
}

/// Four-bar: ground pivots A=(0,0), D=(d,0); crank a, coupler b, rocker c. The coupler
/// point is at (u, v) in the coupler's frame (x from B to C).
fn four_bar(
    a: f64,
    b: f64,
    c: f64,
    d: f64,
    th0: f64,
    per_frame: f64,
    frames: i32,
) -> (Assembly, String) {
    let mut asm = Assembly::new("four_bar");
    ground(&mut asm);
    anchor(&mut asm, "ground", "A", V3::ZERO, V3::Z, V3::X);
    anchor(&mut asm, "ground", "D", V3::new(d, 0.0, 0.0), V3::Z, V3::X);
    link(&mut asm, "crank", a);
    link(&mut asm, "coupler", b);
    link(&mut asm, "rocker", c);
    let m0 = asm.mate(MateKind::Revolute, "ground.A", "crank.a");
    let m1 = asm.mate(MateKind::Revolute, "crank.b", "coupler.a");
    let m2 = asm.mate(MateKind::Revolute, "ground.D", "rocker.a");
    asm.mate(MateKind::Revolute, "coupler.b", "rocker.b");
    // starting pose from the closed form (open branch), as the kernel would place it
    let (bx, cx) = fb_closed(a, b, c, d, th0).expect("assembles");
    let ang_coupler = (cx.1 - bx.1).atan2(cx.0 - bx.0);
    let ang_rocker = (cx.1).atan2(cx.0 - d);
    let mi1 = asm.mate_index(&m1).expect("m1");
    asm.mates[mi1].initial = vec![ang_coupler - th0];
    let mi2 = asm.mate_index(&m2).expect("m2");
    asm.mates[mi2].initial = vec![ang_rocker];
    drive(&mut asm, &m0, th0, per_frame, frames);
    (asm, m0)
}

/// B and C of the open (upper) branch for crank angle th.
fn fb_closed(a: f64, b: f64, c: f64, d: f64, th: f64) -> Option<((f64, f64), (f64, f64))> {
    let bx = (a * th.cos(), a * th.sin());
    let (dx, dy) = (d - bx.0, -bx.1);
    let dist = (dx * dx + dy * dy).sqrt();
    if dist > b + c || dist < (b - c).abs() {
        return None;
    }
    let along = (b * b - c * c + dist * dist) / (2.0 * dist);
    let h = (b * b - along * along).max(0.0).sqrt();
    let (ux, uy) = (dx / dist, dy / dist);
    // upper branch: left of B→D
    let cx = (bx.0 + ux * along - uy * h, bx.1 + uy * along + ux * h);
    Some((bx, cx))
}

#[test]
fn t23_four_bar_crank_rocker_coupler_curve() {
    let (a, b, c, d) = (0.03, 0.08, 0.07, 0.09); // s + l = 0.12 ≤ p + q = 0.15: Grashof, crank shortest
    let (asm, _) = four_bar(a, b, c, d, 0.0, TAU / 96.0, 97);
    let (_m, s) = solve(&asm);
    assert!(s.complete);
    let (u, v) = (0.04, 0.025);
    let mut worst = 0.0f64;
    for (fi, dv) in s.drive_values.iter().enumerate() {
        let (bx, cx) = fb_closed(a, b, c, d, dv[0]).expect("closes");
        let ex = ((cx.0 - bx.0) / b, (cx.1 - bx.1) / b);
        let want = (bx.0 + ex.0 * u - ex.1 * v, bx.1 + ex.1 * u + ex.0 * v);
        let p = pos(&asm, &s, fi, "coupler", V3::new(u, v, 0.0));
        worst = worst.max(((p.x - want.0).powi(2) + (p.y - want.1).powi(2)).sqrt());
    }
    println!(
        "four-bar crank-rocker coupler curve: worst {worst:.3e} m, residual {:.3e}",
        worst_residual(&s)
    );
    assert!(worst <= POS_TOL);
}

#[test]
fn t23_four_bar_double_rocker_limits() {
    // non-Grashof: s + l > p + q → the input link rocks between limits where |BD| = b + c
    let (a, b, c, d) = (0.07, 0.06, 0.05, 0.09);
    assert!(c + d > a + b, "non-Grashof");
    let th0 = 1.2;
    let (asm, _) = four_bar(a, b, c, d, th0, 1.0f64.to_radians(), 200);
    let (_m, s) = solve(&asm);
    // the input link reaches its limit where |BD|² = a² + d² − 2ad cosθ = (b + c)²
    let lim = ((a * a + d * d - (b + c).powi(2)) / (2.0 * a * d)).acos();
    let found = s.limit.as_ref().map(|x| x.0).expect("limit found");
    println!(
        "double rocker: limit found {found:.9} rad, closed form {lim:.9} rad, error {:.3e} rad",
        (found - lim).abs()
    );
    assert!(!s.complete);
    assert!(
        (found - lim).abs() < 1e-6,
        "limit error {}",
        (found - lim).abs()
    );
    assert!(s
        .findings
        .iter()
        .any(|f| f.code == "ASM_CANNOT_CLOSE" && f.message.contains("coupler~rocker")));
}

fn gear_part(asm: &mut Assembly, name: &str, z: f64, m: f64, internal: bool) -> usize {
    let p = asm.add_part(
        std_part(
            &format!("gear_z{z}{}", if internal { "i" } else { "" }),
            "spur_gear",
            &[
                ("module", m),
                ("teeth", z),
                ("internal", if internal { 1.0 } else { 0.0 }),
                ("tol", 2e-4),
            ],
        )
        .expect("gear"),
    );
    asm.add_instance(name, p, Pose::IDENTITY)
}

fn angle_of(asm: &Assembly, s: &kin::Solved, fi: usize, inst: &str, about: V3) -> f64 {
    let i = asm.instance_index(inst).expect("inst");
    let q = s.poses[fi][i].rotation;
    let x = q * about.any_orthonormal_vector();
    let x0 = about.any_orthonormal_vector();
    let y0 = about.cross(x0);
    x.dot(y0).atan2(x.dot(x0))
}

fn unwrap(v: &[f64]) -> Vec<f64> {
    let mut out = vec![v[0]];
    for &x in &v[1..] {
        let last = *out.last().expect("nonempty");
        let mut d = x - last;
        while d > PI {
            d -= TAU;
        }
        while d < -PI {
            d += TAU;
        }
        out.push(last + d);
    }
    out
}

fn turns(asm: &Assembly, s: &kin::Solved, inst: &str) -> Vec<f64> {
    unwrap(
        &(0..s.frames.len())
            .map(|fi| angle_of(asm, s, fi, inst, V3::Z))
            .collect::<Vec<_>>(),
    )
}

#[test]
fn t23_gear_trains_simple_compound() {
    let mut asm = Assembly::new("gears");
    ground(&mut asm);
    let m = 0.002;
    // simple: 20 → 50 ; compound: 50 carries 15 (same shaft) → 45
    for (n, x) in [("g1", 0.0), ("g2", 0.07), ("g4", 0.07 + 0.06)] {
        anchor(&mut asm, "ground", n, V3::new(x, 0.0, 0.0), V3::Z, V3::X);
    }
    gear_part(&mut asm, "g1", 20.0, m, false);
    gear_part(&mut asm, "g2", 50.0, m, false);
    gear_part(&mut asm, "g3", 15.0, m, false);
    gear_part(&mut asm, "g4", 45.0, m, false);
    let a = asm.mate(MateKind::Revolute, "ground.g1", "g1.bore");
    let b = asm.mate(MateKind::Revolute, "ground.g2", "g2.bore");
    asm.mate(MateKind::Fixed, "g2.face", "g3.bore");
    let d = asm.mate(MateKind::Revolute, "ground.g4", "g4.bore");
    asm.couplings.push(Coupling::Gear {
        a: CoordRef::mate(&a),
        b: CoordRef::mate(&b),
        ratio: None,
        teeth: Some([20.0, 50.0]),
        internal: false,
        carrier: None,
    });
    asm.couplings.push(Coupling::Gear {
        a: CoordRef::mate(&b),
        b: CoordRef::mate(&d),
        ratio: None,
        teeth: Some([15.0, 45.0]),
        internal: false,
        carrier: None,
    });
    drive(&mut asm, &a, 0.0, 0.1, 400);
    let (_m, s) = solve(&asm);
    let t1 = turns(&asm, &s, "g1");
    let t2 = turns(&asm, &s, "g2");
    let t4 = turns(&asm, &s, "g4");
    let n = t1.len() - 1;
    let r12 = (t2[n] - t2[0]) / (t1[n] - t1[0]);
    let r14 = (t4[n] - t4[0]) / (t1[n] - t1[0]);
    let e12 = (r12 - (-20.0 / 50.0)).abs();
    let e14 = (r14 - (20.0 / 50.0) * (15.0 / 45.0)).abs();
    let mut phase = 0.0f64;
    for i in 0..=n {
        phase = phase.max(((t4[i] - t4[0]) - (2.0 / 15.0) * (t1[i] - t1[0])).abs());
    }
    println!("gears: simple ratio {r12:.12} (err {e12:.2e}), compound {r14:.12} (err {e14:.2e}), max phase error {phase:.2e} rad over {:.1} turns", (t1[n] - t1[0]) / TAU);
    assert!(e12 <= RATIO_TOL && e14 <= RATIO_TOL && phase < 1e-9);
}

#[test]
fn t23_planetary_willis() {
    // sun 24, planet 18, ring 60: z_r = z_s + 2 z_p
    let (zs, zp, zr) = (24.0, 18.0, 60.0);
    let m = 0.0015;
    for fixed in ["ring", "carrier", "sun"] {
        let mut asm = Assembly::new("planetary");
        ground(&mut asm);
        anchor(&mut asm, "ground", "axis", V3::ZERO, V3::Z, V3::X);
        anchor(&mut asm, "ground", "axis2", V3::ZERO, V3::Z, V3::X);
        anchor(&mut asm, "ground", "axis3", V3::ZERO, V3::Z, V3::X);
        gear_part(&mut asm, "sun", zs, m, false);
        gear_part(&mut asm, "planet", zp, m, false);
        gear_part(&mut asm, "ring", zr, m, true);
        let arm = asm.add_part(
            std_part("arm", "link", &[("l", m * (zs + zp) / 2.0), ("tol", 1e-3)]).expect("arm"),
        );
        asm.add_instance("carrier", arm, Pose::IDENTITY);
        let ms = asm.mate(MateKind::Revolute, "ground.axis", "sun.bore");
        let mc = asm.mate(MateKind::Revolute, "ground.axis2", "carrier.a");
        let mr = asm.mate(MateKind::Revolute, "ground.axis3", "ring.bore");
        let mp = asm.mate(MateKind::Revolute, "carrier.b", "planet.bore");
        asm.couplings.push(Coupling::Gear {
            a: CoordRef::mate(&ms),
            b: CoordRef::mate(&mp),
            ratio: None,
            teeth: Some([zs, zp]),
            internal: false,
            carrier: Some(CoordRef::mate(&mc)),
        });
        asm.couplings.push(Coupling::Gear {
            a: CoordRef::mate(&mp),
            b: CoordRef::mate(&mr),
            ratio: None,
            teeth: Some([zp, zr]),
            internal: true,
            carrier: Some(CoordRef::mate(&mc)),
        });
        let (d1, d2, w1) = match fixed {
            "ring" => (ms.clone(), mr.clone(), 0.05),
            "carrier" => (ms.clone(), mc.clone(), 0.05),
            _ => (mr.clone(), ms.clone(), 0.05),
        };
        asm.drives.push(Drive {
            coord: CoordRef::mate(&d1),
            motion: Motion::Constant {
                start: 0.0,
                per_frame: w1,
            },
        });
        asm.drives.push(Drive {
            coord: CoordRef::mate(&d2),
            motion: Motion::Constant {
                start: 0.0,
                per_frame: 0.0,
            },
        });
        asm.frames = [1, 200];
        let (_m, s) = solve(&asm);
        let n = s.frames.len() - 1;
        let ws = turns(&asm, &s, "sun")[n];
        let wc = turns(&asm, &s, "carrier")[n];
        let wr = turns(&asm, &s, "ring")[n];
        let (num, den) = (ws - wc, wr - wc);
        // Willis: (ωs − ωc)/(ωr − ωc) = −zr/zs; with the carrier fixed the sun/ring ratio
        let err = if fixed == "carrier" {
            (wr / ws - (-zs / zr)).abs()
        } else {
            (num / den - (-zr / zs)).abs()
        };
        // planet centre stays on the pitch circle sum
        let mut cd = 0.0f64;
        for fi in 0..=n {
            let p = pos(&asm, &s, fi, "planet", V3::ZERO);
            cd = cd.max((p.truncate().length() - m * (zs + zp) / 2.0).abs());
        }
        println!(
            "planetary, {fixed} fixed: Willis error {err:.2e}, centre distance error {cd:.2e} m"
        );
        assert!(err <= RATIO_TOL && cd <= POS_TOL);
    }
}

#[test]
fn t23_rack_pinion_and_screw() {
    let mut asm = Assembly::new("rack");
    ground(&mut asm);
    anchor(&mut asm, "ground", "pinion", V3::ZERO, V3::Z, V3::X);
    anchor(
        &mut asm,
        "ground",
        "rail",
        V3::new(0.0, -0.02, 0.0),
        V3::X,
        V3::Z,
    );
    anchor(
        &mut asm,
        "ground",
        "nut_axis",
        V3::new(0.2, 0.0, 0.0),
        V3::Z,
        V3::X,
    );
    gear_part(&mut asm, "pinion", 20.0, 0.002, false);
    let rp = asm.add_part(
        std_part("rack", "plate", &[("x", 0.2), ("y", 0.01), ("z", 0.01)]).expect("rack"),
    );
    asm.add_instance("rack", rp, Pose::IDENTITY);
    anchor(&mut asm, "rack", "rail", V3::ZERO, V3::X, V3::Z);
    let sp = asm.add_part(
        std_part("screw", "pin", &[("d", 0.01), ("l", 0.2), ("tol", 1e-3)]).expect("screw"),
    );
    asm.add_instance("screw", sp, Pose::IDENTITY);
    let mp = asm.mate(MateKind::Revolute, "ground.pinion", "pinion.bore");
    let mr = asm.mate(MateKind::Prismatic, "ground.rail", "rack.rail");
    let lead = 0.004;
    let ms = asm.mate(MateKind::Screw { lead }, "ground.nut_axis", "screw.axis");
    asm.couplings.push(Coupling::Rack {
        a: CoordRef::mate(&mp),
        b: CoordRef::mate(&mr),
        pitch_radius: 0.02,
    });
    asm.couplings.push(Coupling::Linear {
        a: CoordRef::mate(&mp),
        b: CoordRef::mate(&ms),
        k: 1.0,
    });
    drive(&mut asm, &mp, 0.0, 0.05, 300);
    let (_m, s) = solve(&asm);
    let mut wr = 0.0f64;
    let mut ws = 0.0f64;
    for (fi, dv) in s.drive_values.iter().enumerate() {
        let x = pos(&asm, &s, fi, "rack", V3::ZERO).x;
        wr = wr.max((x - 0.02 * dv[0]).abs());
        let z = pos(&asm, &s, fi, "screw", V3::ZERO).z;
        ws = ws.max((z - lead * dv[0] / TAU).abs());
    }
    println!(
        "rack-pinion worst {wr:.2e} m; screw worst {ws:.2e} m over {:.2} turns",
        s.drive_values.last().expect("f")[0] / TAU
    );
    assert!(wr <= POS_TOL && ws <= POS_TOL);
}

#[test]
fn t23_geneva_dwell_and_index() {
    for n in [4u32, 6] {
        let mut asm = Assembly::new("geneva");
        ground(&mut asm);
        anchor(&mut asm, "ground", "drv", V3::ZERO, V3::Z, V3::X);
        anchor(
            &mut asm,
            "ground",
            "whl",
            V3::new(0.1, 0.0, 0.0),
            V3::Z,
            V3::X,
        );
        link(&mut asm, "driver", 0.1 * (PI / f64::from(n)).sin());
        let wp = asm.add_part(
            std_part("wheel", "disc", &[("r", 0.09), ("t", 0.01), ("tol", 1e-3)]).expect("w"),
        );
        asm.add_instance("wheel", wp, Pose::IDENTITY);
        let ma = asm.mate(MateKind::Revolute, "ground.drv", "driver.a");
        let mb = asm.mate(MateKind::Revolute, "ground.whl", "wheel.axis");
        asm.couplings.push(Coupling::Geneva {
            a: CoordRef::mate(&ma),
            b: CoordRef::mate(&mb),
            n,
        });
        let steps = 720;
        drive(&mut asm, &ma, -PI, TAU / f64::from(steps), steps + 1);
        let (_m, s) = solve(&asm);
        let w = turns(&asm, &s, "wheel");
        let total = w[w.len() - 1] - w[0];
        let moving = w.windows(2).filter(|x| (x[1] - x[0]).abs() > 1e-12).count();
        let dwell_frac = 1.0 - moving as f64 / steps as f64;
        let want_dwell = (f64::from(n) + 2.0) / (2.0 * f64::from(n));
        // index law: tan β = λ sin α / (1 − λ cos α), λ = sin(π/n)
        let lam = (PI / f64::from(n)).sin();
        let mut werr = 0.0f64;
        for (fi, dv) in s.drive_values.iter().enumerate() {
            let al = dv[0];
            if al.abs() < PI / 2.0 - PI / f64::from(n) {
                let beta = (lam * al.sin()).atan2(1.0 - lam * al.cos());
                let got = w[fi] - (w[0] + w[w.len() - 1]) / 2.0;
                werr = werr.max((got + beta).abs());
            }
        }
        println!("geneva n={n}: index per turn {:.12} rad (want {:.12}), dwell fraction {dwell_frac:.4} (want {want_dwell:.4} ± 1/{steps}), index law error {werr:.2e} rad", total.abs(), TAU / f64::from(n));
        assert!((total.abs() - TAU / f64::from(n)).abs() <= RATIO_TOL);
        assert!((dwell_frac - want_dwell).abs() <= 2.0 / f64::from(steps));
        assert!(werr <= 1e-9);
    }
}

#[test]
fn t23_geneva_coupling_matches_pin_in_slot_geometry() {
    // index phase only: the driver pin in a radial slot of the wheel (pin_slot mate) must give
    // the same wheel angle as the Geneva coupling's closed form
    let n = 6.0f64;
    let c = 0.1;
    let r = c * (PI / n).sin();
    let mut asm = Assembly::new("geneva_geom");
    ground(&mut asm);
    anchor(&mut asm, "ground", "drv", V3::ZERO, V3::Z, V3::X);
    anchor(
        &mut asm,
        "ground",
        "whl",
        V3::new(c, 0.0, 0.0),
        V3::Z,
        V3::X,
    );
    link(&mut asm, "driver", r);
    let wp = asm.add_part(
        std_part("wheel", "disc", &[("r", 0.09), ("t", 0.01), ("tol", 1e-3)]).expect("w"),
    );
    asm.add_instance("wheel", wp, Pose::IDENTITY);
    // slot along the wheel's −x (towards the driver at angle 0)
    anchor(&mut asm, "wheel", "slot", V3::ZERO, V3::Z, -V3::X);
    let ma = asm.mate(MateKind::Revolute, "ground.drv", "driver.a");
    let mw = asm.mate(MateKind::Revolute, "ground.whl", "wheel.axis");
    asm.mate(MateKind::PinSlot, "wheel.slot", "driver.b");
    let mwi = asm.mate_index(&mw).expect("mw");
    asm.mates[mwi].initial = vec![0.0];
    let a0 = PI / 2.0 - PI / n - 1e-3;
    drive(&mut asm, &ma, -a0, 2.0 * a0 / 100.0, 101);
    let (_m, s) = solve(&asm);
    let mut worst = 0.0f64;
    let w = turns(&asm, &s, "wheel");
    for (fi, dv) in s.drive_values.iter().enumerate() {
        let (g, _) = kin::geneva(dv[0], n);
        worst = worst.max((w[fi] - g).abs());
    }
    println!("geneva pin-in-slot geometry vs coupling: worst {worst:.2e} rad");
    assert!(worst <= 1e-9);
}

#[test]
fn t23_scissor_lift() {
    let l = 0.3;
    let stages = 3;
    let mut asm = Assembly::new("scissor");
    ground(&mut asm);
    anchor(&mut asm, "ground", "pivot", V3::ZERO, V3::Z, V3::X);
    anchor(&mut asm, "ground", "rail", V3::ZERO, V3::X, V3::Z);
    let w0: f64 = 0.25;
    let h0 = (l * l - w0 * w0).sqrt();
    let phi = h0.atan2(w0);
    for k in 0..stages {
        let y = k as f64 * h0;
        let p = link(&mut asm, &format!("p{k}"), l);
        asm.instances[p].rest = forma_world::assembly::Xf::from_pose(&Pose::from_parts(
            V3::new(0.0, y, 0.0),
            Quat::from_rotation_z(phi),
        ));
        let q = link(&mut asm, &format!("q{k}"), l);
        asm.instances[q].rest = forma_world::assembly::Xf::from_pose(&Pose::from_parts(
            V3::new(w0, y, 0.0),
            Quat::from_rotation_z(PI - phi),
        ));
    }
    let sp = asm.add_part(
        std_part("slider", "plate", &[("x", 0.03), ("y", 0.02), ("z", 0.01)]).expect("p"),
    );
    asm.add_instance("slider", sp, Pose::from_translation(V3::new(w0, 0.0, 0.0)));
    anchor(&mut asm, "slider", "pin", V3::ZERO, V3::Z, V3::X);
    anchor(&mut asm, "slider", "rail", V3::ZERO, V3::X, V3::Z);
    asm.mate(MateKind::Revolute, "ground.pivot", "p0.a");
    let ms = asm.mate(MateKind::Prismatic, "ground.rail", "slider.rail");
    asm.mate(MateKind::Revolute, "slider.pin", "q0.a");
    for k in 0..stages {
        asm.mate(
            MateKind::Revolute,
            &format!("p{k}.mid"),
            &format!("q{k}.mid"),
        );
        if k + 1 < stages {
            asm.mate(
                MateKind::Revolute,
                &format!("q{k}.b"),
                &format!("p{}.a", k + 1),
            );
            asm.mate(
                MateKind::Revolute,
                &format!("p{k}.b"),
                &format!("q{}.a", k + 1),
            );
        }
    }
    // the slider moves from 0.25 to 0.10 m
    let frames = 60;
    drive(&mut asm, &ms, w0, -0.15 / f64::from(frames - 1), frames);
    let (m, s) = solve(&asm);
    let top = format!("p{}", stages - 1);
    let mut worst = 0.0f64;
    for (fi, dv) in s.drive_values.iter().enumerate() {
        let w = dv[0];
        let h = (l * l - w * w).sqrt();
        let p = pos(&asm, &s, fi, &top, V3::new(l, 0.0, 0.0));
        worst = worst
            .max((p.y - stages as f64 * h).abs())
            .max((p.x - w).abs());
    }
    let mob = kin::mobility(&asm, &m, &kin::state_at(&s, 0));
    println!(
        "scissor lift {stages} stages: worst {worst:.2e} m; dof {} (redundant rows {})",
        mob.dof,
        mob.redundant.len()
    );
    assert!(worst <= POS_TOL);
    assert_eq!(mob.dof, 1);
}

/// A cam whose lobe is a disc of radius R offset e from the rotation axis (an eccentric):
/// flat follower lift = R + e·sinθ; in-line roller follower centre = e·sinθ + √((R+r)² − e²cos²θ).
#[test]
fn t23_cam_lift_from_lobe_geometry() {
    let (rr, e) = (0.02, 0.006);
    for roller in [0.0, 0.008] {
        let mut asm = Assembly::new("cam");
        ground(&mut asm);
        anchor(&mut asm, "ground", "cam", V3::ZERO, V3::Z, V3::X);
        anchor(&mut asm, "ground", "guide", V3::ZERO, V3::Y, V3::X);
        let cp = asm.add_part(
            std_part("lobe", "disc", &[("r", rr), ("t", 0.01), ("tol", 1e-8)]).expect("disc"),
        );
        asm.add_instance("cam", cp, Pose::IDENTITY);
        anchor(
            &mut asm,
            "cam",
            "pivot",
            V3::new(-e, 0.0, 0.0),
            V3::Z,
            V3::X,
        );
        anchor(&mut asm, "cam", "sec", V3::new(-e, 0.0, 0.0), V3::Z, V3::X);
        let fp = asm.add_part(
            std_part("tappet", "plate", &[("x", 0.05), ("y", 0.01), ("z", 0.01)]).expect("p"),
        );
        asm.add_instance(
            "follower",
            fp,
            Pose::from_translation(V3::new(0.0, 0.04, 0.0)),
        );
        anchor(&mut asm, "follower", "slide", V3::ZERO, V3::Y, V3::X);
        anchor(&mut asm, "follower", "face", V3::ZERO, V3::Y, V3::X);
        let mc = asm.mate(MateKind::Revolute, "ground.cam", "cam.pivot");
        let mf = asm.mate(MateKind::Prismatic, "ground.guide", "follower.slide");
        let mfi = asm.mate_index(&mf).expect("mf");
        asm.mates[mfi].initial = vec![0.03];
        asm.couplings.push(Coupling::Cam {
            cam: CoordRef::mate(&mc),
            follower: CoordRef::mate(&mf),
            section: forma_world::assembly::ConnRef::new("cam", "sec"),
            face: forma_world::assembly::ConnRef::new("follower", "face"),
            kind: if roller > 0.0 {
                Follower::Roller { radius: roller }
            } else {
                Follower::Flat
            },
        });
        drive(&mut asm, &mc, 0.0, TAU / 360.0, 361);
        let (_m, s) = solve(&asm);
        assert!(s.complete);
        let mut worst = 0.0f64;
        for (fi, dv) in s.drive_values.iter().enumerate() {
            let th = dv[0];
            let want = if roller > 0.0 {
                e * th.sin() + ((rr + roller).powi(2) - (e * th.cos()).powi(2)).sqrt()
            } else {
                rr + e * th.sin()
            };
            let y = pos(&asm, &s, fi, "follower", V3::ZERO).y;
            worst = worst.max((y - want).abs());
        }
        println!("cam ({}): worst {worst:.2e} m against the ideal circle (mesh chordal tolerance 1e-8 m)", if roller > 0.0 { "roller" } else { "flat" });
        assert!(worst <= POS_TOL);
    }
}

#[test]
fn t23_hooke_joint_velocity_ripple() {
    // shaft 1 along x, shaft 2 at angle β in the x-y plane, a cross (universal mate) at the origin
    let beta: f64 = 0.4;
    let mut asm = Assembly::new("hooke");
    ground(&mut asm);
    let ax2 = V3::new(beta.cos(), beta.sin(), 0.0);
    anchor(
        &mut asm,
        "ground",
        "s1",
        V3::new(-0.1, 0.0, 0.0),
        V3::X,
        V3::Z,
    );
    anchor(&mut asm, "ground", "s2", ax2 * 0.1, ax2, V3::Z);
    let sp = asm.add_part(
        std_part("shaft", "pin", &[("d", 0.01), ("l", 0.1), ("tol", 1e-3)]).expect("pin"),
    );
    asm.add_instance("in", sp, Pose::IDENTITY);
    asm.add_instance("out", sp, Pose::IDENTITY);
    // in: axis along its local z; the yoke pin along local x at the centre
    anchor(
        &mut asm,
        "in",
        "bearing",
        V3::new(0.0, 0.0, -0.1),
        V3::Z,
        V3::X,
    );
    anchor(&mut asm, "in", "cross", V3::ZERO, V3::Z, V3::X);
    anchor(
        &mut asm,
        "out",
        "bearing",
        V3::new(0.0, 0.0, 0.1),
        V3::Z,
        V3::X,
    );
    anchor(&mut asm, "out", "cross", V3::ZERO, V3::Z, V3::X);
    let m1 = asm.mate(MateKind::Revolute, "ground.s1", "in.bearing");
    let m2 = asm.mate(MateKind::Revolute, "ground.s2", "out.bearing");
    asm.mate(MateKind::Universal, "in.cross", "out.cross");
    let mi2 = asm.mate_index(&m2).expect("m2");
    asm.mates[mi2].initial = vec![0.0];
    let _ = m2;
    drive(&mut asm, &m1, 0.0, TAU / 180.0, 181);
    let (m, s) = solve(&asm);
    assert!(s.complete, "hooke incomplete");
    let k2 = m.coords.iter().position(|c| c.label == m2).expect("coord");
    let q2: Vec<f64> = s.q.iter().map(|q| q[k2]).collect();
    // closed form: tan θ2 = cos β · tan θ1 (input cross pin ⊥ the bend plane at θ1 = 0)
    let mut worst = 0.0f64;
    let off = q2[0];
    for (fi, dv) in s.drive_values.iter().enumerate() {
        let t1 = dv[0];
        let want = (t1.sin() * beta.cos()).atan2(t1.cos());
        let mut d = (q2[fi] - off) - want;
        while d > PI {
            d -= TAU;
        }
        while d < -PI {
            d += TAU;
        }
        worst = worst.max(d.abs().min((d.abs() - PI).abs()));
    }
    println!("hooke joint β={beta}: worst output angle error {worst:.2e} rad");
    assert!(worst <= 1e-9);
}

#[test]
fn t23_determinism_identical_bytes() {
    let run = || {
        let (asm, _) = four_bar(0.03, 0.08, 0.07, 0.09, 0.0, TAU / 96.0, 97);
        let (_m, s) = solve(&asm);
        let mut bytes = Vec::new();
        for f in &s.poses {
            for p in f {
                for x in p.translation.to_array() {
                    bytes.extend_from_slice(&x.to_le_bytes());
                }
                for x in [p.rotation.x, p.rotation.y, p.rotation.z, p.rotation.w] {
                    bytes.extend_from_slice(&x.to_le_bytes());
                }
            }
        }
        bytes
    };
    let a = run();
    let b = run();
    assert_eq!(a, b);
    println!("determinism: {} bytes identical", a.len());
}

/// Drive torque by power balance (`answer::torque_from`, what `ask … torque` uses) against
/// closed forms. Tolerance fixed before the run: 1e-3 of the peak torque at 0.5° per frame
/// (the method differentiates the solved poses twice, so its error falls as the step²; the
/// error at the engine's 7.5° per frame is printed, not asserted).
/// (a) slider-crank, all mass in the slider (point mass m), plane ⟂ gravity:
///     τ = m·ω²·x''(θ)·x'(θ), x = r cos θ + √(l² − (r sin θ − e)²).
/// (b) a crank turning about a horizontal axis with a point mass m at its tip:
///     τ = m·g·dz/dθ.
#[test]
fn t23_drive_torque_closed_form() {
    let (r, l, e, m) = (0.043, 0.140, 0.006, 2.0);
    let fps = 24.0;
    for step_deg in [0.5f64, 7.5] {
        let frames = (720.0 / step_deg).round() as i32 + 1;
        let w = step_deg.to_radians() * fps; // rad/s
                                             // (a) slider-crank
        let mut asm = Assembly::new("slider_crank_torque");
        ground(&mut asm);
        anchor(&mut asm, "ground", "pivot", V3::ZERO, V3::Z, V3::X);
        anchor(
            &mut asm,
            "ground",
            "rail",
            V3::new(0.0, e, 0.0),
            V3::X,
            V3::Z,
        );
        link(&mut asm, "crank", r);
        link(&mut asm, "rod", l);
        let sp = asm.add_part(
            std_part("slider", "plate", &[("x", 0.03), ("y", 0.02), ("z", 0.01)]).expect("p"),
        );
        asm.add_instance("slider", sp, Pose::from_translation(V3::new(r + l, e, 0.0)));
        anchor(&mut asm, "slider", "pin", V3::ZERO, V3::Z, V3::X);
        anchor(&mut asm, "slider", "rail", V3::ZERO, V3::X, V3::Z);
        let m0 = asm.mate(MateKind::Revolute, "ground.pivot", "crank.a");
        asm.mate(MateKind::Revolute, "crank.b", "rod.a");
        asm.mate(MateKind::Revolute, "rod.b", "slider.pin");
        asm.mate(MateKind::Prismatic, "ground.rail", "slider.rail");
        drive(&mut asm, &m0, 0.0, step_deg.to_radians(), frames);
        let (_m, s) = solve(&asm);
        assert!(s.complete, "motion incomplete");
        let zero = (0.0, V3::ZERO, [[0.0; 3]; 3]);
        let mut masses = vec![zero; asm.instances.len()];
        masses[asm.instance_index("slider").expect("slider")] = (m, V3::ZERO, [[0.0; 3]; 3]);
        let dt = 1.0 / fps;
        let tq = forma_world::assembly::answer::torque_from(&s.poses, &masses, dt, w);
        let (mut worst, mut peak) = (0.0f64, 0.0f64);
        // end frames use one-sided differences; compare the interior
        for (fi, &t) in tq.iter().enumerate().take(s.poses.len() - 2).skip(2) {
            let th = s.drive_values[fi][0];
            let (sn, cs) = th.sin_cos();
            let sv = r * sn - e;
            let q = (l * l - sv * sv).sqrt();
            let (d1, d2) = (r * cs, -r * sn);
            let x1 = -r * sn - sv * d1 / q;
            let x2 = -r * cs - (d1 * d1 + sv * d2) / q - sv * sv * d1 * d1 / q.powi(3);
            let exact = m * w * w * x2 * x1;
            peak = peak.max(exact.abs());
            worst = worst.max((t - exact).abs());
        }
        println!(
            "torque slider-crank at {step_deg}°/frame ({:.0} rpm): peak {peak:.4} N·m, worst error {worst:.3e} N·m ({:.3e} of peak)",
            w * 60.0 / TAU,
            worst / peak
        );
        if step_deg <= 0.5 {
            assert!(
                worst <= 1e-3 * peak,
                "slider-crank torque error {worst} of peak {peak}"
            );
        }

        // (b) crank about a horizontal axis (world y), point mass at its tip
        let mut asm = Assembly::new("crank_gravity");
        ground(&mut asm);
        anchor(&mut asm, "ground", "pivot", V3::ZERO, V3::Y, V3::X);
        link(&mut asm, "crank", r);
        let m0 = asm.mate(MateKind::Revolute, "ground.pivot", "crank.a");
        drive(&mut asm, &m0, 0.0, step_deg.to_radians(), frames);
        let (_m, s) = solve(&asm);
        assert!(s.complete, "motion incomplete");
        let ci = asm.instance_index("crank").expect("crank");
        let mut masses = vec![zero; asm.instances.len()];
        masses[ci] = (m, V3::new(r, 0.0, 0.0), [[0.0; 3]; 3]);
        let tq = forma_world::assembly::answer::torque_from(&s.poses, &masses, dt, w);
        // the tip stays on the circle of radius r in the x–z plane: z = ±r sin θ, the sign
        // fixed by the frame after the start
        let tip = |fi: usize| pos(&asm, &s, fi, "crank", V3::new(r, 0.0, 0.0));
        let sgn = tip(1).z.signum() * s.drive_values[1][0].sin().signum();
        let (mut worst, mut worst_pos) = (0.0f64, 0.0f64);
        let peak = m * 9.81 * r;
        for (fi, &t) in tq.iter().enumerate().take(s.poses.len() - 2).skip(2) {
            let th = s.drive_values[fi][0];
            let p = tip(fi);
            worst_pos = worst_pos
                .max((p.x - r * th.cos()).abs())
                .max((p.z - sgn * r * th.sin()).abs())
                .max(p.y.abs());
            let exact = m * 9.81 * sgn * r * th.cos();
            worst = worst.max((t - exact).abs());
        }
        println!(
            "torque gravity crank at {step_deg}°/frame: peak {peak:.4} N·m, worst error {worst:.3e} N·m ({:.3e} of peak), tip position error {worst_pos:.1e} m",
            worst / peak
        );
        assert!(worst_pos <= POS_TOL);
        if step_deg <= 0.5 {
            assert!(
                worst <= 1e-3 * peak,
                "gravity torque error {worst} of peak {peak}"
            );
        }
    }
}

/// Solve cost per frame for about 10 / 100 / 1,000 mates: a radial slider-crank (one crank,
/// k rods on its pin, k sliders on rails spread round the circle; 1 + 3k mates, k closed
/// loops). Timings are printed with the load average (the machine is shared); asserted is
/// only that every frame solves and closes.
#[test]
fn t23_solve_cost_by_mates() {
    let load = || std::fs::read_to_string("/proc/loadavg").unwrap_or_default();
    for k in [3usize, 33, 333] {
        let (r, l) = (0.02, 0.2);
        let mut asm = Assembly::new("radial");
        ground(&mut asm);
        anchor(&mut asm, "ground", "pivot", V3::ZERO, V3::Z, V3::X);
        link(&mut asm, "crank", r);
        let m0 = asm.mate(MateKind::Revolute, "ground.pivot", "crank.a");
        let sp = asm.add_part(
            std_part("slider", "plate", &[("x", 0.01), ("y", 0.01), ("z", 0.005)]).expect("p"),
        );
        let lp = asm.add_part(std_part("rod_l", "link", &[("l", l), ("tol", 1e-3)]).expect("link"));
        for i in 0..k {
            let phi = TAU * i as f64 / k as f64;
            let dir = V3::new(phi.cos(), phi.sin(), 0.0);
            anchor(
                &mut asm,
                "ground",
                &format!("rail{i}"),
                V3::ZERO,
                dir,
                V3::Z,
            );
            // a good starting guess: rod from the crank pin towards the slider
            let pin = V3::new(r, 0.0, 0.0);
            let sl = dir * (r * phi.cos() + (l * l - (r * phi.sin()).powi(2)).sqrt());
            let rd = sl - pin;
            asm.add_instance(
                &format!("rod{i}"),
                lp,
                Pose::from_parts(pin, Quat::from_rotation_z(rd.y.atan2(rd.x))),
            );
            asm.add_instance(
                &format!("slider{i}"),
                sp,
                Pose::from_parts(sl, Quat::from_rotation_z(phi)),
            );
            anchor(
                &mut asm,
                &format!("slider{i}"),
                "pin",
                V3::ZERO,
                V3::Z,
                V3::X,
            );
            anchor(
                &mut asm,
                &format!("slider{i}"),
                "rail",
                V3::ZERO,
                V3::X,
                V3::Z,
            );
            asm.mate(MateKind::Revolute, "crank.b", &format!("rod{i}.a"));
            asm.mate(
                MateKind::Revolute,
                &format!("rod{i}.b"),
                &format!("slider{i}.pin"),
            );
            asm.mate(
                MateKind::Prismatic,
                &format!("ground.rail{i}"),
                &format!("slider{i}.rail"),
            );
        }
        drive(&mut asm, &m0, 0.0, 7.5f64.to_radians(), 49);
        let before = load();
        let t = std::time::Instant::now();
        let (_m, s) = solve(&asm);
        let secs = t.elapsed().as_secs_f64();
        assert!(s.complete, "motion incomplete at {} mates", asm.mates.len());
        assert!(
            worst_residual(&s) <= 1e-9,
            "residual {}",
            worst_residual(&s)
        );
        println!(
            "solve cost: {} mates, {} bodies, {} frames: {:.3} s, {:.2} ms/frame; load average before {} after {}",
            asm.mates.len(),
            asm.instances.len(),
            s.poses.len(),
            secs,
            secs * 1e3 / s.poses.len() as f64,
            before.split_whitespace().take(3).collect::<Vec<_>>().join(" "),
            load().split_whitespace().take(3).collect::<Vec<_>>().join(" ")
        );
    }
}
