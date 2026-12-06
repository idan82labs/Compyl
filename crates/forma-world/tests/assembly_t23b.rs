//! T23b — mobility: mechanisms with known degrees of freedom, including over-constrained
//! but mobile ones (redundant constraints), locked ones and shaky ones.
//!
//! For each mechanism the expected answer is written down from first principles before the
//! run: first-order DOF (constraint Jacobian null space), DOF that survive finite motion,
//! whether some constraints repeat others, and the exact set of mobility findings. A miss is
//! any difference. How redundancy is told from locking: a constraint row is *redundant* when
//! it adds no rank to the rows before it (it repeats them: the mechanism keeps the motion it
//! had without it); constraints *lock* when the rank reaches the number of coordinates (no
//! null space left) or when every first-order freedom fails the finite-motion probe (shaky).

use std::collections::BTreeSet;
use std::f64::consts::{FRAC_PI_2, PI};

use forma_world::assembly::kin::{self, Model};
use forma_world::assembly::parts::std_part;
use forma_world::assembly::{
    Assembly, ConnRef, Connector, CoordRef, Coupling, Drive, Follower, MateKind, Motion, Xf,
};
use forma_world::math::{Pose, Quat, V3};

struct Want {
    dof: usize,
    finite: usize,
    redundant: bool,
    codes: &'static [&'static str],
}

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

fn link_at(asm: &mut Assembly, name: &str, l: f64, at: V3, ang: f64) -> usize {
    let p = asm.add_part(
        std_part(
            &format!("link_{}", (l * 1e6).round()),
            "link",
            &[("l", l), ("tol", 1e-3)],
        )
        .expect("link"),
    );
    asm.add_instance(name, p, Pose::from_parts(at, Quat::from_rotation_z(ang)))
}

fn block(asm: &mut Assembly, name: &str, at: Pose) -> usize {
    let p = asm.add_part(
        std_part("block", "plate", &[("x", 0.03), ("y", 0.02), ("z", 0.01)]).expect("plate"),
    );
    asm.add_instance(name, p, at)
}

fn gear(asm: &mut Assembly, name: &str, z: f64, at: V3, internal: bool) {
    let p = asm.add_part(
        std_part(
            &format!("gear_z{z}{}", if internal { "i" } else { "" }),
            "spur_gear",
            &[
                ("module", 0.002),
                ("teeth", z),
                ("internal", if internal { 1.0 } else { 0.0 }),
                ("tol", 5e-4),
            ],
        )
        .expect("gear"),
    );
    asm.add_instance(name, p, Pose::from_translation(at));
}

fn drive(asm: &mut Assembly, mate: &str) {
    asm.drives.push(Drive {
        coord: CoordRef::mate(mate),
        motion: Motion::Constant {
            start: 0.0,
            per_frame: 0.01,
        },
    });
}

fn new(name: &str) -> Assembly {
    let mut a = Assembly::new(name);
    ground(&mut a);
    a
}

fn pivot(asm: &mut Assembly, name: &str, o: V3) {
    anchor(asm, "ground", name, o, V3::Z, V3::X);
}

/// Planar chain of links pinned to ground pivots, all about Z.
fn pendulum(n: usize) -> Assembly {
    let mut a = new("pendulum");
    pivot(&mut a, "A", V3::ZERO);
    let mut prev = "ground.A".to_string();
    for k in 0..n {
        let nm = format!("l{k}");
        link_at(&mut a, &nm, 0.05, V3::new(0.05 * k as f64, 0.0, 0.0), 0.0);
        a.mate(MateKind::Revolute, &prev, &format!("{nm}.a"));
        prev = format!("{nm}.b");
    }
    a
}

/// One body on the ground through a single mate of `kind` (connectors on the ground and on
/// the body coincide at the start).
fn single(kind: MateKind) -> Assembly {
    let mut a = new(kind.word());
    pivot(&mut a, "A", V3::ZERO);
    block(&mut a, "b", Pose::IDENTITY);
    anchor(&mut a, "b", "c", V3::ZERO, V3::Z, V3::X);
    a.mate(kind, "ground.A", "b.c");
    a
}

/// Planar four-bar on its open branch: ground pivots A=(0,0), D=(d,0).
fn four_bar(a_: f64, b: f64, c: f64, d: f64, th: f64) -> Assembly {
    let mut a = new("four_bar");
    pivot(&mut a, "A", V3::ZERO);
    pivot(&mut a, "D", V3::new(d, 0.0, 0.0));
    let bx = (a_ * th.cos(), a_ * th.sin());
    let (dx, dy) = (d - bx.0, -bx.1);
    let dist = (dx * dx + dy * dy).sqrt();
    let along = (b * b - c * c + dist * dist) / (2.0 * dist);
    let h = (b * b - along * along).max(0.0).sqrt();
    let (ux, uy) = (dx / dist, dy / dist);
    let cx = (bx.0 + ux * along - uy * h, bx.1 + uy * along + ux * h);
    link_at(&mut a, "crank", a_, V3::ZERO, th);
    link_at(
        &mut a,
        "coupler",
        b,
        V3::new(bx.0, bx.1, 0.0),
        (cx.1 - bx.1).atan2(cx.0 - bx.0),
    );
    link_at(
        &mut a,
        "rocker",
        c,
        V3::new(d, 0.0, 0.0),
        cx.1.atan2(cx.0 - d),
    );
    a.mate(MateKind::Revolute, "ground.A", "crank.a");
    a.mate(MateKind::Revolute, "crank.b", "coupler.a");
    a.mate(MateKind::Revolute, "ground.D", "rocker.a");
    a.mate(MateKind::Revolute, "coupler.b", "rocker.b");
    a
}

/// Parallelogram linkage with `n` equal cranks under one coupler (n = 2: parallelogram;
/// n = 3: the classic over-constrained double parallelogram).
fn parallel_cranks(n: usize) -> Assembly {
    let mut a = new("parallel_cranks");
    let span = 0.1;
    link_at(&mut a, "coupler", span, V3::new(0.0, 0.04, 0.0), 0.0);
    for k in 0..n {
        let x = span * k as f64 / (n - 1) as f64;
        pivot(&mut a, &format!("P{k}"), V3::new(x, 0.0, 0.0));
        link_at(
            &mut a,
            &format!("c{k}"),
            0.04,
            V3::new(x, 0.0, 0.0),
            FRAC_PI_2,
        );
        a.mate(
            MateKind::Revolute,
            &format!("ground.P{k}"),
            &format!("c{k}.a"),
        );
        if n == 3 && k == 1 {
            a.mate(MateKind::Revolute, "c1.b", "coupler.mid");
        } else {
            a.mate(
                MateKind::Revolute,
                &format!("c{k}.b"),
                if k == 0 { "coupler.a" } else { "coupler.b" },
            );
        }
    }
    a
}

/// A door on two hinges; `offset` moves the second hinge axis sideways (parallel, not coaxial).
fn door(offset: f64) -> Assembly {
    let mut a = new("door");
    anchor(&mut a, "ground", "h1", V3::ZERO, V3::Z, V3::X);
    anchor(
        &mut a,
        "ground",
        "h2",
        V3::new(offset, 0.0, 0.1),
        V3::Z,
        V3::X,
    );
    block(&mut a, "door", Pose::IDENTITY);
    anchor(&mut a, "door", "h1", V3::ZERO, V3::Z, V3::X);
    anchor(
        &mut a,
        "door",
        "h2",
        V3::new(offset, 0.0, 0.1),
        V3::Z,
        V3::X,
    );
    a.mate(MateKind::Revolute, "ground.h1", "door.h1");
    a.mate(MateKind::Revolute, "ground.h2", "door.h2");
    a
}

/// A drawer on two rails; `skew` turns the second rail.
fn drawer(skew: f64) -> Assembly {
    let mut a = new("drawer");
    let ax2 = V3::new(skew.cos(), skew.sin(), 0.0);
    let ref2 = V3::Z;
    anchor(&mut a, "ground", "r1", V3::ZERO, V3::X, V3::Z);
    anchor(&mut a, "ground", "r2", V3::new(0.0, 0.1, 0.0), ax2, ref2);
    block(&mut a, "drawer", Pose::IDENTITY);
    anchor(&mut a, "drawer", "r1", V3::ZERO, V3::X, V3::Z);
    anchor(&mut a, "drawer", "r2", V3::new(0.0, 0.1, 0.0), ax2, ref2);
    a.mate(MateKind::Prismatic, "ground.r1", "drawer.r1");
    a.mate(MateKind::Prismatic, "ground.r2", "drawer.r2");
    a
}

fn slider_crank() -> Assembly {
    let (r, l) = (0.04, 0.12);
    let mut a = new("slider_crank");
    pivot(&mut a, "A", V3::ZERO);
    anchor(&mut a, "ground", "rail", V3::ZERO, V3::X, V3::Z);
    link_at(&mut a, "crank", r, V3::ZERO, FRAC_PI_2);
    let x = (l * l - r * r).sqrt();
    link_at(&mut a, "rod", l, V3::new(0.0, r, 0.0), (-r).atan2(x));
    block(
        &mut a,
        "slider",
        Pose::from_translation(V3::new(x, 0.0, 0.0)),
    );
    anchor(&mut a, "slider", "pin", V3::ZERO, V3::Z, V3::X);
    anchor(&mut a, "slider", "rail", V3::ZERO, V3::X, V3::Z);
    a.mate(MateKind::Revolute, "ground.A", "crank.a");
    a.mate(MateKind::Revolute, "crank.b", "rod.a");
    a.mate(MateKind::Revolute, "rod.b", "slider.pin");
    a.mate(MateKind::Prismatic, "ground.rail", "slider.rail");
    a
}

/// Spatial RSSR: crank about Z at the origin, rocker about Y at (d, 0, 0), coupler on balls.
fn rssr() -> Assembly {
    let (ra, c, d) = (0.03, 0.05, 0.1);
    let mut a = new("rssr");
    pivot(&mut a, "A", V3::ZERO);
    anchor(&mut a, "ground", "D", V3::new(d, 0.0, 0.0), V3::Y, V3::X);
    link_at(&mut a, "crank", ra, V3::ZERO, FRAC_PI_2);
    let bpt = V3::new(0.0, ra, 0.0);
    let cpt = V3::new(d + c, 0.0, 0.0);
    let b = (cpt - bpt).length();
    link_at(
        &mut a,
        "coupler",
        b,
        bpt,
        (cpt.y - bpt.y).atan2(cpt.x - bpt.x),
    );
    // the rocker lies along +x with its own z on the world Y axis
    let p = a.add_part(std_part("link_50000", "link", &[("l", c), ("tol", 1e-3)]).expect("l"));
    a.add_instance(
        "rocker",
        p,
        Pose::from_parts(V3::new(d, 0.0, 0.0), Quat::from_rotation_x(-FRAC_PI_2)),
    );
    a.mate(MateKind::Revolute, "ground.A", "crank.a");
    a.mate(MateKind::Ball, "crank.b", "coupler.a");
    a.mate(MateKind::Revolute, "ground.D", "rocker.a");
    a.mate(MateKind::Ball, "coupler.b", "rocker.b");
    a
}

fn five_bar() -> Assembly {
    let mut a = new("five_bar");
    let (r, l, d) = (0.04, 0.06, 0.1);
    pivot(&mut a, "A", V3::ZERO);
    pivot(&mut a, "E", V3::new(d, 0.0, 0.0));
    let py = r + (l * l - (d / 2.0).powi(2)).sqrt();
    link_at(&mut a, "c1", r, V3::ZERO, FRAC_PI_2);
    link_at(&mut a, "c2", r, V3::new(d, 0.0, 0.0), FRAC_PI_2);
    link_at(
        &mut a,
        "k1",
        l,
        V3::new(0.0, r, 0.0),
        (py - r).atan2(d / 2.0),
    );
    link_at(
        &mut a,
        "k2",
        l,
        V3::new(d, r, 0.0),
        (py - r).atan2(-d / 2.0),
    );
    a.mate(MateKind::Revolute, "ground.A", "c1.a");
    a.mate(MateKind::Revolute, "ground.E", "c2.a");
    a.mate(MateKind::Revolute, "c1.b", "k1.a");
    a.mate(MateKind::Revolute, "c2.b", "k2.a");
    a.mate(MateKind::Revolute, "k1.b", "k2.b");
    a
}

fn dh(th: f64, len: f64, al: f64) -> Pose {
    Pose::from_parts(V3::ZERO, Quat::from_rotation_z(th))
        * Pose::from_parts(V3::new(len, 0.0, 0.0), Quat::IDENTITY)
        * Pose::from_parts(V3::ZERO, Quat::from_rotation_x(al))
}

/// Bennett linkage: a 4R spatial loop with a1 = a3 = a, a2 = a4 = b, α1 = α3 = α,
/// α2 = α4 = β, a/sin α = b/sin β (Bennett 1903); mobile with DOF 1 although Grübler
/// gives −2.
fn bennett() -> Assembly {
    let (al, be) = (PI / 6.0, PI / 3.0);
    let a_ = 0.05;
    let b = a_ * be.sin() / al.sin();
    let k = ((be + al) / 2.0).sin() / ((be - al) / 2.0).sin();
    let th1 = 1.0f64;
    let th2m = 2.0 * (k / (th1 / 2.0).tan()).atan();
    let lens = [a_, b, a_, b];
    let tw = [al, be, al, be];
    // find the sign pattern of the closed form that closes in this convention
    let mut best: Option<([f64; 4], f64)> = None;
    for th2 in [th2m, -th2m] {
        for s3 in [1.0, -1.0] {
            for s4 in [1.0, -1.0] {
                let th = [th1, th2, s3 * th1, s4 * th2];
                let mut t = Pose::IDENTITY;
                for i in 0..4 {
                    t *= dh(th[i], lens[i], tw[i]);
                }
                let err = t.translation.length() + (t.rotation.w.abs() - 1.0).abs();
                if best.as_ref().is_none_or(|b| err < b.1) {
                    best = Some((th, err));
                }
            }
        }
    }
    let (th, err) = best.expect("candidates");
    assert!(err < 1e-12, "Bennett closure {err}");
    let mut a = new("bennett");
    anchor(&mut a, "ground", "j1", V3::ZERO, V3::Z, V3::X);
    anchor(
        &mut a,
        "ground",
        "j4",
        V3::new(-lens[3], 0.0, 0.0),
        V3::new(0.0, tw[3].sin(), tw[3].cos()),
        V3::X,
    );
    let mut f = Pose::IDENTITY;
    for i in 0..3 {
        let body = f * Pose::from_parts(V3::ZERO, Quat::from_rotation_z(th[i]));
        let nm = format!("L{}", i + 1);
        block(&mut a, &nm, body);
        anchor(&mut a, &nm, "a", V3::ZERO, V3::Z, V3::X);
        anchor(
            &mut a,
            &nm,
            "b",
            V3::new(lens[i], 0.0, 0.0),
            V3::new(0.0, -tw[i].sin(), tw[i].cos()),
            V3::X,
        );
        f *= dh(th[i], lens[i], tw[i]);
    }
    a.mate(MateKind::Revolute, "ground.j1", "L1.a");
    a.mate(MateKind::Revolute, "L1.b", "L2.a");
    a.mate(MateKind::Revolute, "L2.b", "L3.a");
    a.mate(MateKind::Revolute, "L3.b", "ground.j4");
    a
}

/// Two links pinned to two ground pivots and to each other (a triangle): rigid. When the
/// pivots are exactly `l1 + l2` apart the links are collinear: first-order free, finitely
/// rigid (shaky).
fn triangle(collinear: bool) -> Assembly {
    let mut a = new(if collinear { "shaky" } else { "triangle" });
    let (l1, l2, d) = if collinear {
        (0.1, 0.1, 0.2)
    } else {
        (0.06, 0.08, 0.1)
    };
    pivot(&mut a, "A", V3::ZERO);
    pivot(&mut a, "C", V3::new(d, 0.0, 0.0));
    let x = (l1 * l1 - l2 * l2 + d * d) / (2.0 * d);
    let y = (l1 * l1 - x * x).max(0.0).sqrt();
    link_at(&mut a, "p", l1, V3::ZERO, y.atan2(x));
    link_at(&mut a, "q", l2, V3::new(d, 0.0, 0.0), y.atan2(x - d));
    a.mate(MateKind::Revolute, "ground.A", "p.a");
    a.mate(MateKind::Revolute, "ground.C", "q.a");
    a.mate(MateKind::Revolute, "p.b", "q.b");
    a
}

fn geared(n: usize) -> (Assembly, Vec<String>) {
    // n gears; centres placed pairwise tangent for the triangle case
    let zs = [20.0, 30.0, 40.0];
    let pts = [
        V3::ZERO,
        V3::new(0.05, 0.0, 0.0),
        V3::new(
            0.012,
            0.0144f64
                .mul_add(-0.01, 0.0036 - 0.000144 + 0.000144)
                .sqrt(),
            0.0,
        ),
    ];
    let mut a = new("gears");
    let mut ms = Vec::new();
    for i in 0..n {
        let nm = format!("g{i}");
        gear(&mut a, &nm, zs[i], pts[i], false);
        pivot(&mut a, &format!("P{i}"), pts[i]);
        ms.push(a.mate(
            MateKind::Revolute,
            &format!("ground.P{i}"),
            &format!("{nm}.bore"),
        ));
    }
    (a, ms)
}

fn gear_c(a: &str, b: &str, za: f64, zb: f64) -> Coupling {
    Coupling::Gear {
        a: CoordRef::mate(a),
        b: CoordRef::mate(b),
        ratio: None,
        teeth: Some([za, zb]),
        internal: false,
        carrier: None,
    }
}

fn planetary() -> Assembly {
    let (zs, zp, zr) = (24.0, 18.0, 60.0);
    let m = 0.002;
    let mut a = new("planetary");
    for k in ["s", "c", "r"] {
        pivot(&mut a, k, V3::ZERO);
    }
    gear(&mut a, "sun", zs, V3::ZERO, false);
    gear(&mut a, "ring", zr, V3::ZERO, true);
    let arm = a.add_part(
        std_part("arm", "link", &[("l", m * (zs + zp) / 2.0), ("tol", 1e-3)]).expect("arm"),
    );
    a.add_instance("carrier", arm, Pose::IDENTITY);
    gear(
        &mut a,
        "planet",
        zp,
        V3::new(m * (zs + zp) / 2.0, 0.0, 0.0),
        false,
    );
    let ms = a.mate(MateKind::Revolute, "ground.s", "sun.bore");
    let mc = a.mate(MateKind::Revolute, "ground.c", "carrier.a");
    let mr = a.mate(MateKind::Revolute, "ground.r", "ring.bore");
    let mp = a.mate(MateKind::Revolute, "carrier.b", "planet.bore");
    a.couplings.push(Coupling::Gear {
        a: CoordRef::mate(&ms),
        b: CoordRef::mate(&mp),
        ratio: None,
        teeth: Some([zs, zp]),
        internal: false,
        carrier: Some(CoordRef::mate(&mc)),
    });
    a.couplings.push(Coupling::Gear {
        a: CoordRef::mate(&mp),
        b: CoordRef::mate(&mr),
        ratio: None,
        teeth: Some([zp, zr]),
        internal: true,
        carrier: Some(CoordRef::mate(&mc)),
    });
    a
}

fn rack_pinion() -> Assembly {
    let mut a = new("rack");
    pivot(&mut a, "P", V3::ZERO);
    anchor(
        &mut a,
        "ground",
        "rail",
        V3::new(0.0, -0.02, 0.0),
        V3::X,
        V3::Z,
    );
    gear(&mut a, "pinion", 20.0, V3::ZERO, false);
    block(
        &mut a,
        "rack",
        Pose::from_translation(V3::new(0.0, -0.02, 0.0)),
    );
    anchor(&mut a, "rack", "rail", V3::ZERO, V3::X, V3::Z);
    let mp = a.mate(MateKind::Revolute, "ground.P", "pinion.bore");
    let mr = a.mate(MateKind::Prismatic, "ground.rail", "rack.rail");
    a.couplings.push(Coupling::Rack {
        a: CoordRef::mate(&mp),
        b: CoordRef::mate(&mr),
        pitch_radius: 0.02,
    });
    a
}

fn lead_screw() -> Assembly {
    let mut a = new("lead_screw");
    pivot(&mut a, "S", V3::ZERO);
    anchor(
        &mut a,
        "ground",
        "rail",
        V3::new(0.0, 0.0, 0.05),
        V3::Z,
        V3::X,
    );
    block(&mut a, "screw", Pose::IDENTITY);
    anchor(&mut a, "screw", "c", V3::ZERO, V3::Z, V3::X);
    block(
        &mut a,
        "nut",
        Pose::from_translation(V3::new(0.0, 0.0, 0.05)),
    );
    anchor(&mut a, "nut", "c", V3::ZERO, V3::Z, V3::X);
    let ms = a.mate(MateKind::Revolute, "ground.S", "screw.c");
    let mn = a.mate(MateKind::Prismatic, "ground.rail", "nut.c");
    a.couplings.push(Coupling::Screw {
        a: CoordRef::mate(&ms),
        b: CoordRef::mate(&mn),
        lead: 0.004,
    });
    a
}

fn geneva() -> Assembly {
    let mut a = new("geneva");
    pivot(&mut a, "D", V3::ZERO);
    pivot(&mut a, "W", V3::new(0.1, 0.0, 0.0));
    block(&mut a, "driver", Pose::IDENTITY);
    anchor(&mut a, "driver", "c", V3::ZERO, V3::Z, V3::X);
    block(
        &mut a,
        "wheel",
        Pose::from_translation(V3::new(0.1, 0.0, 0.0)),
    );
    anchor(&mut a, "wheel", "c", V3::ZERO, V3::Z, V3::X);
    let md = a.mate(MateKind::Revolute, "ground.D", "driver.c");
    let mw = a.mate(MateKind::Revolute, "ground.W", "wheel.c");
    a.couplings.push(Coupling::Geneva {
        a: CoordRef::mate(&md),
        b: CoordRef::mate(&mw),
        n: 4,
    });
    a
}

fn cam() -> Assembly {
    let (rr, e) = (0.02, 0.006);
    let mut a = new("cam");
    pivot(&mut a, "cam", V3::ZERO);
    anchor(&mut a, "ground", "guide", V3::ZERO, V3::Y, V3::X);
    let cp = a.add_part(
        std_part("lobe", "disc", &[("r", rr), ("t", 0.01), ("tol", 1e-6)]).expect("disc"),
    );
    a.add_instance("cam", cp, Pose::from_translation(V3::new(e, 0.0, 0.0)));
    anchor(&mut a, "cam", "pivot", V3::new(-e, 0.0, 0.0), V3::Z, V3::X);
    anchor(&mut a, "cam", "sec", V3::new(-e, 0.0, 0.0), V3::Z, V3::X);
    block(
        &mut a,
        "follower",
        Pose::from_translation(V3::new(0.0, rr, 0.0)),
    );
    anchor(&mut a, "follower", "slide", V3::ZERO, V3::Y, V3::X);
    anchor(&mut a, "follower", "face", V3::ZERO, V3::Y, V3::X);
    let mc = a.mate(MateKind::Revolute, "ground.cam", "cam.pivot");
    let mf = a.mate(MateKind::Prismatic, "ground.guide", "follower.slide");
    a.couplings.push(Coupling::Cam {
        cam: CoordRef::mate(&mc),
        follower: CoordRef::mate(&mf),
        section: ConnRef::new("cam", "sec"),
        face: ConnRef::new("follower", "face"),
        kind: Follower::Flat,
    });
    a
}

/// Hooke joint: input shaft about X, output shaft about a direction β off X, forks joined
/// by a universal mate at the common point.
fn hooke() -> Assembly {
    let beta = 0.4f64;
    let out_ax = V3::new(beta.cos(), beta.sin(), 0.0);
    let mut a = new("hooke");
    anchor(
        &mut a,
        "ground",
        "in",
        V3::new(-0.05, 0.0, 0.0),
        V3::X,
        V3::Z,
    );
    anchor(&mut a, "ground", "out", out_ax * 0.05, out_ax, V3::Z);
    block(&mut a, "s_in", Pose::IDENTITY);
    anchor(
        &mut a,
        "s_in",
        "brg",
        V3::new(-0.05, 0.0, 0.0),
        V3::X,
        V3::Z,
    );
    anchor(&mut a, "s_in", "fork", V3::ZERO, V3::X, V3::Z);
    block(&mut a, "s_out", Pose::IDENTITY);
    anchor(&mut a, "s_out", "brg", out_ax * 0.05, out_ax, V3::Z);
    // fork frame: z along the output axis; its y (cross pin) must be ⟂ to the input pin x = Z
    anchor(
        &mut a,
        "s_out",
        "fork",
        V3::ZERO,
        out_ax,
        V3::Z.cross(out_ax).cross(out_ax) * -1.0,
    );
    a.mate(MateKind::Revolute, "ground.in", "s_in.brg");
    a.mate(MateKind::Revolute, "ground.out", "s_out.brg");
    a.mate(MateKind::Universal, "s_in.fork", "s_out.fork");
    a
}

fn cases() -> Vec<(&'static str, Assembly, Want)> {
    let w = |dof, finite, redundant, codes| Want {
        dof,
        finite,
        redundant,
        codes,
    };
    const R: &str = "ASM_REDUNDANT";
    const L: &str = "ASM_LOCKED";
    let mut v: Vec<(&'static str, Assembly, Want)> = vec![
        ("pendulum (1 R)", pendulum(1), w(1, 1, false, &[])),
        ("double pendulum", pendulum(2), w(2, 2, false, &[])),
        ("triple pendulum", pendulum(3), w(3, 3, false, &[])),
        (
            "prismatic slider",
            single(MateKind::Prismatic),
            w(1, 1, false, &[]),
        ),
        (
            "cylindrical",
            single(MateKind::Cylindrical),
            w(2, 2, false, &[]),
        ),
        ("ball", single(MateKind::Ball), w(3, 3, false, &[])),
        (
            "universal",
            single(MateKind::Universal),
            w(2, 2, false, &[]),
        ),
        ("planar", single(MateKind::Planar), w(3, 3, false, &[])),
        (
            "pin in slot",
            single(MateKind::PinSlot),
            w(2, 2, false, &[]),
        ),
        (
            "screw joint",
            single(MateKind::Screw { lead: 0.002 }),
            w(1, 1, false, &[]),
        ),
        (
            "fixed (bolted)",
            single(MateKind::Fixed),
            w(0, 0, false, &[]),
        ),
        (
            "planar four-bar, 3-D hinges",
            four_bar(0.03, 0.08, 0.07, 0.09, 0.4),
            w(1, 1, true, &[R]),
        ),
        ("parallelogram", parallel_cranks(2), w(1, 1, true, &[R])),
        (
            "double parallelogram (3 cranks)",
            parallel_cranks(3),
            w(1, 1, true, &[R]),
        ),
        ("door on coaxial hinges", door(0.0), w(1, 1, true, &[R])),
        ("door on offset hinges", door(0.01), w(0, 0, true, &[R, L])),
        ("drawer on parallel rails", drawer(0.0), w(1, 1, true, &[R])),
        ("drawer on skew rails", drawer(0.3), w(0, 0, true, &[R, L])),
        ("slider-crank", slider_crank(), w(1, 1, true, &[R])),
        ("spatial RSSR (coupler spin)", rssr(), w(2, 2, false, &[])),
        ("planar five-bar", five_bar(), w(2, 2, true, &[R])),
        ("Bennett 4R (Grübler −2)", bennett(), w(1, 1, true, &[R])),
        ("triangle (rigid)", triangle(false), w(0, 0, true, &[R, L])),
        (
            "collinear links (shaky)",
            triangle(true),
            w(1, 0, true, &[R, L]),
        ),
        ("Hooke joint", hooke(), w(1, 1, true, &[R])),
        ("planetary, nothing fixed", planetary(), w(2, 2, false, &[])),
        ("rack and pinion", rack_pinion(), w(1, 1, false, &[])),
        ("lead screw and nut", lead_screw(), w(1, 1, false, &[])),
        ("Geneva n=4", geneva(), w(1, 1, false, &[])),
        ("flat-follower cam", cam(), w(1, 1, false, &[])),
    ];
    // gear pair
    let (mut a, ms) = geared(2);
    a.couplings.push(gear_c(&ms[0], &ms[1], 20.0, 30.0));
    v.push(("gear pair", a, w(1, 1, false, &[])));
    // three gears meshing in a triangle: external·external·external cannot agree → locked
    let (mut a, ms) = geared(3);
    a.couplings.push(gear_c(&ms[0], &ms[1], 20.0, 30.0));
    a.couplings.push(gear_c(&ms[1], &ms[2], 30.0, 40.0));
    a.couplings.push(gear_c(&ms[0], &ms[2], 20.0, 40.0));
    v.push(("three gears in a ring (locked)", a, w(0, 0, false, &[L])));
    // gear pair plus a crossed belt with the same ratio: redundant; open belt: locked
    for crossed in [true, false] {
        let (mut a, ms) = geared(2);
        a.couplings.push(gear_c(&ms[0], &ms[1], 20.0, 30.0));
        a.couplings.push(Coupling::Belt {
            a: CoordRef::mate(&ms[0]),
            b: CoordRef::mate(&ms[1]),
            r1: 0.02,
            r2: 0.03,
            crossed,
        });
        if crossed {
            v.push(("gears + crossed belt (same ratio)", a, w(1, 1, true, &[R])));
        } else {
            v.push((
                "gears + open belt (opposite senses)",
                a,
                w(0, 0, false, &[L]),
            ));
        }
    }
    // four-bar driven at both crank and rocker
    let mut a = four_bar(0.03, 0.08, 0.07, 0.09, 0.4);
    let (m0, m2) = (a.mates[0].name.clone(), a.mates[2].name.clone());
    drive(&mut a, &m0);
    drive(&mut a, &m2);
    v.push((
        "four-bar driven twice",
        a,
        w(1, 1, true, &[R, "ASM_DRIVE_CONFLICT"]),
    ));
    // double pendulum with one drive: one free motion left
    let mut a = pendulum(2);
    let m0 = a.mates[0].name.clone();
    drive(&mut a, &m0);
    v.push((
        "double pendulum, one drive",
        a,
        w(2, 2, false, &["ASM_UNDRIVEN"]),
    ));
    // a declared part nothing connects (it keeps its own 6 free DOF)
    let mut a = pendulum(1);
    block(
        &mut a,
        "spare",
        Pose::from_translation(V3::new(0.2, 0.0, 0.0)),
    );
    v.push((
        "pendulum + unconnected part",
        a,
        w(7, 7, false, &["ASM_PART_UNCONNECTED"]),
    ));
    // two links pinned together but to nothing on the ground
    let mut a = new("loose");
    link_at(&mut a, "p", 0.05, V3::ZERO, 0.0);
    link_at(&mut a, "q", 0.05, V3::new(0.05, 0.0, 0.0), 0.0);
    a.mate(MateKind::Revolute, "p.b", "q.a");
    v.push((
        "linkage not grounded",
        a,
        w(7, 7, false, &["ASM_NOT_GROUNDED"]),
    ));
    let _ = Xf::from_pose(&Pose::IDENTITY);
    v
}

#[test]
fn t23b_mobility_suite() {
    let mut misses = Vec::new();
    let all = cases();
    println!(
        "{:<38} {:>4} {:>4} {:>4} {:>4} {:>5} {:>4}  findings",
        "mechanism", "dof", "fin", "rows", "rank", "grub", "red"
    );
    for (name, asm, want) in &all {
        let (model, st) = match Model::build(asm) {
            Ok(x) => x,
            Err(e) => {
                misses.push(format!("{name}: build failed {} {}", e.code, e.message));
                continue;
            }
        };
        let m = kin::mobility(asm, &model, &st);
        let codes: BTreeSet<String> = m.findings.iter().map(|f| f.code.clone()).collect();
        let want_codes: BTreeSet<String> = want.codes.iter().map(|s| s.to_string()).collect();
        println!(
            "{:<38} {:>4} {:>4} {:>4} {:>4} {:>5} {:>4}  {}",
            name,
            m.dof,
            m.finite_dof,
            m.rows,
            m.rank,
            m.grubler,
            m.redundant.len(),
            codes.iter().cloned().collect::<Vec<_>>().join(",")
        );
        let ok = m.dof == want.dof
            && m.finite_dof == want.finite
            && !m.redundant.is_empty() == want.redundant
            && codes == want_codes;
        if !ok {
            misses.push(format!(
                "{name}: got dof {} finite {} redundant {} {:?}; want dof {} finite {} redundant {} {:?}",
                m.dof, m.finite_dof, m.redundant.len(), codes, want.dof, want.finite, want.redundant, want_codes
            ));
            for f in &m.findings {
                println!("    {} {}", f.code, f.message);
            }
        }
    }
    println!("T23b: {} mechanisms, {} misses", all.len(), misses.len());
    for m in &misses {
        println!("MISS {m}");
    }
    assert!(all.len() >= 30);
    assert!(misses.is_empty(), "{} misses", misses.len());
}
