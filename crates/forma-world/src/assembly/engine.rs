//! Engine archetype parts: an inline-cylinder block and head (cut away on the y < 0 side so
//! the mechanism shows), crankshaft, connecting rod, camshaft with lobes from lift and
//! duration, bucket tappet, spring retainer, piston ring, oil pan, main-bearing cap, cam
//! saddle and flywheel. Each is a parametric generator with connectors already on it, so an
//! inline four is a few dozen lines of text (see `bench/world/modeling/assemblies/`).
//!
//! Frames: the crank axis is +X through the origin; cylinder k (1-based) is at
//! x = (k − 1)·pitch; cylinders point +Z; the timing drive is on the −x side. Parts are
//! closed, outward-oriented shells (several touching shells per part where that is simpler);
//! running clearances are built in (bores 0.03–0.05 mm over their pins).

use std::f64::consts::{PI, TAU};

use super::mesh::{self, circle, extrude, revolve, segs, Caps, MeshB};
use super::parts::{alu, cast_iron, conn, dark_steel, hints, painted, steel, Built, Gen, P};
use super::AsmError;
use crate::math::{Pose, Quat, V3};

pub const GENERATORS: &[Gen] = &[
    Gen {
        name: "block_i",
        about: "inline cylinder block, cut away at y<0; crank (axis x), deck, pan, front, rear, bore_k, cap_k, head_bolt_k",
        params: &[("cyl", 4.0, ""), ("bore", f64::NAN, ""), ("pitch", f64::NAN, "cylinder spacing"), ("deck", f64::NAN, "crank axis to deck"), ("main_d", 0.054, "main journal diameter"), ("depth", 0.09, "crankcase inner half-width"), ("skirt", 0.04, "crankcase below the crank axis"), ("front", 0.03, "end wall beyond the outer main bulkheads"), ("bolt_d", 0.01, "head bolt diameter"), ("tol", 1e-4, "")],
        build: g_block,
    },
    Gen {
        name: "head_i",
        about: "SOHC two-valve head, cut away at y<0; deck (bottom), cam (axis x), top, valve_in_k/valve_ex_k (closed valve), spring_in_k/spring_ex_k, bolt_k, saddle_k",
        params: &[("cyl", 4.0, ""), ("bore", f64::NAN, ""), ("pitch", f64::NAN, ""), ("valve_x", 0.017, "valve offset from the cylinder axis (intake +x)"), ("head_in", 0.034, "intake valve head diameter"), ("head_ex", 0.03, "exhaust valve head diameter"), ("stem", 0.006, ""), ("valve_len", 0.1, ""), ("chamber", 0.004, "combustion chamber depth"), ("bucket", 0.03, "bucket diameter"), ("base_r", 0.019, "cam base-circle radius"), ("spring_seat", 0.052, "spring seat above the deck"), ("cam_clear", 0.03, "cam trench half-width"), ("front", 0.03, ""), ("bolt_d", 0.01, ""), ("tol", 1e-4, "")],
        build: g_head,
    },
    Gen {
        name: "crankshaft_i",
        about: "crankshaft with counterweights; main (axis x), pin_k (axis x, ref up), front (sprocket seat on the snout), rear (flange face)",
        params: &[("cyl", 4.0, ""), ("r", f64::NAN, "crank radius"), ("pitch", f64::NAN, ""), ("main_d", 0.054, ""), ("pin_d", 0.046, ""), ("pin_len", 0.024, ""), ("web_t", 0.016, ""), ("cw_r", 0.062, "counterweight radius"), ("snout", 0.05, "front snout length beyond the first main"), ("snout_d", 0.03, ""), ("tail", 0.03, "rear flange length beyond the last main"), ("tol", 1e-4, "")],
        build: g_crank,
    },
    Gen {
        name: "con_rod",
        about: "I-beam connecting rod in the y-z plane; big (axis x, at origin), small (axis x, at (0,0,l)), ref up",
        params: &[("l", f64::NAN, "centre distance"), ("big", 0.046, "crank pin diameter"), ("small", 0.02, "wrist pin diameter"), ("width", 0.021, "thickness along x"), ("clearance", 3e-5, "radial"), ("tol", 1e-4, "")],
        build: g_rod,
    },
    Gen {
        name: "camshaft_i",
        about: "camshaft with lobes from lift and duration (firing=[..] list); axis (axis x), front, lobe_in_k/lobe_ex_k (section planes)",
        params: &[("cyl", 4.0, ""), ("pitch", f64::NAN, ""), ("valve_x", 0.017, ""), ("base_r", 0.019, ""), ("lift", 0.0075, ""), ("duration", 260.0, "crank degrees"), ("in_centre", 110.0, "intake centre, crank degrees after gas-exchange TDC"), ("ex_centre", 110.0, "exhaust centre, crank degrees before gas-exchange TDC"), ("lobe_w", 0.013, ""), ("journal_d", 0.026, ""), ("front", 0.05, "front extension beyond the first saddle"), ("tol", 1e-4, "")],
        build: g_cam,
    },
    Gen {
        name: "bucket",
        about: "bucket tappet; face (top, axis down: away from the cam), seat (on the valve tip, axis down)",
        params: &[("d", 0.03, ""), ("h", 0.022, ""), ("crown", 0.003, ""), ("tol", 1e-4, "")],
        build: g_bucket,
    },
    Gen {
        name: "retainer",
        about: "valve spring retainer; seat (spring side, axis up)",
        params: &[("d", 0.025, ""), ("stem", 0.006, ""), ("h", 0.006, ""), ("tol", 1e-4, "")],
        build: g_retainer,
    },
    Gen {
        name: "piston_ring",
        about: "piston ring; axis (z, mid-height)",
        params: &[("od", f64::NAN, ""), ("radial", 0.0032, "radial wall"), ("h", 0.0015, ""), ("tol", 1e-4, "")],
        build: g_ring,
    },
    Gen {
        name: "oil_pan_i",
        about: "oil pan, cut away at y<0; rail (top, axis z), bottom",
        params: &[("cyl", 4.0, ""), ("pitch", f64::NAN, ""), ("depth", 0.09, "inner half-width at the rail"), ("height", f64::NAN, ""), ("front", 0.03, ""), ("tol", 1e-4, "")],
        build: g_pan,
    },
    Gen {
        name: "main_cap",
        about: "main-bearing cap (y≥0 half) under a journal; seat (axis x), bolt",
        params: &[("main_d", 0.054, ""), ("w", 0.02, "width along x"), ("tol", 1e-4, "")],
        build: g_cap,
    },
    Gen {
        name: "cam_saddle",
        about: "camshaft bearing cap (y≥0 half) over a journal; seat (axis x), bolt",
        params: &[("journal_d", 0.026, ""), ("w", 0.016, ""), ("h", 0.062, ""), ("depth", 0.03, ""), ("tol", 1e-4, "")],
        build: g_saddle,
    },
    Gen {
        name: "flywheel",
        about: "flywheel with starter ring gear and bolt heads; bore (axis z, at the flange face)",
        params: &[("r", 0.135, "outer radius"), ("t", 0.024, ""), ("teeth", 120.0, "ring gear"), ("tol", 1e-4, "")],
        build: g_flywheel,
    },
];

pub fn generator(name: &str) -> Option<&'static Gen> {
    GENERATORS.iter().find(|g| g.name == name)
}

fn x_of(k: usize, pitch: f64) -> f64 {
    k as f64 * pitch
}

/// Points of a circular arc centred at `c` from angle a0 to a1 (n segments).
fn arc(c: [f64; 2], r: f64, a0: f64, a1: f64, n: usize) -> Vec<[f64; 2]> {
    (0..=n)
        .map(|i| {
            let a = a0 + (a1 - a0) * i as f64 / n as f64;
            [c[0] + r * a.cos(), c[1] + r * a.sin()]
        })
        .collect()
}

/// Rectangle [x0,x1]×[0,ymax] with semicircular notches (centre x, radius) on its y = 0
/// edge: a cut-away slab.
fn notched_slab(x0: f64, x1: f64, ymax: f64, notches: &[(f64, f64)], tol: f64) -> Vec<[f64; 2]> {
    let mut ns: Vec<(f64, f64)> = notches.to_vec();
    ns.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out = vec![[x0, 0.0]];
    for (cx, r) in ns {
        out.extend(arc([cx, 0.0], r, PI, 0.0, (segs(r, tol) / 2).max(8)));
    }
    out.extend([[x1, 0.0], [x1, ymax], [x0, ymax]]);
    out
}

/// Extrudes a profile drawn in (y, z) along +x from x0 to x1.
fn extrude_x(outline: &[[f64; 2]], holes: &[Vec<[f64; 2]>], x0: f64, x1: f64, r: f64) -> MeshB {
    let m = extrude(outline, holes, x0, x1, r, 2, Caps::General);
    yzx(m)
}

/// Maps a mesh built in (y, z, x) coordinates to world (an even permutation: orientation
/// is preserved).
fn yzx(m: MeshB) -> MeshB {
    let mut out = MeshB::new();
    for p in &m.v {
        out.vert(V3::new(p.z, p.x, p.y));
    }
    out.t = m.t;
    out
}

/// Profile in (x, y) extruded along +z.
fn extrude_z(outline: &[[f64; 2]], holes: &[Vec<[f64; 2]>], z0: f64, z1: f64, r: f64) -> MeshB {
    extrude(outline, holes, z0, z1, r, 2, Caps::General)
}

/// Round bar along +x from xa to xb with small chamfers.
fn bar_x(xa: f64, xb: f64, r: f64, tol: f64) -> MeshB {
    let e = (r * 0.03).min((xb - xa) * 0.1);
    let len = xb - xa;
    let j = revolve(
        &[
            (0.0, 0.0),
            (r - e, 0.0),
            (r, e),
            (r, len - e),
            (r - e, len),
            (0.0, len),
        ],
        segs(r, tol),
        false,
    );
    j.transformed(&Pose::from_parts(
        V3::new(xa, 0.0, 0.0),
        Quat::from_rotation_y(PI / 2.0),
    ))
}

/// Main bulkhead x positions: before cylinder 1, between cylinders, after the last.
fn mains(cyl: usize, pitch: f64) -> Vec<f64> {
    (0..=cyl).map(|i| (i as f64 - 0.5) * pitch).collect()
}

fn cyl_count(p: &P) -> Result<usize, AsmError> {
    let c = p.get("cyl").round();
    if !(1.0..=12.0).contains(&c) {
        return Err(AsmError::new(
            "BAD_PARAM",
            format!("cyl = {c}: 1 to 12 cylinders"),
            "set cyl between 1 and 12",
        ));
    }
    Ok(c as usize)
}

// ---------------------------------------------------------------------------------------
// Block
// ---------------------------------------------------------------------------------------

fn g_block(p: &P) -> Result<Built, AsmError> {
    let cyl = cyl_count(p)?;
    let (bore, pitch, deck) = (p.get("bore"), p.get("pitch"), p.get("deck"));
    let (md, ci, skirt, front, bolt_d) = (
        p.get("main_d"),
        p.get("depth"),
        p.get("skirt"),
        p.get("front"),
        p.get("bolt_d"),
    );
    let tol = p.tol();
    let rb = bore / 2.0;
    let ms = mains(cyl, pitch);
    let x0 = ms[0] - front;
    let x1 = ms[cyl] + front;
    let wall = 0.009;
    let bolt_y = rb + 0.011;
    let yb = rb + 0.023;
    let z_barrel = 0.072f64.min(deck * 0.4);
    let mut m = MeshB::new();
    // cylinder section with the bores and head-bolt holes
    let notches: Vec<(f64, f64)> = (0..cyl).map(|k| (x_of(k, pitch), rb)).collect();
    let holes: Vec<Vec<[f64; 2]>> = ms
        .iter()
        .map(|&x| circle([x, bolt_y], bolt_d * 0.52, segs(bolt_d, tol).max(12), 0.0))
        .collect();
    // the lowest 12 mm of each bore is relieved by 6 mm (connecting-rod clearance)
    let relief: Vec<(f64, f64)> = notches.iter().map(|&(x, r)| (x, r + 0.006)).collect();
    m.append(
        &extrude_z(
            &notched_slab(x0, x1, yb, &relief, tol),
            &holes,
            z_barrel,
            z_barrel + 0.012,
            0.0,
        ),
        &Pose::IDENTITY,
    );
    m.append(
        &extrude_z(
            &notched_slab(x0, x1, yb, &notches, tol),
            &holes,
            z_barrel + 0.012,
            deck,
            0.0,
        ),
        &Pose::IDENTITY,
    );
    // crankcase side wall, roof and pan rail
    let wall_p = [
        [ci, -skirt],
        [ci + wall, -skirt],
        [ci + wall, z_barrel],
        [ci, z_barrel],
    ];
    m.append(&extrude_x(&wall_p, &[], x0, x1, 0.0), &Pose::IDENTITY);
    if ci > yb {
        let roof = [
            [yb - 0.001, z_barrel - 0.008],
            [ci + 0.001, z_barrel - 0.008],
            [ci + 0.001, z_barrel],
            [yb - 0.001, z_barrel],
        ];
        m.append(&extrude_x(&roof, &[], x0, x1, 0.0), &Pose::IDENTITY);
    }
    let rail = [
        [ci + wall - 0.001, -skirt],
        [ci + wall + 0.012, -skirt],
        [ci + wall + 0.012, -skirt + 0.008],
        [ci + wall - 0.001, -skirt + 0.008],
    ];
    m.append(&extrude_x(&rail, &[], x0, x1, 0.001), &Pose::IDENTITY);
    // end walls with a notch for the crankshaft (front: snout; rear: flange)
    for (xa, xb, rn) in [
        (x0, x0 + 0.008, md / 2.0 + 0.004),
        (x1 - 0.008, x1, md * 0.65 + 0.004),
    ] {
        let mut wp = vec![
            [0.0, -skirt],
            [ci + wall, -skirt],
            [ci + wall, z_barrel],
            [yb, z_barrel],
            [yb, deck],
            [0.0, deck],
        ];
        wp.extend(arc(
            [0.0, 0.0],
            rn,
            PI / 2.0,
            -PI / 2.0,
            (segs(rn, tol) / 2).max(8),
        ));
        m.append(&extrude_x(&wp, &[], xa, xb, 0.0), &Pose::IDENTITY);
    }
    // main bulkheads with half saddles (the caps close them from below)
    let rsad = md / 2.0 + 0.00004;
    for &xm in &ms {
        let mut bp = vec![
            [0.0, z_barrel - 0.008],
            [ci, z_barrel - 0.008],
            [ci, 0.0],
            [rsad + 0.014, 0.0],
        ];
        bp.extend(arc(
            [0.0, 0.0],
            rsad,
            0.0,
            PI / 2.0,
            (segs(rsad, tol) / 4).max(8),
        ));
        m.append(
            &extrude_x(&bp, &[], xm - 0.01, xm + 0.01, 0.0015),
            &Pose::IDENTITY,
        );
    }
    // ribs on the back of the cylinder section
    for &x in &ms {
        m.append(
            &mesh::rbox(
                V3::new(x, yb + 0.006, (z_barrel + deck) / 2.0),
                V3::new(0.008, 0.012, deck - z_barrel - 0.01),
                0.002,
                tol,
            ),
            &Pose::IDENTITY,
        );
    }
    for i in 0..5 {
        let z = z_barrel + 0.02 + i as f64 * (deck - z_barrel - 0.04) / 4.0;
        m.append(
            &mesh::rbox(
                V3::new((x0 + x1) / 2.0, yb + 0.003, z),
                V3::new(x1 - x0 - 0.02, 0.006, 0.004),
                0.0015,
                tol,
            ),
            &Pose::IDENTITY,
        );
    }
    let mut cs = vec![
        conn("crank", V3::ZERO, V3::X, V3::Z),
        conn("deck", V3::new(0.0, 0.0, deck), V3::Z, V3::X),
        conn("pan", V3::new(0.0, 0.0, -skirt), V3::Z, V3::X),
        conn("front", V3::new(x0, 0.0, 0.0), V3::X, V3::Z),
        conn("rear", V3::new(x1, 0.0, 0.0), V3::X, V3::Z),
    ];
    for k in 0..cyl {
        cs.push(conn(
            &format!("bore_{}", k + 1),
            V3::new(x_of(k, pitch), 0.0, deck),
            V3::Z,
            V3::X,
        ));
    }
    for (i, &xm) in ms.iter().enumerate() {
        cs.push(conn(
            &format!("cap_{}", i + 1),
            V3::new(xm, 0.0, 0.0),
            V3::X,
            V3::Z,
        ));
        cs.push(conn(
            &format!("head_bolt_{}", i + 1),
            V3::new(xm, bolt_y, deck),
            V3::Z,
            V3::X,
        ));
    }
    Ok(Built {
        mesh: m,
        connectors: cs,
        hints: hints(&[
            ("bore", bore),
            ("deck", deck),
            ("x0", x0),
            ("x1", x1),
            ("half_width", ci + wall + 0.012),
            ("bolt_y", bolt_y),
            ("barrel", z_barrel),
        ]),
        material: "cast_iron",
        look: cast_iron(),
    })
}

// ---------------------------------------------------------------------------------------
// Head
// ---------------------------------------------------------------------------------------

/// Heights in the head above its deck face (head z = 0), for the given valve train.
#[derive(Clone, Copy, Debug)]
pub struct HeadLevels {
    pub chamber: f64,
    pub pocket_top: f64,
    pub port_top: f64,
    pub seat: f64,
    pub trench: f64,
    pub cam: f64,
    pub top: f64,
    pub valve_tip: f64,
    pub bucket_top: f64,
}

/// Bucket crown + boss between the valve tip and the cam (see [`g_bucket`]).
pub const BUCKET_STACK: f64 = 0.005;

pub fn head_levels(chamber: f64, valve_len: f64, base_r: f64, spring_seat: f64) -> HeadLevels {
    let valve_tip = chamber + valve_len;
    let bucket_top = valve_tip + BUCKET_STACK;
    let cam = bucket_top + base_r;
    HeadLevels {
        chamber,
        pocket_top: chamber + 0.0045,
        port_top: chamber + 0.026,
        seat: spring_seat,
        trench: bucket_top - 0.012,
        cam,
        top: cam + base_r + 0.024,
        valve_tip,
        bucket_top,
    }
}

fn g_head(p: &P) -> Result<Built, AsmError> {
    let cyl = cyl_count(p)?;
    let (bore, pitch, vx) = (p.get("bore"), p.get("pitch"), p.get("valve_x"));
    let (hin, hex, stem) = (p.get("head_in"), p.get("head_ex"), p.get("stem"));
    let (bucket, base_r, cam_clear) = (p.get("bucket"), p.get("base_r"), p.get("cam_clear"));
    let (front, bolt_d) = (p.get("front"), p.get("bolt_d"));
    let tol = p.tol();
    let rb = bore / 2.0;
    let lv = head_levels(
        p.get("chamber"),
        p.get("valve_len"),
        base_r,
        p.get("spring_seat"),
    );
    let ms = mains(cyl, pitch);
    let (x0, x1) = (ms[0] - front, ms[cyl] + front);
    let yb = rb + 0.023;
    let bolt_y = rb + 0.011;
    let valves: Vec<(f64, f64)> = (0..cyl)
        .flat_map(|k| [(x_of(k, pitch) + vx, hin), (x_of(k, pitch) - vx, hex)])
        .collect();
    let bolt_holes = |r: f64| -> Vec<Vec<[f64; 2]>> {
        ms.iter()
            .map(|&x| circle([x, bolt_y], r, segs(r, tol).max(12), 0.0))
            .collect()
    };
    let mut m = MeshB::new();
    let layer = |m: &mut MeshB, notches: Vec<(f64, f64)>, z0: f64, z1: f64| {
        m.append(
            &extrude_z(
                &notched_slab(x0, x1, yb, &notches, tol),
                &bolt_holes(bolt_d * 0.55),
                z0,
                z1,
                0.0,
            ),
            &Pose::IDENTITY,
        );
    };
    layer(
        &mut m,
        (0..cyl).map(|k| (x_of(k, pitch), rb - 0.002)).collect(),
        0.0,
        lv.chamber,
    );
    layer(
        &mut m,
        valves.iter().map(|&(x, h)| (x, h / 2.0 + 0.0005)).collect(),
        lv.chamber,
        lv.pocket_top,
    );
    layer(
        &mut m,
        valves.iter().map(|&(x, h)| (x, h / 2.0 - 0.0015)).collect(),
        lv.pocket_top,
        lv.port_top,
    );
    layer(
        &mut m,
        valves
            .iter()
            .map(|&(x, _)| (x, stem / 2.0 + 0.00005))
            .collect(),
        lv.port_top,
        lv.seat,
    );
    layer(
        &mut m,
        valves
            .iter()
            .map(|&(x, _)| (x, bucket / 2.0 + 0.00005))
            .collect(),
        lv.seat,
        lv.trench,
    );
    // cam trench wall and end walls
    m.append(
        &extrude_z(
            &[[x0, cam_clear], [x1, cam_clear], [x1, yb], [x0, yb]],
            &bolt_holes(bolt_d * 0.55),
            lv.trench,
            lv.top,
            0.0015,
        ),
        &Pose::IDENTITY,
    );
    let rn = bucket * 0.5;
    for (xa, xb) in [(x0, x0 + 0.008), (x1 - 0.008, x1)] {
        let mut ep = vec![
            [0.0, lv.trench],
            [cam_clear + 0.001, lv.trench],
            [cam_clear + 0.001, lv.top],
            [0.0, lv.top],
        ];
        ep.extend(arc([0.0, lv.cam], rn, PI / 2.0, -PI / 2.0, 16));
        m.append(&extrude_x(&ep, &[], xa, xb, 0.0), &Pose::IDENTITY);
    }
    let mut cs = vec![
        conn("deck", V3::ZERO, V3::Z, V3::X),
        conn("cam", V3::new(0.0, 0.0, lv.cam), V3::X, V3::Z),
        conn("top", V3::new(0.0, 0.0, lv.top), V3::Z, V3::X),
    ];
    for k in 0..cyl {
        let xc = x_of(k, pitch);
        for (side, x) in [("in", xc + vx), ("ex", xc - vx)] {
            cs.push(conn(
                &format!("valve_{side}_{}", k + 1),
                V3::new(x, 0.0, lv.chamber),
                V3::Z,
                V3::X,
            ));
            cs.push(conn(
                &format!("spring_{side}_{}", k + 1),
                V3::new(x, 0.0, lv.seat),
                V3::Z,
                V3::X,
            ));
        }
    }
    for (i, &x) in ms.iter().enumerate() {
        cs.push(conn(
            &format!("bolt_{}", i + 1),
            V3::new(x, bolt_y, lv.top),
            V3::Z,
            V3::X,
        ));
        cs.push(conn(
            &format!("saddle_{}", i + 1),
            V3::new(x, 0.0, lv.cam),
            V3::X,
            V3::Z,
        ));
    }
    Ok(Built {
        mesh: m,
        connectors: cs,
        hints: hints(&[
            ("cam_height", lv.cam),
            ("valve_tip", lv.valve_tip),
            ("bucket_top", lv.bucket_top),
            ("top", lv.top),
            ("trench", lv.trench),
            ("seat", lv.seat),
        ]),
        material: "aluminium",
        look: alu(),
    })
}

// ---------------------------------------------------------------------------------------
// Crankshaft
// ---------------------------------------------------------------------------------------

/// Web outline in the (y, z) plane for a throw pointing +z: a rounded plate around the pin
/// at (0, r) with a counterweight sector of radius `cw_r` below the main journal.
pub fn web_outline(r: f64, pd: f64, cw_r: f64, tol: f64) -> Vec<[f64; 2]> {
    let rp = pd / 2.0 + 0.007;
    let alpha = 1.05f64;
    let a_l = -PI / 2.0 - alpha;
    let a_r = -PI / 2.0 + alpha;
    let mut out: Vec<(f64, f64)> = arc([0.0, r], rp, 0.0, PI, (segs(rp, tol) / 2).max(12))
        .into_iter()
        .map(|q| (q[0], q[1]))
        .collect();
    let k0 = out.len();
    out.push((-rp * 1.05, r * 0.25));
    out.push((cw_r * a_l.cos() * 0.98, cw_r * a_l.sin() * 0.6));
    out.extend(
        arc(
            [0.0, 0.0],
            cw_r,
            PI + (PI / 2.0 - alpha),
            TAU - (PI / 2.0 - alpha),
            (segs(cw_r, tol) / 3).max(16),
        )
        .into_iter()
        .map(|q| (q[0], q[1])),
    );
    let k1 = out.len();
    out.push((cw_r * a_r.cos() * 0.98, cw_r * a_r.sin() * 0.6));
    out.push((rp * 1.05, r * 0.25));
    let mut rounds = vec![0.0; out.len()];
    for i in [k0, k0 + 1, k1, k1 + 1] {
        rounds[i] = 0.006;
    }
    mesh::fillet_path(&out, &rounds, 4, true)
        .into_iter()
        .map(|q| [q.0, q.1])
        .collect()
}

/// Throw phase (rad) of cylinder k (0-based): flat-plane 0, 180, 180, 0 for an inline four.
pub fn throw_phase(k: usize, cyl: usize) -> f64 {
    match cyl {
        4 => [0.0, PI, PI, 0.0][k],
        2 => [0.0, PI][k],
        3 => [0.0, TAU / 3.0, 2.0 * TAU / 3.0][k],
        _ => 0.0,
    }
}

fn g_crank(p: &P) -> Result<Built, AsmError> {
    let cyl = cyl_count(p)?;
    let (r, pitch, md, pd) = (p.get("r"), p.get("pitch"), p.get("main_d"), p.get("pin_d"));
    let (pl, wt, cw) = (p.get("pin_len"), p.get("web_t"), p.get("cw_r"));
    let (snout, snout_d, tail) = (p.get("snout"), p.get("snout_d"), p.get("tail"));
    let tol = p.tol();
    let ms = mains(cyl, pitch);
    let web = web_outline(r, pd, cw, tol);
    let mut m = MeshB::new();
    let (rm, ov) = (md / 2.0, 0.0002);
    let x_front = ms[0] - 0.012;
    let x_rear = ms[cyl] + 0.012;
    let mut xs = x_front;
    for k in 0..cyl {
        let xc = x_of(k, pitch);
        m.append(
            &bar_x(xs, xc - pl / 2.0 - wt + ov, rm, tol),
            &Pose::IDENTITY,
        );
        xs = xc + pl / 2.0 + wt - ov;
    }
    m.append(&bar_x(xs, x_rear, rm, tol), &Pose::IDENTITY);
    m.append(
        &bar_x(x_front - snout, x_front + ov, snout_d / 2.0, tol),
        &Pose::IDENTITY,
    );
    m.append(
        &bar_x(x_rear - ov, x_rear + tail, rm * 1.3, tol),
        &Pose::IDENTITY,
    );
    for k in 0..cyl {
        let xc = x_of(k, pitch);
        let rot = Quat::from_rotation_x(throw_phase(k, cyl));
        for xa in [xc - pl / 2.0 - wt, xc + pl / 2.0] {
            m.append(
                &extrude_x(&web, &[], xa, xa + wt, 0.002),
                &Pose::from_parts(V3::ZERO, rot),
            );
        }
        let pin = bar_x(xc - pl / 2.0 - ov, xc + pl / 2.0 + ov, pd / 2.0, tol);
        m.append(&pin, &Pose::from_parts(rot * V3::new(0.0, 0.0, r), rot));
    }
    let mut cs = vec![
        conn("main", V3::ZERO, V3::X, V3::Z),
        conn(
            "front",
            V3::new(x_front - snout + 0.015, 0.0, 0.0),
            V3::X,
            V3::Z,
        ),
        conn("rear", V3::new(x_rear + tail, 0.0, 0.0), V3::X, V3::Z),
    ];
    for k in 0..cyl {
        let o = Quat::from_rotation_x(throw_phase(k, cyl)) * V3::new(x_of(k, pitch), 0.0, r);
        cs.push(conn(&format!("pin_{}", k + 1), o, V3::X, V3::Z));
    }
    Ok(Built {
        mesh: m,
        connectors: cs,
        hints: hints(&[
            ("r", r),
            ("stroke", 2.0 * r),
            ("cw_r", cw),
            ("snout_d", snout_d),
        ]),
        material: "steel",
        look: steel(),
    })
}

// ---------------------------------------------------------------------------------------
// Connecting rod
// ---------------------------------------------------------------------------------------

fn g_rod(p: &P) -> Result<Built, AsmError> {
    let (l, big, small, w, cl) = (
        p.get("l"),
        p.get("big"),
        p.get("small"),
        p.get("width"),
        p.get("clearance"),
    );
    let tol = p.tol();
    let rbi = big / 2.0 + cl;
    let rbo = rbi + 0.0085;
    let rsi = small / 2.0 + cl;
    let rso = rsi + 0.0045;
    let boss = rbo + 0.006;
    let mut out: Vec<(f64, f64)> = vec![(boss, 0.004), (boss, -0.006)];
    out.extend(
        arc(
            [0.0, 0.0],
            rbo,
            -0.35,
            -PI + 0.35,
            (segs(rbo, tol) / 2).max(12),
        )
        .into_iter()
        .map(|q| (q[0], q[1])),
    );
    out.extend([
        (-boss, -0.006),
        (-boss, 0.004),
        (-rbo * 0.62, rbo + 0.004),
        (-rso * 0.75, l - rso - 0.002),
    ]);
    out.extend(
        arc([0.0, l], rso, PI + 0.6, -0.6, segs(rso, tol))
            .into_iter()
            .map(|q| (q[0], q[1])),
    );
    out.extend([(rso * 0.75, l - rso - 0.002), (rbo * 0.62, rbo + 0.004)]);
    let rounds: Vec<f64> = out
        .iter()
        .map(|q| {
            if q.1 > rbo && q.1 < l - rso {
                0.01
            } else {
                0.0
            }
        })
        .collect();
    let outline: Vec<[f64; 2]> = mesh::fillet_path(&out, &rounds, 4, true)
        .into_iter()
        .map(|q| [q.0, q.1])
        .collect();
    let holes = vec![
        circle([0.0, 0.0], rbi, segs(rbi, tol), 0.0),
        circle([0.0, l], rsi, segs(rsi, tol), 0.0),
    ];
    let mut m = extrude_x(&outline, &holes, -w / 2.0, w / 2.0, 0.0012);
    // I-beam flanges along the shank
    let rib_h = l - rbo - rso - 0.02;
    if rib_h > 0.01 {
        for sx in [-1.0, 1.0] {
            for sy in [-1.0, 1.0] {
                let strip = mesh::rbox(
                    V3::new(
                        sx * (w / 2.0 + 0.0003),
                        sy * 0.004,
                        rbo + 0.01 + rib_h / 2.0,
                    ),
                    V3::new(0.0012, 0.002, rib_h),
                    0.0005,
                    tol,
                );
                m.append(&strip, &Pose::IDENTITY);
            }
        }
    }
    // rod bolt heads under the cap bosses
    for sy in [-1.0, 1.0] {
        let bolt = revolve(
            &[(0.0, 0.0), (0.0045, 0.0), (0.0045, 0.006), (0.0, 0.006)],
            6,
            false,
        );
        m.append(
            &bolt,
            &Pose::from_translation(V3::new(0.0, sy * (rbo + 0.0025), -0.012)),
        );
    }
    Ok(Built {
        mesh: m,
        connectors: vec![
            conn("big", V3::ZERO, V3::X, V3::Z),
            conn("small", V3::new(0.0, 0.0, l), V3::X, V3::Z),
        ],
        hints: hints(&[("length", l), ("big_end_r", boss), ("width", w)]),
        material: "steel",
        look: steel(),
    })
}

// ---------------------------------------------------------------------------------------
// Camshaft
// ---------------------------------------------------------------------------------------

/// Valve lift at cam angle `phi` (rad, 0 = nose) for a lobe of `lift` and cam-angle
/// duration `dur` (rad): lift·(1 − u²)² with u = phi/(dur/2), zero outside.
pub fn lobe_lift(phi: f64, lift: f64, dur: f64) -> f64 {
    let a = (phi + PI).rem_euclid(TAU) - PI;
    let u = a / (dur / 2.0);
    if u.abs() >= 1.0 {
        0.0
    } else {
        lift * (1.0 - u * u).powi(2)
    }
}

/// Flat-follower cam profile with support function p(φ) = base + lift(φ), nose on +x:
/// x = p cos φ − p′ sin φ, y = p sin φ + p′ cos φ (envelope of the follower faces).
/// The profile is convex when p + p″ > 0 everywhere; [`lobe_min_curvature_radius`] reports it.
pub fn lobe_profile(base: f64, lift: f64, dur: f64, n: usize) -> Vec<[f64; 2]> {
    let h = 1e-6;
    (0..n)
        .map(|i| {
            let phi = TAU * i as f64 / n as f64;
            let pv = base + lobe_lift(phi, lift, dur);
            let dp = (lobe_lift(phi + h, lift, dur) - lobe_lift(phi - h, lift, dur)) / (2.0 * h);
            [
                pv * phi.cos() - dp * phi.sin(),
                pv * phi.sin() + dp * phi.cos(),
            ]
        })
        .collect()
}

/// Smallest radius of curvature p + p″ of the lobe (must be > 0 for a flat follower).
pub fn lobe_min_curvature_radius(base: f64, lift: f64, dur: f64) -> f64 {
    let w = dur / 2.0;
    // p″ = lift·(−4 + 12u²)/w² inside the lobe; the minimum of p + p″ over u ∈ [0, 1)
    (0..=1000)
        .map(|i| {
            let u = i as f64 / 1000.0;
            base + lift * (1.0 - u * u).powi(2) + lift * (-4.0 + 12.0 * u * u) / (w * w)
        })
        .fold(f64::INFINITY, f64::min)
}

/// Crank angle (degrees) of each cylinder's power TDC for a firing order.
pub fn firing_offsets(order: &[usize], cyl: usize) -> Vec<f64> {
    let mut out = vec![0.0; cyl];
    let step = 720.0 / cyl as f64;
    for (i, &c) in order.iter().enumerate() {
        if (1..=cyl).contains(&c) {
            out[c - 1] = step * i as f64;
        }
    }
    out
}

fn g_cam(p: &P) -> Result<Built, AsmError> {
    let cyl = cyl_count(p)?;
    let (pitch, vx, base, lift) = (
        p.get("pitch"),
        p.get("valve_x"),
        p.get("base_r"),
        p.get("lift"),
    );
    let dur = (p.get("duration") / 2.0).to_radians();
    let (in_c, ex_c, lw, jd, front) = (
        p.get("in_centre"),
        p.get("ex_centre"),
        p.get("lobe_w"),
        p.get("journal_d"),
        p.get("front"),
    );
    let tol = p.tol();
    let rc = lobe_min_curvature_radius(base, lift, dur);
    if rc <= 0.0 {
        return Err(AsmError::new(
            "CAM_CONCAVE",
            format!("lobe lift {:.1} mm over {:.0} crank deg on base radius {:.1} mm is concave (radius of curvature {:.2} mm) and cannot drive a flat tappet", lift * 1e3, p.get("duration"), base * 1e3, rc * 1e3),
            "increase duration or base_r, or reduce lift",
        ));
    }
    let order: Vec<usize> = p
        .list("firing")
        .map(|v| v.iter().map(|x| x.round() as usize).collect())
        .unwrap_or_else(|| match cyl {
            4 => vec![1, 3, 4, 2],
            _ => (1..=cyl).collect(),
        });
    let fire = firing_offsets(&order, cyl);
    let prof = lobe_profile(base, lift, dur, segs(base + lift, tol).max(240));
    let rj = jd / 2.0;
    let ms = mains(cyl, pitch);
    let x_start = ms[0] - front;
    let x_end = ms[cyl] + 0.01;
    let core_r = rj * 0.82;
    let mut m = bar_x(x_start, x_end, core_r, tol);
    for &xm in &ms {
        m.append(&bar_x(xm - 0.008, xm + 0.008, rj, tol), &Pose::IDENTITY);
    }
    let mut cs = vec![
        conn("axis", V3::ZERO, V3::X, V3::Z),
        conn("front", V3::new(x_start + 0.003, 0.0, 0.0), V3::X, V3::Z),
    ];
    let mut nose_angles = Vec::new();
    for (k, &fk) in fire.iter().enumerate() {
        let xc = x_of(k, pitch);
        for (side, x, centre) in [
            ("in", xc + vx, fk + 360.0 + in_c),
            ("ex", xc - vx, fk + 360.0 - ex_c),
        ] {
            // the cam turns about +x at half crank speed; at crank angle `centre` the nose
            // must point down (−z) at the bucket: nose at cam angle 0 is R_x(−centre/2)·(−z)
            let c = centre.rem_euclid(720.0).to_radians() / 2.0;
            let nose = Quat::from_rotation_x(-c) * V3::new(0.0, 0.0, -1.0);
            let ang = nose.z.atan2(nose.y);
            nose_angles.push(ang);
            let (s, co) = ang.sin_cos();
            let lobe: Vec<[f64; 2]> = prof
                .iter()
                .map(|q| [q[0] * co - q[1] * s, q[0] * s + q[1] * co])
                .collect();
            let hole = circle([0.0, 0.0], core_r * 0.98, segs(core_r, tol), 0.0);
            let lm = extrude(
                &lobe,
                &[hole],
                x - lw / 2.0,
                x + lw / 2.0,
                0.0008,
                2,
                Caps::Star,
            );
            m.append(&yzx(lm), &Pose::IDENTITY);
            cs.push(conn(
                &format!("lobe_{side}_{}", k + 1),
                V3::new(x, 0.0, 0.0),
                V3::X,
                V3::Y,
            ));
        }
    }
    let _ = nose_angles;
    Ok(Built {
        mesh: m,
        connectors: cs,
        hints: hints(&[
            ("base_r", base),
            ("lift", lift),
            ("duration", p.get("duration")),
            ("journal_d", jd),
            ("nose_radius", rc),
        ]),
        material: "steel",
        look: steel(),
    })
}

// ---------------------------------------------------------------------------------------
// Valve train small parts, ring, pan, caps, flywheel
// ---------------------------------------------------------------------------------------

fn g_bucket(p: &P) -> Result<Built, AsmError> {
    let (d, h, crown) = (p.get("d"), p.get("h"), p.get("crown"));
    let r = d / 2.0;
    let (wall, e) = (0.0015, 0.0005);
    let boss = BUCKET_STACK - crown;
    let prof = [
        (0.0, 0.0),
        (r - e, 0.0),
        (r, -e),
        (r, -h + e),
        (r - e, -h),
        (r - wall, -h),
        (r - wall, -crown),
        (0.004, -crown),
        (0.004, -crown - boss),
        (0.0, -crown - boss),
    ];
    Ok(Built {
        mesh: revolve(&prof, segs(r, p.tol()), false),
        connectors: vec![
            conn("face", V3::ZERO, -V3::Z, V3::X),
            conn("seat", V3::new(0.0, 0.0, -BUCKET_STACK), -V3::Z, V3::X),
        ],
        hints: hints(&[("d", d), ("h", h)]),
        material: "steel",
        look: steel(),
    })
}

fn g_retainer(p: &P) -> Result<Built, AsmError> {
    let (d, stem, h) = (p.get("d"), p.get("stem"), p.get("h"));
    let ri = stem / 2.0 + 0.0003;
    let prof = [
        (ri, 0.0),
        (d / 2.0 - 0.003, 0.0),
        (d / 2.0, 0.0015),
        (d / 2.0, 0.0025),
        (ri + 0.0035, h),
        (ri, h),
    ];
    Ok(Built {
        mesh: revolve(&prof, segs(d / 2.0, p.tol()), true),
        connectors: vec![conn("seat", V3::ZERO, V3::Z, V3::X)],
        hints: hints(&[("d", d), ("h", h)]),
        material: "steel",
        look: steel(),
    })
}

fn g_ring(p: &P) -> Result<Built, AsmError> {
    let (od, a, h) = (p.get("od"), p.get("radial"), p.get("h"));
    let ro = od / 2.0;
    let e = h * 0.12;
    let prof = [
        (ro - a, -h / 2.0),
        (ro - e, -h / 2.0),
        (ro, -h / 2.0 + e),
        (ro, h / 2.0 - e),
        (ro - e, h / 2.0),
        (ro - a, h / 2.0),
    ];
    Ok(Built {
        mesh: revolve(&prof, segs(ro, p.tol()), true),
        connectors: vec![conn("axis", V3::ZERO, V3::Z, V3::X)],
        hints: hints(&[("od", od)]),
        material: "cast_iron",
        look: dark_steel(),
    })
}

fn g_pan(p: &P) -> Result<Built, AsmError> {
    let cyl = cyl_count(p)?;
    let (pitch, depth, h, front) = (
        p.get("pitch"),
        p.get("depth"),
        p.get("height"),
        p.get("front"),
    );
    let ms = mains(cyl, pitch);
    let (x0, x1) = (ms[0] - front, ms[cyl] + front);
    let t = 0.003;
    let f = 0.02; // bottom fillet run
    let prof = [
        [0.0, -h],
        [depth - f, -h],
        [depth, -h + f],
        [depth, -0.006],
        [depth + 0.021, -0.006],
        [depth + 0.021, 0.0],
        [depth - t, 0.0],
        [depth - t, -h + f],
        [depth - f, -h + t],
        [0.0, -h + t],
    ];
    let mut m = extrude_x(&prof, &[], x0 + t, x1 - t, 0.0);
    for (xa, xb) in [(x0, x0 + t), (x1 - t, x1)] {
        let ep = [
            [0.0, -h],
            [depth - f, -h],
            [depth, -h + f],
            [depth, -0.006],
            [depth + 0.021, -0.006],
            [depth + 0.021, 0.0],
            [0.0, 0.0],
        ];
        m.append(&extrude_x(&ep, &[], xa, xb, 0.0), &Pose::IDENTITY);
    }
    Ok(Built {
        mesh: m,
        connectors: vec![
            conn("rail", V3::ZERO, V3::Z, V3::X),
            conn("bottom", V3::new(0.0, 0.0, -h), V3::Z, V3::X),
        ],
        hints: hints(&[("height", h)]),
        material: "aluminium",
        look: painted([0.12, 0.12, 0.13]),
    })
}

fn g_cap(p: &P) -> Result<Built, AsmError> {
    let (md, w) = (p.get("main_d"), p.get("w"));
    let tol = p.tol();
    let rj = md / 2.0 + 0.00004;
    let ro = rj + 0.016;
    let mut prof = vec![[0.0, -ro], [ro, -ro], [ro, 0.0]];
    prof.extend(arc(
        [0.0, 0.0],
        rj,
        0.0,
        -PI / 2.0,
        (segs(ro, tol) / 4).max(10),
    ));
    prof.pop();
    Ok(Built {
        mesh: extrude_x(&prof, &[], -w / 2.0, w / 2.0, 0.0012),
        connectors: vec![
            conn("seat", V3::ZERO, V3::X, V3::Z),
            conn("bolt", V3::new(0.0, (rj + ro) / 2.0, -ro), -V3::Z, V3::X),
        ],
        hints: hints(&[("ro", ro)]),
        material: "cast_iron",
        look: cast_iron(),
    })
}

fn g_saddle(p: &P) -> Result<Built, AsmError> {
    let (jd, w, h, depth) = (p.get("journal_d"), p.get("w"), p.get("h"), p.get("depth"));
    let tol = p.tol();
    let rj = jd / 2.0 + 0.00004;
    let mut prof = vec![
        [0.0, -h / 2.0],
        [depth, -h / 2.0],
        [depth, h / 2.0],
        [0.0, h / 2.0],
    ];
    prof.extend(arc(
        [0.0, 0.0],
        rj,
        PI / 2.0,
        -PI / 2.0,
        (segs(rj, tol) / 2).max(12),
    ));
    prof.pop();
    prof.remove(4);
    Ok(Built {
        mesh: extrude_x(&prof, &[], -w / 2.0, w / 2.0, 0.001),
        connectors: vec![
            conn("seat", V3::ZERO, V3::X, V3::Z),
            conn("bolt", V3::new(0.0, depth * 0.6, h / 2.0), V3::Z, V3::X),
        ],
        hints: hints(&[]),
        material: "aluminium",
        look: alu(),
    })
}

fn g_flywheel(p: &P) -> Result<Built, AsmError> {
    let (r, t, z) = (p.get("r"), p.get("t"), p.get("teeth").round());
    let tol = p.tol();
    let module = 2.0 * (r - 0.002) / (z + 2.0);
    let outline = super::parts::gear_outline(module, z, 20f64.to_radians(), false, tol * 4.0);
    let rin = module * z / 2.0 - 1.25 * module - 0.004;
    let mut m = extrude(
        &outline,
        &[circle([0.0, 0.0], rin, segs(rin, tol), 0.0)],
        0.0,
        t * 0.55,
        module * 0.1,
        1,
        Caps::Star,
    );
    let prof = [
        (0.012, 0.0),
        (rin + 0.0002, 0.0),
        (rin + 0.0002, t),
        (rin * 0.8, t),
        (rin * 0.75, t * 0.6),
        (0.05, t * 0.6),
        (0.045, t),
        (0.012, t),
    ];
    m.append(&revolve(&prof, segs(rin, tol), true), &Pose::IDENTITY);
    for k in 0..6 {
        let a = TAU * k as f64 / 6.0;
        let b = revolve(
            &[(0.0, 0.0), (0.0055, 0.0), (0.0055, 0.006), (0.0, 0.006)],
            6,
            false,
        );
        m.append(
            &b,
            &Pose::from_translation(V3::new(0.032 * a.cos(), 0.032 * a.sin(), t - 0.0002)),
        );
    }
    Ok(Built {
        mesh: m,
        connectors: vec![conn("bore", V3::ZERO, V3::Z, V3::X)],
        hints: hints(&[("r", r), ("teeth", z)]),
        material: "steel",
        look: dark_steel(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn engine_parts_are_closed_solids() {
        let req: &[(&str, &[(&str, f64)])] = &[
            (
                "block_i",
                &[("bore", 0.08), ("pitch", 0.092), ("deck", 0.2139)],
            ),
            ("head_i", &[("bore", 0.08), ("pitch", 0.092)]),
            ("crankshaft_i", &[("r", 0.043), ("pitch", 0.092)]),
            ("con_rod", &[("l", 0.14)]),
            ("camshaft_i", &[("pitch", 0.092)]),
            ("bucket", &[]),
            ("retainer", &[]),
            ("piston_ring", &[("od", 0.08)]),
            ("oil_pan_i", &[("pitch", 0.092), ("height", 0.08)]),
            ("main_cap", &[]),
            ("cam_saddle", &[]),
            ("flywheel", &[]),
        ];
        for (g, ps) in req {
            let part = super::super::parts::std_part(g, g, ps).expect(g);
            let m = MeshB::from_data(&part.mesh);
            assert!(m.volume() > 0.0, "{g}: volume {}", m.volume());
            let mut e = std::collections::BTreeMap::<(u32, u32), i32>::new();
            for t in &m.t {
                for i in 0..3 {
                    let (a, b) = (t[i], t[(i + 1) % 3]);
                    *e.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
                }
            }
            let open = e.values().filter(|&&v| v != 0).count();
            assert_eq!(open, 0, "{g}: {open} unpaired edges");
        }
        assert!(lobe_min_curvature_radius(0.019, 0.0075, 130f64.to_radians()) > 0.0);
    }
}
