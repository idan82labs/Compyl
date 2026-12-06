//! Standard parts: parametric generators that return a mesh, named connectors, relation
//! hints and a material, so "M8×30 hex bolt" or "spur gear m2 z30" is a few tokens.
//!
//! All lengths are metres, angles radians (gear pressure angle in degrees). Every generator
//! takes `tol` (chordal tolerance): the same call gives a few hundred triangles at 2 mm and
//! hundreds of thousands at 0.005 mm. Edges are rounded or chamfered by default.
//! Dimension tables are ISO nominal values (ISO 4014/4017 hex bolts, ISO 4032 nuts,
//! ISO 7089 washers, ISO 15 deep-groove bearings 62xx, ISO 606 roller chain).

use std::collections::BTreeMap;
use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use super::mesh::{self, circle, extrude, revolve, segs, tube, Caps, MeshB};
use super::{AsmError, Connector, Look, Part, PartSource};
use crate::math::{Pose, Quat, V3};

/// What a generator returns.
pub struct Built {
    pub mesh: MeshB,
    pub connectors: Vec<Connector>,
    pub hints: BTreeMap<String, f64>,
    pub material: &'static str,
    pub look: Look,
}

/// A standard-part generator: name, parameters (name, default, meaning), builder.
pub struct Gen {
    pub name: &'static str,
    pub about: &'static str,
    /// (name, default, meaning). A default of NaN means required.
    pub params: &'static [(&'static str, f64, &'static str)],
    pub build: fn(&P) -> Result<Built, AsmError>,
}

/// Parameter access for builders.
pub struct P<'a> {
    pub gen: &'a Gen,
    pub src: &'a PartSource,
}

impl P<'_> {
    pub fn get(&self, k: &str) -> f64 {
        if let Some(v) = self.src.params.get(k) {
            return *v;
        }
        self.gen
            .params
            .iter()
            .find(|p| p.0 == k)
            .map_or(f64::NAN, |p| p.1)
    }
    /// Parameter, or `dflt` when the stored value is 0 (meaning "derive it").
    pub fn or(&self, k: &str, dflt: f64) -> f64 {
        let v = self.get(k);
        if v > 0.0 {
            v
        } else {
            dflt
        }
    }
    pub fn list(&self, k: &str) -> Option<&Vec<f64>> {
        self.src.lists.get(k)
    }
    pub fn tol(&self) -> f64 {
        let t = self.get("tol");
        if t.is_finite() && t > 0.0 {
            t
        } else {
            1e-4
        }
    }
}

pub fn steel() -> Look {
    Look {
        color: [0.56, 0.57, 0.58],
        metallic: 1.0,
        roughness: 0.32,
    }
}
pub fn dark_steel() -> Look {
    Look {
        color: [0.16, 0.16, 0.17],
        metallic: 1.0,
        roughness: 0.42,
    }
}
pub fn alu() -> Look {
    Look {
        color: [0.80, 0.80, 0.81],
        metallic: 1.0,
        roughness: 0.38,
    }
}
pub fn cast_iron() -> Look {
    Look {
        color: [0.30, 0.30, 0.31],
        metallic: 1.0,
        roughness: 0.62,
    }
}
pub fn painted(c: [f64; 3]) -> Look {
    Look {
        color: c,
        metallic: 0.0,
        roughness: 0.45,
    }
}

pub fn conn(name: &str, o: V3, axis: V3, refd: V3) -> Connector {
    Connector::new(name, o, axis, refd)
}

pub fn hints(kv: &[(&str, f64)]) -> BTreeMap<String, f64> {
    kv.iter().map(|(k, v)| (k.to_string(), *v)).collect()
}

/// The generator table (engine-specific generators are in [`super::engine`]).
pub const GENERATORS: &[Gen] = &[
    Gen {
        name: "link",
        about: "flat bar with round ends; connectors a (0,0,0), b (l,0,0), mid; axis z",
        params: &[("l", f64::NAN, "centre distance"), ("w", 0.0, "width (0: l/8)"), ("t", 0.0, "thickness (0: w/2)"), ("tol", 1e-4, "chordal tolerance")],
        build: g_link,
    },
    Gen {
        name: "plate",
        about: "rounded box centred at the origin; connectors origin, top, bottom",
        params: &[("x", f64::NAN, ""), ("y", f64::NAN, ""), ("z", f64::NAN, ""), ("round", 0.0, "edge radius"), ("tol", 1e-4, "")],
        build: g_plate,
    },
    Gen {
        name: "disc",
        about: "cylinder along z centred at the origin; connectors axis, rim (r,0,0)",
        params: &[("r", f64::NAN, "radius"), ("t", f64::NAN, "thickness"), ("tol", 1e-4, "")],
        build: g_disc,
    },
    Gen {
        name: "pin",
        about: "cylindrical pin along z centred at the origin; connector axis",
        params: &[("d", f64::NAN, ""), ("l", f64::NAN, ""), ("tol", 1e-4, "")],
        build: g_pin,
    },
    Gen {
        name: "hex_bolt",
        about: "ISO 4017 hex bolt M<d>×<l>; seat (bearing face, axis out of the head), tip",
        params: &[("d", f64::NAN, "nominal diameter"), ("l", f64::NAN, "length under head"), ("tol", 1e-4, "")],
        build: g_bolt,
    },
    Gen {
        name: "hex_nut",
        about: "ISO 4032 hex nut M<d>; seat (bearing face), top",
        params: &[("d", f64::NAN, ""), ("tol", 1e-4, "")],
        build: g_nut,
    },
    Gen {
        name: "washer",
        about: "ISO 7089 plain washer for M<d>; seat (bottom), top",
        params: &[("d", f64::NAN, ""), ("tol", 1e-4, "")],
        build: g_washer,
    },
    Gen {
        name: "spur_gear",
        about: "involute spur gear (or ring gear); bore (axis z, mid-face), face; hints teeth, module, pitch_radius",
        params: &[("module", f64::NAN, ""), ("teeth", f64::NAN, ""), ("width", 0.0, "face width (0: 8·m)"), ("bore", 0.0, "bore diameter (0: 4·m)"), ("pressure_angle", 20.0, "degrees"), ("internal", 0.0, "1: ring gear"), ("rim", 0.0, "ring rim (0: 3·m)"), ("tol", 5e-5, "")],
        build: g_gear,
    },
    Gen {
        name: "sprocket",
        about: "ISO 606 roller-chain sprocket; bore (axis z); hints teeth, pitch, pitch_radius",
        params: &[("teeth", f64::NAN, ""), ("pitch", 0.009525, "chain pitch"), ("roller", 0.00635, "roller diameter"), ("width", 0.0053, "tooth width"), ("bore", 0.0, "bore (0: solid)"), ("hub", 0.0, "hub diameter"), ("hub_len", 0.0, "hub length (+z)"), ("clock", 0.0, "tooth phase (rad), set by the chain"), ("tol", 5e-5, "")],
        build: g_sprocket,
    },
    Gen {
        name: "chain_link",
        about: "ISO 606 roller-chain link (inner: plates+rollers; outer=1: plates+pins); a (0,0,0), b (pitch,0,0), axis z",
        params: &[("pitch", 0.009525, ""), ("roller", 0.00635, ""), ("inner_width", 0.00572, ""), ("plate_h", 0.0082, ""), ("plate_t", 0.0013, ""), ("pin", 0.00328, ""), ("outer", 0.0, "1: outer link"), ("tol", 5e-5, "")],
        build: g_chain_link,
    },
    Gen {
        name: "ball_bearing",
        about: "ISO 15 deep-groove ball bearing 62xx (rings and balls); bore (axis z)",
        params: &[("d", f64::NAN, "bore"), ("D", 0.0, "outside diameter (0: table)"), ("B", 0.0, "width"), ("tol", 5e-5, "")],
        build: g_bearing,
    },
    Gen {
        name: "spring",
        about: "compression spring along z with closed ground ends; seat (bottom), top; deforms between its seats",
        params: &[("wire", f64::NAN, "wire diameter"), ("d", f64::NAN, "mean coil diameter"), ("free", f64::NAN, "free length"), ("coils", 6.0, "active coils"), ("tol", 5e-5, "")],
        build: g_spring,
    },
    Gen {
        name: "shaft",
        about: "stepped shaft along z from 0: steps=[d1,l1,d2,l2,…], key=<step index> for a keyway; axis, end",
        params: &[("key", -1.0, "keyed step index (-1: none)"), ("tol", 5e-5, "")],
        build: g_shaft,
    },
    Gen {
        name: "piston",
        about: "piston with ring grooves, pin bosses and wrist pin; pin (axis x, at origin), axis (z), crown",
        params: &[("bore", f64::NAN, "cylinder bore"), ("pin", 0.0, "pin diameter (0: 0.25·bore)"), ("height", 0.0, "compression height (0: 0.38·bore)"), ("skirt", 0.0, "skirt below the pin axis (0: 0.3·bore)"), ("rings", 3.0, ""), ("clearance", 4e-5, "radial clearance"), ("relief", 0.0, "valve relief depth"), ("relief_x", 0.0, "relief centres at ±x"), ("relief_d", 0.0, "relief diameter"), ("tol", 5e-5, "")],
        build: g_piston,
    },
    Gen {
        name: "valve",
        about: "poppet valve along z, head at z=0; tip (top, axis down), keeper (retainer seat, 10 mm below the tip), seat, axis",
        params: &[("head", f64::NAN, "head diameter"), ("stem", 0.006, "stem diameter"), ("length", 0.1, ""), ("tol", 5e-5, "")],
        build: g_valve,
    },
];

pub fn generator(name: &str) -> Option<&'static Gen> {
    GENERATORS
        .iter()
        .find(|g| g.name == name)
        .or_else(|| super::engine::generator(name))
}

/// Every generator name (standard and engine).
pub fn all_names() -> Vec<&'static str> {
    GENERATORS
        .iter()
        .chain(super::engine::GENERATORS.iter())
        .map(|g| g.name)
        .collect()
}

/// Builds a part from its source.
pub fn make_part(name: &str, src: PartSource) -> Result<Part, AsmError> {
    let Some(g) = generator(&src.generator) else {
        return Err(AsmError::new(
            "UNKNOWN_GENERATOR",
            format!("no standard part '{}'", src.generator),
            format!("use one of: {}", all_names().join(", ")),
        ));
    };
    for (k, v) in &src.params {
        if !g.params.iter().any(|p| p.0 == k) {
            return Err(AsmError::new(
                "UNKNOWN_PARAM",
                format!("{} has no parameter '{k}'", g.name),
                format!(
                    "parameters of {}: {}",
                    g.name,
                    g.params.iter().map(|p| p.0).collect::<Vec<_>>().join(", ")
                ),
            ));
        }
        if !v.is_finite() {
            return Err(AsmError::new(
                "BAD_PARAM",
                format!("{}.{k} is not a number", g.name),
                "give a finite value",
            ));
        }
    }
    for p in g.params {
        if p.1.is_nan() && !src.params.contains_key(p.0) {
            return Err(AsmError::new(
                "MISSING_PARAM",
                format!("{} needs '{}' ({})", g.name, p.0, p.2),
                format!("add {}=<value>", p.0),
            ));
        }
    }
    let b = (g.build)(&P { gen: g, src: &src })?;
    let mut data = b.mesh.into_data();
    super::mesh::separate_shells(&mut data);
    Ok(Part {
        name: name.to_string(),
        mesh_hash: super::mesh_hash(&data),
        mesh: Arc::new(data),
        source: src,
        material: b.material.to_string(),
        finish: None,
        look: b.look,
        connectors: b.connectors,
        hints: b.hints,
    })
}

/// A part from a generator name and `(key, value)` pairs.
pub fn std_part(name: &str, generator: &str, params: &[(&str, f64)]) -> Result<Part, AsmError> {
    std_part_l(name, generator, params, &[])
}

/// As [`std_part`], with list parameters.
pub fn std_part_l(
    name: &str,
    generator: &str,
    params: &[(&str, f64)],
    lists: &[(&str, Vec<f64>)],
) -> Result<Part, AsmError> {
    make_part(
        name,
        PartSource {
            generator: generator.to_string(),
            params: params.iter().map(|(k, v)| (k.to_string(), *v)).collect(),
            lists: lists
                .iter()
                .map(|(k, v)| (k.to_string(), v.clone()))
                .collect(),
        },
    )
}

// ---------------------------------------------------------------------------------------
// Generic shapes
// ---------------------------------------------------------------------------------------

fn g_link(p: &P) -> Result<Built, AsmError> {
    let l = p.get("l");
    let w = p.or("w", l / 8.0);
    let t = p.or("t", w / 2.0);
    let n = segs(w / 2.0, p.tol()).max(16);
    let mut outline = Vec::new();
    for k in 0..=n / 2 {
        let a = -PI / 2.0 + PI * k as f64 / (n / 2) as f64;
        outline.push([l + w / 2.0 * a.cos(), w / 2.0 * a.sin()]);
    }
    for k in 0..=n / 2 {
        let a = PI / 2.0 + PI * k as f64 / (n / 2) as f64;
        outline.push([w / 2.0 * a.cos(), w / 2.0 * a.sin()]);
    }
    let r = (t * 0.15).min(0.001);
    Ok(Built {
        mesh: extrude(&outline, &[], -t / 2.0, t / 2.0, r, 2, Caps::General),
        connectors: vec![
            conn("a", V3::ZERO, V3::Z, V3::X),
            conn("b", V3::new(l, 0.0, 0.0), V3::Z, V3::X),
            conn("mid", V3::new(l / 2.0, 0.0, 0.0), V3::Z, V3::X),
        ],
        hints: hints(&[("length", l)]),
        material: "steel",
        look: painted([0.55, 0.12, 0.08]),
    })
}

fn g_plate(p: &P) -> Result<Built, AsmError> {
    let (x, y, z) = (p.get("x"), p.get("y"), p.get("z"));
    Ok(Built {
        mesh: mesh::rbox(V3::ZERO, V3::new(x, y, z), p.get("round"), p.tol()),
        connectors: vec![
            conn("origin", V3::ZERO, V3::Z, V3::X),
            conn("top", V3::new(0.0, 0.0, z / 2.0), V3::Z, V3::X),
            conn("bottom", V3::new(0.0, 0.0, -z / 2.0), -V3::Z, V3::X),
        ],
        hints: BTreeMap::new(),
        material: "steel",
        look: dark_steel(),
    })
}

fn rounded_cyl(r: f64, z0: f64, z1: f64, e: f64, n: usize) -> MeshB {
    revolve(
        &[
            (0.0, z0),
            (r - e, z0),
            (r, z0 + e),
            (r, z1 - e),
            (r - e, z1),
            (0.0, z1),
        ],
        n,
        false,
    )
}

fn g_disc(p: &P) -> Result<Built, AsmError> {
    let (r, t) = (p.get("r"), p.get("t"));
    let e = (t * 0.1).min(r * 0.05);
    Ok(Built {
        mesh: rounded_cyl(r, -t / 2.0, t / 2.0, e, segs(r, p.tol())),
        connectors: vec![
            conn("axis", V3::ZERO, V3::Z, V3::X),
            conn("rim", V3::new(r, 0.0, 0.0), V3::Z, V3::X),
        ],
        hints: hints(&[("radius", r)]),
        material: "steel",
        look: steel(),
    })
}

fn g_pin(p: &P) -> Result<Built, AsmError> {
    let (d, l) = (p.get("d"), p.get("l"));
    let r = d / 2.0;
    Ok(Built {
        mesh: rounded_cyl(r, -l / 2.0, l / 2.0, r * 0.1, segs(r, p.tol())),
        connectors: vec![conn("axis", V3::ZERO, V3::Z, V3::X)],
        hints: hints(&[("diameter", d)]),
        material: "steel",
        look: steel(),
    })
}

// ---------------------------------------------------------------------------------------
// Fasteners (ISO nominal dimensions)
// ---------------------------------------------------------------------------------------

/// (d, pitch, s across flats, k head height, m nut height, washer d2, washer h), mm.
const METRIC: &[(f64, f64, f64, f64, f64, f64, f64)] = &[
    (3.0, 0.5, 5.5, 2.0, 2.4, 7.0, 0.5),
    (4.0, 0.7, 7.0, 2.8, 3.2, 9.0, 0.8),
    (5.0, 0.8, 8.0, 3.5, 4.7, 10.0, 1.0),
    (6.0, 1.0, 10.0, 4.0, 5.2, 12.0, 1.6),
    (8.0, 1.25, 13.0, 5.3, 6.8, 16.0, 1.6),
    (10.0, 1.5, 16.0, 6.4, 8.4, 20.0, 2.0),
    (12.0, 1.75, 18.0, 7.5, 10.8, 24.0, 2.5),
    (16.0, 2.0, 24.0, 10.0, 14.8, 30.0, 3.0),
    (20.0, 2.5, 30.0, 12.5, 18.0, 37.0, 3.0),
    (24.0, 3.0, 36.0, 15.0, 21.5, 44.0, 4.0),
];

/// ISO metric row for nominal diameter `d` (m): (d, pitch, s, k, m, d2, h) in metres.
pub fn metric(d: f64) -> Result<[f64; 7], AsmError> {
    let mm = d * 1000.0;
    METRIC
        .iter()
        .find(|r| (r.0 - mm).abs() < 0.01)
        .map(|r| [r.0, r.1, r.2, r.3, r.4, r.5, r.6].map(|x| x / 1e3))
        .ok_or_else(|| {
            AsmError::new(
                "NO_SIZE",
                format!("no ISO metric size M{mm}"),
                "use M3, M4, M5, M6, M8, M10, M12, M16, M20 or M24",
            )
        })
}

/// Hexagon prism (across flats `s`, z from 0 to h) with chamfered ends and an optional hole.
fn hex_prism(s: f64, h: f64, hole: f64, tol: f64) -> MeshB {
    let e = s / (PI / 6.0).cos();
    let corners: Vec<(f64, f64)> = (0..6)
        .map(|k| {
            let a = PI / 6.0 + TAU * k as f64 / 6.0;
            (e / 2.0 * a.cos(), e / 2.0 * a.sin())
        })
        .collect();
    let outline: Vec<[f64; 2]> = mesh::fillet_path(&corners, &[s * 0.05; 6], 3, true)
        .into_iter()
        .map(|p| [p.0, p.1])
        .collect();
    let ch = ((e - s) / 2.0 * 0.8).min(h * 0.2);
    if hole > 0.0 {
        let holes = vec![circle([0.0, 0.0], hole / 2.0, segs(hole / 2.0, tol), 0.0)];
        extrude(&outline, &holes, 0.0, h, ch, 2, Caps::Star)
    } else {
        extrude(&outline, &[], 0.0, h, ch, 2, Caps::General)
    }
}

fn g_bolt(p: &P) -> Result<Built, AsmError> {
    let d = p.get("d");
    let l = p.get("l");
    let [_, pitch, s, k, _, _, _] = metric(d)?;
    let tol = p.tol();
    let mut m = hex_prism(s, k, 0.0, tol);
    let r = d / 2.0;
    let thread_len = (2.0 * d + 0.006).min(l * 0.8);
    let mut prof = vec![(0.0, -l), (r * 0.8, -l), (r, -l + r * 0.2)];
    let n_threads = ((thread_len - r * 0.2) / pitch).floor().max(0.0) as usize;
    for i in 0..n_threads.min(80) {
        let z = -l + r * 0.2 + i as f64 * pitch;
        prof.push((r, z + pitch * 0.15));
        prof.push((r - pitch * 0.3, z + pitch * 0.5));
        prof.push((r, z + pitch * 0.85));
    }
    prof.push((r, -0.0004));
    prof.push((r + 0.0003, -0.0001));
    prof.push((r + 0.0003, 0.0));
    prof.push((0.0, 0.0));
    let shank = revolve(&prof, segs(r, tol), false);
    m.append(&shank, &Pose::IDENTITY);
    Ok(Built {
        mesh: m,
        connectors: vec![
            conn("seat", V3::ZERO, V3::Z, V3::X),
            conn("tip", V3::new(0.0, 0.0, -l), -V3::Z, V3::X),
        ],
        hints: hints(&[("d", d), ("l", l), ("head", k), ("across_flats", s)]),
        material: "steel",
        look: dark_steel(),
    })
}

fn g_nut(p: &P) -> Result<Built, AsmError> {
    let d = p.get("d");
    let [_, _, s, _, mh, _, _] = metric(d)?;
    Ok(Built {
        mesh: hex_prism(s, mh, d * 1.02, p.tol()),
        connectors: vec![
            conn("seat", V3::ZERO, -V3::Z, V3::X),
            conn("top", V3::new(0.0, 0.0, mh), V3::Z, V3::X),
        ],
        hints: hints(&[("d", d), ("height", mh)]),
        material: "steel",
        look: dark_steel(),
    })
}

fn g_washer(p: &P) -> Result<Built, AsmError> {
    let d = p.get("d");
    let [_, _, _, _, _, d2, h] = metric(d)?;
    let d1 = d * 1.08;
    let e = h * 0.15;
    let prof = [
        (d1 / 2.0, 0.0),
        (d2 / 2.0 - e, 0.0),
        (d2 / 2.0, e),
        (d2 / 2.0, h - e),
        (d2 / 2.0 - e, h),
        (d1 / 2.0, h),
    ];
    Ok(Built {
        mesh: revolve(&prof, segs(d2 / 2.0, p.tol()), true),
        connectors: vec![
            conn("seat", V3::ZERO, -V3::Z, V3::X),
            conn("top", V3::new(0.0, 0.0, h), V3::Z, V3::X),
        ],
        hints: hints(&[("d", d), ("thickness", h)]),
        material: "steel",
        look: steel(),
    })
}

// ---------------------------------------------------------------------------------------
// Gears, sprockets, chain
// ---------------------------------------------------------------------------------------

/// Outline of an involute gear (external or internal), tooth 0 centred on +x (for a ring
/// gear, a tooth *space* is centred on +x so an external gear's tooth fits there).
pub fn gear_outline(module: f64, z: f64, alpha: f64, internal: bool, tol: f64) -> Vec<[f64; 2]> {
    let rp = module * z / 2.0;
    let rb = rp * alpha.cos();
    let inv = |a: f64| a.tan() - a;
    let half_pitch = PI / z;
    let inv_p = inv(alpha);
    let (r_root, r_tip) = if internal {
        (rp + 1.25 * module, rp - module)
    } else {
        ((rp - 1.25 * module).max(module * 0.5), rp + module)
    };
    let nf = (((r_root - r_tip).abs() / tol.max(1e-7)) as usize).clamp(6, 40);
    // half angular width of the solid at radius r (about the solid's centre line)
    let half_solid = |r: f64| -> f64 {
        let rr = r.max(rb);
        let a = (rb / rr).clamp(-1.0, 1.0).acos();
        let tooth_half = half_pitch / 2.0 * 0.985 - (inv(a) - inv_p);
        if internal {
            // ring: solid is the gap of the mating external profile, centred at half_pitch
            half_pitch - (half_pitch / 2.0 * 1.015 - (inv(a) - inv_p))
        } else {
            tooth_half
        }
    };
    let centre = if internal { half_pitch } else { 0.0 };
    let mut one = Vec::new();
    // lower flank root → tip, then upper flank tip → root
    for i in 0..=nf {
        let r = r_root + (r_tip - r_root) * i as f64 / nf as f64;
        let h = half_solid(r).max(0.0);
        one.push((r, centre - h));
    }
    for i in (0..=nf).rev() {
        let r = r_root + (r_tip - r_root) * i as f64 / nf as f64;
        let h = half_solid(r).max(0.0);
        one.push((r, centre + h));
    }
    let zi = z.round() as usize;
    let mut out = Vec::with_capacity(one.len() * zi);
    for k in 0..zi {
        let a0 = TAU * k as f64 / z;
        for &(r, a) in &one {
            out.push([r * (a + a0).cos(), r * (a + a0).sin()]);
        }
    }
    out
}

fn g_gear(p: &P) -> Result<Built, AsmError> {
    let module = p.get("module");
    let z = p.get("teeth").round();
    if z < 6.0 {
        return Err(AsmError::new(
            "BAD_PARAM",
            "a gear needs at least 6 teeth",
            "teeth=6 or more",
        ));
    }
    let width = p.or("width", 8.0 * module);
    let internal = p.get("internal") > 0.5;
    let alpha = p.get("pressure_angle").to_radians();
    let tol = p.tol();
    let rp = module * z / 2.0;
    let outline = gear_outline(module, z, alpha, internal, tol);
    let m = if internal {
        let rim = p.or("rim", 3.0 * module);
        let ro = rp + 1.25 * module + rim;
        let outer = circle([0.0, 0.0], ro, segs(ro, tol), 0.0);
        extrude(
            &outer,
            &[outline],
            -width / 2.0,
            width / 2.0,
            module * 0.1,
            1,
            Caps::Star,
        )
    } else {
        let bore = p.or("bore", 4.0 * module);
        let hole = circle([0.0, 0.0], bore / 2.0, segs(bore / 2.0, tol), 0.0);
        extrude(
            &outline,
            &[hole],
            -width / 2.0,
            width / 2.0,
            module * 0.1,
            1,
            Caps::Star,
        )
    };
    Ok(Built {
        mesh: m,
        connectors: vec![
            conn("bore", V3::ZERO, V3::Z, V3::X),
            conn("face", V3::new(0.0, 0.0, width / 2.0), V3::Z, V3::X),
        ],
        hints: hints(&[
            ("teeth", z),
            ("module", module),
            ("pitch_radius", rp),
            ("internal", if internal { 1.0 } else { 0.0 }),
            ("width", width),
        ]),
        material: "steel",
        look: steel(),
    })
}

/// Seating radius of an ISO 606 tooth gap for roller diameter d1 (m).
pub fn seat_r(d1: f64) -> f64 {
    0.505 * d1 + 0.069 * (d1 * 1000.0).cbrt() / 1000.0
}

/// Radius at which a sprocket's roller seats lie: the arc-pitch circle, where the arc per
/// tooth equals the chain pitch, so rollers carried along the path sit in the gaps exactly
/// (see `members::chain_path`).
pub fn sprocket_arc_radius(pitch: f64, z: f64) -> f64 {
    pitch * z / TAU
}

fn g_sprocket(p: &P) -> Result<Built, AsmError> {
    let z = p.get("teeth").round();
    let pitch = p.get("pitch");
    let d1 = p.get("roller");
    let width = p.get("width");
    let tol = p.tol();
    let rpc = sprocket_arc_radius(pitch, z);
    let ri = seat_r(d1);
    let ra = rpc + 0.5 * d1;
    let n_seat = (segs(ri, tol) / 2).max(10);
    let mut out: Vec<[f64; 2]> = Vec::new();
    let step = TAU / z;
    let clock = p.get("clock");
    for k in 0..z as usize {
        let a = step * k as f64 + clock;
        let c = [rpc * a.cos(), rpc * a.sin()];
        // seat arc (centred on the roller seat) between the two flanks; each straight flank
        // meets the arc on its tangent through the tip corner, so no flank comes closer to
        // the seat centre than the seat radius (a roller in the seat never touches a flank).
        // The tip is narrow enough that its corners lie outside the seat circle.
        let tip_w = 0.12 * step;
        let (tl, tr) = (a - step / 2.0 + tip_w, a + step / 2.0 - tip_w);
        let rt = ra - 0.25 * d1;
        // tangent point for the corner at polar angle `u`: the outline runs clockwise about
        // the seat centre, so the flank arrives at (or leaves from) the arc along the
        // clockwise tangent there
        let tangent = |u: f64, arrive: bool| -> f64 {
            let t = [rt * u.cos(), rt * u.sin()];
            let d = [t[0] - c[0], t[1] - c[1]];
            let th = d[1].atan2(d[0]);
            let be = (ri / d[0].hypot(d[1])).min(1.0).acos();
            for x in [th + be, th - be] {
                let q = [c[0] + ri * x.cos(), c[1] + ri * x.sin()];
                let v = if arrive {
                    [q[0] - t[0], q[1] - t[1]]
                } else {
                    [t[0] - q[0], t[1] - q[1]]
                };
                if v[0] * x.sin() - v[1] * x.cos() > 0.0 {
                    return x;
                }
            }
            th
        };
        let (mut u0, u1) = (tangent(tl, true), tangent(tr, false));
        while u0 < u1 {
            u0 += TAU;
        }
        while u0 - u1 > TAU {
            u0 -= TAU;
        }
        for s in 0..=n_seat {
            let u = u0 + (u1 - u0) * s as f64 / n_seat as f64;
            out.push([c[0] + ri * u.cos(), c[1] + ri * u.sin()]);
        }
        // straight flank out to a rounded tip half-way to the next seat
        let am = a + step / 2.0;
        for s in 0..=6 {
            let u = am - tip_w + 2.0 * tip_w * s as f64 / 6.0;
            let rr = ra - 0.25 * d1 * ((u - am) / tip_w).powi(2);
            out.push([rr * u.cos(), rr * u.sin()]);
        }
    }
    let bore = p.get("bore");
    let hole_r = if bore > 0.0 {
        bore / 2.0
    } else {
        (rpc - ri) * 0.25
    };
    let hole = circle([0.0, 0.0], hole_r, segs(hole_r, tol), 0.0);
    let mut m = extrude(
        &out,
        &[hole],
        -width / 2.0,
        width / 2.0,
        d1 * 0.05,
        1,
        Caps::Star,
    );
    if bore <= 0.0 {
        m.append(
            &rounded_cyl(hole_r + 1e-5, -width / 2.0, width / 2.0, 0.0, 32),
            &Pose::IDENTITY,
        );
    }
    let hub = p.get("hub");
    if hub > 0.0 {
        let hl = p.get("hub_len");
        let e = hub * 0.03;
        let z0 = width / 2.0;
        let hm = if bore > 0.0 {
            revolve(
                &[
                    (bore / 2.0, z0),
                    (hub / 2.0, z0),
                    (hub / 2.0, z0 + hl - e),
                    (hub / 2.0 - e, z0 + hl),
                    (bore / 2.0, z0 + hl),
                ],
                segs(hub / 2.0, tol),
                true,
            )
        } else {
            rounded_cyl(hub / 2.0, z0, z0 + hl, e, segs(hub / 2.0, tol))
        };
        m.append(&hm, &Pose::IDENTITY);
    }
    Ok(Built {
        mesh: m,
        connectors: vec![conn("bore", V3::ZERO, V3::Z, V3::X)],
        hints: hints(&[
            ("teeth", z),
            ("pitch", pitch),
            ("pitch_radius", rpc),
            ("width", width),
        ]),
        material: "steel",
        look: steel(),
    })
}

fn g_chain_link(p: &P) -> Result<Built, AsmError> {
    let pitch = p.get("pitch");
    let d1 = p.get("roller");
    let b1 = p.get("inner_width");
    let h = p.get("plate_h");
    let t = p.get("plate_t");
    let dp = p.get("pin");
    let outer = p.get("outer") > 0.5;
    let tol = p.tol();
    let plate = |hole: f64| -> MeshB {
        let n = segs(h / 2.0, tol).max(16);
        let mut o = Vec::new();
        let waist = 0.78 * h / 2.0;
        for k in 0..=n / 2 {
            let a = -PI / 2.0 + PI * k as f64 / (n / 2) as f64;
            o.push([pitch + h / 2.0 * a.cos(), h / 2.0 * a.sin()]);
        }
        o.push([pitch / 2.0, waist]);
        for k in 0..=n / 2 {
            let a = PI / 2.0 + PI * k as f64 / (n / 2) as f64;
            o.push([h / 2.0 * a.cos(), h / 2.0 * a.sin()]);
        }
        o.push([pitch / 2.0, -waist]);
        let holes: Vec<Vec<[f64; 2]>> = if hole > 0.0 {
            vec![
                circle([0.0, 0.0], hole / 2.0, segs(hole / 2.0, tol).max(12), 0.0),
                circle([pitch, 0.0], hole / 2.0, segs(hole / 2.0, tol).max(12), 0.0),
            ]
        } else {
            vec![]
        };
        extrude(&o, &holes, 0.0, t, t * 0.2, 1, Caps::General)
    };
    let mut m = MeshB::new();
    let hole_d = dp * 1.06;
    if outer {
        let zo = b1 / 2.0 + t + 0.0001;
        let pl = plate(0.0);
        m.append(&pl, &Pose::from_translation(V3::new(0.0, 0.0, zo)));
        m.append(&pl, &Pose::from_translation(V3::new(0.0, 0.0, -zo - t)));
        for x in [0.0, pitch] {
            let r = dp / 2.0;
            let pin = revolve(
                &[
                    (0.0, -zo - 0.0002),
                    (r, -zo - 0.0002),
                    (r, zo + 0.0002),
                    (0.0, zo + 0.0002),
                ],
                segs(r, tol).max(12),
                false,
            );
            m.append(&pin, &Pose::from_translation(V3::new(x, 0.0, 0.0)));
        }
    } else {
        let pl = plate(hole_d);
        m.append(&pl, &Pose::from_translation(V3::new(0.0, 0.0, b1 / 2.0)));
        m.append(
            &pl,
            &Pose::from_translation(V3::new(0.0, 0.0, -b1 / 2.0 - t)),
        );
        for x in [0.0, pitch] {
            let ro = d1 / 2.0;
            let ri = hole_d / 2.0;
            let e = 0.00015;
            let zz = b1 / 2.0 - 0.00005;
            let roller = revolve(
                &[
                    (ri, -zz),
                    (ro - e, -zz),
                    (ro, -zz + e),
                    (ro, zz - e),
                    (ro - e, zz),
                    (ri, zz),
                ],
                segs(ro, tol).max(16),
                true,
            );
            m.append(&roller, &Pose::from_translation(V3::new(x, 0.0, 0.0)));
        }
    }
    Ok(Built {
        mesh: m,
        connectors: vec![
            conn("a", V3::ZERO, V3::Z, V3::X),
            conn("b", V3::new(pitch, 0.0, 0.0), V3::Z, V3::X),
        ],
        hints: hints(&[("pitch", pitch)]),
        material: "steel",
        look: if outer { steel() } else { dark_steel() },
    })
}

// ---------------------------------------------------------------------------------------
// Bearings, springs, shafts
// ---------------------------------------------------------------------------------------

/// ISO 15, 62xx series: (d, D, B) mm.
const BEARINGS_62: &[(f64, f64, f64)] = &[
    (10.0, 30.0, 9.0),
    (12.0, 32.0, 10.0),
    (15.0, 35.0, 11.0),
    (17.0, 40.0, 12.0),
    (20.0, 47.0, 14.0),
    (25.0, 52.0, 15.0),
    (30.0, 62.0, 16.0),
    (35.0, 72.0, 17.0),
    (40.0, 80.0, 18.0),
    (45.0, 85.0, 19.0),
    (50.0, 90.0, 20.0),
];

fn g_bearing(p: &P) -> Result<Built, AsmError> {
    let d = p.get("d");
    let (dd, bw) = if p.get("D") > 0.0 {
        (p.get("D"), p.or("B", (p.get("D") - d) * 0.35))
    } else {
        let r = BEARINGS_62
            .iter()
            .find(|r| (r.0 / 1000.0 - d).abs() < 1e-6)
            .ok_or_else(|| {
                AsmError::new(
                    "NO_SIZE",
                    format!("no 62xx bearing with bore {} mm", d * 1000.0),
                    "give D and B, or a bore of 10–50 mm in 5 mm steps",
                )
            })?;
        (r.1 / 1000.0, r.2 / 1000.0)
    };
    let tol = p.tol();
    let pitch_r = (d + dd) / 4.0;
    let ball = (dd - d) * 0.3;
    let gap = ball * 0.42;
    let e = bw * 0.05;
    let n = segs(dd / 2.0, tol);
    let inner = revolve(
        &[
            (d / 2.0, -bw / 2.0 + e),
            (d / 2.0 + e, -bw / 2.0),
            (pitch_r - gap, -bw / 2.0),
            (pitch_r - gap, bw / 2.0),
            (d / 2.0 + e, bw / 2.0),
            (d / 2.0, bw / 2.0 - e),
        ],
        n,
        true,
    );
    let outer = revolve(
        &[
            (pitch_r + gap, -bw / 2.0),
            (dd / 2.0 - e, -bw / 2.0),
            (dd / 2.0, -bw / 2.0 + e),
            (dd / 2.0, bw / 2.0 - e),
            (dd / 2.0 - e, bw / 2.0),
            (pitch_r + gap, bw / 2.0),
        ],
        n,
        true,
    );
    let mut m = MeshB::new();
    m.append(&inner, &Pose::IDENTITY);
    m.append(&outer, &Pose::IDENTITY);
    let nb = ((TAU * pitch_r) / (ball * 1.4)).floor() as usize;
    let br = ball / 2.0;
    let nseg = segs(br, tol).max(12);
    let prof: Vec<(f64, f64)> = (0..=nseg / 2)
        .map(|k| {
            let a = -PI / 2.0 + PI * k as f64 / (nseg / 2) as f64;
            (br * a.cos(), br * a.sin())
        })
        .collect();
    let sphere = revolve(&prof, nseg, false);
    for k in 0..nb {
        let a = TAU * k as f64 / nb as f64;
        m.append(
            &sphere,
            &Pose::from_translation(V3::new(pitch_r * a.cos(), pitch_r * a.sin(), 0.0)),
        );
    }
    Ok(Built {
        mesh: m,
        connectors: vec![
            conn("bore", V3::ZERO, V3::Z, V3::X),
            conn("od", V3::ZERO, V3::Z, V3::X),
        ],
        hints: hints(&[("d", d), ("D", dd), ("B", bw), ("balls", nb as f64)]),
        material: "steel",
        look: steel(),
    })
}

/// Centre line of a compression spring with closed, ground ends (a flat half turn at each
/// end, a one-turn transition, `coils` active turns), seat at z = 0, top at z = `free`.
pub fn spring_path(wire: f64, d: f64, free: f64, coils: f64, pts_per_turn: usize) -> Vec<V3> {
    let total = coils + 3.0;
    let pa = (free - wire) / (coils + 1.0);
    // F(u): rise in units of the active pitch
    let f = |u: f64| -> f64 {
        let rise = |x: f64| -> f64 {
            if x <= 0.5 {
                0.0
            } else if x <= 1.5 {
                let y = x - 0.5;
                y * y * y - y * y * y * y / 2.0
            } else {
                0.5 + (x - 1.5)
            }
        };
        let half = total / 2.0;
        if u <= half {
            rise(u)
        } else {
            (coils + 1.0) - rise(total - u)
        }
    };
    let n = (total * pts_per_turn as f64).ceil() as usize;
    let r = d / 2.0;
    (0..=n)
        .map(|i| {
            let u = total * i as f64 / n as f64;
            let a = TAU * u;
            V3::new(r * a.cos(), r * a.sin(), wire / 2.0 + pa * f(u))
        })
        .collect()
}

fn g_spring(p: &P) -> Result<Built, AsmError> {
    let wire = p.get("wire");
    let d = p.get("d");
    let free = p.get("free");
    let coils = p.get("coils");
    let tol = p.tol();
    let ppt = segs(d / 2.0, tol).clamp(16, 96);
    let path = spring_path(wire, d, free, coils, ppt);
    Ok(Built {
        mesh: tube(&path, wire / 2.0, segs(wire / 2.0, tol).clamp(8, 24), false),
        connectors: vec![
            conn("seat", V3::ZERO, V3::Z, V3::X),
            conn("top", V3::new(0.0, 0.0, free), V3::Z, V3::X),
        ],
        hints: hints(&[
            ("free", free),
            ("wire", wire),
            ("d", d),
            ("solid", (coils + 3.0) * wire),
        ]),
        material: "steel",
        look: painted([0.05, 0.05, 0.06]),
    })
}

fn g_shaft(p: &P) -> Result<Built, AsmError> {
    let steps = p.list("steps").cloned().unwrap_or_default();
    if steps.len() < 2 || steps.len() % 2 != 0 {
        return Err(AsmError::new(
            "BAD_PARAM",
            "shaft needs steps=[d1,l1,d2,l2,…]",
            "give diameter/length pairs",
        ));
    }
    let tol = p.tol();
    let key = p.get("key");
    let mut m = MeshB::new();
    let mut z = 0.0;
    let rmax = steps.iter().step_by(2).cloned().fold(0.0, f64::max) / 2.0;
    let nseg = segs(rmax, tol);
    for i in 0..steps.len() / 2 {
        let (d, l) = (steps[2 * i], steps[2 * i + 1]);
        let r = d / 2.0;
        let e = (r * 0.06).min(l * 0.2);
        if key >= 0.0 && (key as usize) == i {
            // keyway (DIN 6885 proportions): circle with a rectangular notch at +y
            let b = (d * 0.25).max(0.002);
            let t1 = b * 0.6;
            let a_k = (b / 2.0 / r).asin();
            let mut outline = Vec::new();
            for k in 0..=nseg {
                let a = PI / 2.0 + a_k + (TAU - 2.0 * a_k) * k as f64 / nseg as f64;
                outline.push([r * a.cos(), r * a.sin()]);
            }
            let yk = r * a_k.cos() - t1;
            outline.push([b / 2.0, yk]);
            outline.push([-b / 2.0, yk]);
            m.append(
                &extrude(&outline, &[], z, z + l, e * 0.5, 1, Caps::General),
                &Pose::IDENTITY,
            );
        } else {
            m.append(&rounded_cyl(r, z, z + l, e, nseg), &Pose::IDENTITY);
        }
        z += l;
    }
    Ok(Built {
        mesh: m,
        connectors: vec![
            conn("axis", V3::ZERO, V3::Z, V3::X),
            conn("end", V3::new(0.0, 0.0, z), V3::Z, V3::X),
        ],
        hints: hints(&[("length", z)]),
        material: "steel",
        look: steel(),
    })
}

// ---------------------------------------------------------------------------------------
// Pistons and valves
// ---------------------------------------------------------------------------------------

fn g_piston(p: &P) -> Result<Built, AsmError> {
    let bore = p.get("bore");
    let cl = p.get("clearance");
    let r = bore / 2.0 - cl;
    let pin = p.or("pin", 0.25 * bore);
    let top = p.or("height", 0.38 * bore);
    let skirt = p.or("skirt", 0.3 * bore);
    let rings = p.get("rings").round() as usize;
    let tol = p.tol();
    let n = segs(r, tol);
    let land = 0.0045;
    let groove_w = 0.0016;
    let groove_d = 0.0035;
    let e = 0.0008;
    let wall = 0.0035;
    let crown_t = 0.007;
    let mut prof: Vec<(f64, f64)> = vec![(0.0, top), (r - e, top), (r, top - e)];
    let mut z = top - land;
    for i in 0..rings {
        let w = if i + 1 == rings {
            groove_w * 1.6
        } else {
            groove_w
        };
        prof.push((r, z));
        prof.push((r - groove_d, z));
        prof.push((r - groove_d, z - w));
        prof.push((r, z - w));
        z -= w + 0.0035;
    }
    prof.push((r, -skirt + e));
    prof.push((r - e, -skirt));
    prof.push((r - wall, -skirt));
    prof.push((r - wall, top - crown_t - 0.004));
    prof.push((r - wall - 0.004, top - crown_t));
    prof.push((0.0, top - crown_t));
    let mut body = revolve(&prof, n, false);
    let relief = p.get("relief");
    if relief > 0.0 {
        let rd = p.get("relief_d");
        let rx = p.get("relief_x");
        let mut cutters = Vec::new();
        for x in [-rx, rx] {
            let c = rounded_cyl(rd / 2.0, top - relief, top + 0.01, 0.0, segs(rd / 2.0, tol));
            cutters.push(c.transformed(&Pose::from_translation(V3::new(x, 0.0, 0.0))));
        }
        body = mesh::cut_all(body, &cutters).map_err(|e| {
            AsmError::new(
                "CSG_FAILED",
                format!("piston valve relief: {e}"),
                "change relief size",
            )
        })?;
    }
    let boss_ro = pin * 0.85;
    let boss_ri = pin / 2.0 + 0.00003;
    let boss_x0 = (pin * 0.6).max(0.011);
    // the boss ends inside the skirt wall, its corners at least 0.3 mm inside the outer radius
    let boss_x1 =
        (r - wall + 0.0002).min(((r - 0.0003).powi(2) - boss_ro * boss_ro).max(0.0).sqrt());
    let boss = revolve(
        &[
            (boss_ri, boss_x0),
            (boss_ro, boss_x0),
            (boss_ro, boss_x1),
            (boss_ri, boss_x1),
        ],
        segs(boss_ro, tol),
        true,
    );
    let mut m = MeshB::new();
    m.append(&body, &Pose::IDENTITY);
    m.append(
        &boss,
        &Pose::from_parts(V3::ZERO, Quat::from_rotation_y(PI / 2.0)),
    );
    m.append(
        &boss,
        &Pose::from_parts(V3::ZERO, Quat::from_rotation_y(-PI / 2.0)),
    );
    let pr = pin / 2.0;
    let pl = 2.0 * (r - wall) - 0.002;
    let wpin = revolve(
        &[
            (pr * 0.55, -pl / 2.0),
            (pr, -pl / 2.0),
            (pr, pl / 2.0),
            (pr * 0.55, pl / 2.0),
        ],
        segs(pr, tol),
        true,
    );
    m.append(
        &wpin,
        &Pose::from_parts(V3::ZERO, Quat::from_rotation_y(PI / 2.0)),
    );
    Ok(Built {
        mesh: m,
        connectors: vec![
            conn("pin", V3::ZERO, V3::X, V3::Z),
            conn("axis", V3::ZERO, V3::Z, V3::X),
            conn("crown", V3::new(0.0, 0.0, top), V3::Z, V3::X),
        ],
        hints: hints(&[
            ("compression_height", top),
            ("pin", pin),
            ("bore", bore),
            ("skirt", skirt),
            ("boss_gap", 2.0 * boss_x0),
        ]),
        material: "aluminium",
        look: alu(),
    })
}

fn g_valve(p: &P) -> Result<Built, AsmError> {
    let hd = p.get("head");
    let sd = p.get("stem");
    let len = p.get("length");
    let tol = p.tol();
    let rh = hd / 2.0;
    let rs = sd / 2.0;
    let margin = 0.0012;
    let face = rh - 0.0025;
    let e = 0.0003;
    let prof = [
        (0.0, 0.0),
        (rh - e, 0.0),
        (rh, e),
        (rh, margin),
        (face, margin + (rh - face)),
        (rs * 1.6, margin + (rh - face) + rh * 0.55),
        (rs, margin + (rh - face) + rh * 1.0),
        (rs, len - 0.004),
        (rs * 0.82, len - 0.0036),
        (rs * 0.82, len - 0.0016),
        (rs, len - 0.0012),
        (rs, len - e),
        (rs - e, len),
        (0.0, len),
    ];
    Ok(Built {
        mesh: revolve(&prof, segs(rh, tol), false),
        connectors: vec![
            conn("tip", V3::new(0.0, 0.0, len), -V3::Z, V3::X),
            conn("keeper", V3::new(0.0, 0.0, len - 0.010), V3::Z, V3::X),
            conn("seat", V3::new(0.0, 0.0, margin), V3::Z, V3::X),
            conn("axis", V3::ZERO, V3::Z, V3::X),
        ],
        hints: hints(&[("head", hd), ("stem", sd), ("length", len)]),
        material: "steel",
        look: steel(),
    })
}
