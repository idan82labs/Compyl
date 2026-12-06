//! Geometric (G) and physical (P) critics for kernel-built models. Each returns
//! [`Finding`]s with a stable code, the measured value, the limit, a one-line message and a
//! one-line fix. Controls (clean models must pass, seeded perturbations must be caught) are
//! in `crates/forma-world/tests/model_critics.rs`.
//!
//! G: `G_OPEN` not watertight · `G_SELF_X` self-intersection · `G_THIN` wall below the
//! process minimum · `G_RAZOR` perfectly sharp convex edges · `G_FLOAT` touches nothing ·
//! `G_NO_CONTACT` a touching relation that does not touch · `G_OVERLAP` interpenetration not
//! declared with `through`.
//! P: `P_TOPPLE` does not stand under gravity · `P_HINGE` a hinge/slide range collides ·
//! `P_CAPACITY` liquid volume vs the stated capacity · `P_MASS` implausibly heavy solid part ·
//! `P_NO_FINISH` mass unknown.

use forma_core::math::Vec3;
use forma_core::model::rot_axis_deg;

use super::geom::Soup;
use super::look::{contact_tol, edge_facts, gap, neighbour_pairs, wall_thickness};
use super::{num, Model};
use crate::types::{Finding, Provenance, Severity};

#[expect(
    clippy::too_many_arguments,
    reason = "one argument per Finding field the critics fill, in the record's order"
)]
fn finding(
    code: &str,
    sev: Severity,
    subject: &str,
    value: f64,
    limit: f64,
    unit: &'static str,
    msg: String,
    fix: String,
    how: Provenance,
) -> Finding {
    Finding {
        code: code.into(),
        severity: sev,
        subject: subject.into(),
        frames: None,
        value,
        limit,
        unit,
        message: msg,
        fix: Some(fix),
        how,
    }
}

fn est(r: &str) -> Provenance {
    Provenance::Estimated { reason: r.into() }
}

/// Model units for a length given in millimetres.
fn mm(m: &Model, x: f64) -> f64 {
    x * 0.001 / m.mpu
}

/// All critics.
pub fn run(m: &Model) -> Vec<Finding> {
    let mut f = Vec::new();
    f.extend(geometric(m));
    f.extend(physical(m));
    f
}

pub fn geometric(m: &Model) -> Vec<Finding> {
    let mut out = Vec::new();
    let u = m.unit_static();
    let tol = contact_tol(m);
    for p in &m.parts {
        let inv = forma_core::MeshInvariants::compute(&p.mesh);
        if inv.boundary_edges > 0 || inv.non_manifold_edges > 0 {
            out.push(finding(
                "G_OPEN",
                Severity::Fail,
                &p.name,
                (inv.boundary_edges + inv.non_manifold_edges) as f64,
                0.0,
                "edges",
                format!(
                    "{} is not watertight: {} open, {} non-manifold edges",
                    p.name, inv.boundary_edges, inv.non_manifold_edges
                ),
                "build it from closed solids (shell/loft with thickness) instead of open sheets"
                    .into(),
                Provenance::Exact,
            ));
        }
        if p.mesh.faces.len() <= 40_000 && forma_core::boolean::has_self_intersections(&p.mesh) {
            out.push(finding(
                "G_SELF_X",
                Severity::Fail,
                &p.name,
                1.0,
                0.0,
                "",
                format!("{} intersects itself", p.name),
                "union overlapping pieces with | add(...) instead of placing them inside one mesh"
                    .into(),
                Provenance::Exact,
            ));
        }
        let fin = p.finish.as_deref().and_then(forma_core::finishes::find);
        let min_wall = mm(m, fin.map_or(0.8, |f| f.min_wall_mm));
        if let Some((mn, _)) = wall_thickness(&p.soup, 160, 5) {
            if mn < min_wall * 0.98 {
                out.push(finding(
                    "G_THIN",
                    Severity::Fail,
                    &p.name,
                    mn,
                    min_wall,
                    u,
                    format!(
                        "{} wall {} {u} is below {} {u} for {}",
                        p.name,
                        num(mn),
                        num(min_wall),
                        fin.map_or("a generic part", |f| f.label)
                    ),
                    format!(
                        "thicken to ≥ {} {u} (shell thickness or profile offset)",
                        num(min_wall)
                    ),
                    est("INWARD_RAY_SAMPLES"),
                ));
            }
        }
        // Razor edges: convex hard edges on a part whose process rounds edges, when they are
        // exposed (not buried in another part).
        let edge_r = mm(m, fin.map_or(0.3, |f| f.edge_radius_mm.max(0.2)));
        let ef = edge_facts(&p.mesh);
        let others: Vec<&Soup> = m
            .parts
            .iter()
            .filter(|q| q.name != p.name)
            .map(|q| &q.soup)
            .collect();
        let exposed: Vec<&(Vec3, Vec3, f64)> = ef
            .hard_segs
            .iter()
            .filter(|(a, b, _)| {
                let mid = (*a + *b) * 0.5;
                !others
                    .iter()
                    .any(|o| o.inside(mid) || o.closest(mid).is_some_and(|(d, _)| d <= tol))
            })
            .collect();
        let len: f64 = exposed.iter().map(|(a, b, _)| (*b - *a).len()).sum();
        if len > 0.02 * m.diag() {
            out.push(finding(
                "G_RAZOR",
                Severity::Warn,
                &p.name,
                len,
                0.0,
                u,
                format!(
                    "{} has {} {u} of perfectly sharp convex edges ({} edges)",
                    p.name,
                    num(len),
                    exposed.len()
                ),
                format!(
                    "| fillet(\"convex\", {}) — {} parts have edge radius about {} {u}",
                    num(edge_r),
                    fin.map_or("real", |f| f.label),
                    num(edge_r)
                ),
                Provenance::Exact,
            ));
        }
    }
    // Contacts.
    let pairs = neighbour_pairs(m, tol * 4.0);
    let mut touching = vec![false; m.parts.len()];
    let mut gaps = std::collections::HashMap::new();
    for &(i, j) in &pairs {
        if let Some((g, _, _)) = gap(&m.parts[i].soup, &m.parts[j].soup, 11) {
            gaps.insert((i, j), g);
            if g <= tol {
                touching[i] = true;
                touching[j] = true;
            }
            let (a, b) = (&m.parts[i].name, &m.parts[j].name);
            let through = m.info.relations.iter().any(|r| {
                r.contact == "through"
                    && ((&r.part_a == a && &r.part_b == b) || (&r.part_a == b && &r.part_b == a))
            });
            if g < -tol && !through {
                out.push(finding(
                    "G_OVERLAP",
                    Severity::Fail,
                    a,
                    -g,
                    tol,
                    u,
                    format!("{a} and {b} overlap by {} {u}", num(-g)),
                    format!("move one apart by {} {u}, or add | through({b}) to {a} if it passes through on purpose", num(-g)),
                    est("SURFACE_SAMPLES"),
                ));
            }
        }
    }
    let pair_gap = |a: usize, b: usize| -> Option<f64> {
        let k = (a.min(b), a.max(b));
        gaps.get(&k)
            .copied()
            .or_else(|| gap(&m.parts[k.0].soup, &m.parts[k.1].soup, 11).map(|x| x.0))
    };
    for r in &m.info.relations {
        if r.contact != "touch" || r.kind == "hinge" || r.kind == "slide" {
            continue;
        }
        let (Some(i), Some(j)) = (m.index(&r.part_a), m.index(&r.part_b)) else {
            continue;
        };
        // A positive gap is a stated clearance; a negative one seats the part into the other,
        // and any overlap then still touches.
        let want = r.params.get("gap").copied().unwrap_or(0.0).max(0.0);
        if let Some(g) = pair_gap(i, j) {
            if g - want > tol {
                out.push(finding(
                    "G_NO_CONTACT",
                    Severity::Fail,
                    &r.part_a,
                    g,
                    want + tol,
                    u,
                    format!(
                        "{} is {}({}) but {} {u} away (line {})",
                        r.part_a,
                        r.kind,
                        r.part_b,
                        num(g),
                        r.line
                    ),
                    format!(
                        "move {} by {} {u} toward {}, or set gap=-{} to seat it",
                        r.part_a,
                        num(g - want),
                        r.part_b,
                        num(g - want)
                    ),
                    est("SURFACE_SAMPLES"),
                ));
            }
        }
    }
    if m.parts.len() > 1 {
        for (i, p) in m.parts.iter().enumerate() {
            if touching[i] {
                continue;
            }
            let near = (0..m.parts.len())
                .filter(|&j| j != i)
                .filter_map(|j| pair_gap(i, j).map(|g| (g, j)))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            let (g, j) = near.unwrap_or((f64::INFINITY, i));
            out.push(finding(
                "G_FLOAT",
                Severity::Fail,
                &p.name,
                g,
                tol,
                u,
                format!(
                    "{} touches no other part (nearest {} at {} {u})",
                    p.name,
                    m.parts[j].name,
                    num(g)
                ),
                format!(
                    "attach it: | on({}) / attach(...) / onto(...), or move it {} {u}",
                    m.parts[j].name,
                    num(g)
                ),
                est("SURFACE_SAMPLES"),
            ));
        }
    }
    out
}

/// Assembly mass, centre of mass and whether every part's mass is known.
pub fn mass_com(m: &Model) -> (f64, Vec3, bool) {
    let mut tot = 0.0;
    let mut c = Vec3::ZERO;
    let mut known = true;
    for p in &m.parts {
        let kg = m.mass_kg(p).unwrap_or_else(|| {
            known = false;
            p.volume.abs() * m.mpu.powi(3) * 1000.0
        });
        tot += kg;
        c += p.centroid * kg;
    }
    (
        tot,
        if tot > 0.0 {
            c * (1.0 / tot)
        } else {
            Vec3::ZERO
        },
        known,
    )
}

fn hull2(mut pts: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    pts.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    pts.dedup();
    if pts.len() < 3 {
        return pts;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut h: Vec<(f64, f64)> = Vec::new();
    for pass in 0..2 {
        let start = h.len();
        let it: Box<dyn Iterator<Item = &(f64, f64)>> = if pass == 0 {
            Box::new(pts.iter())
        } else {
            Box::new(pts.iter().rev())
        };
        for &p in it {
            while h.len() >= start + 2 && cross(h[h.len() - 2], h[h.len() - 1], p) <= 0.0 {
                h.pop();
            }
            h.push(p);
        }
        h.pop();
    }
    h
}

/// Signed distance from `p` to the convex polygon's boundary (positive inside).
fn inside_margin(h: &[(f64, f64)], p: (f64, f64)) -> f64 {
    if h.len() < 3 {
        return -h
            .iter()
            .map(|q| (q.0 - p.0).hypot(q.1 - p.1))
            .fold(f64::INFINITY, f64::min);
    }
    let mut m = f64::INFINITY;
    for i in 0..h.len() {
        let (a, b) = (h[i], h[(i + 1) % h.len()]);
        let (ex, ey) = (b.0 - a.0, b.1 - a.1);
        let l = ex.hypot(ey).max(1e-300);
        let d = (ex * (p.1 - a.1) - ey * (p.0 - a.0)) / l;
        m = m.min(d);
    }
    m
}

/// Parts that move with `root` about a hinge: itself and its descendants.
fn moving_set(m: &Model, root: &str) -> Vec<usize> {
    let mut set = vec![root.to_string()];
    loop {
        let before = set.len();
        for (n, pi) in &m.info.parts {
            if let Some(par) = &pi.parent {
                if set.contains(par) && !set.contains(n) {
                    set.push(n.clone());
                }
            }
        }
        if set.len() == before {
            break;
        }
    }
    set.iter().filter_map(|n| m.index(n)).collect()
}

pub fn physical(m: &Model) -> Vec<Finding> {
    let mut out = Vec::new();
    let u = m.unit_static();
    let tol = contact_tol(m);
    let up = m.up;
    // Stands: support points within tol of the lowest point along up; COM over their hull.
    let (tot, com, known) = mass_com(m);
    if tot > 0.0 {
        let e1 = if up.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
        let e1 = (e1 - up * e1.dot(up)).normalized();
        let e2 = up.cross(e1);
        let low = m
            .parts
            .iter()
            .flat_map(|p| p.soup.tris.iter().flat_map(|t| [t.a, t.b, t.c]))
            .map(|v| v.dot(up))
            .fold(f64::INFINITY, f64::min);
        let support: Vec<(f64, f64)> = m
            .parts
            .iter()
            .flat_map(|p| p.soup.tris.iter().flat_map(|t| [t.a, t.b, t.c]))
            .filter(|v| v.dot(up) <= low + tol.max(1e-4 * m.diag()))
            .map(|v| (v.dot(e1), v.dot(e2)))
            .collect();
        let h = hull2(support);
        let margin = inside_margin(&h, (com.dot(e1), com.dot(e2)));
        let height = com.dot(up) - low;
        let tip_deg = margin.max(0.0).atan2(height.max(1e-12)).to_degrees();
        let how = if known {
            est("FINISH_DENSITY_TABLE")
        } else {
            est("DENSITY_1000_FOR_UNFINISHED")
        };
        if margin < 0.0 {
            out.push(finding(
                "P_TOPPLE",
                Severity::Fail,
                "model",
                -margin,
                0.0,
                u,
                format!(
                    "centre of mass is {} {u} outside the footprint: it falls over",
                    num(-margin)
                ),
                format!(
                    "widen the base or move mass back over it by {} {u}",
                    num(-margin)
                ),
                how,
            ));
        } else if tip_deg < 5.0 {
            out.push(finding(
                "P_TOPPLE",
                Severity::Warn,
                "model",
                tip_deg,
                5.0,
                "deg",
                format!("tips over at {}° — a nudge knocks it down", num(tip_deg)),
                "widen the footprint or lower the heavy parts".into(),
                how,
            ));
        }
    }
    // Hinge and slide ranges: sweep the moving parts and test against the rest.
    for r in &m.info.relations {
        let (Some((o, a)), Some((lo, hi)), Some(kind)) =
            (r.free_axis, r.range, r.free_kind.as_deref())
        else {
            continue;
        };
        if kind != "rotate" && kind != "slide" {
            continue;
        }
        let mv = moving_set(m, &r.part_a);
        let fixed: Vec<usize> = (0..m.parts.len()).filter(|i| !mv.contains(i)).collect();
        let (o, a) = (Vec3::from_array(o), Vec3::from_array(a));
        let cur = r
            .params
            .get(if kind == "rotate" { "angle" } else { "pos" })
            .copied()
            .unwrap_or(0.0);
        let pts: Vec<(usize, Vec3)> = mv
            .iter()
            .flat_map(|&i| {
                m.parts[i]
                    .soup
                    .samples(300, 13)
                    .into_iter()
                    .map(move |s| (i, s.0))
            })
            .collect();
        // Baseline overlap depth at the modelled position (already reported by G_OVERLAP).
        let depth_at = |q: f64| -> (f64, String) {
            let d = q - cur;
            let (rm, t) = if kind == "rotate" {
                let rm = rot_axis_deg(a, d);
                let t = o - o.mul_mat3(&rm);
                (rm, t)
            } else {
                (forma_core::model::IDENTITY, a * d)
            };
            let mut worst = (0.0, String::new());
            for (_, p) in &pts {
                let q = p.mul_mat3(&rm) + t;
                for &j in &fixed {
                    let s = &m.parts[j].soup;
                    if s.inside(q) {
                        if let Some((dd, _)) = s.closest(q) {
                            if dd > worst.0 {
                                worst = (dd, m.parts[j].name.clone());
                            }
                        }
                    }
                }
            }
            worst
        };
        let base = depth_at(cur).0;
        let steps = 24;
        for k in 0..=steps {
            let q = lo + (hi - lo) * k as f64 / steps as f64;
            let (d, with) = depth_at(q);
            if d > base + 2.0 * tol {
                let unit_q = if kind == "rotate" { "°" } else { u };
                out.push(finding(
                    "P_HINGE",
                    Severity::Fail,
                    &r.part_a,
                    q,
                    hi,
                    if kind == "rotate" { "deg" } else { u },
                    format!("{} hits {with} at {}{unit_q} of its {}..{} range (by {} {u})", r.part_a, num(q), num(lo), num(hi), num(d)),
                    if k <= 1 {
                        format!("it swings into {with} at once: reverse the axis (axis=-axis) or the range sign ({}..{})", num(-hi), num(-lo))
                    } else {
                        format!("limit range to {}..{} or move {with} clear", num(lo), num(q - (hi - lo) / steps as f64))
                    },
                    est("SWEEP_SAMPLES_25_POSES"),
                ));
                break;
            }
        }
    }
    // Capacity: voxel liquid volume below the fill level vs the stated capacity.
    for (name, cap) in &m.info.capacities {
        let Some(p) = m.part(name) else { continue };
        let (layers, dz, z0) = liquid_layers(&p.soup, up);
        let fill = cap.fill_z.unwrap_or(p.hi.dot(up));
        let mut vol = 0.0;
        let mut z_for = None;
        let mut acc = 0.0;
        for (k, lv) in layers.iter().enumerate() {
            let zt = z0 + dz * (k + 1) as f64;
            if zt <= fill + 1e-12 {
                vol += lv;
            } else if z0 + dz * k as f64 <= fill {
                vol += lv * (fill - (z0 + dz * k as f64)) / dz;
            }
            if z_for.is_none() && acc + lv >= cap.volume {
                z_for = Some(z0 + dz * k as f64 + dz * (cap.volume - acc) / lv.max(1e-300));
            }
            acc += lv;
        }
        let rel = (vol - cap.volume) / cap.volume;
        if rel.abs() > 0.10 {
            let fix = match z_for {
                Some(z) => format!("fill to z={} for {} {u}³, or resize the cavity by {:+.0} %", num(z), num(cap.volume), -rel * 100.0),
                None if acc <= 0.0 => "it has no cavity that holds liquid: hollow it with | shell(wall) (open top) or cut the inside out".to_string(),
                None => format!("the cavity holds at most {} {u}³: enlarge it by {:.0} %", num(acc), (cap.volume / acc - 1.0) * 100.0),
            };
            out.push(finding(
                "P_CAPACITY",
                if rel.abs() > 0.25 {
                    Severity::Fail
                } else {
                    Severity::Warn
                },
                name,
                vol,
                cap.volume,
                u,
                format!(
                    "{name} holds {} {u}³ below z={} vs stated {} ({:+.0} %)",
                    num(vol),
                    num(fill),
                    num(cap.volume),
                    rel * 100.0
                ),
                fix,
                est("VOXEL_FLOOD"),
            ));
        }
    }
    // Mass plausibility.
    for p in &m.parts {
        let Some(f) = p.finish.as_deref().and_then(forma_core::finishes::find) else {
            out.push(finding(
                "P_NO_FINISH",
                Severity::Warn,
                &p.name,
                0.0,
                0.0,
                "",
                format!("{} has no finish: its mass and look are unknown", p.name),
                "| finish(\"cast_aluminium\") or another named finish".into(),
                Provenance::Exact,
            ));
            continue;
        };
        let Some((_, med)) = wall_thickness(&p.soup, 96, 5) else {
            continue;
        };
        let solid_limit = mm(m, (f.min_wall_mm * 8.0).max(15.0));
        let kg = m.mass_kg(p).unwrap_or(0.0);
        let dense = f.density_kg_m3 > 1500.0;
        // Castings, fired ceramics and blown glass are hollow by process (uniform thin walls
        // to fill, dry or anneal); machined, rolled and forged metal parts are often solid
        // (a hammer head, a bar), so they are not judged here.
        use forma_core::finishes::Process;
        let hollow_process = matches!(
            f.process,
            Process::Cast | Process::Fired | Process::Blown | Process::Moulded
        );
        if dense && hollow_process && med > solid_limit && kg > 0.25 {
            out.push(finding(
                "P_MASS",
                Severity::Warn,
                &p.name,
                kg,
                0.25,
                "kg",
                format!(
                    "{} is solid {} ({} {u} thick, {} kg) — real parts are hollow",
                    p.name,
                    f.label,
                    num(med),
                    num(kg)
                ),
                format!(
                    "| shell({}) or hollow it to {}–{} {u} walls",
                    num(mm(m, f.min_wall_mm * 2.0)),
                    num(mm(m, f.min_wall_mm)),
                    num(mm(m, f.min_wall_mm * 3.0))
                ),
                est("FINISH_DENSITY_TABLE"),
            ));
        }
    }
    out
}

/// Liquid volume per horizontal layer (along `up`) of the cavity that holds liquid: empty
/// cells not connected to the outside through cells at or below their own layer.
pub fn liquid_layers(s: &Soup, up: Vec3) -> (Vec<f64>, f64, f64) {
    // Grid aligned with world axes; assumes up = ±z, x or y (any axis-aligned gravity).
    let k = if up.z.abs() > 0.9 {
        2
    } else if up.y.abs() > 0.9 {
        1
    } else {
        0
    };
    let sign = [up.x, up.y, up.z][k].signum();
    let ext = s.hi - s.lo;
    let n = 56usize;
    let h = [ext.x, ext.y, ext.z].iter().cloned().fold(0.0, f64::max) / n as f64;
    let dims = [
        (ext.x / h).ceil() as usize + 2,
        (ext.y / h).ceil() as usize + 2,
        (ext.z / h).ceil() as usize + 2,
    ];
    let org = s.lo - Vec3::new(h, h, h);
    let idx = |i: usize, j: usize, l: usize| (l * dims[1] + j) * dims[0] + i;
    let mut solid = vec![false; dims[0] * dims[1] * dims[2]];
    for l in 0..dims[2] {
        for j in 0..dims[1] {
            for i in 0..dims[0] {
                let c = org
                    + Vec3::new(
                        (i as f64 + 0.5) * h,
                        (j as f64 + 0.5) * h,
                        (l as f64 + 0.5) * h,
                    );
                solid[idx(i, j, l)] = s.inside(c);
            }
        }
    }
    let height = |i: usize, j: usize, l: usize| -> f64 { sign * [i, j, l][k] as f64 };
    // Process cells from the highest level down: a cell is "dry" if it reaches the outside
    // through empty cells whose height is ≥ its own (liquid can't climb to leak out sideways
    // above its level... it leaks through any path at or below its level).
    // Equivalent water-level fill: priority flood from the boundary (lowest spill heights).
    let total = solid.len();
    let mut level = vec![f64::INFINITY; total];
    let mut heap = std::collections::BinaryHeap::new();
    #[derive(PartialEq)]
    struct E(f64, usize);
    impl Eq for E {}
    impl PartialOrd for E {
        fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
            Some(self.cmp(o))
        }
    }
    impl Ord for E {
        fn cmp(&self, o: &Self) -> std::cmp::Ordering {
            o.0.total_cmp(&self.0)
        }
    }
    for l in 0..dims[2] {
        for j in 0..dims[1] {
            for i in 0..dims[0] {
                if i == 0
                    || j == 0
                    || l == 0
                    || i == dims[0] - 1
                    || j == dims[1] - 1
                    || l == dims[2] - 1
                {
                    let id = idx(i, j, l);
                    level[id] = height(i, j, l);
                    heap.push(E(level[id], id));
                }
            }
        }
    }
    while let Some(E(lv, id)) = heap.pop() {
        if lv > level[id] {
            continue;
        }
        let l = id / (dims[0] * dims[1]);
        let j = (id / dims[0]) % dims[1];
        let i = id % dims[0];
        let mut nb = Vec::with_capacity(6);
        if i > 0 {
            nb.push(idx(i - 1, j, l));
        }
        if i + 1 < dims[0] {
            nb.push(idx(i + 1, j, l));
        }
        if j > 0 {
            nb.push(idx(i, j - 1, l));
        }
        if j + 1 < dims[1] {
            nb.push(idx(i, j + 1, l));
        }
        if l > 0 {
            nb.push(idx(i, j, l - 1));
        }
        if l + 1 < dims[2] {
            nb.push(idx(i, j, l + 1));
        }
        for q in nb {
            if solid[q] {
                continue;
            }
            let (qi, qj, ql) = (
                q % dims[0],
                (q / dims[0]) % dims[1],
                q / (dims[0] * dims[1]),
            );
            let nl = lv.max(height(qi, qj, ql));
            if nl < level[q] {
                level[q] = nl;
                heap.push(E(nl, q));
            }
        }
    }
    // A cell holds liquid when the water level that drains it is above the cell itself:
    // it is in a basin. Cells whose spill level equals their own height are dry.
    let nl = dims[k];
    let mut layers = vec![0.0; nl];
    let cell = h * h * h;
    for id in 0..total {
        if solid[id] {
            continue;
        }
        let (i, j, l) = (
            id % dims[0],
            (id / dims[0]) % dims[1],
            id / (dims[0] * dims[1]),
        );
        let hh = height(i, j, l);
        if level[id] > hh + 1e-9 {
            let layer = [i, j, l][k];
            let li = if sign > 0.0 { layer } else { nl - 1 - layer };
            layers[li] += cell;
        }
    }
    let z0 = if sign > 0.0 {
        [org.x, org.y, org.z][k]
    } else {
        -([org.x, org.y, org.z][k] + dims[k] as f64 * h)
    };
    (layers, h, z0)
}
