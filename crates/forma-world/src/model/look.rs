//! `ask look`: a compact text sketch of a kernel-built model, part details, sections and
//! measurements. Numbers marked `~` are estimates (ray samples, density tables); the rest are
//! exact on the mesh. Text stays under 400 tokens for 6–10 parts.

use std::collections::{BTreeMap, HashMap};

use forma_core::math::Vec3;
use forma_core::PolyMesh;
use serde_json::{json, Value};

use super::geom::{loops, section, Soup};
use super::{mass_text, num, v3, Model, PartGeo};

/// Wall thickness from inward rays at `n` surface samples: (min, median), model units.
pub fn wall_thickness(s: &Soup, n: usize, seed: u64) -> Option<(f64, f64)> {
    let diag = (s.hi - s.lo).len();
    let eps = 1e-7 * diag.max(1e-9);
    let mut ts = Vec::new();
    for (p, nrm) in s.samples(n, seed) {
        let d = -nrm;
        let o = p + d * eps;
        // First surface crossed going inward whose normal faces along the ray: the far side.
        let mut hits = s.ray_all(o, d, eps);
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        if let Some(&(t, _)) = hits
            .iter()
            .find(|(_, ti)| s.tris[*ti].normal().dot(d) > 0.0)
        {
            ts.push(t + eps);
        }
    }
    if ts.is_empty() {
        return None;
    }
    ts.sort_by(f64::total_cmp);
    Some((ts[0], ts[ts.len() / 2]))
}

/// Edge facts from the polygon mesh: count of hard edges (dihedral ≥ 50°) and the smallest
/// rounding radius seen on soft edges (estimated as face-centre spacing / turn angle).
pub struct EdgeFacts {
    pub hard: usize,
    pub hard_len: f64,
    pub min_round: Option<f64>,
    /// Convex hard edges as segments with their dihedral angle (for the razor-edge critic).
    pub hard_segs: Vec<(Vec3, Vec3, f64)>,
}

pub fn edge_facts(m: &PolyMesh) -> EdgeFacts {
    let mut map: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    for (fi, f) in m.faces.iter().enumerate() {
        let n = f.verts.len();
        for i in 0..n {
            let (a, b) = (f.verts[i], f.verts[(i + 1) % n]);
            map.entry((a.min(b), a.max(b))).or_default().push(fi);
        }
    }
    let normal = |fi: usize| -> Vec3 {
        let f = &m.faces[fi];
        let n = f.verts.len();
        let mut s = Vec3::ZERO;
        for i in 0..n {
            let (p, q) = (m.verts[f.verts[i]], m.verts[f.verts[(i + 1) % n]]);
            s += p.cross(q);
        }
        s.normalized()
    };
    let centroid = |fi: usize| -> Vec3 {
        let f = &m.faces[fi];
        f.verts.iter().fold(Vec3::ZERO, |s, &v| s + m.verts[v]) * (1.0 / f.verts.len() as f64)
    };
    let mut out = EdgeFacts {
        hard: 0,
        hard_len: 0.0,
        min_round: None,
        hard_segs: Vec::new(),
    };
    for ((a, b), fs) in &map {
        if fs.len() != 2 {
            continue;
        }
        let (n0, n1) = (normal(fs[0]), normal(fs[1]));
        let th = n0.dot(n1).clamp(-1.0, 1.0).acos();
        let (pa, pb) = (m.verts[*a], m.verts[*b]);
        if th >= 50f64.to_radians() {
            out.hard += 1;
            out.hard_len += (pb - pa).len();
            // Convex when the direction from the edge into face 1 points against normal 0.
            let f1 = &m.faces[fs[1]];
            let k = f1.verts.len();
            let fwd = (0..k).any(|i| f1.verts[i] == *a && f1.verts[(i + 1) % k] == *b);
            let e = if fwd { pb - pa } else { pa - pb };
            let into = n1.cross(e);
            if into.dot(n0) < 0.0 {
                out.hard_segs.push((pa, pb, th.to_degrees()));
            }
        } else if th > 2f64.to_radians() {
            let e = (pb - pa).normalized();
            let dc = centroid(fs[1]) - centroid(fs[0]);
            let w = (dc - e * dc.dot(e)).len();
            let r = w / th;
            out.min_round = Some(out.min_round.map_or(r, |x: f64| x.min(r)));
        }
    }
    out
}

/// Symmetries about the part's bounding-box centre: mirror x, mirror y, and the highest
/// rotation order about the vertical axis (`round` for ≥ 24).
pub fn symmetry(s: &Soup, seed: u64) -> Vec<String> {
    let c = (s.lo + s.hi) * 0.5;
    let tol = 2e-3 * (s.hi - s.lo).len().max(1e-12);
    let pts: Vec<Vec3> = s.samples(120, seed).into_iter().map(|x| x.0).collect();
    if pts.is_empty() {
        return vec![];
    }
    let ok = |f: &dyn Fn(Vec3) -> Vec3| {
        pts.iter()
            .all(|&p| s.closest(f(p)).is_some_and(|(d, _)| d < tol))
    };
    let mut out = Vec::new();
    if ok(&|p: Vec3| Vec3::new(2.0 * c.x - p.x, p.y, p.z)) {
        out.push("mx".to_string());
    }
    if ok(&|p: Vec3| Vec3::new(p.x, 2.0 * c.y - p.y, p.z)) {
        out.push("my".to_string());
    }
    for k in [48usize, 12, 8, 6, 4, 3, 2] {
        let a = std::f64::consts::TAU / k as f64;
        let (sn, cs) = a.sin_cos();
        let rot = |p: Vec3| {
            let (x, y) = (p.x - c.x, p.y - c.y);
            Vec3::new(c.x + cs * x - sn * y, c.y + sn * x + cs * y, p.z)
        };
        if ok(&rot) {
            out.push(if k >= 24 {
                "round".to_string()
            } else {
                format!("r{k}")
            });
            break;
        }
    }
    out
}

/// Silhouette fill per principal view (front = xz, side = yz, top = xy): covered share of
/// the bounding rectangle on a 48×48 grid.
pub fn fill(s: &Soup) -> [f64; 3] {
    let mut out = [0.0; 3];
    for (vi, (ax, ay)) in [(0usize, 2usize), (1, 2), (0, 1)].into_iter().enumerate() {
        let g = 48usize;
        let get = |p: Vec3, k: usize| [p.x, p.y, p.z][k];
        let (x0, x1, y0, y1) = (get(s.lo, ax), get(s.hi, ax), get(s.lo, ay), get(s.hi, ay));
        let (w, h) = ((x1 - x0).max(1e-12), (y1 - y0).max(1e-12));
        let mut cells = vec![false; g * g];
        for t in &s.tris {
            let p: Vec<(f64, f64)> = [t.a, t.b, t.c]
                .iter()
                .map(|&q| {
                    (
                        (get(q, ax) - x0) / w * g as f64,
                        (get(q, ay) - y0) / h * g as f64,
                    )
                })
                .collect();
            let (mnx, mxx) = (
                p.iter().map(|q| q.0).fold(f64::INFINITY, f64::min),
                p.iter().map(|q| q.0).fold(f64::NEG_INFINITY, f64::max),
            );
            let (mny, mxy) = (
                p.iter().map(|q| q.1).fold(f64::INFINITY, f64::min),
                p.iter().map(|q| q.1).fold(f64::NEG_INFINITY, f64::max),
            );
            let area =
                (p[1].0 - p[0].0) * (p[2].1 - p[0].1) - (p[2].0 - p[0].0) * (p[1].1 - p[0].1);
            if area.abs() < 1e-12 {
                continue;
            }
            for cy in (mny.floor().max(0.0) as usize)..(mxy.ceil().min(g as f64) as usize) {
                for cx in (mnx.floor().max(0.0) as usize)..(mxx.ceil().min(g as f64) as usize) {
                    let (px, py) = (cx as f64 + 0.5, cy as f64 + 0.5);
                    let e = |i: usize, j: usize| {
                        (p[j].0 - p[i].0) * (py - p[i].1) - (p[j].1 - p[i].1) * (px - p[i].0)
                    };
                    let (e0, e1, e2) = (e(0, 1), e(1, 2), e(2, 0));
                    if (e0 >= 0.0 && e1 >= 0.0 && e2 >= 0.0)
                        || (e0 <= 0.0 && e1 <= 0.0 && e2 <= 0.0)
                    {
                        cells[cy * g + cx] = true;
                    }
                }
            }
        }
        out[vi] = cells.iter().filter(|&&c| c).count() as f64 / (g * g) as f64;
    }
    out
}

/// Gap (≥ 0) or overlap depth (< 0) between two parts, estimated from surface samples of
/// both against the other: `(signed distance, point on a, point on b)`.
pub fn gap(a: &Soup, b: &Soup, seed: u64) -> Option<(f64, Vec3, Vec3)> {
    let mut best: Option<(f64, Vec3, Vec3)> = None;
    let mut deepest = 0.0f64;
    let mut deep_pts = (Vec3::ZERO, Vec3::ZERO);
    for (x, y, flip) in [(a, b, false), (b, a, true)] {
        let mut pts: Vec<Vec3> = x.samples(400, seed).into_iter().map(|q| q.0).collect();
        // Vertices catch sharp contacts the area samples miss.
        let step = (x.tris.len() / 400).max(1);
        pts.extend(x.tris.iter().step_by(step).flat_map(|t| [t.a, t.b, t.c]));
        for p in pts {
            let Some((d, q)) = y.closest(p) else { continue };
            let (pa, pb) = if flip { (q, p) } else { (p, q) };
            if y.inside(p) {
                if d > deepest {
                    deepest = d;
                    deep_pts = (pa, pb);
                }
            } else if best.as_ref().is_none_or(|bb| d < bb.0) {
                best = Some((d, pa, pb));
            }
        }
    }
    if deepest > 0.0 {
        return Some((-deepest, deep_pts.0, deep_pts.1));
    }
    best
}

/// Contact state between two parts for text: `touch`, `gap N` or `overlap N`.
pub fn contact_word(g: f64, tol: f64) -> String {
    if g.abs() <= tol {
        "touch".into()
    } else if g > 0.0 {
        format!("gap {}~", num(g))
    } else {
        format!("overlap {}~", num(-g))
    }
}

/// Pairs worth reporting: related by a relation, or with bounding boxes within `near`.
pub fn neighbour_pairs(m: &Model, near: f64) -> Vec<(usize, usize)> {
    let mut v = Vec::new();
    for i in 0..m.parts.len() {
        for j in i + 1..m.parts.len() {
            let (a, b) = (&m.parts[i], &m.parts[j]);
            let related = m.info.relations.iter().any(|r| {
                (r.part_a == a.name && r.part_b == b.name)
                    || (r.part_a == b.name && r.part_b == a.name)
            });
            let close = a.lo.x <= b.hi.x + near
                && b.lo.x <= a.hi.x + near
                && a.lo.y <= b.hi.y + near
                && b.lo.y <= a.hi.y + near
                && a.lo.z <= b.hi.z + near
                && b.lo.z <= a.hi.z + near;
            if related || close {
                v.push((i, j));
            }
        }
    }
    v
}

pub fn contact_tol(m: &Model) -> f64 {
    5e-4 * m.diag()
}

/// The sketch: one header line, one line per part, one legend line.
pub fn sketch(m: &Model, file: &str, rev: u64) -> (Vec<String>, Value) {
    let (lo, hi) = m.bounds();
    let size = hi - lo;
    let u = &m.unit;
    let tol = contact_tol(m);
    let mut total_mass = 0.0;
    let mut mass_known = true;
    let mut com = Vec3::ZERO;
    for p in &m.parts {
        match m.mass_kg(p) {
            Some(kg) => {
                total_mass += kg;
                com += p.centroid * kg;
            }
            None => mass_known = false,
        }
    }
    if total_mass > 0.0 {
        com = com * (1.0 / total_mass);
    }
    let mut contacts: BTreeMap<usize, Vec<String>> = BTreeMap::new();
    let mut cj = Vec::new();
    for (i, j) in neighbour_pairs(m, tol * 4.0) {
        let (a, b) = (&m.parts[i], &m.parts[j]);
        let Some((g, _, _)) = gap(&a.soup, &b.soup, 11) else {
            continue;
        };
        if g > 0.05 * m.diag() {
            continue;
        }
        let through = m.info.relations.iter().any(|r| {
            r.contact == "through"
                && ((r.part_a == a.name && r.part_b == b.name)
                    || (r.part_a == b.name && r.part_b == a.name))
        });
        let mut w = contact_word(g, tol);
        if through && g < 0.0 {
            w = format!("through {}~", num(-g));
        }
        contacts
            .entry(i)
            .or_default()
            .push(format!("{} {w}", b.name));
        cj.push(
            json!({"a": a.name, "b": b.name, "distance": g, "how": "estimated:surface_samples"}),
        );
    }
    let mut lines = vec![format!(
        "MODEL {file} r{rev} {u} {} parts {}x{}x{} mass {}{} com{} views front {}:1 side {}:1 top {}:1",
        m.parts.len(),
        num(size.x),
        num(size.y),
        num(size.z),
        if mass_known { mass_text(total_mass) } else { format!(">={}", mass_text(total_mass)) },
        "~",
        v3(com),
        num(size.x / size.z.max(1e-12)),
        num(size.y / size.z.max(1e-12)),
        num(size.x / size.y.max(1e-12)),
    )];
    let mut pj = Vec::new();
    for (i, p) in m.parts.iter().enumerate() {
        let sz = p.hi - p.lo;
        let ctr = (p.lo + p.hi) * 0.5;
        let wall = wall_thickness(&p.soup, 96, 5);
        let sym = symmetry(&p.soup, 3);
        let fl = fill(&p.soup);
        let rel = m
            .info
            .relations
            .iter()
            .filter(|r| r.part_a == p.name && r.kind != "through")
            .map(|r| {
                let rng = r
                    .range
                    .map(|(a, b)| format!("{}..{}", num(a), num(b)))
                    .unwrap_or_default();
                let conn = if r.connector_b.is_empty() || r.connector_b == "surface" {
                    String::new()
                } else {
                    format!(".{}", r.connector_b)
                };
                format!(
                    "{}({}{}{}{})",
                    r.kind,
                    r.part_b,
                    conn,
                    if rng.is_empty() { "" } else { " " },
                    rng
                )
            })
            .collect::<Vec<_>>()
            .join(" ");
        let fin = p.finish.clone().unwrap_or_else(|| "no-finish".into());
        let mass = m
            .mass_kg(p)
            .map(|kg| format!(" {}~", mass_text(kg)))
            .unwrap_or_default();
        let mut line = format!(
            "{} {} {}x{}x{} at{} {fin}{mass}",
            p.name,
            rel,
            num(sz.x),
            num(sz.y),
            num(sz.z),
            v3(ctr)
        );
        line = line.replace("  ", " ");
        if let Some((mn, md)) = wall {
            if (md - mn).abs() <= 0.02 * md {
                line.push_str(&format!(" wall {}~", num(mn)));
            } else {
                line.push_str(&format!(" wall {}/{}~", num(mn), num(md)));
            }
        }
        // Sharpest edge: perfectly sharp convex edges (their length), else the tightest
        // rounding radius seen.
        let ef = edge_facts(&p.mesh);
        let sharp_len: f64 = ef.hard_segs.iter().map(|(a, b, _)| (*b - *a).len()).sum();
        let edge = if sharp_len > 0.0 {
            line.push_str(&format!(" edges sharp {}", num(sharp_len)));
            json!({"sharp_convex_length": sharp_len, "how": "exact"})
        } else if let Some(r) = ef.min_round {
            line.push_str(&format!(" edge r{}~", num(r)));
            json!({"min_round_radius": r, "how": "estimated:face_spacing_over_turn"})
        } else {
            json!(null)
        };
        if !sym.is_empty() {
            line.push_str(&format!(" sym {}", sym.join(",")));
        }
        line.push_str(&format!(
            " fill {:.0}/{:.0}/{:.0}%",
            fl[0] * 100.0,
            fl[1] * 100.0,
            fl[2] * 100.0
        ));
        if let Some(c) = contacts.get(&i) {
            line.push_str(&format!(" | {}", c.join(", ")));
        }
        lines.push(line);
        pj.push(json!({
            "name": p.name,
            "bbox": {"min": p.lo.to_array(), "max": p.hi.to_array(), "how": "exact"},
            "volume": {"value": p.volume, "unit": format!("{u}^3"), "how": "exact"},
            "centroid": {"value": p.centroid.to_array(), "how": "exact"},
            "mass_kg": m.mass_kg(p).map(|kg| json!({"value": kg, "how": "estimated:finish_density_table"})),
            "wall": wall.map(|(a, b)| json!({"min": a, "median": b, "how": "estimated:inward_rays_96"})),
            "symmetry": {"value": sym, "how": "estimated:surface_samples_120"},
            "edge": edge,
            "fill_front_side_top": {"value": fl, "how": "exact:raster_48"},
            "finish": p.finish,
            "parent": m.info.parts.get(&p.name).and_then(|x| x.parent.clone()),
        }));
    }
    lines.push(format!("~ estimated (samples, density table), rest exact; {u}; edges sharp = length of unrounded convex edges; fill = silhouette share of bbox front/side/top"));
    let j = json!({
        "unit": u,
        "size": size.to_array(),
        "mass_kg": {"value": total_mass, "complete": mass_known, "how": "estimated:finish_density_table"},
        "com": {"value": com.to_array(), "how": "estimated:finish_density_table"},
        "parts": pj,
        "contacts": cj,
        "relations": m.info.relations,
        "params": m.info.params,
    });
    (lines, j)
}

/// Details of one part: connectors, relations, edges.
pub fn part_detail(m: &Model, mesh: &PolyMesh, name: &str) -> (Vec<String>, Value) {
    let Some(p) = m.part(name) else {
        return (
            vec![format!(
                "no part '{name}'; parts: {}",
                m.parts
                    .iter()
                    .map(|p| p.name.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            )],
            json!({}),
        );
    };
    let ef = edge_facts(mesh);
    let info = m.info.parts.get(name);
    let mut lines = vec![format!(
        "{name} volume {} area {} centroid{} edges hard {} ({} {} long) min round r {}~",
        num(p.volume),
        num(p.area),
        v3(p.centroid),
        ef.hard,
        num(ef.hard_len),
        m.unit,
        ef.min_round.map(num).unwrap_or_else(|| "-".into())
    )];
    if let Some(pi) = info {
        let cs: Vec<String> = pi
            .connectors
            .iter()
            .filter(|(_, c)| c.source == "user")
            .map(|(n, c)| format!("{n}{} axis{}", v3(c.o()), v3(c.a())))
            .collect();
        lines.push(format!(
            "connectors: top bottom center axis +x -x +y -y{}{}",
            if cs.is_empty() { "" } else { "; " },
            cs.join("; ")
        ));
        if let Some(f) = &pi.finish {
            let k: Vec<String> = f
                .knobs
                .iter()
                .map(|(k, v)| format!("{k}={}", num(*v)))
                .collect();
            lines.push(format!("finish {} {} seed {}", f.name, k.join(" "), f.seed));
        }
    }
    for r in m
        .info
        .relations
        .iter()
        .filter(|r| r.part_a == name || r.part_b == name)
    {
        let free = match (&r.free_kind, &r.free_axis) {
            (Some(k), Some((o, a))) => format!(
                " free {k} about {} axis {}",
                v3(Vec3::from_array(*o)),
                v3(Vec3::from_array(*a))
            ),
            _ => String::new(),
        };
        let rng = r
            .range
            .map(|(a, b)| format!(" range {}..{}", num(a), num(b)))
            .unwrap_or_default();
        lines.push(format!(
            "{} {}.{} -> {}.{}{free}{rng} (line {})",
            r.kind, r.part_a, r.connector_a, r.part_b, r.connector_b, r.line
        ));
    }
    (
        lines,
        json!({"part": name, "hard_edges": ef.hard, "min_round": ef.min_round, "connectors": info.map(|i| &i.connectors), "how": "exact; min_round estimated"}),
    )
}

/// A plane section through every part (or one): loops with area and size; nested loops give
/// the wall thickness there.
pub fn section_text(m: &Model, part: Option<&str>, axis: char, at: f64) -> (Vec<String>, Value) {
    let n = match axis {
        'x' => Vec3::X,
        'y' => Vec3::Y,
        _ => Vec3::Z,
    };
    let mut lines = vec![format!("section {axis}={} ({})", num(at), m.unit)];
    let mut j = Vec::new();
    for p in m.parts.iter().filter(|p| part.is_none_or(|q| q == p.name)) {
        let segs = section(&p.soup, n, at);
        if segs.is_empty() {
            continue;
        }
        let lps = loops(&segs, 1e-7 * m.diag());
        let mut items = Vec::new();
        let mut lj = Vec::new();
        for lp in &lps {
            let (a, lo, hi) = loop_area(lp, axis);
            items.push(format!(
                "{}x{} area {}",
                num(hi.0 - lo.0),
                num(hi.1 - lo.1),
                num(a.abs())
            ));
            lj.push(
                json!({"area": a.abs(), "size": [hi.0 - lo.0, hi.1 - lo.1], "points": lp.len()}),
            );
        }
        let mut wall = String::new();
        if lps.len() == 2 {
            // Distance from inner loop points to the outer loop polyline.
            let (a0, _, _) = loop_area(&lps[0], axis);
            let (a1, _, _) = loop_area(&lps[1], axis);
            let (outer, inner) = if a0.abs() >= a1.abs() {
                (&lps[0], &lps[1])
            } else {
                (&lps[1], &lps[0])
            };
            let d: Vec<f64> = inner.iter().map(|&q| dist_to_poly(q, outer)).collect();
            let mn = d.iter().cloned().fold(f64::INFINITY, f64::min);
            let mx = d.iter().cloned().fold(0.0, f64::max);
            wall = format!(" wall {}..{}", num(mn), num(mx));
        }
        lines.push(format!(
            "{}: {} loop{} {}{wall}",
            p.name,
            lps.len(),
            if lps.len() == 1 { "" } else { "s" },
            items.join("; ")
        ));
        j.push(json!({"part": p.name, "loops": lj, "how": "exact"}));
    }
    if lines.len() == 1 {
        lines.push("nothing at this plane".into());
    }
    (
        lines,
        json!({"axis": axis.to_string(), "at": at, "parts": j}),
    )
}

fn loop_area(lp: &[Vec3], axis: char) -> (f64, (f64, f64), (f64, f64)) {
    let pr = |p: Vec3| match axis {
        'x' => (p.y, p.z),
        'y' => (p.x, p.z),
        _ => (p.x, p.y),
    };
    let mut a = 0.0;
    let mut lo = (f64::INFINITY, f64::INFINITY);
    let mut hi = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for i in 0..lp.len() {
        let (p, q) = (pr(lp[i]), pr(lp[(i + 1) % lp.len()]));
        a += p.0 * q.1 - q.0 * p.1;
        lo = (lo.0.min(p.0), lo.1.min(p.1));
        hi = (hi.0.max(p.0), hi.1.max(p.1));
    }
    (a * 0.5, lo, hi)
}

fn dist_to_poly(q: Vec3, lp: &[Vec3]) -> f64 {
    let mut best = f64::INFINITY;
    for i in 0..lp.len() {
        let (a, b) = (lp[i], lp[(i + 1) % lp.len()]);
        let ab = b - a;
        let t = ((q - a).dot(ab) / ab.len_sq().max(1e-300)).clamp(0.0, 1.0);
        best = best.min((a + ab * t - q).len());
    }
    best
}

/// Distance between two parts.
pub fn dist_text(m: &Model, a: &str, b: &str) -> Result<(Vec<String>, Value), String> {
    let pa = m.part(a).ok_or(format!("no part '{a}'"))?;
    let pb = m.part(b).ok_or(format!("no part '{b}'"))?;
    let (g, p, q) = gap(&pa.soup, &pb.soup, 11).ok_or("empty part")?;
    let w = contact_word(g, contact_tol(m));
    Ok((
        vec![format!(
            "{a} to {b}: {w} {} between {} and {}",
            m.unit,
            v3(p),
            v3(q)
        )],
        json!({"a": a, "b": b, "distance": g, "point_a": p.to_array(), "point_b": q.to_array(), "how": "estimated:surface_samples"}),
    ))
}

pub fn part_geo_mass(m: &Model, p: &PartGeo) -> Option<f64> {
    m.mass_kg(p)
}
