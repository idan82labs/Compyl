//! Contact-aware skinning: after dual-quaternion skinning, skin that has passed into another
//! part of the body is moved back to a shared contact surface, in the spirit of implicit
//! skinning (Vaillant et al., SIGGRAPH 2013: skin stops at the iso-surface where two parts
//! meet instead of interpenetrating).
//!
//! Method: a vertex is penetrating when a point 1 mm outside it is inside the posed body and
//! it was not already in contact at rest (asset creases). Its "far" surface is the nearest
//! triangle whose vertices were all ≥ 3 cm from it at rest, or ≥ 1.5 cm and of another body
//! segment (armpit, inner elbow) — the surface it went through.
//! Both sides move half-way toward each other's surface per iteration (they meet near the
//! middle, like two soft bodies pressed together), the displacement is smoothed over the
//! surrounding ring so no crease appears, and the half-steps run again to settle what the
//! smoothing reopened. Volume the overlap removes is put back as a bulge on the ring
//! around the contact (soft tissue displaced, not destroyed).

use crate::bvh::Bvh;
use crate::math::V3;
use crate::skin;

/// Settings of the contact pass.
#[derive(Clone, Copy, Debug)]
pub struct ContactOptions {
    /// Radius around the moved joint within which skin may be corrected, metres.
    pub radius: f64,
    pub iterations: usize,
    /// Laplacian smoothing passes on the displacement field.
    pub smooth: usize,
    /// Put the removed overlap volume back as a bulge around the contact.
    pub preserve_volume: bool,
}

impl Default for ContactOptions {
    fn default() -> Self {
        ContactOptions {
            radius: 0.35,
            iterations: 16,
            smooth: 6,
            preserve_volume: true,
        }
    }
}

/// Result of one contact pass.
#[derive(Clone, Debug)]
pub struct Contact {
    pub pos: Vec<V3>,
    /// Vertices moved by the projection (before smoothing).
    pub moved: usize,
    pub max_shift: f64,
}

/// One-ring neighbours from triangles.
pub fn neighbours(n: usize, tris: &[[u32; 3]]) -> Vec<Vec<u32>> {
    let mut nb: Vec<Vec<u32>> = vec![Vec::new(); n];
    for t in tris {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            if !nb[a as usize].contains(&b) {
                nb[a as usize].push(b);
            }
            if !nb[b as usize].contains(&a) {
                nb[b as usize].push(a);
            }
        }
    }
    nb
}

/// Vertices whose 1 mm outward offset is inside the body at rest (creases of the asset).
pub fn rest_creases(rest: &[V3], tris: &[[u32; 3]]) -> Vec<bool> {
    let bvh = Bvh::new(rest, tris);
    let n = skin::normals(rest, tris);
    (0..rest.len())
        .map(|v| bvh.inside(rest[v] + n[v] * 1e-3))
        .collect()
}

/// Penetrating vertices near `centre`: (vertex, far point, depth).
fn penetrators(
    rest: &[V3],
    pos: &[V3],
    tris: &[[u32; 3]],
    crease: &[bool],
    label: &[u8],
    centre: V3,
    radius: f64,
) -> Vec<(usize, V3, f64)> {
    let bvh = Bvh::new(pos, tris);
    let normals = skin::normals(pos, tris);
    let mut out = Vec::new();
    for v in 0..pos.len() {
        if crease[v] || (rest[v] - centre).length() > radius {
            continue;
        }
        if !bvh.inside(pos[v] + normals[v] * 1e-3) {
            continue;
        }
        let rv = rest[v];
        let lv = label[v];
        // The surface it went through: far at rest, or nearer but of another segment.
        let keep = |t: usize| {
            let tr = bvh.tri(t);
            let d = tr
                .iter()
                .map(|&u| (rest[u as usize] - rv).length())
                .fold(f64::INFINITY, f64::min);
            d >= 0.03 || (d >= 0.015 && tr.iter().all(|&u| label[u as usize] != lv))
        };
        if let Some((d, c, _)) = bvh.nearest(pos[v], &keep) {
            out.push((v, c, d));
        }
    }
    out
}

/// Penetrating vertices near `centre`: (vertex, far point, depth) — for diagnostics.
pub fn list(
    rest: &[V3],
    pos: &[V3],
    tris: &[[u32; 3]],
    crease: &[bool],
    label: &[u8],
    centre: V3,
    radius: f64,
) -> Vec<(usize, V3, f64)> {
    penetrators(rest, pos, tris, crease, label, centre, radius)
}

/// Deepest penetration (metres) near `centre`, excluding rest creases.
pub fn depth(
    rest: &[V3],
    pos: &[V3],
    tris: &[[u32; 3]],
    crease: &[bool],
    label: &[u8],
    centre: V3,
    radius: f64,
) -> f64 {
    penetrators(rest, pos, tris, crease, label, centre, radius)
        .iter()
        .map(|p| p.2)
        .fold(0.0, f64::max)
}

/// Resolve self-contact of a posed body near `centre`.
#[expect(
    clippy::too_many_arguments,
    reason = "per-figure arrays shared by every pose"
)]
pub fn resolve(
    rest: &[V3],
    posed: &[V3],
    tris: &[[u32; 3]],
    nb: &[Vec<u32>],
    crease: &[bool],
    label: &[u8],
    moving: &[bool],
    centre: V3,
    o: &ContactOptions,
) -> Contact {
    let v0 = crate::measure::volume(posed, tris);
    let mut pos = posed.to_vec();
    let mut moved = vec![false; pos.len()];
    let mut count = 0;
    // Both sides step half-way toward the surface they went through, until they meet.
    let step = |pos: &mut Vec<V3>, moved: &mut Vec<bool>, count: &mut usize| -> bool {
        let pen = penetrators(rest, pos, tris, crease, label, centre, o.radius);
        if pen.is_empty() {
            return false;
        }
        for (v, c, _) in pen {
            // Half-way plus 0.25 mm, so the two sides cross the middle and separate.
            let d = c - pos[v];
            let l = d.length();
            pos[v] += d * 0.5 + d.normalize_or(V3::Z) * (2.5e-4f64).min(l);
            if !moved[v] {
                moved[v] = true;
                *count += 1;
            }
        }
        true
    };
    for _ in 0..o.iterations {
        if !step(&mut pos, &mut moved, &mut count) {
            break;
        }
    }
    // Smooth the displacement field over the moved region and its 2-ring.
    let mut region = moved.clone();
    for _ in 0..2 {
        let cur = region.clone();
        for (v, r) in region.iter_mut().enumerate() {
            if !*r && nb[v].iter().any(|&u| cur[u as usize]) {
                *r = true;
            }
        }
    }
    let mut disp: Vec<V3> = pos.iter().zip(posed).map(|(a, b)| *a - *b).collect();
    for _ in 0..o.smooth {
        let prev = disp.clone();
        for v in 0..pos.len() {
            if !region[v] || moved[v] {
                continue;
            }
            let n = nb[v].len().max(1) as f64;
            let avg = nb[v].iter().fold(V3::ZERO, |s, &u| s + prev[u as usize]) / n;
            disp[v] = avg;
        }
    }
    for v in 0..pos.len() {
        pos[v] = posed[v] + disp[v];
    }
    // Smoothing can reopen small overlaps: settle again.
    for _ in 0..o.iterations {
        if !step(&mut pos, &mut moved, &mut count) {
            break;
        }
    }
    if o.preserve_volume && count > 0 {
        let lost = v0 - crate::measure::volume(&pos, tris);
        if lost > 0.0 {
            // Bulge: the ring around the contact (region minus moved), along the normal.
            let normals = skin::normals(&pos, tris);
            let ring: Vec<usize> = (0..pos.len()).filter(|&v| region[v] && !moved[v]).collect();
            // Area of the ring (one third of incident triangle areas per vertex).
            let mut area = vec![0.0f64; pos.len()];
            for t in tris {
                let a = (pos[t[1] as usize] - pos[t[0] as usize])
                    .cross(pos[t[2] as usize] - pos[t[0] as usize])
                    .length()
                    / 6.0;
                for &k in t {
                    area[k as usize] += a;
                }
            }
            let total: f64 = ring.iter().map(|&v| area[v]).sum();
            if total > 1e-9 {
                let h = lost / total;
                for &v in &ring {
                    pos[v] += normals[v] * h;
                }
            }
        }
    }
    // Where both sides keep pushing each other back (armpit), resolve one side at a time:
    // the moving limb's skin yields first, then whatever of the fixed side is still inside.
    for _ in 0..6 {
        let mut any = false;
        for side in [true, false] {
            let pen: Vec<(usize, V3, f64)> =
                penetrators(rest, &pos, tris, crease, label, centre, o.radius)
                    .into_iter()
                    .filter(|p| moving[p.0] == side)
                    .collect();
            for (v, c, _) in pen {
                let dir = (c - pos[v]).normalize_or(V3::Z);
                pos[v] = c + dir * 5e-4;
                any = true;
            }
        }
        if !any {
            break;
        }
    }
    let mut max_shift = 0.0f64;
    for v in 0..pos.len() {
        max_shift = max_shift.max((pos[v] - posed[v]).length());
    }
    Contact {
        pos,
        moved: count,
        max_shift,
    }
}

/// Signed fan volume of triangles `ids` seen from `o` (Σ a·(b×c)/6, vertices relative to `o`).
fn fan_volume(pos: &[V3], tris: &[[u32; 3]], ids: &[usize], o: V3) -> f64 {
    ids.iter()
        .map(|&t| {
            let [a, b, c] = tris[t].map(|k| pos[k as usize] - o);
            a.dot(b.cross(c)) / 6.0
        })
        .sum()
}

/// Local volume at a bent joint: the skin within `radius` of the joint (rest distance) moves
/// along its posed normals until the fan volume between the skin and the joint centre equals
/// its rest value **both within `radius` and within `radius / 2`** — soft tissue is displaced
/// at a bend, not created or destroyed, and conserving it at one scale alone just moves the
/// loss inward. Two displacement fields — a disc bump inside radius/2 and an annulus bump
/// between radius/2 and radius (none where `frozen`: the contact surface) — solved jointly by
/// three Newton steps on the analytic 2×2 derivative; each offset is capped at 4 cm. Returns
/// the two offsets.
pub fn restore_local_volume(
    rest: &[V3],
    pos: &mut [V3],
    tris: &[[u32; 3]],
    centre_rest: V3,
    centre_posed: V3,
    radius: f64,
    frozen: &[bool],
) -> [f64; 2] {
    let radii = [0.5 * radius, radius];
    let region = |r: f64| -> Vec<usize> {
        (0..tris.len())
            .filter(|&t| {
                let c = tris[t].iter().fold(V3::ZERO, |s, &k| s + rest[k as usize]) / 3.0;
                (c - centre_rest).length() < r
            })
            .collect()
    };
    let near = [region(radii[0]), region(radii[1])];
    if near[0].is_empty() || near[1].is_empty() {
        return [0.0; 2];
    }
    let v0 = [
        fan_volume(rest, tris, &near[0], centre_rest),
        fan_volume(rest, tris, &near[1], centre_rest),
    ];
    let normals = skin::normals(pos, tris);
    let mut w = [vec![0.0f64; pos.len()], vec![0.0f64; pos.len()]];
    // A disc field inside radius/2 and an annulus field between radius/2 and radius (each a
    // smooth bump vanishing at its edges), so the two volumes are nearly independent.
    for &t in &near[1] {
        for &k in &tris[t] {
            let k = k as usize;
            if frozen[k] {
                continue;
            }
            let d = (rest[k] - centre_rest).length() / radius;
            if d < 0.5 {
                w[0][k] = (1.0 - (2.0 * d).powi(2)).powi(2);
            } else if d < 1.0 {
                w[1][k] = (std::f64::consts::PI * (2.0 * d - 1.0)).sin().powi(2);
            }
        }
    }
    let base: Vec<V3> = pos.to_vec();
    let place = |pos: &mut [V3], s: [f64; 2]| {
        for (k, p) in pos.iter_mut().enumerate() {
            let a = w[0][k] * s[0] + w[1][k] * s[1];
            if a != 0.0 {
                *p = base[k] + normals[k] * a;
            }
        }
    };
    let mut s = [0.0f64; 2];
    for _ in 0..3 {
        place(pos, s);
        // J[i][j] = d V_i / d s_j = Σ_{v} w_j(v) n_v · ∂V_i/∂p_v; ∂/∂a of a·(b×c)/6 = (b×c)/6.
        let mut jac = [[0.0f64; 2]; 2];
        let mut res = [0.0f64; 2];
        for i in 0..2 {
            res[i] = fan_volume(pos, tris, &near[i], centre_posed) - v0[i];
            for &t in &near[i] {
                let [a, b, c] = tris[t].map(|k| pos[k as usize] - centre_posed);
                let g = [b.cross(c), c.cross(a), a.cross(b)];
                for (m, &k) in tris[t].iter().enumerate() {
                    let k = k as usize;
                    let gn = normals[k].dot(g[m]) / 6.0;
                    jac[i][0] += w[0][k] * gn;
                    jac[i][1] += w[1][k] * gn;
                }
            }
        }
        let det = jac[0][0] * jac[1][1] - jac[0][1] * jac[1][0];
        if det.abs() < 1e-18 {
            break;
        }
        let d0 = (jac[1][1] * res[0] - jac[0][1] * res[1]) / det;
        let d1 = (jac[0][0] * res[1] - jac[1][0] * res[0]) / det;
        s = [
            (s[0] - d0).clamp(-0.04, 0.04),
            (s[1] - d1).clamp(-0.04, 0.04),
        ];
    }
    place(pos, s);
    s
}
