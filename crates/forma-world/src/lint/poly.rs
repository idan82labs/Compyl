//! Planar helpers: convex hull and signed distance to it (positive inside).

/// A 2-D point.
pub type P2 = [f64; 2];

fn cross(o: P2, a: P2, b: P2) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

/// Abscissae closer than this are one sort key in [`hull`], m.
const TIE: f64 = 1e-9;

/// Convex hull, counter-clockwise, without collinear points (Andrew's monotone chain).
pub fn hull(points: &[P2]) -> Vec<P2> {
    let mut pts: Vec<P2> = points.to_vec();
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    // Points whose abscissae agree to rounding (two heel points of a foot standing square to
    // the axis differ by ~1e-17) would otherwise arrive in arbitrary ordinate order; the chain
    // then walks that vertical run backwards and pops its true corner. Give each run of
    // near-equal abscissae one sort key, so ties are ordered by ordinate.
    if !pts.is_empty() {
        let mut key = Vec::with_capacity(pts.len());
        let mut rep = pts[0][0];
        for p in &pts {
            if p[0] - rep > TIE {
                rep = p[0];
            }
            key.push(rep);
        }
        let mut order: Vec<usize> = (0..pts.len()).collect();
        order.sort_by(|&i, &j| {
            key[i]
                .total_cmp(&key[j])
                .then(pts[i][1].total_cmp(&pts[j][1]))
        });
        pts = order.iter().map(|&i| pts[i]).collect();
    }
    pts.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-12 && (a[1] - b[1]).abs() < 1e-12);
    if pts.len() < 3 {
        return pts;
    }
    let mut lower: Vec<P2> = Vec::new();
    for &p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 1e-15
        {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<P2> = Vec::new();
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 1e-15
        {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

fn seg_dist(p: P2, a: P2, b: P2) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let ap = [p[0] - a[0], p[1] - a[1]];
    let l2 = ab[0] * ab[0] + ab[1] * ab[1];
    let t = if l2 > 0.0 {
        ((ap[0] * ab[0] + ap[1] * ab[1]) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let d = [ap[0] - t * ab[0], ap[1] - t * ab[1]];
    (d[0] * d[0] + d[1] * d[1]).sqrt()
}

/// Signed distance from `p` to the convex hull `h` (as returned by [`hull`]): positive
/// inside, negative outside. A hull of one or two points has no inside.
pub fn signed_distance(h: &[P2], p: P2) -> f64 {
    match h.len() {
        0 => f64::NEG_INFINITY,
        1 => -seg_dist(p, h[0], h[0]),
        2 => -seg_dist(p, h[0], h[1]),
        n => {
            let mut inside = true;
            let mut d = f64::INFINITY;
            for i in 0..n {
                let a = h[i];
                let b = h[(i + 1) % n];
                if cross(a, b, p) < 0.0 {
                    inside = false;
                }
                d = d.min(seg_dist(p, a, b));
            }
            if inside {
                d
            } else {
                -d
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two feet standing square: heel, ball and toe pairs tie on the fore-aft coordinate up to
    /// rounding. Whatever the rounding, the hull keeps the outer corners.
    #[test]
    fn hull_keeps_corners_when_abscissae_tie_to_rounding() {
        let xs = [0.0, 0.12, 0.18];
        let ys = [-0.12, -0.086, 0.086, 0.12];
        let mut state = 0x9E37_79B9_7F4A_7C15u64;
        for _ in 0..500 {
            let mut pts = Vec::new();
            for &x in &xs {
                for &y in &ys {
                    state = state
                        .wrapping_mul(6_364_136_223_846_793_005)
                        .wrapping_add(1_442_695_040_888_963_407);
                    let n = ((state >> 33) as f64 / f64::from(u32::MAX) - 0.25) * 4e-17;
                    pts.push([x + n, y]);
                }
            }
            let h = hull(&pts);
            assert_eq!(h.len(), 4, "{h:?}");
            for (cx, cy) in [(0.0, -0.12), (0.0, 0.12), (0.18, -0.12), (0.18, 0.12)] {
                assert!(
                    h.iter()
                        .any(|p| (p[0] - cx).abs() < 1e-12 && (p[1] - cy).abs() < 1e-12),
                    "corner ({cx}, {cy}) missing from {h:?}"
                );
            }
            // The centre is 9 cm inside along x and 12 cm along y.
            let d = signed_distance(&h, [0.09, 0.0]);
            assert!((d.abs() - 0.09).abs() < 1e-9, "{d}");
        }
    }
}
