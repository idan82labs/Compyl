//! Planar helpers: convex hull and signed distance to it (positive inside).

/// A 2-D point.
pub type P2 = [f64; 2];

fn cross(o: P2, a: P2, b: P2) -> f64 {
    (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
}

/// Convex hull, counter-clockwise, without collinear points (Andrew's monotone chain).
pub fn hull(points: &[P2]) -> Vec<P2> {
    let mut pts: Vec<P2> = points.to_vec();
    pts.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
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
