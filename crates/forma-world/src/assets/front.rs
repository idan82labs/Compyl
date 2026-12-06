//! Front direction of an asset from its shape alone (never from the source's axes).
//!
//! Works on the solid voxel grid in the asset frame (Z up, default pose), over the four
//! horizontal sides `+x`, `−x`, `+y`, `−y`:
//!
//! 1. **Mirror symmetry**: IoU of the solid with its mirror image across the vertical plane
//!    through the bounding-box centre normal to X (`mirror_x`) and to Y (`mirror_y`), a
//!    mirrored voxel counting when it or a neighbour along the mirror axis is solid. Most
//!    objects with a front are left–right symmetric, so the front lies in the plane of the
//!    clearly better mirror: `mirror_x` better ⇒ the front is `±y`.
//! 2. **Access depth** (functional features): for each side, horizontal rays enter every
//!    voxel row of the object's silhouette seen from that side; the depth to the first
//!    solid voxel, as a share of the object's extent along the ray, is averaged. Seats,
//!    open shelves, knee space and handles make the front more open than the back (a
//!    backrest or back panel stops the rays at once).
//! 3. **Decision**: the more open side of the chosen axis (or of all four when neither
//!    mirror is clearly better), when it beats its opposite by ≥ [`MIN_OPEN_DIFF`];
//!    otherwise `none` (round, symmetric or featureless objects have no front).

use serde::{Deserialize, Serialize};

use super::voxel::{Grid, AIR};

/// A mirror is "clearly better" by this much IoU.
pub const MIN_MIRROR_DIFF: f64 = 0.03;
/// Least access-depth difference (share of the extent) between front and back.
pub const MIN_OPEN_DIFF: f64 = 0.02;

/// Measured front direction (asset frame).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct FrontRec {
    /// `+x`, `-x`, `+y`, `-y` or `none`.
    pub dir: String,
    /// Access-depth difference between the front and the opposite side (share of extent).
    pub margin: f64,
    pub mirror_x: f64,
    pub mirror_y: f64,
    /// Mean access depth from `+x`, `-x`, `+y`, `-y`.
    pub open: [f64; 4],
    pub how: String,
}

const SIDES: [&str; 4] = ["+x", "-x", "+y", "-y"];

/// Front direction of the filled grid.
pub fn front(g: &Grid) -> FrontRec {
    let [nx, ny, nz] = g.n;
    let solid = |x: usize, y: usize, z: usize| g.cell[g.idx(x, y, z)] != AIR;
    // Bounding box of the solid.
    let (mut lo, mut hi) = ([usize::MAX; 3], [0usize; 3]);
    let mut any = false;
    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                if solid(x, y, z) {
                    any = true;
                    for (k, v) in [x, y, z].into_iter().enumerate() {
                        lo[k] = lo[k].min(v);
                        hi[k] = hi[k].max(v);
                    }
                }
            }
        }
    }
    if !any {
        return FrontRec {
            dir: "none".into(),
            how: "empty grid".into(),
            ..Default::default()
        };
    }
    // 1. Mirror IoU.
    let mirror = |axis: usize| -> f64 {
        let (mut a, mut inter) = (0usize, 0usize);
        for z in lo[2]..=hi[2] {
            for y in lo[1]..=hi[1] {
                for x in lo[0]..=hi[0] {
                    if !solid(x, y, z) {
                        continue;
                    }
                    a += 1;
                    let mut p = [x, y, z];
                    let m = lo[axis] + hi[axis] - p[axis];
                    let hit = [m as i64 - 1, m as i64, m as i64 + 1].into_iter().any(|q| {
                        if q < lo[axis] as i64 || q > hi[axis] as i64 {
                            return false;
                        }
                        p[axis] = q as usize;
                        solid(p[0], p[1], p[2])
                    });
                    inter += usize::from(hit);
                }
            }
        }
        if a == 0 {
            0.0
        } else {
            inter as f64 / (2 * a - inter.min(a)) as f64
        }
    };
    let (mx, my) = (mirror(0), mirror(1));
    // 2. Access depth per side.
    let open_side = |axis: usize, from_hi: bool| -> f64 {
        let other = if axis == 0 { 1 } else { 0 };
        let ext = (hi[axis] - lo[axis] + 1) as f64;
        let (mut sum, mut n) = (0.0, 0usize);
        for z in lo[2]..=hi[2] {
            for w in lo[other]..=hi[other] {
                let at = |t: usize| {
                    let mut p = [0usize; 3];
                    p[axis] = t;
                    p[other] = w;
                    p[2] = z;
                    solid(p[0], p[1], p[2])
                };
                let first = if from_hi {
                    (lo[axis]..=hi[axis])
                        .rev()
                        .find(|&t| at(t))
                        .map(|t| hi[axis] - t)
                } else {
                    (lo[axis]..=hi[axis]).find(|&t| at(t)).map(|t| t - lo[axis])
                };
                if let Some(d) = first {
                    sum += d as f64 / ext;
                    n += 1;
                }
            }
        }
        if n == 0 {
            0.0
        } else {
            sum / n as f64
        }
    };
    let open = [
        open_side(0, true),
        open_side(0, false),
        open_side(1, true),
        open_side(1, false),
    ];
    let r4 = |v: f64| (v * 1e4).round() / 1e4;
    // 3. Decision.
    let axes: &[usize] = if mx - my >= MIN_MIRROR_DIFF {
        &[1]
    } else if my - mx >= MIN_MIRROR_DIFF {
        &[0]
    } else {
        &[0, 1]
    };
    let mut best: Option<(usize, f64)> = None;
    for &ax in axes {
        let (a, b) = (2 * ax, 2 * ax + 1);
        let (k, d) = if open[a] >= open[b] {
            (a, open[a] - open[b])
        } else {
            (b, open[b] - open[a])
        };
        if best.is_none_or(|(_, bd)| d > bd) {
            best = Some((k, d));
        }
    }
    let (k, d) = best.unwrap_or((0, 0.0));
    let how = format!(
        "shape: mirror {} + access depth",
        match axes {
            [1] => "x (front on y)",
            [0] => "y (front on x)",
            _ => "unclear (all sides)",
        }
    );
    FrontRec {
        dir: if d >= MIN_OPEN_DIFF {
            SIDES[k].into()
        } else {
            "none".into()
        },
        margin: r4(d),
        mirror_x: r4(mx),
        mirror_y: r4(my),
        open: open.map(r4),
        how,
    }
}
