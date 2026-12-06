//! Broadphase over axis-aligned boxes: sweep and prune with a persistent sort order (insertion
//! sort from the previous pass, so coherent motion costs O(n)) for small scenes, and a uniform
//! grid (spatial hashing, Teschner et al., VMV 2003: cell size from the boxes' mean extent) for
//! scenes of [`GRID_MIN`] boxes or more, where one sweep axis leaves O(n²/L) overlap tests.
//! Both return the same overlapping pairs in increasing `(i, j)` order.

use crate::math::V3;

/// Sweep-and-prune state.
#[derive(Clone, Debug, Default)]
pub struct Sap {
    order: Vec<u32>,
    axis: usize,
    // boxes copied in sweep order (sequential memory access in the inner loop)
    slo: Vec<[f64; 4]>,
    shi: Vec<[f64; 3]>,
    /// Number of box-pair overlap tests in the last pass.
    pub tests: usize,
    // uniform grid scratch: (cell key, box), first cell per box, oversized boxes
    cells: Vec<(u64, u32)>,
    first: Vec<[u32; 3]>,
    large: Vec<u32>,
    /// Use the grid from this many boxes on (`usize::MAX`: never).
    pub grid_min: usize,
}

/// Default number of boxes from which the uniform grid replaces the sweep. Measured on the
/// mixed-primitive scenes (bench/world/collide/RESULTS.md): at 10³ bodies the sweep is faster
/// (broadphase 404 vs 473 µs), at 10⁴ the grid (6.3 vs 10.7 ms); the crossover in between is
/// not measured.
pub const GRID_MIN: usize = 4096;
/// A box covering more cells than this is tested against every other box instead.
const MAX_CELLS: usize = 64;

impl Sap {
    /// Overlapping pairs `(i, j)`, `i < j`, of the boxes `lo[k]..hi[k]`, appended to `out` in
    /// increasing `(i, j)` order. `hi` may be infinite.
    pub fn pairs(&mut self, lo: &[V3], hi: &[V3], out: &mut Vec<(u32, u32)>) {
        let n = lo.len();
        out.clear();
        self.tests = 0;
        if n < 2 {
            return;
        }
        let gmin = if self.grid_min == 0 {
            GRID_MIN
        } else {
            self.grid_min
        };
        if n >= gmin && self.grid(lo, hi, out) {
            return;
        }
        // sweep axis: the largest spread of box centres (finite boxes only)
        let mut mean = [0.0; 3];
        let mut cnt = 0.0;
        for k in 0..n {
            for c in 0..3 {
                let m = 0.5 * (lo[k][c] + hi[k][c]);
                if m.is_finite() {
                    mean[c] += m;
                }
            }
            cnt += 1.0;
        }
        for m in &mut mean {
            *m /= cnt;
        }
        let mut var = [0.0; 3];
        for k in 0..n {
            for c in 0..3 {
                let m = 0.5 * (lo[k][c] + hi[k][c]);
                if m.is_finite() {
                    var[c] += (m - mean[c]) * (m - mean[c]);
                }
            }
        }
        let axis = if var[0] >= var[1] && var[0] >= var[2] {
            0
        } else if var[1] >= var[2] {
            1
        } else {
            2
        };
        if self.order.len() != n || axis != self.axis {
            // rebuilt in place (no allocation once the capacity is reached); the unstable sort
            // does not allocate, and the index tie-break makes its order total and deterministic
            self.order.clear();
            self.order.extend(0..n as u32);
            self.axis = axis;
            let a = axis;
            self.order.sort_unstable_by(|&x, &y| {
                lo[x as usize][a]
                    .total_cmp(&lo[y as usize][a])
                    .then(x.cmp(&y))
            });
        } else {
            // insertion sort from the previous order: O(n) for coherent motion
            let a = axis;
            let key = |i: u32| (lo[i as usize][a], i);
            for i in 1..n {
                let mut j = i;
                while j > 0 && {
                    let (k0, i0) = key(self.order[j - 1]);
                    let (k1, i1) = key(self.order[j]);
                    k0 > k1 || (k0 == k1 && i0 > i1)
                } {
                    self.order.swap(j - 1, j);
                    j -= 1;
                }
            }
        }
        let a = axis;
        let (b, c) = ((a + 1) % 3, (a + 2) % 3);
        self.slo.clear();
        self.shi.clear();
        for &k in &self.order {
            let k = k as usize;
            self.slo.push([lo[k][a], lo[k][b], lo[k][c], k as f64]);
            self.shi.push([hi[k][a], hi[k][b], hi[k][c]]);
        }
        let (slo, shi) = (&self.slo, &self.shi);
        let mut tests = 0usize;
        for x in 0..n {
            let (hx, lx) = (shi[x], slo[x]);
            for y in x + 1..n {
                let ly = slo[y];
                if ly[0] > hx[0] {
                    break;
                }
                tests += 1;
                let hy = shi[y];
                if ly[1] <= hx[1] && lx[1] <= hy[1] && ly[2] <= hx[2] && lx[2] <= hy[2] {
                    let (i, j) = (lx[3] as u32, ly[3] as u32);
                    out.push(if i < j { (i, j) } else { (j, i) });
                }
            }
        }
        self.tests = tests;
        out.sort_unstable();
    }

    /// Uniform-grid pass; `false` (nothing written) when the scene does not fit the grid's key
    /// range, and the sweep is used instead.
    fn grid(&mut self, lo: &[V3], hi: &[V3], out: &mut Vec<(u32, u32)>) -> bool {
        let n = lo.len();
        let finite = |k: usize| (0..3).all(|c| lo[k][c].is_finite() && hi[k][c].is_finite());
        let empty = |k: usize| {
            (0..3).any(|c| {
                !matches!(
                    lo[k][c].partial_cmp(&hi[k][c]),
                    Some(std::cmp::Ordering::Less | std::cmp::Ordering::Equal)
                )
            })
        };
        // cell size: twice the mean largest extent of the finite boxes; origin: their minimum
        let (mut sum, mut cnt) = (0.0, 0usize);
        let mut org = [f64::INFINITY; 3];
        let mut top = [f64::NEG_INFINITY; 3];
        for k in 0..n {
            if empty(k) || !finite(k) {
                continue;
            }
            let e = (hi[k][0] - lo[k][0])
                .max(hi[k][1] - lo[k][1])
                .max(hi[k][2] - lo[k][2]);
            sum += e;
            cnt += 1;
            for c in 0..3 {
                org[c] = org[c].min(lo[k][c]);
                top[c] = top[c].max(hi[k][c]);
            }
        }
        if cnt < 2 {
            return false;
        }
        let size = (2.0 * sum / cnt as f64).max(1e-300);
        const BITS: u32 = 21;
        if (0..3).any(|c| (top[c] - org[c]) / size >= (1u64 << BITS) as f64 - 2.0) {
            return false;
        }
        let cell = |x: f64, c: usize| ((x - org[c]) / size).floor().max(0.0) as u32;
        let key =
            |i: u32, j: u32, k: u32| ((i as u64) << (2 * BITS)) | ((j as u64) << BITS) | k as u64;
        self.cells.clear();
        self.large.clear();
        self.first.clear();
        self.first.resize(n, [0; 3]);
        for k in 0..n {
            if empty(k) {
                continue;
            }
            if !finite(k) {
                self.large.push(k as u32);
                continue;
            }
            let a = [cell(lo[k][0], 0), cell(lo[k][1], 1), cell(lo[k][2], 2)];
            let b = [cell(hi[k][0], 0), cell(hi[k][1], 1), cell(hi[k][2], 2)];
            let count = (b[0] - a[0] + 1) as usize
                * (b[1] - a[1] + 1) as usize
                * (b[2] - a[2] + 1) as usize;
            if count > MAX_CELLS {
                self.large.push(k as u32);
                continue;
            }
            self.first[k] = a;
            for i in a[0]..=b[0] {
                for j in a[1]..=b[1] {
                    for l in a[2]..=b[2] {
                        self.cells.push((key(i, j, l), k as u32));
                    }
                }
            }
        }
        self.cells.sort_unstable();
        let overlap =
            |x: usize, y: usize| (0..3).all(|c| lo[x][c] <= hi[y][c] && lo[y][c] <= hi[x][c]);
        let mut tests = 0usize;
        let cells = &self.cells;
        let first = &self.first;
        let mut s0 = 0;
        while s0 < cells.len() {
            let mut s1 = s0 + 1;
            while s1 < cells.len() && cells[s1].0 == cells[s0].0 {
                s1 += 1;
            }
            let ck = cells[s0].0;
            for p in s0..s1 {
                for q in p + 1..s1 {
                    let (x, y) = (cells[p].1 as usize, cells[q].1 as usize);
                    // report a pair only in the first cell both boxes cover
                    let f = [
                        first[x][0].max(first[y][0]),
                        first[x][1].max(first[y][1]),
                        first[x][2].max(first[y][2]),
                    ];
                    if key(f[0], f[1], f[2]) != ck {
                        continue;
                    }
                    tests += 1;
                    if overlap(x, y) {
                        out.push(if x < y {
                            (x as u32, y as u32)
                        } else {
                            (y as u32, x as u32)
                        });
                    }
                }
            }
            s0 = s1;
        }
        // oversized or unbounded boxes against every other non-empty box
        for (li, &a) in self.large.iter().enumerate() {
            let a = a as usize;
            for k in 0..n {
                if k == a || empty(k) {
                    continue;
                }
                // a pair of two large boxes once
                if self.large[..li].contains(&(k as u32)) {
                    continue;
                }
                tests += 1;
                if overlap(a, k) {
                    out.push(if a < k {
                        (a as u32, k as u32)
                    } else {
                        (k as u32, a as u32)
                    });
                }
            }
        }
        self.tests = tests;
        out.sort_unstable();
        out.dedup();
        true
    }
}
