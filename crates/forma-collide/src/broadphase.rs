//! Sweep-and-prune over axis-aligned boxes, with a persistent sort order (insertion sort from
//! the previous pass, so coherent motion costs O(n)) and a stable output order.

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
}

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
}
