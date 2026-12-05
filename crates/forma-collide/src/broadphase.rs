//! Sweep-and-prune over axis-aligned boxes, with a persistent sort order (insertion sort from
//! the previous pass, so coherent motion costs O(n)) and a stable output order.

use crate::math::V3;

/// Sweep-and-prune state.
#[derive(Clone, Debug, Default)]
pub struct Sap {
    order: Vec<u32>,
    axis: usize,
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
            self.order = (0..n as u32).collect();
            self.axis = axis;
            let a = axis;
            self.order.sort_by(|&x, &y| lo[x as usize][a].total_cmp(&lo[y as usize][a]).then(x.cmp(&y)));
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
        for x in 0..n {
            let i = self.order[x] as usize;
            let hi_a = hi[i][a];
            for y in x + 1..n {
                let j = self.order[y] as usize;
                if lo[j][a] > hi_a {
                    break;
                }
                self.tests += 1;
                if lo[j][b] <= hi[i][b] && lo[i][b] <= hi[j][b] && lo[j][c] <= hi[i][c] && lo[i][c] <= hi[j][c] {
                    out.push(if i < j { (i as u32, j as u32) } else { (j as u32, i as u32) });
                }
            }
        }
        out.sort_unstable();
    }
}
