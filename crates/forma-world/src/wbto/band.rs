//! Symmetric positive-definite banded matrices: lower-band storage and an in-place Cholesky
//! factorisation (Crout order, contiguous dot products), `O(n·w²)` for half-bandwidth `w`.

/// Lower band of a symmetric `n × n` matrix with half-bandwidth `w`.
#[derive(Clone, Debug)]
pub struct Band {
    pub n: usize,
    pub w: usize,
    /// Row `i` holds columns `i−w ..= i` (entries left of column 0 unused).
    pub data: Vec<f64>,
}

impl Band {
    pub fn new(n: usize, w: usize) -> Self {
        Self {
            n,
            w,
            data: vec![0.0; n * (w + 1)],
        }
    }

    #[inline]
    fn idx(&self, i: usize, j: usize) -> usize {
        // Column j of row i sits at offset j − (i − w) = j + w − i.
        i * (self.w + 1) + j + self.w - i
    }

    /// Entry `(i, j)`, `j ≤ i`, `i − j ≤ w`.
    #[inline]
    pub fn get(&self, i: usize, j: usize) -> f64 {
        self.data[self.idx(i, j)]
    }

    /// Add `v` to entry `(i, j)` of the symmetric matrix (either triangle).
    #[inline]
    pub fn add(&mut self, i: usize, j: usize, v: f64) {
        let (i, j) = if j > i { (j, i) } else { (i, j) };
        debug_assert!(i - j <= self.w, "outside the band: ({i}, {j}) w={}", self.w);
        let k = self.idx(i, j);
        self.data[k] += v;
    }

    pub fn clear(&mut self) {
        self.data.iter_mut().for_each(|x| *x = 0.0);
    }

    /// Diagonal entry.
    pub fn diag(&self, i: usize) -> f64 {
        self.get(i, i)
    }

    /// In-place Cholesky `A = L·Lᵀ`. `Err(i)` at the first non-positive pivot.
    pub fn cholesky(&mut self) -> Result<(), usize> {
        let (n, w) = (self.n, self.w);
        let stride = w + 1;
        for i in 0..n {
            let j0 = i.saturating_sub(w);
            for j in j0..=i {
                // k runs over max(i−w, j−w, 0) .. j, i.e. from j0 (since j ≥ j0 = i−w).
                let k0 = j0.max(j.saturating_sub(w));
                let len = j - k0;
                let ri = i * stride + k0 + w - i;
                let rj = j * stride + k0 + w - j;
                let s: f64 = {
                    let a = &self.data[ri..ri + len];
                    let b = &self.data[rj..rj + len];
                    dot(a, b)
                };
                let pos = i * stride + j + w - i;
                let v = self.data[pos] - s;
                if i == j {
                    if v <= 0.0 || !v.is_finite() {
                        return Err(i);
                    }
                    self.data[pos] = v.sqrt();
                } else {
                    let d = self.data[j * stride + w];
                    self.data[pos] = v / d;
                }
            }
        }
        Ok(())
    }

    /// Solve `L·Lᵀ x = b` with the factor from [`Band::cholesky`].
    pub fn solve(&self, b: &[f64]) -> Vec<f64> {
        let (n, w) = (self.n, self.w);
        let stride = w + 1;
        let mut y = b.to_vec();
        for i in 0..n {
            let k0 = i.saturating_sub(w);
            let ri = i * stride + k0 + w - i;
            let s = dot(&self.data[ri..ri + (i - k0)], &y[k0..i]);
            y[i] = (y[i] - s) / self.data[i * stride + w];
        }
        for i in (0..n).rev() {
            y[i] /= self.data[i * stride + w];
            let yi = y[i];
            let k0 = i.saturating_sub(w);
            let ri = i * stride + k0 + w - i;
            for (k, l) in (k0..i).zip(&self.data[ri..ri + (i - k0)]) {
                y[k] -= l * yi;
            }
        }
        y
    }
}

/// Dot product in four independent accumulators (vectorises).
#[inline]
pub fn dot(a: &[f64], b: &[f64]) -> f64 {
    let n = a.len().min(b.len());
    let (a, b) = (&a[..n], &b[..n]);
    let mut acc = [0.0f64; 4];
    let chunks = n / 4;
    for c in 0..chunks {
        let i = 4 * c;
        acc[0] += a[i] * b[i];
        acc[1] += a[i + 1] * b[i + 1];
        acc[2] += a[i + 2] * b[i + 2];
        acc[3] += a[i + 3] * b[i + 3];
    }
    let mut s = (acc[0] + acc[1]) + (acc[2] + acc[3]);
    for i in 4 * chunks..n {
        s += a[i] * b[i];
    }
    s
}

/// Dense symmetric positive-definite solve by Cholesky (row-major `n × n`), in place on a
/// copy; `None` if not positive definite.
pub fn chol_dense(a: &[f64], n: usize) -> Option<Vec<f64>> {
    let mut l = vec![0.0; n * n];
    for i in 0..n {
        for j in 0..=i {
            let s = dot(&l[i * n..i * n + j], &l[j * n..j * n + j]);
            let v = a[i * n + j] - s;
            if i == j {
                if v <= 0.0 || !v.is_finite() {
                    return None;
                }
                l[i * n + i] = v.sqrt();
            } else {
                l[i * n + j] = v / l[j * n + j];
            }
        }
    }
    Some(l)
}

/// Solve with a dense Cholesky factor from [`chol_dense`]; `b` is overwritten.
pub fn chol_solve(l: &[f64], n: usize, b: &mut [f64]) {
    for i in 0..n {
        let s = dot(&l[i * n..i * n + i], &b[..i]);
        b[i] = (b[i] - s) / l[i * n + i];
    }
    for i in (0..n).rev() {
        b[i] /= l[i * n + i];
        let bi = b[i];
        for k in 0..i {
            b[k] -= l[i * n + k] * bi;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn band_cholesky_matches_dense_solve() {
        let n = 37;
        let w = 5;
        let mut b = Band::new(n, w);
        let mut dense = vec![0.0; n * n];
        let mut seed = 1u64;
        let mut rnd = || {
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((seed >> 11) as f64 / (1u64 << 53) as f64) - 0.5
        };
        for i in 0..n {
            for j in i.saturating_sub(w)..=i {
                let v = if i == j { 10.0 + rnd() } else { rnd() };
                b.add(i, j, v);
                dense[i * n + j] = v;
                dense[j * n + i] = v;
            }
        }
        let rhs: Vec<f64> = (0..n).map(|i| (i as f64).sin()).collect();
        b.cholesky().expect("spd");
        let x = b.solve(&rhs);
        let l = chol_dense(&dense, n).expect("spd");
        let mut y = rhs;
        chol_solve(&l, n, &mut y);
        for i in 0..n {
            assert!((x[i] - y[i]).abs() < 1e-12, "{i}: {} vs {}", x[i], y[i]);
        }
    }
}
