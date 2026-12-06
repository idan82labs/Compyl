//! Small dense linear algebra for the kinematic solver: a row-major matrix, a one-sided
//! Jacobi SVD (Hestenes 1958; Demmel & Veselić 1992 for its accuracy), the truncated
//! pseudo-inverse solve that gives minimum-norm Gauss–Newton steps, numerical rank and
//! null space, and a greedy row-independence test that names redundant constraints.
//!
//! Everything is sequential f64 in a fixed order, so results are bit-identical run to run.

/// Row-major dense matrix.
#[derive(Clone, Debug, PartialEq)]
pub struct Mat {
    pub rows: usize,
    pub cols: usize,
    pub d: Vec<f64>,
}

impl Mat {
    pub fn zeros(rows: usize, cols: usize) -> Self {
        Self {
            rows,
            cols,
            d: vec![0.0; rows * cols],
        }
    }
    pub fn identity(n: usize) -> Self {
        let mut m = Self::zeros(n, n);
        for i in 0..n {
            m.d[i * n + i] = 1.0;
        }
        m
    }
    #[inline]
    pub fn at(&self, r: usize, c: usize) -> f64 {
        self.d[r * self.cols + c]
    }
    #[inline]
    pub fn set(&mut self, r: usize, c: usize, v: f64) {
        self.d[r * self.cols + c] = v;
    }
    #[inline]
    pub fn add(&mut self, r: usize, c: usize, v: f64) {
        self.d[r * self.cols + c] += v;
    }
    pub fn row(&self, r: usize) -> &[f64] {
        &self.d[r * self.cols..(r + 1) * self.cols]
    }
    /// Keeps only the given columns, in order.
    pub fn select_cols(&self, cols: &[usize]) -> Mat {
        let mut m = Mat::zeros(self.rows, cols.len());
        for r in 0..self.rows {
            for (k, &c) in cols.iter().enumerate() {
                m.d[r * cols.len() + k] = self.at(r, c);
            }
        }
        m
    }
    /// Keeps only the given rows, in order.
    pub fn select_rows(&self, rows: &[usize]) -> Mat {
        let mut m = Mat::zeros(rows.len(), self.cols);
        for (k, &r) in rows.iter().enumerate() {
            m.d[k * self.cols..(k + 1) * self.cols].copy_from_slice(self.row(r));
        }
        m
    }
}

/// Thin SVD `A = U·diag(s)·Vᵀ` with `U` m×n (columns of zero singular values are zero),
/// `s` length n (not sorted), `V` n×n orthogonal.
#[derive(Clone, Debug)]
pub struct Svd {
    pub u: Mat,
    pub s: Vec<f64>,
    pub v: Mat,
}

/// One-sided Jacobi SVD of an m×n matrix (any shape).
pub fn svd(a: &Mat) -> Svd {
    let (m, n) = (a.rows, a.cols);
    // Work on columns: store U column-major for cache-friendly column ops.
    let mut u = vec![0.0; m * n];
    for r in 0..m {
        for c in 0..n {
            u[c * m + r] = a.at(r, c);
        }
    }
    let mut v = vec![0.0; n * n];
    for i in 0..n {
        v[i * n + i] = 1.0;
    }
    let eps = 1e-15;
    for _sweep in 0..80 {
        let mut rotated = false;
        for i in 0..n {
            for j in (i + 1)..n {
                let (mut alpha, mut beta, mut gamma) = (0.0, 0.0, 0.0);
                for r in 0..m {
                    let x = u[i * m + r];
                    let y = u[j * m + r];
                    alpha += x * x;
                    beta += y * y;
                    gamma += x * y;
                }
                if gamma == 0.0 || gamma.abs() <= eps * (alpha * beta).sqrt() {
                    continue;
                }
                rotated = true;
                let zeta = (beta - alpha) / (2.0 * gamma);
                let t = zeta.signum() / (zeta.abs() + (1.0 + zeta * zeta).sqrt());
                let t = if zeta == 0.0 { 1.0 } else { t };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = c * t;
                for r in 0..m {
                    let x = u[i * m + r];
                    let y = u[j * m + r];
                    u[i * m + r] = c * x - s * y;
                    u[j * m + r] = s * x + c * y;
                }
                for r in 0..n {
                    let x = v[r * n + i];
                    let y = v[r * n + j];
                    v[r * n + i] = c * x - s * y;
                    v[r * n + j] = s * x + c * y;
                }
            }
        }
        if !rotated {
            break;
        }
    }
    let mut s = vec![0.0; n];
    let mut um = Mat::zeros(m, n);
    for c in 0..n {
        let norm = (0..m)
            .map(|r| u[c * m + r] * u[c * m + r])
            .sum::<f64>()
            .sqrt();
        s[c] = norm;
        if norm > 0.0 {
            for r in 0..m {
                um.d[r * n + c] = u[c * m + r] / norm;
            }
        }
    }
    Svd {
        u: um,
        s,
        v: Mat {
            rows: n,
            cols: n,
            d: v,
        },
    }
}

impl Svd {
    pub fn max_s(&self) -> f64 {
        self.s.iter().cloned().fold(0.0, f64::max)
    }
    /// Smallest singular value among the first min(m, n) (the others are structurally 0).
    pub fn min_s(&self, m: usize) -> f64 {
        let mut s = self.s.clone();
        s.sort_by(|a, b| b.total_cmp(a));
        let k = m.min(s.len());
        if k == 0 {
            0.0
        } else {
            s[k - 1]
        }
    }
    /// Number of singular values above `tol`.
    pub fn rank(&self, tol: f64) -> usize {
        self.s.iter().filter(|&&x| x > tol).count()
    }
    /// x = V·diag(1/s)·Uᵀ·b over singular values above `tol` (minimum-norm least squares).
    pub fn solve(&self, b: &[f64], tol: f64) -> Vec<f64> {
        let (m, n) = (self.u.rows, self.u.cols);
        let mut y = vec![0.0; n];
        for (k, yk) in y.iter_mut().enumerate() {
            if self.s[k] > tol {
                let mut acc = 0.0;
                for (r, br) in b.iter().enumerate().take(m) {
                    acc += self.u.d[r * n + k] * br;
                }
                *yk = acc / self.s[k];
            }
        }
        let mut x = vec![0.0; n];
        for (r, xr) in x.iter_mut().enumerate() {
            let mut acc = 0.0;
            for (k, yk) in y.iter().enumerate() {
                acc += self.v.d[r * n + k] * yk;
            }
            *xr = acc;
        }
        x
    }
    /// Orthonormal basis of the null space (columns of V with s ≤ tol), each of length n.
    pub fn null_space(&self, tol: f64) -> Vec<Vec<f64>> {
        let n = self.v.cols;
        (0..n)
            .filter(|&k| self.s[k] <= tol)
            .map(|k| (0..n).map(|r| self.v.d[r * n + k]).collect())
            .collect()
    }
}

/// Greedy independence in row order: returns, for each row, whether it adds rank to the rows
/// before it (modified Gram–Schmidt with one re-orthogonalisation; a row is dependent when
/// what is left of it is below `rel_tol` times its norm, or below `abs_tol`).
pub fn independent_rows(a: &Mat, rel_tol: f64, abs_tol: f64) -> Vec<bool> {
    let n = a.cols;
    let mut basis: Vec<Vec<f64>> = Vec::new();
    let mut out = Vec::with_capacity(a.rows);
    for r in 0..a.rows {
        let mut w = a.row(r).to_vec();
        let norm0 = w.iter().map(|x| x * x).sum::<f64>().sqrt();
        for _ in 0..2 {
            for b in &basis {
                let d: f64 = (0..n).map(|k| w[k] * b[k]).sum();
                for k in 0..n {
                    w[k] -= d * b[k];
                }
            }
        }
        let norm = w.iter().map(|x| x * x).sum::<f64>().sqrt();
        if norm > rel_tol * norm0 && norm > abs_tol {
            for x in &mut w {
                *x /= norm;
            }
            basis.push(w);
            out.push(true);
        } else {
            out.push(false);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn svd_reconstructs_and_ranks() {
        let mut a = Mat::zeros(4, 3);
        let vals = [1.0, 2.0, 3.0, 2.0, 4.0, 6.0, 0.5, -1.0, 2.0, 1.0, 0.0, 1.0];
        a.d.copy_from_slice(&vals);
        let s = svd(&a);
        for r in 0..4 {
            for c in 0..3 {
                let mut x = 0.0;
                for k in 0..3 {
                    x += s.u.at(r, k) * s.s[k] * s.v.at(c, k);
                }
                assert!((x - a.at(r, c)).abs() < 1e-12);
            }
        }
        assert_eq!(s.rank(1e-9), 3);
        let mut b = Mat::zeros(2, 3);
        b.d.copy_from_slice(&[1.0, 2.0, 3.0, 2.0, 4.0, 6.0]);
        assert_eq!(svd(&b).rank(1e-9), 1);
        assert_eq!(independent_rows(&b, 1e-9, 1e-12), vec![true, false]);
    }
}
