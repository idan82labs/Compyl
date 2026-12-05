//! Regularised non-negative least squares for 6-D wrenches (R3 §5.3):
//! `min_{λ ≥ 0} ‖Gλ − w‖² + ε‖λ‖²`, Lawson–Hanson active set on the normal equations.
//! Deterministic: fixed pivot order, at most `3K` outer iterations.

/// One generator column `[force; moment]` in normalised units.
pub type Col = [f64; 6];

/// Solution of one NNLS problem.
#[derive(Clone, Debug)]
pub struct Solution {
    pub lambda: Vec<f64>,
    /// `w − Gλ`.
    pub residual: [f64; 6],
}

impl Solution {
    pub fn residual_norm(&self) -> f64 {
        self.residual.iter().map(|r| r * r).sum::<f64>().sqrt()
    }
}

/// Solve `min ‖Gλ − w‖² + eps‖λ‖²` with `λ ≥ 0`.
pub fn solve(cols: &[Col], w: &[f64; 6], eps: f64) -> Solution {
    let k = cols.len();
    if k == 0 {
        return Solution {
            lambda: Vec::new(),
            residual: *w,
        };
    }
    // Q = GᵀG + εI, r = Gᵀw.
    let mut q = vec![0.0; k * k];
    let mut r = vec![0.0; k];
    for i in 0..k {
        r[i] = dot6(&cols[i], w);
        for j in i..k {
            let v = dot6(&cols[i], &cols[j]) + if i == j { eps } else { 0.0 };
            q[i * k + j] = v;
            q[j * k + i] = v;
        }
    }
    let mut lambda = vec![0.0; k];
    let mut passive = vec![false; k];
    // KKT tolerance. With the ε regulariser a duplicate of an active generator has gradient
    // ε·λ ≈ 1e-7; a looser tolerance keeps the active set small (and the solve fast) at a
    // residual accuracy far below the metrics' 1e-2 resolution.
    let tol = 1e-6;
    for _ in 0..3 * k {
        // Gradient of the negative objective: r − Qλ.
        let grad: Vec<f64> = (0..k)
            .map(|i| r[i] - (0..k).map(|j| q[i * k + j] * lambda[j]).sum::<f64>())
            .collect();
        let mut best = None;
        for i in 0..k {
            if !passive[i] && grad[i] > tol && best.is_none_or(|b: usize| grad[i] > grad[b]) {
                best = Some(i);
            }
        }
        let Some(add) = best else { break };
        passive[add] = true;
        // Inner loop: keep the passive solution feasible.
        for _ in 0..k {
            let p: Vec<usize> = (0..k).filter(|&i| passive[i]).collect();
            let z = solve_sub(&q, &r, k, &p);
            if z.iter().all(|&v| v > 0.0) {
                for (idx, &i) in p.iter().enumerate() {
                    lambda[i] = z[idx];
                }
                break;
            }
            let mut alpha = f64::INFINITY;
            for (idx, &i) in p.iter().enumerate() {
                if z[idx] <= 0.0 {
                    let denom = lambda[i] - z[idx];
                    let a = if denom > 0.0 { lambda[i] / denom } else { 0.0 };
                    alpha = alpha.min(a);
                }
            }
            if !alpha.is_finite() {
                alpha = 0.0;
            }
            for (idx, &i) in p.iter().enumerate() {
                lambda[i] += alpha * (z[idx] - lambda[i]);
                if lambda[i] <= 1e-15 {
                    lambda[i] = 0.0;
                    passive[i] = false;
                }
            }
        }
    }
    let mut residual = *w;
    for (c, &l) in cols.iter().zip(&lambda) {
        for (ri, ci) in residual.iter_mut().zip(c) {
            *ri -= ci * l;
        }
    }
    Solution { lambda, residual }
}

fn dot6(a: &Col, b: &[f64; 6]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// Solve `Q[P,P] z = r[P]` by Gaussian elimination with partial pivoting.
fn solve_sub(q: &[f64], r: &[f64], k: usize, p: &[usize]) -> Vec<f64> {
    let m = p.len();
    let mut a = vec![0.0; m * (m + 1)];
    for (ii, &i) in p.iter().enumerate() {
        for (jj, &j) in p.iter().enumerate() {
            a[ii * (m + 1) + jj] = q[i * k + j];
        }
        a[ii * (m + 1) + m] = r[i];
    }
    let w = m + 1;
    for col in 0..m {
        let mut piv = col;
        for row in col + 1..m {
            if a[row * w + col].abs() > a[piv * w + col].abs() {
                piv = row;
            }
        }
        if piv != col {
            for c in 0..w {
                a.swap(col * w + c, piv * w + c);
            }
        }
        let d = a[col * w + col];
        if d.abs() < 1e-300 {
            continue;
        }
        for row in col + 1..m {
            let f = a[row * w + col] / d;
            if f != 0.0 {
                for c in col..w {
                    a[row * w + c] -= f * a[col * w + c];
                }
            }
        }
    }
    let mut z = vec![0.0; m];
    for row in (0..m).rev() {
        let mut s = a[row * w + m];
        for c in row + 1..m {
            s -= a[row * w + c] * z[c];
        }
        let d = a[row * w + row];
        z[row] = if d.abs() < 1e-300 { 0.0 } else { s / d };
    }
    z
}
