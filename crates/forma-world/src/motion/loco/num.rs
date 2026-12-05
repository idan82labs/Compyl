//! Numerics of the locomotion core: uniform quintic B-splines, banded symmetric systems and a
//! small ADMM solver for least squares with per-sample convex constraints.
//!
//! * A trajectory is `x(t) = Σ B_i(t) a_i` with uniform knots (spacing `h`) and degree 5, so it
//!   is C⁴ in time by construction; values and derivatives are exact at any instant (the stage
//!   gates evaluate them at 1 kHz). Basis functions and derivatives: Piegl & Tiller, *The NURBS
//!   Book* (1997), algorithms A2.2/A2.3.
//! * Costs are quadratic in the coefficients and banded (bandwidth = degree), so one Cholesky
//!   factorisation of a band matrix solves them.
//! * Inequality constraints (ZMP inside a convex support polygon, height below a reach limit,
//!   bounded vertical acceleration) are imposed with ADMM in the OSQP splitting (Boyd et al.
//!   2011, §5; Stellato et al. 2020): the linear system is factorised once and each iteration
//!   is two band solves plus per-sample projections.

/// Degree of every spline in the core.
pub(crate) const DEG: usize = 5;

/// A uniform B-spline basis of degree [`DEG`] on `[0, t_end]`.
#[derive(Clone, Debug)]
pub(crate) struct Basis {
    pub h: f64,
    pub t_end: f64,
    /// Number of knot intervals covering `[0, t_end]`.
    pub m: usize,
    /// Number of coefficients (`m + DEG`).
    pub n: usize,
}

/// Nonzero basis values at one instant: coefficients `first..first + DEG + 1`, derivative
/// orders 0..=3 (`d[k][i]` = k-th derivative of basis `first + i`).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Row {
    pub first: usize,
    pub d: [[f64; DEG + 1]; 4],
}

impl Row {
    /// `Σ d[k][i] a[first + i]`.
    pub fn dot(&self, k: usize, a: &[f64]) -> f64 {
        (0..=DEG).map(|i| self.d[k][i] * a[self.first + i]).sum()
    }
}

impl Basis {
    pub fn new(t_end: f64, h: f64) -> Self {
        let m = ((t_end / h).ceil() as usize).max(1);
        Self {
            h,
            t_end,
            m,
            n: m + DEG,
        }
    }

    fn knot(&self, i: usize) -> f64 {
        (i as f64 - DEG as f64) * self.h
    }

    /// Values and derivatives (orders 0..=3) of the nonzero basis functions at `t`.
    pub fn row(&self, t: f64) -> Row {
        let p = DEG;
        let t = t.clamp(0.0, self.t_end);
        let j = ((t / self.h).floor() as usize).min(self.m - 1);
        let span = j + p;
        // A2.3: ndu holds the basis functions and knot differences.
        let mut ndu = [[0.0; DEG + 1]; DEG + 1];
        let mut left = [0.0; DEG + 1];
        let mut right = [0.0; DEG + 1];
        ndu[0][0] = 1.0;
        for jj in 1..=p {
            left[jj] = t - self.knot(span + 1 - jj);
            right[jj] = self.knot(span + jj) - t;
            let mut saved = 0.0;
            for r in 0..jj {
                ndu[jj][r] = right[r + 1] + left[jj - r];
                let tmp = ndu[r][jj - 1] / ndu[jj][r];
                ndu[r][jj] = saved + right[r + 1] * tmp;
                saved = left[jj - r] * tmp;
            }
            ndu[jj][jj] = saved;
        }
        let mut d = [[0.0; DEG + 1]; 4];
        for (jj, v) in d[0].iter_mut().enumerate() {
            *v = ndu[jj][p];
        }
        let nd = 3;
        let mut a = [[0.0; DEG + 1]; 2];
        for r in 0..=p {
            let (mut s1, mut s2) = (0usize, 1usize);
            a[0][0] = 1.0;
            for k in 1..=nd {
                let mut dd = 0.0;
                let rk = r as i64 - k as i64;
                let pk = p - k;
                if r >= k {
                    a[s2][0] = a[s1][0] / ndu[pk + 1][rk as usize];
                    dd = a[s2][0] * ndu[rk as usize][pk];
                }
                let j1 = if rk >= -1 { 1 } else { (-rk) as usize };
                let j2 = if (r as i64 - 1) <= pk as i64 {
                    k - 1
                } else {
                    p - r
                };
                for jj in j1..=j2 {
                    let idx = (rk + jj as i64) as usize;
                    a[s2][jj] = (a[s1][jj] - a[s1][jj - 1]) / ndu[pk + 1][idx];
                    dd += a[s2][jj] * ndu[idx][pk];
                }
                if r <= pk {
                    a[s2][k] = -a[s1][k - 1] / ndu[pk + 1][r];
                    dd += a[s2][k] * ndu[r][pk];
                }
                d[k][r] = dd;
                std::mem::swap(&mut s1, &mut s2);
            }
        }
        let mut f = p as f64;
        for (k, dk) in d.iter_mut().enumerate().skip(1) {
            for v in dk.iter_mut() {
                *v *= f;
            }
            f *= (p - k) as f64;
        }
        Row { first: j, d }
    }

    /// Gram matrix of the `k`-th derivative: `∫₀ᵀ B_i⁽ᵏ⁾ B_j⁽ᵏ⁾ dt` (3-point Gauss per knot
    /// interval: exact for k ≥ 3).
    pub fn gram(&self, k: usize, scale: f64, out: &mut Band) {
        let gp = [
            (0.5 - 0.5 * (0.6f64).sqrt(), 5.0 / 18.0),
            (0.5, 8.0 / 18.0),
            (0.5 + 0.5 * (0.6f64).sqrt(), 5.0 / 18.0),
        ];
        for j in 0..self.m {
            let a = j as f64 * self.h;
            let b = ((j + 1) as f64 * self.h).min(self.t_end);
            if b <= a {
                continue;
            }
            for (u, w) in gp {
                let r = self.row(a + u * (b - a));
                out.add_outer(&r, k, w * (b - a) * scale);
            }
        }
    }

    /// Least-squares coefficients of the spline through `(t, y)` samples with a small jerk
    /// penalty (`lambda` times the integral of the squared third derivative).
    pub fn fit(&self, ts: &[f64], ys: &[f64], lambda: f64) -> Vec<f64> {
        let mut a = Band::new(self.n);
        let mut q = vec![0.0; self.n];
        self.gram(3, lambda, &mut a);
        for (&t, &y) in ts.iter().zip(ys) {
            let r = self.row(t);
            a.add_outer(&r, 0, 1.0);
            for i in 0..=DEG {
                q[r.first + i] += r.d[0][i] * y;
            }
        }
        a.ridge(1e-12);
        a.solve(&q)
            .unwrap_or_else(|| vec![ys.first().copied().unwrap_or(0.0); self.n])
    }
}

/// Symmetric positive (semi)definite band matrix, half-bandwidth [`DEG`].
#[derive(Clone, Debug)]
pub(crate) struct Band {
    pub n: usize,
    /// `a[i][k]` = entry `(i, i + k)`.
    a: Vec<[f64; DEG + 1]>,
}

impl Band {
    pub fn new(n: usize) -> Self {
        Self {
            n,
            a: vec![[0.0; DEG + 1]; n],
        }
    }

    /// Adds `w · r⁽ᵏ⁾ r⁽ᵏ⁾ᵀ`.
    pub fn add_outer(&mut self, r: &Row, k: usize, w: f64) {
        self.add_vec(r.first, &r.d[k], w);
    }

    /// Adds `w · v vᵀ` for a dense window `v` starting at coefficient `first`.
    pub fn add_vec(&mut self, first: usize, v: &[f64; DEG + 1], w: f64) {
        for i in 0..=DEG {
            if v[i] == 0.0 {
                continue;
            }
            for j in i..=DEG {
                self.a[first + i][j - i] += w * v[i] * v[j];
            }
        }
    }

    pub fn ridge(&mut self, eps: f64) {
        for r in &mut self.a {
            r[0] += eps;
        }
    }

    /// Cholesky factor (in place on a copy) and solve; `None` if not positive definite.
    pub fn solve(&self, b: &[f64]) -> Option<Vec<f64>> {
        let f = self.factor()?;
        Some(f.solve(b))
    }

    pub fn factor(&self) -> Option<Chol> {
        let n = self.n;
        let mut l = vec![[0.0; DEG + 1]; n];
        // l[i][k] = L(i, i - k).
        for i in 0..n {
            for k in (0..=DEG.min(i)).rev() {
                let j = i - k;
                // L(i,j) = (A(i,j) − Σ_{p<j} L(i,p) L(j,p)) / L(j,j)
                let mut s = self.a[j][i - j];
                let lo = i.saturating_sub(DEG);
                for p in lo..j {
                    if j - p <= DEG {
                        s -= l[i][i - p] * l[j][j - p];
                    }
                }
                if k == 0 {
                    if s <= 0.0 || !s.is_finite() {
                        return None;
                    }
                    l[i][0] = s.sqrt();
                } else {
                    l[i][k] = s / l[j][0];
                }
            }
        }
        Some(Chol { n, l })
    }
}

/// Band Cholesky factor `L` (lower, half-bandwidth [`DEG`]).
#[derive(Clone, Debug)]
pub(crate) struct Chol {
    n: usize,
    l: Vec<[f64; DEG + 1]>,
}

impl Chol {
    pub fn solve(&self, b: &[f64]) -> Vec<f64> {
        let n = self.n;
        let mut y = b.to_vec();
        for i in 0..n {
            let mut s = y[i];
            for k in 1..=DEG.min(i) {
                s -= self.l[i][k] * y[i - k];
            }
            y[i] = s / self.l[i][0];
        }
        for i in (0..n).rev() {
            let mut s = y[i];
            for k in 1..=DEG.min(n - 1 - i) {
                s -= self.l[i + k][k] * y[i + k];
            }
            y[i] = s / self.l[i][0];
        }
        y
    }
}

/// A convex set a constrained sample must lie in.
#[derive(Clone, Debug)]
pub(crate) enum Set {
    /// `lo ≤ v ≤ hi` (one axis).
    Interval(f64, f64),
    /// Inside a convex polygon (two axes), counter-clockwise vertices.
    Poly(Vec<(f64, f64)>),
}

/// One constrained linear map of the coefficients: `v = Σ coef · a[first..] + off` per axis
/// (the same coefficients on every axis), required to lie in `set`.
#[derive(Clone, Debug)]
pub(crate) struct Con {
    pub first: usize,
    pub coef: [f64; DEG + 1],
    pub off: [f64; 2],
    pub set: Set,
}

/// Least squares `½ aᵀ P a + qᵀ a` per axis (same `P`, own `q`) subject to `Con`s, by ADMM.
pub(crate) struct Admm {
    pub dims: usize,
    pub p: Band,
    pub q: [Vec<f64>; 2],
    pub cons: Vec<Con>,
}

/// Result of [`Admm::solve`].
pub(crate) struct AdmmOut {
    pub a: [Vec<f64>; 2],
    pub iters: usize,
    /// Largest distance of a constrained value from its set at the end.
    pub viol: f64,
}

/// Closest point of a convex counter-clockwise polygon to `p` (itself when inside).
pub(crate) fn poly_project(poly: &[(f64, f64)], p: (f64, f64)) -> (f64, f64) {
    if poly.is_empty() {
        return p;
    }
    if poly.len() == 1 {
        return poly[0];
    }
    if poly_signed(poly, p) >= 0.0 {
        return p;
    }
    let mut best = (f64::INFINITY, p);
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l2 = dx * dx + dy * dy;
        let u = if l2 > 0.0 {
            (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let c = (a.0 + u * dx, a.1 + u * dy);
        let d = (c.0 - p.0).powi(2) + (c.1 - p.1).powi(2);
        if d < best.0 {
            best = (d, c);
        }
    }
    best.1
}

/// Signed distance to the boundary of a convex counter-clockwise polygon (positive inside).
pub(crate) fn poly_signed(poly: &[(f64, f64)], p: (f64, f64)) -> f64 {
    let n = poly.len();
    if n == 0 {
        return f64::NEG_INFINITY;
    }
    if n < 3 {
        let mut best = f64::INFINITY;
        for i in 0..n {
            let a = poly[i];
            let b = poly[(i + 1) % n];
            best = best.min(seg_dist(p, a, b));
        }
        return -best;
    }
    let mut inside = f64::INFINITY;
    let mut outside = false;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l = (dx * dx + dy * dy).sqrt();
        if l < 1e-12 {
            continue;
        }
        // Inward normal of a CCW edge is (−dy, dx).
        let s = ((p.0 - a.0) * (-dy) + (p.1 - a.1) * dx) / l;
        if s < 0.0 {
            outside = true;
        }
        inside = inside.min(s);
    }
    if !outside {
        return inside;
    }
    let mut best = f64::INFINITY;
    for i in 0..n {
        best = best.min(seg_dist(p, poly[i], poly[(i + 1) % n]));
    }
    -best
}

fn seg_dist(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let l2 = dx * dx + dy * dy;
    let u = if l2 > 0.0 {
        (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    ((a.0 + u * dx - p.0).powi(2) + (a.1 + u * dy - p.1).powi(2)).sqrt()
}

/// Convex hull (counter-clockwise, Andrew's monotone chain).
pub(crate) fn hull(mut p: Vec<(f64, f64)>) -> Vec<(f64, f64)> {
    p.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    p.dedup_by(|a, b| (a.0 - b.0).abs() < 1e-9 && (a.1 - b.1).abs() < 1e-9);
    if p.len() < 3 {
        return p;
    }
    let cross = |o: (f64, f64), a: (f64, f64), b: (f64, f64)| {
        (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0)
    };
    let mut lower: Vec<(f64, f64)> = Vec::new();
    for &q in &p {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], q) <= 0.0 {
            lower.pop();
        }
        lower.push(q);
    }
    let mut upper: Vec<(f64, f64)> = Vec::new();
    for &q in p.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], q) <= 0.0 {
            upper.pop();
        }
        upper.push(q);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// The polygon shrunk inward by `m` (Minkowski erosion of a convex polygon = intersection of
/// the edge half-planes moved inward). Empty when `m` exceeds its inradius.
pub(crate) fn shrink(poly: &[(f64, f64)], m: f64) -> Vec<(f64, f64)> {
    if poly.len() < 3 {
        return Vec::new();
    }
    let n = poly.len();
    // Start with a big box and clip by each moved half-plane.
    let (mut lo, mut hi) = (
        (f64::INFINITY, f64::INFINITY),
        (f64::NEG_INFINITY, f64::NEG_INFINITY),
    );
    for p in poly {
        lo = (lo.0.min(p.0), lo.1.min(p.1));
        hi = (hi.0.max(p.0), hi.1.max(p.1));
    }
    let mut cur = vec![
        (lo.0 - 1.0, lo.1 - 1.0),
        (hi.0 + 1.0, lo.1 - 1.0),
        (hi.0 + 1.0, hi.1 + 1.0),
        (lo.0 - 1.0, hi.1 + 1.0),
    ];
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let (dx, dy) = (b.0 - a.0, b.1 - a.1);
        let l = (dx * dx + dy * dy).sqrt();
        if l < 1e-12 {
            continue;
        }
        let nrm = (-dy / l, dx / l);
        let side = |p: (f64, f64)| (p.0 - a.0) * nrm.0 + (p.1 - a.1) * nrm.1 - m;
        let mut next = Vec::with_capacity(cur.len() + 1);
        for k in 0..cur.len() {
            let p = cur[k];
            let q = cur[(k + 1) % cur.len()];
            let (sp, sq) = (side(p), side(q));
            if sp >= 0.0 {
                next.push(p);
            }
            if (sp >= 0.0) != (sq >= 0.0) {
                let u = sp / (sp - sq);
                next.push((p.0 + u * (q.0 - p.0), p.1 + u * (q.1 - p.1)));
            }
        }
        cur = next;
        if cur.is_empty() {
            return cur;
        }
    }
    hull(cur)
}

impl Admm {
    pub fn new(dims: usize, n: usize) -> Self {
        Self {
            dims,
            p: Band::new(n),
            q: [vec![0.0; n], vec![0.0; n]],
            cons: Vec::new(),
        }
    }

    /// Adds `w · |row⁽ᵏ⁾ a − y|²` on every axis (`y` per axis).
    pub fn add_ls(&mut self, r: &Row, k: usize, w: f64, y: [f64; 2]) {
        self.p.add_outer(r, k, 2.0 * w);
        for (ax, &yv) in y.iter().enumerate().take(self.dims) {
            for i in 0..=DEG {
                self.q[ax][r.first + i] -= 2.0 * w * r.d[k][i] * yv;
            }
        }
    }

    /// Adds `w · |row⁽ᵏ⁾ a − y|² / |row⁽ᵏ⁾|²` (scale-free weight for derivative rows).
    pub fn add_ls_unit(&mut self, r: &Row, k: usize, w: f64, y: [f64; 2]) {
        let s2: f64 = r.d[k].iter().map(|x| x * x).sum::<f64>().max(1e-24);
        self.add_ls(r, k, w / s2, y);
    }

    /// Adds `w · |Σ coef a − y|²` for a dense coefficient window.
    pub fn add_ls_vec(&mut self, first: usize, coef: &[f64; DEG + 1], w: f64, y: [f64; 2]) {
        self.p.add_vec(first, coef, 2.0 * w);
        for (ax, &yv) in y.iter().enumerate().take(self.dims) {
            for (q, &c) in self.q[ax][first..=first + DEG].iter_mut().zip(coef) {
                *q -= 2.0 * w * c * yv;
            }
        }
    }

    fn project(&self, c: &Con, v: [f64; 2]) -> [f64; 2] {
        match &c.set {
            Set::Interval(lo, hi) => [v[0].clamp(*lo, *hi), v[1]],
            Set::Poly(p) => {
                let q = poly_project(p, (v[0], v[1]));
                [q.0, q.1]
            }
        }
    }

    fn apply(&self, c: &Con, a: &[Vec<f64>; 2]) -> [f64; 2] {
        let mut v = c.off;
        for (ax, vv) in v.iter_mut().enumerate().take(self.dims) {
            for i in 0..=DEG {
                *vv += c.coef[i] * a[ax][c.first + i];
            }
        }
        v
    }

    /// Solve with penalty `rho` (on constraint rows normalised to unit coefficient norm), at
    /// most `iters` iterations, stopping when every constrained value is within `tol` of its
    /// set and the dual residual is below `tol`. `rho` adapts every 50 iterations to balance
    /// the primal and dual residuals (OSQP's rule).
    pub fn solve(&self, rho: f64, iters: usize, tol: f64) -> Option<AdmmOut> {
        let n = self.p.n;
        // Normalised constraint rows: v' = v / s with s = |coef|.
        let cons: Vec<(Con, f64)> = self
            .cons
            .iter()
            .map(|c| {
                let s = c.coef.iter().map(|x| x * x).sum::<f64>().sqrt().max(1e-12);
                let mut coef = c.coef;
                for v in &mut coef {
                    *v /= s;
                }
                let set = match &c.set {
                    Set::Interval(lo, hi) => Set::Interval(lo / s, hi / s),
                    Set::Poly(p) => Set::Poly(p.iter().map(|q| (q.0 / s, q.1 / s)).collect()),
                };
                (
                    Con {
                        first: c.first,
                        coef,
                        off: [c.off[0] / s, c.off[1] / s],
                        set,
                    },
                    s,
                )
            })
            .collect();
        let factor = |rho: f64| -> Option<Chol> {
            let mut m = self.p.clone();
            for (c, _) in &cons {
                m.add_vec(c.first, &c.coef, rho);
            }
            m.ridge(1e-10);
            m.factor()
        };
        let mut rho = rho;
        let mut f = factor(rho)?;
        let alpha = 1.6;
        let nc = cons.len();
        let mut z = vec![[0.0; 2]; nc];
        let mut u = vec![[0.0; 2]; nc];
        let mut a = [vec![0.0; n], vec![0.0; n]];
        for (a, q) in a.iter_mut().zip(&self.q).take(self.dims) {
            let rhs: Vec<f64> = q.iter().map(|v| -v).collect();
            *a = f.solve(&rhs);
        }
        for (k, (c, _)) in cons.iter().enumerate() {
            z[k] = self.project(c, self.apply(c, &a));
        }
        let mut it = 0;
        let mut viol = f64::INFINITY;
        while it < iters {
            it += 1;
            for ax in 0..self.dims {
                let mut rhs: Vec<f64> = self.q[ax].iter().map(|v| -v).collect();
                for (k, (c, _)) in cons.iter().enumerate() {
                    let t = z[k][ax] - u[k][ax] - c.off[ax];
                    for i in 0..=DEG {
                        rhs[c.first + i] += rho * c.coef[i] * t;
                    }
                }
                a[ax] = f.solve(&rhs);
            }
            let mut rp: f64 = 0.0;
            let mut rd: f64 = 0.0;
            viol = 0.0;
            for (k, (c, s)) in cons.iter().enumerate() {
                let v = self.apply(c, &a);
                let mut vr = [0.0; 2];
                let mut w = [0.0; 2];
                for ax in 0..self.dims {
                    vr[ax] = alpha * v[ax] + (1.0 - alpha) * z[k][ax];
                    w[ax] = vr[ax] + u[k][ax];
                }
                let zn = self.project(c, w);
                let mut d2 = 0.0;
                for ax in 0..self.dims {
                    u[k][ax] += vr[ax] - zn[ax];
                    rp = rp.max((v[ax] - zn[ax]).abs() * s);
                    rd = rd.max((zn[ax] - z[k][ax]).abs() * s);
                }
                z[k] = zn;
                let pv = self.project(c, v);
                for ax in 0..self.dims {
                    d2 += (pv[ax] - v[ax]).powi(2);
                }
                viol = viol.max(d2.sqrt() * s);
            }
            if rp < tol && rd < tol {
                break;
            }
            if it % 50 == 0 && rd > 0.0 {
                let ratio = (rp / rd).sqrt();
                if !(0.2..=5.0).contains(&ratio) {
                    let nr = (rho * ratio).clamp(1e-6, 1e8);
                    for uk in &mut u {
                        for v in uk.iter_mut() {
                            *v *= rho / nr;
                        }
                    }
                    rho = nr;
                    f = factor(rho)?;
                }
            }
        }
        Some(AdmmOut { a, iters: it, viol })
    }
}

/// Symmetric positive-definite band matrix of any half-bandwidth (lower storage).
struct WideBand {
    n: usize,
    hb: usize,
    /// `l[i * (hb + 1) + k]` = entry `(i, i − k)`.
    l: Vec<f64>,
}

impl WideBand {
    fn new(n: usize, hb: usize) -> Self {
        Self {
            n,
            hb,
            l: vec![0.0; n * (hb + 1)],
        }
    }

    fn add(&mut self, i: usize, j: usize, v: f64) {
        let (i, j) = if i >= j { (i, j) } else { (j, i) };
        debug_assert!(i - j <= self.hb);
        self.l[i * (self.hb + 1) + (i - j)] += v;
    }

    /// In-place Cholesky factorisation; `false` if not positive definite.
    fn factor(&mut self) -> bool {
        let w = self.hb + 1;
        for i in 0..self.n {
            let lo = i.saturating_sub(self.hb);
            for j in lo..=i {
                let mut s = self.l[i * w + (i - j)];
                let plo = lo.max(j.saturating_sub(self.hb));
                for p in plo..j {
                    s -= self.l[i * w + (i - p)] * self.l[j * w + (j - p)];
                }
                if i == j {
                    if s <= 0.0 || !s.is_finite() {
                        return false;
                    }
                    self.l[i * w] = s.sqrt();
                } else {
                    self.l[i * w + (i - j)] = s / self.l[j * w];
                }
            }
        }
        true
    }

    fn solve(&self, b: &mut [f64]) {
        let w = self.hb + 1;
        for i in 0..self.n {
            let mut s = b[i];
            let p0 = i.saturating_sub(self.hb);
            for (p, bp) in b[p0..i].iter().enumerate() {
                s -= self.l[i * w + (i - p0 - p)] * bp;
            }
            b[i] = s / self.l[i * w];
        }
        for i in (0..self.n).rev() {
            let mut s = b[i];
            let r1 = (i + 1 + self.hb).min(self.n);
            for (r, br) in b[i + 1..r1].iter().enumerate() {
                s -= self.l[(i + 1 + r) * w + (r + 1)] * br;
            }
            b[i] = s / self.l[i * w];
        }
    }
}

/// One linear inequality `g · x ≤ h` over the interleaved variables, `g` nonzero on
/// `first .. first + g.len()`.
struct Ineq {
    first: usize,
    g: Vec<f64>,
    h: f64,
}

impl Admm {
    /// The same problem solved by a primal–dual interior-point method (Mehrotra
    /// predictor–corrector; Nocedal & Wright 2006, §16.6 / §14.2) on the banded normal
    /// equations: every polygon edge and interval side is one inequality. Converges in a few
    /// tens of iterations to `tol` (constraint units), against thousands for ADMM.
    pub fn solve_ipm(&self, iters: usize, tol: f64) -> Option<AdmmOut> {
        let d = self.dims;
        let nb = self.p.n;
        let n = nb * d;
        let hb = (DEG + 1) * d - 1;
        // Inequalities, rows scaled to unit norm.
        let mut rows: Vec<Ineq> = Vec::new();
        let mut push = |first: usize, g: Vec<f64>, h: f64| {
            let s = g.iter().map(|x| x * x).sum::<f64>().sqrt();
            if s > 1e-12 && h.is_finite() {
                rows.push(Ineq {
                    first,
                    g: g.iter().map(|x| x / s).collect(),
                    h: h / s,
                });
            }
        };
        for c in &self.cons {
            match &c.set {
                Set::Interval(lo, hi) => {
                    // ax 0 only: variables c.first*d + 0 + i*d
                    let mut g = vec![0.0; (DEG + 1) * d];
                    for i in 0..=DEG {
                        g[i * d] = c.coef[i];
                    }
                    push(c.first * d, g.clone(), hi - c.off[0]);
                    push(c.first * d, g.iter().map(|x| -x).collect(), c.off[0] - lo);
                }
                Set::Poly(pv) => {
                    let m = pv.len();
                    for j in 0..m {
                        let (a, b) = (pv[j], pv[(j + 1) % m]);
                        let (ex, ey) = (b.0 - a.0, b.1 - a.1);
                        let (nx, ny) = (ey, -ex);
                        let mut g = vec![0.0; (DEG + 1) * d];
                        for i in 0..=DEG {
                            g[i * d] = nx * c.coef[i];
                            g[i * d + 1] = ny * c.coef[i];
                        }
                        let h = nx * a.0 + ny * a.1 - nx * c.off[0] - ny * c.off[1];
                        push(c.first * d, g, h);
                    }
                }
            }
        }
        let m = rows.len();
        // P (interleaved) and q.
        let mut pdiag = WideBand::new(n, hb);
        for i in 0..nb {
            for k in 0..=DEG.min(nb - 1 - i) {
                let v = self.p.a[i][k];
                for ax in 0..d {
                    pdiag.add((i + k) * d + ax, i * d + ax, v);
                }
            }
        }
        let mut q = vec![0.0; n];
        for i in 0..nb {
            for ax in 0..d {
                q[i * d + ax] = self.q[ax][i];
            }
        }
        let mul_p = |x: &[f64], out: &mut [f64]| {
            let w = hb + 1;
            for v in out.iter_mut() {
                *v = 0.0;
            }
            for i in 0..n {
                for k in 0..=hb.min(i) {
                    let v = pdiag.l[i * w + k];
                    if v == 0.0 {
                        continue;
                    }
                    out[i] += v * x[i - k];
                    if k > 0 {
                        out[i - k] += v * x[i];
                    }
                }
            }
        };
        let gx = |r: &Ineq, x: &[f64]| -> f64 {
            r.g.iter()
                .enumerate()
                .map(|(i, g)| g * x.get(r.first + i).copied().unwrap_or(0.0))
                .sum()
        };
        // Start: unconstrained minimiser, slacks pushed positive.
        let mut x = {
            let mut f = WideBand {
                n,
                hb,
                l: pdiag.l.clone(),
            };
            for i in 0..n {
                f.l[i * (hb + 1)] += 1e-10;
            }
            if !f.factor() {
                return None;
            }
            let mut b: Vec<f64> = q.iter().map(|v| -v).collect();
            f.solve(&mut b);
            b
        };
        let mut s: Vec<f64> = rows.iter().map(|r| (r.h - gx(r, &x)).max(1e-2)).collect();
        let mut z = vec![1.0; m];
        let mut px = vec![0.0; n];
        let mut it = 0;
        let mut viol = f64::INFINITY;
        while it < iters {
            it += 1;
            // Residuals.
            mul_p(&x, &mut px);
            let mut rd: Vec<f64> = (0..n).map(|i| px[i] + q[i]).collect();
            for (k, r) in rows.iter().enumerate() {
                for (i, g) in r.g.iter().enumerate() {
                    if r.first + i < n {
                        rd[r.first + i] += g * z[k];
                    }
                }
            }
            let rp: Vec<f64> = rows
                .iter()
                .enumerate()
                .map(|(k, r)| gx(r, &x) + s[k] - r.h)
                .collect();
            let mu = s.iter().zip(&z).map(|(a, b)| a * b).sum::<f64>() / m.max(1) as f64;
            viol = rows
                .iter()
                .map(|r| (gx(r, &x) - r.h).max(0.0))
                .fold(0.0, f64::max);
            let rd_max = rd.iter().fold(0.0f64, |a, v| a.max(v.abs()));
            let rp_max = rp.iter().fold(0.0f64, |a, v| a.max(v.abs()));
            if rp_max < tol && mu < tol * tol && rd_max < tol {
                break;
            }
            // Normal matrix P + Gᵀ W G.
            let mut kmat = WideBand {
                n,
                hb,
                l: pdiag.l.clone(),
            };
            for i in 0..n {
                kmat.l[i * (hb + 1)] += 1e-12;
            }
            for (k, r) in rows.iter().enumerate() {
                let w = z[k] / s[k];
                for (i, gi) in r.g.iter().enumerate() {
                    if *gi == 0.0 || r.first + i >= n {
                        continue;
                    }
                    for (j, gj) in r.g.iter().enumerate().take(i + 1) {
                        if *gj != 0.0 {
                            kmat.add(r.first + i, r.first + j, w * gi * gj);
                        }
                    }
                }
            }
            if !kmat.factor() {
                return None;
            }
            // Direction for a complementarity target `rc` (per row): returns (dx, ds, dz).
            let dir = |rc: &[f64]| -> (Vec<f64>, Vec<f64>, Vec<f64>) {
                let mut b: Vec<f64> = rd.iter().map(|v| -v).collect();
                for (k, r) in rows.iter().enumerate() {
                    let t = rc[k] / s[k] + z[k] / s[k] * rp[k];
                    for (i, g) in r.g.iter().enumerate() {
                        if r.first + i < n {
                            b[r.first + i] -= g * t;
                        }
                    }
                }
                kmat.solve(&mut b);
                let ds: Vec<f64> = rows
                    .iter()
                    .enumerate()
                    .map(|(k, r)| -rp[k] - gx(r, &b))
                    .collect();
                let dz: Vec<f64> = (0..m).map(|k| (rc[k] - z[k] * ds[k]) / s[k]).collect();
                (b, ds, dz)
            };
            let step = |v: &[f64], dv: &[f64]| -> f64 {
                let mut a: f64 = 1.0;
                for (x, dx) in v.iter().zip(dv) {
                    if *dx < 0.0 {
                        a = a.min(-x / dx);
                    }
                }
                a
            };
            // Predictor.
            let rc0: Vec<f64> = (0..m).map(|k| -s[k] * z[k]).collect();
            let (_, dsa, dza) = dir(&rc0);
            let aa = step(&s, &dsa).min(step(&z, &dza));
            let mu_aff = (0..m)
                .map(|k| (s[k] + aa * dsa[k]) * (z[k] + aa * dza[k]))
                .sum::<f64>()
                / m.max(1) as f64;
            let sigma = (mu_aff / mu.max(1e-300)).powi(3).clamp(0.0, 1.0);
            // Corrector.
            let rc: Vec<f64> = (0..m)
                .map(|k| sigma * mu - s[k] * z[k] - dsa[k] * dza[k])
                .collect();
            let (dx, ds, dz) = dir(&rc);
            let a = (0.99 * step(&s, &ds).min(step(&z, &dz))).min(1.0);
            for i in 0..n {
                x[i] += a * dx[i];
            }
            for k in 0..m {
                s[k] = (s[k] + a * ds[k]).max(1e-300);
                z[k] = (z[k] + a * dz[k]).max(1e-300);
            }
        }
        let mut out = [vec![0.0; nb], vec![0.0; nb]];
        for i in 0..nb {
            for ax in 0..d {
                out[ax][i] = x[i * d + ax];
            }
        }
        Some(AdmmOut {
            a: out,
            iters: it,
            viol,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn basis_is_a_partition_of_unity_with_matching_derivatives() {
        let b = Basis::new(1.0, 0.05);
        for i in 0..=200 {
            let t = i as f64 / 200.0;
            let r = b.row(t);
            let s: f64 = r.d[0].iter().sum();
            assert!((s - 1.0).abs() < 1e-12, "{t}: {s}");
            for k in 1..4 {
                let s: f64 = r.d[k].iter().sum();
                assert!(s.abs() < 1e-6, "{t} d{k}: {s}");
            }
        }
        // Derivatives against finite differences of a random spline.
        let a: Vec<f64> = (0..b.n).map(|i| ((i * 7919) % 13) as f64 * 0.1).collect();
        let e = 1e-5;
        for i in 1..99 {
            let t = i as f64 / 100.0 + 0.003;
            let (r0, rp, rm) = (b.row(t), b.row(t + e), b.row(t - e));
            for k in 0..3 {
                let fd = (rp.dot(k, &a) - rm.dot(k, &a)) / (2.0 * e);
                let an = r0.dot(k + 1, &a);
                assert!(
                    (fd - an).abs() < 1e-4 * (1.0 + an.abs()),
                    "t {t} k {k}: {fd} vs {an}"
                );
            }
        }
    }

    #[test]
    fn ipm_keeps_a_fit_inside_its_interval() {
        let b = Basis::new(2.0, 0.05);
        let mut q = Admm::new(1, b.n);
        b.gram(3, 1e-6, &mut q.p);
        for i in 0..=240 {
            let t = i as f64 / 120.0;
            let r = b.row(t);
            q.add_ls(&r, 0, 1.0, [(6.0 * t).sin(), 0.0]);
            q.cons.push(Con {
                first: r.first,
                coef: r.d[0],
                off: [0.0; 2],
                set: Set::Interval(-0.5, 0.5),
            });
        }
        let out = q.solve_ipm(100, 1e-8).expect("solves");
        assert!(out.iters < 60, "{} iterations", out.iters);
        for i in 0..=240 {
            // Exact at the constrained samples ...
            let v = b.row(i as f64 / 120.0).dot(0, &out.a[0]);
            assert!((-0.5 - 1e-7..=0.5 + 1e-7).contains(&v), "sample {i}: {v}");
        }
        let adm = q.solve(10.0, 20000, 1e-9).expect("solves");
        for i in 0..=2000 {
            // ... and within the spline's ripple between them, agreeing with ADMM.
            let t = i as f64 / 1000.0;
            let v = b.row(t).dot(0, &out.a[0]);
            assert!((-0.5 - 2e-3..=0.5 + 2e-3).contains(&v), "{t}: {v}");
            let w = b.row(t).dot(0, &adm.a[0]);
            assert!((v - w).abs() < 1e-3, "{t}: ipm {v} admm {w}");
        }
    }

    #[test]
    fn admm_keeps_a_fit_inside_its_interval() {
        let b = Basis::new(2.0, 0.05);
        let mut q = Admm::new(1, b.n);
        b.gram(3, 1e-6, &mut q.p);
        for i in 0..=240 {
            let t = i as f64 / 120.0;
            let r = b.row(t);
            q.add_ls(&r, 0, 1.0, [(6.0 * t).sin(), 0.0]);
            q.cons.push(Con {
                first: r.first,
                coef: r.d[0],
                off: [0.0; 2],
                set: Set::Interval(-0.5, 0.5),
            });
        }
        let out = q.solve(10.0, 4000, 1e-6).expect("solves");
        for i in 0..=2000 {
            let t = i as f64 / 1000.0;
            let v = b.row(t).dot(0, &out.a[0]);
            assert!((-0.5 - 2e-3..=0.5 + 2e-3).contains(&v), "{t}: {v}");
        }
    }

    #[test]
    fn shrink_and_project_agree() {
        let sq = vec![(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)];
        let s = shrink(&sq, 0.1);
        assert!((poly_signed(&s, (0.5, 0.5)) - 0.4).abs() < 1e-9);
        let p = poly_project(&s, (2.0, 0.5));
        assert!((p.0 - 0.9).abs() < 1e-9 && (p.1 - 0.5).abs() < 1e-9);
        assert!(shrink(&sq, 0.6).is_empty());
    }
}
