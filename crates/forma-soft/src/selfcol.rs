//! Cloth–cloth and self collision with thickness.
//!
//! * **Broad phase** every few substeps: triangles and edges are bucketed by the cell of their
//!   centroid in a uniform grid whose cell is at least (feature size + query radius), so the 27
//!   neighbouring cells hold every candidate. Buckets are filled by a counting sort in item
//!   order, so the candidate lists are deterministic.
//! * **Pairs**: vertex–triangle (VT) and edge–edge (EE) within the query radius, which covers
//!   the thickness plus the largest motion possible until the next broad phase (measured
//!   speed bound × time, with a safety factor; checked, and reported when exceeded).
//! * **Side memory** (continuous behaviour): each pair stores the separating direction at
//!   gather time. While the pair is alive, a feature found on the wrong side of that direction
//!   has crossed and is pushed back to its original side, so a crossing between broad phases is
//!   undone instead of locked in.
//! * **Response**: each active pair is a unilateral distance constraint with Coulomb friction;
//!   pairs are solved Jacobi-style — corrections computed per pair in parallel, then each
//!   vertex averages its own corrections in a fixed order (deterministic, no atomics on sums).

use crate::model::Model;
use crate::real::{Real, V3};

#[cfg(feature = "parallel")]
use rayon::prelude::*;

/// Maximum candidates kept per vertex (VT) or edge (EE) per broad phase.
pub const MAX_PER: usize = 24;

/// One proximity pair.
#[derive(Clone, Copy, Debug, Default)]
pub struct Pair<R> {
    /// Vertices: VT = [v, a, b, c]; EE = [a0, a1, b0, b1].
    pub v: [u32; 4],
    /// Side at gather time (±1) along the triangle normal (VT) or e_a × e_b (EE).
    pub side: R,
    /// Contact distance (sum of half thicknesses).
    pub thick: R,
    pub mu_s: R,
    pub mu_k: R,
    pub ee: bool,
}

/// Broad-phase grid and pair storage (buffers reused between steps).
#[derive(Debug, Default)]
pub struct SelfCollision<R: Real> {
    pub enabled: bool,
    pub pairs: Vec<Pair<R>>,
    /// Corrections per pair and slot.
    delta: Vec<[V3<R>; 4]>,
    /// CSR vertex → (pair*4 + slot).
    v_off: Vec<u32>,
    v_items: Vec<u32>,
    v_fill: Vec<u32>,
    // grid
    cell: R,
    mask: u64,
    tri_off: Vec<u32>,
    tri_items: Vec<u32>,
    edge_off: Vec<u32>,
    edge_items: Vec<u32>,
    count: Vec<u32>,
    keys: Vec<(u32, u32)>,
    pbox: Vec<(V3<R>, V3<R>)>,
    fbox: Vec<(V3<R>, V3<R>)>,
    // per-feature fixed candidate buffers
    cand_vt: Vec<Pair<R>>,
    cand_vt_n: Vec<u8>,
    cand_ee: Vec<Pair<R>>,
    cand_ee_n: Vec<u8>,
    snap: Vec<V3<R>>,
    /// Displacement budget mode (for a global solve): each particle i may move at most
    /// `budget[i]` from its broad-phase position before the next broad phase, and every pair
    /// closer than thickness + budget_a + budget_b is listed, so no unlisted pair can reach
    /// contact while the solve keeps to the budgets.
    pub budget_mode: bool,
    pub budget: Vec<R>,
    /// Particles that take part (cloth and rope particles; solids use their surface).
    pub active: Vec<bool>,
    /// Statistics of the last broad phase.
    pub stats: SelfStats,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SelfStats {
    pub vt: usize,
    pub ee: usize,
    pub overflow: usize,
    pub query_radius: f64,
    pub cell: f64,
    /// Largest displacement of any particle since the previous broad phase, relative to the
    /// margin that broad phase allowed for (≤ 1 means the bound held).
    pub margin_use: f64,
}

#[inline]
fn hash3(i: i64, j: i64, k: i64) -> u64 {
    let mut h = (i as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
    h ^= (j as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F);
    h = h.rotate_left(31);
    h ^= (k as u64).wrapping_mul(0x1656_67B1_9E37_79F9);
    h ^ (h >> 29)
}

impl<R: Real> SelfCollision<R> {
    pub fn new(m: &Model<R>, enabled: bool) -> SelfCollision<R> {
        let mut active = vec![false; m.n()];
        for t in &m.tris {
            for &v in t {
                active[v as usize] = true;
            }
        }
        for e in &m.edges {
            for &v in e {
                active[v as usize] = true;
            }
        }
        SelfCollision {
            enabled,
            active,
            ..Default::default()
        }
    }

    #[inline]
    fn key(&self, p: V3<R>) -> (i64, i64, i64) {
        let s = R::ONE / self.cell;
        (
            (p.x * s).floor().to_f64() as i64,
            (p.y * s).floor().to_f64() as i64,
            (p.z * s).floor().to_f64() as i64,
        )
    }

    fn bucket(&self, k: (i64, i64, i64)) -> usize {
        (hash3(k.0, k.1, k.2) & self.mask) as usize
    }

    /// Bucket items by every grid cell their box overlaps (counting sort, item order).
    fn fill(&mut self, boxes_from: usize, n: usize, is_tri: bool) {
        let nb = (self.mask + 1) as usize;
        self.count.clear();
        self.count.resize(nb + 1, 0);
        let mut keys = std::mem::take(&mut self.keys);
        keys.clear();
        for i in 0..n {
            let (lo, hi) = self.fbox[boxes_from + i];
            let (a, b) = (self.key(lo), self.key(hi));
            // cap pathological boxes (a feature moving many cells per interval)
            let span = (b.0 - a.0 + 1) * (b.1 - a.1 + 1) * (b.2 - a.2 + 1);
            if !(0..=4096).contains(&span) {
                // pathological box (non-finite state): not bucketed, counted
                self.stats.overflow += 1;
                continue;
            }
            for ci in a.0..=b.0 {
                for cj in a.1..=b.1 {
                    for ck in a.2..=b.2 {
                        let bk = self.bucket((ci, cj, ck));
                        if keys
                            .last()
                            .is_some_and(|&(kb, ki)| kb == bk as u32 && ki == i as u32)
                        {
                            continue;
                        }
                        keys.push((bk as u32, i as u32));
                        self.count[bk + 1] += 1;
                    }
                }
            }
        }
        for b in 0..nb {
            self.count[b + 1] += self.count[b];
        }
        let (off, items) = if is_tri {
            (&mut self.tri_off, &mut self.tri_items)
        } else {
            (&mut self.edge_off, &mut self.edge_items)
        };
        off.clear();
        off.extend_from_slice(&self.count);
        items.clear();
        items.resize(keys.len(), 0);
        let mut cursor = std::mem::take(&mut self.count);
        for &(b, i) in keys.iter() {
            let b = b as usize;
            items[cursor[b] as usize] = i;
            cursor[b] += 1;
        }
        self.count = cursor;
        self.keys = keys;
    }

    /// Broad phase: rebuild the pair list from the current positions and velocities.
    ///
    /// Every particle gets a box swept over the interval (`safety`·v·span) and inflated by its
    /// radius plus `safety`·½·a·span²; features are bucketed by every cell their box overlaps.
    /// A pair is kept when its distance is below thickness + `safety`·(|Δv|·span + a·span²),
    /// the relative displacement the two features can reach before the next broad phase
    /// (common motion, including gravity, cancels in Δv).
    pub fn gather(&mut self, m: &Model<R>, span: R, accel: R, safety: R, vmax_stated: R) {
        self.pairs.clear();
        self.stats = SelfStats::default();
        if !self.enabled || m.tris.is_empty() {
            self.build_csr(m.n());
            return;
        }
        let n = m.n();
        let mut x = std::mem::take(&mut self.snap);
        x.resize(n, V3::zero());
        m.x.copy_to(&mut x);
        // particle boxes
        self.pbox.clear();
        if self.budget_mode {
            self.budget.clear();
            self.budget.resize(n, R::ZERO);
        }
        let infl = safety * R::f(0.5) * accel * span * span;
        let mut mean_edge = R::ZERO;
        for e in &m.edges {
            mean_edge += (x[e[0] as usize] - x[e[1] as usize]).norm();
        }
        mean_edge /= R::f(m.edges.len().max(1) as f64);
        let mut max_r = R::ZERO;
        for (i, &a) in x.iter().enumerate().take(n) {
            let r = m.contact[i].radius;
            max_r = max_r.max(r);
            // sweeps are bounded by the stated maximum speed (the guarantee's limit)
            let mut v = m.v[i];
            let vl = v.norm();
            if !vl.is_finite() || vl > vmax_stated {
                v = if vl.is_finite() {
                    v * (vmax_stated / vl)
                } else {
                    V3::zero()
                };
                self.stats.overflow += 1;
            }
            if self.budget_mode {
                // any direction: safety (|v| span + ½ a span²), at least the contact radius
                let bud = (safety * v.norm() * span + infl).max(r);
                self.budget[i] = bud;
                let e = V3::splat(r + bud);
                self.pbox.push((a - e, a + e));
                continue;
            }
            let b = a + v * (safety * span);
            let e = V3::splat(r + infl);
            self.pbox.push((a.cmin(b) - e, a.cmax(b) + e));
        }
        self.cell = (mean_edge * R::f(1.5))
            .max(max_r * R::f(4.0))
            .max(R::f(1e-4));
        let items = m.tris.len().max(m.edges.len()).max(16);
        self.mask = (items * 4).next_power_of_two() as u64 - 1;
        self.stats.cell = self.cell.to_f64();
        self.stats.query_radius = (max_r * R::f(2.0) + infl * R::f(2.0)).to_f64();
        // feature boxes: triangles then edges
        self.fbox.clear();
        for t in &m.tris {
            let (mut lo, mut hi) = self.pbox[t[0] as usize];
            for &v in &t[1..] {
                lo = lo.cmin(self.pbox[v as usize].0);
                hi = hi.cmax(self.pbox[v as usize].1);
            }
            self.fbox.push((lo, hi));
        }
        for e in &m.edges {
            let (a, b) = (self.pbox[e[0] as usize], self.pbox[e[1] as usize]);
            self.fbox.push((a.0.cmin(b.0), a.1.cmax(b.1)));
        }
        let nt = m.tris.len();
        self.fill(0, nt, true);
        self.fill(nt, m.edges.len(), false);
        let edges = &m.edges;
        self.cand_vt.resize(n * MAX_PER, Pair::default());
        self.cand_vt_n.clear();
        self.cand_vt_n.resize(n, 0);
        self.cand_ee.resize(edges.len() * MAX_PER, Pair::default());
        self.cand_ee_n.clear();
        self.cand_ee_n.resize(edges.len(), 0);
        let mut cand_vt = std::mem::take(&mut self.cand_vt);
        let mut cand_vt_n = std::mem::take(&mut self.cand_vt_n);
        let mut cand_ee = std::mem::take(&mut self.cand_ee);
        let mut cand_ee_n = std::mem::take(&mut self.cand_ee_n);
        let mut pairs = std::mem::take(&mut self.pairs);
        let ctx = GatherCtx {
            x: &x,
            m,
            span,
            accel,
            safety,
            sc: self,
        };
        {
            #[cfg(feature = "parallel")]
            {
                cand_vt
                    .par_chunks_mut(MAX_PER)
                    .zip(cand_vt_n.par_iter_mut())
                    .enumerate()
                    .with_min_len(256)
                    .for_each(|(v, (buf, cnt))| ctx.vertex(v, buf, cnt));
                cand_ee
                    .par_chunks_mut(MAX_PER)
                    .zip(cand_ee_n.par_iter_mut())
                    .enumerate()
                    .with_min_len(256)
                    .for_each(|(e, (buf, cnt))| ctx.edge(e, buf, cnt));
            }
            #[cfg(not(feature = "parallel"))]
            {
                for (v, (buf, cnt)) in cand_vt
                    .chunks_mut(MAX_PER)
                    .zip(cand_vt_n.iter_mut())
                    .enumerate()
                {
                    ctx.vertex(v, buf, cnt);
                }
                for (e, (buf, cnt)) in cand_ee
                    .chunks_mut(MAX_PER)
                    .zip(cand_ee_n.iter_mut())
                    .enumerate()
                {
                    ctx.edge(e, buf, cnt);
                }
            }
        }
        let mut overflow = 0;
        for v in 0..n {
            let c = cand_vt_n[v] as usize;
            if c > MAX_PER {
                overflow += 1;
                ctx.all_for(true, v, &mut pairs);
            } else {
                pairs.extend_from_slice(&cand_vt[v * MAX_PER..v * MAX_PER + c]);
            }
        }
        let n_vt = pairs.len();
        for e in 0..edges.len() {
            let c = cand_ee_n[e] as usize;
            if c > MAX_PER {
                overflow += 1;
                ctx.all_for(false, e, &mut pairs);
            } else {
                pairs.extend_from_slice(&cand_ee[e * MAX_PER..e * MAX_PER + c]);
            }
        }
        self.pairs = pairs;
        self.stats.vt = n_vt;
        self.stats.ee = self.pairs.len() - n_vt;
        self.stats.overflow += overflow;
        self.cand_vt = cand_vt;
        self.cand_vt_n = cand_vt_n;
        self.cand_ee = cand_ee;
        self.cand_ee_n = cand_ee_n;
        self.snap = x;
        self.build_csr(n);
    }

    /// Positions at the last broad phase.
    pub fn snapshot(&self) -> &[V3<R>] {
        &self.snap
    }

    fn build_csr(&mut self, n: usize) {
        self.v_off.clear();
        self.v_off.resize(n + 1, 0);
        for p in &self.pairs {
            for (s, &v) in p.v.iter().enumerate() {
                if s == 0 || !p.v[..s].contains(&v) {
                    self.v_off[v as usize + 1] += 1;
                }
            }
        }
        for i in 0..n {
            self.v_off[i + 1] += self.v_off[i];
        }
        self.v_items.clear();
        self.v_items.resize(self.v_off[n] as usize, 0);
        self.v_fill.clear();
        self.v_fill.extend_from_slice(&self.v_off[..n]);
        for (pi, p) in self.pairs.iter().enumerate() {
            for (s, &v) in p.v.iter().enumerate() {
                if s == 0 || !p.v[..s].contains(&v) {
                    let f = &mut self.v_fill[v as usize];
                    self.v_items[*f as usize] = (pi * 4 + s) as u32;
                    *f += 1;
                }
            }
        }
        self.delta.clear();
        self.delta.resize(self.pairs.len(), [V3::zero(); 4]);
    }

    /// One Jacobi pass over the pairs. Returns the number of active (touching) pairs and
    /// how many of them had crossed during the substep.
    pub fn project(&mut self, m: &Model<R>, w: &[R], relax: R) -> (usize, usize) {
        if self.pairs.is_empty() {
            return (0, 0);
        }
        let pairs = &mut self.pairs;
        let x = &m.x;
        let xp = &m.x_prev;
        let f = |(p, d): (&mut Pair<R>, &mut [V3<R>; 4])| -> (usize, usize) {
            solve_pair(p, d, x, xp, w)
        };
        let add = |a: (usize, usize), b: (usize, usize)| (a.0 + b.0, a.1 + b.1);
        #[cfg(feature = "parallel")]
        let (active, crossed) = pairs
            .par_iter_mut()
            .zip(self.delta.par_iter_mut())
            .with_min_len(512)
            .map(f)
            .reduce(|| (0, 0), add);
        #[cfg(not(feature = "parallel"))]
        let (active, crossed) = pairs
            .iter_mut()
            .zip(self.delta.iter_mut())
            .map(f)
            .fold((0, 0), add);
        if active == 0 {
            return (0, 0);
        }
        let delta = &self.delta;
        let off = &self.v_off;
        let items = &self.v_items;
        let apply = |v: usize| {
            let (s, e) = (off[v] as usize, off[v + 1] as usize);
            if s == e || w[v] <= R::ZERO {
                return;
            }
            let mut sum = V3::zero();
            let mut k = 0u32;
            for &it in &items[s..e] {
                let d = delta[(it / 4) as usize][(it % 4) as usize];
                if d != V3::zero() {
                    sum += d;
                    k += 1;
                }
            }
            if k > 0 {
                x.add(v, sum * (relax / R::f(k as f64)));
            }
        };
        let n = m.n();
        #[cfg(feature = "parallel")]
        (0..n).into_par_iter().with_min_len(1024).for_each(apply);
        #[cfg(not(feature = "parallel"))]
        (0..n).for_each(apply);
        (active, crossed)
    }
}

struct GatherCtx<'a, R: Real> {
    x: &'a [V3<R>],
    m: &'a Model<R>,
    span: R,
    accel: R,
    safety: R,
    sc: &'a SelfCollision<R>,
}

impl<R: Real> GatherCtx<'_, R> {
    fn push_cap(buf: &mut [Pair<R>], cnt: &mut u8, cap: usize, p: Pair<R>) {
        let c = *cnt as usize;
        if c < cap {
            buf[c] = p;
        }
        *cnt = cnt.saturating_add(1);
    }

    /// Exact (uncapped) candidate list of one feature, appended to `out`.
    fn all_for(&self, vt: bool, i: usize, out: &mut Vec<Pair<R>>) {
        let mut buf = [Pair::default(); 256];
        // the capped routine records up to MAX_PER; re-run with a large buffer
        let mut cnt = 0u8;
        if vt {
            self.vertex_into(i, &mut buf, &mut cnt, 256);
        } else {
            self.edge_into(i, &mut buf, &mut cnt, 256);
        }
        out.extend_from_slice(&buf[..(cnt as usize).min(256)]);
    }

    fn vertex(&self, v: usize, buf: &mut [Pair<R>], cnt: &mut u8) {
        self.vertex_into(v, buf, cnt, MAX_PER)
    }

    fn edge(&self, e: usize, buf: &mut [Pair<R>], cnt: &mut u8) {
        self.edge_into(e, buf, cnt, MAX_PER)
    }

    fn vertex_into(&self, v: usize, buf: &mut [Pair<R>], cnt: &mut u8, cap: usize) {
        *cnt = 0;
        let m = self.m;
        if !self.sc.active[v] {
            return;
        }
        let xv = self.x[v];
        let vb = self.sc.pbox[v];
        let (lo, hi) = (self.sc.key(vb.0), self.sc.key(vb.1));
        let rv = m.contact[v].radius;
        for i in lo.0..=hi.0 {
            for j in lo.1..=hi.1 {
                for k in lo.2..=hi.2 {
                    let b = self.sc.bucket((i, j, k));
                    let (s, e) = (self.sc.tri_off[b] as usize, self.sc.tri_off[b + 1] as usize);
                    for &t in &self.sc.tri_items[s..e] {
                        let tr = m.tris[t as usize];
                        if tr.contains(&(v as u32)) {
                            continue;
                        }
                        if !overlap(vb, self.sc.fbox[t as usize]) {
                            continue;
                        }
                        let filled = (*cnt as usize).min(cap);
                        if buf[..filled].iter().any(|p| p.v[1..] == tr[..]) {
                            continue;
                        }
                        let (a, bb, c) = (tr[0] as usize, tr[1] as usize, tr[2] as usize);
                        if m.inv_mass[v] <= R::ZERO
                            && m.inv_mass[a] + m.inv_mass[bb] + m.inv_mass[c] <= R::ZERO
                        {
                            continue;
                        }
                        let (q, _) = crate::collide::closest_point_triangle(
                            xv, self.x[a], self.x[bb], self.x[c],
                        );
                        let d = xv - q;
                        let dl = d.norm();
                        let rt = m.contact[a]
                            .radius
                            .max(m.contact[bb].radius)
                            .max(m.contact[c].radius);
                        let reach = if self.sc.budget_mode {
                            let b = &self.sc.budget;
                            rv + rt + b[v] + b[a].max(b[bb]).max(b[c])
                        } else {
                            let dv = m.v[v] - (m.v[a] + m.v[bb] + m.v[c]) * R::f(1.0 / 3.0);
                            rv + rt
                                + self.safety
                                    * (dv.norm() * self.span + self.accel * self.span * self.span)
                        };
                        if dl >= reach {
                            continue;
                        }
                        let nrm = (self.x[bb] - self.x[a]).cross(self.x[c] - self.x[a]);
                        let side = if nrm.dot(d) >= R::ZERO {
                            R::ONE
                        } else {
                            -R::ONE
                        };
                        let mu_s = R::f(0.5) * (m.contact[v].mu_s + m.contact[a].mu_s);
                        let mu_k = R::f(0.5) * (m.contact[v].mu_k + m.contact[a].mu_k);
                        Self::push_cap(
                            buf,
                            cnt,
                            cap,
                            Pair {
                                v: [v as u32, tr[0], tr[1], tr[2]],
                                side,
                                thick: rv + rt,
                                mu_s,
                                mu_k,
                                ee: false,
                            },
                        );
                    }
                }
            }
        }
    }

    fn edge_into(&self, ei: usize, buf: &mut [Pair<R>], cnt: &mut u8, cap: usize) {
        *cnt = 0;
        let m = self.m;
        let e = m.edges[ei];
        let (a0, a1) = (self.x[e[0] as usize], self.x[e[1] as usize]);
        let nt = m.tris.len();
        let eb = self.sc.fbox[nt + ei];
        let (lo, hi) = (self.sc.key(eb.0), self.sc.key(eb.1));
        for i in lo.0..=hi.0 {
            for j in lo.1..=hi.1 {
                for k in lo.2..=hi.2 {
                    let b = self.sc.bucket((i, j, k));
                    let (s, t) = (
                        self.sc.edge_off[b] as usize,
                        self.sc.edge_off[b + 1] as usize,
                    );
                    for &f in &self.sc.edge_items[s..t] {
                        if (f as usize) <= ei {
                            continue;
                        }
                        let g = m.edges[f as usize];
                        if g[0] == e[0] || g[0] == e[1] || g[1] == e[0] || g[1] == e[1] {
                            continue;
                        }
                        if !overlap(eb, self.sc.fbox[nt + f as usize]) {
                            continue;
                        }
                        let filled = (*cnt as usize).min(cap);
                        if buf[..filled]
                            .iter()
                            .any(|p| p.v[2] == g[0] && p.v[3] == g[1])
                        {
                            continue;
                        }
                        let w = &m.inv_mass;
                        if w[e[0] as usize] + w[e[1] as usize] + w[g[0] as usize] + w[g[1] as usize]
                            <= R::ZERO
                        {
                            continue;
                        }
                        let (b0, b1) = (self.x[g[0] as usize], self.x[g[1] as usize]);
                        let (s1, t1) = crate::collide::closest_segments(a0, a1, b0, b1);
                        let pa = a0 + (a1 - a0) * s1;
                        let pb = b0 + (b1 - b0) * t1;
                        let d = pa - pb;
                        let dl = d.norm();
                        let vv = |i: u32| m.v[i as usize];
                        let dv = (vv(e[0]) + vv(e[1]) - vv(g[0]) - vv(g[1])) * R::f(0.5);
                        let rr = R::f(2.0)
                            * m.contact[e[0] as usize]
                                .radius
                                .max(m.contact[g[0] as usize].radius);
                        let reach = if self.sc.budget_mode {
                            let b = |i: u32| self.sc.budget[i as usize];
                            rr + b(e[0]).max(b(e[1])) + b(g[0]).max(b(g[1]))
                        } else {
                            rr + self.safety
                                * (dv.norm() * self.span + self.accel * self.span * self.span)
                        };
                        if dl >= reach {
                            continue;
                        }
                        let nc = (a1 - a0).cross(b1 - b0);
                        let side = if nc.dot(d) >= R::ZERO {
                            R::ONE
                        } else {
                            -R::ONE
                        };
                        let c = |v: u32| m.contact[v as usize];
                        let ra = c(e[0]).radius.max(c(e[1]).radius);
                        let rb = c(g[0]).radius.max(c(g[1]).radius);
                        Self::push_cap(
                            buf,
                            cnt,
                            cap,
                            Pair {
                                v: [e[0], e[1], g[0], g[1]],
                                side,
                                thick: ra + rb,
                                mu_s: R::f(0.5) * (c(e[0]).mu_s + c(g[0]).mu_s),
                                mu_k: R::f(0.5) * (c(e[0]).mu_k + c(g[0]).mu_k),
                                ee: true,
                            },
                        );
                    }
                }
            }
        }
    }
}

#[inline]
fn overlap<R: Real>(a: (V3<R>, V3<R>), b: (V3<R>, V3<R>)) -> bool {
    a.0.x <= b.1.x
        && b.0.x <= a.1.x
        && a.0.y <= b.1.y
        && b.0.y <= a.1.y
        && a.0.z <= b.1.z
        && b.0.z <= a.1.z
}

impl<R: Real> SelfCollision<R> {
    /// Number of pairs that crossed between the substep start and the current positions
    /// (read-only).
    pub fn count_crossed(&self, m: &Model<R>) -> usize {
        let x = &m.x;
        let xp = &m.x_prev;
        let f = |p: &Pair<R>| -> usize {
            let id = p.v.map(|i| i as usize);
            let pos = [x.get(id[0]), x.get(id[1]), x.get(id[2]), x.get(id[3])];
            let pre = [xp[id[0]], xp[id[1]], xp[id[2]], xp[id[3]]];
            usize::from(crossed_between(p.ee, &pre, &pos))
        };
        #[cfg(feature = "parallel")]
        let n = self.pairs.par_iter().with_min_len(512).map(f).sum();
        #[cfg(not(feature = "parallel"))]
        let n = self.pairs.iter().map(f).sum();
        n
    }
}

/// Gap weights of a pair configuration and its plane normal.
fn pair_geom<R: Real>(ee: bool, q: &[V3<R>; 4]) -> ([R; 4], V3<R>) {
    if ee {
        let (s, t) = crate::collide::closest_segments(q[0], q[1], q[2], q[3]);
        (
            [R::ONE - s, s, -(R::ONE - t), -t],
            (q[1] - q[0]).cross(q[3] - q[2]),
        )
    } else {
        let bc = crate::collide::closest_bary(q[0], q[1], q[2], q[3]);
        (
            [R::ONE, -bc[0], -bc[1], -bc[2]],
            (q[2] - q[1]).cross(q[3] - q[1]),
        )
    }
}

/// Did the features pass through each other while moving from `pre` to `pos`?
pub fn crossed_between<R: Real>(ee: bool, pre: &[V3<R>; 4], pos: &[V3<R>; 4]) -> bool {
    let (b0, n0) = pair_geom(ee, pre);
    let (b1, n1) = pair_geom(ee, pos);
    let g0 = pre[0] * b0[0] + pre[1] * b0[1] + pre[2] * b0[2] + pre[3] * b0[3];
    let g1 = pos[0] * b1[0] + pos[1] * b1[1] + pos[2] * b1[2] + pos[3] * b1[3];
    let (s0, s1) = (g0.dot(n0), g1.dot(n1));
    if s0 == R::ZERO || s1 == R::ZERO || (s0 > R::ZERO) == (s1 > R::ZERO) {
        // no sign change of the oriented distance: also catch a flip of the normal itself
        if n0.dot(n1) >= R::ZERO {
            return false;
        }
    }
    ccd(pre, pos, ee)
}

/// Coplanarity cubic of four moving points, coefficients of t⁰..t³:
/// f(t) = ((x1 − x0) × (x2 − x0)) · (x3 − x0) with x_i(t) = p_i + t (q_i − p_i).
fn coplanar_cubic<R: Real>(p: &[V3<R>; 4], q: &[V3<R>; 4]) -> [R; 4] {
    let d = [q[0] - p[0], q[1] - p[1], q[2] - p[2], q[3] - p[3]];
    let a1 = p[1] - p[0];
    let a2 = p[2] - p[0];
    let a3 = p[3] - p[0];
    let b1 = d[1] - d[0];
    let b2 = d[2] - d[0];
    let b3 = d[3] - d[0];
    let a12 = a1.cross(a2);
    let m12 = a1.cross(b2) + b1.cross(a2);
    let b12 = b1.cross(b2);
    [
        a12.dot(a3),
        a12.dot(b3) + m12.dot(a3),
        m12.dot(b3) + b12.dot(a3),
        b12.dot(b3),
    ]
}

#[inline]
fn eval3<R: Real>(c: &[R; 4], t: R) -> R {
    ((c[3] * t + c[2]) * t + c[1]) * t + c[0]
}

/// Roots of the cubic in [0, 1], ascending (monotone pieces split at the derivative's roots,
/// then bisection).
fn roots01<R: Real>(c: &[R; 4], out: &mut [R; 3]) -> usize {
    let mut cuts = [R::ZERO, R::ONE, R::ONE, R::ONE];
    let mut nc = 1;
    // derivative 3c3 t² + 2c2 t + c1
    let (qa, qb, qc) = (R::f(3.0) * c[3], R::f(2.0) * c[2], c[1]);
    let mut crit = [R::ZERO; 2];
    let mut ncrit = 0;
    if qa.abs() > R::EPS * R::EPS {
        let disc = qb * qb - R::f(4.0) * qa * qc;
        if disc >= R::ZERO {
            let sq = disc.sqrt();
            let r1 = (-qb - sq) / (R::f(2.0) * qa);
            let r2 = (-qb + sq) / (R::f(2.0) * qa);
            crit = [r1.min(r2), r1.max(r2)];
            ncrit = 2;
        }
    } else if qb.abs() > R::EPS * R::EPS {
        crit[0] = -qc / qb;
        ncrit = 1;
    }
    for &r in &crit[..ncrit] {
        if r > R::ZERO && r < R::ONE {
            cuts[nc] = r;
            nc += 1;
        }
    }
    cuts[nc] = R::ONE;
    let mut n = 0;
    for k in 0..nc {
        let (mut lo, mut hi) = (cuts[k], cuts[k + 1]);
        let (mut flo, fhi) = (eval3(c, lo), eval3(c, hi));
        if flo == R::ZERO {
            if n < 3 && (n == 0 || out[n - 1] != lo) {
                out[n] = lo;
                n += 1;
            }
            continue;
        }
        if (flo > R::ZERO) == (fhi > R::ZERO) {
            continue;
        }
        for _ in 0..48 {
            let mid = (lo + hi) * R::f(0.5);
            let fm = eval3(c, mid);
            if (fm > R::ZERO) == (flo > R::ZERO) {
                lo = mid;
                flo = fm;
            } else {
                hi = mid;
            }
        }
        if n < 3 {
            out[n] = hi;
            n += 1;
        }
    }
    n
}

/// Continuous test: do the features (VT: vertex 0 vs triangle 1,2,3; EE: segments 01 and 23)
/// touch at some time in the substep while moving linearly from `p` to `q`?
fn ccd<R: Real>(p: &[V3<R>; 4], q: &[V3<R>; 4], ee: bool) -> bool {
    let c = coplanar_cubic(p, q);
    let mut r = [R::ZERO; 3];
    let n = roots01(&c, &mut r);
    let at = |t: R, k: usize| p[k] + (q[k] - p[k]) * t;
    for &t in &r[..n] {
        let x = [at(t, 0), at(t, 1), at(t, 2), at(t, 3)];
        if ee {
            let (s, u) = crate::collide::closest_segments(x[0], x[1], x[2], x[3]);
            let pa = x[0] + (x[1] - x[0]) * s;
            let pb = x[2] + (x[3] - x[2]) * u;
            let scale = (x[1] - x[0]).norm() + (x[3] - x[2]).norm();
            if (pa - pb).norm() <= R::f(1e-6) * scale {
                return true;
            }
        } else {
            let b = crate::collide::closest_bary(x[0], x[1], x[2], x[3]);
            let lo = R::f(-1e-6);
            if b[0] >= lo && b[1] >= lo && b[2] >= lo {
                let pt = x[1] * b[0] + x[2] * b[1] + x[3] * b[2];
                let scale = (x[2] - x[1]).norm() + (x[3] - x[1]).norm();
                if (x[0] - pt).norm() <= R::f(1e-6) * scale {
                    return true;
                }
            }
        }
    }
    false
}

/// Solve one pair: write per-slot corrections into `d`. Returns (active, crossed).
fn solve_pair<R: Real>(
    p: &mut Pair<R>,
    d: &mut [V3<R>; 4],
    x: &crate::real::AtomicV3s<R>,
    xp: &[V3<R>],
    w: &[R],
) -> (usize, usize) {
    *d = [V3::zero(); 4];
    let id = p.v.map(|i| i as usize);
    let pos = [x.get(id[0]), x.get(id[1]), x.get(id[2]), x.get(id[3])];
    let pre = [xp[id[0]], xp[id[1]], xp[id[2]], xp[id[3]]];
    let (b, plane) = pair_geom(p.ee, &pos);
    let gap = pos[0] * b[0] + pos[1] * b[1] + pos[2] * b[2] + pos[3] * b[3];
    let crossed = crossed_between(p.ee, &pre, &pos);
    let (b0, n0) = pair_geom(p.ee, &pre);
    let gap0 = pre[0] * b0[0] + pre[1] * b0[1] + pre[2] * b0[2] + pre[3] * b0[3];
    let s0 = gap0.dot(n0);
    let (n, c) = if crossed {
        // push back to the side the pair was on at the start of the substep, measured along
        // the current normal oriented consistently with the start normal
        let nc = if plane.dot(n0) >= R::ZERO {
            plane
        } else {
            -plane
        };
        let side = if s0 > R::ZERO { R::ONE } else { -R::ONE };
        let nn = nc.normalized() * side;
        (nn, gap.dot(nn) - p.thick)
    } else {
        let dl = gap.norm();
        if dl <= R::EPS {
            return (0, 0);
        }
        (gap * (R::ONE / dl), dl - p.thick)
    };
    if c >= R::ZERO {
        return (0, 0);
    }
    let mut wsum = R::ZERO;
    for k in 0..4 {
        wsum += w[id[k]] * b[k] * b[k];
    }
    if wsum <= R::ZERO {
        return (0, 0);
    }
    let dlam = -c / wsum;
    for k in 0..4 {
        d[k] = n * (w[id[k]] * b[k] * dlam);
    }
    // Coulomb friction on the relative tangential displacement over the substep
    let mut rel = V3::zero();
    for k in 0..4 {
        rel += (pos[k] - pre[k]) * b[k];
    }
    let tan = rel - n * rel.dot(n);
    let tl = tan.norm();
    if tl > R::EPS {
        let depth = -c;
        let scale = if tl < p.mu_s * depth {
            R::ONE
        } else {
            (p.mu_k * depth / tl).min(R::ONE)
        };
        let corr = tan * (scale / wsum);
        for k in 0..4 {
            d[k] -= corr * (w[id[k]] * b[k]);
        }
    }
    (1, usize::from(crossed))
}
