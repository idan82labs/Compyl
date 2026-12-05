//! Vertex block descent prototype (Chen, Macklin, Müller, Yuksel, "Vertex Block Descent",
//! SIGGRAPH 2024) on the same membrane and bending energies as the XPBD solver, used for the
//! method comparison in `docs/world/soft2.md` (Step 0). Not the production path.
//!
//! Backward Euler: x⁺ = argmin ½h⁻²‖x − y‖²_M + E(x), y = x + h v + h² g. Each vertex in turn
//! takes one Newton step on its own 3×3 block with the others fixed; vertices of one colour
//! share no element and update in parallel. Gauss–Newton Hessians (PSD) for the membrane;
//! exact constant Hessians for quadratic bending. Obstacles are projected after each sweep.

use crate::collide::Obstacle;
use crate::model::{color, Colored, Model};
use crate::real::{Real, M3, V3};

#[cfg(feature = "parallel")]
use rayon::prelude::*;

/// Per-vertex incidence: (kind, element, slot). kind 0 = membrane, 1 = hinge.
#[derive(Clone, Copy, Debug)]
struct Inc {
    kind: u8,
    slot: u8,
    elem: u32,
}

/// The VBD prototype solver over a [`Model`].
pub struct Vbd<R: Real> {
    pub gravity: V3<R>,
    pub substeps: usize,
    pub iterations: usize,
    off: Vec<u32>,
    inc: Vec<Inc>,
    colors: Colored<u32>,
    y: Vec<V3<R>>,
    pub obstacles: Vec<Obstacle<R>>,
}

impl<R: Real> Vbd<R> {
    pub fn new(m: &Model<R>, gravity: [f64; 3], substeps: usize, iterations: usize) -> Vbd<R> {
        let n = m.n();
        let mut lists: Vec<Vec<Inc>> = vec![Vec::new(); n];
        let mut adj: Vec<Vec<u32>> = vec![Vec::new(); n];
        for (e, c) in m.membranes.items.iter().enumerate() {
            for (s, &v) in c.v.iter().enumerate() {
                lists[v as usize].push(Inc {
                    kind: 0,
                    slot: s as u8,
                    elem: e as u32,
                });
                adj[v as usize].extend_from_slice(&c.v);
            }
        }
        for (e, h) in m.hinges.items.iter().enumerate() {
            for (s, &v) in h.v.iter().enumerate() {
                if s == 3 && h.v[3] == h.v[1] {
                    continue;
                }
                lists[v as usize].push(Inc {
                    kind: 1,
                    slot: s as u8,
                    elem: e as u32,
                });
                adj[v as usize].extend_from_slice(&h.v);
            }
        }
        let mut off = vec![0u32];
        let mut inc = Vec::new();
        for l in &lists {
            inc.extend_from_slice(l);
            off.push(inc.len() as u32);
        }
        for a in &mut adj {
            a.sort_unstable();
            a.dedup();
        }
        // vertex colouring: a vertex's "dofs" are itself and its element neighbours
        let verts: Vec<u32> = (0..n as u32).collect();
        let colors = color(verts, n, |&v| adj[v as usize].clone());
        Vbd {
            gravity: V3::from_f64(gravity),
            substeps,
            iterations,
            off,
            inc,
            colors,
            y: vec![V3::zero(); n],
            obstacles: Vec::new(),
        }
    }

    pub fn num_colors(&self) -> usize {
        self.colors.colors.len()
    }

    /// Advance one frame.
    pub fn step(&mut self, m: &mut Model<R>, dt: f64) {
        let h = R::f(dt / self.substeps as f64);
        for _ in 0..self.substeps {
            self.substep(m, h);
        }
    }

    fn substep(&mut self, m: &mut Model<R>, h: R) {
        let g = self.gravity;
        for i in 0..m.n() {
            let p = m.x.get(i);
            m.x_prev[i] = p;
            if m.inv_mass[i] > R::ZERO {
                let y = p + m.v[i] * h + g * (h * h);
                self.y[i] = y;
                m.x.set(i, y);
            } else {
                self.y[i] = p;
            }
        }
        let inv_h2 = R::ONE / (h * h);
        for _ in 0..self.iterations {
            for r in &self.colors.colors {
                let verts = &self.colors.items[r.clone()];
                let me = &*self;
                let mm = &*m;
                let f = |&v: &u32| me.vertex(mm, v as usize, inv_h2);
                #[cfg(feature = "parallel")]
                if verts.len() >= 96 {
                    verts.par_iter().with_min_len(64).for_each(f);
                    continue;
                }
                verts.iter().for_each(f);
            }
            // obstacles
            for i in 0..m.n() {
                if m.inv_mass[i] <= R::ZERO {
                    continue;
                }
                let r = m.contact[i].radius;
                let mut x = m.x.get(i);
                for o in &self.obstacles {
                    let (hit, _) = o.query(x);
                    if hit.phi < r {
                        x += hit.n * (r - hit.phi);
                    }
                }
                m.x.set(i, x);
            }
        }
        let ih = R::ONE / h;
        for i in 0..m.n() {
            if m.inv_mass[i] > R::ZERO {
                m.v[i] = (m.x.get(i) - m.x_prev[i]) * ih;
            }
        }
    }

    fn vertex(&self, m: &Model<R>, i: usize, inv_h2: R) {
        if m.inv_mass[i] <= R::ZERO {
            return;
        }
        let xi = m.x.get(i);
        let mass = m.mass[i];
        let mut f = (self.y[i] - xi) * (mass * inv_h2);
        let mut hm = M3::identity().scale(mass * inv_h2);
        for inc in &self.inc[self.off[i] as usize..self.off[i + 1] as usize] {
            if inc.kind == 0 {
                let c = &m.membranes.items[inc.elem as usize];
                let p = [
                    m.x.get(c.v[0] as usize),
                    m.x.get(c.v[1] as usize),
                    m.x.get(c.v[2] as usize),
                ];
                let col = |k: usize| p[0] * c.c[0][k] + p[1] * c.c[1][k] + p[2] * c.c[2][k];
                let (f0, f1) = (col(0), col(1));
                let (l0, l1) = (f0.norm(), f1.norm());
                if l0 <= R::EPS || l1 <= R::EPS {
                    continue;
                }
                let n0 = f0 * (R::ONE / l0);
                let n1 = f1 * (R::ONE / l1);
                let cs = n0.dot(n1);
                let s = inc.slot as usize;
                let (ci0, ci1) = (c.c[s][0], c.c[s][1]);
                // warp/weft stretch
                for (k, (nk, lk, cik)) in [(n0, l0, ci0), (n1, l1, ci1)].iter().enumerate() {
                    let kk = R::ONE / c.alpha[k];
                    let cval = *lk - R::ONE;
                    let grad = *nk * *cik;
                    f -= grad * (kk * cval);
                    hm = hm.add(&M3::outer(grad, grad).scale(kk));
                    if cval > R::ZERO {
                        let proj = M3::identity().add(&M3::outer(*nk, *nk).scale(-R::ONE));
                        hm = hm.add(&proj.scale(kk * cval * *cik * *cik / *lk));
                    }
                }
                // shear
                let ks = R::ONE / c.alpha[2];
                let gs0 = (n1 - n0 * cs) * (R::ONE / l0);
                let gs1 = (n0 - n1 * cs) * (R::ONE / l1);
                let grad = gs0 * ci0 + gs1 * ci1;
                f -= grad * (ks * cs);
                hm = hm.add(&M3::outer(grad, grad).scale(ks));
            } else {
                let hg = &m.hinges.items[inc.elem as usize];
                let mut cv = V3::zero();
                for k in 0..4 {
                    if k == 3 && hg.v[3] == hg.v[1] {
                        continue;
                    }
                    cv += m.x.get(hg.v[k] as usize) * hg.k[k];
                }
                let kb = R::ONE / hg.alpha;
                let ki = hg.k[inc.slot as usize];
                f -= cv * (kb * ki);
                hm = hm.add(&M3::identity().scale(kb * ki * ki));
            }
        }
        if let Some(inv) = hm.inverse() {
            let dx = inv.mul_v(f);
            if dx.is_finite() {
                m.x.set(i, xi + dx);
            }
        }
    }
}
