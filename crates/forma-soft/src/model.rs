//! The simulated model: particles in structure-of-arrays form and the constraint sets, each
//! sorted by graph colour. Built in f64 by [`SceneBuilder`] and instantiated at any [`Real`].

use crate::material::{Fabric, Rope, Solid};
use crate::mesh::{edges_and_hinges, signed_vol, ClothMesh, TetMesh};
use crate::real::{AtomicV3s, Quat, Real, M3, V3};
use std::ops::Range;

/// What an object is (for reporting and per-object options).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ObjectKind {
    Cloth,
    Rope,
    Rod,
    Solid,
    Point,
}

/// One simulated object: a contiguous range of particles and of surface triangles.
#[derive(Clone, Debug)]
pub struct Object {
    pub name: String,
    pub kind: ObjectKind,
    pub particles: Range<usize>,
    /// Range in [`Model::tris`] (render/collision surface).
    pub tris: Range<usize>,
    /// Range in [`Model::edges`] (collision edges; for ropes, the segments).
    pub edges: Range<usize>,
}

/// Triangle membrane element (orthotropic strain-based constraint, 3 scalar parts).
#[derive(Clone, Copy, Debug, Default)]
pub struct Membrane<R> {
    pub v: [u32; 3],
    /// F = Σ_i x_i c_i : the deformation gradient columns are weighted sums of the vertices.
    pub c: [[R; 2]; 3],
    /// Compliances of warp stretch, weft stretch and shear: 1/(k·A).
    pub alpha: [R; 3],
    /// Rayleigh damping time (s).
    pub beta: R,
}

/// Quadratic (isometric) bending element on a hinge.
#[derive(Clone, Copy, Debug, Default)]
pub struct Hinge<R> {
    pub v: [u32; 4],
    pub k: [R; 4],
    pub alpha: R,
    pub beta: R,
}

/// Rotation-free plate-bending triangle (the "basic plate triangle" of Oñate & Zárate 2000):
/// a constant curvature tensor per triangle, S = Σ_i θ_i |e_i| / (2 A) t_i t_iᵀ, from the
/// dihedral angles θ_i at its three edges (t_i: in-plane unit normal of edge i at rest), with
/// the orthotropic plate energy ½ A (D11 S_uu² + D22 S_vv² + 4 D66 S_uv²). Written as
/// E = ½ (θ − θ̄)ᵀ G (θ − θ̄) with G constant. Used by the global (Newton) solve; consistent for
/// plates (the per-edge hinge energy is not: it converges to a cantilever 25–30 % too soft).
#[derive(Clone, Copy, Debug, Default)]
pub struct TriBend<R> {
    /// Own vertices (winding order), then the vertex opposite edge i (edge i = (v[i+1], v[i+2]))
    /// in the neighbouring triangle, `u32::MAX` on a boundary edge.
    pub v: [u32; 6],
    pub g: [[R; 3]; 3],
    /// Rest dihedral angles.
    pub rest: [R; 3],
    /// Rayleigh damping time (s), as the hinges'.
    pub beta: R,
}

/// Distance constraint (rope segment, tether, spring).
#[derive(Clone, Copy, Debug, Default)]
pub struct Dist<R> {
    pub v: [u32; 2],
    pub rest: R,
    pub alpha: R,
    pub beta: R,
    /// Unilateral: only acts when stretched beyond `rest` (tethers).
    pub unilateral: bool,
}

/// A rope's chain of distance constraints, solved directly (tridiagonal) per substep.
#[derive(Clone, Debug, Default)]
pub struct Chain<R> {
    /// First particle; the chain links `first + j` and `first + j + 1`.
    pub first: u32,
    pub rest: Vec<R>,
    pub alpha: Vec<R>,
    pub beta: R,
}

impl<R> Chain<R> {
    pub fn links(&self) -> usize {
        self.rest.len()
    }
}

/// Tetrahedron: St. Venant–Kirchhoff Green-strain constraints plus a volume constraint.
#[derive(Clone, Copy, Debug, Default)]
pub struct Tet<R> {
    pub v: [u32; 4],
    pub dm_inv: M3<R>,
    /// Compliance of det F − 1: 1/(λV).
    pub alpha_h: R,
    /// Compliance of a normal Green-strain component: 1/(2μV) (shear components: half).
    pub alpha_d: R,
    pub beta: R,
}

/// Cosserat rod stretch–shear element: particles p0, p1 and the segment frame q.
#[derive(Clone, Copy, Debug, Default)]
pub struct RodSS<R> {
    pub p: [u32; 2],
    pub q: u32,
    pub rest: R,
    pub alpha: R,
}

/// Cosserat rod bend–twist element between two adjacent segment frames.
#[derive(Clone, Copy, Debug, Default)]
pub struct RodBT<R> {
    pub q: [u32; 2],
    /// Rest Darboux vector (imaginary part of q0* q1 at rest).
    pub rest: V3<R>,
    /// Compliance per axis in the segment frame (bend x, bend y, twist).
    pub alpha: V3<R>,
}

/// Constraints of one kind, sorted so that each colour is a contiguous range; no two
/// constraints in a colour share a degree of freedom.
#[derive(Clone, Debug, Default)]
pub struct Colored<C> {
    pub items: Vec<C>,
    pub colors: Vec<Range<usize>>,
}

impl<C> Colored<C> {
    pub fn len(&self) -> usize {
        self.items.len()
    }
    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }
}

/// Greedy first-fit colouring by shared degrees of freedom; deterministic (input order).
/// Returns the items sorted by colour (stable within a colour) and the colour ranges.
pub fn color<C: Clone>(items: Vec<C>, n_dof: usize, dofs: impl Fn(&C) -> Vec<u32>) -> Colored<C> {
    let mut used: Vec<u128> = vec![0; n_dof];
    let mut color_of = Vec::with_capacity(items.len());
    let mut max_c = 0usize;
    for it in &items {
        let d = dofs(it);
        let mut mask = 0u128;
        for &v in &d {
            mask |= used[v as usize];
        }
        let c = (!mask).trailing_zeros() as usize;
        assert!(c < 128, "more than 128 colours; mesh valence too high");
        for &v in &d {
            used[v as usize] |= 1u128 << c;
        }
        color_of.push(c);
        max_c = max_c.max(c + 1);
    }
    let mut order: Vec<usize> = (0..items.len()).collect();
    order.sort_by_key(|&i| color_of[i]); // stable
    let mut colors = Vec::new();
    let mut start = 0;
    for c in 0..max_c {
        let n = color_of.iter().filter(|&&k| k == c).count();
        colors.push(start..start + n);
        start += n;
    }
    let sorted = order.into_iter().map(|i| items[i].clone()).collect();
    Colored {
        items: sorted,
        colors,
    }
}

/// Per-particle contact material.
#[derive(Clone, Copy, Debug, Default)]
pub struct ContactMat<R> {
    /// Half of the collision thickness (m).
    pub radius: R,
    pub mu_s: R,
    pub mu_k: R,
}

/// Aerodynamic coefficients of a cloth surface.
#[derive(Clone, Copy, Debug)]
pub struct Aero {
    /// Normal (pressure) drag coefficient of a flat plate.
    pub cn: f64,
    /// Tangential (skin friction) coefficient.
    pub ct: f64,
}

impl Default for Aero {
    /// Flat plate normal to the flow: Cd ≈ 1.17–1.28 (Hoerner, *Fluid-Dynamic Drag*, 1965);
    /// tangential skin friction ~0.02 (estimated for a woven surface).
    fn default() -> Self {
        Aero { cn: 1.2, ct: 0.02 }
    }
}

/// The model in f64 as the builder assembles it.
#[derive(Clone, Debug, Default)]
pub struct SceneBuilder {
    pub pos: Vec<[f64; 3]>,
    pub mass: Vec<f64>,
    pub kinematic: Vec<bool>,
    pub contact: Vec<ContactMat<f64>>,
    pub object_of: Vec<u32>,
    pub objects: Vec<Object>,
    pub tris: Vec<[u32; 3]>,
    pub tri_aero: Vec<bool>,
    pub edges: Vec<[u32; 2]>,
    pub membranes: Vec<Membrane<f64>>,
    pub hinges: Vec<Hinge<f64>>,
    pub tribends: Vec<TriBend<f64>>,
    pub dists: Vec<Dist<f64>>,
    pub tets: Vec<Tet<f64>>,
    pub quats: Vec<Quat<f64>>,
    /// Rotational inertia per segment frame (kg·m², isotropic approximation) — 0 = fixed.
    pub q_inertia: Vec<f64>,
    pub rod_ss: Vec<RodSS<f64>>,
    pub rod_bt: Vec<RodBT<f64>>,
    pub chains: Vec<Chain<f64>>,
    /// Tether of each particle: (pin, rest length) — set by [`SceneBuilder::tethers`].
    pub tether: Vec<Option<(u32, f64)>>,
    pub aero: Aero,
}

/// Options for a cloth panel.
#[derive(Clone, Debug)]
pub struct ClothOptions {
    pub name: String,
    /// Bending model on (cloth) or off (membrane only).
    pub bending: bool,
    /// Subject to wind and drag.
    pub aero: bool,
    /// Multiply the fabric's collision thickness (e.g. to make it visible at coarse meshes).
    pub thickness: Option<f64>,
    /// Multi-scale long-range stretch limits (see [`SceneBuilder::long_range`]); `None` = off.
    /// Default: on, at the strain the fabric reaches under [`LONG_RANGE_TENSION`].
    pub long_range: Option<f64>,
}

/// Tension (N/m) at which the long-range stretch limits engage by default: ten times the
/// largest membrane tension of the draping scenarios (≤ 5 N/m), so they bound only solver lag.
pub const LONG_RANGE_TENSION: f64 = 50.0;

impl Default for ClothOptions {
    fn default() -> Self {
        ClothOptions {
            name: "cloth".into(),
            bending: true,
            aero: true,
            thickness: None,
            long_range: Some(0.0),
        }
    }
}

/// Rayleigh damping time for a target damping ratio at a reference angular frequency:
/// β = 2ξ/ω.
pub fn rayleigh(ratio: f64, omega: f64) -> f64 {
    2.0 * ratio / omega
}

/// Reference frequencies (rad/s) at which the damping ratios are applied: bending motion of
/// draped cloth is dominated by ~1 Hz modes; in-plane stretch waves of a 1 m panel by ~100 Hz.
pub const OMEGA_BEND: f64 = std::f64::consts::TAU;
pub const OMEGA_MEMBRANE: f64 = std::f64::consts::TAU * 100.0;

impl SceneBuilder {
    pub fn new() -> SceneBuilder {
        SceneBuilder::default()
    }

    fn add_particles(&mut self, pos: &[[f64; 3]], contact: ContactMat<f64>, obj: u32) -> usize {
        let base = self.pos.len();
        for p in pos {
            self.pos.push(*p);
            self.mass.push(0.0);
            self.kinematic.push(false);
            self.contact.push(contact);
            self.object_of.push(obj);
        }
        base
    }

    /// Add a cloth panel. Masses are lumped (one third of each triangle's mass per vertex).
    pub fn add_cloth(&mut self, mesh: &ClothMesh, fab: &Fabric, opt: &ClothOptions) -> usize {
        let obj = self.objects.len() as u32;
        let th = opt.thickness.unwrap_or(fab.thickness);
        let cm = ContactMat {
            radius: 0.5 * th,
            mu_s: fab.friction_static,
            mu_k: fab.friction_kinetic,
        };
        let base = self.add_particles(&mesh.pos, cm, obj);
        let t0 = self.tris.len();
        let e0 = self.edges.len();
        let beta_m = rayleigh(fab.membrane_damping_ratio, OMEGA_MEMBRANE);
        let beta_b = rayleigh(fab.bend_damping_ratio, OMEGA_BEND);
        for (ti, t) in mesh.tris.iter().enumerate() {
            let uv = |k: usize| match &mesh.tri_uv {
                Some(tu) => tu[ti][k],
                None => mesh.uv[t[k] as usize],
            };
            let (a, b, c) = (uv(0), uv(1), uv(2));
            let e1 = [b[0] - a[0], b[1] - a[1]];
            let e2 = [c[0] - a[0], c[1] - a[1]];
            let det = e1[0] * e2[1] - e1[1] * e2[0];
            let area = 0.5 * det.abs();
            assert!(area > 0.0, "degenerate rest triangle");
            // Dm = [e1 e2] (columns); Dm^-1
            let inv = [[e2[1] / det, -e2[0] / det], [-e1[1] / det, e1[0] / det]];
            // F = (xb - xa) inv[0][k] + (xc - xa) inv[1][k]
            let cb = [inv[0][0], inv[0][1]];
            let cc = [inv[1][0], inv[1][1]];
            let ca = [-(cb[0] + cc[0]), -(cb[1] + cc[1])];
            let gt = |k: usize| t[k] + base as u32;
            self.membranes.push(Membrane {
                v: [gt(0), gt(1), gt(2)],
                c: [ca, cb, cc],
                alpha: [
                    1.0 / (fab.stretch_u * area),
                    1.0 / (fab.stretch_v * area),
                    1.0 / (fab.shear * area),
                ],
                beta: beta_m,
            });
            let m3 = fab.areal_density * area / 3.0;
            for k in 0..3 {
                self.mass[gt(k) as usize] += m3;
            }
            self.tris.push([gt(0), gt(1), gt(2)]);
            self.tri_aero.push(opt.aero);
        }
        let (edges, hinges) = edges_and_hinges(&mesh.tris);
        for e in &edges {
            self.edges.push([e[0] + base as u32, e[1] + base as u32]);
        }
        if opt.bending {
            for tb in
                tri_bend_elements(&mesh.tris, &mesh.uv, mesh.tri_uv.as_deref(), &mesh.pos, fab)
            {
                let mut tb = tb;
                for v in &mut tb.v {
                    if *v != u32::MAX {
                        *v += base as u32;
                    }
                }
                self.tribends.push(tb);
            }
            // XPBD hinges need per-vertex rest coordinates (not available for welded tubes)
            let hinge_list = if mesh.tri_uv.is_some() {
                &[][..]
            } else {
                &hinges[..]
            };
            for h in hinge_list {
                if let Some(hg) = hinge_element(&mesh.uv, h.v, fab, beta_b) {
                    let mut hg = hg;
                    for v in &mut hg.v {
                        *v += base as u32;
                    }
                    self.hinges.push(hg);
                }
            }
        }
        self.objects.push(Object {
            name: opt.name.clone(),
            kind: ObjectKind::Cloth,
            particles: base..self.pos.len(),
            tris: t0..self.tris.len(),
            edges: e0..self.edges.len(),
        });
        if let Some(extra) = opt.long_range {
            // default slack: the strain at LONG_RANGE_TENSION in the softer direction
            let eps = if extra > 0.0 {
                extra
            } else {
                LONG_RANGE_TENSION / fab.stretch_u.min(fab.stretch_v)
            };
            self.long_range(&mesh.uv, base, eps);
        }
        base
    }

    /// Multi-scale long-range stretch limits on a flat panel: at spacings of 2, 4, 8, … mean
    /// edge lengths, the vertex nearest each node of a coarse grid in rest (uv) coordinates is
    /// linked to its coarse neighbours (axes and diagonals) by a unilateral distance limit at
    /// the rest distance × (1 + `eps`). For a flat rest state the rest distance is the geodesic,
    /// which no isometric or compressive deformation can exceed, so the limits remove only the
    /// slow propagation of tension through Gauss–Seidel sweeps (O(N²) sweeps for N rows), not
    /// any physical freedom below the strain `eps`.
    pub fn long_range(&mut self, uv: &[[f64; 2]], base: usize, eps: f64) {
        let n = uv.len();
        if n < 9 {
            return;
        }
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for p in uv {
            for k in 0..2 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let area = ((hi[0] - lo[0]) * (hi[1] - lo[1])).max(1e-12);
        let h0 = (area / n as f64).sqrt();
        let size = (hi[0] - lo[0]).max(hi[1] - lo[1]);
        let mut s = 2.0 * h0;
        while s < 0.75 * size {
            let nx = ((hi[0] - lo[0]) / s).floor() as i64 + 1;
            let ny = ((hi[1] - lo[1]) / s).floor() as i64 + 1;
            // representative per coarse node: nearest vertex within s/2
            let mut rep: Vec<Option<(f64, usize)>> = vec![None; (nx * ny) as usize];
            for (i, p) in uv.iter().enumerate() {
                let gx = ((p[0] - lo[0]) / s).round() as i64;
                let gy = ((p[1] - lo[1]) / s).round() as i64;
                if gx < 0 || gy < 0 || gx >= nx || gy >= ny {
                    continue;
                }
                let cx = lo[0] + gx as f64 * s;
                let cy = lo[1] + gy as f64 * s;
                let d = (p[0] - cx).hypot(p[1] - cy);
                if d > 0.5 * s {
                    continue;
                }
                let slot = &mut rep[(gy * nx + gx) as usize];
                if slot.is_none_or(|(bd, _)| d < bd) {
                    *slot = Some((d, i));
                }
            }
            for gy in 0..ny {
                for gx in 0..nx {
                    let Some((_, a)) = rep[(gy * nx + gx) as usize] else {
                        continue;
                    };
                    for (dx, dy) in [(1, 0), (0, 1), (1, 1), (1, -1)] {
                        let (bx, by) = (gx + dx, gy + dy);
                        if bx < 0 || by < 0 || bx >= nx || by >= ny {
                            continue;
                        }
                        let Some((_, b)) = rep[(by * nx + bx) as usize] else {
                            continue;
                        };
                        let rest = (uv[a][0] - uv[b][0]).hypot(uv[a][1] - uv[b][1]);
                        self.dists.push(Dist {
                            v: [(base + a) as u32, (base + b) as u32],
                            rest: rest * (1.0 + eps),
                            alpha: 0.0,
                            beta: 0.0,
                            unilateral: true,
                        });
                    }
                }
            }
            s *= 2.0;
        }
    }

    /// Add a rope as a particle chain with distance (EA) and quadratic three-point bending (EI)
    /// constraints. Mass lumped: half of each segment per end.
    pub fn add_rope(&mut self, pts: &[[f64; 3]], rope: &Rope, name: &str) -> usize {
        let obj = self.objects.len() as u32;
        let cm = ContactMat {
            radius: rope.radius,
            mu_s: rope.friction_static,
            mu_k: rope.friction_kinetic,
        };
        let base = self.add_particles(pts, cm, obj);
        let e0 = self.edges.len();
        let n = pts.len();
        let omega = OMEGA_BEND;
        let mut chain = Chain {
            first: base as u32,
            rest: Vec::new(),
            alpha: Vec::new(),
            beta: rayleigh(rope.damping_ratio, OMEGA_MEMBRANE),
        };
        for i in 0..n - 1 {
            let l = dist(pts[i], pts[i + 1]);
            let m = rope.linear_density * l;
            self.mass[base + i] += 0.5 * m;
            self.mass[base + i + 1] += 0.5 * m;
            chain.rest.push(l);
            chain.alpha.push(l / rope.ea);
            self.edges.push([(base + i) as u32, (base + i + 1) as u32]);
        }
        self.chains.push(chain);
        if rope.ei > 0.0 {
            for i in 1..n - 1 {
                // c = (x0 - x1)/l0 - (x1 - x2)/l1 ... uniform form: curvature vector
                let l0 = dist(pts[i - 1], pts[i]);
                let l1 = dist(pts[i], pts[i + 1]);
                let lm = 0.5 * (l0 + l1);
                // discrete curvature κ ≈ (x0/l0 - x1 (1/l0 + 1/l1) + x2/l1) / lm
                let k = [
                    1.0 / (l0 * lm),
                    -(1.0 / l0 + 1.0 / l1) / lm,
                    1.0 / (l1 * lm),
                    0.0,
                ];
                // energy ½ EI κ² lm  → stiffness EI·lm on the vector c = Σ k_i x_i
                self.hinges.push(Hinge {
                    v: [
                        (base + i - 1) as u32,
                        (base + i) as u32,
                        (base + i + 1) as u32,
                        (base + i) as u32,
                    ],
                    k,
                    alpha: 1.0 / (rope.ei * lm),
                    beta: rayleigh(rope.damping_ratio, omega),
                });
            }
        }
        self.objects.push(Object {
            name: name.into(),
            kind: ObjectKind::Rope,
            particles: base..self.pos.len(),
            tris: self.tris.len()..self.tris.len(),
            edges: e0..self.edges.len(),
        });
        base
    }

    /// Add a Cosserat rod (positions plus one orientation per segment): stretch–shear and
    /// bend–twist constraints after Kugelstadt & Schömer, "Position and Orientation Based
    /// Cosserat Rods" (SCA 2016).
    pub fn add_rod(&mut self, pts: &[[f64; 3]], rope: &Rope, name: &str) -> usize {
        let obj = self.objects.len() as u32;
        let cm = ContactMat {
            radius: rope.radius,
            mu_s: rope.friction_static,
            mu_k: rope.friction_kinetic,
        };
        let base = self.add_particles(pts, cm, obj);
        let e0 = self.edges.len();
        let q0 = self.quats.len();
        let n = pts.len();
        for i in 0..n - 1 {
            let a = V3::<f64>::from_f64(pts[i]);
            let b = V3::<f64>::from_f64(pts[i + 1]);
            let l = (b - a).norm();
            let m = rope.linear_density * l;
            self.mass[base + i] += 0.5 * m;
            self.mass[base + i + 1] += 0.5 * m;
            // frame whose e3 axis points along the segment
            let d = (b - a).normalized();
            let z = V3::new(0.0, 0.0, 1.0);
            let axis = z.cross(d);
            let s = axis.norm();
            let q = if s < 1e-12 {
                if d.z > 0.0 {
                    Quat::identity()
                } else {
                    Quat::from_axis_angle(V3::new(1.0, 0.0, 0.0), std::f64::consts::PI)
                }
            } else {
                Quat::from_axis_angle(axis, s.atan2(z.dot(d)))
            };
            self.quats.push(q);
            // solid-cylinder inertia about a diameter (the larger one), lumped isotropic
            let r = rope.radius;
            self.q_inertia.push(m * (3.0 * r * r + l * l) / 12.0);
            self.rod_ss.push(RodSS {
                p: [(base + i) as u32, (base + i + 1) as u32],
                q: (q0 + i) as u32,
                rest: l,
                // C is a strain: energy ½ EA l |C|²
                alpha: 1.0 / (rope.ea * l),
            });
            self.edges.push([(base + i) as u32, (base + i + 1) as u32]);
        }
        for i in 0..n.saturating_sub(2) {
            let qa = self.quats[q0 + i];
            let qb = self.quats[q0 + i + 1];
            let darb = qa.conj().qmul(qb);
            let l = 0.5 * (dist(pts[i], pts[i + 1]) + dist(pts[i + 1], pts[i + 2]));
            // Ω ≈ (l/2) κ → energy ½ EI κ² l = ½ (4 EI / l) Ω²
            let kb = 4.0 * rope.ei / l;
            let kt = 4.0 * rope.gj / l;
            self.rod_bt.push(RodBT {
                q: [(q0 + i) as u32, (q0 + i + 1) as u32],
                rest: if darb.w >= 0.0 { darb.v } else { -darb.v },
                alpha: V3::new(1.0 / kb, 1.0 / kb, 1.0 / kt),
            });
        }
        self.objects.push(Object {
            name: name.into(),
            kind: ObjectKind::Rod,
            particles: base..self.pos.len(),
            tris: self.tris.len()..self.tris.len(),
            edges: e0..self.edges.len(),
        });
        base
    }

    /// Add a tetrahedral soft solid.
    pub fn add_solid(&mut self, mesh: &TetMesh, solid: &Solid, name: &str) -> usize {
        let obj = self.objects.len() as u32;
        let cm = ContactMat {
            radius: 0.0,
            mu_s: solid.friction_static,
            mu_k: solid.friction_kinetic,
        };
        let base = self.add_particles(&mesh.pos, cm, obj);
        let (mu, la) = solid.lame();
        let t0 = self.tris.len();
        let e0 = self.edges.len();
        for t in &mesh.tets {
            let p = |k: usize| V3::<f64>::from_f64(mesh.pos[t[k] as usize]);
            let dm = M3 {
                r: [p(1) - p(0), p(2) - p(0), p(3) - p(0)],
            }
            .transpose(); // columns are edges
            let Some(inv) = dm.inverse() else { continue };
            let vol = signed_vol(&mesh.pos, t);
            for &tk in t {
                self.mass[base + tk as usize] += solid.density * vol / 4.0;
            }
            self.tets.push(Tet {
                v: [
                    t[0] + base as u32,
                    t[1] + base as u32,
                    t[2] + base as u32,
                    t[3] + base as u32,
                ],
                dm_inv: inv,
                alpha_h: 1.0 / (la * vol),
                alpha_d: 1.0 / (2.0 * mu * vol),
                beta: rayleigh(solid.damping_ratio, OMEGA_MEMBRANE),
            });
        }
        for f in &mesh.surface {
            self.tris
                .push([f[0] + base as u32, f[1] + base as u32, f[2] + base as u32]);
            self.tri_aero.push(false);
        }
        let (edges, _) = edges_and_hinges(&mesh.surface);
        for e in edges {
            self.edges.push([e[0] + base as u32, e[1] + base as u32]);
        }
        self.objects.push(Object {
            name: name.into(),
            kind: ObjectKind::Solid,
            particles: base..self.pos.len(),
            tris: t0..self.tris.len(),
            edges: e0..self.edges.len(),
        });
        base
    }

    /// A free point mass (e.g. a pendulum bob), collision radius `r`.
    pub fn add_point(&mut self, p: [f64; 3], mass: f64, r: f64, name: &str) -> usize {
        let obj = self.objects.len() as u32;
        let base = self.add_particles(
            &[p],
            ContactMat {
                radius: r,
                mu_s: 0.5,
                mu_k: 0.4,
            },
            obj,
        );
        self.mass[base] = mass;
        self.objects.push(Object {
            name: name.into(),
            kind: ObjectKind::Point,
            particles: base..base + 1,
            tris: self.tris.len()..self.tris.len(),
            edges: self.edges.len()..self.edges.len(),
        });
        base
    }

    /// Add mass to a particle (e.g. a bob at a rope end).
    pub fn add_mass(&mut self, i: usize, m: f64) {
        self.mass[i] += m;
    }

    /// Connect two particles with a (stiff) distance constraint of the current length.
    pub fn link(&mut self, a: usize, b: usize, stiffness: f64) {
        let l = dist(self.pos[a], self.pos[b]);
        self.dists.push(Dist {
            v: [a as u32, b as u32],
            rest: l,
            alpha: if stiffness > 0.0 { l / stiffness } else { 0.0 },
            beta: 0.0,
            unilateral: false,
        });
    }

    /// Make a particle kinematic (infinite mass; its position is scripted).
    pub fn pin(&mut self, i: usize) {
        self.kinematic[i] = true;
    }

    /// Long-range attachments (tethers) from every pinned particle of `obj` to its other
    /// particles: unilateral distance limits at the rest geodesic distance times `slack`
    /// (Kim, Chentanez, Müller, "Long Range Attachments", SCA 2012). Only for cloth whose
    /// rest geodesics are straight lines in uv (flat panels).
    pub fn tethers(&mut self, obj: usize, slack: f64) {
        let range = self.objects[obj].particles.clone();
        let pinned: Vec<usize> = range.clone().filter(|&i| self.kinematic[i]).collect();
        for i in range {
            if self.kinematic[i] {
                continue;
            }
            // nearest pin by rest distance
            let mut best: Option<(f64, usize)> = None;
            for &p in &pinned {
                let d = dist(self.rest_pos(p), self.rest_pos(i));
                if best.is_none_or(|(bd, _)| d < bd) {
                    best = Some((d, p));
                }
            }
            if let Some((d, p)) = best {
                if self.tether.len() < self.pos.len() {
                    self.tether.resize(self.pos.len(), None);
                }
                self.tether[i] = Some((p as u32, d * slack));
                self.dists.push(Dist {
                    v: [p as u32, i as u32],
                    rest: d * slack,
                    alpha: 0.0,
                    beta: 0.0,
                    unilateral: true,
                });
            }
        }
    }

    fn rest_pos(&self, i: usize) -> [f64; 3] {
        self.pos[i]
    }

    /// Instantiate at scalar `R`, colouring every constraint set.
    pub fn build<R: Real>(&self) -> Model<R> {
        let n = self.pos.len();
        let cv = |v: [f64; 3]| V3::<R>::from_f64(v);
        let x: Vec<V3<R>> = self.pos.iter().map(|&p| cv(p)).collect();
        let inv_mass: Vec<R> = (0..n)
            .map(|i| {
                if self.kinematic[i] || self.mass[i] <= 0.0 {
                    R::ZERO
                } else {
                    R::f(1.0 / self.mass[i])
                }
            })
            .collect();
        let memb: Vec<Membrane<R>> = self
            .membranes
            .iter()
            .map(|m| Membrane {
                v: m.v,
                c: m.c.map(|r| r.map(R::f)),
                alpha: m.alpha.map(R::f),
                beta: R::f(m.beta),
            })
            .collect();
        let hinges: Vec<Hinge<R>> = self
            .hinges
            .iter()
            .map(|h| Hinge {
                v: h.v,
                k: h.k.map(R::f),
                alpha: R::f(h.alpha),
                beta: R::f(h.beta),
            })
            .collect();
        let tribends: Vec<TriBend<R>> = self
            .tribends
            .iter()
            .map(|t| TriBend {
                v: t.v,
                g: t.g.map(|r| r.map(R::f)),
                rest: t.rest.map(R::f),
                beta: R::f(t.beta),
            })
            .collect();
        let dists: Vec<Dist<R>> = self
            .dists
            .iter()
            .map(|d| Dist {
                v: d.v,
                rest: R::f(d.rest),
                alpha: R::f(d.alpha),
                beta: R::f(d.beta),
                unilateral: d.unilateral,
            })
            .collect();
        let tets: Vec<Tet<R>> = self
            .tets
            .iter()
            .map(|t| Tet {
                v: t.v,
                dm_inv: M3 {
                    r: t.dm_inv.r.map(|r| r.cast()),
                },
                alpha_h: R::f(t.alpha_h),
                alpha_d: R::f(t.alpha_d),
                beta: R::f(t.beta),
            })
            .collect();
        let rod_ss: Vec<RodSS<R>> = self
            .rod_ss
            .iter()
            .map(|r| RodSS {
                p: r.p,
                q: r.q,
                rest: R::f(r.rest),
                alpha: R::f(r.alpha),
            })
            .collect();
        let rod_bt: Vec<RodBT<R>> = self
            .rod_bt
            .iter()
            .map(|r| RodBT {
                q: r.q,
                rest: r.rest.cast(),
                alpha: r.alpha.cast(),
            })
            .collect();
        let kin = &self.kinematic;
        let free = |v: &[u32]| {
            let mut out: Vec<u32> = v.iter().copied().filter(|&i| !kin[i as usize]).collect();
            out.sort_unstable();
            out.dedup();
            out
        };
        let nq = self.quats.len();
        // stretch-shear touches 2 particles and one frame: frames are numbered after particles
        let rod_ss = color(rod_ss, n + nq, |r| vec![r.p[0], r.p[1], n as u32 + r.q]);
        let rod_bt = color(rod_bt, nq.max(1), |r| vec![r.q[0], r.q[1]]);
        let quats: Vec<Quat<R>> = self
            .quats
            .iter()
            .map(|q| Quat {
                w: R::f(q.w),
                v: q.v.cast(),
            })
            .collect();
        Model {
            x: AtomicV3s::from_slice(&x),
            x_prev: x.clone(),
            v: vec![V3::zero(); n],
            mass: self.mass.iter().map(|&m| R::f(m)).collect(),
            inv_mass,
            kinematic: self.kinematic.clone(),
            contact: self
                .contact
                .iter()
                .map(|c| ContactMat {
                    radius: R::f(c.radius),
                    mu_s: R::f(c.mu_s),
                    mu_k: R::f(c.mu_k),
                })
                .collect(),
            object_of: self.object_of.clone(),
            objects: self.objects.clone(),
            tris: self.tris.clone(),
            tri_aero: self.tri_aero.clone(),
            edges: self.edges.clone(),
            // kinematic particles are never written, so they do not constrain the colouring
            // (tethers all share their pin)
            membranes: color(memb, n, |m| free(&m.v)),
            hinges: color(hinges, n, |h| free(&h.v)),
            tribends,
            dists: color(dists, n, |d| free(&d.v)),
            tets: color(tets, n, |t| free(&t.v)),
            q: quats.iter().map(|q| std::sync::Mutex::new(*q)).collect(),
            q_prev: quats.clone(),
            omega: vec![V3::zero(); nq],
            q_inv_inertia: self
                .q_inertia
                .iter()
                .map(|&i| if i > 0.0 { R::f(1.0 / i) } else { R::ZERO })
                .collect(),
            q_inertia: self.q_inertia.iter().map(|&i| R::f(i)).collect(),
            rod_ss,
            rod_bt,
            chains: self
                .chains
                .iter()
                .map(|c| Chain {
                    first: c.first,
                    rest: c.rest.iter().map(|&v| R::f(v)).collect(),
                    alpha: c.alpha.iter().map(|&v| R::f(v)).collect(),
                    beta: R::f(c.beta),
                })
                .collect(),
            tether: (0..n)
                .map(|i| {
                    self.tether
                        .get(i)
                        .copied()
                        .flatten()
                        .map(|(p, l)| (p, R::f(l)))
                })
                .collect(),
            rest: x,
            aero: self.aero,
        }
    }
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Quadratic bending element on a hinge (Bergou, Wardetzky, Harmon, Zorin, Grinspun,
/// "A Quadratic Bending Model for Inextensible Surfaces", SGP 2006), built from rest uv.
/// Energy ½ k |Σ_i K_i x_i|² with k = B / (A0 + A1), B the bending rigidity across the
/// hinge (anisotropic: interpolated between warp and weft by the direction across the edge).
/// The constant is fixed by the plate energy ½ B κ² A of a sheet bent onto a cylinder
/// (`tests/derivation.rs`): Bergou's 3/(A0+A1) weight approximates 3 ∫ H²dA in this
/// normalisation.
/// Signed dihedral angle at edge (a, b) between triangle (a, b, c) and its neighbour with
/// opposite vertex d (0 when flat), and its gradient with respect to a, b, c, d
/// (Bridson, Marino & Fedkiw 2003).
pub fn dihedral(a: V3<f64>, b: V3<f64>, c: V3<f64>, d: V3<f64>) -> (f64, [V3<f64>; 4]) {
    let e = b - a;
    let el = e.norm();
    let n1 = e.cross(c - a);
    let n2 = (d - a).cross(e);
    let (l1, l2) = (n1.norm2(), n2.norm2());
    if el <= 1e-300 || l1 <= 1e-300 || l2 <= 1e-300 {
        return (0.0, [V3::zero(); 4]);
    }
    let eh = e * (1.0 / el);
    let (m1, m2) = (n1 * (1.0 / l1.sqrt()), n2 * (1.0 / l2.sqrt()));
    let theta = m1.cross(m2).dot(eh).atan2(m1.dot(m2));
    let u1 = n1 * (1.0 / l1);
    let u2 = n2 * (1.0 / l2);
    // signs for θ = atan2((m1 × m2)·ê, m1·m2) (checked against finite differences)
    let gc = u1 * (-el);
    let gd = u2 * (-el);
    let ga = u1 * (-(c - b).dot(eh)) + u2 * (-(d - b).dot(eh));
    let gb = u1 * ((c - a).dot(eh)) + u2 * ((d - a).dot(eh));
    (theta, [ga, gb, gc, gd])
}

/// Plate-bending triangles of a cloth panel (see [`TriBend`]).
pub fn tri_bend_elements(
    tris: &[[u32; 3]],
    uv: &[[f64; 2]],
    tri_uv: Option<&[[[f64; 2]; 3]]>,
    pos: &[[f64; 3]],
    fab: &Fabric,
) -> Vec<TriBend<f64>> {
    use std::collections::BTreeMap;
    let mut opp: BTreeMap<(u32, u32), Vec<(usize, u32)>> = BTreeMap::new();
    for (ti, t) in tris.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (t[(k + 1) % 3], t[(k + 2) % 3]);
            opp.entry((a.min(b), a.max(b)))
                .or_default()
                .push((ti, t[k]));
        }
    }
    let (d11, d22) = (fab.bend_u, fab.bend_v);
    // Huber's approximation for an orthotropic plate with ν = 0: 2 D66 = √(D11 D22)
    let d66 = 0.5 * (d11 * d22).sqrt();
    let p3 = |i: u32| {
        let q = pos[i as usize];
        V3::new(q[0], q[1], q[2])
    };
    let mut out = Vec::with_capacity(tris.len());
    for (ti, t) in tris.iter().enumerate() {
        let q = |k: usize| match tri_uv {
            Some(tu) => tu[ti][k],
            None => uv[t[k] as usize],
        };
        let area = 0.5
            * ((q(1)[0] - q(0)[0]) * (q(2)[1] - q(0)[1])
                - (q(1)[1] - q(0)[1]) * (q(2)[0] - q(0)[0]))
                .abs();
        if area <= 0.0 {
            continue;
        }
        let mut v = [u32::MAX; 6];
        v[..3].copy_from_slice(t);
        let mut m = [[0.0; 3]; 3]; // (uu, vv, uv) of t_i t_iᵀ scaled by s_i
        let mut rest = [0.0; 3];
        for i in 0..3 {
            let (a, b) = (t[(i + 1) % 3], t[(i + 2) % 3]);
            if let Some(list) = opp.get(&(a.min(b), a.max(b))) {
                if let Some(&(_, d)) = list.iter().find(|(tj, _)| *tj != ti) {
                    v[3 + i] = d;
                    rest[i] = dihedral(p3(a), p3(b), p3(t[i]), p3(d)).0;
                }
            }
            let (pa, pb) = (q((i + 1) % 3), q((i + 2) % 3));
            let ev = [pb[0] - pa[0], pb[1] - pa[1]];
            let len = (ev[0] * ev[0] + ev[1] * ev[1]).sqrt();
            let tn = [-ev[1] / len, ev[0] / len];
            let s = len / (2.0 * area);
            m[i] = [s * tn[0] * tn[0], s * tn[1] * tn[1], s * tn[0] * tn[1]];
        }
        let mut g = [[0.0; 3]; 3];
        for i in 0..3 {
            if v[3 + i] == u32::MAX {
                continue;
            }
            for j in 0..3 {
                if v[3 + j] == u32::MAX {
                    continue;
                }
                g[i][j] = area
                    * (d11 * m[i][0] * m[j][0]
                        + d22 * m[i][1] * m[j][1]
                        + 4.0 * d66 * m[i][2] * m[j][2]);
            }
        }
        out.push(TriBend {
            v,
            g,
            rest,
            beta: rayleigh(fab.bend_damping_ratio, OMEGA_BEND),
        });
    }
    out
}

fn hinge_element(uv: &[[f64; 2]], v: [u32; 4], fab: &Fabric, beta: f64) -> Option<Hinge<f64>> {
    let p = |i: u32| {
        let q = uv[i as usize];
        V3::new(q[0], q[1], 0.0)
    };
    let (x0, x1, x2, x3) = (p(v[0]), p(v[1]), p(v[2]), p(v[3]));
    let cot = |a: V3<f64>, b: V3<f64>| {
        let c = a.cross(b).norm();
        if c < 1e-300 {
            0.0
        } else {
            a.dot(b) / c
        }
    };
    let e0 = x1 - x0;
    let e1 = x2 - x0;
    let e2 = x3 - x0;
    let e3 = x2 - x1;
    let e4 = x3 - x1;
    let c01 = cot(e0, e1);
    let c02 = cot(e0, e2);
    let c03 = cot(-e0, e3);
    let c04 = cot(-e0, e4);
    let k = [c03 + c04, c01 + c02, -c01 - c03, -c02 - c04];
    let a0 = 0.5 * e0.cross(e1).norm();
    let a1 = 0.5 * e0.cross(e2).norm();
    if a0 + a1 <= 0.0 {
        return None;
    }
    // curvature across the edge acts along the in-plane normal of the edge
    let t = e0.normalized();
    let across = V3::new(-t.y, t.x, 0.0);
    let b = fab.bend_u * across.x * across.x + fab.bend_v * across.y * across.y;
    let stiff = b / (a0 + a1);
    Some(Hinge {
        v,
        k,
        alpha: 1.0 / stiff,
        beta,
    })
}

/// The model at scalar `R`.
#[derive(Debug)]
pub struct Model<R: Real> {
    /// Current positions (atomics: written by the coloured parallel passes).
    pub x: AtomicV3s<R>,
    /// Positions at the start of the substep.
    pub x_prev: Vec<V3<R>>,
    pub v: Vec<V3<R>>,
    pub mass: Vec<R>,
    pub inv_mass: Vec<R>,
    pub kinematic: Vec<bool>,
    pub contact: Vec<ContactMat<R>>,
    pub object_of: Vec<u32>,
    pub objects: Vec<Object>,
    pub tris: Vec<[u32; 3]>,
    pub tri_aero: Vec<bool>,
    pub edges: Vec<[u32; 2]>,
    pub membranes: Colored<Membrane<R>>,
    pub hinges: Colored<Hinge<R>>,
    /// Plate-bending triangles (global solve only).
    pub tribends: Vec<TriBend<R>>,
    pub dists: Colored<Dist<R>>,
    pub tets: Colored<Tet<R>>,
    /// Segment frames of Cosserat rods (behind a mutex each: written by the coloured passes).
    pub q: Vec<std::sync::Mutex<Quat<R>>>,
    pub q_prev: Vec<Quat<R>>,
    pub omega: Vec<V3<R>>,
    pub q_inertia: Vec<R>,
    pub q_inv_inertia: Vec<R>,
    pub rod_ss: Colored<RodSS<R>>,
    pub rod_bt: Colored<RodBT<R>>,
    /// Ropes solved directly.
    pub chains: Vec<Chain<R>>,
    /// Tether of each particle (pin, rest length).
    pub tether: Vec<Option<(u32, R)>>,
    /// Initial positions (rest placement).
    pub rest: Vec<V3<R>>,
    pub aero: Aero,
}

impl<R: Real> Model<R> {
    pub fn n(&self) -> usize {
        self.x.len()
    }
    pub fn positions(&self) -> Vec<V3<R>> {
        self.x.to_vec()
    }
    pub fn quat(&self, i: usize) -> Quat<R> {
        self.q[i].lock().map(|g| *g).unwrap_or_default()
    }
    pub fn set_quat(&self, i: usize, q: Quat<R>) {
        if let Ok(mut g) = self.q[i].lock() {
            *g = q;
        }
    }
    /// Total mass of the free particles.
    pub fn total_mass(&self) -> f64 {
        (0..self.n())
            .filter(|&i| self.inv_mass[i] > R::ZERO)
            .map(|i| self.mass[i].to_f64())
            .sum()
    }
    pub fn color_counts(&self) -> [(usize, usize); 4] {
        [
            (self.membranes.len(), self.membranes.colors.len()),
            (self.hinges.len(), self.hinges.colors.len()),
            (self.dists.len(), self.dists.colors.len()),
            (self.tets.len(), self.tets.colors.len()),
        ]
    }
}
