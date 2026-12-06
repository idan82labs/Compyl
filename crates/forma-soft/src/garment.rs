//! Garments on a moving skinned body (slice 2, item 5).
//!
//! The interface the clothed-people builder needs:
//! * [`SkinnedBody`]: the body as a collider whose vertex positions come in every frame
//!   (`set_frame`), interpolated to each substep end, with the surface velocity at the
//!   closest point (barycentric interpolation of the vertex velocities) for friction;
//! * attachments ([`BodyAttach`]): a garment particle that follows a body vertex plus an
//!   offset (waistband, shoulder line) as a scripted (kinematic) particle;
//! * seams: garment panels sewn by welding vertices; the rest shape of each triangle comes
//!   from its own pattern coordinates (`ClothMesh::tri_uv`), so a closed tube (skirt, sleeve)
//!   is one mesh whose seam line is ordinary connectivity, with bending across it;
//! * layers: each garment is its own cloth object; layers collide through self-collision;
//! * sleeping: a cloth object sleeps when it and the body touching it are still
//!   (`SoftWorld::skinned_speed` gates the sleep test).
//!
//! The global (Newton) solve is required: contact with the body is a barrier inside it.
use crate::collide::{Collider, Hit, TriMeshShape};
use crate::mesh::ClothMesh;
use crate::real::{Real, V3};

/// A body given as triangle-mesh vertex positions per frame.
pub struct SkinnedBody<R: Real> {
    pub name: String,
    pub tris: Vec<[u32; 3]>,
    /// Positions at the start and end of the current frame.
    pub prev: Vec<[f64; 3]>,
    pub next: Vec<[f64; 3]>,
    pub mu_k: f64,
    /// Vertex velocities over the frame.
    vel: Vec<[f64; 3]>,
    shape: TriMeshShape<R>,
    centre: [f64; 3],
    radius: f64,
}

impl<R: Real> SkinnedBody<R> {
    pub fn new(name: &str, tris: Vec<[u32; 3]>, pos: Vec<[f64; 3]>, mu_k: f64) -> Self {
        let shape = TriMeshShape::new(&pos, &tris);
        let mut b = SkinnedBody {
            name: name.into(),
            tris,
            prev: pos.clone(),
            next: pos.clone(),
            mu_k,
            vel: vec![[0.0; 3]; pos.len()],
            shape,
            centre: [0.0; 3],
            radius: 0.0,
        };
        b.bound(&pos);
        b
    }

    fn bound(&mut self, pos: &[[f64; 3]]) {
        let n = pos.len().max(1) as f64;
        let mut c = [0.0; 3];
        for p in pos {
            for k in 0..3 {
                c[k] += p[k] / n;
            }
        }
        let mut r: f64 = 0.0;
        for p in pos {
            let d = ((p[0] - c[0]).powi(2) + (p[1] - c[1]).powi(2) + (p[2] - c[2]).powi(2)).sqrt();
            r = r.max(d);
        }
        self.centre = c;
        self.radius = r;
    }

    /// The pose of the next frame: positions at its end, reached over `dt` seconds.
    pub fn set_frame(&mut self, pos: &[[f64; 3]], dt: f64) {
        self.prev = std::mem::take(&mut self.next);
        self.next = pos.to_vec();
        for (v, (a, b)) in self
            .vel
            .iter_mut()
            .zip(self.prev.iter().zip(self.next.iter()))
        {
            for k in 0..3 {
                v[k] = (b[k] - a[k]) / dt;
            }
        }
    }

    /// Builds the collider at fraction `s` ∈ [0, 1] of the frame (each substep end).
    pub fn at(&mut self, s: f64) {
        let pos: Vec<[f64; 3]> = self
            .prev
            .iter()
            .zip(self.next.iter())
            .map(|(a, b)| {
                [
                    a[0] + s * (b[0] - a[0]),
                    a[1] + s * (b[1] - a[1]),
                    a[2] + s * (b[2] - a[2]),
                ]
            })
            .collect();
        self.shape = TriMeshShape::new(&pos, &self.tris);
        self.bound(&pos);
    }

    /// Largest vertex speed over the current frame (m/s).
    pub fn max_speed(&self) -> f64 {
        self.vel
            .iter()
            .map(|v| (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt())
            .fold(0.0, f64::max)
    }

    /// Current position of vertex `i` (after the last `at`).
    pub fn vertex(&self, i: usize) -> V3<R> {
        self.shape.pos[i]
    }

    /// Signed distance (outside > 0) to the body at its current substep pose.
    pub fn signed_distance(&self, x: V3<R>) -> R {
        self.shape.sdf(x).phi
    }
}

impl<R: Real> Collider<R> for SkinnedBody<R> {
    fn query(&self, x: V3<R>) -> (Hit<R>, V3<R>) {
        let (hit, t, c) = self.shape.closest(x);
        let tr = self.tris[t];
        let p = |k: usize| self.shape.pos[tr[k] as usize];
        let w = crate::collide::closest_bary(c, p(0), p(1), p(2));
        let mut v = V3::zero();
        for k in 0..3 {
            let vk = self.vel[tr[k] as usize];
            v += V3::from_f64(vk) * w[k];
        }
        (hit, v)
    }
    fn bounds(&self) -> Option<(V3<R>, R)> {
        Some((V3::from_f64(self.centre), R::f(self.radius)))
    }
    fn mu_k(&self) -> R {
        R::f(self.mu_k)
    }
}

/// A garment particle attached to a body vertex (plus a world offset fixed at rest).
#[derive(Clone, Copy, Debug)]
pub struct BodyAttach {
    pub particle: u32,
    pub body: u32,
    pub vertex: u32,
    pub offset: [f64; 3],
}

/// Closed capsule mesh (two hemispheres and a cylinder) along `a` → `b`, radius `r`.
pub fn capsule(
    a: [f64; 3],
    b: [f64; 3],
    r: f64,
    nring: usize,
    nseg: usize,
) -> (Vec<[f64; 3]>, Vec<[u32; 3]>) {
    let ax = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let len = (ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]).sqrt();
    let z = [ax[0] / len, ax[1] / len, ax[2] / len];
    let helper = if z[0].abs() < 0.9 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let cross = |u: [f64; 3], v: [f64; 3]| {
        [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ]
    };
    let nrm = |u: [f64; 3]| {
        let l = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
        [u[0] / l, u[1] / l, u[2] / l]
    };
    let x = nrm(cross(helper, z));
    let y = cross(z, x);
    // latitude rings: bottom hemisphere, top hemisphere (pole points separate)
    let mut pos = Vec::new();
    let mut rings: Vec<(f64, f64)> = Vec::new(); // (axial position, ring radius)
    for k in 1..nring {
        let th = std::f64::consts::FRAC_PI_2 * (k as f64 / nring as f64);
        rings.push((-r * th.cos(), r * th.sin()));
    }
    for k in 0..nring {
        let th = std::f64::consts::FRAC_PI_2 * (k as f64 / nring as f64);
        rings.push((len + r * th.sin(), r * th.cos()));
    }
    pos.push([a[0] - r * z[0], a[1] - r * z[1], a[2] - r * z[2]]);
    for &(s, rr) in &rings {
        for j in 0..nseg {
            let ph = std::f64::consts::TAU * j as f64 / nseg as f64;
            let (c, sn) = (ph.cos(), ph.sin());
            pos.push([
                a[0] + z[0] * s + rr * (c * x[0] + sn * y[0]),
                a[1] + z[1] * s + rr * (c * x[1] + sn * y[1]),
                a[2] + z[2] * s + rr * (c * x[2] + sn * y[2]),
            ]);
        }
    }
    pos.push([b[0] + r * z[0], b[1] + r * z[1], b[2] + r * z[2]]);
    let nr = rings.len();
    let top = (1 + nr * nseg) as u32;
    let mut tris = Vec::new();
    let ring = |k: usize, j: usize| (1 + k * nseg + j % nseg) as u32;
    for j in 0..nseg {
        tris.push([0, ring(0, j + 1), ring(0, j)]);
    }
    for k in 0..nr - 1 {
        for j in 0..nseg {
            tris.push([ring(k, j), ring(k, j + 1), ring(k + 1, j + 1)]);
            tris.push([ring(k, j), ring(k + 1, j + 1), ring(k + 1, j)]);
        }
    }
    for j in 0..nseg {
        tris.push([top, ring(nr - 1, j), ring(nr - 1, j + 1)]);
    }
    (pos, tris)
}

/// A procedural walking figure: torso and two legs as capsules (one mesh). The legs swing
/// about the hips by ±`amp` rad at `freq` Hz while walking (t < `walk`), then stand still.
pub struct WalkingFigure {
    pub amp: f64,
    pub freq: f64,
    pub walk: f64,
    pub tris: Vec<[u32; 3]>,
    rest: Vec<[f64; 3]>,
    /// 0 = torso, 1 = left leg, 2 = right leg
    part: Vec<u8>,
    pub hip_z: f64,
}

impl WalkingFigure {
    pub fn new(amp: f64, freq: f64, walk: f64) -> WalkingFigure {
        let hip_z = 0.9;
        let mut pos = Vec::new();
        let mut tris = Vec::new();
        let mut part = Vec::new();
        let mut add = |(p, t): (Vec<[f64; 3]>, Vec<[u32; 3]>), id: u8| {
            let base = pos.len() as u32;
            pos.extend(p.iter().copied());
            part.extend(std::iter::repeat_n(id, p.len()));
            tris.extend(t.iter().map(|t| [t[0] + base, t[1] + base, t[2] + base]));
        };
        add(capsule([0.0, 0.0, hip_z], [0.0, 0.0, 1.45], 0.16, 6, 24), 0);
        add(
            capsule([0.0, 0.09, hip_z - 0.05], [0.0, 0.09, 0.1], 0.065, 4, 16),
            1,
        );
        add(
            capsule([0.0, -0.09, hip_z - 0.05], [0.0, -0.09, 0.1], 0.065, 4, 16),
            2,
        );
        WalkingFigure {
            amp,
            freq,
            walk,
            tris,
            rest: pos,
            part,
            hip_z,
        }
    }

    /// Vertex positions at time `t`.
    pub fn positions(&self, t: f64) -> Vec<[f64; 3]> {
        let ang = if t < self.walk {
            self.amp * (std::f64::consts::TAU * self.freq * t).sin()
        } else {
            0.0
        };
        self.rest
            .iter()
            .zip(&self.part)
            .map(|(p, &id)| {
                if id == 0 {
                    return *p;
                }
                let a = if id == 1 { ang } else { -ang };
                // rotate about the hip axis (y) through (0, y, hip_z)
                let (dx, dz) = (p[0], p[2] - self.hip_z);
                let (c, s) = (a.cos(), a.sin());
                [c * dx + s * dz, p[1], self.hip_z - s * dx + c * dz]
            })
            .collect()
    }
}

/// A closed tube garment (skirt: a frustum; shirt: a cylinder) around the z axis, from
/// radius `r0` at height `z0` down to radius `r1` at `z1`, `nu` × `nv` vertices. One mesh, the
/// seam welded; each triangle's rest shape is its own unrolled pattern piece (`tri_uv`).
pub fn tube_garment(r0: f64, z0: f64, r1: f64, z1: f64, nu: usize, nv: usize) -> ClothMesh {
    let mut m = ClothMesh::default();
    let slant = ((r0 - r1).powi(2) + (z0 - z1).powi(2)).sqrt();
    for j in 0..nv {
        let t = j as f64 / (nv - 1) as f64;
        let r = r0 + t * (r1 - r0);
        let z = z0 + t * (z1 - z0);
        for i in 0..nu {
            let ph = std::f64::consts::TAU * i as f64 / nu as f64;
            m.pos.push([r * ph.cos(), r * ph.sin(), z]);
            m.uv.push([r * ph, t * slant]);
        }
    }
    let mut tri_uv = Vec::new();
    for j in 0..nv - 1 {
        for i in 0..nu {
            let i1 = (i + 1) % nu;
            let a = (j * nu + i) as u32;
            let b = (j * nu + i1) as u32;
            let c = ((j + 1) * nu + i1) as u32;
            let d = ((j + 1) * nu + i) as u32;
            // pattern coordinates of this cell, unrolled (no wrap): arc length at each row
            let t0 = j as f64 / (nv - 1) as f64;
            let t1 = (j + 1) as f64 / (nv - 1) as f64;
            let rr0 = r0 + t0 * (r1 - r0);
            let rr1 = r0 + t1 * (r1 - r0);
            let dph = std::f64::consts::TAU / nu as f64;
            // local flat coordinates of the cell, centred on its midline
            let ua = [-0.5 * rr0 * dph, t0 * slant];
            let ub = [0.5 * rr0 * dph, t0 * slant];
            let uc = [0.5 * rr1 * dph, t1 * slant];
            let ud = [-0.5 * rr1 * dph, t1 * slant];
            if (i + j) % 2 == 0 {
                m.tris.push([a, b, c]);
                tri_uv.push([ua, ub, uc]);
                m.tris.push([a, c, d]);
                tri_uv.push([ua, uc, ud]);
            } else {
                m.tris.push([a, b, d]);
                tri_uv.push([ua, ub, ud]);
                m.tris.push([b, c, d]);
                tri_uv.push([ub, uc, ud]);
            }
        }
    }
    m.tri_uv = Some(tri_uv);
    m
}
