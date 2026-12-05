//! Scene description shared by every backend: triangles, materials, lights, Blender camera.
use crate::bvh::{Aabb, Bvh, Node};
use crate::v3::{v3, V3};

#[derive(Clone, Copy, Debug)]
pub enum Mat {
    /// Lambertian (Cycles "Diffuse BSDF", roughness 0).
    Diffuse { albedo: V3 },
    /// GGX microfacet reflection, F = tint (Cycles "Glossy BSDF", distribution GGX),
    /// alpha = roughness^2 as in Blender.
    Glossy { tint: V3, roughness: f32 },
    /// Two-sided emitter with no reflection (Cycles "Emission", radiance = colour*strength).
    Emit { radiance: V3 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Fit {
    Auto,
    Horizontal,
    Vertical,
}

/// Blender camera: looks down local -Z, +Y up. lens/sensor in mm, shift in units of the fit axis.
#[derive(Clone, Copy, Debug)]
pub struct Camera {
    pub pos: V3,
    pub right: V3,
    pub up: V3,
    pub fwd: V3,
    pub lens_mm: f32,
    pub sensor_w: f32,
    pub sensor_h: f32,
    pub fit: Fit,
    pub shift_x: f32,
    pub shift_y: f32,
}
impl Camera {
    pub fn look_at(pos: V3, target: V3, lens_mm: f32) -> Camera {
        let fwd = (target - pos).norm();
        let right = fwd.cross(v3(0.0, 0.0, 1.0)).norm();
        let up = right.cross(fwd);
        Camera { pos, right, up, fwd, lens_mm, sensor_w: 36.0, sensor_h: 24.0, fit: Fit::Auto, shift_x: 0.0, shift_y: 0.0 }
    }
    /// Returns (plane units per pixel, shift offset x, y) at distance 1, following
    /// BKE_camera_params_compute_viewplane.
    pub fn plane(&self, w: u32, h: u32) -> (f32, f32, f32) {
        let horizontal = match self.fit {
            Fit::Auto => w >= h,
            Fit::Horizontal => true,
            Fit::Vertical => false,
        };
        let sensor = match self.fit {
            Fit::Vertical => self.sensor_h,
            _ => self.sensor_w,
        };
        let view_fac = if horizontal { w as f32 } else { h as f32 };
        let extent = sensor / self.lens_mm; // full fit-axis extent at distance 1
        (extent / view_fac, self.shift_x * extent, self.shift_y * extent)
    }
    #[inline(always)]
    pub fn ray_dir(&self, px: f32, py: f32, w: u32, h: u32, pl: (f32, f32, f32)) -> V3 {
        let x = (px - 0.5 * w as f32) * pl.0 + pl.1;
        let y = (0.5 * h as f32 - py) * pl.0 + pl.2;
        (self.right * x + self.up * y + self.fwd).norm()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Sun {
    /// Unit vector towards the sun.
    pub dir: V3,
    /// Irradiance at normal incidence (Cycles sun "Strength", W/m^2).
    pub irradiance: V3,
    /// Angular diameter, radians.
    pub angle: f32,
}

#[derive(Clone)]
pub struct Scene {
    pub verts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    pub tri_mat: Vec<u32>,
    pub tri_obj: Vec<u32>,
    pub mats: Vec<Mat>,
    pub env: V3,
    pub sun: Option<Sun>,
    pub camera: Camera,
}

impl Scene {
    pub fn new(camera: Camera) -> Scene {
        Scene { verts: vec![], tris: vec![], tri_mat: vec![], tri_obj: vec![], mats: vec![], env: V3::ZERO, sun: None, camera }
    }
    pub fn add_mat(&mut self, m: Mat) -> u32 {
        self.mats.push(m);
        self.mats.len() as u32 - 1
    }
    /// Append a mesh (local verts already in world space).
    pub fn add_mesh(&mut self, verts: &[V3], tris: &[[u32; 3]], mat: u32, obj: u32) {
        let base = self.verts.len() as u32;
        self.verts.extend_from_slice(verts);
        for t in tris {
            self.tris.push([t[0] + base, t[1] + base, t[2] + base]);
            self.tri_mat.push(mat);
            self.tri_obj.push(obj);
        }
    }
    pub fn tri_bounds(&self) -> (Vec<Aabb>, Vec<V3>) {
        let mut b = Vec::with_capacity(self.tris.len());
        let mut c = Vec::with_capacity(self.tris.len());
        for t in &self.tris {
            let mut a = Aabb::EMPTY;
            for &i in t {
                a.grow(self.verts[i as usize]);
            }
            c.push((a.min + a.max) * 0.5);
            b.push(a);
        }
        (b, c)
    }
}

/// GPU-friendly triangle record (48 bytes): v0, edge1, edge2; w lanes hold material and object id.
#[derive(Clone, Copy, Debug, Default)]
#[repr(C)]
pub struct TriRec {
    pub v0: V3,
    pub mat: u32,
    pub e1: V3,
    pub obj: u32,
    pub e2: V3,
    pub light: u32, // index into light table, or u32::MAX
}

#[derive(Clone, Copy, Debug, Default)]
#[repr(C)]
pub struct LightTri {
    pub tri: u32,     // index into TriRec array
    pub cdf: f32,     // inclusive CDF of selection weight
    pub pdf_sel: f32, // probability of choosing this triangle among triangle lights
    pub area: f32,
}

/// Everything the integrator needs, flattened.
pub struct Accel {
    pub nodes: Vec<Node>,
    pub tris: Vec<TriRec>,
    pub lights: Vec<LightTri>,
    pub bvh: Bvh,
}

pub fn build_accel(s: &Scene) -> Accel {
    let (b, c) = s.tri_bounds();
    let bvh = Bvh::build(&b, &c);
    let mut a = Accel { nodes: vec![], tris: vec![], lights: vec![], bvh };
    pack(s, &mut a);
    a
}

/// Rewrite triangle records in BVH order (after build or refit) and the light table.
pub fn pack(s: &Scene, a: &mut Accel) {
    a.nodes = a.bvh.nodes.clone();
    a.tris.clear();
    a.lights.clear();
    let mut total = 0.0f32;
    for &p in &a.bvh.prim_idx {
        let t = s.tris[p as usize];
        let (p0, p1, p2) = (s.verts[t[0] as usize], s.verts[t[1] as usize], s.verts[t[2] as usize]);
        let mat = s.tri_mat[p as usize];
        let mut light = u32::MAX;
        if let Mat::Emit { radiance } = s.mats[mat as usize] {
            let area = 0.5 * (p1 - p0).cross(p2 - p0).len();
            let w = area * radiance.lum();
            if w > 0.0 {
                total += w;
                light = a.lights.len() as u32;
                a.lights.push(LightTri { tri: a.tris.len() as u32, cdf: total, pdf_sel: w, area });
            }
        }
        a.tris.push(TriRec { v0: p0, mat, e1: p1 - p0, obj: s.tri_obj[p as usize], e2: p2 - p0, light });
    }
    for l in &mut a.lights {
        l.cdf /= total;
        l.pdf_sel /= total;
    }
}

pub struct Hit {
    pub t: f32,
    pub tri: u32,
}

impl Accel {
    #[inline(always)]
    fn tri_hit(tr: &TriRec, o: V3, d: V3, tmax: f32) -> f32 {
        // Moller-Trumbore
        let h = d.cross(tr.e2);
        let det = tr.e1.dot(h);
        if det.abs() < 1e-12 {
            return f32::MAX;
        }
        let inv = 1.0 / det;
        let s = o - tr.v0;
        let u = s.dot(h) * inv;
        if !(0.0..=1.0).contains(&u) {
            return f32::MAX;
        }
        let q = s.cross(tr.e1);
        let v = d.dot(q) * inv;
        if v < 0.0 || u + v > 1.0 {
            return f32::MAX;
        }
        let t = tr.e2.dot(q) * inv;
        if t > 1e-4 && t < tmax {
            t
        } else {
            f32::MAX
        }
    }

    /// Closest hit; `any` = stop at first hit (shadow rays). Returns node visits via `stats`.
    #[inline(always)]
    pub fn trace(&self, o: V3, d: V3, tmax: f32, any: bool) -> Option<Hit> {
        let inv = d.recip();
        let mut stack = [0u32; 64];
        let mut sp = 0usize;
        let mut best = Hit { t: tmax, tri: u32::MAX };
        let mut ni = 0u32;
        if crate::bvh::ray_aabb(o, inv, self.nodes[0].bmin, self.nodes[0].bmax, tmax) == f32::MAX {
            return None;
        }
        loop {
            let n = &self.nodes[ni as usize];
            if n.count > 0 {
                for i in n.left_first..n.left_first + n.count {
                    let t = Self::tri_hit(&self.tris[i as usize], o, d, best.t);
                    if t < best.t {
                        best = Hit { t, tri: i };
                        if any {
                            return Some(best);
                        }
                    }
                }
                if sp == 0 {
                    break;
                }
                sp -= 1;
                ni = stack[sp];
                continue;
            }
            let (c1, c2) = (n.left_first, n.left_first + 1);
            let (n1, n2) = (&self.nodes[c1 as usize], &self.nodes[c2 as usize]);
            let mut d1 = crate::bvh::ray_aabb(o, inv, n1.bmin, n1.bmax, best.t);
            let mut d2 = crate::bvh::ray_aabb(o, inv, n2.bmin, n2.bmax, best.t);
            let (mut a, mut b) = (c1, c2);
            if d1 > d2 {
                std::mem::swap(&mut d1, &mut d2);
                std::mem::swap(&mut a, &mut b);
            }
            if d1 == f32::MAX {
                if sp == 0 {
                    break;
                }
                sp -= 1;
                ni = stack[sp];
            } else {
                ni = a;
                if d2 != f32::MAX {
                    stack[sp] = b;
                    sp += 1;
                }
            }
        }
        if best.tri == u32::MAX {
            None
        } else {
            Some(best)
        }
    }
}
