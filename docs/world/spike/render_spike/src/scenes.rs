//! Procedural test scenes and an exporter that Blender (bpy) reads to rebuild the identical
//! scene for Cycles.
use crate::scene::{Camera, Mat, Scene, Sun};
use crate::v3::{onb, v3, V3};
use std::f32::consts::PI;
use std::io::Write;

pub struct Mesh {
    pub v: Vec<V3>,
    pub t: Vec<[u32; 3]>,
}
impl Mesh {
    fn new() -> Mesh {
        Mesh { v: vec![], t: vec![] }
    }
}

pub fn quad(p: V3, u: V3, w: V3) -> Mesh {
    Mesh { v: vec![p, p + u, p + u + w, p + w], t: vec![[0, 1, 2], [0, 2, 3]] }
}

/// Axis-aligned box (min,max), rotated by `rot` radians about +Z through its centre.
pub fn box_rot(min: V3, max: V3, rot: f32) -> Mesh {
    let c = (min + max) * 0.5;
    let (s, co) = rot.sin_cos();
    let mut v = vec![];
    for i in 0..8 {
        let p = v3(if i & 1 == 0 { min.x } else { max.x }, if i & 2 == 0 { min.y } else { max.y }, if i & 4 == 0 { min.z } else { max.z });
        let d = p - c;
        v.push(c + v3(d.x * co - d.y * s, d.x * s + d.y * co, d.z));
    }
    let f = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    let mut t = vec![];
    for q in f {
        t.push([q[0], q[1], q[2]]);
        t.push([q[0], q[2], q[3]]);
    }
    Mesh { v, t }
}

/// Ellipsoid with semi-axes `r` along the frame (ax, ay, az).
pub fn ellipsoid(c: V3, r: V3, frame: (V3, V3, V3), nu: u32, nv: u32) -> Mesh {
    let mut m = Mesh::new();
    for j in 0..=nv {
        let th = PI * j as f32 / nv as f32;
        for i in 0..nu {
            let ph = 2.0 * PI * i as f32 / nu as f32;
            let l = v3(th.sin() * ph.cos() * r.x, th.sin() * ph.sin() * r.y, th.cos() * r.z);
            m.v.push(c + frame.0 * l.x + frame.1 * l.y + frame.2 * l.z);
        }
    }
    for j in 0..nv {
        for i in 0..nu {
            let a = j * nu + i;
            let b = j * nu + (i + 1) % nu;
            let cc = (j + 1) * nu + i;
            let d = (j + 1) * nu + (i + 1) % nu;
            if j != 0 {
                m.t.push([a, b, d]);
            }
            if j != nv - 1 {
                m.t.push([a, d, cc]);
            }
        }
    }
    m
}

pub fn sphere(c: V3, r: f32, nu: u32, nv: u32) -> Mesh {
    ellipsoid(c, V3::splat(r), (v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0)), nu, nv)
}

/// Tapered open cylinder from a (radius ra) to b (radius rb).
pub fn limb(a: V3, b: V3, ra: f32, rb: f32, nu: u32, nv: u32) -> Mesh {
    let ax = (b - a).norm();
    let (t, s) = onb(ax);
    let mut m = Mesh::new();
    for j in 0..=nv {
        let f = j as f32 / nv as f32;
        let c = a + (b - a) * f;
        let r = ra + (rb - ra) * f;
        for i in 0..nu {
            let ph = 2.0 * PI * i as f32 / nu as f32;
            m.v.push(c + t * (r * ph.cos()) + s * (r * ph.sin()));
        }
    }
    for j in 0..nv {
        for i in 0..nu {
            let a0 = j * nu + i;
            let b0 = j * nu + (i + 1) % nu;
            m.t.push([a0, b0, b0 + nu]);
            m.t.push([a0, b0 + nu, a0 + nu]);
        }
    }
    m
}

/// Closed cylinder along +Z.
pub fn cylinder(c: V3, r: f32, h: f32, nu: u32) -> Mesh {
    let mut m = limb(c, c + v3(0.0, 0.0, h), r, r, nu, 1);
    let base = m.v.len() as u32;
    m.v.push(c);
    m.v.push(c + v3(0.0, 0.0, h));
    for i in 0..nu {
        let n = (i + 1) % nu;
        m.t.push([base, n, i]);
        m.t.push([base + 1, nu + i, nu + n]);
    }
    m
}

pub fn add(s: &mut Scene, m: &Mesh, mat: u32, obj: u32) -> (usize, usize) {
    let v0 = s.verts.len();
    s.add_mesh(&m.v, &m.t, mat, obj);
    (v0, s.verts.len())
}

pub fn cornell() -> Scene {
    let cam = Camera::look_at(v3(1.0, -3.4, 1.0), v3(1.0, 1.0, 1.0), 30.0);
    let mut s = Scene::new(cam);
    let white = s.add_mat(Mat::Diffuse { albedo: v3(0.725, 0.71, 0.68) });
    let red = s.add_mat(Mat::Diffuse { albedo: v3(0.63, 0.065, 0.05) });
    let green = s.add_mat(Mat::Diffuse { albedo: v3(0.14, 0.45, 0.091) });
    let light = s.add_mat(Mat::Emit { radiance: v3(17.0, 12.0, 4.0) });
    let gold = s.add_mat(Mat::Glossy { tint: v3(0.95, 0.75, 0.4), roughness: 0.25 });
    let x = v3(2.0, 0.0, 0.0);
    let y = v3(0.0, 2.0, 0.0);
    let z = v3(0.0, 0.0, 2.0);
    add(&mut s, &quad(V3::ZERO, x, y), white, 0); // floor
    add(&mut s, &quad(v3(0.0, 2.0, 0.0), x, z), white, 1); // back
    add(&mut s, &quad(V3::ZERO, y, z), red, 2); // left
    add(&mut s, &quad(v3(2.0, 0.0, 0.0), y, z), green, 3); // right
    // ceiling with a 0.5 x 0.5 hole for the light at the centre
    let (l0, l1) = (0.75f32, 1.25f32);
    add(&mut s, &quad(v3(0.0, 0.0, 2.0), v3(2.0, 0.0, 0.0), v3(0.0, l0, 0.0)), white, 4);
    add(&mut s, &quad(v3(0.0, l1, 2.0), v3(2.0, 0.0, 0.0), v3(0.0, 2.0 - l1, 0.0)), white, 4);
    add(&mut s, &quad(v3(0.0, l0, 2.0), v3(l0, 0.0, 0.0), v3(0.0, l1 - l0, 0.0)), white, 4);
    add(&mut s, &quad(v3(l1, l0, 2.0), v3(2.0 - l1, 0.0, 0.0), v3(0.0, l1 - l0, 0.0)), white, 4);
    add(&mut s, &quad(v3(l0, l0, 2.0), v3(l1 - l0, 0.0, 0.0), v3(0.0, l1 - l0, 0.0)), light, 5);
    add(&mut s, &box_rot(v3(0.25, 0.9, 0.0), v3(0.85, 1.5, 1.2), 0.30), white, 6);
    add(&mut s, &box_rot(v3(1.1, 0.35, 0.0), v3(1.7, 0.95, 0.6), -0.30), white, 7);
    add(&mut s, &sphere(v3(1.4, 0.65, 0.95), 0.35, 128, 64), gold, 8);
    s
}

/// Ranges of vertices belonging to the animated right arm, plus the shoulder pivot.
pub struct CharInfo {
    pub arm_vert_ranges: Vec<(usize, usize)>,
    pub shoulder: V3,
}

pub fn character(detail: u32) -> (Scene, CharInfo) {
    let cam = Camera::look_at(v3(2.5, -2.6, 1.45), v3(0.35, 0.4, 0.9), 42.0);
    let mut s = Scene::new(cam);
    s.env = v3(0.3, 0.4, 0.55) * 0.6;
    s.sun = Some(Sun { dir: v3(0.45, -0.55, 0.70).norm(), irradiance: v3(3.0, 2.85, 2.6), angle: 0.00918 });
    let floor = s.add_mat(Mat::Diffuse { albedo: v3(0.45, 0.42, 0.40) });
    let wood = s.add_mat(Mat::Diffuse { albedo: v3(0.45, 0.28, 0.15) });
    let steel = s.add_mat(Mat::Glossy { tint: v3(0.8, 0.8, 0.82), roughness: 0.3 });
    let skin = s.add_mat(Mat::Diffuse { albedo: v3(0.8, 0.55, 0.45) });
    let shirt = s.add_mat(Mat::Diffuse { albedo: v3(0.15, 0.3, 0.6) });
    let pants = s.add_mat(Mat::Diffuse { albedo: v3(0.2, 0.2, 0.22) });
    let mug = s.add_mat(Mat::Diffuse { albedo: v3(0.7, 0.08, 0.06) });
    let gold = s.add_mat(Mat::Glossy { tint: v3(1.0, 0.78, 0.34), roughness: 0.2 });
    let key = s.add_mat(Mat::Emit { radiance: v3(6.0, 5.6, 5.0) });
    add(&mut s, &quad(v3(-10.0, -10.0, 0.0), v3(20.0, 0.0, 0.0), v3(0.0, 20.0, 0.0)), floor, 0);
    // table: top 1.2 x 0.7 at 0.75 m, steel legs
    let (tx, ty) = (0.9f32, 0.6f32);
    add(&mut s, &box_rot(v3(tx - 0.6, ty - 0.35, 0.72), v3(tx + 0.6, ty + 0.35, 0.76), 0.0), wood, 1);
    for (dx, dy) in [(-0.55, -0.3), (0.55, -0.3), (-0.55, 0.3), (0.55, 0.3)] {
        add(&mut s, &cylinder(v3(tx + dx, ty + dy, 0.0), 0.025, 0.72, 48), steel, 2);
    }
    add(&mut s, &cylinder(v3(tx + 0.25, ty - 0.1, 0.76), 0.045, 0.10, 64), mug, 3);
    add(&mut s, &sphere(v3(tx - 0.2, ty + 0.1, 0.84), 0.08, 96, 48), gold, 4);
    // key light: 1 x 1 m emitter tilted toward the character
    let kc = v3(-1.6, -1.4, 2.4);
    let kn = (v3(0.0, 0.0, 1.0) - kc).norm();
    let (ku, kv) = onb(kn);
    add(&mut s, &quad(kc - ku * 0.5 - kv * 0.5, ku, kv), key, 5);
    // character (~1.75 m), standing left of the table, right arm reaching to the mug
    let d = detail.max(1);
    let (nu, nv) = (32 * d, 16 * d);
    let ax = (v3(1.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), v3(0.0, 0.0, 1.0));
    let o = v3(-0.1, 0.35, 0.0);
    add(&mut s, &ellipsoid(o + v3(0.0, 0.0, 1.62), v3(0.085, 0.095, 0.115), ax, nu, nv), skin, 10); // head
    add(&mut s, &limb(o + v3(0.0, 0.0, 1.44), o + v3(0.0, 0.0, 1.53), 0.045, 0.04, nu / 2, nv / 4), skin, 10); // neck
    add(&mut s, &ellipsoid(o + v3(0.0, 0.0, 1.22), v3(0.19, 0.12, 0.26), ax, nu, nv), shirt, 10); // torso
    add(&mut s, &ellipsoid(o + v3(0.0, 0.0, 0.95), v3(0.17, 0.11, 0.12), ax, nu, nv), pants, 10); // pelvis
    let mut arm = vec![];
    let sh_r = o + v3(0.21, 0.0, 1.40);
    let el_r = o + v3(0.38, -0.08, 1.16);
    let wr_r = o + v3(0.62, -0.05, 1.02);
    let sh_l = o + v3(-0.21, 0.0, 1.40);
    let el_l = o + v3(-0.26, 0.02, 1.12);
    let wr_l = o + v3(-0.27, 0.05, 0.86);
    for (a, b, c, right) in [(sh_r, el_r, wr_r, true), (sh_l, el_l, wr_l, false)] {
        let parts = [
            add(&mut s, &sphere(a, 0.055, nu / 2, nv / 2), shirt, 10),
            add(&mut s, &limb(a, b, 0.05, 0.04, nu, nv), shirt, 10),
            add(&mut s, &sphere(b, 0.042, nu / 2, nv / 2), skin, 10),
            add(&mut s, &limb(b, c, 0.04, 0.032, nu, nv), skin, 10),
            add(&mut s, &ellipsoid(c + (c - b).norm() * 0.06, v3(0.05, 0.03, 0.08), ax, nu / 2, nv / 2), skin, 10),
        ];
        if right {
            arm.extend_from_slice(&parts);
        }
    }
    for (hip, knee, ankle) in [
        (o + v3(0.09, 0.0, 0.92), o + v3(0.10, -0.02, 0.50), o + v3(0.10, 0.0, 0.08)),
        (o + v3(-0.09, 0.0, 0.92), o + v3(-0.11, 0.03, 0.50), o + v3(-0.12, 0.04, 0.08)),
    ] {
        add(&mut s, &sphere(hip, 0.08, nu / 2, nv / 2), pants, 10);
        add(&mut s, &limb(hip, knee, 0.075, 0.055, nu, nv), pants, 10);
        add(&mut s, &sphere(knee, 0.055, nu / 2, nv / 2), pants, 10);
        add(&mut s, &limb(knee, ankle, 0.055, 0.04, nu, nv), pants, 10);
        add(&mut s, &ellipsoid(ankle + v3(0.0, -0.06, -0.04), v3(0.05, 0.12, 0.04), ax, nu / 2, nv / 2), pants, 10);
    }
    (s, CharInfo { arm_vert_ranges: arm, shoulder: sh_r })
}

/// Rotate the arm vertices about +X through the shoulder (simple "animation" for refit tests).
pub fn pose_arm(s: &mut Scene, rest: &[V3], info: &CharInfo, angle: f32) {
    let (sn, cs) = angle.sin_cos();
    for &(a, b) in &info.arm_vert_ranges {
        for i in a..b {
            let d = rest[i] - info.shoulder;
            s.verts[i] = info.shoulder + v3(d.x, d.y * cs - d.z * sn, d.y * sn + d.z * cs);
        }
    }
}

/// Export geometry + materials + lights + camera for the Blender rebuild script.
pub fn export(s: &Scene, path_stem: &str) {
    let mut f = std::io::BufWriter::new(std::fs::File::create(format!("{path_stem}.bin")).unwrap());
    for v in &s.verts {
        for c in [v.x, v.y, v.z] {
            f.write_all(&c.to_le_bytes()).unwrap();
        }
    }
    for t in &s.tris {
        for c in t {
            f.write_all(&c.to_le_bytes()).unwrap();
        }
    }
    for m in &s.tri_mat {
        f.write_all(&m.to_le_bytes()).unwrap();
    }
    let mats: Vec<String> = s
        .mats
        .iter()
        .map(|m| match m {
            Mat::Diffuse { albedo: a } => format!("{{\"type\":\"diffuse\",\"color\":[{},{},{}]}}", a.x, a.y, a.z),
            Mat::Glossy { tint: a, roughness } => format!("{{\"type\":\"glossy\",\"color\":[{},{},{}],\"roughness\":{}}}", a.x, a.y, a.z, roughness),
            Mat::Emit { radiance: a } => format!("{{\"type\":\"emit\",\"color\":[{},{},{}]}}", a.x, a.y, a.z),
        })
        .collect();
    let c = &s.camera;
    let sun = match s.sun {
        Some(sun) => format!("{{\"dir\":[{},{},{}],\"irradiance\":[{},{},{}],\"angle\":{}}}", sun.dir.x, sun.dir.y, sun.dir.z, sun.irradiance.x, sun.irradiance.y, sun.irradiance.z, sun.angle),
        None => "null".into(),
    };
    let j = format!(
        "{{\"nverts\":{},\"ntris\":{},\"materials\":[{}],\"env\":[{},{},{}],\"sun\":{},\"camera\":{{\"pos\":[{},{},{}],\"right\":[{},{},{}],\"up\":[{},{},{}],\"fwd\":[{},{},{}],\"lens\":{},\"sensor_w\":{},\"sensor_h\":{}}}}}",
        s.verts.len(),
        s.tris.len(),
        mats.join(","),
        s.env.x,
        s.env.y,
        s.env.z,
        sun,
        c.pos.x, c.pos.y, c.pos.z, c.right.x, c.right.y, c.right.z, c.up.x, c.up.y, c.up.z, c.fwd.x, c.fwd.y, c.fwd.z,
        c.lens_mm, c.sensor_w, c.sensor_h
    );
    std::fs::write(format!("{path_stem}.json"), j).unwrap();
}
