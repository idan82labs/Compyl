//! In-process preview of a kernel-built model: a z-buffer rasteriser with studio-like
//! lighting (key, fill, rim over a light backdrop), finish colours as constants, part labels
//! with leader lines, and the delta sheet (before | after | changed pixels). Seconds, no
//! Blender. What it is not: no shadows, reflections, roughness or texture — finals go
//! through Cycles (`shot` on a model session).

use std::path::Path;

use forma_core::math::Vec3;

use super::Model;

pub struct Image {
    pub w: usize,
    pub h: usize,
    pub rgb: Vec<[u8; 3]>,
    /// Part index + 1 per pixel (0 = background).
    pub ids: Vec<u16>,
}

/// A view by azimuth and elevation (degrees), like the studio rig's named views.
pub fn view_angles(name: &str) -> Option<(f64, f64)> {
    Some(match name {
        "hero" => (-35.0, 16.0),
        "front" => (0.0, 0.0),
        "right" | "side" => (90.0, 0.0),
        "back" => (180.0, 0.0),
        "left" => (-90.0, 0.0),
        "top" => (0.0, 89.9),
        "low" => (-30.0, -8.0),
        _ => return None,
    })
}

struct Cam {
    eye: Vec3,
    fwd: Vec3,
    right: Vec3,
    upv: Vec3,
    f: f64,
    w: usize,
    h: usize,
}

impl Cam {
    fn fit(lo: Vec3, hi: Vec3, az: f64, el: f64, w: usize, h: usize) -> Self {
        let c = (lo + hi) * 0.5;
        let r = (hi - lo).len() * 0.5;
        let (az, el) = (az.to_radians(), el.to_radians());
        // Camera looks from -y toward +y at az=0 (front view shows x across, z up).
        let dir = Vec3::new(az.sin() * el.cos(), -az.cos() * el.cos(), el.sin());
        let fov = 2.0 * (36.0f64 / 2.0 / 85.0).atan(); // 85 mm lens, 36 mm vertical
        let dist = r / (fov * 0.5).sin() * 1.08;
        let eye = c + dir * dist;
        let fwd = (c - eye).normalized();
        let mut right = fwd.cross(Vec3::Z);
        if right.len() < 1e-9 {
            right = Vec3::X;
        }
        let right = right.normalized();
        let upv = right.cross(fwd).normalized();
        let f = h as f64 * 0.5 / (fov * 0.5).tan();
        Cam {
            eye,
            fwd,
            right,
            upv,
            f,
            w,
            h,
        }
    }
    fn project(&self, p: Vec3) -> (f64, f64, f64) {
        let d = p - self.eye;
        let z = d.dot(self.fwd);
        let x = d.dot(self.right);
        let y = d.dot(self.upv);
        (
            self.w as f64 * 0.5 + self.f * x / z,
            self.h as f64 * 0.5 - self.f * y / z,
            z,
        )
    }
}

fn srgb(x: f64) -> u8 {
    let x = x.clamp(0.0, 1.0);
    let s = if x <= 0.003_130_8 {
        12.92 * x
    } else {
        1.055 * x.powf(1.0 / 2.4) - 0.055
    };
    (s * 255.0 + 0.5) as u8
}

/// Renders the model; `bounds` fixes framing (so before/after match).
pub fn render(m: &Model, view: &str, w: usize, h: usize, bounds: Option<(Vec3, Vec3)>) -> Image {
    let (az, el) = view_angles(view).unwrap_or((-35.0, 16.0));
    let (lo, hi) = bounds.unwrap_or_else(|| m.bounds());
    let cam = Cam::fit(lo, hi, az, el, w, h);
    let mut img = Image {
        w,
        h,
        rgb: vec![[0; 3]; w * h],
        ids: vec![0; w * h],
    };
    for y in 0..h {
        let t = y as f64 / h as f64;
        let g = 0.80 - 0.18 * t;
        let c = srgb(g * g);
        img.rgb[y * w..(y + 1) * w].fill([c, c, c]);
    }
    let mut zb = vec![f64::INFINITY; w * h];
    let key = Vec3::new(-0.55, -0.6, 0.58).normalized();
    let fill = Vec3::new(0.7, -0.35, 0.25).normalized();
    let rim = Vec3::new(0.2, 0.9, 0.4).normalized();
    for (pi, p) in m.parts.iter().enumerate() {
        let base = Vec3::new(p.color[0] as f64, p.color[1] as f64, p.color[2] as f64);
        let metal = p.metallic as f64;
        let rough = p.roughness as f64;
        for t in &p.soup.tris {
            let n = t.normal();
            if n.len_sq() == 0.0 {
                continue;
            }
            let n = n.normalized();
            let pa = cam.project(t.a);
            let pb = cam.project(t.b);
            let pc = cam.project(t.c);
            if pa.2 <= 0.0 || pb.2 <= 0.0 || pc.2 <= 0.0 {
                continue;
            }
            let view = (cam.eye - t.centroid()).normalized();
            let nv = if n.dot(view) < 0.0 { -n } else { n };
            let lam = |l: Vec3| nv.dot(l).max(0.0);
            let half = (key + view).normalized();
            let spec = nv.dot(half).max(0.0).powf(2.0 + 80.0 * (1.0 - rough))
                * (0.08 + 0.9 * metal)
                * (1.0 - rough * 0.7);
            let diffuse = (0.95 * lam(key) + 0.35 * lam(fill) + 0.25 * lam(rim) + 0.18)
                * (1.0 - 0.75 * metal);
            let env = if metal > 0.5 {
                0.25 + 0.35 * (0.5 + 0.5 * nv.z)
            } else {
                0.0
            };
            let col = base * (diffuse + env)
                + Vec3::new(1.0, 1.0, 1.0) * spec * if metal > 0.5 { 0.6 } else { 1.0 }
                + base * spec * metal;
            let px = [srgb(col.x), srgb(col.y), srgb(col.z)];
            let (x0, x1) = (
                pa.0.min(pb.0).min(pc.0).floor().max(0.0) as i64,
                pa.0.max(pb.0).max(pc.0).ceil().min(w as f64 - 1.0) as i64,
            );
            let (y0, y1) = (
                pa.1.min(pb.1).min(pc.1).floor().max(0.0) as i64,
                pa.1.max(pb.1).max(pc.1).ceil().min(h as f64 - 1.0) as i64,
            );
            let area = (pb.0 - pa.0) * (pc.1 - pa.1) - (pc.0 - pa.0) * (pb.1 - pa.1);
            if area.abs() < 1e-12 {
                continue;
            }
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let (sx, sy) = (x as f64 + 0.5, y as f64 + 0.5);
                    let w0 = ((pb.0 - sx) * (pc.1 - sy) - (pc.0 - sx) * (pb.1 - sy)) / area;
                    let w1 = ((pc.0 - sx) * (pa.1 - sy) - (pa.0 - sx) * (pc.1 - sy)) / area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                        continue;
                    }
                    let z = 1.0 / (w0 / pa.2 + w1 / pb.2 + w2 / pc.2);
                    let i = y as usize * w + x as usize;
                    if z < zb[i] {
                        zb[i] = z;
                        img.rgb[i] = px;
                        img.ids[i] = pi as u16 + 1;
                    }
                }
            }
        }
    }
    // Outline: darken pixels on part boundaries (silhouettes and part seams).
    let ids = img.ids.clone();
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let i = y * w + x;
            let edge = ids[i] != ids[i - 1]
                || ids[i] != ids[i + 1]
                || ids[i] != ids[i - w]
                || ids[i] != ids[i + w];
            if edge && ids[i] != 0 {
                let c = img.rgb[i];
                img.rgb[i] = [c[0] / 2, c[1] / 2, c[2] / 2];
            }
        }
    }
    img
}

/// 5×7 glyphs (rows top to bottom, 5 low bits each) for labels.
fn glyph(c: char) -> [u8; 7] {
    match c.to_ascii_uppercase() {
        'A' => [14, 17, 17, 31, 17, 17, 17],
        'B' => [30, 17, 17, 30, 17, 17, 30],
        'C' => [14, 17, 16, 16, 16, 17, 14],
        'D' => [30, 17, 17, 17, 17, 17, 30],
        'E' => [31, 16, 16, 30, 16, 16, 31],
        'F' => [31, 16, 16, 30, 16, 16, 16],
        'G' => [14, 17, 16, 23, 17, 17, 15],
        'H' => [17, 17, 17, 31, 17, 17, 17],
        'I' => [14, 4, 4, 4, 4, 4, 14],
        'J' => [7, 2, 2, 2, 2, 18, 12],
        'K' => [17, 18, 20, 24, 20, 18, 17],
        'L' => [16, 16, 16, 16, 16, 16, 31],
        'M' => [17, 27, 21, 21, 17, 17, 17],
        'N' => [17, 17, 25, 21, 19, 17, 17],
        'O' => [14, 17, 17, 17, 17, 17, 14],
        'P' => [30, 17, 17, 30, 16, 16, 16],
        'Q' => [14, 17, 17, 17, 21, 18, 13],
        'R' => [30, 17, 17, 30, 20, 18, 17],
        'S' => [15, 16, 16, 14, 1, 1, 30],
        'T' => [31, 4, 4, 4, 4, 4, 4],
        'U' => [17, 17, 17, 17, 17, 17, 14],
        'V' => [17, 17, 17, 17, 17, 10, 4],
        'W' => [17, 17, 17, 21, 21, 21, 10],
        'X' => [17, 17, 10, 4, 10, 17, 17],
        'Y' => [17, 17, 10, 4, 4, 4, 4],
        'Z' => [31, 1, 2, 4, 8, 16, 31],
        '0' => [14, 17, 19, 21, 25, 17, 14],
        '1' => [4, 12, 4, 4, 4, 4, 14],
        '2' => [14, 17, 1, 2, 4, 8, 31],
        '3' => [31, 2, 4, 2, 1, 17, 14],
        '4' => [2, 6, 10, 18, 31, 2, 2],
        '5' => [31, 16, 30, 1, 1, 17, 14],
        '6' => [6, 8, 16, 30, 17, 17, 14],
        '7' => [31, 1, 2, 4, 8, 8, 8],
        '8' => [14, 17, 17, 14, 17, 17, 14],
        '9' => [14, 17, 17, 15, 1, 2, 12],
        '_' => [0, 0, 0, 0, 0, 0, 31],
        '-' => [0, 0, 0, 31, 0, 0, 0],
        '.' => [0, 0, 0, 0, 0, 12, 12],
        ':' => [0, 12, 12, 0, 12, 12, 0],
        '|' => [4, 4, 4, 4, 4, 4, 4],
        '(' => [2, 4, 8, 8, 8, 4, 2],
        ')' => [8, 4, 2, 2, 2, 4, 8],
        _ => [0; 7],
    }
}

pub fn text(img: &mut Image, x: i64, y: i64, s: &str, scale: i64, col: [u8; 3]) {
    for (k, c) in s.chars().enumerate() {
        let g = glyph(c);
        for (r, row) in g.iter().enumerate() {
            for b in 0..5 {
                if row >> (4 - b) & 1 == 1 {
                    for dy in 0..scale {
                        for dx in 0..scale {
                            let px = x + (k as i64 * 6 + b) * scale + dx;
                            let py = y + r as i64 * scale + dy;
                            if px >= 0 && py >= 0 && (px as usize) < img.w && (py as usize) < img.h
                            {
                                img.rgb[py as usize * img.w + px as usize] = col;
                            }
                        }
                    }
                }
            }
        }
    }
}

fn line(img: &mut Image, a: (f64, f64), b: (f64, f64), col: [u8; 3]) {
    let n = ((b.0 - a.0).abs().max((b.1 - a.1).abs()) as usize).max(1);
    for i in 0..=n {
        let t = i as f64 / n as f64;
        let (x, y) = (a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
        if x >= 0.0 && y >= 0.0 && (x as usize) < img.w && (y as usize) < img.h {
            img.rgb[y as usize * img.w + x as usize] = col;
        }
    }
}

/// Labels each visible part: a leader from the centre of its visible pixels to its name,
/// stacked in the left and right margins.
pub fn label(img: &mut Image, m: &Model) {
    let mut anchors = Vec::new();
    for (pi, p) in m.parts.iter().enumerate() {
        let id = pi as u16 + 1;
        let (mut sx, mut sy, mut n) = (0.0, 0.0, 0usize);
        for (i, &v) in img.ids.iter().enumerate() {
            if v == id {
                sx += (i % img.w) as f64;
                sy += (i / img.w) as f64;
                n += 1;
            }
        }
        if n == 0 {
            continue;
        }
        let (cx, cy) = (sx / n as f64, sy / n as f64);
        // Snap to the visible pixel of the part closest to that centre.
        let mut best = (f64::INFINITY, cx, cy);
        for (i, &v) in img.ids.iter().enumerate() {
            if v == id {
                let (x, y) = ((i % img.w) as f64, (i / img.w) as f64);
                let d = (x - cx).powi(2) + (y - cy).powi(2);
                if d < best.0 {
                    best = (d, x, y);
                }
            }
        }
        anchors.push((p.name.clone(), best.1, best.2));
    }
    let scale = if img.w >= 900 { 2 } else { 1 };
    let lh = 10.0 * scale as f64 + 6.0;
    let (mut left, mut right): (Vec<_>, Vec<_>) =
        anchors.into_iter().partition(|a| a.1 < img.w as f64 * 0.5);
    left.sort_by(|a, b| a.2.total_cmp(&b.2));
    right.sort_by(|a, b| a.2.total_cmp(&b.2));
    for (side, list) in [(0, left), (1, right)] {
        let start = (img.h as f64 - list.len() as f64 * lh) * 0.5;
        for (k, (name, ax, ay)) in list.iter().enumerate() {
            let ty = start + k as f64 * lh;
            let tw = name.len() as f64 * 6.0 * scale as f64;
            let tx = if side == 0 {
                8.0
            } else {
                img.w as f64 - 8.0 - tw
            };
            let end = if side == 0 {
                (tx + tw + 4.0, ty + 3.5 * scale as f64)
            } else {
                (tx - 4.0, ty + 3.5 * scale as f64)
            };
            line(img, end, (*ax, *ay), [20, 20, 20]);
            for yy in (ty as i64 - 2)..(ty as i64 + 7 * scale + 2) {
                for xx in (tx as i64 - 2)..(tx as i64 + tw as i64 + 2) {
                    if xx >= 0 && yy >= 0 && (xx as usize) < img.w && (yy as usize) < img.h {
                        img.rgb[yy as usize * img.w + xx as usize] = [250, 250, 250];
                    }
                }
            }
            text(img, tx as i64, ty as i64, name, scale, [10, 10, 10]);
        }
    }
}

/// Before | after | changed (pixels whose part or shade differ, in red over the after image).
pub fn delta_sheet(before: &Model, after: &Model, view: &str, w: usize, h: usize) -> Image {
    let (lo0, hi0) = before.bounds();
    let (lo1, hi1) = after.bounds();
    let b = (
        Vec3::new(lo0.x.min(lo1.x), lo0.y.min(lo1.y), lo0.z.min(lo1.z)),
        Vec3::new(hi0.x.max(hi1.x), hi0.y.max(hi1.y), hi0.z.max(hi1.z)),
    );
    let mut a = render(before, view, w, h, Some(b));
    let mut c = render(after, view, w, h, Some(b));
    let mut d = Image {
        w,
        h,
        rgb: c.rgb.clone(),
        ids: c.ids.clone(),
    };
    let mut changed = 0usize;
    for i in 0..w * h {
        let (p, q) = (a.rgb[i], c.rgb[i]);
        let diff = (0..3)
            .map(|k| (p[k] as i32 - q[k] as i32).abs())
            .max()
            .unwrap_or(0);
        let id_changed = before
            .parts
            .get((a.ids[i] as usize).wrapping_sub(1))
            .map(|x| &x.name)
            != after
                .parts
                .get((c.ids[i] as usize).wrapping_sub(1))
                .map(|x| &x.name);
        if diff > 24 || id_changed {
            d.rgb[i] = [230, 40, 40];
            changed += 1;
        } else {
            let g = ((q[0] as u32 + q[1] as u32 + q[2] as u32) / 3) as u8;
            d.rgb[i] = [g / 2 + 100, g / 2 + 100, g / 2 + 100];
        }
    }
    label(&mut a, before);
    label(&mut c, after);
    text(&mut a, 8, 8, "BEFORE", 2, [10, 10, 10]);
    text(&mut c, 8, 8, "AFTER", 2, [10, 10, 10]);
    text(
        &mut d,
        8,
        8,
        &format!("CHANGED {} PX", changed),
        2,
        [10, 10, 10],
    );
    let mut out = Image {
        w: w * 3 + 8,
        h,
        rgb: vec![[255, 255, 255]; (w * 3 + 8) * h],
        ids: vec![0; (w * 3 + 8) * h],
    };
    for (k, im) in [&a, &c, &d].into_iter().enumerate() {
        for y in 0..h {
            let dst = y * out.w + k * (w + 4);
            out.rgb[dst..dst + w].copy_from_slice(&im.rgb[y * w..(y + 1) * w]);
        }
    }
    out
}

pub fn write_png(img: &Image, path: &Path) -> std::io::Result<()> {
    if let Some(d) = path.parent() {
        std::fs::create_dir_all(d)?;
    }
    let f = std::fs::File::create(path)?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(f), img.w as u32, img.h as u32);
    enc.set_color(png::ColorType::Rgb);
    enc.set_depth(png::BitDepth::Eight);
    let mut wr = enc.write_header().map_err(std::io::Error::other)?;
    let data: Vec<u8> = img.rgb.iter().flat_map(|p| p.iter().copied()).collect();
    wr.write_image_data(&data).map_err(std::io::Error::other)?;
    Ok(())
}
