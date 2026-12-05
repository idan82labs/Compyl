//! Label passes without path tracing: one primary ray through each pixel centre against the
//! prepared BVH gives the object ID, camera-space depth and the geometric normal (facing the
//! camera). Same camera model as the path tracer (`forma_render::scene::camera`), so the IDs
//! line up with a render pixel for pixel.

use forma_render::scene::camera::{camera_ray, pack_camera};
use forma_render::scene::pack::NONE;
use forma_render::Prepared;
use forma_world::film::FilmCamera;

/// Label passes of one frame. Row-major, top row first.
pub struct Labels {
    pub width: u32,
    pub height: u32,
    /// `FrameMesh::object_id` of the first hit, 0 where the ray hits nothing.
    pub ids: Vec<u32>,
    /// Camera-space depth in metres (`f32::INFINITY` on a miss).
    pub depth: Vec<f32>,
    /// World-space geometric normal facing the camera (zero on a miss).
    pub normal: Vec<[f32; 3]>,
    /// Trace time (excludes preparing the scene).
    pub seconds: f64,
}

/// Traces the label passes of `prep` through `cam` (its resolution is the image size).
pub fn trace(prep: &Prepared, cam: &FilmCamera) -> Labels {
    let t0 = std::time::Instant::now();
    let c = pack_camera(cam);
    let [w, h] = [cam.resolution[0].max(1), cam.resolution[1].max(1)];
    let geo = prep.geo();
    let n = (w * h) as usize;
    let mut ids = vec![0u32; n];
    let mut depth = vec![f32::INFINITY; n];
    let mut normal = vec![[0f32; 3]; n];
    let threads = std::thread::available_parallelism()
        .map(|t| t.get())
        .unwrap_or(1);
    let rows_per = (h as usize).div_ceil(threads * 4).max(1);
    let chunk = rows_per * w as usize;
    let geo = &geo;
    let c = &c;
    std::thread::scope(|sc| {
        let jobs = ids
            .chunks_mut(chunk)
            .zip(depth.chunks_mut(chunk))
            .zip(normal.chunks_mut(chunk))
            .enumerate();
        let jobs: Vec<_> = jobs.collect();
        let per = jobs.len().div_ceil(threads).max(1);
        let mut it = jobs.into_iter().peekable();
        while it.peek().is_some() {
            let batch: Vec<_> = it.by_ref().take(per).collect();
            sc.spawn(move || {
                for (k, ((ids, dep), nor)) in batch {
                    let y0 = k * rows_per;
                    for (i, ((id, d), nr)) in ids
                        .iter_mut()
                        .zip(dep.iter_mut())
                        .zip(nor.iter_mut())
                        .enumerate()
                    {
                        let y = (y0 + i / w as usize) as f32 + 0.5;
                        let x = (i % w as usize) as f32 + 0.5;
                        let r = camera_ray(c, w, h, x, y);
                        let hit = geo.trace(r.o, r.d, r.tmax, false);
                        if hit.tri == NONE {
                            continue;
                        }
                        let tr = &geo.tris[hit.tri as usize];
                        *id = tr.obj;
                        *d = c.near + hit.t * r.depth_k;
                        let mut g = tr.e1.cross(tr.e2).norm();
                        if g.dot(r.d) > 0.0 {
                            g = g * -1.0;
                        }
                        *nr = g.arr();
                    }
                }
            });
        }
    });
    Labels {
        width: w,
        height: h,
        ids,
        depth,
        normal,
        seconds: t0.elapsed().as_secs_f64(),
    }
}

/// Depth as a 16-bit greyscale PNG in millimetres (0 = no hit, saturates at 65.535 m).
pub fn write_depth_mm(path: &std::path::Path, l: &Labels) -> std::io::Result<()> {
    let f = std::fs::File::create(path)?;
    let mut e = png::Encoder::new(std::io::BufWriter::new(f), l.width, l.height);
    e.set_color(png::ColorType::Grayscale);
    e.set_depth(png::BitDepth::Sixteen);
    let mut data = Vec::with_capacity(l.depth.len() * 2);
    for &d in &l.depth {
        let mm = if d.is_finite() {
            (f64::from(d) * 1000.0).round().clamp(1.0, 65535.0) as u16
        } else {
            0
        };
        data.extend_from_slice(&mm.to_be_bytes());
    }
    e.write_header()
        .and_then(|mut w| w.write_image_data(&data))
        .map_err(std::io::Error::other)
}

/// Normals as colours (`0.5 + 0.5 n`, black where nothing was hit).
pub fn normal_image(l: &Labels) -> crate::display::Rgb8 {
    crate::display::Rgb8 {
        width: l.width,
        height: l.height,
        px: l
            .normal
            .iter()
            .map(|n| {
                if n == &[0.0; 3] {
                    [0, 0, 0]
                } else {
                    n.map(|c| ((0.5 + 0.5 * c) * 255.0).round().clamp(0.0, 255.0) as u8)
                }
            })
            .collect(),
    }
}
