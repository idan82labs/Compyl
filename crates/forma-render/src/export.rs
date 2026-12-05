//! Export a `FrameScene` for `tools/cycles_ref.py`, which rebuilds it in Blender/Cycles with
//! the same geometry, material model, lights and camera. Format: `scene.json` (metadata) +
//! `scene.bin` (little-endian arrays, offsets in the JSON).

use std::path::Path;

use forma_world::film::{FrameScene, Light, Projection, SensorFit};

use crate::diag::{quote, Json};

fn arr3(a: [f32; 3]) -> String {
    format!("[{},{},{}]", a[0], a[1], a[2])
}

fn pose_mat(p: &forma_world::math::Pose) -> String {
    let q = p.rotation;
    let t = p.translation;
    let c = [
        q * forma_world::math::V3::X,
        q * forma_world::math::V3::Y,
        q * forma_world::math::V3::Z,
    ];
    // Row-major 4×4 world-from-local.
    let rows: Vec<String> = (0..3)
        .map(|r| {
            let g = |v: forma_world::math::V3| [v.x, v.y, v.z][r];
            format!(
                "[{},{},{},{}]",
                g(c[0]),
                g(c[1]),
                g(c[2]),
                [t.x, t.y, t.z][r]
            )
        })
        .collect();
    format!("[{},[0,0,0,1]]", rows.join(","))
}

/// Serialise to `(json, bin)`.
pub fn to_bytes(s: &FrameScene) -> (String, Vec<u8>) {
    let mut bin: Vec<u8> = Vec::new();
    let mut meshes = Vec::new();
    for m in &s.meshes {
        let mut j = Json::default();
        j.s("name", Some(&m.name));
        j.raw("object_id", m.object_id.to_string());
        j.raw("nverts", m.positions.len().to_string());
        j.raw("ntris", m.tris.len().to_string());
        j.raw("pos_off", bin.len().to_string());
        for p in m.positions.iter() {
            p.iter()
                .for_each(|c| bin.extend_from_slice(&c.to_le_bytes()));
        }
        j.raw("tri_off", bin.len().to_string());
        for t in m.tris.iter() {
            t.iter()
                .for_each(|c| bin.extend_from_slice(&c.to_le_bytes()));
        }
        j.raw("mat_off", bin.len().to_string());
        for k in 0..m.tris.len() {
            let mi = if m.tri_material.len() == m.tris.len() {
                m.tri_material[k]
            } else {
                m.tri_material.first().copied().unwrap_or(0)
            };
            bin.extend_from_slice(&mi.to_le_bytes());
        }
        match &m.normals {
            Some(n) if n.len() == m.positions.len() => {
                j.raw("nrm_off", bin.len().to_string());
                for p in n.iter() {
                    p.iter()
                        .for_each(|c| bin.extend_from_slice(&c.to_le_bytes()));
                }
            }
            _ => j.raw("nrm_off", "null".into()),
        }
        meshes.push(j.finish());
    }
    let mats: Vec<String> = s
        .materials
        .iter()
        .map(|m| {
            let mut j = Json::default();
            j.s("name", Some(&m.name));
            j.raw("base", arr3(m.base_color));
            j.raw("metallic", m.metallic.to_string());
            j.raw("roughness", m.roughness.to_string());
            j.raw("emission", arr3(m.emission));
            j.finish()
        })
        .collect();
    let lights: Vec<String> = s
        .lights
        .iter()
        .map(|l| {
            let mut j = Json::default();
            match l {
                Light::Sun {
                    direction,
                    irradiance,
                    angle,
                } => {
                    j.s("type", Some("sun"));
                    j.raw("direction", arr3(*direction));
                    j.raw("irradiance", arr3(*irradiance));
                    j.raw("angle", angle.to_string());
                }
                Light::Point {
                    position,
                    power,
                    radius,
                } => {
                    j.s("type", Some("point"));
                    j.raw("position", arr3(*position));
                    j.raw("power", arr3(*power));
                    j.raw("radius", radius.to_string());
                }
                Light::Spot {
                    pose,
                    power,
                    radius,
                    cone,
                    blend,
                } => {
                    j.s("type", Some("spot"));
                    j.raw("matrix", pose_mat(pose));
                    j.raw("power", arr3(*power));
                    j.raw("radius", radius.to_string());
                    j.raw("cone", cone.to_string());
                    j.raw("blend", blend.to_string());
                }
                Light::Area {
                    pose,
                    size,
                    ellipse,
                    power,
                } => {
                    j.s("type", Some("area"));
                    j.raw("matrix", pose_mat(pose));
                    j.raw("size", format!("[{},{}]", size[0], size[1]));
                    j.raw("ellipse", ellipse.to_string());
                    j.raw("power", arr3(*power));
                }
            }
            j.finish()
        })
        .collect();
    let c = &s.camera;
    let mut cj = Json::default();
    cj.raw("matrix", pose_mat(&c.world_from_camera));
    match c.projection {
        Projection::Perspective => {
            cj.s("type", Some("persp"));
            cj.raw("ortho_scale", "null".into());
        }
        Projection::Orthographic(sc) => {
            cj.s("type", Some("ortho"));
            cj.raw("ortho_scale", sc.to_string());
        }
    }
    cj.raw("lens", c.lens_mm.to_string());
    cj.raw("sensor_w", c.sensor_width_mm.to_string());
    cj.raw("sensor_h", c.sensor_height_mm.to_string());
    cj.s(
        "fit",
        Some(match c.sensor_fit {
            SensorFit::Auto => "AUTO",
            SensorFit::Horizontal => "HORIZONTAL",
            SensorFit::Vertical => "VERTICAL",
        }),
    );
    cj.raw("shift", format!("[{},{}]", c.shift[0], c.shift[1]));
    cj.raw("clip", format!("[{},{}]", c.clip[0], c.clip[1]));
    cj.raw(
        "resolution",
        format!("[{},{}]", c.resolution[0], c.resolution[1]),
    );
    cj.raw("pixel_aspect", c.pixel_aspect.to_string());
    let mut j = Json::default();
    j.raw("format", quote("forma-render-export-1"));
    j.raw("frame", s.frame.to_string());
    j.raw("meshes", format!("[{}]", meshes.join(",")));
    j.raw("materials", format!("[{}]", mats.join(",")));
    j.raw("lights", format!("[{}]", lights.join(",")));
    j.raw("world", arr3(s.world.radiance));
    j.raw("camera", cj.finish());
    (j.finish(), bin)
}

/// 64-bit FNV-1a.
pub fn fnv1a(parts: &[&[u8]]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for p in parts {
        for &b in *p {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
        h ^= 0xff;
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    h
}

/// Write `<dir>/scene.json` and `<dir>/scene.bin`; returns the content hash.
pub fn write(s: &FrameScene, dir: &Path) -> std::io::Result<u64> {
    let (json, bin) = to_bytes(s);
    std::fs::create_dir_all(dir)?;
    std::fs::write(dir.join("scene.json"), &json)?;
    std::fs::write(dir.join("scene.bin"), &bin)?;
    Ok(fnv1a(&[json.as_bytes(), &bin]))
}
