//! `CameraDump` (pulled Blender camera) → [`FilmCamera`].

use crate::bridge::load::CameraDump;
use crate::film::{FilmCamera, Projection, SensorFit};
use crate::{Result, WorldError};

/// The camera at host `frame`: per-frame pose and focal length when the pull sampled the
/// camera at that frame, otherwise the pulled pose (with a note when other frames were
/// sampled but not this one).
pub fn film_camera(c: &CameraDump, frame: i32, notes: &mut Vec<String>) -> Result<FilmCamera> {
    let projection = match c.projection.as_str() {
        "PERSP" => Projection::Perspective,
        "ORTHO" => Projection::Orthographic(c.ortho_scale_m),
        other => {
            return Err(WorldError::Unsupported(format!(
                "camera {}: projection {other} has no FilmCamera equivalent",
                c.object
            )))
        }
    };
    let sensor_fit = match c.sensor_fit.as_str() {
        "HORIZONTAL" => SensorFit::Horizontal,
        "VERTICAL" => SensorFit::Vertical,
        "AUTO" => SensorFit::Auto,
        other => {
            notes.push(format!(
                "CAMERA_SENSOR_FIT_UNKNOWN:{}:{other}: AUTO used",
                c.object
            ));
            SensorFit::Auto
        }
    };
    let (mut pose, mut lens) = (c.pose, c.lens_mm);
    match c.frames.iter().position(|&f| f == frame) {
        Some(i) => {
            if let Some(p) = c.world_per_frame.get(i) {
                pose = *p;
            }
            if let Some(l) = c.lens_per_frame.get(i) {
                lens = *l;
            }
        }
        None if !c.frames.is_empty() => notes.push(format!(
            "CAMERA_FRAME_NOT_SAMPLED:{}:{frame}: pulled pose used",
            c.object
        )),
        None => {}
    }
    let pa = if c.pixel_aspect[1] > 0.0 {
        c.pixel_aspect[0] / c.pixel_aspect[1]
    } else {
        1.0
    };
    Ok(FilmCamera {
        world_from_camera: pose,
        projection,
        lens_mm: lens,
        sensor_width_mm: c.sensor_width_mm,
        sensor_height_mm: c.sensor_height_mm,
        sensor_fit,
        shift: c.shift,
        clip: c.clip_m,
        resolution: c.resolution,
        pixel_aspect: pa,
    })
}
