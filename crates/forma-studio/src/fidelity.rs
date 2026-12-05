//! What the engine renderer would approximate for a frame, sorted into "changes the picture"
//! (then `auto` sends finals to Cycles) and "does not" (stated only).
//!
//! Sources: material provenance (`SurfaceMaterial::how`), the frame builder's notes,
//! `forma-render`'s packing notes, and the scene features Blender reports through
//! `studio.view` that are outside the engine's subset (volumes, hair, displacement, depth of
//! field, motion blur, the compositor, light node trees, instances, transparent film).
//! Where it can, each item carries a number: the share of the frame an estimated material
//! covers, light counts, the f-stop of depth of field.

use std::collections::{BTreeMap, BTreeSet};

use forma_world::film::FrameScene;
use forma_world::film_build::raster::rasterize_with;
use forma_world::surface::shot::Fidelity;
use forma_world::types::Provenance;

use crate::scene::View;

/// Frame-builder note codes that do not change the picture (or match Blender exactly).
const BENIGN: [&str; 6] = [
    "HIDDEN_FROM_RENDER_EXCLUDED",
    "NO_LIGHT",
    "WORLD_NONE",
    "ANIMATION_FRAME_NOT_SAMPLED",
    "CAMERA_FRAME_NOT_SAMPLED",
    "TRAJECTORY_CLAMPED",
];

fn code_of(note: &str) -> &str {
    note.split(':').next().unwrap_or(note).trim()
}

fn short(s: &str, n: usize) -> String {
    if s.chars().count() <= n {
        s.to_string()
    } else {
        format!("{}…", s.chars().take(n - 1).collect::<String>())
    }
}

/// Share of the frame (0..1) covered by each object, from a 160-pixel-wide ID raster.
fn coverage(fs: &FrameScene) -> BTreeMap<u32, f64> {
    let mut cam = fs.camera.clone();
    let r = cam.resolution;
    let w = 160u32.min(r[0].max(1));
    let h = ((f64::from(r[1]) * f64::from(w) / f64::from(r[0].max(1))).round() as u32).max(1);
    cam.resolution = [w, h];
    let img = rasterize_with(&cam, &fs.meshes);
    let mut out: BTreeMap<u32, f64> = BTreeMap::new();
    let n = img.ids.len().max(1) as f64;
    for &id in &img.ids {
        if id != 0 {
            *out.entry(id).or_insert(0.0) += 1.0 / n;
        }
    }
    out
}

/// A material's estimate reasons (codes from the frame builder) in a few words.
fn reason_words(reason: &str) -> String {
    let words: Vec<String> = reason
        .split(';')
        .filter(|r| !r.trim().is_empty())
        .map(|r| {
            let r = r.trim();
            if let Some(inputs) = r.strip_prefix("INPUTS_DRIVEN_BY_NODES_UNLINKED_DEFAULTS_USED:") {
                format!("{inputs} driven by nodes, default used")
            } else if let Some(n) = r.strip_prefix("NODES:") {
                format!("nodes {n}")
            } else if let Some(k) = r
                .strip_prefix("SURFACE_")
                .and_then(|x| x.strip_suffix("_APPROXIMATED"))
            {
                format!("{} shader approximated", k.to_lowercase())
            } else {
                r.to_lowercase().replace('_', " ")
            }
        })
        .collect();
    short(&words.join("; "), 64)
}

fn pct(x: f64) -> String {
    if x >= 0.095 {
        format!("{:.0}%", 100.0 * x)
    } else {
        format!("{:.1}%", 100.0 * x)
    }
}

/// Assess one frame. `pack_notes` are `forma-render`'s notes from packing it.
pub fn assess(fs: &FrameScene, view: &View, pack_notes: &[String]) -> Fidelity {
    let mut f = Fidelity::default();
    // Materials: which are estimated, and how much of the frame they cover.
    let est: BTreeMap<u32, String> = fs
        .materials
        .iter()
        .enumerate()
        .filter_map(|(i, m)| match &m.how {
            Provenance::Estimated { reason } if m.name != "forma_default_grey" => {
                Some((i as u32, reason.clone()))
            }
            _ => None,
        })
        .collect();
    let grey = fs
        .materials
        .iter()
        .position(|m| m.name == "forma_default_grey")
        .map(|i| i as u32);
    if !est.is_empty() || grey.is_some() {
        let cov = coverage(fs);
        let mut per_mat: BTreeMap<u32, f64> = BTreeMap::new();
        for m in &fs.meshes {
            let share = cov.get(&m.object_id).copied().unwrap_or(0.0);
            let mats: BTreeSet<u32> = m.tri_material.iter().copied().collect();
            for mi in mats {
                if est.contains_key(&mi) || Some(mi) == grey {
                    // An object with several materials counts fully for each: an upper bound.
                    *per_mat.entry(mi).or_insert(0.0) += share;
                }
            }
        }
        for (mi, reason) in &est {
            let share = per_mat.get(mi).copied().unwrap_or(0.0);
            let item = format!(
                "material {} estimated ({}), <= {} of frame",
                fs.materials[*mi as usize].name,
                reason_words(reason),
                pct(share)
            );
            if share > 0.0 {
                f.changes_picture.push(item);
            } else {
                f.notes.push(format!("{item} (not visible)"));
            }
        }
        if let Some(g) = grey {
            let share = per_mat.get(&g).copied().unwrap_or(0.0);
            if share > 0.0 {
                // Blender renders slots without a material in its own default grey too.
                f.notes.push(format!(
                    "objects without a material: default grey, {} of frame",
                    pct(share)
                ));
            }
        }
    }
    let mut lights: BTreeMap<String, usize> = BTreeMap::new();
    for n in &fs.notes {
        let c = code_of(n);
        if c.starts_with("MATERIAL_ESTIMATED") {
            continue; // reported above with coverage
        }
        if BENIGN.contains(&c) {
            f.notes.push(short(n, 72));
        } else if c.starts_with("LIGHT_") {
            *lights.entry(c.to_string()).or_insert(0) += 1;
        } else {
            f.changes_picture.push(short(n, 72));
        }
    }
    for (c, k) in lights {
        f.changes_picture.push(format!("{k} light(s): {c}"));
    }
    // The packer's notes start with the frame's own (handled above); the rest are its own.
    for n in pack_notes.iter().filter(|n| !fs.notes.contains(n)) {
        f.changes_picture.push(format!("render: {}", short(n, 64)));
    }
    for (code, subject, value) in view.unsupported() {
        let item = match code.as_str() {
            "DEPTH_OF_FIELD" => {
                format!("depth of field f/{value:.1} on {subject} (engine: pinhole)")
            }
            "MOTION_BLUR" => format!("motion blur shutter {value:.2} (engine: none)"),
            "HAIR_PARTICLES" => format!("hair on {subject}: {value:.0} strands not drawn"),
            "INSTANCES_NOT_PULLED" => format!("{value:.0} instanced object(s) not drawn"),
            _ => format!("{code} {subject}"),
        };
        f.changes_picture.push(item);
    }
    if view.film_transparent() {
        f.changes_picture
            .push("transparent film: engine draws the world behind".into());
    }
    if !view.standard() {
        f.notes.push(format!(
            "view {}: converted by Blender's colour management (exact)",
            view.view_transform()
        ));
    }
    f
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn estimate_reasons_read_as_words() {
        assert_eq!(
            reason_words(
                "INPUTS_DRIVEN_BY_NODES_UNLINKED_DEFAULTS_USED:Base Color;NODES:TEX_NOISE"
            ),
            "Base Color driven by nodes, default used; nodes TEX_NOISE"
        );
        assert_eq!(
            reason_words("SURFACE_BSDF_GLASS_APPROXIMATED"),
            "bsdf_glass shader approximated"
        );
    }
}
