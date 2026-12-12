//! Materials, lights and world light: pulled Blender data → the `film` renderer subset.
//!
//! # Units (Blender's, preserved)
//!
//! The `film` contract keeps Blender's own light units so a renderer can reproduce Cycles'
//! conventions in one place. The conversions here are therefore pure bookkeeping, taken
//! from Blender's RNA definitions (`rna_light.cc`: `energy` is "Light energy emitted over
//! the entire area of the light in all directions" in W, and for sun lights "Sunlight
//! strength" in W/m²; `exposure` scales the intensity by 2^exposure; `color` and, when
//! `use_temperature` is on, `temperature_color` multiply the emitted colour):
//!
//! | Blender light | contract field | formula |
//! |---|---|---|
//! | Sun | `irradiance` | `energy · 2^exposure · color · temperature_color` (W/m²) |
//! | Sun | `direction` | light object's local `+Z` in world space (it shines along `-Z`) |
//! | Sun | `angle` | `angle` (angular diameter) |
//! | Point | `power`, `radius` | `energy · 2^exposure · color · temperature_color` (W), `shadow_soft_size` (m) |
//! | Spot | `power`, `radius`, `cone`, `blend`, `pose` | as point; `spot_size` (full cone angle), `spot_blend`, rigid object pose (cone along local `-Z`) |
//! | Area | `power`, `size`, `ellipse`, `pose` | as point; `size`/`size_y` (`size_y = size` for SQUARE/DISK) × object scale; `ellipse` for DISK/ELLIPSE |
//!
//! Area lights with "Normalize" off emit `energy` per square metre, so their total power is
//! multiplied by the light's area (rectangle `w·h`, ellipse `π·w·h/4`); this follows the
//! RNA description of `normalize` and is recorded in the notes because it is not checked
//! against a render here.
//!
//! Emission is `Emission Color × Emission Strength` (Principled) or `Color × Strength`
//! (Emission shader), Blender's scene-linear emission value: a strength-1 white emitter has
//! the same radiance as a strength-1 white world background. World radiance is the
//! Background node's `Color × Strength`.

use std::collections::BTreeSet;

use crate::bridge::load::{LightDump, MaterialDump, WorldDump};
use crate::bridge::materials::SurfaceDump;
use crate::film::{Light, SurfaceMaterial, WorldLight};
use crate::math::{Pose, V3};
use crate::types::Provenance;

fn f3(v: [f64; 3]) -> [f32; 3] {
    [v[0] as f32, v[1] as f32, v[2] as f32]
}

fn mul3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] * b[0], a[1] * b[1], a[2] * b[2]]
}

fn scale3(a: [f64; 3], k: f64) -> [f64; 3] {
    [a[0] * k, a[1] * k, a[2] * k]
}

/// Principled inputs outside the subset and their neutral values (Blender 4.x/5.x defaults
/// that the glTF-class subset reproduces).
const NEUTRAL_LOBES: [(&str, f64); 8] = [
    ("Subsurface Weight", 0.0),
    ("Coat Weight", 0.0),
    ("Sheen Weight", 0.0),
    ("Transmission Weight", 0.0),
    ("Specular IOR Level", 0.5),
    ("Anisotropic", 0.0),
    ("Thin Film Thickness", 0.0),
    ("IOR", 1.5),
];

/// Map one pulled material. Anything the subset cannot express makes the result
/// `Estimated` with every reason listed (`;`-separated machine codes).
pub fn map_material(m: &MaterialDump) -> SurfaceMaterial {
    let mut reasons: Vec<String> = Vec::new();
    let base = [m.base_color[0], m.base_color[1], m.base_color[2]];
    let mut out = SurfaceMaterial {
        name: m.name.clone(),
        base_color: f3(base),
        metallic: m.metallic as f32,
        roughness: m.roughness as f32,
        emission: f3(m.emission),
        how: Provenance::Exact,
        inputs: None,
    };
    if !m.has_shading {
        reasons.push("PULL_WITHOUT_SHADING_INFO".into());
    }
    let allowed: BTreeSet<&str> = match m.surface_node.as_deref() {
        Some("BSDF_PRINCIPLED") => {
            for (name, neutral) in NEUTRAL_LOBES {
                if let Some(v) = m.lobes.get(name) {
                    if (v - neutral).abs() > 1e-6 {
                        reasons.push(format!("LOBE_IGNORED:{name}={v:.3}"));
                    }
                }
            }
            if m.alpha < 1.0 - 1e-6 {
                reasons.push(format!("ALPHA_IGNORED:{:.3}", m.alpha));
            }
            ["BSDF_PRINCIPLED", "OUTPUT_MATERIAL"].into()
        }
        Some("EMISSION") => {
            out.base_color = [0.0; 3];
            out.metallic = 0.0;
            out.roughness = 1.0;
            reasons.push("EMISSION_SHADER_NO_REFLECTION_LOBE".into());
            ["EMISSION", "OUTPUT_MATERIAL"].into()
        }
        Some("BSDF_DIFFUSE") => {
            if let Some(c) = m.surface_color {
                out.base_color = f3(c);
            }
            out.metallic = 0.0;
            out.roughness = 1.0;
            reasons.push("DIFFUSE_BSDF_AS_PRINCIPLED_ROUGH".into());
            ["BSDF_DIFFUSE", "OUTPUT_MATERIAL"].into()
        }
        Some("NONE") => {
            reasons.push("NO_NODE_TREE_VIEWPORT_COLOUR".into());
            BTreeSet::new()
        }
        Some(other) => {
            if let Some(c) = m.surface_color {
                out.base_color = f3(c);
            }
            if let Some(r) = m.surface_roughness {
                out.roughness = r as f32;
            }
            reasons.push(format!("SURFACE_{other}_APPROXIMATED"));
            BTreeSet::new()
        }
        None => {
            if m.has_shading {
                reasons.push("OUTPUT_SURFACE_UNLINKED".into());
            }
            BTreeSet::new()
        }
    };
    if !m.linked_inputs.is_empty() {
        reasons.push(format!(
            "INPUTS_DRIVEN_BY_NODES_UNLINKED_DEFAULTS_USED:{}",
            m.linked_inputs.join(",")
        ));
    }
    // Extra node types only matter when they feed the surface node (then `linked_inputs`
    // is non-empty and already reported); list them with that reason.
    if !allowed.is_empty() && !m.linked_inputs.is_empty() {
        let extra: Vec<&str> = m
            .node_types
            .iter()
            .map(String::as_str)
            .filter(|t| !allowed.contains(t))
            .collect();
        if !extra.is_empty() {
            reasons.push(format!("NODES:{}", extra.join(",")));
        }
    }
    if !reasons.is_empty() {
        out.how = Provenance::Estimated {
            reason: reasons.join(";"),
        };
    }
    out
}

/// film/2 (materials track): replace the v1 constants of `sm` by the pulled node graph when
/// the material is a Principled BSDF the pull read. The v1 fields keep the constants /
/// texture means; provenance is Exact only when the graph was imported without any code.
pub fn apply_surface(sm: &mut SurfaceMaterial, surface: Option<&SurfaceDump>) {
    let Some(s) = surface else {
        return;
    };
    let Some(g) = s.materials.get(&sm.name) else {
        return;
    };
    let Some(inp) = &g.inputs else {
        // Not one Principled BSDF: the v1 mapping stands, with the graph's codes added.
        if !g.codes.is_empty() {
            let mut r = match &sm.how {
                Provenance::Estimated { reason } => vec![reason.clone()],
                _ => Vec::new(),
            };
            r.extend(g.codes.iter().cloned());
            sm.how = Provenance::Estimated {
                reason: r.join(";"),
            };
        }
        return;
    };
    sm.base_color = inp.base_color.value();
    sm.metallic = inp.base_metalness.value();
    sm.roughness = inp.specular_roughness.value();
    sm.emission = inp.emission.value();
    let mut codes: Vec<String> = g.codes.clone();
    let mut seen = BTreeSet::new();
    for t in [
        inp.base_color.tex(),
        inp.base_metalness.tex(),
        inp.specular_roughness.tex(),
        inp.specular_color.tex(),
        inp.emission.tex(),
        inp.opacity.tex(),
        inp.normal.as_ref().map(|n| &n.tex),
    ]
    .into_iter()
    .flatten()
    {
        if seen.insert(t.image) {
            if let Some(c) = s.image_codes.get(t.image as usize) {
                codes.extend(c.iter().cloned());
            }
        }
    }
    codes.sort();
    codes.dedup();
    sm.how = if codes.is_empty() {
        Provenance::Exact
    } else {
        Provenance::Estimated {
            reason: codes.join(";"),
        }
    };
    sm.inputs = Some(std::sync::Arc::new(inp.clone()));
}

/// film/2 images of the frame (shared texel buffers).
pub fn frame_images(surface: Option<&SurfaceDump>) -> Vec<crate::film::Image> {
    surface.map(|s| s.images.clone()).unwrap_or_default()
}

/// film/2 environment of the frame.
pub fn frame_env(surface: Option<&SurfaceDump>) -> Option<crate::film::Environment> {
    surface?.environment.as_ref()?.env.clone()
}

/// With an HDRI environment the v1 world radiance becomes its mean (solid-angle weighted)
/// times the strength; the environment's codes become notes.
pub fn apply_environment(
    world: &mut WorldLight,
    surface: Option<&SurfaceDump>,
    notes: &mut Vec<String>,
) {
    let Some(e) = surface.and_then(|s| s.environment.as_ref()) else {
        return;
    };
    for c in &e.codes {
        notes.push(format!("ENVIRONMENT_ESTIMATED:{c}"));
    }
    let (Some(env), Some(s)) = (e.env.as_ref(), surface) else {
        return;
    };
    let Some(img) = s.images.get(env.image as usize) else {
        return;
    };
    notes.retain(|n| !n.starts_with("WORLD_INPUTS_DRIVEN_BY_NODES"));
    let (w, h) = (img.width as usize, img.height as usize);
    let mut acc = [0f64; 3];
    let mut wsum = 0f64;
    for y in 0..h {
        // Row 0 is the bottom (v = 0, direction -Z): weight by sin(theta) of the row centre.
        let th = std::f64::consts::PI * (1.0 - (y as f64 + 0.5) / h as f64);
        let wt = th.sin();
        for x in 0..w {
            let i = y * w + x;
            for (c, a) in acc.iter_mut().enumerate() {
                *a += wt * f64::from(crate::bridge::materials::texel_linear(img, i, c));
            }
            wsum += wt;
        }
    }
    let k = if wsum > 0.0 { 1.0 / wsum } else { 0.0 };
    world.radiance = [
        (acc[0] * k) as f32 * env.strength[0],
        (acc[1] * k) as f32 * env.strength[1],
        (acc[2] * k) as f32 * env.strength[2],
    ];
}

/// World light from the pulled world (zero when the scene has none).
pub fn map_world(w: Option<&WorldDump>, notes: &mut Vec<String>) -> WorldLight {
    let Some(w) = w else {
        notes.push("WORLD_NONE: scene has no world; environment radiance 0".into());
        return WorldLight { radiance: [0.0; 3] };
    };
    match (
        w.surface_node.as_deref(),
        w.background_color,
        w.background_strength,
    ) {
        (Some("BACKGROUND"), Some(c), Some(s)) => {
            if !w.linked_inputs.is_empty() {
                notes.push(format!(
                    "WORLD_INPUTS_DRIVEN_BY_NODES: {} (unlinked defaults used)",
                    w.linked_inputs.join(",")
                ));
            }
            WorldLight {
                radiance: f3(scale3(c, s)),
            }
        }
        (Some("NONE"), _, _) => WorldLight {
            radiance: f3(w.color),
        },
        (node, _, _) => {
            notes.push(format!(
                "WORLD_SURFACE_{}_APPROXIMATED: viewport colour used",
                node.unwrap_or("UNLINKED")
            ));
            WorldLight {
                radiance: f3(w.color),
            }
        }
    }
}

/// Convert one light (see the module table). `None` for unknown kinds (noted).
pub fn map_light(l: &LightDump, pose: Pose, notes: &mut Vec<String>) -> Option<Light> {
    let tint = l.temperature_color.unwrap_or([1.0; 3]);
    let k = 2f64.powf(l.exposure);
    let colour = mul3(l.color, tint);
    let amount = scale3(colour, l.energy * k);
    let sx = l.object_scale.map(f64::abs);
    let rigid = Pose::from_parts(pose.translation, pose.rotation);
    match l.kind.as_str() {
        "SUN" => Some(Light::Sun {
            direction: f3((rigid.rotation * V3::Z).to_array()),
            irradiance: f3(amount),
            angle: l.sun_angle_rad.unwrap_or(0.0) as f32,
        }),
        "POINT" => {
            uniform_scale_note(l, sx, notes);
            Some(Light::Point {
                position: f3(rigid.translation.to_array()),
                power: f3(amount),
                radius: l.radius_m as f32,
            })
        }
        "SPOT" => {
            uniform_scale_note(l, sx, notes);
            if l.spot_square {
                notes.push(format!("LIGHT_SPOT_SQUARE_AS_ROUND:{}", l.object));
            }
            Some(Light::Spot {
                pose: rigid,
                power: f3(amount),
                radius: l.radius_m as f32,
                cone: l.spot_size_rad.unwrap_or(std::f64::consts::FRAC_PI_4) as f32,
                blend: l.spot_blend.unwrap_or(0.15) as f32,
            })
        }
        "AREA" => {
            let shape = l.shape.as_deref().unwrap_or("SQUARE");
            let ellipse = matches!(shape, "DISK" | "ELLIPSE");
            let s = l.size_m.unwrap_or(0.25);
            let sy = if matches!(shape, "RECTANGLE" | "ELLIPSE") {
                l.size_y_m.unwrap_or(s)
            } else {
                s
            };
            let size = [s * sx[0], sy * sx[1]];
            let mut power = amount;
            if !l.normalize {
                let area = size[0]
                    * size[1]
                    * if ellipse {
                        std::f64::consts::FRAC_PI_4
                    } else {
                        1.0
                    };
                power = scale3(power, area);
                notes.push(format!(
                    "LIGHT_UNNORMALIZED:{}: power = energy x area ({area:.4} m2), unverified",
                    l.object
                ));
            }
            if let Some(sp) = l.spread_rad {
                if sp < std::f64::consts::PI - 1e-6 {
                    notes.push(format!("LIGHT_AREA_SPREAD_IGNORED:{}:{sp:.3}", l.object));
                }
            }
            Some(Light::Area {
                pose: rigid,
                size: [size[0] as f32, size[1] as f32],
                ellipse,
                power: f3(power),
            })
        }
        other => {
            notes.push(format!("LIGHT_KIND_UNSUPPORTED:{}:{other}", l.object));
            None
        }
    }
}

fn uniform_scale_note(l: &LightDump, s: [f64; 3], notes: &mut Vec<String>) {
    if s.iter().any(|v| (v - 1.0).abs() > 1e-6) {
        notes.push(format!(
            "LIGHT_OBJECT_SCALE_IGNORED:{}: radius taken unscaled",
            l.object
        ));
    }
    if !l.normalize {
        notes.push(format!("LIGHT_UNNORMALIZED_IGNORED:{}", l.object));
    }
}
