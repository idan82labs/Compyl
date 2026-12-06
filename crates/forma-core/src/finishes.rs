//! Named finishes: a manufacturing process and a surface, chosen by name with a few 0–1 knobs.
//!
//! The agent says `finish("cast_aluminium", wear=0.3)`; it never sets a roughness. Each entry
//! carries physically sourced base parameters (metal F0 colours from measured complex indices
//! of refraction, dielectric albedos and IORs, densities), a micro-structure description that
//! the Blender add-on realises as a fixed, parameterised node graph (`finishes.py`), the
//! process's default geometric edge treatment, minimum wall and draft, and the best constant
//! approximation for renderers without textures (always `Estimated`).
//!
//! Sources (`src` keys in [`SOURCES`]): base colours are linear Rec.709. Values marked
//! "recalled" were taken from the cited compilations from memory and not re-measured here.

/// One manufacturing process family.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Process {
    Cast,
    Machined,
    Rolled,
    Moulded,
    Fired,
    Blown,
    Wood,
    Painted,
}

impl Process {
    pub fn name(self) -> &'static str {
        match self {
            Process::Cast => "cast",
            Process::Machined => "machined",
            Process::Rolled => "rolled/ground",
            Process::Moulded => "moulded",
            Process::Fired => "fired",
            Process::Blown => "blown/pressed",
            Process::Wood => "cut wood",
            Process::Painted => "painted",
        }
    }
}

/// Direction of the grain the micro-structure follows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Grain {
    None,
    /// Straight lines along the part's longest horizontal axis (brushing, rolling).
    Linear,
    /// Concentric around the part's vertical axis (turning, spinning).
    Circular,
    /// Wood fibres along the part's longest axis, with growth rings.
    Wood,
}

/// A knob: name, default (0–1) and what it does.
pub type Knob = (&'static str, f64, &'static str);

#[derive(Debug, Clone)]
pub struct Finish {
    pub name: &'static str,
    pub aliases: &'static [&'static str],
    pub label: &'static str,
    pub process: Process,
    /// Linear Rec.709 base colour (metals: F0 at normal incidence).
    pub base_color: [f32; 3],
    pub metallic: f32,
    /// Mean perceptual roughness of a fresh surface, and the range the micro-structure spans.
    pub roughness: f32,
    pub roughness_span: (f32, f32),
    pub ior: f32,
    pub transmission: f32,
    /// Clear coat weight (glaze, lacquer, paint): 0 none.
    pub coat: f32,
    /// Whether the agent may give `color=` (dyed plastics, paints, glazes).
    pub tintable: bool,
    pub density_kg_m3: f64,
    /// Default edge radius of the process, millimetres, and how it is made.
    pub edge_radius_mm: f64,
    pub edge_kind: &'static str,
    pub min_wall_mm: f64,
    pub draft_deg: f64,
    pub parting_line: bool,
    pub grain: Grain,
    /// Micro-structure in words (what the node graph builds).
    pub micro: &'static str,
    pub knobs: &'static [Knob],
    /// Keys into [`SOURCES`].
    pub src: &'static [&'static str],
}

/// Knobs every finish takes.
pub const COMMON_KNOBS: [Knob; 2] = [
    ("wear", 0.0, "use: polished high spots and edges, dulled flats, micro-scratches (0 new … 1 heavily used)"),
    ("fingerprints", 0.0, "smudges and fingerprints on touchable areas (0 none … 1 heavy)"),
];

pub const SOURCES: [(&str, &str); 8] = [
    ("hoffman13", "N. Hoffman, 'Background: Physics and Math of Shading', SIGGRAPH 2013 course notes, table of metal F0 (linear): Al (0.913,0.922,0.924), Fe (0.560,0.570,0.580), Cu (0.955,0.638,0.538), Cr (0.550,0.556,0.554), Ni (0.660,0.609,0.526) — recalled"),
    ("pbdb", "physicallybased.info database (A. Lindqvist et al.), measured-IOR derived colours: brass (0.887,0.789,0.434), rubber albedo ≈0.02–0.04, glass IOR 1.52 — recalled"),
    ("burley12", "B. Burley, 'Physically-Based Shading at Disney', SIGGRAPH 2012 (perceptual roughness, alpha = roughness²)"),
    ("toolbox", "The Engineering ToolBox, 'Densities of solids' and 'Metals and alloys - densities': Al 2700, cast A356 2680, steel 7850, stainless 8000, brass 8400–8730, copper 8960, glass 2500, oak 600–900 kg/m³ — recalled"),
    ("matweb", "MatWeb material datasheets: phenolic moulding compound 1.3–1.45 g/cc, ABS 1.03–1.07 g/cc, EPDM/NR rubber 1.1–1.5 g/cc, stoneware/porcelain 2.3–2.4 g/cc — recalled"),
    ("nadca", "NADCA Product Specification Standards for Die Castings: min wall ≈1–1.5 mm (Al), draft ≈1–2°, cast corner radii ≥0.5 mm — recalled"),
    ("moulding", "Injection-moulding design guides (e.g. Protolabs, 'Designing for moldability'): wall 0.8–3 mm, draft ≥1°, inside radius ≥0.5× wall, parting lines — recalled"),
    ("iso13715", "ISO 13715 edge conditions for machined parts: default broken edge 0.1–0.3 mm chamfer; sanded wood arris ≈0.5 mm (joinery practice) — recalled"),
];

pub const FINISHES: [Finish; 14] = [
    Finish {
        name: "cast_aluminium",
        aliases: &["cast_aluminum", "cast_al"],
        label: "cast aluminium (gravity/die cast, as-cast satin)",
        process: Process::Cast,
        base_color: [0.913, 0.922, 0.924],
        metallic: 1.0,
        roughness: 0.42,
        roughness_span: (0.30, 0.60),
        ior: 1.5,
        transmission: 0.0,
        coat: 0.0,
        tintable: false,
        density_kg_m3: 2680.0,
        edge_radius_mm: 0.8,
        edge_kind: "cast fillet",
        min_wall_mm: 1.5,
        draft_deg: 1.5,
        parting_line: true,
        grain: Grain::None,
        micro: "casting skin: fine pits (0.1–0.4 mm) and low-frequency mottling of roughness, faint parting line",
        knobs: &[("pits", 0.5, "casting pits and porosity (0 smooth die skin … 1 sand-cast)")],
        src: &["hoffman13", "toolbox", "nadca", "burley12"],
    },
    Finish {
        name: "brushed_aluminium",
        aliases: &["machined_aluminium", "brushed_aluminum", "machined_aluminum"],
        label: "machined / brushed aluminium",
        process: Process::Machined,
        base_color: [0.913, 0.922, 0.924],
        metallic: 1.0,
        roughness: 0.28,
        roughness_span: (0.18, 0.40),
        ior: 1.5,
        transmission: 0.0,
        coat: 0.0,
        tintable: false,
        density_kg_m3: 2700.0,
        edge_radius_mm: 0.2,
        edge_kind: "machined chamfer",
        min_wall_mm: 0.5,
        draft_deg: 0.0,
        parting_line: false,
        grain: Grain::Linear,
        micro: "anisotropic brushing lines (0.02–0.1 mm spacing) along the grain, roughness streaks",
        knobs: &[("grain", 0.6, "strength of the brushing lines (0 bead-blasted … 1 coarse brush)")],
        src: &["hoffman13", "toolbox", "iso13715", "burley12"],
    },
    Finish {
        name: "polished_steel",
        aliases: &["chrome", "polished_stainless"],
        label: "polished stainless steel",
        process: Process::Rolled,
        base_color: [0.62, 0.60, 0.58],
        metallic: 1.0,
        roughness: 0.08,
        roughness_span: (0.04, 0.14),
        ior: 1.5,
        transmission: 0.0,
        coat: 0.0,
        tintable: false,
        density_kg_m3: 8000.0,
        edge_radius_mm: 0.3,
        edge_kind: "ground radius",
        min_wall_mm: 0.4,
        draft_deg: 0.0,
        parting_line: false,
        grain: Grain::None,
        micro: "mirror polish with faint polishing swirls and micro-scratches that grow with wear",
        knobs: &[],
        src: &["hoffman13", "toolbox", "iso13715", "burley12"],
    },
    Finish {
        name: "brushed_steel",
        aliases: &["brushed_stainless", "satin_steel"],
        label: "brushed stainless steel",
        process: Process::Rolled,
        base_color: [0.62, 0.60, 0.58],
        metallic: 1.0,
        roughness: 0.30,
        roughness_span: (0.20, 0.42),
        ior: 1.5,
        transmission: 0.0,
        coat: 0.0,
        tintable: false,
        density_kg_m3: 8000.0,
        edge_radius_mm: 0.3,
        edge_kind: "rolled/ground radius",
        min_wall_mm: 0.4,
        draft_deg: 0.0,
        parting_line: false,
        grain: Grain::Linear,
        micro: "anisotropic satin brushing along the grain",
        knobs: &[("grain", 0.6, "strength of the brushing lines")],
        src: &["hoffman13", "toolbox", "iso13715", "burley12"],
    },
    Finish {
        name: "brass",
        aliases: &["polished_brass"],
        label: "brass (turned, lightly polished)",
        process: Process::Machined,
        base_color: [0.887, 0.789, 0.434],
        metallic: 1.0,
        roughness: 0.22,
        roughness_span: (0.12, 0.38),
        ior: 1.5,
        transmission: 0.0,
        coat: 0.0,
        tintable: false,
        density_kg_m3: 8500.0,
        edge_radius_mm: 0.2,
        edge_kind: "machined chamfer",
        min_wall_mm: 0.5,
        draft_deg: 0.0,
        parting_line: false,
        grain: Grain::Circular,
        micro: "concentric turning marks, tarnish in recesses that grows with wear",
        knobs: &[("tool_marks", 0.4, "turning marks (0 polished … 1 rough-turned)"), ("tarnish", 0.2, "dark tarnish in recesses")],
        src: &["pbdb", "toolbox", "iso13715", "burley12"],
    },
    Finish {
        name: "copper",
        aliases: &["polished_copper"],
        label: "copper (polished)",
        process: Process::Rolled,
        base_color: [0.955, 0.638, 0.538],
        metallic: 1.0,
        roughness: 0.15,
        roughness_span: (0.08, 0.35),
        ior: 1.5,
        transmission: 0.0,
        coat: 0.0,
        tintable: false,
        density_kg_m3: 8960.0,
        edge_radius_mm: 0.3,
        edge_kind: "spun/rolled radius",
        min_wall_mm: 0.5,
        draft_deg: 0.0,
        parting_line: false,
        grain: Grain::Circular,
        micro: "spinning rings, oxidation patina in recesses with wear",
        knobs: &[("tarnish", 0.2, "brown oxidation")],
        src: &["hoffman13", "toolbox", "burley12"],
    },
    Finish {
        name: "phenolic_black",
        aliases: &["bakelite", "black_phenolic", "phenolic"],
        label: "black phenolic / bakelite (compression moulded)",
        process: Process::Moulded,
        base_color: [0.018, 0.017, 0.016],
        metallic: 0.0,
        roughness: 0.38,
        roughness_span: (0.25, 0.55),
        ior: 1.62,
        transmission: 0.0,
        coat: 0.0,
        tintable: false,
        density_kg_m3: 1350.0,
        edge_radius_mm: 0.5,
        edge_kind: "moulded radius",
        min_wall_mm: 1.5,
        draft_deg: 1.0,
        parting_line: true,
        grain: Grain::None,
        micro: "moulded satin skin with faint flow marks and a parting line",
        knobs: &[],
        src: &["matweb", "moulding", "burley12"],
    },
    Finish {
        name: "abs_matte",
        aliases: &["abs", "plastic_matte"],
        label: "ABS plastic, matte texture",
        process: Process::Moulded,
        base_color: [0.40, 0.40, 0.40],
        metallic: 0.0,
        roughness: 0.62,
        roughness_span: (0.50, 0.75),
        ior: 1.54,
        transmission: 0.0,
        coat: 0.0,
        tintable: true,
        density_kg_m3: 1050.0,
        edge_radius_mm: 0.4,
        edge_kind: "moulded radius",
        min_wall_mm: 0.8,
        draft_deg: 1.0,
        parting_line: true,
        grain: Grain::None,
        micro: "fine mould-texture stipple (VDI 3400-like) and a parting line",
        knobs: &[("texture", 0.5, "mould texture depth")],
        src: &["matweb", "moulding", "burley12"],
    },
    Finish {
        name: "abs_gloss",
        aliases: &["plastic_gloss", "gloss_plastic"],
        label: "ABS plastic, gloss",
        process: Process::Moulded,
        base_color: [0.40, 0.40, 0.40],
        metallic: 0.0,
        roughness: 0.14,
        roughness_span: (0.08, 0.25),
        ior: 1.54,
        transmission: 0.0,
        coat: 0.0,
        tintable: true,
        density_kg_m3: 1050.0,
        edge_radius_mm: 0.4,
        edge_kind: "moulded radius",
        min_wall_mm: 0.8,
        draft_deg: 1.0,
        parting_line: true,
        grain: Grain::None,
        micro: "polished-mould gloss with sink-mark waviness and a parting line",
        knobs: &[],
        src: &["matweb", "moulding", "burley12"],
    },
    Finish {
        name: "rubber",
        aliases: &["rubber_black", "epdm"],
        label: "black rubber (moulded)",
        process: Process::Moulded,
        base_color: [0.025, 0.025, 0.025],
        metallic: 0.0,
        roughness: 0.78,
        roughness_span: (0.65, 0.90),
        ior: 1.52,
        transmission: 0.0,
        coat: 0.0,
        tintable: true,
        density_kg_m3: 1150.0,
        edge_radius_mm: 0.5,
        edge_kind: "moulded radius",
        min_wall_mm: 1.0,
        draft_deg: 0.5,
        parting_line: true,
        grain: Grain::None,
        micro: "matte bloom, fine texture, greyish chalking on worn areas",
        knobs: &[],
        src: &["pbdb", "matweb", "burley12"],
    },
    Finish {
        name: "glazed_ceramic",
        aliases: &["ceramic", "porcelain", "stoneware_glazed"],
        label: "glazed ceramic (stoneware/porcelain)",
        process: Process::Fired,
        base_color: [0.80, 0.78, 0.74],
        metallic: 0.0,
        roughness: 0.06,
        roughness_span: (0.03, 0.12),
        ior: 1.50,
        transmission: 0.0,
        coat: 1.0,
        tintable: true,
        density_kg_m3: 2400.0,
        edge_radius_mm: 1.0,
        edge_kind: "glaze-rounded edge",
        min_wall_mm: 2.5,
        draft_deg: 0.0,
        parting_line: false,
        grain: Grain::None,
        micro: "glass glaze coat with slow waviness, glaze pooling (darker) in recesses, thinner on edges",
        knobs: &[("pooling", 0.5, "glaze pooling and colour breaking on edges")],
        src: &["matweb", "burley12"],
    },
    Finish {
        name: "clear_glass",
        aliases: &["glass"],
        label: "clear soda-lime glass",
        process: Process::Blown,
        base_color: [1.0, 1.0, 1.0],
        metallic: 0.0,
        roughness: 0.0,
        roughness_span: (0.0, 0.05),
        ior: 1.52,
        transmission: 1.0,
        coat: 0.0,
        tintable: false,
        density_kg_m3: 2500.0,
        edge_radius_mm: 1.0,
        edge_kind: "fire-polished edge",
        min_wall_mm: 1.5,
        draft_deg: 0.0,
        parting_line: false,
        grain: Grain::None,
        micro: "smooth; faint mould seams on pressed glass, scuffs with wear",
        knobs: &[],
        src: &["pbdb", "toolbox"],
    },
    Finish {
        name: "oak",
        aliases: &["wood_oak", "oiled_oak"],
        label: "oak, oiled",
        process: Process::Wood,
        base_color: [0.42, 0.27, 0.14],
        metallic: 0.0,
        roughness: 0.48,
        roughness_span: (0.35, 0.65),
        ior: 1.53,
        transmission: 0.0,
        coat: 0.0,
        tintable: false,
        density_kg_m3: 700.0,
        edge_radius_mm: 0.5,
        edge_kind: "sanded arris",
        min_wall_mm: 3.0,
        draft_deg: 0.0,
        parting_line: false,
        grain: Grain::Wood,
        micro: "straight fibres with growth rings and medullary ray flecks, open pores darker",
        knobs: &[("grain", 0.6, "contrast of rings and pores")],
        src: &["toolbox", "iso13715", "burley12"],
    },
    Finish {
        name: "painted_metal",
        aliases: &["paint", "enamel", "powder_coat"],
        label: "painted metal (enamel / powder coat)",
        process: Process::Painted,
        base_color: [0.05, 0.12, 0.35],
        metallic: 0.0,
        roughness: 0.30,
        roughness_span: (0.20, 0.45),
        ior: 1.50,
        transmission: 0.0,
        coat: 0.5,
        tintable: true,
        density_kg_m3: 7850.0,
        edge_radius_mm: 0.5,
        edge_kind: "rolled edge under paint",
        min_wall_mm: 0.6,
        draft_deg: 0.0,
        parting_line: false,
        grain: Grain::None,
        micro: "orange peel in the coat, chipped to bare metal on worn edges",
        knobs: &[("orange_peel", 0.4, "orange-peel waviness of the coat")],
        src: &["toolbox", "burley12"],
    },
];

/// Finds a finish by name or alias (case-insensitive, `-`/space as `_`).
pub fn find(name: &str) -> Option<&'static Finish> {
    let k = name.trim().to_ascii_lowercase().replace(['-', ' '], "_");
    FINISHES
        .iter()
        .find(|f| f.name == k || f.aliases.contains(&k.as_str()))
}

/// All knob names a finish accepts (common + its own).
pub fn knob_names(f: &Finish) -> Vec<&'static str> {
    COMMON_KNOBS
        .iter()
        .chain(f.knobs.iter())
        .map(|k| k.0)
        .collect()
}

/// The best constant-parameter approximation (base colour, metallic, roughness) for a renderer
/// without textures, and the reason it is only an estimate.
pub fn constant_approx(
    f: &Finish,
    knobs: &std::collections::BTreeMap<String, f64>,
    tint: Option<[f32; 3]>,
) -> ([f32; 3], f32, f32, String) {
    let wear = knobs.get("wear").copied().unwrap_or(0.0).clamp(0.0, 1.0) as f32;
    let fp = knobs
        .get("fingerprints")
        .copied()
        .unwrap_or(0.0)
        .clamp(0.0, 1.0) as f32;
    let (lo, hi) = f.roughness_span;
    // Wear moves the mean toward the middle of the span (polished parts dull, rough parts
    // burnish); fingerprints add a little haze.
    let mid = 0.5 * (lo + hi);
    let r = (f.roughness + (mid - f.roughness) * 0.6 * wear + 0.04 * fp).clamp(0.0, 1.0);
    let c = if f.tintable {
        tint.unwrap_or(f.base_color)
    } else {
        f.base_color
    };
    (
        c,
        f.metallic,
        r,
        format!(
            "finish '{}' as constant mean values: micro-structure ({}) not rendered",
            f.name, f.micro
        ),
    )
}
