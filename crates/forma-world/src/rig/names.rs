//! Stage 1 of role mapping: name normalisation, rig-family detection, per-family name
//! tables and generic token matching.
//!
//! Source marks used on every table (see `docs/world/research/`):
//! - [`Src::Verified`]: listed with a `[V]` mark in R3 §9.2 (convention table with sources:
//!   Mixamo↔Rigify gist, ARP docs, UE5 retarget template, VRM 1.0 spec).
//! - [`Src::Report`]: listed in R7 §4.2 / R3 §9.2 but marked `[R]` there (from the report
//!   author's memory, not checked against a file).
//! - [`Src::Memory`]: added in this module from memory; not in either report.
//!
//! Nothing here has been checked against real rig files in this repository. The name pass
//! is only ever one vote: the topology pass (`topo`) must agree before a role is mapped.

use std::collections::BTreeMap;

use crate::skeleton::RigDump;
use crate::skeleton::Role;

/// Rig families with built-in name tables.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum RigFamily {
    Mixamo,
    RigifyGenerated,
    RigifyMetarig,
    AutoRigPro,
    Unreal4,
    Unreal5,
    Vrm,
    MakeHuman,
    CharacterCreator,
    DazGenesis8,
    DazGenesis9,
    /// No family reached the detection threshold; names are matched by tokens only.
    Generic,
}

impl RigFamily {
    pub const KNOWN: [RigFamily; 11] = [
        RigFamily::Mixamo,
        RigFamily::RigifyGenerated,
        RigFamily::RigifyMetarig,
        RigFamily::AutoRigPro,
        RigFamily::Unreal4,
        RigFamily::Unreal5,
        RigFamily::Vrm,
        RigFamily::MakeHuman,
        RigFamily::CharacterCreator,
        RigFamily::DazGenesis8,
        RigFamily::DazGenesis9,
    ];

    /// Stable machine code (also accepted as `RigDump::family_hint`).
    pub fn code(self) -> &'static str {
        match self {
            RigFamily::Mixamo => "MIXAMO",
            RigFamily::RigifyGenerated => "RIGIFY_GENERATED",
            RigFamily::RigifyMetarig => "RIGIFY_METARIG",
            RigFamily::AutoRigPro => "AUTO_RIG_PRO",
            RigFamily::Unreal4 => "UNREAL4",
            RigFamily::Unreal5 => "UNREAL5",
            RigFamily::Vrm => "VRM",
            RigFamily::MakeHuman => "MAKEHUMAN",
            RigFamily::CharacterCreator => "CHARACTER_CREATOR",
            RigFamily::DazGenesis8 => "DAZ_G8",
            RigFamily::DazGenesis9 => "DAZ_G9",
            RigFamily::Generic => "GENERIC",
        }
    }

    pub fn from_code(code: &str) -> Option<RigFamily> {
        let c = code.trim().to_ascii_uppercase();
        RigFamily::KNOWN
            .into_iter()
            .chain([RigFamily::Generic])
            .find(|f| f.code() == c)
    }
}

/// Where a name-table entry comes from (see module docs).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Src {
    Verified,
    Report,
    Memory,
}

impl Src {
    pub fn tag(self) -> &'static str {
        match self {
            Src::Verified => "verified R3§9.2",
            Src::Report => "report-memory",
            Src::Memory => "memory",
        }
    }
}

/// Left-side or centre role; `{s}` expands to `l`/`r`, `{side}` to `left`/`right`.
type Template = (&'static str, Role, Src);

use Role as R;
use Src::{Memory as M, Report as P, Verified as V};

// Mixamo: R3 §9.2 Mixamo column is marked [V] (frnsys Mixamo↔Rigify gist).
// Chest/UpperChest split of Spine1/Spine2 is the R3 table's assignment.
const MIXAMO: &[Template] = &[
    ("hips", R::Hips, V),
    ("spine", R::Spine, V),
    ("spine1", R::Chest, V),
    ("spine2", R::UpperChest, V),
    ("neck", R::Neck, V),
    ("head", R::Head, V),
    ("{side}shoulder", R::LeftShoulder, V),
    ("{side}arm", R::LeftUpperArm, V),
    ("{side}forearm", R::LeftLowerArm, V),
    ("{side}hand", R::LeftHand, V),
    ("{side}upleg", R::LeftUpperLeg, V),
    ("{side}leg", R::LeftLowerLeg, V),
    ("{side}foot", R::LeftFoot, V),
    ("{side}toebase", R::LeftToes, V),
];

// Rigify generated deform bones: R3 §9.2 column marked [V/R]; entries the table itself
// marks [R] (hips = first spine bone, neck = spine.004, limb `.001` segments) are Report.
const RIGIFY_DEF: &[Template] = &[
    ("def-spine", R::Hips, P),
    ("def-spine.001", R::Spine, V),
    ("def-spine.002", R::Chest, V),
    ("def-spine.003", R::UpperChest, V),
    ("def-spine.004", R::Neck, P),
    ("def-spine.006", R::Head, V),
    ("def-shoulder.{s}", R::LeftShoulder, V),
    ("def-upper_arm.{s}", R::LeftUpperArm, P),
    ("def-forearm.{s}", R::LeftLowerArm, P),
    ("def-hand.{s}", R::LeftHand, V),
    ("def-thigh.{s}", R::LeftUpperLeg, P),
    ("def-shin.{s}", R::LeftLowerLeg, P),
    ("def-foot.{s}", R::LeftFoot, V),
    ("def-toe.{s}", R::LeftToes, V),
];

// Rigify metarig: R7 §4.2, all [R].
const RIGIFY_META: &[Template] = &[
    ("spine", R::Hips, P),
    ("spine.001", R::Spine, P),
    ("spine.002", R::Chest, P),
    ("spine.003", R::UpperChest, P),
    ("spine.004", R::Neck, P),
    ("spine.006", R::Head, P),
    ("shoulder.{s}", R::LeftShoulder, P),
    ("upper_arm.{s}", R::LeftUpperArm, P),
    ("forearm.{s}", R::LeftLowerArm, P),
    ("hand.{s}", R::LeftHand, P),
    ("thigh.{s}", R::LeftUpperLeg, P),
    ("shin.{s}", R::LeftLowerLeg, P),
    ("foot.{s}", R::LeftFoot, P),
    ("toe.{s}", R::LeftToes, P),
];

// Auto-Rig Pro deform bones: R3 §9.2 ARP column; [V] where that table marks it.
const ARP: &[Template] = &[
    ("root.x", R::Hips, P),
    ("spine_01.x", R::Spine, P),
    ("spine_02.x", R::Chest, P),
    ("spine_03.x", R::UpperChest, P),
    ("neck.x", R::Neck, P),
    ("head.x", R::Head, P),
    ("shoulder.{s}", R::LeftShoulder, P),
    ("arm_stretch.{s}", R::LeftUpperArm, P),
    ("forearm_stretch.{s}", R::LeftLowerArm, V),
    ("hand.{s}", R::LeftHand, P),
    ("thigh_stretch.{s}", R::LeftUpperLeg, V),
    ("leg_stretch.{s}", R::LeftLowerLeg, V),
    ("foot.{s}", R::LeftFoot, V),
    ("toes_01.{s}", R::LeftToes, V),
];

// Unreal Mannequin, UE5 naming: R3 §9.2 UE5 column [V] (retarget template).
const UE5: &[Template] = &[
    ("pelvis", R::Hips, V),
    ("spine_01", R::Spine, V),
    ("spine_03", R::Chest, V),
    ("spine_05", R::UpperChest, V),
    ("neck_01", R::Neck, V),
    ("head", R::Head, V),
    ("clavicle_{s}", R::LeftShoulder, V),
    ("upperarm_{s}", R::LeftUpperArm, V),
    ("lowerarm_{s}", R::LeftLowerArm, V),
    ("hand_{s}", R::LeftHand, V),
    ("thigh_{s}", R::LeftUpperLeg, V),
    ("calf_{s}", R::LeftLowerLeg, V),
    ("foot_{s}", R::LeftFoot, V),
    ("ball_{s}", R::LeftToes, V),
];

// Unreal Mannequin, UE4 naming (three spine bones): R7 §4.2 [R]; the chest split is memory.
const UE4: &[Template] = &[
    ("pelvis", R::Hips, P),
    ("spine_01", R::Spine, P),
    ("spine_02", R::Chest, M),
    ("spine_03", R::UpperChest, M),
    ("neck_01", R::Neck, P),
    ("head", R::Head, P),
    ("clavicle_{s}", R::LeftShoulder, P),
    ("upperarm_{s}", R::LeftUpperArm, P),
    ("lowerarm_{s}", R::LeftLowerArm, P),
    ("hand_{s}", R::LeftHand, P),
    ("thigh_{s}", R::LeftUpperLeg, P),
    ("calf_{s}", R::LeftLowerLeg, P),
    ("foot_{s}", R::LeftFoot, P),
    ("ball_{s}", R::LeftToes, P),
];

// VRoid `J_Bip_*` bone names: R7 §4.2 [R]. (VRM *role* names are [V] in R3 but they are
// role names, not bone names; bones literally named `leftUpperArm` hit the token matcher.)
const VRM: &[Template] = &[
    ("j_bip_c_hips", R::Hips, P),
    ("j_bip_c_spine", R::Spine, P),
    ("j_bip_c_chest", R::Chest, P),
    ("j_bip_c_upperchest", R::UpperChest, P),
    ("j_bip_c_neck", R::Neck, P),
    ("j_bip_c_head", R::Head, P),
    ("j_bip_{s}_shoulder", R::LeftShoulder, P),
    ("j_bip_{s}_upperarm", R::LeftUpperArm, P),
    ("j_bip_{s}_lowerarm", R::LeftLowerArm, P),
    ("j_bip_{s}_hand", R::LeftHand, P),
    ("j_bip_{s}_upperleg", R::LeftUpperLeg, P),
    ("j_bip_{s}_lowerleg", R::LeftLowerLeg, P),
    ("j_bip_{s}_foot", R::LeftFoot, P),
    ("j_bip_{s}_toebase", R::LeftToes, P),
];

// MakeHuman / MPFB default skeleton: R7 §4.2 [R] (R7 itself calls the hips ambiguous);
// spine index → role is memory.
const MAKEHUMAN: &[Template] = &[
    ("root", R::Hips, M),
    ("spine05", R::Spine, M),
    ("neck01", R::Neck, P),
    ("head", R::Head, P),
    ("clavicle.{s}", R::LeftShoulder, P),
    ("upperarm01.{s}", R::LeftUpperArm, P),
    ("lowerarm01.{s}", R::LeftLowerArm, P),
    ("wrist.{s}", R::LeftHand, P),
    ("upperleg01.{s}", R::LeftUpperLeg, P),
    ("lowerleg01.{s}", R::LeftLowerLeg, P),
    ("foot.{s}", R::LeftFoot, P),
    ("toe1-1.{s}", R::LeftToes, P),
];

// Character Creator 3/4: R7 §4.2 [R].
const CC: &[Template] = &[
    ("cc_base_hip", R::Hips, P),
    ("cc_base_waist", R::Spine, P),
    ("cc_base_spine01", R::Chest, P),
    ("cc_base_spine02", R::UpperChest, P),
    ("cc_base_necktwist01", R::Neck, P),
    ("cc_base_head", R::Head, P),
    ("cc_base_{s}_clavicle", R::LeftShoulder, P),
    ("cc_base_{s}_upperarm", R::LeftUpperArm, P),
    ("cc_base_{s}_forearm", R::LeftLowerArm, P),
    ("cc_base_{s}_hand", R::LeftHand, P),
    ("cc_base_{s}_thigh", R::LeftUpperLeg, P),
    ("cc_base_{s}_calf", R::LeftLowerLeg, P),
    ("cc_base_{s}_foot", R::LeftFoot, P),
    ("cc_base_{s}_toebase", R::LeftToes, P),
];

// Daz Genesis 8: R7 §4.2 [R].
const DAZ8: &[Template] = &[
    ("hip", R::Hips, P),
    ("abdomenlower", R::Spine, P),
    ("chestlower", R::Chest, P),
    ("chestupper", R::UpperChest, P),
    ("necklower", R::Neck, P),
    ("head", R::Head, P),
    ("{s}collar", R::LeftShoulder, P),
    ("{s}shldrbend", R::LeftUpperArm, P),
    ("{s}forearmbend", R::LeftLowerArm, P),
    ("{s}hand", R::LeftHand, P),
    ("{s}thighbend", R::LeftUpperLeg, P),
    ("{s}shin", R::LeftLowerLeg, P),
    ("{s}foot", R::LeftFoot, P),
    ("{s}toe", R::LeftToes, P),
];

// Daz Genesis 9: R7 §4.2 [R]; spine index → role is memory.
const DAZ9: &[Template] = &[
    ("hip", R::Hips, P),
    ("spine1", R::Spine, P),
    ("spine3", R::Chest, M),
    ("spine4", R::UpperChest, M),
    ("neck1", R::Neck, P),
    ("head", R::Head, P),
    ("{s}_shoulder", R::LeftShoulder, P),
    ("{s}_upperarm", R::LeftUpperArm, P),
    ("{s}_forearm", R::LeftLowerArm, P),
    ("{s}_hand", R::LeftHand, P),
    ("{s}_thigh", R::LeftUpperLeg, P),
    ("{s}_shin", R::LeftLowerLeg, P),
    ("{s}_foot", R::LeftFoot, P),
    ("{s}_toes", R::LeftToes, P),
];

fn templates(f: RigFamily) -> &'static [Template] {
    match f {
        RigFamily::Mixamo => MIXAMO,
        RigFamily::RigifyGenerated => RIGIFY_DEF,
        RigFamily::RigifyMetarig => RIGIFY_META,
        RigFamily::AutoRigPro => ARP,
        RigFamily::Unreal4 => UE4,
        RigFamily::Unreal5 => UE5,
        RigFamily::Vrm => VRM,
        RigFamily::MakeHuman => MAKEHUMAN,
        RigFamily::CharacterCreator => CC,
        RigFamily::DazGenesis8 => DAZ8,
        RigFamily::DazGenesis9 => DAZ9,
        RigFamily::Generic => &[],
    }
}

/// Mirror a left-side role to the right side (centre roles unchanged).
pub fn mirror(role: Role) -> Role {
    match role {
        R::LeftShoulder => R::RightShoulder,
        R::LeftUpperArm => R::RightUpperArm,
        R::LeftLowerArm => R::RightLowerArm,
        R::LeftHand => R::RightHand,
        R::LeftUpperLeg => R::RightUpperLeg,
        R::LeftLowerLeg => R::RightLowerLeg,
        R::LeftFoot => R::RightFoot,
        R::LeftToes => R::RightToes,
        R::RightShoulder => R::LeftShoulder,
        R::RightUpperArm => R::LeftUpperArm,
        R::RightLowerArm => R::LeftLowerArm,
        R::RightHand => R::LeftHand,
        R::RightUpperLeg => R::LeftUpperLeg,
        R::RightLowerLeg => R::LeftLowerLeg,
        R::RightFoot => R::LeftFoot,
        R::RightToes => R::LeftToes,
        other => other,
    }
}

/// Character side of a role, if it has one.
pub fn side_of(role: Role) -> Option<Side> {
    match role {
        R::LeftShoulder
        | R::LeftUpperArm
        | R::LeftLowerArm
        | R::LeftHand
        | R::LeftUpperLeg
        | R::LeftLowerLeg
        | R::LeftFoot
        | R::LeftToes => Some(Side::Left),
        R::RightShoulder
        | R::RightUpperArm
        | R::RightLowerArm
        | R::RightHand
        | R::RightUpperLeg
        | R::RightLowerLeg
        | R::RightFoot
        | R::RightToes => Some(Side::Right),
        _ => None,
    }
}

/// Expanded table: normalised bone name → (role, source).
pub fn table(f: RigFamily) -> BTreeMap<String, (Role, Src)> {
    let mut out = BTreeMap::new();
    for &(t, role, src) in templates(f) {
        if t.contains("{s}") || t.contains("{side}") {
            for (s, side, r) in [("l", "left", role), ("r", "right", mirror(role))] {
                let name = t.replace("{side}", side).replace("{s}", s);
                out.insert(name, (r, src));
            }
        } else {
            out.insert(t.to_string(), (role, src));
        }
    }
    out
}

/// Lower-case, strip a namespace up to the last `:` and a `mixamorig<N>_` prefix.
pub fn normalize(name: &str) -> String {
    let lower = name.to_lowercase();
    let base = match lower.rfind(':') {
        Some(i) => &lower[i + 1..],
        None => lower.as_str(),
    };
    if let Some(rest) = base.strip_prefix("mixamorig") {
        let rest = rest.trim_start_matches(|c: char| c.is_ascii_digit());
        if let Some(r) = rest.strip_prefix('_') {
            return r.to_string();
        }
    }
    base.to_string()
}

/// Split a bone name into lower-case tokens on separators, camelCase and digit boundaries.
pub fn tokens(name: &str) -> Vec<String> {
    let base = match name.rfind(':') {
        Some(i) => &name[i + 1..],
        None => name,
    };
    let mut out = Vec::new();
    for piece in base.split(|c: char| !c.is_alphanumeric()) {
        if piece.is_empty() {
            continue;
        }
        let chars: Vec<char> = piece.chars().collect();
        let mut cur = String::new();
        for (i, &c) in chars.iter().enumerate() {
            if i > 0 {
                let p = chars[i - 1];
                let next_lower = chars.get(i + 1).is_some_and(|n| n.is_lowercase());
                let boundary = (p.is_lowercase() && c.is_uppercase())
                    || (p.is_alphabetic() && c.is_ascii_digit())
                    || (p.is_ascii_digit() && c.is_alphabetic())
                    || (p.is_uppercase() && c.is_uppercase() && next_lower);
                if boundary && !cur.is_empty() {
                    out.push(cur.to_lowercase());
                    cur.clear();
                }
            }
            cur.push(c);
        }
        if !cur.is_empty() {
            out.push(cur.to_lowercase());
        }
    }
    out
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Side {
    Left,
    Right,
}

/// Coarse class from generic tokens, before side and spine-order resolution.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GClass {
    Hips,
    SpineLike,
    Chest,
    UpperChest,
    Neck,
    Head,
    Shoulder,
    UpperArm,
    LowerArm,
    Hand,
    UpperLeg,
    LowerLeg,
    Foot,
    Toes,
}

/// Tokens that mark a bone as not a role target (helpers, controls, twist/segment
/// bones, fingers, face, secondary/physics bones). From memory.
const EXCLUDE: &[&str] = &[
    "twist",
    "roll",
    "ik",
    "fk",
    "pole",
    "target",
    "tgt",
    "mch",
    "org",
    "ctrl",
    "ctl",
    "control",
    "end",
    "nub",
    "tip",
    "helper",
    "corrective",
    "jiggle",
    "thumb",
    "index",
    "middle",
    "ring",
    "pinky",
    "little",
    "finger",
    "f",
    "palm",
    "carpal",
    "metacarpal",
    "eye",
    "jaw",
    "tongue",
    "teeth",
    "breast",
    "bust",
    "hair",
    "skirt",
    "sec",
    "adj",
    "prop",
    "weapon",
    "gun",
    "tweak",
    "parent",
    "socket",
    "pivot",
    "vis",
];

/// Prefix/namespace tokens with no meaning for the role.
const NOISE: &[&str] = &["def", "j", "bip", "cc", "base", "rl", "mixamorig", "x", "c"];

const LEFT: &[&str] = &["l", "left", "lft", "lf"];
const RIGHT: &[&str] = &["r", "right", "rgt", "rt"];

/// Generic token classification: `(class, side, segment index)`. `None` for bones that
/// are excluded or carry no recognisable role word.
pub fn classify(name: &str) -> Option<(GClass, Option<Side>, u32)> {
    let toks = tokens(name);
    // ARP controllers start with `c_`.
    if toks.first().is_some_and(|t| t == "c") && name.to_lowercase().starts_with("c_") {
        return None;
    }
    if toks.iter().any(|t| EXCLUDE.contains(&t.as_str())) {
        return None;
    }
    let mut side = None;
    let mut index = None;
    let mut stem = String::new();
    for t in &toks {
        if LEFT.contains(&t.as_str()) {
            side = if side == Some(Side::Right) {
                None
            } else {
                Some(Side::Left)
            };
        } else if RIGHT.contains(&t.as_str()) {
            side = if side == Some(Side::Left) {
                None
            } else {
                Some(Side::Right)
            };
        } else if t.chars().all(|c| c.is_ascii_digit()) {
            if index.is_none() {
                index = t.parse::<u32>().ok();
            }
        } else if !NOISE.contains(&t.as_str()) {
            stem.push_str(t);
        }
    }
    let has = |pats: &[&str]| pats.iter().any(|p| stem.contains(p));
    let class = if has(&["upperchest"]) {
        GClass::UpperChest
    } else if has(&["chest"]) {
        GClass::Chest
    } else if has(&["forearm", "lowerarm", "loarm", "elbow"]) {
        GClass::LowerArm
    } else if has(&["upperarm", "uparm", "shldr"]) {
        GClass::UpperArm
    } else if has(&["clavicle", "clav", "collar", "shoulder"]) {
        GClass::Shoulder
    } else if has(&["hand", "wrist"]) {
        GClass::Hand
    } else if has(&["thigh", "upleg", "upperleg"]) {
        GClass::UpperLeg
    } else if has(&["calf", "shin", "lowerleg", "knee"]) {
        GClass::LowerLeg
    } else if has(&["foot", "ankle"]) {
        GClass::Foot
    } else if has(&["toe", "ball"]) {
        GClass::Toes
    } else if has(&["arm"]) {
        GClass::UpperArm
    } else if has(&["leg"]) {
        GClass::LowerLeg
    } else if has(&["neck"]) {
        GClass::Neck
    } else if has(&["head"]) {
        GClass::Head
    } else if has(&["hip", "pelvis"]) {
        GClass::Hips
    } else if has(&["spine", "abdomen", "waist"]) {
        GClass::SpineLike
    } else {
        return None;
    };
    Some((class, side, index.unwrap_or(0)))
}

/// Role for a generic class with side; `None` when a side is required but missing, or a
/// centre class carries a side (e.g. MakeHuman `pelvis.L`).
pub fn class_role(class: GClass, side: Option<Side>) -> Option<Role> {
    let l = |left: Role| match side {
        Some(Side::Left) => Some(left),
        Some(Side::Right) => Some(mirror(left)),
        None => None,
    };
    let c = |role: Role| if side.is_none() { Some(role) } else { None };
    match class {
        GClass::Hips => c(R::Hips),
        GClass::SpineLike => c(R::Spine),
        GClass::Chest => c(R::Chest),
        GClass::UpperChest => c(R::UpperChest),
        GClass::Neck => c(R::Neck),
        GClass::Head => c(R::Head),
        GClass::Shoulder => l(R::LeftShoulder),
        GClass::UpperArm => l(R::LeftUpperArm),
        GClass::LowerArm => l(R::LeftLowerArm),
        GClass::Hand => l(R::LeftHand),
        GClass::UpperLeg => l(R::LeftUpperLeg),
        GClass::LowerLeg => l(R::LeftLowerLeg),
        GClass::Foot => l(R::LeftFoot),
        GClass::Toes => l(R::LeftToes),
    }
}

/// Family scores in `KNOWN` order: fraction of the family's table found among `names`.
pub fn family_scores(dump: &RigDump) -> Vec<(RigFamily, f64)> {
    let names: std::collections::BTreeSet<String> =
        dump.bones.iter().map(|b| normalize(&b.name)).collect();
    let mixamo_prefix = dump
        .bones
        .iter()
        .any(|b| b.name.to_lowercase().starts_with("mixamorig"));
    let hint = dump.family_hint.as_deref().and_then(RigFamily::from_code);
    RigFamily::KNOWN
        .into_iter()
        .map(|f| {
            let t = table(f);
            let hits = t.keys().filter(|k| names.contains(*k)).count();
            let mut s = hits as f64 / t.len().max(1) as f64;
            if f == RigFamily::Mixamo && mixamo_prefix {
                s = (s + 0.1).min(1.0);
            }
            if hint == Some(f) && s >= 0.3 {
                s = (s + 0.15).min(1.0);
            }
            (f, s)
        })
        .collect()
}

/// Detected family and its score; `Generic` when nothing reaches 0.6.
pub fn detect_family(dump: &RigDump) -> (RigFamily, f64, Vec<(RigFamily, f64)>) {
    let scores = family_scores(dump);
    let mut best = (RigFamily::Generic, 0.0);
    for &(f, s) in &scores {
        if s > best.1 + 1e-12 {
            best = (f, s);
        }
    }
    // UE4 and UE5 tables overlap; spine_05 decides.
    if matches!(best.0, RigFamily::Unreal4 | RigFamily::Unreal5) {
        let has5 = dump.bones.iter().any(|b| normalize(&b.name) == "spine_05");
        let f = if has5 {
            RigFamily::Unreal5
        } else {
            RigFamily::Unreal4
        };
        let s = scores.iter().find(|x| x.0 == f).map_or(best.1, |x| x.1);
        best = (f, s.max(best.1));
    }
    if best.1 < 0.6 {
        return (RigFamily::Generic, best.1, scores);
    }
    (best.0, best.1, scores)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tokenizer_and_classes() {
        assert_eq!(tokens("mixamorig:LeftUpLeg"), ["left", "up", "leg"]);
        assert_eq!(tokens("lShldrBend"), ["l", "shldr", "bend"]);
        assert_eq!(
            tokens("J_Bip_L_UpperArm"),
            ["j", "bip", "l", "upper", "arm"]
        );
        assert_eq!(tokens("DEF-thigh.L.001"), ["def", "thigh", "l", "001"]);
        let role = |n: &str| classify(n).and_then(|(c, s, _)| class_role(c, s));
        assert_eq!(role("mixamorig:LeftUpLeg"), Some(Role::LeftUpperLeg));
        assert_eq!(role("mixamorig:RightLeg"), Some(Role::RightLowerLeg));
        assert_eq!(role("upperarm_l"), Some(Role::LeftUpperArm));
        assert_eq!(role("lForearmBend"), Some(Role::LeftLowerArm));
        assert_eq!(role("calf_r"), Some(Role::RightLowerLeg));
        assert_eq!(role("upperarm_twist_01_l"), None);
        assert_eq!(role("ik_foot_l"), None);
        assert_eq!(role("c_thigh_fk.l"), None);
        assert_eq!(role("ORG-thigh.L"), None);
        assert_eq!(role("pelvis.L"), None);
        assert_eq!(role("Bone.003"), None);
        assert_eq!(normalize("mixamorig1:Spine2"), "spine2");
        assert_eq!(normalize("mixamorig_Hips"), "hips");
        assert_eq!(
            table(RigFamily::Mixamo)["rightforearm"].0,
            Role::RightLowerArm
        );
    }
}
