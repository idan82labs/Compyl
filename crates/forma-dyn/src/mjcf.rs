//! MJCF loader (the subset public robot models need), compiled to a [`Model`] with MuJoCo's
//! semantics so that the result can be compared array by array against MuJoCo's compiler.
//!
//! **Supported** (anything else fails loudly with the file, line and element):
//! * `<include file>` (recursive), `<compiler>` (`angle`, `eulerseq`, `autolimits`,
//!   `inertiafromgeom`, `inertiagrouprange`, `boundmass`, `boundinertia`, `settotalmass`;
//!   `meshdir`/`assetdir`/`strippath` locate mesh files; `texturedir` is accepted, unused);
//! * `<option>` (`timestep`, `gravity`, `integrator` = Euler | RK4 | implicitfast;
//!   `<flag>` disable switches; contact-solver attributes are recorded as ignored;
//!   non-zero `density`, `viscosity` or `wind` fail);
//! * `<default>` classes with nesting, `class` and `childclass`;
//! * `<worldbody>` with `<body>` (`pos`, `quat`/`axisangle`/`euler`/`xyaxes`/`zaxis`,
//!   `childclass`, `gravcomp`), `<frame>`, `<inertial>` (`diaginertia` or `fullinertia`),
//!   `<joint>` (free, ball, slide, hinge; several per body), `<freejoint>`, `<geom>` (the
//!   collision-geometry contract of [`crate::geom`]; primitive shapes also supply inertia
//!   when a body has no `<inertial>`), `<site>`; `<camera>` and `<light>` are skipped;
//! * `<tendon><fixed>`; `<actuator>`: `general` (gain fixed/affine, bias none/affine, dyn
//!   none/integrator/filter/filterexact), `motor`, `position` (kp, kv, dampratio, timeconst,
//!   inheritrange), `velocity`, `intvelocity`, `damper`, on hinge/slide joints or fixed tendons;
//! * `<equality>`: `connect`, `weld`, `joint` (polynomial); `<keyframe><key>`;
//! * `<asset><mesh>` and `<contact>` (`pair`, `exclude`) as described in [`crate::geom`];
//! * `<sensor>`, `<visual>`, `<statistic>`, `<size>`, `<asset><texture|material>` are read and
//!   recorded in [`Model::ignored`].
//!
//! **Fails loudly:** mesh-derived inertia, spatial tendons, muscles, adhesion,
//! PID/DC-motor/orientation actuators, site/body/slider-crank transmissions, ball-joint
//! transmissions, mocap bodies, `replicate`/`composite`/`flexcomp`/`attach`/plugins, fluid
//! forces, tendon equalities, unknown attributes on supported elements, and non-default values
//! of dynamics attributes this slice does not implement (polynomial springs/dampers, actuator
//! armature or damping, joint gravity compensation by actuators, `alignfree`, shell inertia,
//! a limited tendon `actuatorfrcrange`), and a moving body whose mass or inertia is below 1e-15
//! with no jointless descendant to supply it (MuJoCo rejects that model too).

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use crate::constraint::{Constraint, ConstraintKind, Coupling};
use crate::math::{
    self, axis_angle_quat, cross, mat2quat, mul_quat, normalize3, normalize4, quat2mat, quat_z2vec,
    rot_vec_quat, Quat, V3,
};
use crate::model::{
    Actuator, BiasType, Body, ContactExclude, ContactPair, ContactProfile, Dof, DynType, GainType,
    Geom, GeomType, Integrator, Joint, JointType, Keyframe, MeshAsset, Model, Options, Site,
    Tendon, Transmission,
};
use crate::xml::{self, Element};
use crate::{DynError, Result};

/// Load an MJCF file (with its includes), unspecified contact parameters from
/// [`ContactProfile::forma`] (the engine default).
pub fn load_file(path: impl AsRef<Path>) -> Result<Model> {
    load_file_with(path, &ContactProfile::forma())
}

/// [`load_file`] with the contact defaults of `profile` (e.g.
/// [`ContactProfile::mujoco_defaults`] for parity with MuJoCo).
pub fn load_file_with(path: impl AsRef<Path>, profile: &ContactProfile) -> Result<Model> {
    let path = path.as_ref();
    let text = std::fs::read_to_string(path)
        .map_err(|e| DynError::Io(format!("{}: {e}", path.display())))?;
    let dir = path.parent().map(Path::to_path_buf).unwrap_or_default();
    load_str_in(&text, &path.display().to_string(), &dir, profile)
}

/// Load MJCF from a string; `<include>` paths are resolved against the working directory.
/// Unspecified contact parameters come from [`ContactProfile::forma`].
pub fn load_str(text: &str) -> Result<Model> {
    load_str_with(text, &ContactProfile::forma())
}

/// [`load_str`] with the contact defaults of `profile`.
pub fn load_str_with(text: &str, profile: &ContactProfile) -> Result<Model> {
    load_str_in(text, "<string>", Path::new("."), profile)
}

fn load_str_in(text: &str, name: &str, dir: &Path, profile: &ContactProfile) -> Result<Model> {
    let mut root = xml::parse(text, name)?;
    if root.name != "mujoco" {
        return Err(err(&root, "root element must be <mujoco>"));
    }
    expand_includes(&mut root, dir, 0)?;
    let mut c = Compiler::new(&root)?;
    c.dir = dir.to_path_buf();
    c.profile = *profile;
    c.compile(&root)
}

/// Order geoms as MuJoCo does (grouped by body, bodies in depth-first order, document order
/// within a body) and fill `body_geoms`.
fn sort_geoms(model: &mut Model) {
    model.geoms.sort_by_key(|g| g.body); // stable: document order within a body
    model.body_geoms = vec![(0, 0); model.bodies.len()];
    for (i, g) in model.geoms.iter().enumerate() {
        let e = &mut model.body_geoms[g.body];
        if e.1 == 0 {
            e.0 = i;
        }
        e.1 += 1;
    }
    for (b, e) in model.body_geoms.iter_mut().enumerate() {
        if e.1 == 0 {
            // MuJoCo's body_geomadr is −1 for bodies without geoms; keep the next index
            e.0 = model
                .geoms
                .iter()
                .position(|g| g.body > b)
                .unwrap_or(model.geoms.len());
        }
    }
}

fn err(el: &Element, msg: &str) -> DynError {
    DynError::Unsupported(format!("MJCF line {} <{}>: {msg}", el.line, el.name))
}

fn expand_includes(el: &mut Element, dir: &Path, depth: usize) -> Result<()> {
    if depth > 16 {
        return Err(err(el, "include depth exceeds 16"));
    }
    let mut out = Vec::with_capacity(el.children.len());
    for mut c in std::mem::take(&mut el.children) {
        if c.name == "include" {
            let file = c
                .attr("file")
                .ok_or_else(|| err(&c, "include without file"))?;
            let p: PathBuf = dir.join(file);
            let text = std::fs::read_to_string(&p)
                .map_err(|e| DynError::Io(format!("{}: {e}", p.display())))?;
            let mut inc = xml::parse(&text, &p.display().to_string())?;
            if inc.name != "mujoco" {
                return Err(err(&inc, "included file must have a <mujoco> root"));
            }
            let sub = p.parent().map(Path::to_path_buf).unwrap_or_default();
            expand_includes(&mut inc, &sub, depth + 1)?;
            out.extend(inc.children);
        } else {
            expand_includes(&mut c, dir, depth)?;
            out.push(c);
        }
    }
    el.children = out;
    Ok(())
}

// ---------------------------------------------------------------------------------------------
// attribute helpers

type Attrs = BTreeMap<String, String>;

fn parse_f64s(el: &Element, key: &str, s: &str) -> Result<Vec<f64>> {
    s.split_whitespace()
        .map(|t| {
            t.parse::<f64>()
                .map_err(|_| err(el, &format!("attribute '{key}': cannot read number '{t}'")))
        })
        .collect()
}

struct A<'a> {
    el: &'a Element,
    map: Attrs,
}

impl<'a> A<'a> {
    fn get(&self, k: &str) -> Option<&str> {
        self.map.get(k).map(String::as_str)
    }
    fn has(&self, k: &str) -> bool {
        self.map.contains_key(k)
    }
    fn f(&self, k: &str, def: f64) -> Result<f64> {
        match self.get(k) {
            None => Ok(def),
            Some(s) => {
                let v = parse_f64s(self.el, k, s)?;
                if v.len() != 1 {
                    return Err(err(self.el, &format!("attribute '{k}' needs one number")));
                }
                Ok(v[0])
            }
        }
    }
    fn i(&self, k: &str, def: i32) -> Result<i32> {
        match self.get(k) {
            None => Ok(def),
            Some(s) => s
                .trim()
                .parse::<i32>()
                .map_err(|_| err(self.el, &format!("attribute '{k}': not an integer"))),
        }
    }
    /// Exactly `n` numbers.
    fn vn<const N: usize>(&self, k: &str) -> Result<Option<[f64; N]>> {
        match self.get(k) {
            None => Ok(None),
            Some(s) => {
                let v = parse_f64s(self.el, k, s)?;
                if v.len() != N {
                    return Err(err(
                        self.el,
                        &format!("attribute '{k}' needs {N} numbers, got {}", v.len()),
                    ));
                }
                let mut a = [0.0; N];
                a.copy_from_slice(&v);
                Ok(Some(a))
            }
        }
    }
    /// Up to `max` numbers, overwriting the prefix of `into` (MuJoCo's partial vectors).
    fn prefix(&self, k: &str, into: &mut [f64]) -> Result<bool> {
        match self.get(k) {
            None => Ok(false),
            Some(s) => {
                let v = parse_f64s(self.el, k, s)?;
                if v.len() > into.len() {
                    return Err(err(self.el, &format!("attribute '{k}' has too much data")));
                }
                into[..v.len()].copy_from_slice(&v);
                Ok(true)
            }
        }
    }
    fn b(&self, k: &str, def: bool) -> Result<bool> {
        match self.get(k) {
            None => Ok(def),
            Some("true") => Ok(true),
            Some("false") => Ok(false),
            Some(o) => Err(err(
                self.el,
                &format!("attribute '{k}': '{o}' is not true/false"),
            )),
        }
    }
    /// `auto` / `true` / `false` → `None` / `Some(true)` / `Some(false)`.
    fn tri(&self, k: &str) -> Result<Option<bool>> {
        match self.get(k) {
            None | Some("auto") => Ok(None),
            Some("true") => Ok(Some(true)),
            Some("false") => Ok(Some(false)),
            Some(o) => Err(err(
                self.el,
                &format!("attribute '{k}': '{o}' is not auto/true/false"),
            )),
        }
    }
    /// Fail on any attribute not in `known`.
    fn check(&self, known: &[&str]) -> Result<()> {
        for k in self.map.keys() {
            if !known.contains(&k.as_str()) {
                return Err(err(self.el, &format!("unsupported attribute '{k}'")));
            }
        }
        Ok(())
    }
    /// Fail if `k` is present with a value other than the accepted defaults.
    fn require_default(&self, k: &str, ok: &[&str]) -> Result<()> {
        if let Some(v) = self.get(k) {
            let norm = v.split_whitespace().collect::<Vec<_>>().join(" ");
            if !ok.iter().any(|o| *o == norm) {
                return Err(err(
                    self.el,
                    &format!("attribute '{k}'='{v}' is not supported in this slice"),
                ));
            }
        }
        Ok(())
    }
}

// Attribute lists. "Accepted" attributes that do not affect the smooth dynamics (appearance,
// contact parameters for the later contact solver, user data) are listed so that typos and
// unsupported features still fail.
const ORIENT: &[&str] = &["quat", "axisangle", "euler", "xyaxes", "zaxis"];
const BODY_ATTRS: &[&str] = &[
    "name",
    "pos",
    "quat",
    "axisangle",
    "euler",
    "xyaxes",
    "zaxis",
    "childclass",
    "gravcomp",
    "user",
    "mocap",
    "sleep",
];
const JOINT_ATTRS: &[&str] = &[
    "name",
    "class",
    "type",
    "pos",
    "axis",
    "range",
    "limited",
    "ref",
    "springref",
    "stiffness",
    "damping",
    "armature",
    "frictionloss",
    "solreflimit",
    "solimplimit",
    "solreffriction",
    "solimpfriction",
    "margin",
    "group",
    "user",
    "actuatorfrclimited",
    "actuatorfrcrange",
    "actuatorgravcomp",
    "stiffnesspoly",
    "dampingpoly",
];
const GEOM_ATTRS: &[&str] = &[
    "name",
    "class",
    "type",
    "size",
    "fromto",
    "pos",
    "quat",
    "axisangle",
    "euler",
    "xyaxes",
    "zaxis",
    "mass",
    "density",
    "group",
    "contype",
    "conaffinity",
    "mesh",
    "material",
    "rgba",
    "friction",
    "condim",
    "priority",
    "solref",
    "solimp",
    "adhesion",
    "surfacevel",
    "margin",
    "gap",
    "hfield",
    "user",
    "shellinertia",
    "fluidshape",
    "fluidcoef",
    "fitscale",
];
const SITE_ATTRS: &[&str] = &[
    "name",
    "class",
    "type",
    "size",
    "fromto",
    "pos",
    "quat",
    "axisangle",
    "euler",
    "xyaxes",
    "zaxis",
    "material",
    "rgba",
    "group",
    "user",
];
const INERTIAL_ATTRS: &[&str] = &[
    "pos",
    "quat",
    "axisangle",
    "euler",
    "xyaxes",
    "zaxis",
    "mass",
    "diaginertia",
    "fullinertia",
];
const ACT_ATTRS: &[&str] = &[
    "name",
    "class",
    "group",
    "ctrllimited",
    "forcelimited",
    "actlimited",
    "ctrlrange",
    "forcerange",
    "actrange",
    "lengthrange",
    "gear",
    "joint",
    "tendon",
    "user",
    "actearly",
    "actdim",
    "dyntype",
    "gaintype",
    "biastype",
    "dynprm",
    "gainprm",
    "biasprm",
    "kp",
    "kv",
    "dampratio",
    "timeconst",
    "inheritrange",
    "armature",
    "damping",
    "dampingpoly",
    "jointinparent",
    "site",
    "body",
    "cranksite",
    "slidersite",
    "refsite",
    "cranklength",
    "nsample",
    "interp",
    "delay",
];
const TENDON_ATTRS: &[&str] = &[
    "name",
    "class",
    "stiffness",
    "damping",
    "springlength",
    "range",
    "limited",
    "frictionloss",
    "armature",
    "margin",
    "solreflimit",
    "solimplimit",
    "solreffriction",
    "solimpfriction",
    "group",
    "user",
    "rgba",
    "material",
    "width",
    "actuatorfrclimited",
    "actuatorfrcrange",
    "stiffnesspoly",
    "dampingpoly",
];
const EQ_ATTRS: &[&str] = &[
    "name",
    "class",
    "active",
    "solref",
    "solimp",
    "body1",
    "body2",
    "anchor",
    "site1",
    "site2",
    "relpose",
    "torquescale",
    "joint1",
    "joint2",
    "polycoef",
    "tendon1",
    "tendon2",
];

// ---------------------------------------------------------------------------------------------
// defaults

#[derive(Clone, Debug, Default)]
struct ActSpec {
    gaintype: Option<GainType>,
    biastype: Option<BiasType>,
    dyntype: Option<DynType>,
    gainprm: [f64; 10],
    biasprm: [f64; 10],
    dynprm: [f64; 10],
    ctrllimited: Option<bool>,
    forcelimited: Option<bool>,
    actlimited: Option<bool>,
    ctrlrange: [f64; 2],
    forcerange: [f64; 2],
    actrange: [f64; 2],
    gear: [f64; 6],
    actearly: bool,
    inheritrange: f64,
    /// Last explicit shortcut parameters per shortcut tag: (kp, kv, dampratio, timeconst,
    /// inheritrange), for MuJoCo 4's "nearest ancestor with the same shortcut" rule.
    shortcut: BTreeMap<String, Shortcut>,
    /// Attributes not modelled (armature, damping on actuators) for the loud failure.
    extra: Attrs,
}

#[derive(Clone, Copy, Debug, Default)]
struct Shortcut {
    kp: Option<f64>,
    kv: Option<f64>,
    dampratio: Option<f64>,
    timeconst: Option<f64>,
    inheritrange: Option<f64>,
}

impl ActSpec {
    fn base() -> Self {
        let mut s = ActSpec {
            gaintype: Some(GainType::Fixed),
            biastype: Some(BiasType::None),
            dyntype: Some(DynType::None),
            ..Default::default()
        };
        s.gainprm[0] = 1.0;
        s.dynprm[0] = 1.0;
        s.gear[0] = 1.0;
        s
    }
}

#[derive(Clone, Debug, Default)]
struct Class {
    /// tag → attributes (joint, geom, site, tendon, equality, ...)
    attrs: BTreeMap<String, Attrs>,
    act: Option<ActSpec>,
}

const ACT_TAGS: &[&str] = &[
    "general",
    "motor",
    "position",
    "velocity",
    "intvelocity",
    "damper",
    "cylinder",
    "muscle",
    "adhesion",
    "plugin",
    "pid",
    "dcmotor",
    "orientation",
];

// ---------------------------------------------------------------------------------------------
// the compiler

#[derive(Clone, Copy, PartialEq)]
enum FromGeom {
    Auto,
    True,
    False,
}

struct Compiler {
    degree: bool,
    eulerseq: [u8; 3],
    autolimits: bool,
    fromgeom: FromGeom,
    group_range: [i32; 2],
    boundmass: f64,
    boundinertia: f64,
    settotalmass: f64,
    classes: BTreeMap<String, Class>,
    ignored: Vec<String>,
    /// Directory of the top-level model file (mesh paths are relative to it).
    dir: PathBuf,
    meshdir: Option<String>,
    assetdir: Option<String>,
    strippath: bool,
    /// Defaults of unspecified contact parameters.
    profile: ContactProfile,
}

/// A body's geom with its pose in the body frame, kept for inertia.
struct GeomInertia {
    mass: f64,
    pos: V3,
    quat: Quat,
    inertia: V3,
}

/// A spec-level pose transform for `<frame>`.
#[derive(Clone, Copy)]
struct Frame {
    pos: V3,
    quat: Quat,
}

impl Frame {
    fn identity() -> Self {
        Frame {
            pos: [0.0; 3],
            quat: [1.0, 0.0, 0.0, 0.0],
        }
    }
    fn is_identity(&self) -> bool {
        self.pos == [0.0; 3] && self.quat == [1.0, 0.0, 0.0, 0.0]
    }
    /// Compose `self ∘ (pos, quat)`.
    fn apply(&self, pos: V3, quat: Quat) -> (V3, Quat) {
        if self.is_identity() {
            return (pos, quat);
        }
        let p = math::add3(&self.pos, &rot_vec_quat(&pos, &self.quat));
        let mut q = mul_quat(&self.quat, &quat);
        normalize4(&mut q);
        (p, q)
    }
}

impl Compiler {
    fn new(root: &Element) -> Result<Self> {
        let mut c = Compiler {
            degree: true,
            eulerseq: *b"xyz",
            autolimits: true,
            fromgeom: FromGeom::Auto,
            group_range: [0, 5],
            boundmass: 0.0,
            boundinertia: 0.0,
            settotalmass: -1.0,
            classes: BTreeMap::new(),
            ignored: Vec::new(),
            dir: PathBuf::new(),
            meshdir: None,
            assetdir: None,
            strippath: false,
            profile: ContactProfile::forma(),
        };
        for el in root.children_named("compiler") {
            let a = A {
                el,
                map: el.attrs.iter().cloned().collect(),
            };
            a.check(&[
                "angle",
                "eulerseq",
                "autolimits",
                "inertiafromgeom",
                "inertiagrouprange",
                "boundmass",
                "boundinertia",
                "settotalmass",
                "meshdir",
                "texturedir",
                "assetdir",
                "strippath",
                "balanceinertia",
                "alignfree",
                "fusestatic",
                "discardvisual",
                "usethread",
                "saveinertial",
                "fitaabb",
                "exactmeshinertia",
                "maxhullvert",
            ])?;
            if let Some(v) = a.get("angle") {
                c.degree = match v {
                    "degree" => true,
                    "radian" => false,
                    _ => return Err(err(el, "angle must be degree or radian")),
                };
            }
            if let Some(v) = a.get("eulerseq") {
                let b = v.as_bytes();
                if b.len() != 3 || !b.iter().all(|x| b"xyzXYZ".contains(x)) {
                    return Err(err(el, "eulerseq must be three of xyzXYZ"));
                }
                c.eulerseq = [b[0], b[1], b[2]];
            }
            c.autolimits = a.b("autolimits", c.autolimits)?;
            if let Some(v) = a.get("inertiafromgeom") {
                c.fromgeom = match v {
                    "auto" => FromGeom::Auto,
                    "true" => FromGeom::True,
                    "false" => FromGeom::False,
                    _ => return Err(err(el, "inertiafromgeom must be auto/true/false")),
                };
            }
            if let Some(v) = a.get("inertiagrouprange") {
                let g: Vec<i32> = v
                    .split_whitespace()
                    .map(|t| {
                        t.parse::<i32>()
                            .map_err(|_| err(el, "bad inertiagrouprange"))
                    })
                    .collect::<Result<_>>()?;
                if g.len() != 2 {
                    return Err(err(el, "inertiagrouprange needs two integers"));
                }
                c.group_range = [g[0], g[1]];
            }
            c.boundmass = a.f("boundmass", c.boundmass)?;
            c.boundinertia = a.f("boundinertia", c.boundinertia)?;
            c.settotalmass = a.f("settotalmass", c.settotalmass)?;
            a.require_default("balanceinertia", &["false"])?;
            a.require_default("alignfree", &["false"])?;
            a.require_default("fusestatic", &["false"])?;
            a.require_default("discardvisual", &["false"])?;
            if let Some(v) = a.get("meshdir") {
                c.meshdir = Some(v.to_string());
            }
            if let Some(v) = a.get("assetdir") {
                c.assetdir = Some(v.to_string());
            }
            c.strippath = a.b("strippath", c.strippath)?;
        }
        // defaults
        let main = Class::default();
        for el in root.children_named("default") {
            if el.attr("class").is_some_and(|c| c != "main") {
                return Err(err(el, "top-level <default> must be the 'main' class"));
            }
            c.read_default(el, "main", &main)?;
        }
        if !c.classes.contains_key("main") {
            c.classes.insert("main".into(), main);
        }
        let _ = &c.classes;
        Ok(c)
    }

    fn read_default(&mut self, el: &Element, name: &str, inherited: &Class) -> Result<()> {
        let mut cls = inherited.clone();
        let mut nested = Vec::new();
        for ch in &el.children {
            if ch.name == "default" {
                nested.push(ch);
                continue;
            }
            if ACT_TAGS.contains(&ch.name.as_str()) {
                let mut spec = cls.act.clone().unwrap_or_else(ActSpec::base);
                apply_actuator(ch, &mut spec, &ch.attrs.iter().cloned().collect())?;
                cls.act = Some(spec);
                continue;
            }
            let entry = cls.attrs.entry(ch.name.clone()).or_default();
            // a nested default's orientation replaces the inherited one, as on elements
            if ORIENT.iter().any(|k| ch.attr(k).is_some()) {
                for k in ORIENT {
                    entry.remove(*k);
                }
            }
            for (k, v) in &ch.attrs {
                entry.insert(k.clone(), v.clone());
            }
        }
        if self.classes.contains_key(name) {
            return Err(err(el, &format!("default class '{name}' defined twice")));
        }
        self.classes.insert(name.to_string(), cls.clone());
        for ch in nested {
            let child = ch
                .attr("class")
                .ok_or_else(|| err(ch, "nested <default> needs a class"))?
                .to_string();
            self.read_default(ch, &child, &cls)?;
        }
        Ok(())
    }

    fn class<'b>(&'b self, el: &Element, childclass: &str) -> Result<&'b Class> {
        let name = el.attr("class").unwrap_or(childclass);
        self.classes
            .get(name)
            .ok_or_else(|| err(el, &format!("unknown default class '{name}'")))
    }

    /// Resolved attributes: class defaults for `tag`, overridden by the element's own.
    fn attrs<'e>(&self, el: &'e Element, tag: &str, childclass: &str) -> Result<A<'e>> {
        let mut map = self
            .class(el, childclass)?
            .attrs
            .get(tag)
            .cloned()
            .unwrap_or_default();
        map.remove("class");
        // an orientation given on the element replaces any orientation from the class (MuJoCo
        // resolves orientation alternatives per element, overriding the default's)
        if ORIENT.iter().any(|k| el.attr(k).is_some()) {
            for k in ORIENT {
                map.remove(*k);
            }
        }
        for (k, v) in &el.attrs {
            map.insert(k.clone(), v.clone());
        }
        Ok(A { el, map })
    }

    fn angle(&self, v: f64) -> f64 {
        if self.degree {
            v * math::PI / 180.0
        } else {
            v
        }
    }

    /// Orientation from one of the alternative specifications.
    fn orientation(&self, a: &A) -> Result<Quat> {
        let given: Vec<&&str> = ORIENT.iter().filter(|k| a.has(k)).collect();
        if given.len() > 1 {
            return Err(err(a.el, "more than one orientation specifier"));
        }
        let mut q = if let Some(q) = a.vn::<4>("quat")? {
            q
        } else if let Some(aa) = a.vn::<4>("axisangle")? {
            let mut ax = [aa[0], aa[1], aa[2]];
            if normalize3(&mut ax) < math::MINVAL {
                return Err(err(a.el, "axisangle axis is zero"));
            }
            axis_angle_quat(&ax, self.angle(aa[3]))
        } else if let Some(e) = a.vn::<3>("euler")? {
            let mut q = [1.0, 0.0, 0.0, 0.0];
            for (i, &axis) in self.eulerseq.iter().enumerate() {
                let ang = self.angle(e[i]);
                let (s, c) = (math::sin(ang / 2.0), math::cos(ang / 2.0));
                let mut r = [c, 0.0, 0.0, 0.0];
                match axis.to_ascii_lowercase() {
                    b'x' => r[1] = s,
                    b'y' => r[2] = s,
                    _ => r[3] = s,
                }
                q = if axis.is_ascii_lowercase() {
                    mul_quat(&q, &r)
                } else {
                    mul_quat(&r, &q)
                };
            }
            q
        } else if let Some(xy) = a.vn::<6>("xyaxes")? {
            let mut x = [xy[0], xy[1], xy[2]];
            let mut y = [xy[3], xy[4], xy[5]];
            normalize3(&mut x);
            let d = math::dot3(&x, &y);
            y = math::sub3(&y, &math::scl3(&x, d));
            if normalize3(&mut y) < math::MINVAL {
                return Err(err(a.el, "xyaxes are parallel"));
            }
            let z = cross(&x, &y);
            let m = [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]];
            mat2quat(&m)
        } else if let Some(z) = a.vn::<3>("zaxis")? {
            quat_z2vec(&z)
        } else {
            [1.0, 0.0, 0.0, 0.0]
        };
        normalize4(&mut q);
        Ok(q)
    }

    fn compile(mut self, root: &Element) -> Result<Model> {
        let mut model = Model {
            name: root.attr("model").unwrap_or("").to_string(),
            opt: Options {
                cone: self.profile.cone,
                impratio: self.profile.impratio,
                contact_damping: self.profile.damping,
                ..Options::default()
            },
            nq: 0,
            nv: 0,
            nu: 0,
            na: 0,
            bodies: vec![Body {
                name: "world".into(),
                parent: 0,
                root: 0,
                pos: [0.0; 3],
                quat: [1.0, 0.0, 0.0, 0.0],
                ipos: [0.0; 3],
                iquat: [1.0, 0.0, 0.0, 0.0],
                mass: 0.0,
                inertia: [0.0; 3],
                jntadr: 0,
                jntnum: 0,
                dofadr: 0,
                dofnum: 0,
                subtreemass: 0.0,
                gravcomp: 0.0,
            }],
            joints: Vec::new(),
            dofs: Vec::new(),
            qpos0: Vec::new(),
            qpos_spring: Vec::new(),
            tendons: Vec::new(),
            actuators: Vec::new(),
            constraints: Vec::new(),
            geoms: Vec::new(),
            body_geoms: Vec::new(),
            meshes: Vec::new(),
            contact_pairs: Vec::new(),
            contact_excludes: Vec::new(),
            sites: Vec::new(),
            keyframes: Vec::new(),
            m_rowadr: Vec::new(),
            m_rownnz: Vec::new(),
            m_colind: Vec::new(),
            jnt_actuated: Vec::new(),
            jnt_free_rigid: Vec::new(),
            ignored: Vec::new(),
            body_invweight0: Vec::new(),
            dof_invweight0: Vec::new(),
            tendon_invweight0: Vec::new(),
            meaninertia: 1.0,
        };
        for el in root.children_named("asset") {
            self.read_assets(el, &mut model)?;
        }
        for el in &root.children {
            match el.name.as_str() {
                "compiler" | "default" | "asset" => {}
                "option" => self.read_option(el, &mut model.opt)?,
                "size" | "visual" | "statistic" | "custom" => {
                    self.ignored
                        .push(format!("<{}> (line {})", el.name, el.line));
                }
                "worldbody" => {
                    let mut world_geoms = Vec::new();
                    self.read_children(
                        el,
                        0,
                        "main",
                        Frame::identity(),
                        &mut model,
                        &mut world_geoms,
                    )?;
                }
                "tendon" | "actuator" | "equality" | "keyframe" | "contact" | "sensor" => {}
                other => {
                    return Err(err(el, &format!("section <{other}> is not supported")));
                }
            }
        }
        sort_geoms(&mut model);
        model.nq = model.joints.iter().map(|j| j.jtype.nq()).sum();
        model.nv = model.dofs.len();
        for el in root.children_named("tendon") {
            self.read_tendons(el, &mut model)?;
        }
        for el in root.children_named("actuator") {
            self.read_actuators(el, &mut model)?;
        }
        model.finalize();
        check_moving_body_mass(&model)?;
        if self.settotalmass > 0.0 {
            let total = model.total_mass();
            if total > 0.0 {
                let s = self.settotalmass / total;
                for b in model.bodies.iter_mut() {
                    b.mass *= s;
                    b.inertia = math::scl3(&b.inertia, s);
                }
                model.finalize();
            }
        }
        // quantities that depend on qpos0 / qpos_spring (MuJoCo's mj_setConst)
        crate::compile::set_const(&mut model)?;
        for el in root.children_named("equality") {
            self.read_equality(el, &mut model)?;
        }
        for el in root.children_named("keyframe") {
            self.read_keyframes(el, &mut model)?;
        }
        for el in root.children_named("contact") {
            self.read_contact(el, &mut model)?;
        }
        for el in root.children_named("sensor") {
            self.ignored.push(format!(
                "<sensor> with {} entries (line {})",
                el.children.len(),
                el.line
            ));
        }
        if model.dofs.iter().any(|x| x.frictionloss > 0.0) {
            self.ignored.push(
                "dof frictionloss (simulated by the convex solve only: with contacts or in \
                 MuJoCo-soft mode)"
                    .into(),
            );
        }
        model.ignored = self.ignored;
        Ok(model)
    }

    fn read_assets(&mut self, el: &Element, model: &mut Model) -> Result<()> {
        for ch in &el.children {
            match ch.name.as_str() {
                "mesh" => {
                    let a = self.attrs(ch, "mesh", "main")?;
                    a.check(&[
                        "name",
                        "class",
                        "file",
                        "scale",
                        "content_type",
                        "smoothnormal",
                        "maxhullvert",
                        "inertia",
                    ])?;
                    let file = a.get("file").ok_or_else(|| {
                        err(ch, "mesh without a file (inline meshes are not supported)")
                    })?;
                    let mut fpath = PathBuf::from(file);
                    if self.strippath {
                        if let Some(n) = fpath.file_name() {
                            fpath = PathBuf::from(n);
                        }
                    }
                    let path = if fpath.is_absolute() {
                        fpath.clone()
                    } else {
                        let sub = self.meshdir.as_ref().or(self.assetdir.as_ref());
                        match sub {
                            Some(d) if Path::new(d).is_absolute() => Path::new(d).join(&fpath),
                            Some(d) => self.dir.join(d).join(&fpath),
                            None => self.dir.join(&fpath),
                        }
                    };
                    if !path.is_file() {
                        return Err(DynError::Io(format!(
                            "MJCF line {}: mesh file {} not found",
                            ch.line,
                            path.display()
                        )));
                    }
                    let name = match a.get("name") {
                        Some(n) => n.to_string(),
                        None => fpath
                            .file_stem()
                            .map(|s| s.to_string_lossy().into_owned())
                            .unwrap_or_default(),
                    };
                    if model.meshes.iter().any(|m| m.name == name) {
                        return Err(err(ch, &format!("mesh '{name}' defined twice")));
                    }
                    let mut scale = [1.0; 3];
                    if let Some(sc) = a.vn::<3>("scale")? {
                        scale = sc;
                    }
                    model.meshes.push(MeshAsset {
                        name,
                        file: path,
                        scale,
                        maxhullvert: a.i("maxhullvert", -1)?,
                        inertia: a.get("inertia").unwrap_or("legacy").to_string(),
                    });
                }
                "texture" | "material" => {
                    self.ignored
                        .push(format!("<asset><{}> (line {})", ch.name, ch.line));
                }
                other => {
                    return Err(err(ch, &format!("asset <{other}> is not supported")));
                }
            }
        }
        Ok(())
    }

    fn read_contact(&mut self, el: &Element, model: &mut Model) -> Result<()> {
        let geom_id = |ch: &Element, name: Option<&str>| -> Result<usize> {
            let name = name.ok_or_else(|| err(ch, "pair needs geom1 and geom2"))?;
            model
                .geoms
                .iter()
                .position(|g| g.name == name)
                .ok_or_else(|| err(ch, &format!("unknown geom '{name}'")))
        };
        let mut pairs = Vec::new();
        let mut excludes = Vec::new();
        for ch in &el.children {
            match ch.name.as_str() {
                "pair" => {
                    let a = self.attrs(ch, "pair", "main")?;
                    a.check(&[
                        "name",
                        "class",
                        "geom1",
                        "geom2",
                        "condim",
                        "friction",
                        "solref",
                        "solreffriction",
                        "solimp",
                        "margin",
                        "gap",
                    ])?;
                    let condim = match a.get("condim") {
                        None => None,
                        Some(_) => {
                            let c = a.i("condim", 3)?;
                            if ![1, 3, 4, 6].contains(&c) {
                                return Err(err(ch, "condim must be 1, 3, 4 or 6"));
                            }
                            Some(c as usize)
                        }
                    };
                    let opt5 = |k: &str, def: [f64; 5]| -> Result<Option<[f64; 5]>> {
                        let mut v = def;
                        Ok(if a.prefix(k, &mut v)? { Some(v) } else { None })
                    };
                    let opt2 = |k: &str, def: [f64; 2]| -> Result<Option<[f64; 2]>> {
                        let mut v = def;
                        Ok(if a.prefix(k, &mut v)? { Some(v) } else { None })
                    };
                    let optf = |k: &str| -> Result<Option<f64>> {
                        Ok(if a.has(k) { Some(a.f(k, 0.0)?) } else { None })
                    };
                    let (mut g1, mut g2) =
                        (geom_id(ch, a.get("geom1"))?, geom_id(ch, a.get("geom2"))?);
                    // MuJoCo orders a pair by body (not within one body)
                    if model.geoms[g1].body > model.geoms[g2].body {
                        std::mem::swap(&mut g1, &mut g2);
                    }
                    pairs.push(ContactPair {
                        name: ch.attr("name").unwrap_or("").to_string(),
                        geom1: g1,
                        geom2: g2,
                        condim,
                        friction: opt5("friction", [1.0, 1.0, 0.005, 0.0001, 0.0001])?,
                        solref: opt2("solref", crate::geom::DEFAULT_SOLREF)?,
                        solreffriction: opt2("solreffriction", [0.0, 0.0])?,
                        solimp: opt5("solimp", crate::geom::DEFAULT_SOLIMP)?,
                        margin: optf("margin")?,
                        gap: optf("gap")?,
                    });
                }
                "exclude" => {
                    let a = A {
                        el: ch,
                        map: ch.attrs.iter().cloned().collect(),
                    };
                    a.check(&["name", "body1", "body2"])?;
                    let body = |k: &str| -> Result<usize> {
                        let n = a
                            .get(k)
                            .ok_or_else(|| err(ch, "exclude needs body1 and body2"))?;
                        model
                            .body_id(n)
                            .ok_or_else(|| err(ch, &format!("unknown body '{n}'")))
                    };
                    let (b1, b2) = (body("body1")?, body("body2")?);
                    excludes.push(ContactExclude {
                        name: ch.attr("name").unwrap_or("").to_string(),
                        body1: b1.min(b2),
                        body2: b1.max(b2),
                    });
                }
                other => {
                    return Err(err(
                        ch,
                        &format!("contact element <{other}> is not supported"),
                    ));
                }
            }
        }
        model.contact_pairs.extend(pairs);
        model.contact_excludes.extend(excludes);
        // MuJoCo sorts both by body signature (body1 << 16) + body2, stably
        let geoms = &model.geoms;
        model
            .contact_pairs
            .sort_by_key(|p| (geoms[p.geom1].body << 16) + geoms[p.geom2].body);
        model
            .contact_excludes
            .sort_by_key(|e| (e.body1 << 16) + e.body2);
        Ok(())
    }

    fn read_option(&mut self, el: &Element, opt: &mut Options) -> Result<()> {
        let a = A {
            el,
            map: el.attrs.iter().cloned().collect(),
        };
        a.check(&[
            "timestep",
            "gravity",
            "integrator",
            "cone",
            "impratio",
            "tolerance",
            "iterations",
            "ls_iterations",
            "ls_tolerance",
            "noslip_iterations",
            "noslip_tolerance",
            "ccd_iterations",
            "ccd_tolerance",
            "sdf_iterations",
            "sdf_initpoints",
            "solver",
            "jacobian",
            "o_margin",
            "o_solref",
            "o_solimp",
            "o_friction",
            "magnetic",
            "apirate",
            "density",
            "viscosity",
            "wind",
            "actuatorgroupdisable",
            "sleep_tolerance",
            "solmix",
            "fricmix",
        ])?;
        opt.solmix = match a.get("solmix") {
            None | Some("average") => crate::model::SOLMIX_AVERAGE,
            Some("series") => crate::model::SOLMIX_SERIES,
            Some(o) => return Err(err(el, &format!("solmix '{o}' is not supported"))),
        };
        opt.fricmix = match a.get("fricmix") {
            None | Some("max") => crate::model::FRICMIX_MAX,
            Some("geometric") => crate::model::FRICMIX_GEOMETRIC,
            Some("min") => crate::model::FRICMIX_MIN,
            Some(o) => return Err(err(el, &format!("fricmix '{o}' is not supported"))),
        };
        opt.timestep = a.f("timestep", opt.timestep)?;
        if let Some(g) = a.vn::<3>("gravity")? {
            opt.gravity = g;
        }
        if let Some(i) = a.get("integrator") {
            opt.integrator = match i {
                "Euler" => Integrator::Euler,
                "RK4" => Integrator::Rk4,
                "implicitfast" => Integrator::ImplicitFast,
                other => return Err(err(el, &format!("integrator '{other}' is not supported"))),
            };
        }
        for k in ["density", "viscosity"] {
            if a.f(k, 0.0)? != 0.0 {
                return Err(err(
                    el,
                    &format!("non-zero '{k}' (fluid forces) is not supported"),
                ));
            }
        }
        if let Some(w) = a.vn::<3>("wind")? {
            if w != [0.0; 3] {
                return Err(err(el, "non-zero wind is not supported"));
            }
        }
        if let Some(c) = a.get("cone") {
            opt.cone = match c {
                "pyramidal" => crate::model::Cone::Pyramidal,
                "elliptic" => crate::model::Cone::Elliptic,
                other => return Err(err(el, &format!("cone '{other}' is not supported"))),
            };
        }
        opt.impratio = a.f("impratio", opt.impratio)?;
        opt.tolerance = a.f("tolerance", opt.tolerance)?;
        opt.ls_tolerance = a.f("ls_tolerance", opt.ls_tolerance)?;
        for (k, v) in [
            ("iterations", &mut opt.iterations),
            ("ls_iterations", &mut opt.ls_iterations),
        ] {
            let x = a.f(k, *v as f64)?;
            if x < 0.0 || x.fract() != 0.0 {
                return Err(err(el, &format!("'{k}' must be a non-negative integer")));
            }
            *v = x as usize;
        }
        for k in a.map.keys() {
            if ![
                "timestep",
                "gravity",
                "integrator",
                "density",
                "viscosity",
                "wind",
                "cone",
                "impratio",
                "tolerance",
                "ls_tolerance",
                "iterations",
                "ls_iterations",
                "solmix",
                "fricmix",
            ]
            .contains(&k.as_str())
            {
                self.ignored.push(format!("option '{k}' (contact solver)"));
            }
        }
        for f in el.children_named("flag") {
            let fa = A {
                el: f,
                map: f.attrs.iter().cloned().collect(),
            };
            let d = &mut opt.disable;
            for (k, v) in &fa.map {
                let off = match v.as_str() {
                    "disable" => true,
                    "enable" => false,
                    _ => return Err(err(f, &format!("flag '{k}' must be enable/disable"))),
                };
                match k.as_str() {
                    "gravity" => d.gravity = off,
                    "spring" => d.spring = off,
                    "damper" => d.damper = off,
                    "actuation" => d.actuation = off,
                    "clampctrl" => d.clampctrl = off,
                    "eulerdamp" => d.eulerdamp = off,
                    "contact" => d.contact = off,
                    "constraint" => d.constraint = off,
                    "equality" => d.equality = off,
                    "limit" => d.limit = off,
                    "frictionloss" => d.frictionloss = off,
                    "refsafe" => d.refsafe = off,
                    "override" if !off => {
                        return Err(err(
                            f,
                            "flag 'override' (global contact parameters) is not supported",
                        ));
                    }
                    "filterparent" => d.filterparent = off,
                    "multiccd" => d.multiccd = off,
                    "midphase" | "warmstart" | "sensor" | "nativeccd" | "island" | "autoreset"
                    | "energy" | "override" | "fwdinv" | "invdiscrete" => {
                        self.ignored.push(format!("flag '{k}'"));
                    }
                    other => return Err(err(f, &format!("flag '{other}' is not supported"))),
                }
            }
        }
        Ok(())
    }

    fn read_children(
        &mut self,
        el: &Element,
        body: usize,
        childclass: &str,
        frame: Frame,
        model: &mut Model,
        geoms: &mut Vec<GeomInertia>,
    ) -> Result<()> {
        for ch in &el.children {
            match ch.name.as_str() {
                "body" => self.read_body(ch, body, childclass, frame, model)?,
                "frame" => {
                    let a = self.attrs(ch, "frame", childclass)?;
                    a.check(&[
                        "name",
                        "pos",
                        "quat",
                        "axisangle",
                        "euler",
                        "xyaxes",
                        "zaxis",
                        "childclass",
                    ])?;
                    let pos = a.vn::<3>("pos")?.unwrap_or([0.0; 3]);
                    let quat = self.orientation(&a)?;
                    let (p, q) = frame.apply(pos, quat);
                    let cc = ch.attr("childclass").unwrap_or(childclass).to_string();
                    self.read_children(ch, body, &cc, Frame { pos: p, quat: q }, model, geoms)?;
                }
                "geom" => {
                    if let Some(g) = self.read_geom(ch, body, childclass, frame, model)? {
                        geoms.push(g);
                    }
                }
                "site" => self.read_site(ch, body, childclass, frame, model)?,
                "camera" | "light" => {}
                "inertial" | "joint" | "freejoint" if body == 0 => {
                    return Err(err(ch, "the world body cannot have inertia or joints"));
                }
                "inertial" | "joint" | "freejoint" => {} // handled by read_body
                other => return Err(err(ch, &format!("element <{other}> is not supported"))),
            }
        }
        Ok(())
    }

    fn read_body(
        &mut self,
        el: &Element,
        parent: usize,
        childclass: &str,
        frame: Frame,
        model: &mut Model,
    ) -> Result<()> {
        let a = A {
            el,
            map: el.attrs.iter().cloned().collect(),
        };
        a.check(BODY_ATTRS)?;
        a.require_default("mocap", &["false"])?;
        let cc = el.attr("childclass").unwrap_or(childclass).to_string();
        let pos0 = a.vn::<3>("pos")?.unwrap_or([0.0; 3]);
        let quat0 = self.orientation(&a)?;
        let (pos, quat) = frame.apply(pos0, quat0);
        let id = model.bodies.len();
        let name = el
            .attr("name")
            .map(str::to_string)
            .unwrap_or_else(|| format!("body{id}"));
        model.bodies.push(Body {
            name,
            parent,
            root: 0,
            pos,
            quat,
            ipos: [0.0; 3],
            iquat: [1.0, 0.0, 0.0, 0.0],
            mass: 0.0,
            inertia: [0.0; 3],
            jntadr: model.joints.len(),
            jntnum: 0,
            dofadr: model.dofs.len(),
            dofnum: 0,
            subtreemass: 0.0,
            gravcomp: a.f("gravcomp", 0.0)?,
        });
        if model.bodies[id].gravcomp != 0.0 {
            return Err(err(el, "gravcomp is not supported in this slice"));
        }
        // joints in document order (also inside frames, which only move their anchors)
        self.read_joints(el, id, &cc, Frame::identity(), model)?;
        // inertial
        let mut explicit = false;
        for ie in el.children_named("inertial") {
            if explicit {
                return Err(err(ie, "more than one <inertial>"));
            }
            explicit = true;
            let ia = A {
                el: ie,
                map: ie.attrs.iter().cloned().collect(),
            };
            ia.check(INERTIAL_ATTRS)?;
            let ipos = ia
                .vn::<3>("pos")?
                .ok_or_else(|| err(ie, "inertial needs pos"))?;
            let iq = self.orientation(&ia)?;
            let mass = ia.f("mass", f64::NAN).and_then(|m| {
                if m.is_nan() {
                    Err(err(ie, "inertial needs mass"))
                } else {
                    Ok(m)
                }
            })?;
            let (inertia, iquat) = if let Some(d) = ia.vn::<3>("diaginertia")? {
                if ia.has("fullinertia") {
                    return Err(err(ie, "both diaginertia and fullinertia"));
                }
                (d, iq)
            } else if let Some(f) = ia.vn::<6>("fullinertia")? {
                // [Ixx Iyy Izz Ixy Ixz Iyz] in the inertial frame
                let full = [f[0], f[3], f[4], f[3], f[1], f[5], f[4], f[5], f[2]];
                let (vals, r) = math::eig3_sym(&full);
                let q = mat2quat(&r);
                let mut qq = mul_quat(&iq, &q);
                normalize4(&mut qq);
                (vals, qq)
            } else {
                return Err(err(ie, "inertial needs diaginertia or fullinertia"));
            };
            let (p, q) = (ipos, iquat);
            let b = &mut model.bodies[id];
            b.ipos = p;
            b.iquat = q;
            b.mass = mass;
            b.inertia = inertia;
        }
        // geoms, sites and child bodies
        let mut geoms = Vec::new();
        self.read_children(el, id, &cc, Frame::identity(), model, &mut geoms)?;
        let from_geoms = match self.fromgeom {
            FromGeom::True => true,
            FromGeom::False => false,
            FromGeom::Auto => !explicit,
        };
        if from_geoms {
            self.inertia_from_geoms(el, &geoms, &mut model.bodies[id])?;
        }
        let b = &mut model.bodies[id];
        if !explicit && (!from_geoms || geoms.is_empty()) {
            // no inertia source: MuJoCo copies the body's own frame, as written relative to
            // its parent (before any enclosing <frame>), into the inertial frame
            b.ipos = pos0;
            b.iquat = quat0;
        }
        if self.boundmass > 0.0 && b.mass < self.boundmass {
            b.mass = self.boundmass;
        }
        if self.boundinertia > 0.0 {
            for v in b.inertia.iter_mut() {
                if *v < self.boundinertia {
                    *v = self.boundinertia;
                }
            }
        }
        Ok(())
    }

    fn read_joints(
        &mut self,
        el: &Element,
        body: usize,
        childclass: &str,
        frame: Frame,
        model: &mut Model,
    ) -> Result<()> {
        for ch in &el.children {
            match ch.name.as_str() {
                "joint" => self.read_joint(ch, body, childclass, frame, model, false)?,
                "freejoint" => self.read_joint(ch, body, childclass, frame, model, true)?,
                "frame" => {
                    let a = self.attrs(ch, "frame", childclass)?;
                    let pos = a.vn::<3>("pos")?.unwrap_or([0.0; 3]);
                    let quat = self.orientation(&a)?;
                    let (p, q) = frame.apply(pos, quat);
                    let cc = ch.attr("childclass").unwrap_or(childclass).to_string();
                    self.read_joints(ch, body, &cc, Frame { pos: p, quat: q }, model)?;
                }
                _ => {}
            }
        }
        Ok(())
    }

    fn read_joint(
        &mut self,
        el: &Element,
        body: usize,
        childclass: &str,
        frame: Frame,
        model: &mut Model,
        free: bool,
    ) -> Result<()> {
        let a = if free {
            let a = A {
                el,
                map: el.attrs.iter().cloned().collect(),
            };
            a.check(&["name", "group", "align"])?;
            a.require_default("align", &["false", "auto"])?;
            a
        } else {
            let a = self.attrs(el, "joint", childclass)?;
            a.check(JOINT_ATTRS)?;
            a
        };
        for k in ["stiffnesspoly", "dampingpoly"] {
            if let Some(v) = a.get(k) {
                if parse_f64s(el, k, v)?.iter().any(|x| *x != 0.0) {
                    return Err(err(el, &format!("'{k}' is not supported in this slice")));
                }
            }
        }
        a.require_default("actuatorgravcomp", &["false"])?;
        let jtype = if free {
            JointType::Free
        } else {
            match a.get("type").unwrap_or("hinge") {
                "free" => JointType::Free,
                "ball" => JointType::Ball,
                "slide" => JointType::Slide,
                "hinge" => JointType::Hinge,
                o => return Err(err(el, &format!("joint type '{o}' is not supported"))),
            }
        };
        if jtype == JointType::Free && model.bodies[body].parent != 0 {
            return Err(err(el, "free joints are only allowed in top-level bodies"));
        }
        let rotational = matches!(jtype, JointType::Hinge | JointType::Ball);
        let pos0 = if jtype == JointType::Free {
            [0.0; 3]
        } else {
            a.vn::<3>("pos")?.unwrap_or([0.0; 3])
        };
        let mut axis0 = if matches!(jtype, JointType::Hinge | JointType::Slide) {
            a.vn::<3>("axis")?.unwrap_or([0.0, 0.0, 1.0])
        } else {
            [0.0, 0.0, 1.0]
        };
        if normalize3(&mut axis0) < math::MINVAL {
            return Err(err(el, "joint axis is zero"));
        }
        let (pos, _) = frame.apply(pos0, [1.0, 0.0, 0.0, 0.0]);
        let axis = rot_vec_quat(&axis0, &frame.quat);
        let mut range = a.vn::<2>("range")?.unwrap_or([0.0, 0.0]);
        let has_range = !(range[0] == 0.0 && range[1] == 0.0);
        let limited = match a.tri("limited")? {
            Some(l) => l,
            None => {
                if !self.autolimits && has_range {
                    return Err(err(
                        el,
                        "range given but limited is auto and autolimits is false",
                    ));
                }
                has_range
            }
        };
        if limited && jtype == JointType::Free {
            return Err(err(el, "free joints cannot be limited"));
        }
        if limited && jtype == JointType::Ball {
            return Err(err(el, "ball-joint limits are not supported in this slice"));
        }
        if limited && range[0] >= range[1] && jtype != JointType::Ball {
            return Err(err(el, "range[0] should be smaller than range[1]"));
        }
        // MuJoCo converts the range from degrees only when the joint is limited
        if limited && rotational && self.degree {
            range = [self.angle(range[0]), self.angle(range[1])];
        }
        // joint-level actuator force range: none for free and ball joints (MuJoCo)
        let actfrcrange = a.vn::<2>("actuatorfrcrange")?.unwrap_or([0.0, 0.0]);
        let actfrclimited = if matches!(jtype, JointType::Free | JointType::Ball) {
            false
        } else {
            let has = !(actfrcrange[0] == 0.0 && actfrcrange[1] == 0.0);
            match a.tri("actuatorfrclimited")? {
                Some(l) => l,
                None => {
                    if !self.autolimits && has {
                        return Err(err(
                            el,
                            "actuatorfrcrange given but actuatorfrclimited is auto and autolimits is false",
                        ));
                    }
                    has
                }
            }
        };
        if actfrclimited && actfrcrange[0] >= actfrcrange[1] {
            return Err(err(
                el,
                "actuatorfrcrange[0] should be smaller than actuatorfrcrange[1]",
            ));
        }
        let mut solref = [0.02, 1.0];
        if let Some(v) = a.get("solreflimit") {
            let p = parse_f64s(el, "solreflimit", v)?;
            solref[..p.len().min(2)].copy_from_slice(&p[..p.len().min(2)]);
        }
        let mut solimp = [0.9, 0.95, 0.001, 0.5, 2.0];
        if let Some(v) = a.get("solimplimit") {
            let p = parse_f64s(el, "solimplimit", v)?;
            solimp[..p.len().min(5)].copy_from_slice(&p[..p.len().min(5)]);
        }
        let mut refv = a.f("ref", 0.0)?;
        let mut springref = a.f("springref", 0.0)?;
        if jtype == JointType::Hinge {
            refv = self.angle(refv);
            springref = self.angle(springref);
        }
        let jid = model.joints.len();
        let name = el
            .attr("name")
            .map(str::to_string)
            .unwrap_or_else(|| format!("joint{jid}"));
        let qposadr = model.qpos0.len();
        let dofadr = model.dofs.len();
        model.joints.push(Joint {
            name,
            jtype,
            body,
            qposadr,
            dofadr,
            pos,
            axis,
            stiffness: a.f("stiffness", 0.0)?,
            limited,
            range,
            solref,
            solimp,
            margin: a.f("margin", 0.0)?,
            actfrclimited,
            actfrcrange,
        });
        match jtype {
            JointType::Free => {
                let b = &model.bodies[body];
                let q = [
                    b.pos[0], b.pos[1], b.pos[2], b.quat[0], b.quat[1], b.quat[2], b.quat[3],
                ];
                model.qpos0.extend_from_slice(&q);
                model.qpos_spring.extend_from_slice(&q);
            }
            JointType::Ball => {
                model.qpos0.extend_from_slice(&[1.0, 0.0, 0.0, 0.0]);
                model.qpos_spring.extend_from_slice(&[1.0, 0.0, 0.0, 0.0]);
            }
            _ => {
                model.qpos0.push(refv);
                model.qpos_spring.push(springref);
            }
        }
        let mut solref_friction = [0.02, 1.0];
        if let Some(v) = a.get("solreffriction") {
            let p = parse_f64s(el, "solreffriction", v)?;
            solref_friction[..p.len().min(2)].copy_from_slice(&p[..p.len().min(2)]);
        }
        let mut solimp_friction = [0.9, 0.95, 0.001, 0.5, 2.0];
        if let Some(v) = a.get("solimpfriction") {
            let p = parse_f64s(el, "solimpfriction", v)?;
            solimp_friction[..p.len().min(5)].copy_from_slice(&p[..p.len().min(5)]);
        }
        let (armature, damping, frictionloss) = if free {
            (0.0, 0.0, 0.0)
        } else {
            (
                a.f("armature", 0.0)?,
                a.f("damping", 0.0)?,
                a.f("frictionloss", 0.0)?,
            )
        };
        for _ in 0..jtype.nv() {
            model.dofs.push(Dof {
                body,
                jnt: jid,
                parent: None,
                armature,
                damping,
                frictionloss,
                solref_friction,
                solimp_friction,
            });
        }
        let b = &mut model.bodies[body];
        b.jntnum += 1;
        b.dofnum += jtype.nv();
        Ok(())
    }

    fn read_geom(
        &mut self,
        el: &Element,
        body: usize,
        childclass: &str,
        frame: Frame,
        model: &mut Model,
    ) -> Result<Option<GeomInertia>> {
        let a = self.attrs(el, "geom", childclass)?;
        a.check(GEOM_ATTRS)?;
        a.require_default("shellinertia", &["false"])?;
        a.require_default("fluidshape", &["none"])?;
        if a.f("adhesion", 0.0)? != 0.0 {
            return Err(err(el, "geom adhesion is not supported"));
        }
        let mut surfacevel = [0.0; 6];
        if a.prefix("surfacevel", &mut surfacevel)? && surfacevel != [0.0; 6] {
            return Err(err(el, "geom surfacevel is not supported"));
        }
        for k in ["fitscale", "hfield"] {
            if a.has(k) {
                return Err(err(el, &format!("geom attribute '{k}' is not supported")));
            }
        }
        let gtype = a.get("type").unwrap_or("sphere").to_string();
        let gt = GeomType::from_mjcf(&gtype)
            .ok_or_else(|| err(el, &format!("geom type '{gtype}' is not supported")))?;
        let mesh = match (gt, a.get("mesh")) {
            (GeomType::Mesh, Some(name)) => Some(
                model
                    .meshes
                    .iter()
                    .position(|m| m.name == name)
                    .ok_or_else(|| err(el, &format!("unknown mesh '{name}'")))?,
            ),
            (GeomType::Mesh, None) => return Err(err(el, "mesh geom without a mesh")),
            (_, Some(_)) => {
                return Err(err(
                    el,
                    "a primitive geom fitted to a mesh is not supported",
                ))
            }
            (_, None) => None,
        };
        let condim = a.i("condim", 3)?;
        if ![1, 3, 4, 6].contains(&condim) {
            return Err(err(el, "condim must be 1, 3, 4 or 6"));
        }
        let mut friction = crate::geom::DEFAULT_FRICTION;
        a.prefix("friction", &mut friction)?;
        let mut solref = self.profile.solref;
        a.prefix("solref", &mut solref)?;
        let mut solimp = self.profile.solimp;
        a.prefix("solimp", &mut solimp)?;
        let mut size = [0.0; 3];
        a.prefix("size", &mut size)?;
        let (mut pos, mut quat) = (a.vn::<3>("pos")?.unwrap_or([0.0; 3]), self.orientation(&a)?);
        if let Some(ft) = a.vn::<6>("fromto")? {
            if ORIENT.iter().any(|k| el.attr(k).is_some()) || el.attr("pos").is_some() {
                return Err(err(
                    el,
                    "fromto cannot be combined with pos or an orientation",
                ));
            }
            let from = [ft[0], ft[1], ft[2]];
            let to = [ft[3], ft[4], ft[5]];
            // MuJoCo points the geom z axis from `to` towards `from`
            let d = math::sub3(&from, &to);
            let half = math::norm3(&d) * 0.5;
            pos = math::scl3(&math::add3(&from, &to), 0.5);
            quat = quat_z2vec(&d);
            match gtype.as_str() {
                "capsule" | "cylinder" => size[1] = half,
                "box" | "ellipsoid" => {
                    // MuJoCo uses the first size for both transverse half-sizes
                    size[1] = size[0];
                    size[2] = half;
                }
                _ => {
                    return Err(err(
                        el,
                        "fromto is only valid for capsule, cylinder, box, ellipsoid",
                    ))
                }
            }
        }
        let (pos, quat) = frame.apply(pos, quat);
        let group = a.i("group", 0)?;
        model.geoms.push(Geom {
            name: el.attr("name").unwrap_or("").to_string(),
            body,
            gtype: gt,
            size,
            pos,
            quat,
            group,
            contype: a.i("contype", 1)?,
            conaffinity: a.i("conaffinity", 1)?,
            condim: condim as usize,
            priority: a.i("priority", 0)?,
            friction,
            solref,
            solimp,
            margin: a.f("margin", self.profile.margin)?,
            gap: a.f("gap", 0.0)?,
            mesh,
        });
        if body == 0 {
            return Ok(None);
        }
        // inertia of primitive shapes (MuJoCo mjCGeom::GetVolume / SetInertia)
        let pi = math::PI;
        let volume = match gtype.as_str() {
            "sphere" => 4.0 * pi * size[0] * size[0] * size[0] / 3.0,
            "capsule" => {
                pi * (size[0] * size[0] * 2.0 * size[1] + 4.0 * size[0] * size[0] * size[0] / 3.0)
            }
            "cylinder" => pi * size[0] * size[0] * 2.0 * size[1],
            "ellipsoid" => 4.0 * pi * size[0] * size[1] * size[2] / 3.0,
            "box" => size[0] * size[1] * size[2] * 8.0,
            _ => f64::NAN,
        };
        let mass = if a.has("mass") {
            a.f("mass", 0.0)?
        } else {
            a.f("density", 1000.0)? * volume
        };
        let in_range = group >= self.group_range[0] && group <= self.group_range[1];
        if !in_range {
            return Ok(None);
        }
        if volume.is_nan() {
            if mass.is_nan() || mass > 1e-14 {
                // a mesh (or plane/hfield) with mass: needs mesh inertia
                return Ok(Some(GeomInertia {
                    mass: f64::NAN,
                    pos,
                    quat,
                    inertia: [0.0; 3],
                }));
            }
            return Ok(None);
        }
        let inertia = match gtype.as_str() {
            "sphere" => {
                let i = 2.0 * mass * size[0] * size[0] / 5.0;
                [i, i, i]
            }
            "capsule" => {
                let (r, h) = (size[0], 2.0 * size[1]);
                let sphere_mass = mass * 4.0 * r / (4.0 * r + 3.0 * h);
                let cyl_mass = mass - sphere_mass;
                let mut i0 = cyl_mass * (3.0 * r * r + h * h) / 12.0;
                let mut i2 = cyl_mass * r * r / 2.0;
                let si = 2.0 * sphere_mass * r * r / 5.0;
                i0 += si + sphere_mass * h * (3.0 * r + 2.0 * h) / 8.0;
                i2 += si;
                [i0, i0, i2]
            }
            "cylinder" => {
                let (r, h) = (size[0], 2.0 * size[1]);
                let i0 = mass * (3.0 * r * r + h * h) / 12.0;
                [i0, i0, mass * r * r / 2.0]
            }
            "ellipsoid" => {
                let s = size;
                [
                    mass * (s[1] * s[1] + s[2] * s[2]) / 5.0,
                    mass * (s[0] * s[0] + s[2] * s[2]) / 5.0,
                    mass * (s[0] * s[0] + s[1] * s[1]) / 5.0,
                ]
            }
            _ => {
                let s = size;
                [
                    mass * (s[1] * s[1] + s[2] * s[2]) / 3.0,
                    mass * (s[0] * s[0] + s[2] * s[2]) / 3.0,
                    mass * (s[0] * s[0] + s[1] * s[1]) / 3.0,
                ]
            }
        };
        if mass <= 1e-14 {
            return Ok(None);
        }
        Ok(Some(GeomInertia {
            mass,
            pos,
            quat,
            inertia,
        }))
    }

    fn inertia_from_geoms(&self, el: &Element, geoms: &[GeomInertia], b: &mut Body) -> Result<()> {
        if geoms.iter().any(|g| g.mass.is_nan()) {
            return Err(err(
                el,
                "body inertia would come from a mesh geom; mesh inertia is not supported (give <inertial>)",
            ));
        }
        match geoms.len() {
            0 => {}
            1 => {
                let g = &geoms[0];
                b.ipos = g.pos;
                b.iquat = g.quat;
                b.mass = g.mass;
                b.inertia = g.inertia;
            }
            _ => {
                let mass: f64 = geoms.iter().map(|g| g.mass).sum();
                let mut com = [0.0; 3];
                for g in geoms {
                    for k in 0..3 {
                        com[k] += g.mass * g.pos[k];
                    }
                }
                let com = math::scl3(&com, 1.0 / mass);
                let mut full = [0.0; 9];
                for g in geoms {
                    let r = quat2mat(&g.quat);
                    let ig = math::rotate_diag(&r, &g.inertia);
                    let d = math::sub3(&g.pos, &com);
                    let dd = math::dot3(&d, &d);
                    for i in 0..3 {
                        for j in 0..3 {
                            let delta = if i == j { dd } else { 0.0 };
                            full[3 * i + j] += ig[3 * i + j] + g.mass * (delta - d[i] * d[j]);
                        }
                    }
                }
                let (vals, r) = math::eig3_sym(&full);
                b.ipos = com;
                b.iquat = mat2quat(&r);
                b.mass = mass;
                b.inertia = vals;
            }
        }
        Ok(())
    }

    fn read_site(
        &mut self,
        el: &Element,
        body: usize,
        childclass: &str,
        frame: Frame,
        model: &mut Model,
    ) -> Result<()> {
        let a = self.attrs(el, "site", childclass)?;
        a.check(SITE_ATTRS)?;
        let (mut pos, mut quat) = (a.vn::<3>("pos")?.unwrap_or([0.0; 3]), self.orientation(&a)?);
        if let Some(ft) = a.vn::<6>("fromto")? {
            let from = [ft[0], ft[1], ft[2]];
            let to = [ft[3], ft[4], ft[5]];
            pos = math::scl3(&math::add3(&from, &to), 0.5);
            quat = quat_z2vec(&math::sub3(&to, &from));
        }
        let (pos, quat) = frame.apply(pos, quat);
        let sid = model.sites.len();
        model.sites.push(Site {
            name: el
                .attr("name")
                .map(str::to_string)
                .unwrap_or_else(|| format!("site{sid}")),
            body,
            pos,
            quat,
        });
        Ok(())
    }

    fn read_tendons(&mut self, sec: &Element, model: &mut Model) -> Result<()> {
        for el in &sec.children {
            match el.name.as_str() {
                "fixed" => {
                    let a = self.attrs(el, "tendon", "main")?;
                    a.check(TENDON_ATTRS)?;
                    if a.f("armature", 0.0)? != 0.0 {
                        return Err(err(el, "tendon armature is not supported in this slice"));
                    }
                    for k in ["stiffnesspoly", "dampingpoly"] {
                        if let Some(v) = a.get(k) {
                            if parse_f64s(el, k, v)?.iter().any(|x| *x != 0.0) {
                                return Err(err(el, &format!("'{k}' is not supported")));
                            }
                        }
                    }
                    a.require_default("actuatorfrclimited", &["false", "auto"])?;
                    if a.tri("actuatorfrclimited")?.is_none()
                        && a.vn::<2>("actuatorfrcrange")?
                            .is_some_and(|r| !(r[0] == 0.0 && r[1] == 0.0))
                    {
                        return Err(err(
                            el,
                            "tendon actuatorfrcrange is not supported in this slice",
                        ));
                    }
                    if a.f("frictionloss", 0.0)? != 0.0 {
                        self.ignored
                            .push(format!("tendon frictionloss (line {})", el.line));
                    }
                    let mut wraps = Vec::new();
                    for j in &el.children {
                        if j.name != "joint" {
                            return Err(err(j, "fixed tendons hold only <joint> elements"));
                        }
                        let ja = A {
                            el: j,
                            map: j.attrs.iter().cloned().collect(),
                        };
                        ja.check(&["joint", "coef"])?;
                        let jn = ja.get("joint").ok_or_else(|| err(j, "missing joint"))?;
                        let jid = model
                            .joint_id(jn)
                            .ok_or_else(|| err(j, &format!("unknown joint '{jn}'")))?;
                        if !matches!(model.joints[jid].jtype, JointType::Hinge | JointType::Slide) {
                            return Err(err(j, "fixed tendons need hinge or slide joints"));
                        }
                        wraps.push((jid, ja.f("coef", 1.0)?));
                    }
                    let mut ls = [-1.0, -1.0];
                    if let Some(v) = a.get("springlength") {
                        let p = parse_f64s(el, "springlength", v)?;
                        match p.len() {
                            1 => ls = [p[0], p[0]],
                            2 => ls = [p[0], p[1]],
                            _ => return Err(err(el, "springlength needs 1 or 2 numbers")),
                        }
                    }
                    let mut solref = [0.02, 1.0];
                    if let Some(v) = a.get("solreflimit") {
                        let p = parse_f64s(el, "solreflimit", v)?;
                        solref[..p.len().min(2)].copy_from_slice(&p[..p.len().min(2)]);
                    }
                    let mut solimp = [0.9, 0.95, 0.001, 0.5, 2.0];
                    if let Some(v) = a.get("solimplimit") {
                        let p = parse_f64s(el, "solimplimit", v)?;
                        solimp[..p.len().min(5)].copy_from_slice(&p[..p.len().min(5)]);
                    }
                    let range = a.vn::<2>("range")?.unwrap_or([0.0, 0.0]);
                    let limited = match a.tri("limited")? {
                        Some(l) => l,
                        None => !(range[0] == 0.0 && range[1] == 0.0),
                    };
                    let tid = model.tendons.len();
                    model.tendons.push(Tendon {
                        name: el
                            .attr("name")
                            .map(str::to_string)
                            .unwrap_or_else(|| format!("tendon{tid}")),
                        wraps,
                        stiffness: a.f("stiffness", 0.0)?,
                        damping: a.f("damping", 0.0)?,
                        lengthspring: ls,
                        limited,
                        range,
                        solref,
                        solimp,
                        margin: a.f("margin", 0.0)?,
                    });
                }
                "spatial" => {
                    return Err(err(el, "spatial tendons are not supported in this slice"))
                }
                other => return Err(err(el, &format!("tendon type <{other}> is not supported"))),
            }
        }
        Ok(())
    }

    fn read_actuators(&mut self, sec: &Element, model: &mut Model) -> Result<()> {
        for el in &sec.children {
            let tag = el.name.as_str();
            if !matches!(
                tag,
                "general" | "motor" | "position" | "velocity" | "intvelocity" | "damper"
            ) {
                return Err(err(
                    el,
                    &format!("actuator <{tag}> is not supported in this slice"),
                ));
            }
            let cls = self.class(el, "main")?;
            let mut spec = cls.act.clone().unwrap_or_else(ActSpec::base);
            let own: Attrs = el.attrs.iter().cloned().collect();
            let a = A {
                el,
                map: own.clone(),
            };
            a.check(ACT_ATTRS)?;
            apply_actuator(el, &mut spec, &own)?;
            for (k, v) in &spec.extra {
                let zero = parse_f64s(el, k, v)?.iter().all(|x| *x == 0.0);
                if !zero {
                    return Err(err(
                        el,
                        &format!("actuator '{k}' is not supported in this slice"),
                    ));
                }
            }
            for k in [
                "jointinparent",
                "site",
                "body",
                "cranksite",
                "slidersite",
                "refsite",
            ] {
                if a.has(k) {
                    return Err(err(el, &format!("transmission '{k}' is not supported")));
                }
            }
            if a.i("actdim", -1)? > 1 {
                return Err(err(el, "actdim > 1 is not supported"));
            }
            for k in ["delay", "nsample"] {
                if a.f(k, 0.0)? != 0.0 {
                    return Err(err(el, &format!("actuator '{k}' is not supported")));
                }
            }
            let trn = match (a.get("joint"), a.get("tendon")) {
                (Some(j), None) => {
                    let jid = model
                        .joint_id(j)
                        .ok_or_else(|| err(el, &format!("unknown joint '{j}'")))?;
                    if !matches!(model.joints[jid].jtype, JointType::Hinge | JointType::Slide) {
                        return Err(err(
                            el,
                            "only hinge and slide joints can be actuated in this slice",
                        ));
                    }
                    Transmission::Joint(jid)
                }
                (None, Some(t)) => {
                    let tid = model
                        .tendons
                        .iter()
                        .position(|x| x.name == t)
                        .ok_or_else(|| err(el, &format!("unknown tendon '{t}'")))?;
                    Transmission::Tendon(tid)
                }
                _ => return Err(err(el, "an actuator needs exactly one of joint or tendon")),
            };
            if spec.gear[1..].iter().any(|g| *g != 0.0) {
                return Err(err(
                    el,
                    "gear components 2-6 are only meaningful for site transmissions",
                ));
            }
            for (nm, p) in [("gainprm", &spec.gainprm), ("biasprm", &spec.biasprm)] {
                if p[3..].iter().any(|x| *x != 0.0) {
                    return Err(err(
                        el,
                        &format!("{nm} entries beyond the third are not supported"),
                    ));
                }
            }
            if spec.dynprm[1..].iter().any(|x| *x != 0.0) {
                return Err(err(el, "dynprm entries beyond the first are not supported"));
            }
            // inheritrange
            let gaintype = spec.gaintype.unwrap_or(GainType::Fixed);
            let biastype = spec.biastype.unwrap_or(BiasType::None);
            let dyntype = spec.dyntype.unwrap_or(DynType::None);
            if spec.inheritrange > 0.0
                && gaintype == GainType::Fixed
                && spec.gainprm[0] == -spec.biasprm[1]
                && biastype == BiasType::Affine
            {
                let target = match trn {
                    Transmission::Joint(j) => model.joints[j].range,
                    Transmission::Tendon(t) => model.tendons[t].range,
                };
                if target[0] == target[1] {
                    return Err(err(el, "inheritrange used but the target has no range"));
                }
                let mean = 0.5 * (target[1] + target[0]);
                let radius = 0.5 * (target[1] - target[0]) * spec.inheritrange;
                let r = match dyntype {
                    DynType::Integrator => &mut spec.actrange,
                    _ => &mut spec.ctrlrange,
                };
                *r = [mean - radius, mean + radius];
            }
            let lim = |l: Option<bool>, r: [f64; 2], what: &str| -> Result<bool> {
                match l {
                    Some(v) => Ok(v),
                    None => {
                        let has = !(r[0] == 0.0 && r[1] == 0.0);
                        if has && !self.autolimits {
                            return Err(err(
                                el,
                                &format!("{what}range given, {what}limited auto, autolimits false"),
                            ));
                        }
                        Ok(has)
                    }
                }
            };
            let ctrllimited = lim(spec.ctrllimited, spec.ctrlrange, "ctrl")?;
            let forcelimited = lim(spec.forcelimited, spec.forcerange, "force")?;
            let actlimited = lim(spec.actlimited, spec.actrange, "act")?;
            let actadr = if dyntype == DynType::None {
                None
            } else {
                Some(
                    model
                        .actuators
                        .iter()
                        .filter(|x| x.actadr.is_some())
                        .count(),
                )
            };
            let aid = model.actuators.len();
            model.actuators.push(Actuator {
                name: el
                    .attr("name")
                    .map(str::to_string)
                    .unwrap_or_else(|| format!("actuator{aid}")),
                trn,
                gear: spec.gear[0],
                dyntype,
                gaintype,
                biastype,
                dynprm: [spec.dynprm[0], spec.dynprm[1], spec.dynprm[2]],
                gainprm: [spec.gainprm[0], spec.gainprm[1], spec.gainprm[2]],
                biasprm: [spec.biasprm[0], spec.biasprm[1], spec.biasprm[2]],
                ctrllimited,
                ctrlrange: spec.ctrlrange,
                forcelimited,
                forcerange: spec.forcerange,
                actlimited,
                actrange: spec.actrange,
                actearly: spec.actearly,
                actadr,
            });
        }
        Ok(())
    }

    fn read_equality(&mut self, sec: &Element, model: &mut Model) -> Result<()> {
        for el in &sec.children {
            let a = self.attrs(el, "equality", "main")?;
            a.check(EQ_ATTRS)?;
            let mut solref = [0.02, 1.0];
            a.prefix("solref", &mut solref)?;
            let mut solimp = [0.9, 0.95, 0.001, 0.5, 2.0];
            a.prefix("solimp", &mut solimp)?;
            let active = a.b("active", true)?;
            let body = |key: &str| -> Result<usize> {
                match a.get(key) {
                    None => Ok(0),
                    Some(n) => model
                        .body_id(n)
                        .ok_or_else(|| err(el, &format!("unknown body '{n}'"))),
                }
            };
            let kind = match el.name.as_str() {
                "connect" => {
                    if a.has("site1") || a.has("site2") {
                        let s1 = a.get("site1").ok_or_else(|| err(el, "site1 missing"))?;
                        let s2 = a.get("site2").ok_or_else(|| err(el, "site2 missing"))?;
                        let i1 = model.site_id(s1).ok_or_else(|| err(el, "unknown site1"))?;
                        let i2 = model.site_id(s2).ok_or_else(|| err(el, "unknown site2"))?;
                        let (b1, p1) = (model.sites[i1].body, model.sites[i1].pos);
                        let (b2, p2) = (model.sites[i2].body, model.sites[i2].pos);
                        ConstraintKind::Connect {
                            body1: b1,
                            body2: b2,
                            anchor1: p1,
                            anchor2: p2,
                        }
                    } else {
                        let b1 = body("body1")?;
                        let b2 = body("body2")?;
                        let anchor = a
                            .vn::<3>("anchor")?
                            .ok_or_else(|| err(el, "connect needs anchor"))?;
                        // anchor2: the same world point in body2's frame at qpos0
                        let anchor2 = crate::compile::point_in_other_body(model, b1, &anchor, b2);
                        ConstraintKind::Connect {
                            body1: b1,
                            body2: b2,
                            anchor1: anchor,
                            anchor2,
                        }
                    }
                }
                "weld" => {
                    if a.has("site1") || a.has("site2") {
                        return Err(err(el, "site-based weld is not supported in this slice"));
                    }
                    let b1 = body("body1")?;
                    let b2 = body("body2")?;
                    if a.f("torquescale", 1.0)? != 1.0 {
                        return Err(err(el, "weld torquescale other than 1 is not supported"));
                    }
                    let anchor = a.vn::<3>("anchor")?.unwrap_or([0.0; 3]);
                    let relpose = a.vn::<7>("relpose")?;
                    let (rpos, rquat) = match relpose {
                        Some(r) if r[3..] != [0.0; 4] => {
                            let mut q = [r[3], r[4], r[5], r[6]];
                            normalize4(&mut q);
                            ([r[0], r[1], r[2]], q)
                        }
                        _ => crate::compile::weld_relpose(model, b1, b2, &anchor),
                    };
                    ConstraintKind::Weld {
                        body1: b1,
                        body2: b2,
                        anchor,
                        relpos: rpos,
                        relquat: rquat,
                    }
                }
                "joint" => {
                    let j1n = a.get("joint1").ok_or_else(|| err(el, "joint1 missing"))?;
                    let j1 = model
                        .joint_id(j1n)
                        .ok_or_else(|| err(el, &format!("unknown joint '{j1n}'")))?;
                    let j2 = match a.get("joint2") {
                        None => None,
                        Some(n) => Some(
                            model
                                .joint_id(n)
                                .ok_or_else(|| err(el, &format!("unknown joint '{n}'")))?,
                        ),
                    };
                    let mut poly = [0.0, 1.0, 0.0, 0.0, 0.0];
                    a.prefix("polycoef", &mut poly)?;
                    for j in std::iter::once(j1).chain(j2) {
                        if !matches!(model.joints[j].jtype, JointType::Hinge | JointType::Slide) {
                            return Err(err(el, "joint equality needs hinge or slide joints"));
                        }
                    }
                    ConstraintKind::Coupling {
                        a: j1,
                        b: j2,
                        law: Coupling::Polynomial { coef: poly },
                    }
                }
                other => {
                    return Err(err(
                        el,
                        &format!("equality <{other}> is not supported in this slice"),
                    ))
                }
            };
            let cid = model.constraints.len();
            model.constraints.push(Constraint {
                name: el
                    .attr("name")
                    .map(str::to_string)
                    .unwrap_or_else(|| format!("equality{cid}")),
                kind,
                active,
                solref,
                solimp,
            });
        }
        Ok(())
    }

    fn read_keyframes(&mut self, sec: &Element, model: &mut Model) -> Result<()> {
        for el in sec.children_named("key") {
            let a = A {
                el,
                map: el.attrs.iter().cloned().collect(),
            };
            a.check(&[
                "name", "time", "qpos", "qvel", "act", "ctrl", "mpos", "mquat",
            ])?;
            let read = |k: &str, def: &[f64]| -> Result<Vec<f64>> {
                match a.get(k) {
                    None => Ok(def.to_vec()),
                    Some(v) => {
                        let p = parse_f64s(el, k, v)?;
                        if p.len() != def.len() {
                            return Err(err(el, &format!("key '{k}' needs {} numbers", def.len())));
                        }
                        Ok(p)
                    }
                }
            };
            let mut qpos = read("qpos", &model.qpos0)?;
            // MuJoCo normalises the quaternions of key qpos at compile time (mjuu_normvec)
            for j in &model.joints {
                let adr = match j.jtype {
                    JointType::Free => j.qposadr + 3,
                    JointType::Ball => j.qposadr,
                    _ => continue,
                };
                let q = &mut qpos[adr..adr + 4];
                let n2: f64 = q.iter().map(|x| x * x).sum();
                if n2 >= 1e-14 {
                    let n = math::sqrt(n2);
                    if (n - 1.0).abs() > 1e-14 {
                        for x in q.iter_mut() {
                            *x /= n;
                        }
                    }
                }
            }
            let k = Keyframe {
                name: a.get("name").unwrap_or("").to_string(),
                qpos,
                qvel: read("qvel", &vec![0.0; model.nv])?,
                ctrl: read("ctrl", &vec![0.0; model.nu])?,
                act: read("act", &vec![0.0; model.na])?,
            };
            model.keyframes.push(k);
        }
        Ok(())
    }
}

/// MuJoCo's compile check: every body with joints needs mass and principal inertia of at
/// least `mjMINVAL`, itself or through a chain of jointless (welded) descendants; otherwise
/// its degrees of freedom have no inertia and the dynamics are undefined.
fn check_moving_body_mass(model: &Model) -> Result<()> {
    fn valid(model: &Model, b: usize) -> bool {
        let body = &model.bodies[b];
        if body.mass >= math::MINVAL && body.inertia.iter().all(|&i| i >= math::MINVAL) {
            return true;
        }
        (b + 1..model.bodies.len())
            .filter(|&c| model.bodies[c].parent == b && model.bodies[c].jntnum == 0)
            .any(|c| valid(model, c))
    }
    for (b, body) in model.bodies.iter().enumerate().skip(1) {
        if body.jntnum > 0 && !valid(model, b) {
            return Err(DynError::Invalid(format!(
                "MJCF body '{}': mass and inertia of moving bodies must be larger than {:e} \
                 (MuJoCo rejects this model)",
                body.name,
                math::MINVAL
            )));
        }
    }
    Ok(())
}

/// Apply one actuator element (default or real) with MuJoCo's shortcut semantics.
fn apply_actuator(el: &Element, spec: &mut ActSpec, own: &Attrs) -> Result<()> {
    let a = A {
        el,
        map: own.clone(),
    };
    let tag = el.name.as_str();
    // common attributes
    if let Some(v) = a.tri("ctrllimited")? {
        spec.ctrllimited = Some(v);
    }
    if let Some(v) = a.tri("forcelimited")? {
        spec.forcelimited = Some(v);
    }
    if let Some(v) = a.tri("actlimited")? {
        spec.actlimited = Some(v);
    }
    if let Some(r) = a.vn::<2>("ctrlrange")? {
        spec.ctrlrange = r;
    }
    if let Some(r) = a.vn::<2>("forcerange")? {
        spec.forcerange = r;
    }
    if let Some(r) = a.vn::<2>("actrange")? {
        spec.actrange = r;
    }
    a.prefix("gear", &mut spec.gear)?;
    spec.actearly = a.b("actearly", spec.actearly)?;
    for k in ["armature", "damping", "dampingpoly"] {
        if let Some(v) = a.get(k) {
            spec.extra.insert(k.to_string(), v.to_string());
        }
    }
    match tag {
        "general" => {
            if let Some(v) = a.get("gaintype") {
                spec.gaintype = Some(match v {
                    "fixed" => GainType::Fixed,
                    "affine" => GainType::Affine,
                    o => return Err(err(el, &format!("gaintype '{o}' is not supported"))),
                });
            }
            if let Some(v) = a.get("biastype") {
                spec.biastype = Some(match v {
                    "none" => BiasType::None,
                    "affine" => BiasType::Affine,
                    o => return Err(err(el, &format!("biastype '{o}' is not supported"))),
                });
            }
            if let Some(v) = a.get("dyntype") {
                spec.dyntype = Some(match v {
                    "none" => DynType::None,
                    "integrator" => DynType::Integrator,
                    "filter" => DynType::Filter,
                    "filterexact" => DynType::FilterExact,
                    o => return Err(err(el, &format!("dyntype '{o}' is not supported"))),
                });
            }
            a.prefix("gainprm", &mut spec.gainprm)?;
            a.prefix("biasprm", &mut spec.biasprm)?;
            a.prefix("dynprm", &mut spec.dynprm)?;
        }
        "motor" | "position" | "velocity" | "intvelocity" | "damper" => {
            // shortcut parameters: element, else nearest default with the same shortcut
            let inherited = spec.shortcut.get(tag).copied().unwrap_or_default();
            let mut s = inherited;
            if let Some(v) = a.get("kp") {
                s.kp = Some(parse_one(el, "kp", v)?);
            }
            let kv = a.get("kv");
            let dr = a.get("dampratio");
            if kv.is_some() || dr.is_some() {
                s.kv = kv.map(|v| parse_one(el, "kv", v)).transpose()?;
                s.dampratio = dr.map(|v| parse_one(el, "dampratio", v)).transpose()?;
            }
            if let Some(v) = a.get("timeconst") {
                s.timeconst = Some(parse_one(el, "timeconst", v)?);
            }
            if let Some(v) = a.get("inheritrange") {
                s.inheritrange = Some(parse_one(el, "inheritrange", v)?);
            }
            if matches!(tag, "position" | "intvelocity") {
                let has_range = a.has(if tag == "position" {
                    "ctrlrange"
                } else {
                    "actrange"
                });
                if has_range && a.get("inheritrange").is_none() {
                    s.inheritrange = Some(0.0);
                } else if a.get("inheritrange").is_some()
                    && s.inheritrange.unwrap_or(0.0) > 0.0
                    && !has_range
                {
                    if tag == "position" {
                        spec.ctrlrange = [0.0, 0.0];
                    } else {
                        spec.actrange = [0.0, 0.0];
                    }
                }
            }
            spec.shortcut.insert(tag.to_string(), s);
            // SetControl
            spec.gainprm = [0.0; 10];
            spec.biasprm = [0.0; 10];
            spec.dynprm = [0.0; 10];
            spec.gainprm[0] = 1.0;
            spec.dynprm[0] = 1.0;
            spec.gaintype = Some(GainType::Fixed);
            spec.biastype = Some(BiasType::None);
            spec.dyntype = Some(DynType::None);
            spec.actearly = a.b("actearly", false)?;
            spec.actlimited = a.tri("actlimited")?;
            spec.inheritrange = 0.0;
            match tag {
                "motor" => {}
                "position" | "intvelocity" => {
                    let kp = s.kp.unwrap_or(1.0);
                    if s.kv.is_some() && s.dampratio.is_some() {
                        return Err(err(el, "kv and dampratio cannot both be defined"));
                    }
                    spec.gainprm[0] = kp;
                    spec.biasprm[1] = -kp;
                    if let Some(kv) = s.kv {
                        if kv < 0.0 {
                            return Err(err(el, "kv cannot be negative"));
                        }
                        spec.biasprm[2] = -kv;
                    }
                    if let Some(d) = s.dampratio {
                        if d < 0.0 {
                            return Err(err(el, "dampratio cannot be negative"));
                        }
                        spec.biasprm[2] = d;
                    }
                    if let Some(tc) = s.timeconst {
                        if tc < 0.0 {
                            return Err(err(el, "timeconst cannot be negative"));
                        }
                        spec.dynprm[0] = tc;
                        spec.dyntype = Some(if tc == 0.0 {
                            DynType::None
                        } else {
                            DynType::FilterExact
                        });
                    }
                    spec.biastype = Some(BiasType::Affine);
                    spec.inheritrange = s.inheritrange.unwrap_or(0.0);
                    if tag == "intvelocity" {
                        spec.dyntype = Some(DynType::Integrator);
                    }
                }
                "velocity" => {
                    let kv = s.kv.unwrap_or(1.0);
                    spec.gainprm[0] = kv;
                    spec.biasprm[2] = -kv;
                    spec.biastype = Some(BiasType::Affine);
                }
                _ => {
                    // damper: force = −kv·velocity·ctrl
                    let kv = s.kv.unwrap_or(0.0);
                    spec.gaintype = Some(GainType::Affine);
                    spec.gainprm = [0.0; 10];
                    spec.gainprm[2] = -kv;
                    spec.ctrllimited = Some(true);
                }
            }
        }
        o => {
            return Err(err(
                el,
                &format!("actuator <{o}> is not supported in this slice"),
            ))
        }
    }
    Ok(())
}

fn parse_one(el: &Element, k: &str, v: &str) -> Result<f64> {
    let p = parse_f64s(el, k, v)?;
    if p.len() != 1 {
        return Err(err(el, &format!("'{k}' needs one number")));
    }
    Ok(p[0])
}
