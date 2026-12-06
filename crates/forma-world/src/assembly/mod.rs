//! Assemblies: parts with named connectors, instances, mates, couplings, drives and deforming
//! members — the one object the language, the kinematic solver, the range-of-motion sweep,
//! the `ask` answers and the Blender push all share (`docs/world/ASSEMBLIES.md` §2).
//!
//! The contract is the set of serde types in this file. Everything is plain data: meshes are
//! *derived* from each part's generator call (`Part::source`) and are not serialised; the
//! content hash ([`Assembly::content_hash`]) covers the data and every mesh's own hash.
//!
//! Conventions: right-handed, Z up, metres, radians, seconds. A pose is `world_from_local`.
//! A connector is a frame on a part: `origin`, `axis` (its local z) and `ref_dir` (its local
//! x, made orthogonal to `axis`). A mate between connector `a` and connector `b` puts the
//! two frames together and leaves the motion of its kind: the mate's joint coordinates are
//! the motion of `b`'s frame relative to `a`'s frame (see [`MateKind`]).
//!
//! Sub-modules: [`la`] (small dense linear algebra), [`kin`] (assembly solve, mobility,
//! motion by continuation), [`mesh`] and [`parts`] (standard parts), [`sweep`] (range of
//! motion clearance), [`text`] (the compact text form), [`answer`] (`ask` answers),
//! [`export`] (bake package and checker manifest for the Blender push).

pub mod answer;
pub mod engine;
pub mod export;
pub mod kin;
pub mod la;
pub mod members;
pub mod mesh;
pub mod parts;
pub mod surface;
pub mod sweep;
pub mod text;

use std::collections::BTreeMap;
use std::sync::Arc;

use serde::{Deserialize, Serialize};

use crate::math::{Pose, Quat, V3};
use crate::types::TriMeshData;

/// Schema tag written into every serialised assembly.
pub const SCHEMA: &str = "forma.assembly/1";

// ---------------------------------------------------------------------------------------
// Small serialisable geometry
// ---------------------------------------------------------------------------------------

/// A rigid transform in files: translation (m) and unit quaternion `w, x, y, z`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Xf {
    pub t: [f64; 3],
    pub q: [f64; 4],
}

impl Default for Xf {
    fn default() -> Self {
        Self {
            t: [0.0; 3],
            q: [1.0, 0.0, 0.0, 0.0],
        }
    }
}

impl Xf {
    pub fn from_pose(p: &Pose) -> Self {
        let r = p.rotation;
        Self {
            t: [p.translation.x, p.translation.y, p.translation.z],
            q: [r.w, r.x, r.y, r.z],
        }
    }
    pub fn pose(&self) -> Pose {
        let q = Quat::from_xyzw(self.q[1], self.q[2], self.q[3], self.q[0]).normalize();
        Pose::from_parts(V3::from_array(self.t), q)
    }
}

/// A named frame on a part, in the part's local coordinates.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Connector {
    /// Unique within its part, e.g. `small_end`, `bore_3`, `lobe_in_2`.
    pub name: String,
    /// Origin, m, part-local.
    pub origin: [f64; 3],
    /// Unit axis (the frame's z): the hinge axis, the slide direction, the shaft axis.
    pub axis: [f64; 3],
    /// Reference direction (the frame's x), orthogonalised against `axis`: angle zero of a
    /// revolute mate is where the two reference directions agree.
    pub ref_dir: [f64; 3],
}

impl Connector {
    pub fn new(name: &str, origin: V3, axis: V3, ref_dir: V3) -> Self {
        Self {
            name: name.to_string(),
            origin: origin.to_array(),
            axis: axis.to_array(),
            ref_dir: ref_dir.to_array(),
        }
    }
    /// The connector as a pose `part_from_connector` (x = ref, z = axis).
    pub fn frame(&self) -> Pose {
        frame_from(
            V3::from_array(self.origin),
            V3::from_array(self.axis),
            V3::from_array(self.ref_dir),
        )
    }
}

/// Pose with origin `o`, local z along `z` and local x along `x` (orthogonalised).
pub fn frame_from(o: V3, z: V3, x: V3) -> Pose {
    let z = z.normalize_or(V3::Z);
    let mut x = x - z * x.dot(z);
    if x.length() < 1e-9 {
        x = z.any_orthonormal_vector();
    }
    let x = x.normalize();
    let y = z.cross(x);
    let m = crate::math::M3::from_cols(x, y, z);
    Pose::from_parts(o, Quat::from_mat3(&m).normalize())
}

// ---------------------------------------------------------------------------------------
// Parts and instances
// ---------------------------------------------------------------------------------------

/// How a part's mesh is made: a standard-part generator and its parameters (SI units), or a
/// mesh supplied from outside (the kernel, an import) identified by its content hash.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PartSource {
    /// Generator name from [`parts::GENERATORS`], or `"mesh"` for an external mesh.
    pub generator: String,
    /// Parameters by name, SI units (lengths m, angles rad). Ordered for stable hashing.
    pub params: BTreeMap<String, f64>,
    /// List parameters (phases, profiles), by name.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub lists: BTreeMap<String, Vec<f64>>,
}

/// A rigid part definition. Instances share it (and its mesh).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Part {
    pub name: String,
    pub source: PartSource,
    /// Physical material name (see `world::materials`), e.g. `steel`, `aluminium`.
    pub material: String,
    /// Optional named finish for rendering (filled by the `model` track's finish library);
    /// `None` means plain Principled parameters from [`Part::look`].
    #[serde(default)]
    pub finish: Option<String>,
    /// Plain render parameters used until a finish library is present.
    #[serde(default)]
    pub look: Look,
    /// Named frames. The generator provides them; the text form may add more.
    pub connectors: Vec<Connector>,
    /// Relation hints from the generator (`teeth`, `pitch_radius`, `module`, `lead`,
    /// `stroke`…), SI units. Used to derive couplings (meshing two gears gives the ratio).
    #[serde(default)]
    pub hints: BTreeMap<String, f64>,
    /// Hex SHA-256 of the mesh (vertices and triangles, little-endian f64/u32).
    #[serde(default)]
    pub mesh_hash: String,
    /// The mesh in part-local coordinates; derived, never serialised.
    #[serde(skip)]
    pub mesh: Arc<TriMeshData>,
}

impl Part {
    pub fn connector(&self, name: &str) -> Option<&Connector> {
        self.connectors.iter().find(|c| c.name == name)
    }
}

/// Principled-BSDF parameters for a part with no named finish.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Look {
    /// Linear RGB base colour.
    pub color: [f64; 3],
    pub metallic: f64,
    pub roughness: f64,
}

impl Default for Look {
    fn default() -> Self {
        Self {
            color: [0.6, 0.6, 0.62],
            metallic: 1.0,
            roughness: 0.35,
        }
    }
}

/// One placed copy of a part: a rigid body of the mechanism.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Instance {
    /// Unique body name (`piston_3`, `bolt_head_7`).
    pub name: String,
    /// Index into [`Assembly::parts`].
    pub part: usize,
    /// Where the part was put (`world_from_part`). Mates override it for every body reached
    /// from the ground; it is the starting guess for joint coordinates.
    pub rest: Xf,
    /// Overrides the part's finish name.
    #[serde(default)]
    pub finish: Option<String>,
}

/// A connector on an instance: `piston_1.pin`.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct ConnRef {
    pub instance: String,
    pub connector: String,
}

impl ConnRef {
    pub fn new(instance: &str, connector: &str) -> Self {
        Self {
            instance: instance.to_string(),
            connector: connector.to_string(),
        }
    }
    /// `instance.connector`
    pub fn text(&self) -> String {
        format!("{}.{}", self.instance, self.connector)
    }
}

/// A connector added to one instance only (an anchor on the ground, a point on a link).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct InstConnector {
    pub instance: String,
    pub connector: Connector,
}

// ---------------------------------------------------------------------------------------
// Mates, couplings, drives, members, expectations
// ---------------------------------------------------------------------------------------

/// What a mate leaves free. Coordinates `q` are the motion of `b`'s frame in `a`'s frame
/// (x = reference direction, z = axis):
///
/// | kind | coordinates | joint transform `a_from_b` |
/// |---|---|---|
/// | `fixed` | — | identity |
/// | `revolute` | angle | Rz(q0) |
/// | `prismatic` | slide | T(z·q0) |
/// | `cylindrical` | angle, slide | Rz(q0)·T(z·q1) |
/// | `screw` | angle | Rz(q0)·T(z·lead·q0/2π) |
/// | `ball` | rotation vector | exp(q)·R0 |
/// | `universal` | two angles | Rx(q0)·Ry(q1) (cross pins along a.x and b.y) |
/// | `planar` | x, y, angle | T(x·q0 + y·q1)·Rz(q2) |
/// | `pin_slot` | slide, angle | T(x·q0)·Rz(q1) (slot along a.x, pin along z) |
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum MateKind {
    Fixed,
    Revolute,
    Prismatic,
    Cylindrical,
    /// `lead`: metres of advance per turn (positive: right-hand about the axis).
    Screw {
        lead: f64,
    },
    Ball,
    Universal,
    Planar,
    PinSlot,
}

impl MateKind {
    /// Number of joint coordinates.
    pub fn dof(&self) -> usize {
        match self {
            MateKind::Fixed => 0,
            MateKind::Revolute | MateKind::Prismatic | MateKind::Screw { .. } => 1,
            MateKind::Cylindrical | MateKind::Universal | MateKind::PinSlot => 2,
            MateKind::Ball | MateKind::Planar => 3,
        }
    }
    /// The word used in the text form and in messages.
    pub fn word(&self) -> &'static str {
        match self {
            MateKind::Fixed => "fixed",
            MateKind::Revolute => "revolute",
            MateKind::Prismatic => "prismatic",
            MateKind::Cylindrical => "cylindrical",
            MateKind::Screw { .. } => "screw",
            MateKind::Ball => "ball",
            MateKind::Universal => "universal",
            MateKind::Planar => "planar",
            MateKind::PinSlot => "pin_slot",
        }
    }
    /// Whether coordinate `i` is an angle (rad) rather than a length (m).
    pub fn is_angle(&self, i: usize) -> bool {
        match self {
            MateKind::Fixed => false,
            MateKind::Revolute | MateKind::Screw { .. } | MateKind::Ball | MateKind::Universal => {
                true
            }
            MateKind::Prismatic => false,
            MateKind::Cylindrical => i == 0,
            MateKind::Planar => i == 2,
            MateKind::PinSlot => i == 1,
        }
    }
    /// The coordinate a coupling or drive means when it names only the mate: the rotation of
    /// a revolute/cylindrical/screw/pin-slot mate, the slide of a prismatic one.
    pub fn primary(&self) -> usize {
        match self {
            MateKind::PinSlot => 1,
            _ => 0,
        }
    }
}

/// A relation between two connectors.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Mate {
    /// Unique; defaults to `<a.instance>~<b.instance>`.
    pub name: String,
    pub kind: MateKind,
    pub a: ConnRef,
    pub b: ConnRef,
    /// Range of the primary coordinate (rad or m), if the mate has a stop.
    #[serde(default)]
    pub limits: Option<[f64; 2]>,
    /// Starting value of the coordinates when the rest poses do not say (rad or m).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub initial: Vec<f64>,
}

/// One coordinate of a mate: `dof` indexes the mate's coordinates (see [`MateKind`]);
/// `None` means the primary one.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CoordRef {
    pub mate: String,
    #[serde(default)]
    pub dof: Option<usize>,
}

impl CoordRef {
    pub fn mate(name: &str) -> Self {
        Self {
            mate: name.to_string(),
            dof: None,
        }
    }
}

/// How a follower touches a cam.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Follower {
    /// A flat face perpendicular to the follower's travel (bucket tappet).
    Flat,
    /// A roller of this radius on the travel line.
    Roller { radius: f64 },
}

/// A scalar relation g(q_a, q_b) = 0 between joint coordinates (`ASSEMBLIES.md` §2). The
/// constant phase of every relation is taken from the assembled starting pose, so the
/// relation holds where the parts were put (teeth clocked by the generator stay meshed).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Coupling {
    /// Two gears in mesh. With `ratio`, Δq_b = ratio·Δq_a as written. With `teeth`
    /// `[z_a, z_b]`, the sign comes from the geometry: an external mesh turns the pair in
    /// opposite senses about parallel axes, an internal one (`internal`) in the same sense.
    /// `carrier`: the mate of the arm both gear axes are fixed to (planetary trains); a gear
    /// whose mate is not on the carrier is measured relative to it (Willis).
    Gear {
        a: CoordRef,
        b: CoordRef,
        #[serde(default)]
        ratio: Option<f64>,
        #[serde(default)]
        teeth: Option<[f64; 2]>,
        #[serde(default)]
        internal: bool,
        #[serde(default)]
        carrier: Option<CoordRef>,
    },
    /// Rack and pinion: Δslide_b = pitch_radius·Δangle_a.
    Rack {
        a: CoordRef,
        b: CoordRef,
        pitch_radius: f64,
    },
    /// Screw coupling between a rotation and a slide: Δslide_b = lead/2π·Δangle_a.
    Screw { a: CoordRef, b: CoordRef, lead: f64 },
    /// Belt or chain over two wheels of pitch radii `r1` (on a) and `r2` (on b):
    /// Δq_b = ±(r1/r2)·Δq_a; `crossed` reverses the sense.
    Belt {
        a: CoordRef,
        b: CoordRef,
        r1: f64,
        r2: f64,
        #[serde(default)]
        crossed: bool,
    },
    /// Δq_b = k·Δq_a (mimic).
    Linear { a: CoordRef, b: CoordRef, k: f64 },
    /// A cam turned by mate `cam` pushes the follower whose contact connector is `face`
    /// (its axis is the follower's travel direction, pointing away from the cam). The lift
    /// is the cam section's support (flat) or roller-centre offset curve, measured on the
    /// cam part's actual mesh in the plane of the connector `section` (on the cam part,
    /// axis = cam axis). The follower's own mate must leave the travel free.
    Cam {
        cam: CoordRef,
        follower: CoordRef,
        section: ConnRef,
        face: ConnRef,
        kind: Follower,
    },
    /// Geneva drive with `n` slots: the wheel (b) indexes 2π/n per turn of the driver (a)
    /// and dwells otherwise; the index is centred where the driver angle is 0 mod 2π.
    Geneva { a: CoordRef, b: CoordRef, n: u32 },
}

/// The motion given to a driven coordinate.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Motion {
    /// q = start + per_frame·(frame − first frame); rad or m.
    Constant { start: f64, per_frame: f64 },
    /// One value per frame, from the first frame.
    Profile { values: Vec<f64> },
}

/// An input coordinate and its motion.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Drive {
    pub coord: CoordRef,
    pub motion: Motion,
}

/// A deforming or derived member, generated per frame from the solved motion.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Member {
    /// A compression spring instance stretched between two seats: its axis runs from
    /// `seat` to `end`, carried by `seat`'s body and scaled along its axis.
    Spring {
        instance: String,
        seat: ConnRef,
        end: ConnRef,
    },
    /// A roller chain (or toothed belt) around sprockets. `wheels` are sprocket instances
    /// (their mates' axes must be parallel; all wraps outside), `links` the link instances in
    /// order along the loop; `parts` the alternating link parts. Link poses come from the
    /// first wheel's rotation.
    Chain {
        wheels: Vec<String>,
        links: Vec<String>,
        pitch: f64,
    },
}

/// A functional requirement stated once and checked on every edit.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Expect {
    /// Travel (max − min along its motion) of an instance's origin, m.
    Travel {
        instance: String,
        value: f64,
        tol: f64,
    },
    /// Turns of `a` : turns of `b` = num : den (signs ignored unless `signed`).
    Ratio {
        a: String,
        b: String,
        num: f64,
        den: f64,
        #[serde(default)]
        signed: bool,
    },
    /// No interference anywhere in the motion, and clearance ≥ `min` m.
    Clear { min: f64 },
    /// A mate's primary coordinate sweeps at least `value` (rad or m).
    Opens { mate: String, value: f64 },
    /// The mechanism has this many degrees of freedom before drives.
    Dof { n: usize },
}

/// The assembly: the system-of-record object.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Assembly {
    pub schema: String,
    pub name: String,
    /// Part definitions (shared meshes).
    pub parts: Vec<Part>,
    /// Bodies.
    pub instances: Vec<Instance>,
    /// Extra connectors on single instances.
    #[serde(default)]
    pub connectors: Vec<InstConnector>,
    pub mates: Vec<Mate>,
    #[serde(default)]
    pub couplings: Vec<Coupling>,
    #[serde(default)]
    pub drives: Vec<Drive>,
    #[serde(default)]
    pub members: Vec<Member>,
    #[serde(default)]
    pub expects: Vec<Expect>,
    /// The instance fixed to the world. Its rest pose is where it stays.
    pub ground: String,
    /// Frames per second and inclusive frame range of the motion.
    pub fps: f64,
    pub frames: [i32; 2],
    /// Named parameters the description declared (`bore`, `stroke`…), SI units.
    #[serde(default)]
    pub params: BTreeMap<String, f64>,
    /// Named number lists the description declared (`firing_order`), unitless.
    #[serde(default)]
    pub param_lists: BTreeMap<String, Vec<f64>>,
}

impl Default for Assembly {
    fn default() -> Self {
        Self {
            schema: SCHEMA.to_string(),
            name: "assembly".into(),
            parts: Vec::new(),
            instances: Vec::new(),
            connectors: Vec::new(),
            mates: Vec::new(),
            couplings: Vec::new(),
            drives: Vec::new(),
            members: Vec::new(),
            expects: Vec::new(),
            ground: String::new(),
            fps: 24.0,
            frames: [1, 1],
            params: BTreeMap::new(),
            param_lists: BTreeMap::new(),
        }
    }
}

/// Errors that name what to change.
#[derive(Clone, Debug, PartialEq)]
pub struct AsmError {
    /// Stable code, e.g. `NO_CONNECTOR`, `UNKNOWN_PART`.
    pub code: &'static str,
    /// What is wrong, naming the part / mate / connector.
    pub message: String,
    /// What to change.
    pub fix: String,
}

impl std::fmt::Display for AsmError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {} → {}", self.code, self.message, self.fix)
    }
}

impl AsmError {
    pub fn new(code: &'static str, message: impl Into<String>, fix: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
            fix: fix.into(),
        }
    }
}

impl Assembly {
    pub fn new(name: &str) -> Self {
        Self {
            name: name.to_string(),
            ..Self::default()
        }
    }

    pub fn part_index(&self, name: &str) -> Option<usize> {
        self.parts.iter().position(|p| p.name == name)
    }
    pub fn instance_index(&self, name: &str) -> Option<usize> {
        self.instances.iter().position(|p| p.name == name)
    }
    pub fn mate_index(&self, name: &str) -> Option<usize> {
        self.mates.iter().position(|m| m.name == name)
    }
    pub fn part_of(&self, instance: usize) -> &Part {
        &self.parts[self.instances[instance].part]
    }

    /// Adds a part definition (or returns the existing one with the same name).
    pub fn add_part(&mut self, part: Part) -> usize {
        if let Some(i) = self.part_index(&part.name) {
            return i;
        }
        self.parts.push(part);
        self.parts.len() - 1
    }

    /// Adds an instance of part `part` at `rest`.
    pub fn add_instance(&mut self, name: &str, part: usize, rest: Pose) -> usize {
        self.instances.push(Instance {
            name: name.to_string(),
            part,
            rest: Xf::from_pose(&rest),
            finish: None,
        });
        self.instances.len() - 1
    }

    /// Adds a mate `a` (`inst.conn`) to `b`; returns its name.
    pub fn mate(&mut self, kind: MateKind, a: &str, b: &str) -> String {
        let (ai, ac) = split_ref(a);
        let (bi, bc) = split_ref(b);
        let mut name = format!("{ai}~{bi}");
        let mut k = 2;
        while self.mate_index(&name).is_some() {
            name = format!("{ai}~{bi}#{k}");
            k += 1;
        }
        self.mates.push(Mate {
            name: name.clone(),
            kind,
            a: ConnRef::new(ai, ac),
            b: ConnRef::new(bi, bc),
            limits: None,
            initial: Vec::new(),
        });
        name
    }

    /// Adds a connector to one instance.
    pub fn add_connector(&mut self, instance: &str, c: Connector) {
        self.connectors.push(InstConnector {
            instance: instance.to_string(),
            connector: c,
        });
    }

    /// Looks a connector up on an instance (instance-only connectors first).
    pub fn connector(&self, r: &ConnRef) -> Result<Connector, AsmError> {
        let Some(ii) = self.instance_index(&r.instance) else {
            return Err(AsmError::new(
                "UNKNOWN_INSTANCE",
                format!("no part instance named '{}'", r.instance),
                format!(
                    "use one of: {}",
                    names_hint(self.instances.iter().map(|i| i.name.as_str()))
                ),
            ));
        };
        if let Some(c) = self
            .connectors
            .iter()
            .find(|c| c.instance == r.instance && c.connector.name == r.connector)
        {
            return Ok(c.connector.clone());
        }
        let p = self.part_of(ii);
        if let Some(c) = p.connector(&r.connector) {
            return Ok(c.clone());
        }
        let mut names: Vec<&str> = p.connectors.iter().map(|c| c.name.as_str()).collect();
        names.extend(
            self.connectors
                .iter()
                .filter(|c| c.instance == r.instance)
                .map(|c| c.connector.name.as_str()),
        );
        Err(AsmError::new(
            "NO_CONNECTOR",
            format!("{} has no connector '{}'", r.instance, r.connector),
            format!(
                "use one of {}.{{{}}}",
                r.instance,
                names_hint(names.into_iter())
            ),
        ))
    }

    /// SHA-256 over the canonical JSON of the assembly (mesh hashes included).
    pub fn content_hash(&self) -> String {
        let js = serde_json::to_vec(self).unwrap_or_default();
        let mut h = crate::bridge::sha256::Sha256::new();
        h.update(&js);
        hex(&h.finish())
    }

    /// Total triangles over all instances, and over unique parts.
    pub fn triangle_counts(&self) -> (usize, usize) {
        let uniq: usize = self.parts.iter().map(|p| p.mesh.tris.len()).sum();
        let all: usize = self
            .instances
            .iter()
            .map(|i| self.parts[i.part].mesh.tris.len())
            .sum();
        (all, uniq)
    }
}

/// Splits `inst.conn` (the connector name may itself contain no dots).
pub fn split_ref(s: &str) -> (&str, &str) {
    match s.rfind('.') {
        Some(i) => (&s[..i], &s[i + 1..]),
        None => (s, "origin"),
    }
}

/// Up to 8 names, comma-separated, for fix hints.
pub fn names_hint<'a>(it: impl Iterator<Item = &'a str>) -> String {
    let v: Vec<&str> = it.collect();
    let n = v.len();
    let mut s = v.into_iter().take(8).collect::<Vec<_>>().join(", ");
    if n > 8 {
        s.push_str(&format!(", … ({n} in all)"));
    }
    s
}

/// Lower-case hex.
pub fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

/// SHA-256 of a mesh's vertices (f64 LE) and triangles (u32 LE).
pub fn mesh_hash(m: &TriMeshData) -> String {
    let mut h = crate::bridge::sha256::Sha256::new();
    for v in &m.verts {
        for c in v.to_array() {
            h.update(&c.to_le_bytes());
        }
    }
    for t in &m.tris {
        for c in t {
            h.update(&c.to_le_bytes());
        }
    }
    hex(&h.finish())
}
