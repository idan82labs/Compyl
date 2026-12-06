//! Basic URDF loader. A URDF is translated to MJCF with the conventions of MuJoCo's URDF
//! importer and compiled by [`crate::mjcf`], so a URDF model is compared with MuJoCo's own
//! import of the same file.
//!
//! **Supported:** `<robot>` with `<link>` (`<inertial>` with `<origin xyz rpy>`, `<mass>`,
//! `<inertia>`; `<collision>` with `<origin>` and a `box`, `cylinder`, `sphere`, `capsule`
//! or `mesh` (`filename`, `scale`) geometry, emitted as geoms with MuJoCo's defaults;
//! `<visual>` is dropped, as MuJoCo's importer drops it) and
//! `<joint>` of type `revolute` (hinge with range), `continuous` (unlimited hinge),
//! `prismatic` (slide with range), `fixed` and `floating` (free joint), with `<origin>`,
//! `<axis>` (default `1 0 0`), `<limit lower upper effort>` (`effort` becomes the joint's
//! actuator force range, as in MuJoCo's importer; `velocity` is ignored, as there),
//! `<dynamics damping friction>` (friction becomes `frictionloss`); `<calibration>` and `<safety_controller>` are skipped;
//! robot-level `<material>`, `<transmission>` and `<gazebo>` are skipped.
//!
//! **Conventions (as MuJoCo's importer):** the root link is fixed to the world; links joined
//! by `fixed` joints are fused into their parent body (MuJoCo's default `fusestatic` for
//! URDF): their mass, centre of mass and inertia are merged, and links fused into the world
//! vanish, while their collision geoms move to the body they are fused into (the world for
//! links fused into the root); `rpy` is the extrinsic X–Y–Z rotation `Rz(y) Ry(p) Rx(r)`;
//! bodies are emitted depth-first with children in file order of their joints. Mesh file names
//! are resolved against the URDF's directory; `package://` URIs fail loudly.
//!
//! **Fails loudly:** `planar` joints, `<mimic>`, a moving link without `<inertial>`, a link
//! with collision geometry but no `<inertial>` (MuJoCo would derive its mass from the
//! geometry) unless it is fused into the world, unknown collision geometry,
//! (inertia from meshes is not computed), several roots, cycles, unknown joint types and
//! unknown elements inside `<link>` or `<joint>`.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;

use crate::math::{cos, mat2quat, mat_mul, mat_vec, sin, transpose, M3, V3};
use crate::xml::{self, Element};
use crate::{mjcf, DynError, Model, Result};

/// Load a URDF file (mesh files are resolved against its directory).
pub fn load_file(path: impl AsRef<Path>) -> Result<Model> {
    let path = path.as_ref();
    let text = std::fs::read_to_string(path)
        .map_err(|e| DynError::Io(format!("{}: {e}", path.display())))?;
    let dir = path.parent().map(Path::to_path_buf).unwrap_or_default();
    mjcf::load_str(&to_mjcf_in(&text, &dir)?)
}

/// Load a URDF document from a string (mesh files relative to the working directory).
pub fn load_str(text: &str) -> Result<Model> {
    mjcf::load_str(&to_mjcf(text)?)
}

#[derive(Clone, Copy)]
struct Pose {
    p: V3,
    r: M3,
}

const IDENT: Pose = Pose {
    p: [0.0; 3],
    r: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
};

impl Pose {
    /// `self ∘ other`: `other` expressed in the frame of `self`.
    fn then(&self, o: &Pose) -> Pose {
        let q = mat_vec(&self.r, &o.p);
        Pose {
            p: [self.p[0] + q[0], self.p[1] + q[1], self.p[2] + q[2]],
            r: mat_mul(&self.r, &o.r),
        }
    }
}

/// Mass properties in some frame: mass, centre of mass, inertia about the centre of mass.
#[derive(Clone, Copy)]
struct Mass {
    m: f64,
    c: V3,
    i: M3,
}

struct Link {
    name: String,
    inertial: Option<Mass>,
    /// Collision geoms: pose in the link frame and the MJCF attributes of the shape.
    collisions: Vec<(Pose, String)>,
}

struct Joint {
    name: String,
    jtype: String,
    parent: usize,
    child: usize,
    origin: Pose,
    axis: V3,
    range: Option<[f64; 2]>,
    /// `|effort|` of `<limit>`, which MuJoCo's importer turns into the joint's
    /// `actuatorfrcrange = [−effort, effort]` (non-continuous joints, effort > 0).
    effort: f64,
    damping: f64,
    friction: f64,
}

fn err(e: &Element, msg: &str) -> DynError {
    DynError::Unsupported(format!("URDF line {} <{}>: {msg}", e.line, e.name))
}

fn nums<const N: usize>(e: &Element, key: &str, default: [f64; N]) -> Result<[f64; N]> {
    let Some(s) = e.attr(key) else {
        return Ok(default);
    };
    let v: Vec<f64> = s
        .split_whitespace()
        .map(|t| t.parse::<f64>())
        .collect::<std::result::Result<_, _>>()
        .map_err(|_| err(e, &format!("attribute '{key}': cannot read numbers '{s}'")))?;
    v.try_into()
        .map_err(|_| err(e, &format!("attribute '{key}' needs {N} numbers")))
}

fn num(e: &Element, key: &str, default: Option<f64>) -> Result<f64> {
    match e.attr(key) {
        Some(s) => s
            .trim()
            .parse()
            .map_err(|_| err(e, &format!("attribute '{key}': cannot read number '{s}'"))),
        None => default.ok_or_else(|| err(e, &format!("attribute '{key}' is required"))),
    }
}

/// `Rz(y) Ry(p) Rx(r)`.
fn rpy_mat(rpy: &V3) -> M3 {
    let (sr, cr) = (sin(rpy[0]), cos(rpy[0]));
    let (sp, cp) = (sin(rpy[1]), cos(rpy[1]));
    let (sy, cy) = (sin(rpy[2]), cos(rpy[2]));
    [
        cy * cp,
        cy * sp * sr - sy * cr,
        cy * sp * cr + sy * sr,
        sy * cp,
        sy * sp * sr + cy * cr,
        sy * sp * cr - cy * sr,
        -sp,
        cp * sr,
        cp * cr,
    ]
}

fn origin(e: &Element) -> Result<Pose> {
    match e.children_named("origin").next() {
        Some(o) => Ok(Pose {
            p: nums(o, "xyz", [0.0; 3])?,
            r: rpy_mat(&nums(o, "rpy", [0.0; 3])?),
        }),
        None => Ok(IDENT),
    }
}

/// MJCF `type`/`size` (or `mesh`) attributes for a URDF `<geometry>`, registering meshes.
fn read_geometry(
    c: &Element,
    dir: &Path,
    meshes: &mut Vec<(String, String, V3)>,
) -> Result<String> {
    let g = c
        .children_named("geometry")
        .next()
        .ok_or_else(|| err(c, "no <geometry>"))?;
    let shape = match g.children.as_slice() {
        [one] => one,
        _ => return Err(err(g, "<geometry> needs exactly one shape")),
    };
    Ok(match shape.name.as_str() {
        "box" => {
            let s = nums(shape, "size", [0.0; 3])?;
            format!(
                r#"type="box" size="{:?} {:?} {:?}""#,
                s[0] / 2.0,
                s[1] / 2.0,
                s[2] / 2.0
            )
        }
        "cylinder" | "capsule" => format!(
            r#"type="{}" size="{:?} {:?}""#,
            shape.name,
            num(shape, "radius", None)?,
            num(shape, "length", None)? / 2.0
        ),
        "sphere" => format!(r#"type="sphere" size="{:?}""#, num(shape, "radius", None)?),
        "mesh" => {
            let f = shape
                .attr("filename")
                .ok_or_else(|| err(shape, "mesh without filename"))?;
            if f.contains("://") {
                return Err(err(shape, &format!("mesh URI '{f}' cannot be resolved")));
            }
            let path = dir.join(f);
            let scale = nums(shape, "scale", [1.0; 3])?;
            let file = path.display().to_string();
            let k = match meshes.iter().position(|m| m.1 == file && m.2 == scale) {
                Some(k) => k,
                None => {
                    let stem = path
                        .file_stem()
                        .map(|s| s.to_string_lossy().into_owned())
                        .unwrap_or_else(|| "mesh".into());
                    let taken = meshes
                        .iter()
                        .filter(|m| m.0 == stem || m.0.starts_with(&format!("{stem}_")))
                        .count();
                    let name = if taken == 0 {
                        stem
                    } else {
                        format!("{stem}_{taken}")
                    };
                    meshes.push((name, file, scale));
                    meshes.len() - 1
                }
            };
            format!(r#"type="mesh" mesh="{}""#, meshes[k].0)
        }
        other => return Err(err(shape, &format!("geometry <{other}> is not supported"))),
    })
}

fn read_link(e: &Element, dir: &Path, meshes: &mut Vec<(String, String, V3)>) -> Result<Link> {
    let name = e
        .attr("name")
        .ok_or_else(|| err(e, "link without name"))?
        .to_string();
    let mut inertial = None;
    let mut collisions = Vec::new();
    for c in &e.children {
        match c.name.as_str() {
            "inertial" => {
                let o = origin(c)?;
                let m = num(
                    c.children_named("mass")
                        .next()
                        .ok_or_else(|| err(c, "no <mass>"))?,
                    "value",
                    None,
                )?;
                let ie = c
                    .children_named("inertia")
                    .next()
                    .ok_or_else(|| err(c, "no <inertia>"))?;
                let g = |k: &str| num(ie, k, Some(0.0));
                let (xx, yy, zz) = (g("ixx")?, g("iyy")?, g("izz")?);
                let (xy, xz, yz) = (g("ixy")?, g("ixz")?, g("iyz")?);
                let local = [xx, xy, xz, xy, yy, yz, xz, yz, zz];
                // inertia about the centre of mass in link axes: R I Rᵀ
                let i = mat_mul(&mat_mul(&o.r, &local), &transpose(&o.r));
                inertial = Some(Mass { m, c: o.p, i });
            }
            "visual" => {}
            "collision" => collisions.push((origin(c)?, read_geometry(c, dir, meshes)?)),
            other => {
                return Err(err(
                    c,
                    &format!("element <{other}> in <link> is not supported"),
                ))
            }
        }
    }
    Ok(Link {
        name,
        inertial,
        collisions,
    })
}

fn read_joint(e: &Element, ids: &BTreeMap<String, usize>) -> Result<Joint> {
    let name = e
        .attr("name")
        .ok_or_else(|| err(e, "joint without name"))?
        .to_string();
    let jtype = e
        .attr("type")
        .ok_or_else(|| err(e, "joint without type"))?
        .to_string();
    if !matches!(
        jtype.as_str(),
        "revolute" | "continuous" | "prismatic" | "fixed" | "floating"
    ) {
        return Err(err(e, &format!("joint type '{jtype}' is not supported")));
    }
    let link_of = |tag: &str| -> Result<usize> {
        let c = e
            .children_named(tag)
            .next()
            .ok_or_else(|| err(e, &format!("no <{tag}>")))?;
        let l = c.attr("link").ok_or_else(|| err(c, "no link attribute"))?;
        ids.get(l)
            .copied()
            .ok_or_else(|| err(c, &format!("unknown link '{l}'")))
    };
    let (parent, child) = (link_of("parent")?, link_of("child")?);
    let mut j = Joint {
        name,
        jtype,
        parent,
        child,
        origin: origin(e)?,
        axis: [1.0, 0.0, 0.0],
        range: None,
        effort: 0.0,
        damping: 0.0,
        friction: 0.0,
    };
    for c in &e.children {
        match c.name.as_str() {
            "origin" | "parent" | "child" | "calibration" | "safety_controller" => {}
            "axis" => j.axis = nums(c, "xyz", [1.0, 0.0, 0.0])?,
            "limit" => {
                // MuJoCo's importer: a continuous joint is unlimited; otherwise the range is
                // used only when both bounds are given and lower < upper (equal bounds: the
                // limit is ignored), and |effort| > 0 becomes the actuator force range
                if j.jtype != "continuous" {
                    let (has_lo, has_hi) = (c.attr("lower").is_some(), c.attr("upper").is_some());
                    let (lo, hi) = (num(c, "lower", Some(0.0))?, num(c, "upper", Some(0.0))?);
                    if has_lo && has_hi && lo < hi {
                        j.range = Some([lo, hi]);
                    }
                    j.effort = num(c, "effort", Some(0.0))?.abs();
                }
            }
            "dynamics" => {
                j.damping = num(c, "damping", Some(0.0))?;
                j.friction = num(c, "friction", Some(0.0))?;
            }
            "mimic" => return Err(err(c, "<mimic> is not supported in this slice")),
            other => {
                return Err(err(
                    c,
                    &format!("element <{other}> in <joint> is not supported"),
                ))
            }
        }
    }
    Ok(j)
}

/// Mass properties of `a` and `b` (same frame) combined.
fn merge(a: Option<Mass>, b: Mass) -> Mass {
    let Some(a) = a else {
        return b;
    };
    let m = a.m + b.m;
    if m <= 0.0 {
        return Mass {
            m: 0.0,
            c: a.c,
            i: [0.0; 9],
        };
    }
    let c = [
        (a.m * a.c[0] + b.m * b.c[0]) / m,
        (a.m * a.c[1] + b.m * b.c[1]) / m,
        (a.m * a.c[2] + b.m * b.c[2]) / m,
    ];
    let mut i = [0.0; 9];
    for x in [&a, &b] {
        let d = [x.c[0] - c[0], x.c[1] - c[1], x.c[2] - c[2]];
        let dd = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        for r in 0..3 {
            for k in 0..3 {
                let e = if r == k { dd } else { 0.0 };
                i[r * 3 + k] += x.i[r * 3 + k] + x.m * (e - d[r] * d[k]);
            }
        }
    }
    Mass { m, c, i }
}

fn transform(p: &Pose, x: &Mass) -> Mass {
    let c = mat_vec(&p.r, &x.c);
    Mass {
        m: x.m,
        c: [c[0] + p.p[0], c[1] + p.p[1], c[2] + p.p[2]],
        i: mat_mul(&mat_mul(&p.r, &x.i), &transpose(&p.r)),
    }
}

fn v3(v: &V3) -> String {
    format!("{:?} {:?} {:?}", v[0], v[1], v[2])
}

/// Geoms of every link fused into `body` (`None` = world), in link order.
fn emit_geoms(
    links: &[Link],
    owner: &[Option<usize>],
    in_owner: &[Pose],
    order: &[usize],
    body: Option<usize>,
    out: &mut String,
) {
    for &l in order {
        if owner[l] != body {
            continue;
        }
        for (pose, shape) in &links[l].collisions {
            let p = in_owner[l].then(pose);
            let q = mat2quat(&p.r);
            let _ = writeln!(
                out,
                r#"<geom {shape} pos="{}" quat="{:?} {:?} {:?} {:?}"/>"#,
                v3(&p.p),
                q[0],
                q[1],
                q[2],
                q[3]
            );
        }
    }
}

/// The link tree after fusing, for emitting bodies depth-first.
struct Tree<'a> {
    links: &'a [Link],
    joints: &'a [Joint],
    parent_joint: &'a [Option<usize>],
    owner: &'a [Option<usize>],
    in_owner: &'a [Pose],
    mass: &'a [Option<Mass>],
    order: &'a [usize],
}

impl Tree<'_> {
    /// Whether link `c` is a body whose parent body is `parent` (`None` = world).
    fn is_child_body(&self, c: usize, parent: Option<usize>) -> bool {
        self.owner[c] == Some(c)
            && self.parent_joint[c].is_some_and(|k| self.owner[self.joints[k].parent] == parent)
    }

    /// Emit body `b` (a link with a moving joint) and, nested, its child bodies.
    fn emit(&self, b: usize, out: &mut String) -> Result<()> {
        let (links, joints, parent_joint) = (self.links, self.joints, self.parent_joint);
        let (in_owner, mass) = (self.in_owner, self.mass);
        let j = &joints[parent_joint[b].unwrap_or(0)];
        // joint frame in the frame of the parent link's body
        let pose = in_owner[j.parent].then(&j.origin);
        let q = mat2quat(&pose.r);
        let _ = writeln!(
            out,
            r#"<body name="{}" pos="{}" quat="{:?} {:?} {:?} {:?}">"#,
            links[b].name,
            v3(&pose.p),
            q[0],
            q[1],
            q[2],
            q[3]
        );
        match j.jtype.as_str() {
            "floating" => {
                let _ = writeln!(out, r#"<freejoint name="{}"/>"#, j.name);
            }
            t => {
                let ty = if t == "prismatic" { "slide" } else { "hinge" };
                let mut s = format!(
                    r#"<joint name="{}" type="{ty}" axis="{}""#,
                    j.name,
                    v3(&j.axis)
                );
                if let Some([lo, hi]) = j.range {
                    let _ = write!(s, r#" limited="true" range="{lo:?} {hi:?}""#);
                }
                if j.effort > 0.0 {
                    let e = j.effort;
                    let _ = write!(s, r#" actuatorfrcrange="{:?} {e:?}""#, -e);
                }
                if j.damping != 0.0 {
                    let _ = write!(s, r#" damping="{:?}""#, j.damping);
                }
                if j.friction != 0.0 {
                    let _ = write!(s, r#" frictionloss="{:?}""#, j.friction);
                }
                let _ = writeln!(out, "{s}/>");
            }
        }
        match mass[b] {
            Some(x) => {
                let i = &x.i;
                let _ = writeln!(
                    out,
                    r#"<inertial pos="{}" mass="{:?}" fullinertia="{:?} {:?} {:?} {:?} {:?} {:?}"/>"#,
                    v3(&x.c),
                    x.m,
                    i[0],
                    i[4],
                    i[8],
                    i[1],
                    i[2],
                    i[5]
                );
            }
            None => {
                return Err(DynError::Unsupported(format!(
                "URDF: moving link '{}' has no <inertial> (inertia from geometry is not computed)",
                links[b].name
            )))
            }
        }
        emit_geoms(links, self.owner, in_owner, self.order, Some(b), out);
        for &c in self.order {
            if self.is_child_body(c, Some(b)) {
                self.emit(c, out)?;
            }
        }
        out.push_str("</body>\n");
        Ok(())
    }
}

/// Translate a URDF document to MJCF (see the module documentation for the conventions);
/// mesh file names are resolved against the working directory.
pub fn to_mjcf(text: &str) -> Result<String> {
    to_mjcf_in(text, Path::new("."))
}

/// As [`to_mjcf`], with mesh file names resolved against `dir`.
pub fn to_mjcf_in(text: &str, dir: &Path) -> Result<String> {
    let root = xml::parse(text, "<urdf>")?;
    let mut meshes = Vec::new();
    if root.name != "robot" {
        return Err(err(&root, "root element must be <robot>"));
    }
    let mut links = Vec::new();
    let mut ids = BTreeMap::new();
    for c in root.children_named("link") {
        let l = read_link(c, dir, &mut meshes)?;
        if ids.insert(l.name.clone(), links.len()).is_some() {
            return Err(err(c, &format!("duplicate link '{}'", l.name)));
        }
        links.push(l);
    }
    let mut joints = Vec::new();
    for c in &root.children {
        match c.name.as_str() {
            "link" => {}
            "joint" => joints.push(read_joint(c, &ids)?),
            "material" | "transmission" | "gazebo" => {}
            other => {
                return Err(err(
                    c,
                    &format!("element <{other}> in <robot> is not supported"),
                ))
            }
        }
    }
    let n = links.len();
    let mut parent_joint = vec![None; n];
    for (k, j) in joints.iter().enumerate() {
        if parent_joint[j.child].replace(k).is_some() {
            return Err(DynError::Unsupported(format!(
                "URDF: link '{}' is the child of several joints",
                links[j.child].name
            )));
        }
    }
    let roots: Vec<usize> = (0..n).filter(|&l| parent_joint[l].is_none()).collect();
    if roots.len() != 1 {
        return Err(DynError::Unsupported(format!(
            "URDF: expected one root link, found {}",
            roots.len()
        )));
    }
    // owner body of every link (None = world) and the link's pose in the owner's frame
    let mut owner: Vec<Option<usize>> = vec![None; n];
    let mut in_owner = vec![IDENT; n];
    let mut order = Vec::with_capacity(n);
    let mut stack = vec![roots[0]];
    let mut seen = vec![false; n];
    while let Some(l) = stack.pop() {
        if std::mem::replace(&mut seen[l], true) {
            return Err(DynError::Unsupported("URDF: kinematic loop".into()));
        }
        order.push(l);
        if let Some(k) = parent_joint[l] {
            let j = &joints[k];
            if j.jtype == "fixed" {
                owner[l] = owner[j.parent];
                in_owner[l] = in_owner[j.parent].then(&j.origin);
            } else {
                owner[l] = Some(l);
                in_owner[l] = IDENT;
            }
        }
        // children in file order (pushed reversed so that the first is visited first)
        for (_, j) in joints
            .iter()
            .enumerate()
            .rev()
            .filter(|(_, j)| j.parent == l)
        {
            stack.push(j.child);
        }
    }
    if order.len() != n {
        return Err(DynError::Unsupported(
            "URDF: links not connected to the root".into(),
        ));
    }
    // MuJoCo derives the mass of a link without <inertial> from its collision geoms
    // (density 1000); this loader does not, so such a link fails unless it is fused into the
    // world (where mass is discarded)
    for &l in &order {
        if owner[l].is_some() && links[l].inertial.is_none() && !links[l].collisions.is_empty() {
            return Err(DynError::Unsupported(format!(
                "URDF: link '{}' has collision geometry but no <inertial> (mass from geometry is not computed)",
                links[l].name
            )));
        }
    }
    // merged mass properties per body
    let mut mass: Vec<Option<Mass>> = vec![None; n];
    for &l in &order {
        if let (Some(o), Some(x)) = (owner[l], links[l].inertial) {
            mass[o] = Some(merge(mass[o], transform(&in_owner[l], &x)));
        }
    }
    let mut out = String::new();
    let name = root.attr("name").unwrap_or("urdf");
    let _ = writeln!(out, r#"<mujoco model="{name}"><compiler angle="radian"/>"#);
    if !meshes.is_empty() {
        out.push_str("<asset>\n");
        for (mname, file, sc) in &meshes {
            let _ = writeln!(
                out,
                r#"<mesh name="{mname}" file="{file}" scale="{}"/>"#,
                v3(sc)
            );
        }
        out.push_str("</asset>\n");
    }
    out.push_str("<worldbody>\n");
    emit_geoms(&links, &owner, &in_owner, &order, None, &mut out);
    let tree = Tree {
        links: &links,
        joints: &joints,
        parent_joint: &parent_joint,
        owner: &owner,
        in_owner: &in_owner,
        mass: &mass,
        order: &order,
    };
    for &c in &order {
        if tree.is_child_body(c, None) {
            tree.emit(c, &mut out)?;
        }
    }
    out.push_str("</worldbody></mujoco>\n");
    Ok(out)
}
