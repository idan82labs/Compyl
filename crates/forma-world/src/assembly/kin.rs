//! Kinematics: assembly solve, mobility analysis and motion by continuation.
//!
//! **Formulation (reduced coordinates).** The mate graph is split into a spanning forest
//! rooted at the ground (Kruskal over mates in priority order: mates that couplings or
//! drives name come first, then by fewest freedoms), so every body's pose is a function of
//! the joint coordinates of the tree mates on its path (forward kinematics). The remaining
//! mates close loops and become position-level constraint rows; couplings and cams are
//! further scalar rows. This is the standard loop-closure formulation of multibody
//! kinematics (Wittenburg, *Dynamics of Multibody Systems*, 2008, ch. 5; Nikravesh,
//! *Computer-Aided Analysis of Mechanical Systems*, 1988, for the residual forms).
//!
//! **Solve.** Gauss–Newton with the minimum-norm step from a truncated SVD (so redundant
//! rows do not stall it) and step halving, on each independent block of coordinates
//! separately; Jacobian columns come from the joints' world twists (exact at the solution).
//! Converged when every residual is ≤ 1e-12 m or rad; a residual above 1e-9 after the
//! iterations is a finding naming the mate that cannot close and by how much.
//!
//! **Mobility.** Rank of the scaled constraint Jacobian (lengths divided by the assembly's
//! size, so rows and columns are dimensionless), tolerance `RANK_TOL` = 1e-8 on singular
//! values: degrees of freedom = coordinates − rank; redundant rows are found by greedy
//! independence in row order and named; drives add unit rows; the null space of the
//! constraint-plus-drive Jacobian names what is still free. Redundant constraints are told
//! from locking by a finite-motion probe: the mechanism is moved a small step along each
//! null direction and re-solved — a mechanism that is only infinitesimally mobile (shaky)
//! cannot re-close and is reported as locked.
//!
//! **Motion.** Drives are set per frame; the free coordinates are predicted by linear
//! extrapolation of the last two frames and corrected by the solve (continuation), which
//! keeps the assembly branch through dead centres. A frame whose smallest singular value of
//! the free-coordinate Jacobian falls below `BRANCH_TOL` is reported as a possible branch
//! point. A frame that cannot close is bisected to locate the limit of the drive.

use std::collections::BTreeSet;

use super::la::{independent_rows, svd, Mat};
use super::{
    AsmError, Assembly, ConnRef, CoordRef, Coupling, Follower, MateKind, Motion as DriveMotion,
};
use crate::math::{Pose, Quat, V3};
use crate::types::{Finding, Provenance, Severity};

/// Singular values at or below this (dimensionless) count as zero.
pub const RANK_TOL: f64 = 1e-8;
/// Convergence: every residual at or below this (m or rad).
pub const CONV_TOL: f64 = 1e-12;
/// A closure is reported as failed above this residual (m or rad).
pub const CLOSE_TOL: f64 = 1e-9;
/// Smallest singular value (relative to the largest) below which a pose is a branch point.
pub const BRANCH_TOL: f64 = 1e-6;

const MAX_ITERS: usize = 80;

/// One joint coordinate.
#[derive(Clone, Debug)]
pub struct Coord {
    /// Tree mate index, or `None` for a floating body's free joint.
    pub mate: Option<usize>,
    /// Body whose tree joint this is.
    pub body: usize,
    /// Index within the mate's coordinates.
    pub dof: usize,
    pub is_angle: bool,
    /// `mate[i]` or `body.free[i]`, for messages.
    pub label: String,
}

#[derive(Clone, Debug)]
enum TreeJoint {
    Root,
    /// Floating body: 6 coords (translation, rotation vector), starting at `coord`.
    Free {
        coord: usize,
    },
    Mate {
        parent: usize,
        mate: usize,
        /// The child is the mate's `a` side.
        reversed: bool,
        coord: usize,
    },
}

#[derive(Clone, Debug)]
enum RowKind {
    /// Component `i` of `b`'s origin in `a`'s frame.
    Pos(usize),
    /// `a.x · b.z` (0) or `a.y · b.z` (1): axes parallel.
    Axis(usize),
    /// Component `i` of log(Ra⁻¹·Rb).
    Rot(usize),
    /// `a.x · b.y` (universal joint cross).
    Cross,
    /// Screw advance against angle, modulo the lead.
    Lead(f64),
}

#[derive(Clone, Debug)]
enum Row {
    Loop {
        mate: usize,
        kind: RowKind,
    },
    Linear {
        coupling: usize,
        terms: Vec<(usize, f64)>,
        c0: f64,
        length: bool,
    },
    Cam {
        coupling: usize,
        cam_body: usize,
        face_body: usize,
        /// Section frame on the cam part (part-local).
        section: Pose,
        /// Section points in the section frame's x-y plane.
        pts: Vec<[f64; 2]>,
        face: Pose,
        roller: f64,
    },
    Geneva {
        coupling: usize,
        a: usize,
        b: usize,
        n: f64,
        sign: f64,
        c0: f64,
    },
}

/// The compiled mechanism.
#[derive(Clone, Debug)]
pub struct Model {
    pub names: Vec<String>,
    pub coords: Vec<Coord>,
    pub driven: Vec<bool>,
    /// Characteristic length (m) used to make rows dimensionless.
    pub size: f64,
    /// Indices of mates that close loops.
    pub loop_mates: Vec<usize>,
    /// Mates that are tree joints, by body (None for roots).
    pub tree_mate: Vec<Option<usize>>,
    /// Instances connected to nothing.
    pub isolated: Vec<usize>,
    joints: Vec<TreeJoint>,
    order: Vec<usize>,
    fa: Vec<Pose>,
    fb: Vec<Pose>,
    mate_bodies: Vec<(usize, usize)>,
    kinds: Vec<MateKind>,
    mate_names: Vec<String>,
    rows: Vec<Row>,
    rests: Vec<Pose>,
    /// Coordinates each row depends on (structurally).
    row_coords: Vec<Vec<usize>>,
    /// Blocks of free coordinates solved together, with their rows.
    blocks: Vec<(Vec<usize>, Vec<usize>)>,
    drive_coords: Vec<usize>,
    coupling_text: Vec<String>,
}

/// Joint coordinates plus the base rotations of rotation-vector joints, and the poses.
#[derive(Clone, Debug)]
pub struct State {
    pub q: Vec<f64>,
    /// Base rotation per body for ball and free joints (identity otherwise).
    pub base: Vec<Quat>,
    pub poses: Vec<Pose>,
}

/// Outcome of one solve.
#[derive(Clone, Debug)]
pub struct SolveInfo {
    pub converged: bool,
    pub iterations: usize,
    /// Largest residual (m or rad) and the row that has it.
    pub max_residual: f64,
    pub worst_row: Option<usize>,
}

fn rot_exp(w: V3) -> Quat {
    let a = w.length();
    if a < 1e-300 {
        Quat::IDENTITY
    } else {
        Quat::from_axis_angle(w / a, a)
    }
}

fn rot_log(q: Quat) -> V3 {
    let q = if q.w < 0.0 { -q } else { q };
    let v = V3::new(q.x, q.y, q.z);
    let s = v.length();
    if s < 1e-300 {
        return V3::ZERO;
    }
    let ang = 2.0 * s.atan2(q.w);
    v / s * ang
}

/// The joint transform `a_from_b` of a mate kind at coordinates `q` (with `base` for ball).
pub fn joint_pose(kind: &MateKind, q: &[f64], base: Quat) -> Pose {
    match kind {
        MateKind::Fixed => Pose::IDENTITY,
        MateKind::Revolute => Pose::from_parts(V3::ZERO, Quat::from_rotation_z(q[0])),
        MateKind::Prismatic => Pose::from_parts(V3::new(0.0, 0.0, q[0]), Quat::IDENTITY),
        MateKind::Cylindrical => {
            Pose::from_parts(V3::new(0.0, 0.0, q[1]), Quat::from_rotation_z(q[0]))
        }
        MateKind::Screw { lead } => Pose::from_parts(
            V3::new(0.0, 0.0, lead * q[0] / std::f64::consts::TAU),
            Quat::from_rotation_z(q[0]),
        ),
        MateKind::Ball => Pose::from_parts(V3::ZERO, rot_exp(V3::new(q[0], q[1], q[2])) * base),
        MateKind::Universal => Pose::from_parts(
            V3::ZERO,
            Quat::from_rotation_x(q[0]) * Quat::from_rotation_y(q[1]),
        ),
        MateKind::Planar => Pose::from_parts(V3::new(q[0], q[1], 0.0), Quat::from_rotation_z(q[2])),
        MateKind::PinSlot => Pose::from_parts(V3::new(q[0], 0.0, 0.0), Quat::from_rotation_z(q[1])),
    }
}

fn angle_about_z(r: Quat) -> f64 {
    let x = r * V3::X;
    x.y.atan2(x.x)
}

/// Coordinates that reproduce `e = a_from_b` as closely as the mate allows (and the ball's
/// base rotation).
fn project(kind: &MateKind, e: &Pose) -> (Vec<f64>, Quat) {
    let t = e.translation;
    let r = e.rotation;
    match kind {
        MateKind::Fixed => (vec![], Quat::IDENTITY),
        MateKind::Revolute | MateKind::Screw { .. } => (vec![angle_about_z(r)], Quat::IDENTITY),
        MateKind::Prismatic => (vec![t.z], Quat::IDENTITY),
        MateKind::Cylindrical => (vec![angle_about_z(r), t.z], Quat::IDENTITY),
        MateKind::Ball => (vec![0.0; 3], r),
        MateKind::Universal => {
            let z = r * V3::Z;
            (
                vec![(-z.y).atan2(z.z), z.x.clamp(-1.0, 1.0).asin()],
                Quat::IDENTITY,
            )
        }
        MateKind::Planar => (vec![t.x, t.y, angle_about_z(r)], Quat::IDENTITY),
        MateKind::PinSlot => (vec![t.x, angle_about_z(r)], Quat::IDENTITY),
    }
}

/// World twist (ω, v at the world origin) of coordinate `dof` of a mate whose connector
/// frames are `a` and `b` (world), for b moving relative to a.
fn mate_twist(kind: &MateKind, dof: usize, a: &Pose, b: &Pose) -> (V3, V3) {
    let ax = a.rotation * V3::X;
    let ay = a.rotation * V3::Y;
    let az = a.rotation * V3::Z;
    let ob = b.translation;
    let rot = |w: V3, p: V3| (w, p.cross(w));
    let lin = |v: V3| (V3::ZERO, v);
    match kind {
        MateKind::Fixed => (V3::ZERO, V3::ZERO),
        MateKind::Revolute => rot(az, ob),
        MateKind::Prismatic => lin(az),
        MateKind::Cylindrical => {
            if dof == 0 {
                rot(az, ob)
            } else {
                lin(az)
            }
        }
        MateKind::Screw { lead } => {
            let (w, v) = rot(az, ob);
            (w, v + az * (lead / std::f64::consts::TAU))
        }
        MateKind::Ball => rot([ax, ay, az][dof], ob),
        MateKind::Universal => {
            if dof == 0 {
                rot(ax, ob)
            } else {
                rot(b.rotation * V3::Y, ob)
            }
        }
        MateKind::Planar => match dof {
            0 => lin(ax),
            1 => lin(ay),
            _ => rot(az, ob),
        },
        MateKind::PinSlot => {
            if dof == 0 {
                lin(ax)
            } else {
                rot(az, ob)
            }
        }
    }
}

fn loop_rows(kind: &MateKind) -> Vec<RowKind> {
    use RowKind::{Axis, Cross, Lead, Pos, Rot};
    match kind {
        MateKind::Fixed => vec![Pos(0), Pos(1), Pos(2), Rot(0), Rot(1), Rot(2)],
        MateKind::Revolute => vec![Pos(0), Pos(1), Pos(2), Axis(0), Axis(1)],
        MateKind::Prismatic => vec![Pos(0), Pos(1), Rot(0), Rot(1), Rot(2)],
        MateKind::Cylindrical => vec![Pos(0), Pos(1), Axis(0), Axis(1)],
        MateKind::Screw { lead } => vec![Pos(0), Pos(1), Axis(0), Axis(1), Lead(*lead)],
        MateKind::Ball => vec![Pos(0), Pos(1), Pos(2)],
        MateKind::Universal => vec![Pos(0), Pos(1), Pos(2), Cross],
        MateKind::Planar => vec![Pos(2), Axis(0), Axis(1)],
        MateKind::PinSlot => vec![Pos(1), Pos(2), Axis(0), Axis(1)],
    }
}

fn row_kind_word(k: &RowKind) -> &'static str {
    match k {
        RowKind::Pos(0) => "x offset",
        RowKind::Pos(1) => "y offset",
        RowKind::Pos(_) => "axial offset",
        RowKind::Axis(_) => "axis tilt",
        RowKind::Rot(_) => "twist",
        RowKind::Cross => "cross-pin angle",
        RowKind::Lead(_) => "screw advance",
    }
}

fn is_length_row(k: &RowKind) -> bool {
    matches!(k, RowKind::Pos(_) | RowKind::Lead(_))
}

/// Resolved coordinate index for a `CoordRef`.
fn coord_of(asm: &Assembly, m: &Model, r: &CoordRef) -> Result<usize, AsmError> {
    let Some(mi) = asm.mate_index(&r.mate) else {
        return Err(AsmError::new(
            "UNKNOWN_MATE",
            format!("no mate named '{}'", r.mate),
            format!(
                "use one of: {}",
                super::names_hint(asm.mates.iter().map(|x| x.name.as_str()))
            ),
        ));
    };
    let kind = &asm.mates[mi].kind;
    let dof = r.dof.unwrap_or_else(|| kind.primary());
    if dof >= kind.dof() {
        return Err(AsmError::new(
            "NO_COORDINATE",
            format!(
                "mate '{}' is {} and has no coordinate {dof}",
                r.mate,
                kind.word()
            ),
            "name a mate that turns or slides (revolute, prismatic, cylindrical…)",
        ));
    }
    match m
        .coords
        .iter()
        .position(|c| c.mate == Some(mi) && c.dof == dof)
    {
        Some(c) => Ok(c),
        None => Err(AsmError::new(
            "COUPLED_MATE_CLOSES_LOOP",
            format!(
                "mate '{}' closes a loop, so its coordinate cannot carry a drive or coupling",
                r.mate
            ),
            "drive or couple a mate on the path from the ground instead (e.g. the crank's bearing)",
        )),
    }
}

impl Model {
    /// Compiles the mechanism. Errors name the mate, part or connector and what to change.
    pub fn build(asm: &Assembly) -> Result<(Model, State), AsmError> {
        let nb = asm.instances.len();
        if nb == 0 {
            return Err(AsmError::new(
                "EMPTY",
                "the assembly has no parts",
                "add parts",
            ));
        }
        let Some(ground) = asm.instance_index(&asm.ground) else {
            return Err(AsmError::new(
                "NO_GROUND",
                format!("ground '{}' is not a part instance", asm.ground),
                "say which part stays still: `ground <part>`",
            ));
        };
        let mut fa = Vec::new();
        let mut fb = Vec::new();
        let mut mate_bodies = Vec::new();
        for m in &asm.mates {
            let ca = asm.connector(&m.a)?;
            let cb = asm.connector(&m.b)?;
            let ia = asm.instance_index(&m.a.instance).unwrap_or(0);
            let ib = asm.instance_index(&m.b.instance).unwrap_or(0);
            if ia == ib {
                return Err(AsmError::new(
                    "SELF_MATE",
                    format!("mate '{}' joins {} to itself", m.name, m.a.instance),
                    "mate two different parts",
                ));
            }
            fa.push(ca.frame());
            fb.push(cb.frame());
            mate_bodies.push((ia, ib));
        }
        // Mates named by couplings/drives first, then by fewest freedoms (stable).
        let mut named: BTreeSet<String> = BTreeSet::new();
        for c in &asm.couplings {
            for r in coupling_refs(c) {
                named.insert(r.mate.clone());
            }
        }
        for d in &asm.drives {
            named.insert(d.coord.mate.clone());
        }
        let mut order_m: Vec<usize> = (0..asm.mates.len()).collect();
        order_m.sort_by_key(|&i| {
            let m = &asm.mates[i];
            (if named.contains(&m.name) { 0 } else { 1 }, m.kind.dof(), i)
        });
        let mut uf: Vec<usize> = (0..nb).collect();
        fn find(uf: &mut [usize], mut x: usize) -> usize {
            while uf[x] != x {
                uf[x] = uf[uf[x]];
                x = uf[x];
            }
            x
        }
        let mut is_tree = vec![false; asm.mates.len()];
        for &i in &order_m {
            let (a, b) = mate_bodies[i];
            let (ra, rb) = (find(&mut uf, a), find(&mut uf, b));
            if ra != rb {
                uf[ra] = rb;
                is_tree[i] = true;
            }
        }
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); nb];
        for (i, &(a, b)) in mate_bodies.iter().enumerate() {
            if is_tree[i] {
                adj[a].push(i);
                adj[b].push(i);
            }
        }
        let mut joints = vec![TreeJoint::Root; nb];
        let mut seen = vec![false; nb];
        let mut order = Vec::with_capacity(nb);
        let mut coords: Vec<Coord> = Vec::new();
        let mut tree_mate = vec![None; nb];
        let mut isolated = Vec::new();
        let mut roots = vec![ground];
        for i in 0..nb {
            if i != ground {
                roots.push(i);
            }
        }
        for &root in &roots {
            if seen[root] {
                continue;
            }
            seen[root] = true;
            if root != ground {
                if adj[root].is_empty() {
                    isolated.push(root);
                }
                joints[root] = TreeJoint::Free {
                    coord: coords.len(),
                };
                for k in 0..6 {
                    coords.push(Coord {
                        mate: None,
                        body: root,
                        dof: k,
                        is_angle: k >= 3,
                        label: format!("{}.free[{}]", asm.instances[root].name, k),
                    });
                }
            }
            let mut queue = std::collections::VecDeque::new();
            queue.push_back(root);
            while let Some(p) = queue.pop_front() {
                order.push(p);
                for &mi in &adj[p] {
                    let (a, b) = mate_bodies[mi];
                    let (c, reversed) = if a == p { (b, false) } else { (a, true) };
                    if seen[c] {
                        continue;
                    }
                    seen[c] = true;
                    let kind = &asm.mates[mi].kind;
                    joints[c] = TreeJoint::Mate {
                        parent: p,
                        mate: mi,
                        reversed,
                        coord: coords.len(),
                    };
                    tree_mate[c] = Some(mi);
                    for k in 0..kind.dof() {
                        coords.push(Coord {
                            mate: Some(mi),
                            body: c,
                            dof: k,
                            is_angle: kind.is_angle(k),
                            label: if kind.dof() == 1 {
                                asm.mates[mi].name.clone()
                            } else {
                                format!("{}[{}]", asm.mates[mi].name, k)
                            },
                        });
                    }
                    queue.push_back(c);
                }
            }
        }
        let rests: Vec<Pose> = asm.instances.iter().map(|i| i.rest.pose()).collect();
        // Characteristic size: spread of connector origins and rest positions (≥ 1 cm).
        let mut lo = V3::splat(f64::INFINITY);
        let mut hi = V3::splat(f64::NEG_INFINITY);
        for (i, inst) in asm.instances.iter().enumerate() {
            let p = &asm.parts[inst.part];
            for c in &p.connectors {
                let w = rests[i].transform_point(V3::from_array(c.origin));
                lo = lo.min(w);
                hi = hi.max(w);
            }
            let w = rests[i].translation;
            lo = lo.min(w);
            hi = hi.max(w);
        }
        let size = if lo.x.is_finite() {
            (hi - lo).length().max(0.01)
        } else {
            1.0
        };
        let mut model = Model {
            names: asm.instances.iter().map(|i| i.name.clone()).collect(),
            driven: vec![false; coords.len()],
            coords,
            size,
            loop_mates: (0..asm.mates.len()).filter(|&i| !is_tree[i]).collect(),
            tree_mate,
            isolated,
            joints,
            order,
            fa,
            fb,
            mate_bodies,
            kinds: asm.mates.iter().map(|m| m.kind.clone()).collect(),
            mate_names: asm.mates.iter().map(|m| m.name.clone()).collect(),
            rows: Vec::new(),
            rests,
            row_coords: Vec::new(),
            blocks: Vec::new(),
            drive_coords: Vec::new(),
            coupling_text: Vec::new(),
        };
        // Initial coordinates from the rest poses.
        let mut st = State {
            q: vec![0.0; model.coords.len()],
            base: vec![Quat::IDENTITY; nb],
            poses: model.rests.clone(),
        };
        for b in 0..nb {
            match &model.joints[b] {
                TreeJoint::Root => {}
                TreeJoint::Free { .. } => st.base[b] = model.rests[b].rotation,
                TreeJoint::Mate {
                    mate,
                    reversed: _,
                    coord,
                    ..
                } => {
                    let (ia, ib) = model.mate_bodies[*mate];
                    let wa = model.rests[ia] * model.fa[*mate];
                    let wb = model.rests[ib] * model.fb[*mate];
                    let e = wa.inv_mul(&wb);
                    let (q, base) = project(&model.kinds[*mate], &e);
                    let init = &asm.mates[*mate].initial;
                    for (k, v) in q.iter().enumerate() {
                        st.q[coord + k] = init.get(k).copied().unwrap_or(*v);
                    }
                    st.base[b] = base;
                }
            }
        }
        model.fk(&mut st);
        // Rows: loop closures.
        for &mi in &model.loop_mates {
            for k in loop_rows(&model.kinds[mi]) {
                model.rows.push(Row::Loop { mate: mi, kind: k });
            }
        }
        // Couplings.
        for (ci, c) in asm.couplings.iter().enumerate() {
            model.coupling_text.push(coupling_word(c));
            let row = model.coupling_row(asm, ci, c, &st)?;
            model.rows.push(row);
        }
        // Drives.
        for d in &asm.drives {
            let k = coord_of(asm, &model, &d.coord)?;
            if model.driven[k] {
                return Err(AsmError::new(
                    "DOUBLE_DRIVE",
                    format!("mate '{}' is driven twice", d.coord.mate),
                    "keep one drive per coordinate",
                ));
            }
            model.driven[k] = true;
            model.drive_coords.push(k);
        }
        model.row_coords = (0..model.rows.len()).map(|r| model.row_deps(r)).collect();
        model.make_blocks();
        // Phase constants of linear and Geneva rows from the starting pose.
        let q0 = st.q.clone();
        for row in &mut model.rows {
            match row {
                Row::Linear { terms, c0, .. } => {
                    *c0 = terms.iter().map(|(k, c)| c * q0[*k]).sum();
                }
                Row::Geneva {
                    a, b, n, sign, c0, ..
                } => {
                    *c0 = q0[*b] - *sign * geneva(q0[*a], *n).0;
                }
                _ => {}
            }
        }
        Ok((model, st))
    }

    fn coupling_row(
        &self,
        asm: &Assembly,
        ci: usize,
        c: &Coupling,
        st: &State,
    ) -> Result<Row, AsmError> {
        let axis_of = |k: usize| -> V3 {
            let co = &self.coords[k];
            match co.mate {
                Some(mi) => {
                    let (ia, _) = self.mate_bodies[mi];
                    (st.poses[ia] * self.fa[mi]).rotation * V3::Z
                }
                None => V3::Z,
            }
        };
        let lin = |terms: Vec<(usize, f64)>, length: bool| Row::Linear {
            coupling: ci,
            terms,
            c0: 0.0,
            length,
        };
        Ok(match c {
            Coupling::Gear {
                a,
                b,
                ratio,
                teeth,
                internal,
                carrier,
            } => {
                let ka = coord_of(asm, self, a)?;
                let kb = coord_of(asm, self, b)?;
                let s_ab = axis_of(ka).dot(axis_of(kb));
                let r = match (ratio, teeth) {
                    (Some(r), _) => *r,
                    (None, Some([za, zb])) => {
                        if s_ab.abs() < 0.5 {
                            return Err(AsmError::new(
                                "GEAR_AXES",
                                format!(
                                    "gear mates '{}' and '{}' are not parallel; the sense cannot be derived",
                                    a.mate, b.mate
                                ),
                                "give the ratio with its sign: `couple A to B gear ratio -0.5`",
                            ));
                        }
                        let mag = za / zb;
                        if *internal {
                            mag * s_ab.signum()
                        } else {
                            -mag * s_ab.signum()
                        }
                    }
                    _ => {
                        return Err(AsmError::new(
                            "GEAR_RATIO",
                            "gear coupling without ratio or teeth",
                            "give `ratio` or `teeth z1 z2`",
                        ))
                    }
                };
                let mut terms = vec![(kb, 1.0), (ka, -r)];
                if let Some(cr) = carrier {
                    let kc = coord_of(asm, self, cr)?;
                    let cm = asm.mate_index(&cr.mate).unwrap_or(0);
                    let carrier_body = asm.instance_index(&asm.mates[cm].b.instance).unwrap_or(0);
                    for (k, coef) in [(kb, 1.0), (ka, -r)] {
                        let Some(mi) = self.coords[k].mate else {
                            continue;
                        };
                        let (ia, ib) = self.mate_bodies[mi];
                        if ia != carrier_body && ib != carrier_body {
                            let s = axis_of(k).dot(axis_of(kc));
                            terms.push((kc, -coef * s));
                        }
                    }
                }
                lin(terms, false)
            }
            Coupling::Rack { a, b, pitch_radius } => {
                let ka = coord_of(asm, self, a)?;
                let kb = coord_of(asm, self, b)?;
                lin(vec![(kb, 1.0), (ka, -pitch_radius)], true)
            }
            Coupling::Screw { a, b, lead } => {
                let ka = coord_of(asm, self, a)?;
                let kb = coord_of(asm, self, b)?;
                lin(vec![(kb, 1.0), (ka, -lead / std::f64::consts::TAU)], true)
            }
            Coupling::Belt {
                a,
                b,
                r1,
                r2,
                crossed,
            } => {
                let ka = coord_of(asm, self, a)?;
                let kb = coord_of(asm, self, b)?;
                let s = axis_of(ka).dot(axis_of(kb)).signum();
                let r = r1 / r2 * s * if *crossed { -1.0 } else { 1.0 };
                lin(vec![(kb, 1.0), (ka, -r)], false)
            }
            Coupling::Linear { a, b, k } => {
                let ka = coord_of(asm, self, a)?;
                let kb = coord_of(asm, self, b)?;
                let len = !self.coords[kb].is_angle;
                lin(vec![(kb, 1.0), (ka, -k)], len)
            }
            Coupling::Geneva { a, b, n } => {
                let ka = coord_of(asm, self, a)?;
                let kb = coord_of(asm, self, b)?;
                let s = axis_of(ka).dot(axis_of(kb)).signum();
                Row::Geneva {
                    coupling: ci,
                    a: ka,
                    b: kb,
                    n: f64::from(*n),
                    sign: s,
                    c0: 0.0,
                }
            }
            Coupling::Cam {
                cam,
                follower,
                section,
                face,
                kind,
            } => {
                let _kc = coord_of(asm, self, cam)?;
                let _kf = coord_of(asm, self, follower)?;
                let cam_body = asm.instance_index(&section.instance).ok_or_else(|| {
                    AsmError::new(
                        "UNKNOWN_INSTANCE",
                        format!("cam section names unknown part '{}'", section.instance),
                        "name the cam part's lobe connector, e.g. camshaft.lobe_in_1",
                    )
                })?;
                let face_body = asm.instance_index(&face.instance).ok_or_else(|| {
                    AsmError::new(
                        "UNKNOWN_INSTANCE",
                        format!("cam follower face names unknown part '{}'", face.instance),
                        "name the follower's contact connector, e.g. valve_in_1.tip",
                    )
                })?;
                let sec = asm.connector(section)?.frame();
                let fc = asm.connector(face)?.frame();
                let mesh = &asm.part_of(cam_body).mesh;
                let pts = section_points(mesh, &sec);
                if pts.len() < 3 {
                    return Err(AsmError::new(
                        "CAM_SECTION",
                        format!(
                            "the plane of {} cuts no lobe of {}'s mesh",
                            section.text(),
                            section.instance
                        ),
                        "put the section connector at the lobe's mid-plane, axis along the cam axis",
                    ));
                }
                let pts = hull2(&pts);
                Row::Cam {
                    coupling: ci,
                    cam_body,
                    face_body,
                    section: sec,
                    pts,
                    face: fc,
                    roller: match kind {
                        Follower::Flat => 0.0,
                        Follower::Roller { radius } => *radius,
                    },
                }
            }
        })
    }

    /// Bodies on the path from the root to `b`, as tree-joint coordinate ranges.
    fn path_coords(&self, mut b: usize, out: &mut Vec<usize>) {
        loop {
            match &self.joints[b] {
                TreeJoint::Root => return,
                TreeJoint::Free { coord } => {
                    out.extend(*coord..coord + 6);
                    return;
                }
                TreeJoint::Mate {
                    parent,
                    mate,
                    coord,
                    ..
                } => {
                    out.extend(*coord..coord + self.kinds[*mate].dof());
                    b = *parent;
                }
            }
        }
    }

    fn path_set(&self, b: usize) -> Vec<usize> {
        let mut v = Vec::new();
        self.path_coords(b, &mut v);
        v.sort_unstable();
        v
    }

    fn row_bodies(&self, r: usize) -> (usize, usize) {
        match &self.rows[r] {
            Row::Loop { mate, .. } => self.mate_bodies[*mate],
            Row::Cam {
                cam_body,
                face_body,
                ..
            } => (*cam_body, *face_body),
            _ => (usize::MAX, usize::MAX),
        }
    }

    fn row_deps(&self, r: usize) -> Vec<usize> {
        match &self.rows[r] {
            Row::Linear { terms, .. } => {
                let mut v: Vec<usize> = terms.iter().map(|t| t.0).collect();
                v.sort_unstable();
                v.dedup();
                v
            }
            Row::Geneva { a, b, .. } => {
                let mut v = vec![*a, *b];
                v.sort_unstable();
                v
            }
            _ => {
                let (p, q) = self.row_bodies(r);
                let a = self.path_set(p);
                let b = self.path_set(q);
                // symmetric difference
                let mut v: Vec<usize> = a
                    .iter()
                    .filter(|x| b.binary_search(x).is_err())
                    .copied()
                    .collect();
                v.extend(b.iter().filter(|x| a.binary_search(x).is_err()));
                v.sort_unstable();
                v
            }
        }
    }

    fn make_blocks(&mut self) {
        let n = self.coords.len();
        let mut uf: Vec<usize> = (0..n).collect();
        fn find(uf: &mut [usize], mut x: usize) -> usize {
            while uf[x] != x {
                uf[x] = uf[uf[x]];
                x = uf[x];
            }
            x
        }
        for deps in &self.row_coords {
            let free: Vec<usize> = deps.iter().copied().filter(|&k| !self.driven[k]).collect();
            for w in free.windows(2) {
                let (a, b) = (find(&mut uf, w[0]), find(&mut uf, w[1]));
                if a != b {
                    uf[a.max(b)] = a.min(b);
                }
            }
        }
        let mut blocks: Vec<(usize, Vec<usize>, Vec<usize>)> = Vec::new();
        let mut root_to_block = std::collections::BTreeMap::new();
        for (r, deps) in self.row_coords.iter().enumerate() {
            let Some(&k) = deps.iter().find(|&&k| !self.driven[k]) else {
                continue;
            };
            let root = find(&mut uf, k);
            let bi = *root_to_block.entry(root).or_insert_with(|| {
                blocks.push((root, Vec::new(), Vec::new()));
                blocks.len() - 1
            });
            blocks[bi].2.push(r);
        }
        for k in 0..n {
            if self.driven[k] {
                continue;
            }
            let root = find(&mut uf, k);
            if let Some(&bi) = root_to_block.get(&root) {
                blocks[bi].1.push(k);
            }
        }
        self.blocks = blocks.into_iter().map(|(_, c, r)| (c, r)).collect();
    }

    /// Recomputes every body pose from the coordinates.
    pub fn fk(&self, st: &mut State) {
        for &b in &self.order {
            self.fk_body(st, b);
        }
    }

    fn fk_body(&self, st: &mut State, b: usize) {
        match &self.joints[b] {
            TreeJoint::Root => st.poses[b] = self.rests[b],
            TreeJoint::Free { coord } => {
                let q = &st.q[*coord..coord + 6];
                st.poses[b] = Pose::from_parts(
                    self.rests[b].translation + V3::new(q[0], q[1], q[2]),
                    rot_exp(V3::new(q[3], q[4], q[5])) * st.base[b],
                );
            }
            TreeJoint::Mate {
                parent,
                mate,
                reversed,
                coord,
            } => {
                let k = &self.kinds[*mate];
                let j = joint_pose(k, &st.q[*coord..coord + k.dof()], st.base[b]);
                st.poses[b] = if *reversed {
                    st.poses[*parent] * self.fb[*mate] * j.inverse() * self.fa[*mate].inverse()
                } else {
                    st.poses[*parent] * self.fa[*mate] * j * self.fb[*mate].inverse()
                };
            }
        }
    }

    /// Bodies whose pose depends on any of `coords`, in tree order.
    fn affected(&self, coords: &[usize]) -> Vec<usize> {
        let mut mark = vec![false; self.names.len()];
        for &k in coords {
            mark[self.coords[k].body] = true;
        }
        let mut out = Vec::new();
        for &b in &self.order {
            if !mark[b] {
                if let TreeJoint::Mate { parent, .. } = self.joints[b] {
                    if mark[parent] {
                        mark[b] = true;
                    }
                }
            }
            if mark[b] {
                out.push(b);
            }
        }
        out
    }

    /// World twist of coordinate k at the current poses: (ω, v at origin).
    fn twist(&self, st: &State, k: usize) -> (V3, V3) {
        let c = &self.coords[k];
        match c.mate {
            None => {
                let p = st.poses[c.body].translation;
                if c.dof < 3 {
                    let mut v = V3::ZERO;
                    v[c.dof] = 1.0;
                    (V3::ZERO, v)
                } else {
                    let mut w = V3::ZERO;
                    w[c.dof - 3] = 1.0;
                    (w, p.cross(w))
                }
            }
            Some(mi) => {
                let (ia, ib) = self.mate_bodies[mi];
                let a = st.poses[ia] * self.fa[mi];
                let b = st.poses[ib] * self.fb[mi];
                let (w, v) = mate_twist(&self.kinds[mi], c.dof, &a, &b);
                let reversed =
                    matches!(self.joints[c.body], TreeJoint::Mate { reversed: true, .. });
                if reversed {
                    (-w, -v)
                } else {
                    (w, v)
                }
            }
        }
    }

    /// Relative-twist sign of coordinate k for a row between bodies p (a side) and q (b side):
    /// +1 if on q's path only, −1 if on p's path only.
    fn side(&self, pset: &[usize], k: usize) -> f64 {
        if pset.binary_search(&k).is_ok() {
            -1.0
        } else {
            1.0
        }
    }

    /// Residual of row r (m or rad) and its Jacobian over `cols` (unscaled).
    fn eval_row(&self, st: &State, r: usize, cols: &[usize], jac: &mut [f64]) -> f64 {
        for x in jac.iter_mut() {
            *x = 0.0;
        }
        match &self.rows[r] {
            Row::Linear { terms, c0, .. } => {
                let mut g = -c0;
                for (k, c) in terms {
                    g += c * st.q[*k];
                    if let Some(j) = cols.iter().position(|x| x == k) {
                        jac[j] += c;
                    }
                }
                g
            }
            Row::Geneva {
                a, b, n, sign, c0, ..
            } => {
                let (gv, gd) = geneva(st.q[*a], *n);
                if let Some(j) = cols.iter().position(|x| x == b) {
                    jac[j] += 1.0;
                }
                if let Some(j) = cols.iter().position(|x| x == a) {
                    jac[j] -= sign * gd;
                }
                st.q[*b] - sign * gv - c0
            }
            Row::Loop { mate, kind } => {
                let (ia, ib) = self.mate_bodies[*mate];
                let a = st.poses[ia] * self.fa[*mate];
                let b = st.poses[ib] * self.fb[*mate];
                let ra = a.rotation;
                let (ax, ay, az) = (ra * V3::X, ra * V3::Y, ra * V3::Z);
                let d = b.translation - a.translation;
                let bz = b.rotation * V3::Z;
                let by = b.rotation * V3::Y;
                let bx = b.rotation * V3::X;
                let pset = self.path_set(ia);
                let ob = b.translation;
                // derivative of quantity given relative twist (w, v)
                let g = match kind {
                    RowKind::Pos(i) => [ax, ay, az][*i].dot(d),
                    RowKind::Axis(i) => [ax, ay][*i].dot(bz),
                    RowKind::Rot(i) => rot_log(ra.inverse() * b.rotation)[*i],
                    RowKind::Cross => ax.dot(by),
                    RowKind::Lead(lead) => {
                        let th = ay.dot(bx).atan2(ax.dot(bx));
                        let raw = az.dot(d) - lead * th / std::f64::consts::TAU;
                        let l = lead.abs().max(1e-12);
                        raw - l * (raw / l).round()
                    }
                };
                for (j, &k) in cols.iter().enumerate() {
                    if !self.row_coords[r].contains(&k) {
                        continue;
                    }
                    let (w, v) = self.twist(st, k);
                    let s = self.side(&pset, k);
                    let (w, v) = (w * s, v * s);
                    let vb = w.cross(ob) + v; // velocity of b's origin relative to a's frame motion
                    jac[j] = match kind {
                        RowKind::Pos(i) => [ax, ay, az][*i].dot(vb),
                        RowKind::Axis(i) => w.dot(bz.cross([ax, ay][*i])),
                        RowKind::Rot(i) => [ax, ay, az][*i].dot(w),
                        RowKind::Cross => w.dot(by.cross(ax)),
                        RowKind::Lead(lead) => {
                            az.dot(vb) - lead / std::f64::consts::TAU * az.dot(w)
                        }
                    };
                }
                g
            }
            Row::Cam {
                cam_body,
                face_body,
                section,
                pts,
                face,
                roller,
                ..
            } => {
                let sw = st.poses[*cam_body] * *section;
                let fw = st.poses[*face_body] * *face;
                let d = fw.rotation * V3::Z;
                let f = fw.translation;
                let (sx, sy) = (sw.rotation * V3::X, sw.rotation * V3::Y);
                let sz = sw.rotation * V3::Z;
                // lateral direction in the section plane, perpendicular to d
                let t = sz.cross(d).normalize_or(sx);
                let mut best = f64::NEG_INFINITY;
                let mut bi = 0;
                let mut be = 0.0;
                let np = pts.len();
                let world = |p: &[f64; 2]| sw.translation + sx * p[0] + sy * p[1];
                for (i, p) in pts.iter().enumerate() {
                    let w = world(p);
                    let mut h = (w - f).dot(d);
                    let mut e = 0.0;
                    if *roller > 0.0 {
                        e = (w - f).dot(t);
                        if e.abs() > *roller {
                            continue;
                        }
                        h += (roller * roller - e * e).sqrt();
                    }
                    if h > best {
                        best = h;
                        bi = i;
                        be = e;
                    }
                }
                if *roller > 0.0 {
                    // the roller may also rest on an edge's interior: centre on the line
                    // through f along d at distance `roller` from the edge line
                    for i in 0..np {
                        let (w0, w1) = (world(&pts[i]), world(&pts[(i + 1) % np]));
                        let e = w1 - w0;
                        let el = e.length();
                        if el < 1e-15 {
                            continue;
                        }
                        let u = e / el;
                        let n = sz.cross(u); // outward for a ccw hull seen along sz
                        let nd = n.dot(d);
                        if nd <= 1e-12 {
                            continue;
                        }
                        // centre c = f + d·y with (c - w0)·n = roller
                        let y = (roller - (f - w0).dot(n)) / nd;
                        let c = f + d * y;
                        let foot = (c - w0).dot(u);
                        if foot > 0.0 && foot < el && y > best {
                            best = y;
                            bi = i;
                            be = (w0 + u * foot - f).dot(t);
                        }
                    }
                }
                let p = pts[bi];
                let wstar = sw.translation + sx * p[0] + sy * p[1];
                // g = (f - w*)·d - sqrt(r² - e²): face touches the lobe (or roller rim)
                let g = -best;
                let cset = self.path_set(*cam_body);
                let fset = self.path_set(*face_body);
                for (j, &k) in cols.iter().enumerate() {
                    let in_c = cset.binary_search(&k).is_ok();
                    let in_f = fset.binary_search(&k).is_ok();
                    if !in_c && !in_f {
                        continue;
                    }
                    let (w, v) = self.twist(st, k);
                    let vw = if in_c { w.cross(wstar) + v } else { V3::ZERO };
                    let (vf, wd) = if in_f {
                        (w.cross(f) + v, w)
                    } else {
                        (V3::ZERO, V3::ZERO)
                    };
                    let dd = wd.cross(d);
                    let mut x = (vf - vw).dot(d) + (f - wstar).dot(dd);
                    if *roller > 0.0 {
                        let s = (roller * roller - be * be).sqrt().max(1e-9);
                        let de = (vw - vf).dot(t);
                        x += be / s * de;
                    }
                    jac[j] = x;
                }
                g
            }
        }
    }

    fn row_is_length(&self, r: usize) -> bool {
        match &self.rows[r] {
            Row::Loop { kind, .. } => is_length_row(kind),
            Row::Linear { length, .. } => *length,
            Row::Geneva { .. } => false,
            Row::Cam { .. } => true,
        }
    }

    fn scale_row(&self, r: usize) -> f64 {
        if self.row_is_length(r) {
            1.0 / self.size
        } else {
            1.0
        }
    }

    fn scale_col(&self, k: usize) -> f64 {
        if self.coords[k].is_angle {
            1.0
        } else {
            self.size
        }
    }

    /// Sets the driven coordinates for drive values `vals` (in drive order).
    pub fn set_drives(&self, st: &mut State, vals: &[f64]) {
        for (i, &k) in self.drive_coords.iter().enumerate() {
            if let Some(v) = vals.get(i) {
                st.q[k] = *v;
            }
        }
    }

    pub fn drive_coords(&self) -> &[usize] {
        &self.drive_coords
    }

    /// Closes every loop and coupling by Gauss–Newton on the free coordinates.
    pub fn solve(&self, st: &mut State) -> SolveInfo {
        self.fk(st);
        let mut info = SolveInfo {
            converged: true,
            iterations: 0,
            max_residual: 0.0,
            worst_row: None,
        };
        for (cols, rows) in &self.blocks {
            let bodies = self.affected(cols);
            let (ok, it, res, worst) = self.solve_block(st, cols, rows, &bodies);
            info.iterations = info.iterations.max(it);
            if res > info.max_residual {
                info.max_residual = res;
                info.worst_row = worst;
            }
            info.converged &= ok;
        }
        // Rows with no free coordinate (only drives): report their residual.
        for r in 0..self.rows.len() {
            if self.row_coords[r].iter().all(|&k| self.driven[k]) {
                let mut j = [];
                let g = self.eval_row(st, r, &[], &mut j).abs();
                if g > info.max_residual {
                    info.max_residual = g;
                    info.worst_row = Some(r);
                }
                if g > CLOSE_TOL {
                    info.converged = false;
                }
            }
        }
        info
    }

    fn residuals(
        &self,
        st: &State,
        rows: &[usize],
        cols: &[usize],
        jac: Option<&mut Mat>,
    ) -> Vec<f64> {
        let mut g = vec![0.0; rows.len()];
        let mut buf = vec![0.0; cols.len()];
        let mut jm = jac;
        for (i, &r) in rows.iter().enumerate() {
            g[i] = self.eval_row(st, r, cols, &mut buf);
            if let Some(j) = jm.as_deref_mut() {
                let sr = self.scale_row(r);
                for (c, &k) in cols.iter().enumerate() {
                    j.set(i, c, buf[c] * sr * self.scale_col(k));
                }
            }
        }
        g
    }

    fn solve_block(
        &self,
        st: &mut State,
        cols: &[usize],
        rows: &[usize],
        bodies: &[usize],
    ) -> (bool, usize, f64, Option<usize>) {
        let update = |st: &mut State| {
            for &b in bodies {
                self.fk_body(st, b);
            }
        };
        let mut jac = Mat::zeros(rows.len(), cols.len());
        let mut g = self.residuals(st, rows, cols, Some(&mut jac));
        let norm = |g: &[f64], m: &Model| -> f64 {
            g.iter()
                .zip(rows)
                .map(|(x, &r)| (x * m.scale_row(r)).powi(2))
                .sum::<f64>()
        };
        let maxabs = |g: &[f64]| -> (f64, usize) {
            let mut b = (0.0, 0);
            for (i, x) in g.iter().enumerate() {
                if x.abs() > b.0 {
                    b = (x.abs(), i);
                }
            }
            b
        };
        for it in 0..MAX_ITERS {
            let (m, _) = maxabs(&g);
            if m <= CONV_TOL {
                return (true, it, m, None);
            }
            let s = svd(&jac);
            let tol = RANK_TOL * s.max_s().max(1e-300);
            let rhs: Vec<f64> = g
                .iter()
                .zip(rows)
                .map(|(x, &r)| -x * self.scale_row(r))
                .collect();
            let dx = s.solve(&rhs, tol);
            let q_old: Vec<f64> = cols.iter().map(|&k| st.q[k]).collect();
            let base_old: Vec<Quat> = bodies.iter().map(|&b| st.base[b]).collect();
            let n0 = norm(&g, self);
            let mut lam = 1.0;
            let mut accepted = false;
            for _ in 0..30 {
                for (c, &k) in cols.iter().enumerate() {
                    st.q[k] = q_old[c] + lam * dx[c] * self.scale_col(k);
                }
                update(st);
                let g2 = self.residuals(st, rows, cols, None);
                if norm(&g2, self) < n0 || lam < 1e-6 {
                    accepted = norm(&g2, self) < n0;
                    break;
                }
                lam *= 0.5;
            }
            if !accepted {
                // stagnation: restore and stop
                for (c, &k) in cols.iter().enumerate() {
                    st.q[k] = q_old[c];
                }
                for (i, &b) in bodies.iter().enumerate() {
                    st.base[b] = base_old[i];
                }
                update(st);
                let (m, wi) = maxabs(&g);
                return (m <= CLOSE_TOL, it, m, Some(rows[wi]));
            }
            self.rebase(st, cols);
            update(st);
            g = self.residuals(st, rows, cols, Some(&mut jac));
        }
        let (m, wi) = maxabs(&g);
        (m <= CLOSE_TOL, MAX_ITERS, m, Some(rows[wi]))
    }

    /// True for a rotation-vector coordinate (ball joint, or the rotation of a free body).
    pub fn is_rotvec(&self, k: usize) -> bool {
        let c = &self.coords[k];
        match (c.mate, &self.joints[c.body]) {
            (None, TreeJoint::Free { coord }) => k >= coord + 3,
            (Some(mi), TreeJoint::Mate { .. }) => matches!(self.kinds[mi], MateKind::Ball),
            _ => false,
        }
    }

    /// Folds rotation-vector coordinates (ball, free) into their base rotation.
    fn rebase(&self, st: &mut State, cols: &[usize]) {
        let mut done = BTreeSet::new();
        for &k in cols {
            let c = &self.coords[k];
            let (start, n) = match (c.mate, &self.joints[c.body]) {
                (None, TreeJoint::Free { coord }) => (coord + 3, 3),
                (Some(mi), TreeJoint::Mate { coord, .. })
                    if matches!(self.kinds[mi], MateKind::Ball) =>
                {
                    (*coord, 3)
                }
                _ => continue,
            };
            if !done.insert(c.body) {
                continue;
            }
            let w = V3::new(st.q[start], st.q[start + 1], st.q[start + 2]);
            st.base[c.body] = (rot_exp(w) * st.base[c.body]).normalize();
            for i in 0..n {
                st.q[start + i] = 0.0;
            }
        }
    }

    /// Human description of row r: which mate or coupling, which component.
    pub fn row_text(&self, r: usize) -> String {
        match &self.rows[r] {
            Row::Loop { mate, kind } => format!(
                "mate '{}' ({}) {}",
                self.mate_names[*mate],
                self.kinds[*mate].word(),
                row_kind_word(kind)
            ),
            Row::Linear { coupling, .. }
            | Row::Geneva { coupling, .. }
            | Row::Cam { coupling, .. } => format!("coupling {}", self.coupling_text[*coupling]),
        }
    }

    /// The mate or coupling a row comes from: ("mate", name) or ("coupling", text).
    pub fn row_owner(&self, r: usize) -> String {
        match &self.rows[r] {
            Row::Loop { mate, .. } => self.mate_names[*mate].clone(),
            Row::Linear { coupling, .. }
            | Row::Geneva { coupling, .. }
            | Row::Cam { coupling, .. } => self.coupling_text[*coupling].clone(),
        }
    }

    pub fn row_count(&self) -> usize {
        self.rows.len()
    }

    pub fn row_is_len(&self, r: usize) -> bool {
        self.row_is_length(r)
    }

    /// Full scaled constraint Jacobian over all coordinates (rows × coords).
    pub fn jacobian(&self, st: &State) -> Mat {
        let n = self.coords.len();
        let mut j = Mat::zeros(self.rows.len(), n);
        let mut buf = Vec::new();
        for r in 0..self.rows.len() {
            let cols = self.row_coords[r].clone();
            buf.resize(cols.len(), 0.0);
            self.eval_row(st, r, &cols, &mut buf);
            let sr = self.scale_row(r);
            for (c, &k) in cols.iter().enumerate() {
                j.set(r, k, buf[c] * sr * self.scale_col(k));
            }
        }
        j
    }

    /// Largest residual over all rows at the current poses.
    pub fn max_residual(&self, st: &State) -> (f64, Option<usize>) {
        let mut best = (0.0, None);
        for r in 0..self.rows.len() {
            let g = self.eval_row(st, r, &[], &mut []).abs();
            if g > best.0 {
                best = (g, Some(r));
            }
        }
        best
    }

    /// Per block of free coordinates: singular values of its Jacobian, largest first,
    /// divided by the largest.
    pub fn block_sigmas(&self, st: &State) -> Vec<Vec<f64>> {
        let mut out = Vec::new();
        for (cols, rows) in &self.blocks {
            let mut jac = Mat::zeros(rows.len(), cols.len());
            self.residuals(st, rows, cols, Some(&mut jac));
            let s = svd(&jac);
            let mx = s.max_s();
            let mut v: Vec<f64> =
                s.s.iter()
                    .map(|x| if mx > 0.0 { x / mx } else { 0.0 })
                    .collect();
            v.sort_by(|a, b| b.total_cmp(a));
            out.push(v);
        }
        out
    }
}

fn coupling_refs(c: &Coupling) -> Vec<&CoordRef> {
    match c {
        Coupling::Gear { a, b, carrier, .. } => {
            let mut v = vec![a, b];
            if let Some(cr) = carrier {
                v.push(cr);
            }
            v
        }
        Coupling::Rack { a, b, .. }
        | Coupling::Screw { a, b, .. }
        | Coupling::Belt { a, b, .. }
        | Coupling::Linear { a, b, .. }
        | Coupling::Geneva { a, b, .. } => vec![a, b],
        Coupling::Cam { cam, follower, .. } => vec![cam, follower],
    }
}

/// Short text for a coupling: `gear crank~block→cam~head`.
pub fn coupling_word(c: &Coupling) -> String {
    let (w, refs) = match c {
        Coupling::Gear { .. } => ("gear", coupling_refs(c)),
        Coupling::Rack { .. } => ("rack", coupling_refs(c)),
        Coupling::Screw { .. } => ("screw", coupling_refs(c)),
        Coupling::Belt { .. } => ("belt", coupling_refs(c)),
        Coupling::Linear { .. } => ("linear", coupling_refs(c)),
        Coupling::Cam { .. } => ("cam", coupling_refs(c)),
        Coupling::Geneva { .. } => ("geneva", coupling_refs(c)),
    };
    format!(
        "{w} {}",
        refs.iter()
            .map(|r| r.mate.as_str())
            .collect::<Vec<_>>()
            .join("→")
    )
}

/// Geneva wheel angle G(α) for driver angle α with n slots, and dG/dα. The index is centred
/// on α = 0 (mod 2π); the wheel turns in the opposite sense.
pub fn geneva(alpha: f64, n: f64) -> (f64, f64) {
    use std::f64::consts::{PI, TAU};
    let lam = (PI / n).sin();
    let k = (alpha / TAU).round();
    let al = alpha - TAU * k;
    let a0 = PI / 2.0 - PI / n;
    let step = TAU / n;
    if al.abs() <= a0 {
        let (s, c) = al.sin_cos();
        let phi = (lam * s).atan2(1.0 - lam * c);
        let d = (lam * c - lam * lam) / (1.0 - 2.0 * lam * c + lam * lam);
        (-step * k - phi, -d)
    } else if al > 0.0 {
        (-step * k - PI / n, 0.0)
    } else {
        (-step * k + PI / n, 0.0)
    }
}

/// Points where the mesh's edges cross the section plane, in the section frame's x-y.
fn section_points(mesh: &crate::types::TriMeshData, sec: &Pose) -> Vec<[f64; 2]> {
    let inv = sec.inverse();
    let local: Vec<V3> = mesh.verts.iter().map(|v| inv.transform_point(*v)).collect();
    let mut out = Vec::new();
    for t in &mesh.tris {
        for e in 0..3 {
            let (i, j) = (t[e] as usize, t[(e + 1) % 3] as usize);
            if i > j {
                continue; // each shared edge once (the other triangle has it the other way)
            }
            let (a, b) = (local[i], local[j]);
            if (a.z > 0.0) != (b.z > 0.0) {
                let s = a.z / (a.z - b.z);
                let p = a + (b - a) * s;
                out.push([p.x, p.y]);
            } else if a.z == 0.0 {
                out.push([a.x, a.y]);
            }
        }
    }
    out
}

/// Convex hull (Andrew's monotone chain), counter-clockwise.
pub fn hull2(pts: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut p = pts.to_vec();
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup();
    if p.len() < 3 {
        return p;
    }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| {
        (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    };
    let mut lower: Vec<[f64; 2]> = Vec::new();
    for &x in &p {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], x) <= 0.0 {
            lower.pop();
        }
        lower.push(x);
    }
    let mut upper: Vec<[f64; 2]> = Vec::new();
    for &x in p.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], x) <= 0.0 {
            upper.pop();
        }
        upper.push(x);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

// ---------------------------------------------------------------------------------------
// Mobility
// ---------------------------------------------------------------------------------------

/// What the mobility analysis found.
#[derive(Clone, Debug)]
pub struct Mobility {
    /// Joint coordinates in the reduced model (tree joints and floating bodies).
    pub coords: usize,
    /// Constraint rows (loop closures, couplings, cams).
    pub rows: usize,
    /// Rank of the constraint Jacobian.
    pub rank: usize,
    /// Degrees of freedom before drives: coords − rank.
    pub dof: usize,
    /// Of those, how many survive a finite-motion probe (the rest are only first-order).
    pub finite_dof: usize,
    /// Rows that repeat others (over-constrained but consistent), by text.
    pub redundant: Vec<String>,
    /// Number of drives and how many of them are independent.
    pub drives: usize,
    pub drives_independent: usize,
    /// Degrees of freedom left after drives.
    pub free_after_drives: usize,
    /// For each remaining free motion: the coordinates (labels) that take part.
    pub free_motions: Vec<Vec<String>>,
    /// Grübler–Kutzbach count 6(n−1) − Σ(6 − f) − couplings (spatial).
    pub grubler: i64,
    /// Bodies connected to nothing.
    pub isolated: Vec<String>,
    pub findings: Vec<Finding>,
}

#[expect(
    clippy::too_many_arguments,
    reason = "one flat constructor for every finding field"
)]
pub(crate) fn finding(
    code: &str,
    sev: Severity,
    subject: &str,
    value: f64,
    limit: f64,
    unit: &'static str,
    msg: String,
    fix: Option<String>,
) -> Finding {
    Finding {
        code: code.to_string(),
        severity: sev,
        subject: subject.to_string(),
        frames: None,
        value,
        limit,
        unit,
        message: msg,
        fix,
        how: Provenance::Exact,
    }
}

/// Mobility of the mechanism at state `st` (which should be solved).
pub fn mobility(asm: &Assembly, model: &Model, st: &State) -> Mobility {
    let j = model.jacobian(st);
    let n = model.coords.len();
    let nr = model.rows.len();
    // rank by blocks over all coordinates (constraints only)
    let mut uf: Vec<usize> = (0..n).collect();
    fn find(uf: &mut [usize], mut x: usize) -> usize {
        while uf[x] != x {
            uf[x] = uf[uf[x]];
            x = uf[x];
        }
        x
    }
    for deps in &model.row_coords {
        for w in deps.windows(2) {
            let (a, b) = (find(&mut uf, w[0]), find(&mut uf, w[1]));
            if a != b {
                uf[a.max(b)] = a.min(b);
            }
        }
    }
    let mut groups: std::collections::BTreeMap<usize, (Vec<usize>, Vec<usize>)> =
        std::collections::BTreeMap::new();
    for k in 0..n {
        let root = find(&mut uf, k);
        groups.entry(root).or_default().0.push(k);
    }
    for (r, deps) in model.row_coords.iter().enumerate() {
        if let Some(&k) = deps.first() {
            let root = find(&mut uf, k);
            groups.entry(root).or_default().1.push(r);
        }
    }
    let mut rank = 0;
    let mut rank_d = 0;
    let mut redundant_rows = Vec::new();
    let mut free_motions = Vec::new();
    let mut null_dirs: Vec<Vec<(usize, f64)>> = Vec::new();
    for (cols, rows) in groups.values() {
        let sub = j.select_rows(rows).select_cols(cols);
        let s = svd(&sub);
        let mx = s.max_s();
        let tol = RANK_TOL * mx.max(1.0);
        let rk = s.rank(tol);
        rank += rk;
        let ind = independent_rows(&sub, 1e-7, 1e-12);
        for (i, &ok) in ind.iter().enumerate() {
            if !ok {
                redundant_rows.push(rows[i]);
            }
        }
        // null space of constraints alone → finite-motion probe directions
        for v in s.null_space(tol) {
            null_dirs.push(cols.iter().copied().zip(v).collect());
        }
        // with drives
        let dcols: Vec<usize> = (0..cols.len()).filter(|&c| model.driven[cols[c]]).collect();
        let mut aug = Mat::zeros(rows.len() + dcols.len(), cols.len());
        for r in 0..rows.len() {
            for c in 0..cols.len() {
                aug.set(r, c, sub.at(r, c));
            }
        }
        for (i, &c) in dcols.iter().enumerate() {
            aug.set(rows.len() + i, c, 1.0);
        }
        let s2 = svd(&aug);
        let tol2 = RANK_TOL * s2.max_s().max(1.0);
        rank_d += s2.rank(tol2);
        for v in s2.null_space(tol2) {
            let mx = v.iter().fold(0.0f64, |a, x| a.max(x.abs()));
            let mut labels: Vec<String> = Vec::new();
            for (c, x) in v.iter().enumerate() {
                if x.abs() > 0.1 * mx {
                    let lab = model.coords[cols[c]].label.clone();
                    if !labels.contains(&lab) {
                        labels.push(lab);
                    }
                }
            }
            free_motions.push(labels);
        }
    }
    let dof = n - rank;
    let ndrive = model.drive_coords.len();
    let drives_independent = rank_d - rank;
    let free_after = n - rank_d;
    // finite-motion probe along each constraint null direction
    let mut finite = 0;
    for dir in &null_dirs {
        if probe(model, st, dir) {
            finite += 1;
        }
    }
    let mut red_text: Vec<String> = Vec::new();
    for &r in &redundant_rows {
        let t = model.row_text(r);
        if !red_text.contains(&t) {
            red_text.push(t);
        }
    }
    let mut grubler: i64 = 6 * (asm.instances.len() as i64 - 1);
    for m in &asm.mates {
        grubler -= 6 - m.kind.dof() as i64;
    }
    grubler -= asm.couplings.len() as i64;
    let isolated: Vec<String> = model
        .isolated
        .iter()
        .map(|&i| model.names[i].clone())
        .collect();
    let mut fs = Vec::new();
    for name in &isolated {
        fs.push(finding(
            "ASM_PART_UNCONNECTED",
            Severity::Fail,
            name,
            6.0,
            0.0,
            "dof",
            format!("{name} is declared but no mate connects it (it floats free)"),
            Some(format!(
                "add `mate {name}.<connector> to <part>.<connector> <kind>` or `fixed`"
            )),
        ));
    }
    let mut floating = BTreeSet::new();
    for c in &model.coords {
        if c.mate.is_none() && !model.isolated.contains(&c.body) {
            floating.insert(c.body);
        }
    }
    for b in floating {
        let nm = &model.names[b];
        fs.push(finding(
            "ASM_NOT_GROUNDED",
            Severity::Fail,
            nm,
            6.0,
            0.0,
            "dof",
            format!(
                "{nm} and the parts mated to it are not connected to the ground {}",
                asm.ground
            ),
            Some(format!(
                "mate {nm} (or a part on it) to {} or to a part on it",
                asm.ground
            )),
        ));
    }
    if !red_text.is_empty() {
        fs.push(finding(
            "ASM_REDUNDANT",
            Severity::Pass,
            &model.row_owner(redundant_rows[0]),
            red_text.len() as f64,
            0.0,
            "rows",
            format!(
                "over-constrained but consistent: {} repeat{} other constraints",
                red_text.join("; "),
                if red_text.len() == 1 { "s" } else { "" }
            ),
            Some("fine for a rigid model; for dynamics make one of these mates a ball or cylindrical".into()),
        ));
    }
    if ndrive > drives_independent {
        fs.push(finding(
            "ASM_DRIVE_CONFLICT",
            Severity::Fail,
            "drives",
            ndrive as f64,
            drives_independent as f64,
            "drives",
            format!(
                "{} drive(s) fight the mechanism: only {} of {} can move independently",
                ndrive - drives_independent,
                drives_independent,
                ndrive
            ),
            Some(
                "remove a drive, or a coupling/mate that ties the driven coordinates together"
                    .into(),
            ),
        ));
    }
    if dof == 0 || finite == 0 && dof > 0 {
        let msg = if dof == 0 {
            "locked: the constraints leave no motion".to_string()
        } else {
            format!("locked: {dof} first-order freedom(s) vanish under finite motion (shaky)")
        };
        if ndrive > 0 || asm.mates.iter().any(|m| !matches!(m.kind, MateKind::Fixed)) {
            fs.push(finding(
                "ASM_LOCKED",
                if ndrive > 0 { Severity::Fail } else { Severity::Warn },
                &asm.name,
                0.0,
                1.0,
                "dof",
                msg,
                Some("check link lengths and mate kinds (a revolute that should be cylindrical or ball?)".into()),
            ));
        }
    }
    for fm in &free_motions {
        if ndrive > 0 {
            fs.push(finding(
                "ASM_UNDRIVEN",
                Severity::Warn,
                fm.first().map(String::as_str).unwrap_or("?"),
                1.0,
                0.0,
                "dof",
                format!("free motion nothing drives: {}", fm.join(", ")),
                Some(format!(
                    "drive or couple {}, add a stop, or make it fixed",
                    fm[0]
                )),
            ));
        }
    }
    Mobility {
        coords: n,
        rows: nr,
        rank,
        dof,
        finite_dof: finite.min(dof),
        redundant: red_text,
        drives: ndrive,
        drives_independent,
        free_after_drives: free_after,
        free_motions,
        grubler,
        isolated,
        findings: fs,
    }
}

/// Moves the mechanism a small step along `dir` (holding the coordinate with the largest
/// component) and re-solves; true when it closes with the step kept.
fn probe(model: &Model, st: &State, dir: &[(usize, f64)]) -> bool {
    // Hold the coordinate with the largest component, preferring one that is not a
    // rotation vector (those are folded into their base rotation by every solver step, so
    // they cannot be held).
    let mx = dir.iter().fold(0.0f64, |a, x| a.max(x.1.abs()));
    let plain = dir
        .iter()
        .filter(|(c, x)| !model.is_rotvec(*c) && x.abs() > 1e-6 * mx)
        .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()));
    let Some(&(k, v)) = plain.or_else(|| dir.iter().max_by(|a, b| a.1.abs().total_cmp(&b.1.abs())))
    else {
        return false;
    };
    if v.abs() < 1e-12 {
        return false;
    }
    let mut m2 = model.clone();
    for d in m2.driven.iter_mut() {
        *d = false;
    }
    m2.driven[k] = true;
    m2.make_blocks();
    let eps = 1e-3;
    let mut s2 = st.clone();
    for &(c, x) in dir {
        s2.q[c] += eps * x / v.abs() * model.scale_col(c);
    }
    let target = s2.q[k];
    let info = m2.solve(&mut s2);
    info.converged && info.max_residual <= 1e-10 && (s2.q[k] - target).abs() < 1e-15
}

// ---------------------------------------------------------------------------------------
// Motion
// ---------------------------------------------------------------------------------------

/// The solved motion over the frame range.
#[derive(Clone, Debug)]
pub struct Solved {
    pub frames: Vec<i32>,
    /// Joint coordinates per frame.
    pub q: Vec<Vec<f64>>,
    /// Body poses per frame (`poses[f][body]`).
    pub poses: Vec<Vec<Pose>>,
    /// Largest closure residual per frame (m or rad).
    pub residual: Vec<f64>,
    /// Drive values per frame (drive order).
    pub drive_values: Vec<Vec<f64>>,
    /// Base rotations of ball and free joints per frame.
    pub bases: Vec<Vec<Quat>>,
    pub findings: Vec<Finding>,
    /// Frames solved before a lock-up (all of them when the motion completes).
    pub complete: bool,
    /// Drive value at which the mechanism locks, when found (drive 0), and the mate.
    pub limit: Option<(f64, String)>,
}

/// Drive values at (possibly fractional) frame `f`.
pub fn drive_values(asm: &Assembly, f: f64) -> Vec<f64> {
    let f0 = f64::from(asm.frames[0]);
    asm.drives
        .iter()
        .map(|d| match &d.motion {
            DriveMotion::Constant { start, per_frame } => start + per_frame * (f - f0),
            DriveMotion::Profile { values } => {
                let x = (f - f0).max(0.0);
                let i = (x.floor() as usize).min(values.len().saturating_sub(1));
                let j = (i + 1).min(values.len().saturating_sub(1));
                let t = x - x.floor();
                values.get(i).copied().unwrap_or(0.0) * (1.0 - t)
                    + values.get(j).copied().unwrap_or(0.0) * t
            }
        })
        .collect()
}

/// Solves every frame of the motion by continuation.
pub fn run_motion(asm: &Assembly, model: &Model, st0: &State) -> Solved {
    let frames: Vec<i32> = (asm.frames[0]..=asm.frames[1]).collect();
    let mut out = Solved {
        frames: Vec::new(),
        q: Vec::new(),
        poses: Vec::new(),
        residual: Vec::new(),
        drive_values: Vec::new(),
        bases: Vec::new(),
        findings: Vec::new(),
        complete: true,
        limit: None,
    };
    let mut st = st0.clone();
    let mut prev: Vec<Vec<f64>> = Vec::new();
    let mut last_good: Option<State> = None;
    let mut branch_reported = false;
    let mut expected: Vec<usize> = Vec::new();
    for &f in &frames {
        let dv = drive_values(asm, f64::from(f));
        // predictor
        if prev.len() >= 2 {
            let (a, b) = (&prev[prev.len() - 2], &prev[prev.len() - 1]);
            for k in 0..st.q.len() {
                if !model.driven[k] {
                    st.q[k] = 2.0 * b[k] - a[k];
                }
            }
        }
        model.set_drives(&mut st, &dv);
        let info = model.solve(&mut st);
        if !info.converged {
            // retry from the last good state without the predictor
            if let Some(b) = &last_good {
                st = b.clone();
                model.set_drives(&mut st, &dv);
                let info2 = model.solve(&mut st);
                if info2.converged {
                    record(&mut out, f, &st, &dv, info2.max_residual);
                    prev.push(st.q.clone());
                    last_good = Some(st.clone());
                    continue;
                }
            }
            let what = info
                .worst_row
                .map(|r| model.row_text(r))
                .unwrap_or_else(|| "a constraint".into());
            let owner = info
                .worst_row
                .map(|r| model.row_owner(r))
                .unwrap_or_default();
            let lim = last_good
                .as_ref()
                .and_then(|good| find_limit(asm, model, good, &out, f));
            let lim_txt = match (&lim, asm.drives.first()) {
                (Some(x), Some(d)) => {
                    let m = asm.mate_index(&d.coord.mate);
                    let ang = m.is_some_and(|mi| {
                        asm.mates[mi]
                            .kind
                            .is_angle(d.coord.dof.unwrap_or(asm.mates[mi].kind.primary()))
                    });
                    if ang {
                        format!(" (drive limit {:.4}°)", x.to_degrees())
                    } else {
                        format!(" (drive limit {:.4} mm)", x * 1000.0)
                    }
                }
                _ => String::new(),
            };
            out.findings.push(Finding {
                code: "ASM_CANNOT_CLOSE".into(),
                severity: Severity::Fail,
                subject: owner.clone(),
                frames: Some((f, f)),
                value: info.max_residual,
                limit: CLOSE_TOL,
                unit: "m|rad",
                message: format!(
                    "frame {f}: {what} cannot close, gap {:.3} mm{lim_txt}",
                    info.max_residual * 1000.0
                ),
                fix: Some(format!(
                    "limit the drive range, or change the lengths around {owner} so the loop reaches"
                )),
                how: Provenance::Exact,
            });
            if let Some(x) = lim {
                out.limit = Some((x, owner));
            }
            out.complete = false;
            break;
        }
        let sig = model.block_sigmas(&st);
        if expected.is_empty() {
            expected = sig
                .iter()
                .map(|v| v.iter().filter(|&&x| x > RANK_TOL).count())
                .collect();
        }
        if !branch_reported {
            let worst = sig
                .iter()
                .zip(&expected)
                .filter(|(_, &e)| e > 0)
                .map(|(v, &e)| v[e - 1])
                .fold(1.0f64, f64::min);
            if worst < BRANCH_TOL {
                branch_reported = true;
                out.findings.push(Finding {
                    code: "ASM_BRANCH_POINT".into(),
                    severity: Severity::Warn,
                    subject: asm.name.clone(),
                    frames: Some((f, f)),
                    value: worst,
                    limit: BRANCH_TOL,
                    unit: "",
                    message: format!(
                        "frame {f}: singular pose (dead centre or change point); continuation kept the branch"
                    ),
                    fix: Some("if the motion flips here, add a stop or change a link length".into()),
                    how: Provenance::Exact,
                });
            }
        }
        record(&mut out, f, &st, &dv, info.max_residual);
        prev.push(st.q.clone());
        last_good = Some(st.clone());
    }
    // limits
    for (mi, m) in asm.mates.iter().enumerate() {
        let Some([lo, hi]) = m.limits else { continue };
        let Some(k) = model
            .coords
            .iter()
            .position(|c| c.mate == Some(mi) && c.dof == m.kind.primary())
        else {
            continue;
        };
        for (fi, q) in out.q.iter().enumerate() {
            if q[k] < lo - 1e-12 || q[k] > hi + 1e-12 {
                out.findings.push(Finding {
                    code: "ASM_LIMIT".into(),
                    severity: Severity::Fail,
                    subject: m.name.clone(),
                    frames: Some((out.frames[fi], out.frames[fi])),
                    value: q[k],
                    limit: if q[k] < lo { lo } else { hi },
                    unit: if m.kind.is_angle(m.kind.primary()) {
                        "rad"
                    } else {
                        "m"
                    },
                    message: format!(
                        "mate '{}' passes its stop at frame {}",
                        m.name, out.frames[fi]
                    ),
                    fix: Some("reduce the drive range or widen the limits".into()),
                    how: Provenance::Exact,
                });
                break;
            }
        }
    }
    out
}

fn record(out: &mut Solved, f: i32, st: &State, dv: &[f64], res: f64) {
    out.frames.push(f);
    out.q.push(st.q.clone());
    out.poses.push(st.poses.clone());
    out.residual.push(res);
    out.drive_values.push(dv.to_vec());
    out.bases.push(st.base.clone());
}

/// Bisects drive 0 between the last good frame and frame `f` to the value where the
/// mechanism stops closing (to 1e-10 of the drive).
fn find_limit(asm: &Assembly, model: &Model, good: &State, out: &Solved, f: i32) -> Option<f64> {
    let d_good = out.drive_values.last()?.clone();
    let d_bad = drive_values(asm, f64::from(f));
    let (mut lo, mut hi) = (0.0f64, 1.0f64);
    let mut last = good.clone();
    for _ in 0..80 {
        let t = 0.5 * (lo + hi);
        let dv: Vec<f64> = d_good
            .iter()
            .zip(&d_bad)
            .map(|(a, b)| a + (b - a) * t)
            .collect();
        let mut st = last.clone();
        model.set_drives(&mut st, &dv);
        let info = model.solve(&mut st);
        if info.converged {
            lo = t;
            last = st;
        } else {
            hi = t;
        }
        if (hi - lo) * (d_bad[0] - d_good[0]).abs() < 1e-11 {
            break;
        }
    }
    Some(d_good[0] + (d_bad[0] - d_good[0]) * lo)
}

/// Solves at a fractional frame starting from state `from` (used by the sweep).
pub fn solve_at(asm: &Assembly, model: &Model, from: &State, f: f64) -> Option<State> {
    let mut st = from.clone();
    let dv = drive_values(asm, f);
    model.set_drives(&mut st, &dv);
    let info = model.solve(&mut st);
    info.converged.then_some(st)
}

/// The full state at solved frame index `fi`.
pub fn state_at(solved: &Solved, fi: usize) -> State {
    State {
        q: solved.q[fi].clone(),
        base: solved.bases[fi].clone(),
        poses: solved.poses[fi].clone(),
    }
}

/// Connector world frame for an instance at a pose.
pub fn conn_world(asm: &Assembly, poses: &[Pose], r: &ConnRef) -> Option<Pose> {
    let i = asm.instance_index(&r.instance)?;
    let c = asm.connector(r).ok()?;
    Some(poses[i] * c.frame())
}
