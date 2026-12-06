//! The convex constraint solve: contacts (frictionless, pyramidal or elliptic friction cones,
//! `condim` 1, 3, 4, 6), joint and tendon limits, dof friction loss and equality constraints
//! as rows of one regularised convex program, solved by a primal Newton method with an exact
//! line search and a warm start.
//!
//! # Formulation
//!
//! With `a` the generalised acceleration, `a₀ = M⁻¹ τ_smooth` the unconstrained one, rows
//! `J`, reference accelerations `aref` and a positive regulariser `R` (`D = R⁻¹`), the solve
//! minimises the strictly convex
//!
//! ```text
//!   ℓ(a) = ½ (a − a₀)ᵀ M (a − a₀) + Σ_rows s(J a − aref)
//! ```
//!
//! where `s` is `½ D x²` for an equality row, the one-sided `½ D min(x, 0)²` for a limit,
//! a frictionless contact or a pyramid edge, the Huber function of width `R·μ_loss` for
//! friction loss, and for an elliptic contact `½ D_m dist²(u, K*)`: the squared distance of
//! the scaled velocity residual `u = diag(μ, μ₁ … μ_{d−1}) x` to the dual cone. The row forces
//! are `f = −∂s/∂x`, the optimum satisfies `M (a − a₀) = Jᵀ f`, and every contact force lies in
//! its friction cone. This is the convex compliant (SAP-type) problem: a regularised,
//! cone-constrained quadratic program with a unique solution, whatever the active set, which
//! is why a Newton method with exact line search converges in a handful of iterations.
//!
//! MuJoCo's soft-constraint model is the special case in which `R` and `aref` come from
//! `solref`/`solimp`; this module computes exactly those (`mj_diagApprox`,
//! `mj_makeImpedance`, `mj_referenceConstraint`, for the non-discrete integrators), so at
//! matched parameters it solves MuJoCo's problem. Its termination test is MuJoCo's: scaled
//! cost improvement or gradient below `opt.tolerance`; `opt.tolerance = 0` is the accuracy
//! mode (iterate until the cost stops decreasing).
//!
//! The solve runs from [`crate::forward::forward_with`] when there are contacts, and from
//! [`crate::constraint::fwd_constraint`]'s caller in MuJoCo-soft mode when the model has
//! friction loss; otherwise the hard holonomic solve of [`crate::constraint`] is used.

use crate::contact::Contact;
use crate::data::Data;
use crate::math::{self, V3};
use crate::model::{Cone, ContactDamping, JointType, Model};

/// Kind of a row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EfcType {
    Equality,
    FrictionDof,
    LimitJoint,
    LimitTendon,
    ContactFrictionless,
    ContactPyramidal,
    ContactElliptic,
    /// Normal row of a velocity-level contact ([`crate::model::ContactDamping::Step`]): a
    /// unilateral quadratic row.
    ContactNormal,
    /// Friction row of a velocity-level contact: a member of a group (the two tangents, the
    /// spin, the two rolls) whose force is bounded by `friction · f_n` with `f_n` the
    /// contact's normal force (fixed point over solves). A pair's set is the disk (elliptic
    /// cone, Coulomb-exact) or the inscribed square `|f_a|/μ_a + |f_b|/μ_b ≤ f_n` (pyramidal
    /// cone, an approximation: up to 29.3 % below Coulomb at 45°, never above; see
    /// `PyramidPair`).
    ContactFriction,
}

/// Zone of a row at the solution.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum EfcState {
    /// No force.
    #[default]
    Satisfied,
    /// Force `−D·x`.
    Quadratic,
    /// Friction loss saturated at `+μ_loss` / `−μ_loss`.
    LinearNeg,
    LinearPos,
    /// Elliptic contact sliding on the cone surface; velocity-level friction group sliding.
    Cone,
}

/// Statistics of the last solve.
#[derive(Clone, Copy, Debug, Default)]
pub struct SolverStats {
    /// Newton iterations.
    pub iterations: usize,
    /// Line-search evaluations, summed over the iterations.
    pub ls_evals: usize,
    /// Whether the warm start was used (lower cost than `a₀`).
    pub warm: bool,
    /// Cost at the start and at the end.
    pub cost0: f64,
    pub cost: f64,
    /// Last scaled improvement and gradient norm (MuJoCo's termination quantities).
    pub improvement: f64,
    pub gradient: f64,
    /// Solves of the friction-bound fixed point (velocity-level contacts; 1 otherwise).
    pub solves: usize,
    /// Hessian factorisations from scratch, reuses of the previous factor (no row changed
    /// zone), and rank-one up/downdates applied to it.
    pub factorizations: usize,
    pub reuses: usize,
    pub rank1: usize,
    /// Velocity-level friction: whether the semismooth Newton phase reached the fixed point
    /// (false: the nested fixed point finished it).
    pub coupled: bool,
}

/// Rows, parameters, forces and workspace of the convex solve (MuJoCo's `efc_*` arrays).
#[derive(Clone, Debug, Default)]
pub struct Efc {
    pub nefc: usize,
    pub typ: Vec<EfcType>,
    /// Index of the constraint, dof, joint, tendon or contact of each row.
    pub id: Vec<usize>,
    /// Dense Jacobian, `nefc × nv`.
    pub j: Vec<f64>,
    pub pos: Vec<f64>,
    pub margin: Vec<f64>,
    pub vel: Vec<f64>,
    pub aref: Vec<f64>,
    pub r: Vec<f64>,
    pub d: Vec<f64>,
    pub frictionloss: Vec<f64>,
    pub force: Vec<f64>,
    pub state: Vec<EfcState>,
    /// Per contact of [`Data::contacts`]: friction of the regularised cone (MuJoCo's
    /// `contact.mu`) and the first row (`usize::MAX` when excluded).
    pub mu: Vec<f64>,
    pub efc_adr: Vec<usize>,
    pub stats: SolverStats,
    /// Velocity-level friction rows: the row's friction coefficient and its group (first row,
    /// size); `(0, 0)` for other rows.
    pub fr: Vec<f64>,
    pub grp: Vec<(usize, usize)>,
    // per-row non-zero dofs
    nz: Vec<usize>,
    nzadr: Vec<usize>,
    // the same pattern as contiguous runs `[start, end)`
    sp: Vec<(usize, usize)>,
    spadr: Vec<usize>,
    // workspace
    mdense: Vec<f64>,
    h: Vec<f64>,
    jar: Vec<f64>,
    jp: Vec<f64>,
    a: Vec<f64>,
    da: Vec<f64>,
    ma: Vec<f64>,
    mp: Vec<f64>,
    grad: Vec<f64>,
    p: Vec<f64>,
    tmp: Vec<f64>,
    ls_x: Vec<f64>,
    ls_f: Vec<f64>,
    ls_st: Vec<EfcState>,
    fr_buf: Vec<f64>,
    row_buf: Vec<f64>,
    jac_buf: Vec<f64>,
    // friction fixed point: normal rows, bounds, normal forces, residual, Anderson history
    // (`ANDERSON_MEMORY + 1` iterates and residuals, row-major, oldest first)
    fp_normals: Vec<usize>,
    fp_f: Vec<f64>,
    fp_g: Vec<f64>,
    fp_r: Vec<f64>,
    fp_hf: Vec<f64>,
    fp_hr: Vec<f64>,
    // per contact with grouped rows: the union of its rows' non-zero dofs (sorted)
    unz: Vec<usize>,
    unzadr: Vec<usize>,
    mark: Vec<bool>,
    // Hessian cache: the curvature zone of each row now and in the factor `h` (`ZONE_*`),
    // whether `h` factors the current rows, whether it holds blocks that depend on the
    // residual or the friction bound, and rank-one updates since it was built
    zone: Vec<u8>,
    hzone: Vec<u8>,
    // exact line search: breakpoints (α, row, ΔA, ΔB)
    ls_ev: Vec<(f64, usize, f64, f64)>,
    ls_disk: Vec<LsDisk>,
    ls_ev2: Vec<(f64, usize, f64, f64)>,
    // coupled Newton: per coupled contact its normal row, the columns U = D_n·J_Rᵀ·∂f/∂F and
    // H⁻¹U (row-major, contact-major), and the small system I + VᵀH⁻¹U
    cp_rows: Vec<usize>,
    cp_u: Vec<f64>,
    cp_z: Vec<f64>,
    cp_s: Vec<f64>,
    cp_w: Vec<f64>,
    h_valid: bool,
    h_dep: bool,
    h_updates: usize,
    hv: Vec<f64>,
}

/// No curvature.
const ZONE_NONE: u8 = 0;
/// `d·JᵢᵀJᵢ` (a scalar row in its quadratic zone; a stuck component of a pyramid pair).
const ZONE_QUAD: u8 = 1;
/// A block that depends on the residual or the friction bound (elliptic cone, friction disk
/// sliding): the factor is rebuilt.
const ZONE_DEP: u8 = 2;

impl Efc {
    fn clear(&mut self) {
        self.nefc = 0;
        for v in [
            &mut self.j,
            &mut self.pos,
            &mut self.margin,
            &mut self.vel,
            &mut self.aref,
            &mut self.r,
            &mut self.d,
            &mut self.frictionloss,
            &mut self.force,
            &mut self.mu,
        ] {
            v.clear();
        }
        self.typ.clear();
        self.id.clear();
        self.fr.clear();
        self.grp.clear();
        self.state.clear();
        self.efc_adr.clear();
        self.nz.clear();
        self.nzadr.clear();
        self.sp.clear();
        self.spadr.clear();
        self.unz.clear();
        self.unzadr.clear();
        self.h_valid = false;
        self.stats = SolverStats::default();
    }
}

/// MuJoCo's `mjMINIMP` / `mjMAXIMP`.
const MINIMP: f64 = 0.0001;
const MAXIMP: f64 = 0.9999;

/// Clamped `solref` (MuJoCo `clampSolRef`, non-discrete integrators).
fn clamp_ref(raw: &[f64; 2], h: f64, refsafe: bool, friction: bool) -> [f64; 2] {
    let (mut r0, mut r1) = (raw[0], raw[1]);
    if (r0 > 0.0) != (r1 > 0.0) {
        (r0, r1) = if friction { (0.0, 0.0) } else { (0.02, 1.0) };
    }
    if refsafe && r0 > 0.0 {
        r0 = r0.max(2.0 * h);
    }
    [r0, r1]
}

fn clamp_imp(si: &[f64; 5]) -> [f64; 5] {
    let c = |x: f64| x.clamp(MINIMP, MAXIMP);
    [c(si[0]), c(si[1]), si[2].max(0.0), c(si[3]), si[4].max(1.0)]
}

/// `(K, B)` of a clamped `solref` and `solimp` (MuJoCo `mj_makeImpedance`, `computeB`).
fn kb(sr: &[f64; 2], si: &[f64; 5]) -> (f64, f64) {
    let k = if sr[0] > 0.0 {
        1.0 / (si[1] * si[1] * sr[0] * sr[0] * sr[1] * sr[1]).max(math::MINVAL)
    } else {
        -sr[0] / (si[1] * si[1]).max(math::MINVAL)
    };
    (k, b_of(sr, si[1]))
}

fn b_of(sr: &[f64; 2], dmax: f64) -> f64 {
    if sr[1] > 0.0 {
        2.0 / (dmax * sr[0]).max(math::MINVAL)
    } else {
        -sr[1] / dmax.max(math::MINVAL)
    }
}

/// MuJoCo's impedance `d(pos − margin)` (`getimpedance`).
fn impedance(si: &[f64; 5], dif: f64) -> f64 {
    if si[0] == si[1] || si[2] <= math::MINVAL {
        return 0.5 * (si[0] + si[1]);
    }
    if dif == 0.0 {
        return si[0];
    }
    let ad = dif.abs();
    if ad >= si[2] {
        return si[1];
    }
    let x = ad / si[2];
    if x >= 1.0 || x <= 0.0 {
        return if x >= 1.0 { si[1] } else { si[0] };
    }
    let p = si[4];
    let y = if p == 1.0 {
        x
    } else if p == 2.0 {
        let (a, b) = if si[3] == 0.5 {
            (2.0, 2.0)
        } else {
            (1.0 / si[3], 1.0 / (1.0 - si[3]))
        };
        if x <= si[3] {
            a * x * x
        } else {
            1.0 - b * (1.0 - x) * (1.0 - x)
        }
    } else {
        let a = 1.0 / si[3].powf(p - 1.0);
        let b = 1.0 / (1.0 - si[3]).powf(p - 1.0);
        if x <= si[3] {
            a * x.powf(p)
        } else {
            1.0 - b * (1.0 - x).powf(p)
        }
    };
    si[0] + y * (si[1] - si[0])
}

/// Whether the convex solve handles this model state: contacts present, or friction loss in
/// MuJoCo-soft mode.
pub fn needed(m: &Model, d: &Data) -> bool {
    if m.opt.disable.constraint || m.nv == 0 {
        return false;
    }
    let contacts = !m.opt.disable.contact && d.contacts.iter().any(|c| !c.exclude);
    if contacts {
        return true;
    }
    if m.opt.constraint_mode != crate::model::ConstraintMode::MujocoSoft {
        return false;
    }
    let floss = !m.opt.disable.frictionloss && m.dofs.iter().any(|x| x.frictionloss > 0.0);
    // soft equality rows are solved in MuJoCo's primal form as well: their regulariser can be
    // as small as mjMINVAL (a body whose invweight0 is zero), where the dual matrix
    // J M⁻¹ Jᵀ + R of a rank-deficient row set is singular to roundoff
    let soft_eq = !m.opt.disable.equality && m.constraints.iter().any(|c| c.active);
    floss || soft_eq || limit_rows(m, d)
}

/// Whether any joint or tendon limit row exists at the current position (MuJoCo's rule:
/// `dist < margin` on either side).
fn limit_rows(m: &Model, d: &Data) -> bool {
    if m.opt.disable.limit {
        return false;
    }
    let joints = m.joints.iter().any(|jt| {
        jt.limited && matches!(jt.jtype, JointType::Hinge | JointType::Slide) && {
            let q = d.qpos[jt.qposadr];
            q - jt.range[0] < jt.margin || jt.range[1] - q < jt.margin
        }
    });
    joints
        || m.tendons.iter().enumerate().any(|(t, ten)| {
            let l = d.ten_length[t];
            ten.limited && (l - ten.range[0] < ten.margin || ten.range[1] - l < ten.margin)
        })
}

/// The convex solve at the current state: fills `qacc`, `qfrc_constraint`, [`Data::efc`].
/// Requires the position, velocity and acceleration stages and [`Data::contacts`].
pub fn solve(m: &Model, d: &mut Data) {
    let mut e = std::mem::take(&mut d.efc);
    e.clear();
    assemble(m, d, &mut e);
    // velocity-level friction: bounds `friction · f_n` from the last step's normal forces,
    // then solves until the normal forces stop changing (each solve is convex; the fixed
    // point is Coulomb's law with the step's own normal forces)
    let has_friction = e.typ.contains(&EfcType::ContactFriction);
    if has_friction {
        let prev = std::mem::take(&mut d.contact_fn_prev);
        set_friction_bounds(d, &mut e, |key| {
            prev.iter()
                .find(|(k, _)| *k == key)
                .map_or(0.0, |&(_, f)| f)
        });
        d.contact_fn_prev = prev;
    }
    newton(m, d, &mut e, false);
    let mut solves = 1;
    if has_friction {
        e.stats.coupled = semismooth(m, d, &mut e);
        if !e.stats.coupled {
            // converge the convex solve at the bounds the semismooth phase left, then the
            // nested fixed point from there
            newton(m, d, &mut e, true);
            solves = 1 + friction_fixed_point(m, d, &mut e);
        }
        d.contact_fn_prev.clear();
        for (ci, c) in d.contacts.iter().enumerate() {
            let adr = e.efc_adr[ci];
            if adr != usize::MAX && e.typ[adr] == EfcType::ContactNormal {
                d.contact_fn_prev.push((c.key, e.force[adr].max(0.0)));
            }
        }
    }
    e.stats.solves = solves;
    d.efc = e;
}

/// The friction bounds' fixed point `F = f_n(F)` (velocity-level contacts), after a first
/// solve with the bounds already in `e`: re-solves (each warm-started from the last
/// solution) until the bounds and the normal forces agree to `rel · max f_n`, the bounds
/// updated by Anderson acceleration (type II, memory [`ANDERSON_MEMORY`]) of the plain
/// iteration `F ← f_n`: while the stick/slip zones stay fixed the map is affine and
/// converges linearly at its dominant contraction (measured 0.1 to 0.5 per solve on a
/// humanoid), which the extrapolation removes. Bounds stay ≥ 0; the history restarts when
/// the residual grows. Returns the number of solves.
fn friction_fixed_point(m: &Model, d: &mut Data, e: &mut Efc) -> usize {
    // the normal row of each contact that has friction rows, and the bound now in use
    let mut normals = std::mem::take(&mut e.fp_normals);
    normals.clear();
    normals.extend((0..e.nefc).filter(|&i| {
        e.typ[i] == EfcType::ContactNormal && e.typ.get(i + 1) == Some(&EfcType::ContactFriction)
    }));
    let n = normals.len();
    let rel = if m.opt.tolerance <= 0.0 { 1e-13 } else { 1e-9 };
    let (mut f, mut g, mut r) = (
        std::mem::take(&mut e.fp_f),
        std::mem::take(&mut e.fp_g),
        std::mem::take(&mut e.fp_r),
    );
    let (mut hf, mut hr) = (std::mem::take(&mut e.fp_hf), std::mem::take(&mut e.fp_hr));
    f.clear();
    f.extend(normals.iter().map(|&i| e.frictionloss[i + 1]));
    g.resize(n, 0.0);
    r.resize(n, 0.0);
    hf.resize((ANDERSON_MEMORY + 1) * n, 0.0);
    hr.resize((ANDERSON_MEMORY + 1) * n, 0.0);
    // history length (iterates stored in hf/hr rows 0..len, oldest first)
    let mut len = 0usize;
    let mut last_norm = f64::INFINITY;
    let mut solves = 1;
    loop {
        let (mut fmax, mut change, mut norm) = (0.0f64, 0.0f64, 0.0);
        for (c, &i) in normals.iter().enumerate() {
            g[c] = e.force[i].max(0.0);
            r[c] = g[c] - f[c];
            fmax = fmax.max(g[c]);
            change = change.max(r[c].abs());
            norm += r[c] * r[c];
        }
        if change <= rel * fmax + 1e-300 || solves >= FIXED_POINT_SOLVES {
            break;
        }
        if norm > last_norm {
            len = 0;
        }
        last_norm = norm;
        if len == ANDERSON_MEMORY + 1 {
            hf.copy_within(n.., 0);
            hr.copy_within(n.., 0);
            len -= 1;
        }
        hf[len * n..(len + 1) * n].copy_from_slice(&g);
        hr[len * n..(len + 1) * n].copy_from_slice(&r);
        len += 1;
        // F ← g − Σ γ_j Δg_j with γ minimising |r − Σ γ_j Δr_j| (differences of
        // consecutive history entries)
        let k = len - 1;
        f.copy_from_slice(&g);
        if k > 0 {
            let dif = |h: &[f64], j: usize, x: usize| h[(j + 1) * n + x] - h[j * n + x];
            let mut a = [[0.0f64; ANDERSON_MEMORY]; ANDERSON_MEMORY];
            let mut b = [0.0f64; ANDERSON_MEMORY];
            for p in 0..k {
                for q in 0..k {
                    a[p][q] = (0..n).map(|x| dif(&hr, p, x) * dif(&hr, q, x)).sum();
                }
                a[p][p] *= 1.0 + 1e-12;
                b[p] = (0..n).map(|x| dif(&hr, p, x) * r[x]).sum();
            }
            if let Some(gam) = solve_small(&mut a, &mut b, k) {
                for (j, gj) in gam.iter().enumerate().take(k) {
                    for x in 0..n {
                        f[x] -= gj * dif(&hf, j, x);
                    }
                }
                for x in &mut f {
                    *x = x.max(0.0);
                }
            }
        }
        for (c, &i) in normals.iter().enumerate() {
            let mut k2 = i + 1;
            while k2 < e.nefc && e.typ[k2] == EfcType::ContactFriction && e.id[k2] == e.id[i] {
                e.frictionloss[k2] = f[c];
                k2 += 1;
            }
        }
        newton(m, d, e, true);
        solves += 1;
    }
    (e.fp_normals, e.fp_f, e.fp_g, e.fp_r, e.fp_hf, e.fp_hr) = (normals, f, g, r, hf, hr);
    solves
}

/// Anderson memory of [`friction_fixed_point`].
const ANDERSON_MEMORY: usize = 4;

/// Solve the `k × k` symmetric system `a γ = b` (Gaussian elimination with partial
/// pivoting); `None` when singular.
fn solve_small(
    a: &mut [[f64; ANDERSON_MEMORY]; ANDERSON_MEMORY],
    b: &mut [f64; ANDERSON_MEMORY],
    k: usize,
) -> Option<[f64; ANDERSON_MEMORY]> {
    for c in 0..k {
        let p = (c..k).max_by(|&x, &y| a[x][c].abs().total_cmp(&a[y][c].abs()))?;
        if a[p][c].abs() <= 1e-300 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..k {
            let fct = a[r][c] / a[c][c];
            for q in c..k {
                a[r][q] -= fct * a[c][q];
            }
            b[r] -= fct * b[c];
        }
    }
    let mut x = [0.0; ANDERSON_MEMORY];
    for c in (0..k).rev() {
        let mut v = b[c];
        for q in c + 1..k {
            v -= a[c][q] * x[q];
        }
        x[c] = v / a[c][c];
        if !x[c].is_finite() {
            return None;
        }
    }
    Some(x)
}

/// Most solves of the friction-bound fixed point in one step.
const FIXED_POINT_SOLVES: usize = 20;

/// Friction bounds (`frictionloss` of the friction rows) from normal-force estimates by key.
fn set_friction_bounds(d: &Data, e: &mut Efc, f_of: impl Fn(crate::contact::ContactKey) -> f64) {
    for i in 0..e.nefc {
        if e.typ[i] == EfcType::ContactFriction {
            e.frictionloss[i] = f_of(d.contacts[e.id[i]].key);
        }
    }
}

fn push_row(e: &mut Efc, typ: EfcType, id: usize, pos: f64, margin: f64) {
    e.fr.push(0.0);
    e.grp.push((0, 0));
    e.typ.push(typ);
    e.id.push(id);
    e.pos.push(pos);
    e.margin.push(margin);
    e.frictionloss.push(0.0);
}

/// Rows and their MuJoCo soft parameters, in MuJoCo's order: equality, friction loss,
/// limits, contacts.
#[inline(never)]
fn assemble(m: &Model, d: &mut Data, e: &mut Efc) {
    let nv = m.nv;
    let h = m.opt.timestep;
    let refsafe = !m.opt.disable.refsafe;
    // equality rows (their R and aref from the constraint module's soft terms)
    let neq = crate::constraint::soft_equality_rows(
        m,
        d,
        &mut e.j,
        &mut e.aref,
        &mut e.r,
        &mut e.pos,
        &mut e.id,
    );
    for _ in 0..neq {
        e.typ.push(EfcType::Equality);
        e.margin.push(0.0);
        e.frictionloss.push(0.0);
        e.fr.push(0.0);
        e.grp.push((0, 0));
    }
    let mut row = std::mem::take(&mut e.row_buf);
    row.resize(nv, 0.0);
    // dof friction loss: K = 0, pos = 0
    if !m.opt.disable.frictionloss {
        for (i, dof) in m.dofs.iter().enumerate() {
            if dof.frictionloss <= 0.0 {
                continue;
            }
            row.fill(0.0);
            row[i] = 1.0;
            e.j.extend_from_slice(&row);
            push_row(e, EfcType::FrictionDof, i, 0.0, 0.0);
            *e.frictionloss.last_mut().expect("row") = dof.frictionloss;
            let sr = clamp_ref(&dof.solref_friction, h, refsafe, false);
            let si = clamp_imp(&dof.solimp_friction);
            let imp = impedance(&si, 0.0);
            let b = b_of(&sr, si[1]);
            let r = ((1.0 - imp) * m.dof_invweight0[i] / imp).max(math::MINVAL);
            e.r.push(r);
            e.aref.push(-b * d.qvel[i]);
        }
    }
    // joint and tendon limits: one row per violated side (dist < margin)
    if !m.opt.disable.limit {
        for (jid, jt) in m.joints.iter().enumerate() {
            if !jt.limited || !matches!(jt.jtype, JointType::Hinge | JointType::Slide) {
                continue;
            }
            let q = d.qpos[jt.qposadr];
            for (dist, sgn) in [(q - jt.range[0], 1.0), (jt.range[1] - q, -1.0)] {
                if dist >= jt.margin {
                    continue;
                }
                row.fill(0.0);
                row[jt.dofadr] = sgn;
                e.j.extend_from_slice(&row);
                push_row(e, EfcType::LimitJoint, jid, dist, jt.margin);
                let vel = sgn * d.qvel[jt.dofadr];
                let (r, aref) = unilateral(
                    &jt.solref,
                    &jt.solimp,
                    dist,
                    jt.margin,
                    vel,
                    m.dof_invweight0[jt.dofadr],
                    h,
                    refsafe,
                );
                e.r.push(r);
                e.aref.push(aref);
            }
        }
        for (t, ten) in m.tendons.iter().enumerate() {
            if !ten.limited {
                continue;
            }
            let l = d.ten_length[t];
            let tj = &d.ten_j[t * nv..(t + 1) * nv];
            for (dist, sgn) in [(l - ten.range[0], 1.0), (ten.range[1] - l, -1.0)] {
                if dist >= ten.margin {
                    continue;
                }
                for (o, x) in row.iter_mut().zip(tj) {
                    *o = sgn * x;
                }
                let vel: f64 = row.iter().zip(&d.qvel).map(|(a, b)| a * b).sum();
                e.j.extend_from_slice(&row);
                push_row(e, EfcType::LimitTendon, t, dist, ten.margin);
                let (r, aref) = unilateral(
                    &ten.solref,
                    &ten.solimp,
                    dist,
                    ten.margin,
                    vel,
                    m.tendon_invweight0[t],
                    h,
                    refsafe,
                );
                e.r.push(r);
                e.aref.push(aref);
            }
        }
    }
    e.row_buf = row;
    // contacts
    let contacts = std::mem::take(&mut d.contacts);
    if !m.opt.disable.contact {
        let mut jac = std::mem::take(&mut e.jac_buf);
        jac.resize(6 * nv, 0.0);
        for (ci, c) in contacts.iter().enumerate() {
            e.mu.push(0.0);
            e.efc_adr.push(usize::MAX);
            if c.exclude {
                continue;
            }
            contact_rows(m, d, e, ci, c, &mut jac, h, refsafe);
        }
        e.jac_buf = jac;
    }
    d.contacts = contacts;
    let nefc = e.typ.len();
    e.nefc = nefc;
    debug_assert_eq!(e.j.len(), nefc * nv);
    e.d.extend(e.r.iter().map(|r| 1.0 / r));
    e.vel.resize(nefc, 0.0);
    for i in 0..nefc {
        e.vel[i] = dotv(&e.j[i * nv..(i + 1) * nv], &d.qvel);
    }
    e.force.resize(nefc, 0.0);
    e.state.resize(nefc, EfcState::Satisfied);
    // non-zero pattern per row, as indices and as contiguous runs
    for i in 0..nefc {
        e.nzadr.push(e.nz.len());
        e.spadr.push(e.sp.len());
        let mut run: Option<(usize, usize)> = None;
        for (k, x) in e.j[i * nv..(i + 1) * nv].iter().enumerate() {
            if *x != 0.0 {
                e.nz.push(k);
                run = match run {
                    Some((a, b)) if b == k => Some((a, k + 1)),
                    Some(r) => {
                        e.sp.push(r);
                        Some((k, k + 1))
                    }
                    None => Some((k, k + 1)),
                };
            }
        }
        if let Some(r) = run {
            e.sp.push(r);
        }
    }
    e.nzadr.push(e.nz.len());
    e.spadr.push(e.sp.len());
    // per contact with grouped rows (elliptic cones, velocity-level friction groups): the
    // union of its rows' patterns, for the Hessian blocks
    e.mark.clear();
    e.mark.resize(nv, false);
    for ci in 0..e.efc_adr.len() {
        e.unzadr.push(e.unz.len());
        let adr = e.efc_adr[ci];
        if adr == usize::MAX
            || !matches!(
                e.typ[adr],
                EfcType::ContactElliptic | EfcType::ContactNormal
            )
        {
            continue;
        }
        let mut end = adr + 1;
        while end < nefc && e.id[end] == ci && e.typ[end] != EfcType::ContactNormal {
            end += 1;
        }
        for &k in &e.nz[e.nzadr[adr]..e.nzadr[end]] {
            e.mark[k] = true;
        }
        for k in 0..nv {
            if e.mark[k] {
                e.unz.push(k);
                e.mark[k] = false;
            }
        }
    }
    e.unzadr.push(e.unz.len());
}

/// Dot product with four partial sums (vectorises; the summation order differs from a
/// sequential sum only in rounding).
#[inline]
fn dotv(a: &[f64], b: &[f64]) -> f64 {
    let n = a.len().min(b.len());
    let (a, b) = (&a[..n], &b[..n]);
    let mut acc = [0.0f64; 4];
    let (ac, bc) = (a.chunks_exact(4), b.chunks_exact(4));
    let (ar, br) = (ac.remainder(), bc.remainder());
    for (x, y) in ac.zip(bc) {
        for k in 0..4 {
            acc[k] += x[k] * y[k];
        }
    }
    let mut s = (acc[0] + acc[2]) + (acc[1] + acc[3]);
    for (x, y) in ar.iter().zip(br) {
        s += x * y;
    }
    s
}

/// `y += s · x` over equal-length slices.
#[inline]
fn axpy(y: &mut [f64], s: f64, x: &[f64]) {
    let n = y.len().min(x.len());
    let (y, x) = (&mut y[..n], &x[..n]);
    let mut yc = y.chunks_exact_mut(4);
    let mut xc = x.chunks_exact(4);
    for (a, b) in (&mut yc).zip(&mut xc) {
        for k in 0..4 {
            a[k] += s * b[k];
        }
    }
    for (a, b) in yc.into_remainder().iter_mut().zip(xc.remainder()) {
        *a += s * b;
    }
}

/// `(R, aref)` of a unilateral limit row.
#[expect(
    clippy::too_many_arguments,
    reason = "the scalar inputs of MuJoCo's per-row impedance"
)]
fn unilateral(
    solref: &[f64; 2],
    solimp: &[f64; 5],
    pos: f64,
    margin: f64,
    vel: f64,
    diag_a: f64,
    h: f64,
    refsafe: bool,
) -> (f64, f64) {
    let sr = clamp_ref(solref, h, refsafe, false);
    let si = clamp_imp(solimp);
    let (k, b) = kb(&sr, &si);
    let imp = impedance(&si, pos - margin);
    let r = ((1.0 - imp) * diag_a / imp).max(math::MINVAL);
    (r, -b * vel - k * imp * (pos - margin))
}

#[expect(clippy::too_many_arguments, reason = "row assembly of one contact")]
fn contact_rows(
    m: &Model,
    d: &Data,
    e: &mut Efc,
    ci: usize,
    c: &Contact,
    jac: &mut [f64],
    h: f64,
    refsafe: bool,
) {
    let nv = m.nv;
    let dim = c.dim;
    let (b1, b2) = (m.geoms[c.geom[0]].body, m.geoms[c.geom[1]].body);
    // relative point Jacobian (translation rows 0..3, rotation rows 3..6), world axes
    jac.fill(0.0);
    {
        let (jp, jr) = jac.split_at_mut(3 * nv);
        let want_rot = dim > 3;
        let pos: V3 = c.pos;
        crate::jac::add_point_jac(m, d, b2, &pos, 1.0, jp, want_rot.then_some(&mut *jr));
        crate::jac::add_point_jac(m, d, b1, &pos, -1.0, jp, want_rot.then_some(jr));
    }
    let f = &c.frame;
    let frow = |k: usize, rot: bool, out: &mut [f64]| {
        let base = if rot { 3 * nv } else { 0 };
        for i in 0..nv {
            out[i] = f[3 * k] * jac[base + i]
                + f[3 * k + 1] * jac[base + nv + i]
                + f[3 * k + 2] * jac[base + 2 * nv + i];
        }
    };
    // frame rows of the contact: normal, tangents, spin, rolls
    let mut fr = std::mem::take(&mut e.fr_buf);
    fr.resize(dim * nv, 0.0);
    for k in 0..dim {
        if k < 3 {
            frow(k, false, &mut fr[k * nv..(k + 1) * nv]);
        } else {
            frow(k - 3, true, &mut fr[k * nv..(k + 1) * nv]);
        }
    }
    // parameters
    let sr = clamp_ref(&c.solref, h, refsafe, false);
    let si = clamp_imp(&c.solimp);
    let (k0, b0) = kb(&sr, &si);
    let step = m.opt.contact_damping == ContactDamping::Step;
    // the depth the impedance and the spring see: MuJoCo's `dist − margin`; at velocity
    // level the surface is `dist = 0` (the margin is the speculative band)
    let x = if step {
        c.dist.min(0.0)
    } else {
        c.dist - c.includemargin
    };
    let imp = impedance(&si, x);
    let om = 1.0 - imp;
    let bw = &m.body_invweight0;
    // MuJoCo's diagApprox of the normal row (the friction rows' R follow from it)
    let tran = bw[b1][0] + bw[b2][0];
    let vn = dotv(&fr[..nv], &d.qvel);
    // aref of a row with velocity `v` carrying the normal: damping plus the gap term
    let gap_term = if step {
        if c.dist > 0.0 {
            -c.dist / (h * h)
        } else {
            -k0 * imp * c.dist
        }
    } else {
        -k0 * imp * x
    };
    let damp = |v: f64| if step { -v / h } else { -b0 * v };
    let aref_n = damp(vn) + gap_term;
    let start = e.typ.len();
    e.efc_adr[ci] = start;
    let pyramidal = m.opt.cone == Cone::Pyramidal;
    if dim == 1 {
        e.j.extend_from_slice(&fr[..nv]);
        push_row(e, EfcType::ContactFrictionless, ci, c.dist, c.includemargin);
        e.r.push((om * tran / imp).max(math::MINVAL));
        e.aref.push(aref_n);
        e.mu[ci] = 0.0;
        e.fr_buf = fr;
        return;
    }
    let impratio = m.opt.impratio;
    let fric = &c.friction;
    if step {
        // velocity level: a unilateral normal row and friction groups bounded by
        // `friction · f_n` (rows' R as MuJoCo's elliptic cone: R₁ = R₀/impratio scaled by
        // friction², so that a group's slip is isotropic in force/friction coordinates)
        let r0 = (om * tran / imp).max(math::MINVAL);
        let r1 = r0 / impratio.max(math::MINVAL);
        e.mu[ci] = fric[0];
        e.j.extend_from_slice(&fr[..dim * nv]);
        push_row(e, EfcType::ContactNormal, ci, c.dist, c.includemargin);
        e.r.push(r0);
        e.aref.push(aref_n);
        let base = e.typ.len();
        for k in 1..dim {
            push_row(e, EfcType::ContactFriction, ci, 0.0, 0.0);
            let fk = fric[k - 1];
            e.r.push(r1 * fric[0] * fric[0] / (fk * fk));
            let vel = dotv(&fr[k * nv..(k + 1) * nv], &d.qvel);
            e.aref.push(-vel / h);
            let row = base + k - 1;
            e.fr[row] = fk;
            // groups: tangents (1, 2), spin (3), rolls (4, 5); each pair is a disk (elliptic)
            // or the inscribed square of the disk (pyramidal, `friction_group`)
            let (g0, gn) = match k {
                1 | 2 => (base, (dim - 1).min(2)),
                3 => (row, 1),
                _ => (base + 3, 2),
            };
            e.grp[row] = (g0, gn);
        }
        e.fr_buf = fr;
        return;
    }
    if pyramidal {
        let da0 = tran + fric[0] * fric[0] * tran;
        let r0 = (om * da0 / imp).max(math::MINVAL);
        let mu = if impratio == 1.0 {
            fric[0]
        } else {
            let r1 = r0 / impratio.max(math::MINVAL);
            fric[0] * (r1 / r0).sqrt()
        };
        e.mu[ci] = mu;
        let rpy = 2.0 * mu * mu * r0;
        let mut row = std::mem::take(&mut e.row_buf);
        row.resize(nv, 0.0);
        for k in 1..dim {
            for s in [1.0, -1.0] {
                let muk = fric[k - 1];
                for i in 0..nv {
                    row[i] = fr[i] + s * muk * fr[k * nv + i];
                }
                let vel = dotv(&row, &d.qvel);
                e.j.extend_from_slice(&row);
                push_row(e, EfcType::ContactPyramidal, ci, c.dist, c.includemargin);
                e.r.push(rpy);
                e.aref.push(damp(vel) + gap_term);
            }
        }
        e.row_buf = row;
        e.fr_buf = fr;
        return;
    }
    // elliptic: normal row (K0, B0), friction rows (0, Bf) with scaled R
    let bf = {
        let raw = &c.solreffriction;
        let srf = if raw[0] != 0.0 || raw[1] != 0.0 {
            clamp_ref(raw, h, refsafe, true)
        } else {
            [0.0, 0.0]
        };
        if srf[0] != 0.0 || srf[1] != 0.0 {
            b_of(&srf, si[1])
        } else {
            b0
        }
    };
    let r0 = (om * tran / imp).max(math::MINVAL);
    let r1 = if impratio == 1.0 {
        r0
    } else {
        r0 / impratio.max(math::MINVAL)
    };
    e.mu[ci] = if r1 == r0 {
        fric[0]
    } else {
        fric[0] * (r1 / r0).sqrt()
    };
    e.j.extend_from_slice(&fr[..dim * nv]);
    push_row(e, EfcType::ContactElliptic, ci, c.dist, c.includemargin);
    e.r.push(r0);
    e.aref.push(aref_n);
    let num = (r1 * fric[0]) * fric[0];
    for k in 1..dim {
        push_row(e, EfcType::ContactElliptic, ci, 0.0, 0.0);
        let r = if k == 1 {
            r1
        } else {
            let fj = fric[k - 1];
            if fric[0] == 1.0 && fj == 1.0 {
                r1
            } else if k > 2 && fj == fric[k - 2] {
                *e.r.last().expect("previous row")
            } else {
                num / (fj * fj)
            }
        };
        e.r.push(r);
        let vel = dotv(&fr[k * nv..(k + 1) * nv], &d.qvel);
        e.aref.push(if step { -vel / h } else { -bf * vel });
    }
    e.fr_buf = fr;
}

/// A pair of velocity-level friction rows (tangents, or rolls) under the pyramidal cone: the
/// *inscribed* pyramid, `|f_a|/μ_a + |f_b|/μ_b ≤ F` (MuJoCo's pyramidal friction set; `μ` the
/// rows' `fr`, `F` the normal-force bound).
///
/// It never exceeds Coulomb's `|f_t| ≤ μ F`: it is exact along the contact frame's tangents
/// and falls to `1/√2` of it (−29.3 %) at 45° between them. It is a named approximation; the
/// default cone is elliptic (the disk, Coulomb-exact). In the scaled residuals
/// `t± = (μ_a y_a ± μ_b y_b)/√2` the cost is two independent Huber terms, each `½ κ t²` up to
/// `κ|t| = F/√2` and linear beyond (`κ = D_a/μ_a²`, the group's metric): the square
/// `|g±| ≤ F/√2` in `t` coordinates is the diamond above in force coordinates. Convex with its
/// minimum at `y = 0`, so the velocity-level argument (friction does no positive work) holds
/// as for the disk.
struct PyramidPair {
    kappa: f64,
    /// `F/√2`.
    half: f64,
    mu: [f64; 2],
    t: [f64; 2],
}

impl PyramidPair {
    fn new(dvec: &[f64], fr: &[f64], jar: &[f64], bound: f64, i: usize) -> PyramidPair {
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let mu = [fr[i], fr[i + 1]];
        let (ua, ub) = (mu[0] * jar[i], mu[1] * jar[i + 1]);
        PyramidPair {
            kappa: dvec[i] / (mu[0] * mu[0]),
            half: s * bound.max(0.0),
            mu,
            t: [s * (ua + ub), s * (ua - ub)],
        }
    }

    fn stuck(&self, k: usize) -> bool {
        self.kappa * self.t[k].abs() <= self.half
    }

    /// Cost and the forces on the two frame rows.
    fn eval(&self) -> (f64, f64, f64) {
        let mut cost = 0.0;
        let mut g = [0.0; 2];
        for k in 0..2 {
            let t = self.t[k];
            if self.stuck(k) {
                cost += 0.5 * self.kappa * t * t;
                g[k] = -self.kappa * t;
            } else {
                cost += self.half * t.abs() - 0.5 * self.half * self.half / self.kappa;
                g[k] = -self.half * t.signum();
            }
        }
        let s = std::f64::consts::FRAC_1_SQRT_2;
        (
            cost,
            s * self.mu[0] * (g[0] + g[1]),
            s * self.mu[1] * (g[0] - g[1]),
        )
    }

    /// `pᵀ ∂²s p` for the direction `(pa, pb)` in the rows' residuals.
    fn curvature(&self, pa: f64, pb: f64) -> f64 {
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let (qa, qb) = (self.mu[0] * pa, self.mu[1] * pb);
        let mut c = 0.0;
        for (k, q) in [s * (qa + qb), s * (qa - qb)].into_iter().enumerate() {
            if self.stuck(k) {
                c += self.kappa * q * q;
            }
        }
        c
    }

    /// The 2×2 jar-space Hessian block (in the 6×6 layout of [`add_block`]).
    fn hessian(&self) -> [[f64; 6]; 6] {
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let mut hc = [[0.0; 6]; 6];
        for (k, sg) in [1.0, -1.0].into_iter().enumerate() {
            if self.stuck(k) {
                let v = [s * self.mu[0], sg * s * self.mu[1]];
                for a in 0..2 {
                    for b in 0..2 {
                        hc[a][b] += self.kappa * v[a] * v[b];
                    }
                }
            }
        }
        hc
    }
}

/// Row costs and forces at `jar`; with `jp`, also the curvature `Σ jpᵀ ∂²s jp` along it.
/// Returns `(cost, curvature)` and fills `force` and `state`.
#[expect(
    clippy::too_many_arguments,
    reason = "the row parameters are separate slices of `Efc`, borrowed beside its mutable outputs"
)]
fn rows_eval(
    m: &Model,
    e_typ: &[EfcType],
    e_id: &[usize],
    dvec: &[f64],
    rvec: &[f64],
    floss: &[f64],
    mu: &[f64],
    fr: &[f64],
    grp: &[(usize, usize)],
    contacts: &[Contact],
    jar: &[f64],
    jp: Option<&[f64]>,
    force: &mut [f64],
    state: &mut [EfcState],
) -> (f64, f64) {
    let pyramid = m.opt.cone == Cone::Pyramidal;
    let n = jar.len();
    let (mut cost, mut curv) = (0.0, 0.0);
    let mut i = 0;
    while i < n {
        let x = jar[i];
        let dd = dvec[i];
        let p = jp.map_or(0.0, |v| v[i]);
        match e_typ[i] {
            EfcType::Equality => {
                force[i] = -dd * x;
                state[i] = EfcState::Quadratic;
                cost += 0.5 * dd * x * x;
                curv += dd * p * p;
            }
            EfcType::FrictionDof => {
                let fl = floss[i];
                let rf = rvec[i] * fl;
                if x <= -rf {
                    force[i] = fl;
                    state[i] = EfcState::LinearNeg;
                    cost += -0.5 * rf * fl - fl * x;
                } else if x >= rf {
                    force[i] = -fl;
                    state[i] = EfcState::LinearPos;
                    cost += -0.5 * rf * fl + fl * x;
                } else {
                    force[i] = -dd * x;
                    state[i] = EfcState::Quadratic;
                    cost += 0.5 * dd * x * x;
                    curv += dd * p * p;
                }
            }
            EfcType::ContactFriction if pyramid && grp[i].1 == 2 => {
                // inscribed pyramid of a pair (see `PyramidPair`): two Huber terms in
                // t± = (fr_a y_a ± fr_b y_b)/√2, each saturating at F/√2
                let pr = PyramidPair::new(dvec, fr, jar, floss[i], i);
                let (c, fa, fb) = pr.eval();
                cost += c;
                force[i] = fa;
                force[i + 1] = fb;
                // per component t₊ (row i), t₋ (row i + 1): stuck (quadratic) or sliding
                for k in 0..2 {
                    state[i + k] = if pr.stuck(k) {
                        EfcState::Quadratic
                    } else {
                        EfcState::Cone
                    };
                }
                if let Some(v) = jp {
                    curv += pr.curvature(v[i], v[i + 1]);
                }
                i += 2;
                continue;
            }
            EfcType::ContactFriction => {
                // a group of `gn` rows; force bound `fr_k · F` with `F = floss` (the normal
                // force estimate). With D_k = κ fr_k², the cost is a Huber function of
                // |w|, w_k = D_k y_k / fr_k: ½ Σ D_k y_k² for |w| ≤ F, else
                // (F|w| − F²/2)/κ.
                let gn = grp[i].1;
                let bound = floss[i].max(0.0);
                let mut w2 = 0.0;
                for k in i..i + gn {
                    let wk = dvec[k] * jar[k] / fr[k];
                    w2 += wk * wk;
                }
                let wn = w2.sqrt();
                if wn <= bound {
                    for k in i..i + gn {
                        force[k] = -dvec[k] * jar[k];
                        state[k] = EfcState::Quadratic;
                        cost += 0.5 * dvec[k] * jar[k] * jar[k];
                        if let Some(v) = jp {
                            curv += dvec[k] * v[k] * v[k];
                        }
                    }
                } else {
                    let kappa = dvec[i] / (fr[i] * fr[i]);
                    cost += (bound * wn - 0.5 * bound * bound) / kappa;
                    let (mut pp, mut wp) = (0.0, 0.0);
                    for k in i..i + gn {
                        let wk = dvec[k] * jar[k] / fr[k] / wn;
                        force[k] = -bound * fr[k] * wk;
                        state[k] = EfcState::Cone;
                        if let Some(v) = jp {
                            let pk = fr[k] * v[k];
                            pp += pk * pk;
                            wp += wk * pk;
                        }
                    }
                    if jp.is_some() {
                        curv += bound / wn * kappa * (pp - wp * wp);
                    }
                }
                i += gn;
                continue;
            }
            EfcType::LimitJoint
            | EfcType::LimitTendon
            | EfcType::ContactFrictionless
            | EfcType::ContactNormal
            | EfcType::ContactPyramidal => {
                if x >= 0.0 {
                    force[i] = 0.0;
                    state[i] = EfcState::Satisfied;
                } else {
                    force[i] = -dd * x;
                    state[i] = EfcState::Quadratic;
                    cost += 0.5 * dd * x * x;
                    curv += dd * p * p;
                }
            }
            EfcType::ContactElliptic => {
                let ci = e_id[i];
                let c = &contacts[ci];
                let dim = c.dim;
                let mu_c = mu[ci];
                let fr = &c.friction;
                let nn = x * mu_c;
                let mut u = [0.0; 5];
                for k in 1..dim {
                    u[k - 1] = jar[i + k] * fr[k - 1];
                }
                let t = u[..dim - 1].iter().map(|v| v * v).sum::<f64>().sqrt();
                let top = nn >= mu_c * t || (t <= 0.0 && nn >= 0.0);
                let bot = !top && (mu_c * nn + t <= 0.0 || (t <= 0.0 && nn < 0.0));
                if top {
                    for k in 0..dim {
                        force[i + k] = 0.0;
                        state[i + k] = EfcState::Satisfied;
                    }
                } else if bot {
                    for k in 0..dim {
                        let (xk, dk) = (jar[i + k], dvec[i + k]);
                        force[i + k] = -dk * xk;
                        state[i + k] = EfcState::Quadratic;
                        cost += 0.5 * dk * xk * xk;
                        if let Some(v) = jp {
                            curv += dk * v[i + k] * v[i + k];
                        }
                    }
                } else {
                    let dm = dvec[i] / (mu_c * mu_c * (1.0 + mu_c * mu_c));
                    let nmt = nn - mu_c * t;
                    cost += 0.5 * dm * nmt * nmt;
                    let fnrm = -dm * nmt * mu_c;
                    force[i] = fnrm;
                    for k in 1..dim {
                        force[i + k] = -fnrm * (u[k - 1] / t) * fr[k - 1];
                    }
                    for k in 0..dim {
                        state[i + k] = EfcState::Cone;
                    }
                    if let Some(v) = jp {
                        // u-space direction
                        let du0 = mu_c * v[i];
                        let mut dut = [0.0; 5];
                        let mut uh_du = 0.0;
                        let mut du2 = 0.0;
                        for k in 1..dim {
                            dut[k - 1] = fr[k - 1] * v[i + k];
                            uh_du += u[k - 1] / t * dut[k - 1];
                            du2 += dut[k - 1] * dut[k - 1];
                        }
                        let g = du0 - mu_c * uh_du;
                        let s = mu_c * mu_c - mu_c * nn / t;
                        curv += dm * (g * g + s * (du2 - uh_du * uh_du));
                    }
                }
                i += dim;
                continue;
            }
        }
        i += 1;
    }
    (cost, curv)
}

/// Dense lower Cholesky in place; false when not positive definite.
/// Dense Cholesky `A = L Lᵀ` in place; reads and writes the lower triangle only.
#[inline(never)]
fn cholesky(a: &mut [f64], n: usize) -> bool {
    for j in 0..n {
        let rowj = &mut a[j * n..(j + 1) * n];
        let s = rowj[j] - dotv(&rowj[..j], &rowj[..j]);
        if s <= 0.0 || !s.is_finite() {
            return false;
        }
        let l = s.sqrt();
        rowj[j] = l;
        let inv = 1.0 / l;
        let (upper, lower) = a.split_at_mut((j + 1) * n);
        let lj = &upper[j * n..j * n + j];
        for i in j + 1..n {
            let ri = &mut lower[(i - j - 1) * n..(i - j) * n];
            ri[j] = (ri[j] - dotv(&ri[..j], lj)) * inv;
        }
    }
    true
}

/// Solve `L Lᵀ x = b` in place (`L` from [`cholesky`]).
fn chol_solve(l: &[f64], n: usize, x: &mut [f64]) {
    for i in 0..n {
        let s = x[i] - dotv(&l[i * n..i * n + i], &x[..i]);
        x[i] = s / l[i * n + i];
    }
    for i in (0..n).rev() {
        let xi = x[i] / l[i * n + i];
        x[i] = xi;
        // x[k] -= L[i][k] x[i] for k < i: column-oriented back substitution
        for (xk, lk) in x[..i].iter_mut().zip(&l[i * n..i * n + i]) {
            *xk -= lk * xi;
        }
    }
}

/// `J_i · v` over the non-zero runs of row `i`.
#[inline]
fn row_dot(e_j: &[f64], sp: &[(usize, usize)], nv: usize, i: usize, v: &[f64]) -> f64 {
    let row = &e_j[i * nv..(i + 1) * nv];
    sp.iter().map(|&(a, b)| dotv(&row[a..b], &v[a..b])).sum()
}

/// Cost, forces and gradient at `e.a` (fills `jar`, `force`, `state`, `ma = M(a − a₀)`,
/// `grad = M(a − a₀) − Jᵀ f`).
#[inline(never)]
fn evaluate(m: &Model, d: &Data, e: &mut Efc) -> f64 {
    let nv = m.nv;
    let nefc = e.nefc;
    for i in 0..nefc {
        let sp = &e.sp[e.spadr[i]..e.spadr[i + 1]];
        e.jar[i] = row_dot(&e.j, sp, nv, i, &e.a) - e.aref[i];
    }
    let mut zero = true;
    for i in 0..nv {
        e.da[i] = e.a[i] - d.qacc_smooth[i];
        zero &= e.da[i] == 0.0;
    }
    if zero {
        e.ma.fill(0.0);
    } else {
        crate::smooth::mul_m(m, &d.qm, &e.da, &mut e.ma);
    }
    evaluate_rows(m, d, e)
}

/// [`evaluate`] given `jar`, `da` and `ma` at `e.a` (after an incremental update).
#[inline(never)]
fn evaluate_rows(m: &Model, d: &Data, e: &mut Efc) -> f64 {
    let nv = m.nv;
    let nefc = e.nefc;
    let gauss = 0.5 * dotv(&e.ma, &e.da);
    let (c, _) = rows_eval(
        m,
        &e.typ,
        &e.id,
        &e.d,
        &e.r,
        &e.frictionloss,
        &e.mu,
        &e.fr,
        &e.grp,
        &d.contacts,
        &e.jar,
        None,
        &mut e.force,
        &mut e.state,
    );
    e.grad.copy_from_slice(&e.ma);
    for i in 0..nefc {
        let f = e.force[i];
        if f != 0.0 {
            let row = &e.j[i * nv..(i + 1) * nv];
            for &(a, b) in &e.sp[e.spadr[i]..e.spadr[i + 1]] {
                axpy(&mut e.grad[a..b], -f, &row[a..b]);
            }
        }
    }
    gauss + c
}

/// `H += J_cᵀ H_c J_c` (lower triangle) for the `dim` consecutive rows from `i` (rows of one
/// contact) with the jar-space block `hc`, over the contact's union pattern.
fn add_block(e: &mut Efc, nv: usize, i: usize, dim: usize, hc: &[[f64; 6]; 6]) {
    let ci = e.id[i];
    let cols = &e.unz[e.unzadr[ci]..e.unzadr[ci + 1]];
    let jc = &e.j[i * nv..(i + dim) * nv];
    for a in 0..dim {
        for &col in cols {
            let mut t2 = 0.0;
            for b in 0..dim {
                t2 += hc[a][b] * jc[b * nv + col];
            }
            e.tmp[a * nv + col] = t2;
        }
    }
    for (ia, &r) in cols.iter().enumerate() {
        let hr = &mut e.h[r * nv..(r + 1) * nv];
        for &col in &cols[..=ia] {
            let mut t2 = 0.0;
            for a in 0..dim {
                t2 += jc[a * nv + r] * e.tmp[a * nv + col];
            }
            hr[col] += t2;
        }
    }
}

/// Hessian `M + Σ Jᵀ ∂²s J` at the current zones, factored into `e.h`.
#[inline(never)]
fn hessian(m: &Model, d: &Data, e: &mut Efc) -> bool {
    let nv = m.nv;
    let pyramid = m.opt.cone == Cone::Pyramidal;
    // curvature zones of the rows at the current states
    e.zone.resize(e.nefc, ZONE_NONE);
    let mut dep = false;
    let mut i = 0;
    while i < e.nefc {
        let (t, st) = (e.typ[i], e.state[i]);
        let n = match (t, st) {
            (EfcType::ContactElliptic, EfcState::Cone) => d.contacts[e.id[i]].dim,
            (EfcType::ContactFriction, _) if pyramid && e.grp[i].1 == 2 => 2,
            (EfcType::ContactFriction, _) => e.grp[i].1,
            _ => 1,
        };
        for k in i..i + n {
            e.zone[k] = match (t, e.state[k]) {
                (EfcType::ContactElliptic, EfcState::Cone) => ZONE_DEP,
                (EfcType::ContactFriction, EfcState::Cone) if !pyramid && n >= 2 => ZONE_DEP,
                (_, EfcState::Quadratic) => ZONE_QUAD,
                _ => ZONE_NONE,
            };
            dep |= e.zone[k] == ZONE_DEP;
        }
        i += n;
    }
    if e.h_valid && !dep && !e.h_dep && incremental(m, e, pyramid) {
        return true;
    }
    e.stats.factorizations += 1;
    e.h_updates = 0;
    e.h.copy_from_slice(&e.mdense);
    let mut i = 0;
    while i < e.nefc {
        match (e.typ[i], e.state[i]) {
            (EfcType::ContactElliptic, EfcState::Cone) => {
                let ci = e.id[i];
                let c = &d.contacts[ci];
                let dim = c.dim;
                let mu_c = e.mu[ci];
                let fr = &c.friction;
                let x = &e.jar[i..i + dim];
                let nn = x[0] * mu_c;
                let mut u = [0.0; 5];
                for k in 1..dim {
                    u[k - 1] = x[k] * fr[k - 1];
                }
                let t = u[..dim - 1].iter().map(|v| v * v).sum::<f64>().sqrt();
                let dm = e.d[i] / (mu_c * mu_c * (1.0 + mu_c * mu_c));
                let s = mu_c * mu_c - mu_c * nn / t;
                // H_c in jar space: Dm · P (g gᵀ + s (I − ûûᵀ)_t) P, P = diag(μ, fr)
                let mut g = [0.0; 6];
                let mut pd = [0.0; 6];
                let mut uh = [0.0; 6];
                g[0] = 1.0;
                pd[0] = mu_c;
                for k in 1..dim {
                    uh[k] = u[k - 1] / t;
                    g[k] = -mu_c * uh[k];
                    pd[k] = fr[k - 1];
                }
                let mut hc = [[0.0; 6]; 6];
                for a in 0..dim {
                    for b in 0..dim {
                        let mut v = g[a] * g[b];
                        if a > 0 && b > 0 {
                            v += s * (f64::from(u8::from(a == b)) - uh[a] * uh[b]);
                        }
                        hc[a][b] = dm * pd[a] * v * pd[b];
                    }
                }
                add_block(e, nv, i, dim, &hc);
                i += dim;
                continue;
            }
            (EfcType::ContactFriction, _) if pyramid && e.grp[i].1 == 2 => {
                let pr = PyramidPair::new(&e.d, &e.fr, &e.jar, e.frictionloss[i], i);
                let hc = pr.hessian();
                add_block(e, nv, i, 2, &hc);
                i += 2;
                continue;
            }
            (EfcType::ContactFriction, EfcState::Cone) => {
                // sliding friction group: (F/|w|)·κ·diag(fr)(I − ŵŵᵀ)diag(fr) in jar space
                // (zero for a single row: the cost is linear in |w| there)
                let gn = e.grp[i].1;
                if gn == 1 {
                    i += 1;
                    continue;
                }
                let kappa = e.d[i] / (e.fr[i] * e.fr[i]);
                let mut w = [0.0; 6];
                let mut wn = 0.0;
                for k in 0..gn {
                    w[k] = e.d[i + k] * e.jar[i + k] / e.fr[i + k];
                    wn += w[k] * w[k];
                }
                let wn = wn.sqrt();
                let sc = e.frictionloss[i].max(0.0) / wn * kappa;
                let mut hc = [[0.0; 6]; 6];
                for a in 0..gn {
                    for b in 0..gn {
                        let id = f64::from(u8::from(a == b));
                        hc[a][b] = sc * e.fr[i + a] * (id - w[a] * w[b] / (wn * wn)) * e.fr[i + b];
                    }
                }
                add_block(e, nv, i, gn, &hc);
                i += gn;
                continue;
            }
            (_, EfcState::Quadratic) => {
                // d·JᵢᵀJᵢ into the lower triangle as MuJoCo's dense `sqrMatTD` does: for each
                // non-zero column `c` of the row, one contiguous axpy over the row's span
                // `[first non-zero, c]`
                let row = &e.j[i * nv..(i + 1) * nv];
                let nzs = &e.nz[e.nzadr[i]..e.nzadr[i + 1]];
                if let Some(&lo) = nzs.first() {
                    let dd = e.d[i];
                    for &c in nzs {
                        let sc = dd * row[c];
                        axpy(&mut e.h[c * nv + lo..=c * nv + c], sc, &row[lo..=c]);
                    }
                }
            }
            _ => {}
        }
        i += 1;
    }
    let ok = cholesky(&mut e.h, nv);
    e.h_valid = ok;
    e.h_dep = dep;
    e.hzone.clone_from(&e.zone);
    ok
}

/// Bring the factor `h` (valid for the zones `hzone`) to the zones `zone` without rebuilding:
/// nothing when no row changed zone, else one rank-one update (row entering its quadratic
/// zone) or downdate (leaving it) per changed row, `v = √d·Jᵢ` (a pyramid pair's component:
/// `√κ·(μ_a J_a ± μ_b J_b)/√2`). Returns false (the caller rebuilds) when too many rows
/// changed, after many updates, or when a downdate loses positive definiteness.
fn incremental(m: &Model, e: &mut Efc, pyramid: bool) -> bool {
    let nv = m.nv;
    let changed = e.zone.iter().zip(&e.hzone).filter(|(a, b)| a != b).count();
    if changed == 0 {
        e.stats.reuses += 1;
        return true;
    }
    if changed > (nv / 4).max(2) || e.h_updates + changed > 2 * nv {
        return false;
    }
    let mut v = std::mem::take(&mut e.hv);
    v.resize(nv, 0.0);
    let mut ok = true;
    for i in 0..e.nefc {
        if e.zone[i] == e.hzone[i] {
            continue;
        }
        let first = if pyramid && e.typ[i] == EfcType::ContactFriction && e.grp[i].1 == 2 {
            pyramid_vector(e, nv, i, &mut v)
        } else {
            row_vector(e, nv, i, &mut v)
        };
        let sign = if e.zone[i] == ZONE_QUAD { 1.0 } else { -1.0 };
        ok = chol_update(&mut e.h, nv, &mut v, first, sign);
        if !ok {
            break;
        }
        e.stats.rank1 += 1;
        e.h_updates += 1;
    }
    e.hv = v;
    if ok {
        e.hzone.clone_from(&e.zone);
    } else {
        e.h_valid = false;
    }
    ok
}

/// `v = √d·Jᵢ` of a scalar row; returns its first non-zero column.
fn row_vector(e: &Efc, nv: usize, i: usize, v: &mut [f64]) -> usize {
    v.fill(0.0);
    let c = e.d[i].sqrt();
    let mut first = nv;
    for &k in &e.nz[e.nzadr[i]..e.nzadr[i + 1]] {
        v[k] = c * e.j[i * nv + k];
        first = first.min(k);
    }
    first
}

/// `v = √κ·(μ_a J_a ± μ_b J_b)/√2` of component `i − b` of the pyramid pair starting at `b`.
fn pyramid_vector(e: &Efc, nv: usize, i: usize, v: &mut [f64]) -> usize {
    v.fill(0.0);
    let b = e.grp[i].0;
    let s = std::f64::consts::FRAC_1_SQRT_2;
    let kappa = e.d[b] / (e.fr[b] * e.fr[b]);
    let sg = if i == b { 1.0 } else { -1.0 };
    let (ca, cb) = (
        kappa.sqrt() * s * e.fr[b],
        sg * kappa.sqrt() * s * e.fr[b + 1],
    );
    let mut first = nv;
    for (r, c) in [(b, ca), (b + 1, cb)] {
        for &k in &e.nz[e.nzadr[r]..e.nzadr[r + 1]] {
            v[k] += c * e.j[r * nv + k];
            first = first.min(k);
        }
    }
    first
}

/// Rank-one update (`sign` = 1: `L Lᵀ + v vᵀ`) or downdate (`sign` = −1: `L Lᵀ − v vᵀ`) of the
/// lower Cholesky factor in place (`v` is overwritten), from column `first` (the first
/// non-zero of `v`). False when a downdate would lose positive definiteness (relative pivot
/// below 1e-8); `l` is then unusable.
fn chol_update(l: &mut [f64], n: usize, v: &mut [f64], first: usize, sign: f64) -> bool {
    for k in first..n {
        let vk = v[k];
        if vk == 0.0 {
            continue;
        }
        let lkk = l[k * n + k];
        let r2 = lkk * lkk + sign * vk * vk;
        if r2.is_nan() || r2 <= 1e-16 * lkk * lkk || !r2.is_finite() {
            return false;
        }
        let r = r2.sqrt();
        let c = r / lkk;
        let s = vk / lkk;
        l[k * n + k] = r;
        for i in k + 1..n {
            let lik = (l[i * n + k] + sign * s * v[i]) / c;
            l[i * n + k] = lik;
            v[i] = c * v[i] - s * lik;
        }
    }
    true
}

/// Exact line search along `e.p` from `e.a`: returns the step length and the evaluations.
#[inline(never)]
fn line_search(m: &Model, d: &Data, e: &mut Efc, accurate: bool) -> (f64, usize) {
    let nv = m.nv;
    let nefc = e.nefc;
    crate::smooth::mul_m(m, &d.qm, &e.p, &mut e.mp);
    let pmp = dotv(&e.p, &e.mp);
    let pg = dotv(&e.p, &e.ma);
    for i in 0..nefc {
        let sp = &e.sp[e.spadr[i]..e.spadr[i + 1]];
        e.jp[i] = row_dot(&e.j, sp, nv, i, &e.p);
    }
    if let Some(alpha) = exact_line_search(m, e, pmp, pg) {
        return (alpha, 1);
    }
    let jar0 = &e.jar;
    let mut x = std::mem::take(&mut e.ls_x);
    let mut f = std::mem::take(&mut e.ls_f);
    let mut st = std::mem::take(&mut e.ls_st);
    x.resize(nefc, 0.0);
    f.resize(nefc, 0.0);
    st.resize(nefc, EfcState::Satisfied);
    let mut eval = |alpha: f64| -> (f64, f64) {
        for i in 0..nefc {
            x[i] = jar0[i] + alpha * e.jp[i];
        }
        let (_, curv) = rows_eval(
            m,
            &e.typ,
            &e.id,
            &e.d,
            &e.r,
            &e.frictionloss,
            &e.mu,
            &e.fr,
            &e.grp,
            &d.contacts,
            &x,
            Some(&e.jp),
            &mut f,
            &mut st,
        );
        let d1 = alpha * pmp + pg - dotv(&f, &e.jp);
        (d1, pmp + curv)
    };
    let (g0, h0) = eval(0.0);
    let mut n = 1;
    if g0 >= 0.0 {
        (e.ls_x, e.ls_f, e.ls_st) = (x, f, st);
        return (0.0, n);
    }
    let gtol = if accurate {
        4.0 * f64::EPSILON * g0.abs()
    } else {
        m.opt.ls_tolerance * g0.abs()
    };
    // MuJoCo's bracketed search: Newton steps from the bracket's endpoints (each endpoint's
    // step tried once), then an Illinois-damped secant on the slope, then bisection. The
    // cost is piecewise quadratic along the line, so a Newton step from an endpoint in the
    // minimiser's piece lands on it; near-kinks (stiff rows) are crossed by the secant.
    // Endpoints: (alpha, slope, curvature, Newton step tried).
    let mut lo = (0.0f64, g0, h0, false);
    let mut hi: Option<(f64, f64, f64, bool)> = None;
    let (mut w_lo, mut w_hi) = (1.0f64, 1.0f64);
    let mut last_side = 0i8;
    let newton_from = |p: (f64, f64, f64, bool)| {
        if p.2 > 0.0 {
            p.0 - p.1 / p.2
        } else {
            f64::NAN
        }
    };
    let mut alpha = newton_from(lo);
    if !alpha.is_finite() || alpha <= 0.0 {
        alpha = 1.0;
    }
    lo.3 = true;
    let iters = m.opt.ls_iterations.max(1);
    let mut best = 0.0;
    for _ in 0..iters {
        let (d1, d2) = eval(alpha);
        n += 1;
        if d1.abs() <= gtol {
            best = alpha;
            break;
        }
        if d1 < 0.0 {
            lo = (alpha, d1, d2, false);
            best = alpha;
            if last_side == -1 {
                w_hi *= 0.5;
            } else {
                w_hi = 1.0;
            }
            w_lo = 1.0;
            last_side = -1;
        } else {
            hi = Some((alpha, d1, d2, false));
            if last_side == 1 {
                w_lo *= 0.5;
            } else {
                w_lo = 1.0;
            }
            w_hi = 1.0;
            last_side = 1;
        }
        let Some(mut h) = hi else {
            // not bracketed yet: Newton from the far point, at least doubling
            let a = newton_from(lo);
            alpha = if a.is_finite() && a > 2.0 * lo.0 {
                a
            } else {
                2.0 * lo.0.max(1e-300)
            };
            lo.3 = true;
            continue;
        };
        let (a, b) = (lo.0, h.0);
        let mid = 0.5 * (a + b);
        if !(mid > a && mid < b) || b - a <= 1e-15 * b {
            break;
        }
        let inside = |c: f64| c > a && c < b;
        let cl = if lo.3 { f64::NAN } else { newton_from(lo) };
        let cr = if h.3 { f64::NAN } else { newton_from(h) };
        let (vl, vr) = (inside(cl), inside(cr));
        if vl && (!vr || -lo.1 <= h.1) {
            alpha = cl;
            lo.3 = true;
        } else if vr {
            alpha = cr;
            h.3 = true;
            hi = Some(h);
        } else {
            let (fl, fh) = (w_lo * lo.1, w_hi * h.1);
            let sec = a + (b - a) * (-fl) / (fh - fl);
            alpha = if inside(sec) { sec } else { mid };
        }
    }
    (e.ls_x, e.ls_f, e.ls_st) = (x, f, st);
    (best, n)
}

/// Exact line search when every row's cost is piecewise quadratic along the line (all row
/// kinds except elliptic cones and velocity-level friction disks): the slope
/// `φ'(α) = α pᵀMp + pᵀM(a − a₀) + Σᵢ jpᵢ sᵢ'(jarᵢ + α jpᵢ)` is then continuous, piecewise
/// linear and non-decreasing (each `sᵢ'` is a clamp, a one-sided ramp or linear), so its root is
/// found exactly by sorting the rows' breakpoints and sweeping them once. `None` when a row
/// kind is not piecewise quadratic, or no descent (`α = 0` is returned as `Some(0)`).
fn exact_line_search(m: &Model, e: &mut Efc, pmp: f64, pg: f64) -> Option<f64> {
    let pyramid = m.opt.cone == Cone::Pyramidal;
    let mut ev = std::mem::take(&mut e.ls_ev);
    ev.clear();
    let mut disks = std::mem::take(&mut e.ls_disk);
    disks.clear();
    let mut dev = std::mem::take(&mut e.ls_ev2);
    dev.clear();
    let (mut disk_a, mut disk_b) = (0.0, 0.0);
    // slope at α = 0⁺: A·α + B
    let (mut a, mut b) = (pmp, pg);
    // a clamp `g'(x) = clamp(k x, −L, L)` (Huber) or a ramp `k min(x, 0)` or linear `k x`,
    // with x = x0 + α p, contributing p·g'(x) to the slope
    let mut piece = |k: f64, lim: Option<f64>, ramp: bool, x0: f64, p: f64, idx: usize| {
        if p == 0.0 {
            // constant contribution: zero (p multiplies it)
            return;
        }
        if ramp {
            // active where x < 0 (rows_eval: x ≥ 0 is satisfied)
            let active0 = x0 < 0.0 || (x0 == 0.0 && p < 0.0);
            if active0 {
                a += k * p * p;
                b += k * p * x0;
            }
            let ab = -x0 / p;
            if ab > 0.0 {
                let sg = if active0 { -1.0 } else { 1.0 };
                ev.push((ab, idx, sg * k * p * p, sg * k * p * x0));
            }
            return;
        }
        let Some(l) = lim else {
            a += k * p * p;
            b += k * p * x0;
            return;
        };
        // clamp: quadratic for |k x| ≤ L (the half-width c = L/k), linear ±L beyond
        let c = l / k;
        let zone = |x: f64| -> i8 {
            if x < -c {
                -1
            } else if x > c {
                1
            } else {
                0
            }
        };
        let contrib = |z: i8| -> (f64, f64) {
            match z {
                0 => (k * p * p, k * p * x0),
                z => (0.0, f64::from(z) * l * p),
            }
        };
        // the zone just after α = 0 (at a boundary, the direction of motion decides)
        let z0 = match zone(x0) {
            0 if (x0 == c && p > 0.0) => 1,
            0 if (x0 == -c && p < 0.0) => -1,
            z => z,
        };
        let (ca, cb) = contrib(z0);
        a += ca;
        b += cb;
        // crossings of x = ±c ahead, in order along the line
        let mut z = z0;
        let mut cross = [(-c - x0) / p, (c - x0) / p];
        if cross[0] > cross[1] {
            cross.swap(0, 1);
        }
        for t in cross {
            if t > 0.0 {
                let nz = if p > 0.0 { z + 1 } else { z - 1 };
                if !(-1..=1).contains(&nz) {
                    continue;
                }
                let (oa, ob) = contrib(z);
                let (na, nb) = contrib(nz);
                ev.push((t, idx, na - oa, nb - ob));
                z = nz;
            }
        }
    };
    let mut i = 0;
    let mut ok = true;
    while i < e.nefc {
        let (x0, p) = (e.jar[i], e.jp[i]);
        let dd = e.d[i];
        match e.typ[i] {
            EfcType::Equality => piece(dd, None, false, x0, p, i),
            EfcType::FrictionDof => {
                let fl = e.frictionloss[i];
                piece(dd, Some(fl), false, x0, p, i);
            }
            EfcType::LimitJoint
            | EfcType::LimitTendon
            | EfcType::ContactFrictionless
            | EfcType::ContactNormal
            | EfcType::ContactPyramidal => piece(dd, None, true, x0, p, i),
            EfcType::ContactFriction if pyramid && e.grp[i].1 == 2 => {
                let st = std::f64::consts::FRAC_1_SQRT_2;
                let (ma, mb) = (e.fr[i], e.fr[i + 1]);
                let kappa = dd / (ma * ma);
                let half = st * e.frictionloss[i].max(0.0);
                let (ua0, ub0) = (ma * x0, mb * e.jar[i + 1]);
                let (uap, ubp) = (ma * p, mb * e.jp[i + 1]);
                piece(
                    kappa,
                    Some(half),
                    false,
                    st * (ua0 + ub0),
                    st * (uap + ubp),
                    i,
                );
                piece(
                    kappa,
                    Some(half),
                    false,
                    st * (ua0 - ub0),
                    st * (uap - ubp),
                    i + 1,
                );
                i += 2;
                continue;
            }
            EfcType::ContactFriction if e.grp[i].1 == 1 => {
                // |D x| ≤ fr·F: quadratic, else linear ±fr·F
                let bound = e.frictionloss[i].max(0.0) * e.fr[i];
                piece(dd, Some(bound), false, x0, p, i);
            }
            EfcType::ContactFriction if e.grp[i].1 == 2 => {
                // a friction disk: in w = D y/fr the cost is Huber(|w|)/κ with radius F,
                // w(α) = w₀ + α w_p; sticking (|w| ≤ F) its slope is (w·w_p)/κ, linear;
                // sliding it is (F/κ)(w·w_p)/|w|, handled by the segment solve below
                let kappa = dd / (e.fr[i] * e.fr[i]);
                let big_f = e.frictionloss[i].max(0.0);
                let w0 = [dd * x0 / e.fr[i], e.d[i + 1] * e.jar[i + 1] / e.fr[i + 1]];
                let wp = [dd * p / e.fr[i], e.d[i + 1] * e.jp[i + 1] / e.fr[i + 1]];
                let a2 = wp[0] * wp[0] + wp[1] * wp[1];
                let b2 = w0[0] * wp[0] + w0[1] * wp[1];
                let c2 = w0[0] * w0[0] + w0[1] * w0[1] - big_f * big_f;
                if a2 > 0.0 && big_f > 0.0 {
                    let (la, lb) = (a2 / kappa, b2 / kappa);
                    let disc = b2 * b2 - a2 * c2;
                    let (r1, r2) = if disc > 0.0 {
                        let sq = disc.sqrt();
                        ((-b2 - sq) / a2, (-b2 + sq) / a2)
                    } else {
                        (f64::INFINITY, f64::NEG_INFINITY)
                    };
                    let stick0 = c2 < 0.0 || (c2 == 0.0 && b2 <= 0.0);
                    let id = disks.len();
                    disks.push((w0, wp, big_f / kappa, !stick0));
                    if stick0 {
                        disk_a += la;
                        disk_b += lb;
                        if r2 > 0.0 && r2.is_finite() {
                            dev.push((r2, DISK_EVENT | id, -la, -lb));
                        }
                    } else if r1 > 0.0 && r1.is_finite() {
                        dev.push((r1, DISK_EVENT | id, la, lb));
                        dev.push((r2, DISK_EVENT | id, -la, -lb));
                    }
                }
                i += 2;
                continue;
            }
            _ => {
                ok = false;
                break;
            }
        }
        i += 1;
    }
    a += disk_a;
    b += disk_b;
    ev.extend_from_slice(&dev);
    e.ls_ev2 = dev;
    if !ok {
        e.ls_ev = ev;
        e.ls_disk = disks;
        return None;
    }
    if !disks.is_empty() {
        let r = sweep_with_disks(&mut ev, &mut disks, a, b);
        e.ls_ev = ev;
        e.ls_disk = disks;
        return Some(r.max(0.0));
    }
    let result = if b >= 0.0 {
        0.0
    } else {
        // sweep the breakpoints in order (the next one selected by a scan, ties by row: the
        // root usually lies within the first few, so no full sort)
        let mut lo = 0.0;
        loop {
            let next = ev
                .iter()
                .enumerate()
                .min_by(|(_, x), (_, y)| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)))
                .map(|(k, x)| (k, *x));
            let r = if a > 0.0 { -b / a } else { f64::INFINITY };
            match next {
                Some((k, (t, _, da, db))) if !(r <= t && r >= lo) => {
                    a += da;
                    b += db;
                    lo = t;
                    ev.swap_remove(k);
                }
                _ => break if r.is_finite() { r } else { 0.0 },
            }
        }
    };
    e.ls_ev = ev;
    e.ls_disk = disks;
    Some(result.max(0.0))
}

/// Event tag of a friction disk's stick/slide transition (row events carry the row index).
const DISK_EVENT: usize = 1 << 48;

/// A friction disk along the line: `(w₀, w_p, F/κ, sliding)`.
type LsDisk = ([f64; 2], [f64; 2], f64, bool);

/// Slope `Aα + B + Σ_{sliding disks} (F/κ)(w·w_p)/|w|` at `α`, and its derivative.
fn disk_slope(disks: &[LsDisk], a: f64, b: f64, alpha: f64) -> (f64, f64) {
    let (mut s, mut ds) = (a * alpha + b, a);
    for &(w0, wp, c, sliding) in disks {
        if !sliding {
            continue;
        }
        let w = [w0[0] + alpha * wp[0], w0[1] + alpha * wp[1]];
        let n2 = w[0] * w[0] + w[1] * w[1];
        if n2 <= 0.0 {
            continue;
        }
        let n = n2.sqrt();
        let wwp = w[0] * wp[0] + w[1] * wp[1];
        let pp = wp[0] * wp[0] + wp[1] * wp[1];
        s += c * wwp / n;
        ds += c * (pp - wwp * wwp / n2) / n;
    }
    (s, ds)
}

/// Root of the line-search slope with friction disks: the breakpoints are swept in order (row
/// events change `A`, `B`; disk events also toggle the disk between its linear sticking slope
/// and its sliding slope), evaluating the slope at each, until it turns non-negative; inside
/// that segment the slope is smooth and non-decreasing and its root is found by Newton steps
/// safeguarded by bisection.
fn sweep_with_disks(
    ev: &mut Vec<(f64, usize, f64, f64)>,
    disks: &mut [LsDisk],
    mut a: f64,
    mut b: f64,
) -> f64 {
    if disk_slope(disks, a, b, 0.0).0 >= 0.0 {
        return 0.0;
    }
    let mut lo = 0.0;
    let hi = loop {
        let next = ev
            .iter()
            .enumerate()
            .min_by(|(_, x), (_, y)| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)))
            .map(|(k, x)| (k, *x));
        let Some((k, (t, idx, da, db))) = next else {
            break f64::INFINITY;
        };
        if disk_slope(disks, a, b, t).0 >= 0.0 {
            break t;
        }
        a += da;
        b += db;
        if idx & DISK_EVENT != 0 {
            let dsk = &mut disks[idx & !DISK_EVENT];
            dsk.3 = !dsk.3;
        }
        lo = t;
        ev.swap_remove(k);
    };
    // safeguarded Newton in [lo, hi] (hi may be unbounded: Newton steps from lo bound it)
    let (mut l, mut h) = (lo, hi);
    let mut x = lo;
    let (s0, _) = disk_slope(disks, a, b, lo);
    for _ in 0..64 {
        let (s, ds) = disk_slope(disks, a, b, x);
        if s.abs() <= 1e-15 * s0.abs() {
            return x;
        }
        if s < 0.0 {
            l = x;
        } else {
            h = x;
        }
        let mut nx = if ds > 0.0 { x - s / ds } else { f64::NAN };
        if !(nx > l && nx < h) {
            nx = if h.is_finite() {
                0.5 * (l + h)
            } else {
                2.0 * x.max(1e-300)
            };
        }
        if h.is_finite() && h - l <= 1e-15 * h {
            return 0.5 * (l + h);
        }
        x = nx;
    }
    x
}

/// Newton's method on the primal cost. `resume`: a re-solve of the same rows with changed
/// friction bounds (the fixed point), started from the last solution with the dense `M`
/// already built.
fn newton(m: &Model, d: &mut Data, e: &mut Efc, resume: bool) {
    let nv = m.nv;
    let nefc = e.nefc;
    if nefc == 0 {
        d.qfrc_constraint.fill(0.0);
        d.qacc.copy_from_slice(&d.qacc_smooth);
        return;
    }
    for v in [
        &mut e.a,
        &mut e.da,
        &mut e.ma,
        &mut e.mp,
        &mut e.grad,
        &mut e.p,
    ] {
        v.resize(nv, 0.0);
    }
    e.jar.resize(nefc, 0.0);
    e.jp.resize(nefc, 0.0);
    e.tmp.resize((6 * nv).max(nefc), 0.0);
    if !resume {
        e.mdense.resize(nv * nv, 0.0);
        e.h.resize(nv * nv, 0.0);
        e.mdense.fill(0.0);
        for i in 0..nv {
            let adr = m.m_rowadr[i];
            for k in 0..m.m_rownnz[i] {
                let j = m.m_colind[adr + k];
                e.mdense[i * nv + j] = d.qm[adr + k];
                e.mdense[j * nv + i] = d.qm[adr + k];
            }
        }
    }
    let accurate = m.opt.tolerance <= 0.0;
    let scale = 1.0 / (m.meaninertia * (nv.max(1) as f64));
    // initial point: warm start or a₀, whichever has the lower cost; a re-solve continues
    // from the last solution (`e.a`, `jar`, `da`, `ma` still hold it)
    let mut cost;
    if resume {
        cost = evaluate_rows(m, d, e);
    } else {
        e.a.copy_from_slice(&d.qacc_smooth);
        cost = evaluate(m, d, e);
        e.stats.warm = false;
    }
    if !resume && d.warm_valid && d.qacc_warmstart.iter().all(|x| x.is_finite()) {
        e.a.copy_from_slice(&d.qacc_warmstart);
        let cw = evaluate(m, d, e);
        if cw < cost {
            cost = cw;
            e.stats.warm = true;
        } else {
            e.a.copy_from_slice(&d.qacc_smooth);
            cost = evaluate(m, d, e);
        }
    }
    e.stats.cost0 = cost;
    let tol = m.opt.tolerance.max(0.0);
    let mut it = 0;
    while it < m.opt.iterations {
        if !hessian(m, d, e) {
            break;
        }
        for i in 0..nv {
            e.p[i] = -e.grad[i];
        }
        let mut p = std::mem::take(&mut e.p);
        chol_solve(&e.h, nv, &mut p);
        e.p = p;
        // MuJoCo's Newton-decrement test, ½·scale·gᵀH⁻¹g < tol (before the first step only
        // together with the gradient test); never fires in the accuracy mode (tol = 0)
        let decrement = (-0.5 * scale * dotv(&e.grad, &e.p)).max(0.0);
        let grad_small = scale * dotv(&e.grad, &e.grad).sqrt() < tol;
        if decrement < tol && (it > 0 || grad_small) {
            break;
        }
        let (alpha, n) = line_search(m, d, e, accurate);
        e.stats.ls_evals += n;
        it += 1;
        if alpha == 0.0 {
            break;
        }
        // incremental update along the search direction (as MuJoCo does): a, a − a₀, M(a − a₀)
        // and J a − aref move linearly; a full re-evaluation every 8 iterations bounds drift
        for i in 0..nv {
            e.a[i] += alpha * e.p[i];
        }
        let c = if it % 8 == 0 {
            evaluate(m, d, e)
        } else {
            for i in 0..nv {
                e.da[i] += alpha * e.p[i];
                e.ma[i] += alpha * e.mp[i];
            }
            for i in 0..nefc {
                e.jar[i] += alpha * e.jp[i];
            }
            evaluate_rows(m, d, e)
        };
        let improvement = scale * (cost - c);
        let gradient = scale * dotv(&e.grad, &e.grad).sqrt();
        cost = c;
        e.stats.improvement = improvement;
        e.stats.gradient = gradient;
        if improvement <= tol || gradient <= tol {
            break;
        }
    }
    e.stats.iterations += it;
    e.stats.cost = cost;
    finish(m, d, e);
}

/// Copy the solution out: `qacc`, `qfrc_constraint = Jᵀf`, the warm start.
fn finish(m: &Model, d: &mut Data, e: &mut Efc) {
    let nv = m.nv;
    let nefc = e.nefc;
    d.qacc.copy_from_slice(&e.a);
    d.qfrc_constraint.fill(0.0);
    for i in 0..nefc {
        let f = e.force[i];
        if f != 0.0 {
            let row = &e.j[i * nv..(i + 1) * nv];
            for &(a, b) in &e.sp[e.spadr[i]..e.spadr[i + 1]] {
                axpy(&mut d.qfrc_constraint[a..b], f, &row[a..b]);
            }
        }
    }
    d.qacc_warmstart.copy_from_slice(&e.a);
    d.warm_valid = true;
}

/// Velocity-level friction bounds `F ← f_n(jar)` from the normal rows' residuals (the normal
/// force `−D_n min(y_n, 0)` does not depend on the bounds); true when a bound changed.
fn set_bounds_from_jar(e: &mut Efc) -> bool {
    let mut changed = false;
    let mut i = 0;
    while i < e.nefc {
        if e.typ[i] == EfcType::ContactNormal {
            let x = e.jar[i];
            let f = if x < 0.0 { -e.d[i] * x } else { 0.0 };
            let mut k = i + 1;
            while k < e.nefc && e.typ[k] == EfcType::ContactFriction && e.id[k] == e.id[i] {
                if e.frictionloss[k] != f {
                    e.frictionloss[k] = f;
                    changed = true;
                }
                k += 1;
            }
            i = k;
        } else {
            i += 1;
        }
    }
    changed
}

/// Semismooth Newton on the friction-bound fixed point, after the first (fixed-bound) solve.
///
/// With the bounds following the normal forces, `F(a) = f_n(a)`, the fixed point is the root of
/// `G(a) = ∇ₐℓ(a; F(a)) = M(a − a₀) − Jᵀ f(y(a), F(a))`, a piecewise smooth function. Its
/// generalised Jacobian is `H + U Vᵀ` (see [`coupled_direction`]); the Newton direction solves
/// `(H + UVᵀ) p = −G` (Cholesky of `H` and Woodbury), so `p` descends the merit `½|G|²`
/// wherever `G` is differentiable (`d/dα ½|G(a + αp)|² = Gᵀ(H + UVᵀ)p = −|G|²`). Armijo
/// backtracking on that merit from `α = 1` (ratio ½, at most [`SEMISMOOTH_BACKTRACKS`]
/// halvings); full steps give the local quadratic rate. Returns true at `|G| ≤ tolerance`
/// (scaled as Newton's gradient test) with the bounds equal to the normal forces: the same
/// point the nested fixed point converges to, a converged convex solve for its own bounds. On
/// failure (no merit decrease, iteration cap, or the accuracy mode with `tolerance = 0`, where
/// the nested scheme's own relative test decides) the iterate is left as is and false returned;
/// the nested fixed point then finishes from it.
fn semismooth(m: &Model, d: &mut Data, e: &mut Efc) -> bool {
    let nv = m.nv;
    let nefc = e.nefc;
    let tol = m.opt.tolerance;
    if tol <= 0.0 || nefc == 0 {
        return false;
    }
    let scale = 1.0 / (m.meaninertia * (nv.max(1) as f64));
    if set_bounds_from_jar(e) {
        evaluate_rows(m, d, e);
    }
    let mut g2 = dotv(&e.grad, &e.grad);
    let mut sv = std::mem::take(&mut e.ls_x);
    let mut ok = false;
    for _ in 0..SEMISMOOTH_ITERATIONS {
        if scale * g2.sqrt() <= tol {
            ok = true;
            break;
        }
        if !hessian(m, d, e) {
            break;
        }
        for i in 0..nv {
            e.p[i] = -e.grad[i];
        }
        let mut p = std::mem::take(&mut e.p);
        chol_solve(&e.h, nv, &mut p);
        e.p = p;
        coupled_direction(m, e);
        crate::smooth::mul_m(m, &d.qm, &e.p, &mut e.mp);
        for i in 0..nefc {
            let sp = &e.sp[e.spadr[i]..e.spadr[i + 1]];
            e.jp[i] = row_dot(&e.j, sp, nv, i, &e.p);
        }
        // the iterate: a, da, ma move with p; jar and the bounds are restored from `sv`
        sv.clear();
        sv.extend_from_slice(&e.jar);
        sv.extend_from_slice(&e.frictionloss);
        let mut alpha = 1.0;
        let mut taken = 0.0;
        let mut accepted = false;
        for _ in 0..=SEMISMOOTH_BACKTRACKS {
            let step = alpha - taken;
            for i in 0..nv {
                e.a[i] += step * e.p[i];
                e.da[i] += step * e.p[i];
                e.ma[i] += step * e.mp[i];
            }
            for i in 0..nefc {
                e.jar[i] = sv[i] + alpha * e.jp[i];
            }
            taken = alpha;
            set_bounds_from_jar(e);
            e.stats.cost = evaluate_rows(m, d, e);
            e.stats.ls_evals += 1;
            let g2n = dotv(&e.grad, &e.grad);
            if g2n.is_finite() && g2n <= (1.0 - 1e-4 * alpha) * g2 {
                g2 = g2n;
                accepted = true;
                break;
            }
            alpha *= 0.5;
        }
        if !accepted {
            // undo the last trial: back to the iterate
            for i in 0..nv {
                e.a[i] -= taken * e.p[i];
                e.da[i] -= taken * e.p[i];
                e.ma[i] -= taken * e.mp[i];
            }
            e.jar.copy_from_slice(&sv[..nefc]);
            e.frictionloss.copy_from_slice(&sv[nefc..2 * nefc]);
            evaluate_rows(m, d, e);
            break;
        }
        e.stats.iterations += 1;
    }
    e.ls_x = sv;
    e.stats.gradient = scale * g2.sqrt();
    finish(m, d, e);
    ok
}

/// Most semismooth Newton iterations, and backtracking halvings per iteration.
const SEMISMOOTH_ITERATIONS: usize = 20;
const SEMISMOOTH_BACKTRACKS: usize = 3;

/// The coupled Newton direction. With the bounds following the normal forces, `F_c(a) =
/// −D_n (J_n a − aref_n)` while the normal row is active, and the gradient
/// `G(a) = M(a − a₀) − Jᵀ f(y(a), F(a))` has the Jacobian `H + Σ_c U_c V_cᵀ`: `H` the Hessian
/// at fixed bounds, `U_c = D_n J_Rᵀ ∂f_R/∂F` over the contact's friction rows `R` (non-zero
/// only for sliding parts, whose force is proportional to `F`), `V_c = J_nᵀ`. The direction
/// `p = −(H + UVᵀ)⁻¹ G` comes from `e.p = −H⁻¹G` by Woodbury,
/// `p ← p − H⁻¹U (I + VᵀH⁻¹U)⁻¹ Vᵀ p` (false, `e.p` unchanged, when the small system is
/// singular).
fn coupled_direction(m: &Model, e: &mut Efc) -> bool {
    let mut taken = false;
    let nv = m.nv;
    let pyramid = m.opt.cone == Cone::Pyramidal;
    let mut rows = std::mem::take(&mut e.cp_rows);
    let mut u = std::mem::take(&mut e.cp_u);
    rows.clear();
    u.clear();
    let mut q = [0.0f64; 6];
    let mut i = 0;
    while i < e.nefc {
        if e.typ[i] != EfcType::ContactNormal {
            i += 1;
            continue;
        }
        let n = i;
        let mut end = i + 1;
        while end < e.nefc && e.typ[end] == EfcType::ContactFriction && e.id[end] == e.id[n] {
            end += 1;
        }
        i = end;
        let big_f = e.frictionloss.get(n + 1).copied().unwrap_or(0.0);
        if end == n + 1 || e.force[n] <= 0.0 || big_f <= 0.0 || rows.len() >= COUPLED_MAX {
            continue;
        }
        // ∂f/∂F of the friction rows n+1..end
        let mut any = false;
        let mut r = n + 1;
        while r < end {
            let (g0, gn) = e.grp[r];
            debug_assert_eq!(g0, r);
            if pyramid && gn == 2 {
                let pr = PyramidPair::new(&e.d, &e.fr, &e.jar, big_f, r);
                let s = std::f64::consts::FRAC_1_SQRT_2;
                let mut dg = [0.0; 2];
                for k in 0..2 {
                    if !pr.stuck(k) {
                        dg[k] = -pr.t[k].signum() * s;
                    }
                }
                q[r - n] = s * pr.mu[0] * (dg[0] + dg[1]);
                q[r - n + 1] = s * pr.mu[1] * (dg[0] - dg[1]);
                any |= dg != [0.0; 2];
            } else {
                let mut w2 = 0.0;
                for k in r..r + gn {
                    let wk = e.d[k] * e.jar[k] / e.fr[k];
                    w2 += wk * wk;
                }
                let wn = w2.sqrt();
                for k in r..r + gn {
                    q[k - n] = 0.0;
                }
                if wn > big_f && wn > 0.0 {
                    for k in r..r + gn {
                        q[k - n] = -e.fr[k] * (e.d[k] * e.jar[k] / e.fr[k]) / wn;
                    }
                    any = true;
                }
            }
            r += gn;
        }
        if !any {
            continue;
        }
        let base = u.len();
        u.resize(base + nv, 0.0);
        let dn = e.d[n];
        for r in n + 1..end {
            let c = dn * q[r - n];
            if c != 0.0 {
                let row = &e.j[r * nv..(r + 1) * nv];
                for &(a, b) in &e.sp[e.spadr[r]..e.spadr[r + 1]] {
                    axpy(&mut u[base + a..base + b], c, &row[a..b]);
                }
            }
        }
        rows.push(n);
    }
    let k = rows.len();
    if k > 0 {
        // Z = H⁻¹U; S = I + VᵀZ; w = S⁻¹ Vᵀp; p ← p − Z w
        let mut z = std::mem::take(&mut e.cp_z);
        z.clear();
        z.extend_from_slice(&u);
        for c in 0..k {
            chol_solve(&e.h, nv, &mut z[c * nv..(c + 1) * nv]);
        }
        let mut sm = std::mem::take(&mut e.cp_s);
        let mut w = std::mem::take(&mut e.cp_w);
        sm.clear();
        sm.resize(k * k, 0.0);
        w.clear();
        w.resize(k, 0.0);
        for (a, &na) in rows.iter().enumerate() {
            let sp = &e.sp[e.spadr[na]..e.spadr[na + 1]];
            for b in 0..k {
                sm[a * k + b] = f64::from(u8::from(a == b))
                    + row_dot(&e.j, sp, nv, na, &z[b * nv..(b + 1) * nv]);
            }
            w[a] = row_dot(&e.j, sp, nv, na, &e.p);
        }
        if lu_solve(&mut sm, &mut w, k) {
            let mut pn = std::mem::take(&mut e.tmp);
            pn[..nv].copy_from_slice(&e.p);
            for (c, &wc) in w.iter().enumerate() {
                axpy(&mut pn[..nv], -wc, &z[c * nv..(c + 1) * nv]);
            }
            // the exact generalised Newton direction descends ½|G|² whatever the sign of pᵀG
            if pn[..nv].iter().all(|x| x.is_finite()) {
                e.p.copy_from_slice(&pn[..nv]);
                taken = true;
            }
            e.tmp = pn;
        }
        (e.cp_z, e.cp_s, e.cp_w) = (z, sm, w);
    }
    (e.cp_rows, e.cp_u) = (rows, u);
    taken
}

/// Most contacts coupled in one Newton direction (beyond: their coupling is left out).
const COUPLED_MAX: usize = 64;

/// Solve the `k × k` system `a x = b` in place (Gaussian elimination, partial pivoting); false
/// when singular.
fn lu_solve(a: &mut [f64], b: &mut [f64], k: usize) -> bool {
    for c in 0..k {
        let mut p = c;
        for r in c + 1..k {
            if a[r * k + c].abs() > a[p * k + c].abs() {
                p = r;
            }
        }
        let piv = a[p * k + c].abs();
        if piv.is_nan() || piv <= 1e-300 {
            return false;
        }
        if p != c {
            for q in 0..k {
                a.swap(c * k + q, p * k + q);
            }
            b.swap(c, p);
        }
        for r in c + 1..k {
            let f = a[r * k + c] / a[c * k + c];
            if f != 0.0 {
                for q in c..k {
                    a[r * k + q] -= f * a[c * k + q];
                }
                b[r] -= f * b[c];
            }
        }
    }
    for c in (0..k).rev() {
        let mut v = b[c];
        for q in c + 1..k {
            v -= a[c * k + q] * b[q];
        }
        b[c] = v / a[c * k + c];
        if !b[c].is_finite() {
            return false;
        }
    }
    true
}

/// Force of contact `ci` of [`Data::contacts`] in its frame, `[normal, tangent 1, tangent 2,
/// spin, roll 1, roll 2]` (MuJoCo `mj_contactForce`); zero for an excluded contact.
pub fn contact_force(m: &Model, d: &Data, ci: usize) -> [f64; 6] {
    let e = &d.efc;
    let mut out = [0.0; 6];
    let Some(&adr) = e.efc_adr.get(ci) else {
        return out;
    };
    if adr == usize::MAX {
        return out;
    }
    let c = &d.contacts[ci];
    match e.typ[adr] {
        EfcType::ContactFrictionless => out[0] = e.force[adr],
        EfcType::ContactElliptic | EfcType::ContactNormal => {
            out[..c.dim].copy_from_slice(&e.force[adr..adr + c.dim]);
        }
        EfcType::ContactPyramidal => {
            for k in 0..2 * (c.dim - 1) {
                out[0] += e.force[adr + k];
            }
            for j in 0..c.dim - 1 {
                out[j + 1] = c.friction[j] * (e.force[adr + 2 * j] - e.force[adr + 2 * j + 1]);
            }
        }
        _ => {}
    }
    let _ = m;
    out
}

/// MuJoCo's impedance `d(x)` for a `solimp` (clamped as the solve clamps it) at `x = pos −
/// margin`, for tests that predict the compliance of a contact or limit.
pub fn impedance_at(solimp: &[f64; 5], x: f64) -> f64 {
    impedance(&clamp_imp(solimp), x)
}

/// `(K, B)` of the reference acceleration for `solref`/`solimp` at timestep `h` (refsafe
/// clamping applied), for the same purpose.
pub fn stiffness_damping(solref: &[f64; 2], solimp: &[f64; 5], h: f64) -> (f64, f64) {
    kb(&clamp_ref(solref, h, true, false), &clamp_imp(solimp))
}
