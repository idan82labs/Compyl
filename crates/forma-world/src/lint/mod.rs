//! Motion lint: a deterministic critic that reports, in numbers, what is physically wrong
//! with a character clip or a prop trajectory (`docs/world/research/R3_character_motion.md`
//! §4 metrics M1–M15, §5 centroidal inverse dynamics).
//!
//! The lint judges any clip from first principles. It never needs the planner: contacts come
//! from the clip when annotated and are auto-labelled from geometry otherwise; masses come
//! from the skeleton; gravity always comes from [`WorldRules::gravity`](crate::types::WorldRules).
//!
//! Entry points: [`lint_clip`], [`lint_props`], [`score`], [`format_report`],
//! [`summary_values`].

pub mod angles;
pub mod contacts;
pub mod describe;
pub mod dynamics;
pub mod import;
pub mod kin;
mod m01_skate;
mod m02_penetration;
mod m03_float;
mod m04_ballistic;
mod m05_zmp;
mod m06_friction;
mod m07_residual;
mod m08_grf;
mod m09_joints;
mod m10_torque;
mod m11_pops;
mod m13_task;
mod m14_scale;
mod m15_props;
pub mod nnls;
pub mod poly;
mod report;
pub mod scene;

pub use m10_torque::M10Options;
pub use report::{format_report, report_json, score, summary_values, Header, SummaryValues};

use crate::math::{up_of, Pose, V3};
use crate::skeleton::{Character, MotionClip, Role};
use crate::types::{Finding, Provenance, Report, Severity, Trajectory, World};

/// Whether the clip is treated as planned (exact interpolation, central differences) or as
/// imported (zero-lag low-pass before differencing, `ImportedProfile`, plus the imported
/// estimators and measurement allowances; see `docs/world/lint_changelog.md`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum SourceMode {
    /// Imported when the clip has neither contact spans nor phases, planned otherwise.
    #[default]
    Auto,
    Planned,
    Imported,
}

/// Every numeric threshold the lint uses. Defaults follow R3 §4 unless marked "ours".
#[derive(Clone, Debug)]
pub struct Thresholds {
    /// Internal resampling rate, Hz. R3 §4: "Metrics are evaluated on the 120 Hz internal
    /// trajectory".
    pub internal_hz: f64,
    /// Auto-label: a point is in contact when its height above the nearest surface is at
    /// most this (m). R3 §4 conventions, after CLoSD: 5 mm.
    pub contact_height: f64,
    /// Auto-label: and its tangential speed is at most this (m/s). R3 §4 conventions [P].
    pub contact_speed: f64,
    /// Auto-label hysteresis: an established contact persists up to this height (m). Ours.
    pub contact_exit_height: f64,
    /// Auto-label hysteresis: an established contact persists up to this speed (m/s). Ours.
    pub contact_exit_speed: f64,
    /// Auto-label: contact runs shorter than this many frames are dropped. Ours.
    pub contact_min_frames: usize,
    /// M1 PASS: mean skate per frame at 30 fps, mm. R3 §4 M1 (PhysDiff 0.51 mm).
    pub skate_mean_mm: f64,
    /// M1 PASS: per-span drift, m. R3 §4 M1.
    pub drift_pass: f64,
    /// M1 WARN bound (FAIL above): per-span drift, m. R3 §4 M1 (Rempe: >2 cm = skate).
    pub drift_warn: f64,
    /// M2 PASS: max penetration, m. R3 §4 M2 (PhysDiff 5 mm).
    pub pen_pass: f64,
    /// M2 WARN bound (FAIL above), m. R3 §4 M2.
    pub pen_warn: f64,
    /// M2 FAIL: fraction of proxy samples deeper than `pen_pass`. R3 §4 M2 (1%).
    pub pen_inside_frac: f64,
    /// M3 PASS: gap during contact, m. R3 §4 M3.
    pub float_pass: f64,
    /// M3 WARN bound (FAIL above), m. R3 §4 M3 (Rempe 3 cm).
    pub float_warn: f64,
    /// M3 FAIL: non-ballistic whole-body float longer than this, s. R3 §4 M3 (50 ms).
    pub body_float_time: f64,
    /// M4 PASS: ‖M(c̈ − g)‖/BW in flight. R3 §4 M4 (5%).
    pub ballistic_pass: f64,
    /// M4 WARN bound (FAIL above). R3 §4 M4 (20%).
    pub ballistic_warn: f64,
    /// M5 PASS: ZMP margin, m. R3 §4 M5 (1 cm).
    pub zmp_pass: f64,
    /// M5 WARN bound, m. R3 §4 M5 (−2 cm).
    pub zmp_warn: f64,
    /// M5 FAIL on any frame below this margin, m. R3 §4 M5 (−5 cm).
    pub zmp_fail_any: f64,
    /// M5 FAIL when below `zmp_warn` for longer than this, s. R3 §4 M5 (50 ms).
    pub zmp_fail_time: f64,
    /// M5: contacts are coplanar when normals agree within this angle, degrees. Ours.
    pub coplanar_deg: f64,
    /// M5: and lie within this distance of a common plane, m. Ours.
    pub coplanar_dist: f64,
    /// M6 PASS: required μ at most this fraction of the surface μ. R3 §4 M6 (0.8).
    pub friction_pass_frac: f64,
    /// M6: friction used when a declared contact has no surface under it. R3 §4 M6
    /// (friction pyramid μ = 0.5–0.6, Caron) — upper value.
    pub default_friction: f64,
    /// M6: generators per friction pyramid. R3 §5.3 (4 or 8) — 8.
    pub pyramid_sides: usize,
    /// M7 PASS: RMS residual (force %BW, moment % BW·h). R3 §4 M7 (Hicks 2015: 5%).
    pub residual_rms: f64,
    /// M7 PASS: peak residual. R3 §4 M7 (10%).
    pub residual_peak_pass: f64,
    /// M7 WARN bound on the peak (FAIL above). R3 §4 M7 (25%).
    pub residual_peak_warn: f64,
    /// M7: the ground "pulls" when F_req·û is below −tol·BW. Ours (finite-difference noise).
    pub unilateral_tol: f64,
    /// M8 WARN above this peak normal force in walking/standing, BW. R3 §4 M8.
    pub grf_walk: f64,
    /// M8 WARN above this in declared running, BW. R3 §4 M8.
    pub grf_run: f64,
    /// M8 WARN above this on landing, BW. R3 §4 M8.
    pub grf_landing: f64,
    /// M8 FAIL above this, BW. R3 §4 M8.
    pub grf_fail: f64,
    /// M8: contact samples within this time after flight count as landing, s. Ours.
    pub landing_window: f64,
    /// M9 FAIL beyond the AAOS range plus this, degrees. R3 §3.2.
    pub joint_fail_margin: f64,
    /// M11 FAIL: a key's rotation off the cubic through its four 30 fps-equivalent
    /// neighbours, degrees (see `m11_pops`). Lint 2.
    pub pop_angle_deg: f64,
    /// M11 FAIL: equivalent velocity step of the root / an effector on the same stencil, m/s.
    /// R3 §4 M11 (0.5 m/s per frame at 30 fps).
    pub pop_dv: f64,
    /// M14 WARN outside this standing height range, m. R3 §4 M14(c).
    pub height_warn: (f64, f64),
    /// M14 FAIL outside this range (a 10× unit error), m. Ours.
    pub height_fail: (f64, f64),
    /// M14 FAIL: walking above this Froude number. R3 §4 M14(b) (inverted pendulum).
    pub froude_fail: f64,
    /// M15(a): a prop "moves" when it travels more than this per frame, m. R3 §4 M15.
    pub prop_move: f64,
    /// M15(a): ballistic when ‖ẍ − g‖ ≤ this·|g|. Ours (M4 FAIL bound).
    pub prop_ballistic: f64,
    /// M15: a prop vertex within this distance of another body is touching it, m. Ours
    /// (same as `contact_height`).
    pub prop_contact: f64,
    /// M15(d) WARN: interpenetration deeper than this, m. R3 §4 M15.
    pub prop_pen: f64,
    /// Allowances used only on the imported (measured-motion) path.
    pub imported: ImportedProfile,
}

/// Measurement allowances for imported (captured) motion. Planned motion is exact and is
/// judged without them; every value here is a stated measurement error, not a tolerance
/// for bad motion (`docs/world/lint_changelog.md`).
#[derive(Clone, Debug)]
pub struct ImportedProfile {
    /// Zero-lag low-pass before differentiation, Hz (Winter 2009 §3.4.4: 6 Hz for gait).
    pub lowpass_hz: f64,
    /// Low-pass of contact-point tracks for contact labelling only, Hz.
    pub contact_lowpass_hz: f64,
    /// Support band: a sole point within this height of a surface touches it, m. Floor-fit
    /// error (residual half-IQR up to 4.9 mm in the CMU control) plus the rigid sole model
    /// against a compliant heel pad and shoe (trailing toe 7–14 mm above the floor at heel
    /// strike while both feet are loaded; control finding 3).
    pub support_band: f64,
    /// Hysteresis band for staying loaded, m.
    pub support_exit_band: f64,
    /// A limb becomes loaded when a point in the band is at most this fast (horizontal),
    /// m/s. Measured on the 20-clip control at 24 and 120 fps with the 12 Hz contact
    /// low-pass: stance and its heel-strike / toe-off edges stay under 1 m/s, while swing
    /// passes through the 2 cm band at 2–5.3 m/s (minimum toe clearance happens near peak
    /// foot speed, ≈4.5 m/s: Winter 1992, Phys. Ther. 72(1)). 0.1 m/s (lint 1, planned)
    /// left heel strike and toe-off unloaded, i.e. walks "flew" at every step change.
    pub pivot_speed: f64,
    /// It stays loaded while a point in the exit band is at most this fast, m/s.
    pub pivot_exit_speed: f64,
    /// M4 PASS bound on imported flights, fraction of BW. Measurement allowance: the arc
    /// fit on recorded jumps (n = 4 clips × 2 rates) reads 2.8–7.0 %BW off gravity from
    /// template segment parameters and COM jitter; planned stays at `ballistic_pass`.
    pub ballistic_pass: f64,
    /// M8: a stance within this time of a flight is a run / jump stance (bound `grf_run`);
    /// imported clips carry no phase annotations. Running contact ≈0.2–0.3 s and stride
    /// ≈0.7 s (Cavanagh & Lafortune 1980, J. Biomech. 13(5)).
    pub run_window: f64,
    /// M11 FAIL: equivalent velocity step of the root / an effector, m/s. Measurement
    /// allowance: on the 20-clip control the largest step away from load changes was, per
    /// clip, root ≤ 1.04 m/s, hand ≤ 1.7 m/s (one jump 16_01: 5.8–7.2) and foot ≤ 1.47 m/s at
    /// 120 fps (≤ 0.64 / 1.14 / 0.64 at 24 fps) against the planned 0.5 m/s.
    pub pop_dv: f64,
    /// M11 FAIL, deg: the pop bound on a contact limb's proximal chain (thigh, shank) within
    /// one stride of that limb's load change; its contact joints are exempt there. Heel
    /// strike and toe-off kink the leg: per clip and joint, the largest residual of femur
    /// and tibia inside those windows on the 20-clip control (n = 160 clip × joint × rate)
    /// had p95 10.4° (24 fps) / 8.4° (120 fps) and maximum 14.0°, apart from 16_17's
    /// whole-body capture glitch at f465 (31.7°).
    pub pop_load_change_deg: f64,
    /// M1: added to the planted-drift bounds, m. Measurement allowance: per-point drift of
    /// labelled planted spans on the 20-clip control reached 0.4–3.8 cm (p50 1.6, p90 3.3 at
    /// 24 and 120 fps) from foot roll inside the 5 mm label band and soft-tissue / shoe
    /// motion of a rigid sole model.
    pub drift_allowance: f64,
    /// M1: added to the mean-skate bound, mm per 30 fps frame (control: 0.6–2.2).
    pub skate_allowance_mm: f64,
    /// M2: added to the penetration bounds, m. Measurement allowance: floor-fit error plus
    /// rigid capsule feet against a compressed heel pad and shoe; per-clip deepest foot
    /// capsule on the control p50 2.2 cm, p90 3.1 cm (n = 20 × 2 rates).
    pub penetration_allowance: f64,
    /// M3: added to the hover bounds, m (the support band).
    pub float_allowance: f64,
}

impl ImportedProfile {
    /// `base` with this profile's measurement allowances applied (imported motion only).
    pub fn apply(&self, base: &Thresholds) -> Thresholds {
        let mut t = base.clone();
        t.drift_pass += self.drift_allowance;
        t.drift_warn += self.drift_allowance;
        t.skate_mean_mm += self.skate_allowance_mm;
        t.pen_pass += self.penetration_allowance;
        t.pen_warn += self.penetration_allowance;
        t.float_pass += self.float_allowance;
        t.float_warn += self.float_allowance;
        t.ballistic_pass = self.ballistic_pass;
        t.pop_dv = self.pop_dv;
        t
    }
}

impl Default for ImportedProfile {
    fn default() -> Self {
        Self {
            lowpass_hz: kin::IMPORTED_LOWPASS_HZ,
            contact_lowpass_hz: kin::CONTACT_LOWPASS_HZ,
            support_band: 0.02,
            support_exit_band: 0.03,
            pivot_speed: 1.0,
            pivot_exit_speed: 1.5,
            ballistic_pass: 0.10,
            run_window: 0.5,
            pop_dv: 2.0,
            pop_load_change_deg: 15.0,
            drift_allowance: 0.02,
            skate_allowance_mm: 2.0,
            penetration_allowance: 0.027,
            float_allowance: 0.02,
        }
    }
}

impl Default for Thresholds {
    fn default() -> Self {
        Self {
            internal_hz: 120.0,
            contact_height: 0.005,
            contact_speed: 0.10,
            contact_exit_height: 0.010,
            contact_exit_speed: 0.15,
            contact_min_frames: 2,
            skate_mean_mm: 0.5,
            drift_pass: 0.01,
            drift_warn: 0.02,
            pen_pass: 0.005,
            pen_warn: 0.02,
            pen_inside_frac: 0.01,
            float_pass: 0.005,
            float_warn: 0.03,
            body_float_time: 0.05,
            ballistic_pass: 0.05,
            ballistic_warn: 0.20,
            zmp_pass: 0.01,
            zmp_warn: -0.02,
            zmp_fail_any: -0.05,
            zmp_fail_time: 0.05,
            coplanar_deg: 5.0,
            coplanar_dist: 0.01,
            friction_pass_frac: 0.8,
            default_friction: 0.6,
            pyramid_sides: 8,
            residual_rms: 0.05,
            residual_peak_pass: 0.10,
            residual_peak_warn: 0.25,
            unilateral_tol: 0.01,
            grf_walk: 1.6,
            grf_run: 3.5,
            grf_landing: 4.5,
            grf_fail: 6.0,
            landing_window: 0.25,
            joint_fail_margin: 10.0,
            pop_angle_deg: 10.0,
            pop_dv: 0.5,
            height_warn: (0.5, 2.5),
            height_fail: (0.1, 10.0),
            froude_fail: 1.0,
            prop_move: 0.001,
            prop_ballistic: 0.20,
            prop_contact: 0.005,
            prop_pen: 0.005,
            imported: ImportedProfile::default(),
        }
    }
}

/// The body point a task target measures.
#[derive(Clone, Debug)]
pub enum TargetPoint {
    /// Index into `Skeleton::contacts`.
    Contact(usize),
    /// A point in a joint frame.
    Joint { joint: usize, local: V3 },
    /// A point in the frame of the joint mapped to `role`.
    Role { role: Role, local: V3 },
}

/// Where a task target must end up.
#[derive(Clone, Debug)]
pub enum TargetGoal {
    /// A world point.
    Point(V3),
    /// The surface of a named world body (at its rest pose).
    Surface(String),
}

/// M13 task/contact achievement target.
#[derive(Clone, Debug)]
pub struct TaskTarget {
    pub name: String,
    pub point: TargetPoint,
    pub goal: TargetGoal,
    /// Clip frame at which the target must hold; `None` = last frame.
    pub frame: Option<usize>,
    /// PASS within this distance, m.
    pub pass_within: f64,
    /// FAIL beyond this distance, m (WARN between).
    pub fail_beyond: f64,
}

impl TaskTarget {
    /// Hand-style target: PASS ≤ 2 cm, FAIL > 5 cm (R3 §4 M13, "ours stricter").
    pub fn hand(name: &str, point: TargetPoint, goal: TargetGoal, frame: Option<usize>) -> Self {
        Self {
            name: name.to_string(),
            point,
            goal,
            frame,
            pass_within: 0.02,
            fail_beyond: 0.05,
        }
    }
    /// Pelvis/seat-style target: PASS ≤ 3 cm, FAIL > 5 cm (R3 §4 M13).
    pub fn pelvis(name: &str, point: TargetPoint, goal: TargetGoal, frame: Option<usize>) -> Self {
        Self {
            pass_within: 0.03,
            ..Self::hand(name, point, goal, frame)
        }
    }
}

/// Options for [`lint_clip`] and [`lint_props`].
#[derive(Clone, Debug, Default)]
pub struct LintOptions {
    pub thresholds: Thresholds,
    /// M13 targets; empty = M13 not evaluated.
    pub targets: Vec<TaskTarget>,
    pub source: SourceMode,
    /// M10 joint torques (articulated inverse dynamics); `None` = not evaluated (default).
    pub m10: Option<M10Options>,
}

/// Lint a character clip against the world. Never panics on bad input: problems with the
/// input itself are reported as `LINT_INPUT` findings.
pub fn lint_clip(
    world: &World,
    character: &Character,
    clip: &MotionClip,
    opts: &LintOptions,
) -> Report {
    let mut out = Vec::new();
    if let Some(problem) = input_problem(character, clip) {
        out.push(
            F::new("LINT_INPUT", Severity::Fail, &character.name)
                .msg(problem)
                .how(Provenance::Exact)
                .done(),
        );
        return Report { findings: out };
    }
    let ctx = Ctx::new(world, character, clip, opts);
    out.push(
        F::new("LINT_KIN", Severity::Pass, &character.name)
            .val(ctx.track.rate, ctx.clip.fps, "Hz")
            .msg(format!(
                "kinematics {} at {:.0} Hz ({} path)",
                ctx.track.path.tag(),
                ctx.track.rate,
                match ctx.track.path {
                    kin::KinPath::Planned => "planned",
                    kin::KinPath::Imported => "imported",
                }
            ))
            .how(Provenance::Exact)
            .done(),
    );
    if ctx.contacts.auto {
        out.push(
            F::new("LINT_CONTACTS", Severity::Pass, &character.name)
                .val(ctx.contacts.spans.len() as f64, 0.0, "spans")
                .msg(format!(
                    "contacts auto-labelled: {} spans (h<={:.0}mm, v<={:.2}m/s)",
                    ctx.contacts.spans.len(),
                    ctx.th.contact_height * 1000.0,
                    ctx.th.contact_speed
                ))
                .how(Provenance::Estimated {
                    reason: "AUTO_CONTACTS".into(),
                })
                .done(),
        );
    }
    let dynamics = dynamics::compute(&ctx);
    let frames = m02_penetration::FrameScan::new(&ctx);
    out.extend(m01_skate::run(&ctx));
    out.extend(m02_penetration::run(&ctx, &frames));
    out.extend(m03_float::run(&ctx, &frames));
    out.extend(m04_ballistic::run(&ctx, &dynamics));
    out.extend(m05_zmp::run(&ctx, &dynamics));
    out.extend(m06_friction::run(&ctx, &dynamics));
    out.extend(m07_residual::run(&ctx, &dynamics));
    out.extend(m08_grf::run(&ctx, &dynamics));
    out.extend(m09_joints::run(&ctx));
    if let Some(m10) = &opts.m10 {
        out.extend(m10_torque::run(&ctx, m10));
    }
    out.extend(m11_pops::run(&ctx));
    out.extend(m13_task::run(&ctx));
    out.extend(m14_scale::run(&ctx, &dynamics));
    describe::annotate(&ctx, &mut out);
    if let Some(props) = &clip.props {
        out.extend(m15_props::run(world, props, opts, clip.frame_start));
    }
    Report { findings: out }
}

/// The kinematic track and contact labels the lint would use for `clip` (diagnostics: what
/// was judged as planted, which points carried load at each frame).
pub fn label_contacts(
    world: &World,
    character: &Character,
    clip: &MotionClip,
    opts: &LintOptions,
) -> Option<(kin::Track, contacts::Contacts)> {
    if input_problem(character, clip).is_some() {
        return None;
    }
    let ctx = Ctx::new(world, character, clip, opts);
    Some((ctx.track, ctx.contacts))
}

/// Contact labels and centroidal dynamics of a clip, as the lint computes them (diagnostics
/// and controls; `None` when the input is malformed).
pub fn analyse(
    world: &World,
    character: &Character,
    clip: &MotionClip,
    opts: &LintOptions,
) -> Option<(kin::Track, contacts::Contacts, dynamics::Dynamics)> {
    if input_problem(character, clip).is_some() {
        return None;
    }
    let ctx = Ctx::new(world, character, clip, opts);
    let dy = dynamics::compute(&ctx);
    Some((ctx.track, ctx.contacts, dy))
}

/// Lint a prop trajectory (M15): teleports, unsupported props at rest, interpenetration.
pub fn lint_props(world: &World, traj: &Trajectory, opts: &LintOptions) -> Report {
    Report {
        findings: m15_props::run(world, traj, opts, world.frame_start),
    }
}

fn input_problem(ch: &Character, clip: &MotionClip) -> Option<String> {
    let nj = ch.skeleton.joints.len();
    if nj == 0 {
        return Some("character has no joints".into());
    }
    if !(clip.fps.is_finite() && clip.fps > 0.0) {
        return Some(format!("clip fps {} is not positive", clip.fps));
    }
    if clip.frames.is_empty() {
        return Some("clip has no frames".into());
    }
    if let Some((i, f)) = clip
        .frames
        .iter()
        .enumerate()
        .find(|(_, f)| f.rot.len() != nj || f.loc.len() != nj)
    {
        return Some(format!(
            "frame {i} has {} rot / {} loc entries for {nj} joints",
            f.rot.len(),
            f.loc.len()
        ));
    }
    if ch.skeleton.total_mass() <= 0.0 {
        return Some("skeleton has zero total mass".into());
    }
    None
}

/// Contact points that load the same limb are reported together.
#[derive(Clone, Debug)]
pub(crate) struct Group {
    pub name: String,
    pub points: Vec<usize>,
}

/// Version of the lint's estimators and thresholds, printed in `format_report`'s header and
/// `report_json`. Bumped whenever a verdict on the same input can change; every bump has an
/// entry in `docs/world/lint_changelog.md`.
pub const LINT_VERSION: u32 = 2;

/// Message prefix of findings that cannot FAIL because their estimator is not validated on
/// imported motion (M5, M7 moment; see their modules).
pub(crate) const ADVISORY: &str = "advisory on imported motion: ";

/// Shared state for one `lint_clip` run.
pub(crate) struct Ctx<'a> {
    pub world: &'a World,
    pub ch: &'a Character,
    pub clip: &'a MotionClip,
    /// Thresholds in force: the options' own, with `ImportedProfile` allowances applied on
    /// imported motion.
    pub th: Thresholds,
    pub opts: &'a LintOptions,
    pub g: V3,
    pub up: V3,
    pub gmag: f64,
    pub mass: f64,
    /// Body weight m·|g| of the declared gravity (m·1 m/s² in zero gravity).
    pub bw: f64,
    /// Standing COM height above the soles at rest, m (moment normaliser).
    pub h_com: f64,
    pub track: kin::Track,
    pub scene: scene::Scene,
    pub contacts: contacts::Contacts,
    pub angles: angles::AngleModel,
    pub groups: Vec<Group>,
    /// Group index for every contact point.
    pub group_of: Vec<usize>,
    /// Character forward in the Hips joint frame (reference for tangents and posture).
    pub fwd_hips_local: V3,
    pub hips: usize,
    /// Judged as imported motion (`SourceMode::Imported`, or `Auto` without annotations).
    pub imported: bool,
}

impl<'a> Ctx<'a> {
    pub(crate) fn new(
        world: &'a World,
        ch: &'a Character,
        clip: &'a MotionClip,
        opts: &'a LintOptions,
    ) -> Self {
        let th = &opts.thresholds;
        let g = world.rules.gravity;
        let up = up_of(g);
        let gmag = g.length();
        let mass = ch.skeleton.total_mass();
        let bw = mass * if gmag < 1e-6 { 1.0 } else { gmag };
        let imported = match opts.source {
            SourceMode::Planned => false,
            SourceMode::Imported => true,
            SourceMode::Auto => clip.contacts.is_empty() && clip.phases.is_empty(),
        };
        let path = if imported {
            kin::KinPath::Imported
        } else {
            kin::KinPath::Planned
        };
        let track = kin::build_with(
            &ch.skeleton,
            clip,
            th.internal_hz,
            path,
            th.imported.lowpass_hz,
            th.imported.contact_lowpass_hz,
        );
        let scene = scene::Scene::statics(world);
        let (groups, group_of) = limb_groups(ch);
        let rule = if imported {
            contacts::SupportRule {
                band: th.imported.support_band,
                pivot_speed: th.imported.pivot_speed,
                exit_speed: th.imported.pivot_exit_speed,
                exit_band: th.imported.support_exit_band,
                min_frames: th.contact_min_frames,
            }
        } else {
            contacts::SupportRule {
                band: th.contact_height,
                pivot_speed: th.contact_speed,
                exit_speed: th.contact_exit_speed,
                exit_band: th.contact_exit_height,
                min_frames: th.contact_min_frames,
            }
        };
        let contacts = contacts::label(
            world,
            &ch.skeleton,
            clip,
            &track,
            &scene,
            th,
            &group_of,
            &rule,
        );
        let angles = angles::AngleModel::new(ch);
        let hips = ch.skeleton.joint(Role::Hips).unwrap_or(0);
        let rest = ch.skeleton.fk(&ch.skeleton.rest_frame(Pose::IDENTITY));
        let fwd_hips_local = rest[hips]
            .rotation
            .inverse()
            .mul_vec3(ch.forward.normalize_or(V3::NEG_Y));
        let h_com = {
            let c = ch.skeleton.com(&rest);
            let sole = ch
                .skeleton
                .contact_positions(&rest)
                .iter()
                .map(|p| p.z)
                .fold(f64::INFINITY, f64::min);
            let sole = if sole.is_finite() { sole } else { 0.0 };
            (c.z - sole).max(0.1 * ch.height.max(0.1))
        };
        Self {
            world,
            ch,
            clip,
            th: if imported {
                th.imported.apply(th)
            } else {
                th.clone()
            },
            opts,
            g,
            up,
            gmag,
            mass,
            bw,
            h_com,
            track,
            scene,
            contacts,
            angles,
            groups,
            group_of,
            fwd_hips_local,
            hips,
            imported,
        }
    }

    /// Host-timeline frame of a clip frame.
    pub fn host(&self, f: usize) -> i32 {
        self.clip.frame_start + f as i32
    }

    /// Host-timeline frame range of a clip-frame range.
    pub fn span(&self, f0: usize, f1: usize) -> Option<(i32, i32)> {
        Some((self.host(f0), self.host(f1)))
    }

    /// Nearest clip frame of an internal sample.
    pub fn frame_of(&self, s: usize) -> usize {
        let k = self.track.k;
        ((s + k / 2) / k).min(self.clip.frames.len().saturating_sub(1))
    }

    /// Host-timeline frame range of an internal-sample range.
    pub fn sample_span(&self, s0: usize, s1: usize) -> Option<(i32, i32)> {
        self.span(self.frame_of(s0), self.frame_of(s1))
    }

    /// World forward of the character at sample `s` (from the Hips joint).
    pub fn forward_at(&self, s: usize) -> V3 {
        self.track.poses[s][self.hips]
            .rotation
            .mul_vec3(self.fwd_hips_local)
    }

    /// Provenance of geometric metrics (exact up to how contacts were found).
    pub fn geo_how(&self) -> Provenance {
        if self.contacts.auto {
            Provenance::Estimated {
                reason: "AUTO_CONTACTS".into(),
            }
        } else {
            Provenance::Exact
        }
    }

    /// Provenance of dynamics metrics (segment mass model + finite differences).
    pub fn dyn_how(&self) -> Provenance {
        let mut reason = String::from("CENTROIDAL_ID");
        if self.track.path == kin::KinPath::Imported {
            reason.push_str("+LOWPASS");
        }
        if self.contacts.auto {
            reason.push_str("+AUTO_CONTACTS");
        }
        Provenance::Estimated { reason }
    }

    /// Time span of `n` clip frames, s.
    pub fn frames_to_s(&self, n: usize) -> f64 {
        n as f64 / self.clip.fps
    }
}

fn limb_groups(ch: &Character) -> (Vec<Group>, Vec<usize>) {
    let sk = &ch.skeleton;
    let anchor_roles = [
        (Role::LeftFoot, "left foot"),
        (Role::RightFoot, "right foot"),
        (Role::LeftHand, "left hand"),
        (Role::RightHand, "right hand"),
        (Role::Hips, "pelvis"),
    ];
    let mut groups: Vec<Group> = Vec::new();
    let mut group_of = Vec::with_capacity(sk.contacts.len());
    for (ci, c) in sk.contacts.iter().enumerate() {
        let mut name = None;
        let mut j = Some(c.joint);
        while let Some(ji) = j {
            if let Some((_, n)) = anchor_roles.iter().find(|(r, _)| sk.joint(*r) == Some(ji)) {
                name = Some((*n).to_string());
                break;
            }
            j = sk.joints.get(ji).and_then(|jj| jj.parent);
        }
        let name = name.unwrap_or_else(|| {
            sk.joints
                .get(c.joint)
                .map_or_else(|| format!("contact {ci}"), |j| j.name.clone())
        });
        let gi = match groups.iter().position(|g| g.name == name) {
            Some(gi) => gi,
            None => {
                groups.push(Group {
                    name,
                    points: Vec::new(),
                });
                groups.len() - 1
            }
        };
        groups[gi].points.push(ci);
        group_of.push(gi);
    }
    (groups, group_of)
}

/// Small builder so metric modules stay readable.
pub(crate) struct F(Finding);

impl F {
    pub fn new(code: &str, severity: Severity, subject: &str) -> Self {
        F(Finding {
            code: code.to_string(),
            severity,
            subject: subject.to_string(),
            frames: None,
            value: 0.0,
            limit: 0.0,
            unit: "",
            message: String::new(),
            fix: None,
            how: Provenance::Exact,
        })
    }
    pub fn frames(mut self, frames: Option<(i32, i32)>) -> Self {
        self.0.frames = frames;
        self
    }
    pub fn val(mut self, value: f64, limit: f64, unit: &'static str) -> Self {
        self.0.value = value;
        self.0.limit = limit;
        self.0.unit = unit;
        self
    }
    pub fn msg(mut self, m: impl Into<String>) -> Self {
        self.0.message = clip_chars(&m.into(), 100);
        self
    }
    pub fn fix(mut self, f: impl Into<String>) -> Self {
        self.0.fix = Some(f.into());
        self
    }
    pub fn how(mut self, how: Provenance) -> Self {
        self.0.how = how;
        self
    }
    pub fn done(self) -> Finding {
        self.0
    }
}

/// Truncate to at most `n` characters (not bytes).
pub(crate) fn clip_chars(s: &str, n: usize) -> String {
    if s.chars().count() <= n {
        s.to_string()
    } else {
        let mut out: String = s.chars().take(n.saturating_sub(3)).collect();
        out.push_str("...");
        out
    }
}

/// Append `extra` to `base` after `sep` only when the result stays within `n` characters.
pub(crate) fn append_fit(base: &str, sep: &str, extra: &str, n: usize) -> String {
    let joined = format!("{base}{sep}{extra}");
    if joined.chars().count() <= n {
        joined
    } else {
        base.to_string()
    }
}

/// Inclusive index runs where `flags` is true.
pub(crate) fn runs(flags: &[bool]) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    let mut start = None;
    for (i, &f) in flags.iter().enumerate() {
        match (f, start) {
            (true, None) => start = Some(i),
            (false, Some(s)) => {
                out.push((s, i - 1));
                start = None;
            }
            _ => {}
        }
    }
    if let Some(s) = start {
        out.push((s, flags.len() - 1));
    }
    out
}

/// Severity from a value against PASS and WARN upper bounds.
pub(crate) fn grade(value: f64, pass: f64, warn: f64) -> Severity {
    if value <= pass {
        Severity::Pass
    } else if value <= warn {
        Severity::Warn
    } else {
        Severity::Fail
    }
}

/// Values closer than this (relative to max(1, |v|)) are ties; ties go to the earliest item,
/// so symmetric poses give the same answer whatever the rounding noise.
pub(crate) const TIE: f64 = 1e-5;

/// `a` is larger than `b` by more than a tie.
pub(crate) fn beats(a: f64, b: f64) -> bool {
    a > b + TIE * b.abs().max(1.0)
}

/// First item whose value ties with the maximum.
pub(crate) fn arg_max(items: impl IntoIterator<Item = (usize, f64)>) -> Option<(usize, f64)> {
    let v: Vec<(usize, f64)> = items.into_iter().collect();
    let m = v.iter().map(|x| x.1).fold(f64::NEG_INFINITY, f64::max);
    v.into_iter().find(|x| x.1 >= m - TIE * m.abs().max(1.0))
}

/// First item whose value ties with the minimum.
pub(crate) fn arg_min(items: impl IntoIterator<Item = (usize, f64)>) -> Option<(usize, f64)> {
    arg_max(items.into_iter().map(|(i, v)| (i, -v))).map(|(i, v)| (i, -v))
}

/// Project `v` onto the plane perpendicular to unit `n`.
pub(crate) fn perp(v: V3, n: V3) -> V3 {
    v - n * v.dot(n)
}
