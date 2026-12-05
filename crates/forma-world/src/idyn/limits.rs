//! Joint-torque limits and anatomical torque components (lint metric M10).
//!
//! A ball-joint torque `τ` (moment the parent applies to the child, child axes) is projected
//! on an anatomical axis of a reference segment (the proximal one, whose axes are fixed in
//! the joint's proximal frame, e.g. the thigh for the knee). Signs follow from the axes
//! (forward F, left L, up U; F × L = U): a positive moment about +L swings a hanging segment
//! backward, so it is hip *extension*, knee *flexion* and ankle *plantarflexion*; for the
//! trunk (pointing up) it is *flexion*; for the arms in anatomical position it is
//! *extension* of shoulder and elbow. Left-arm abduction is +F, right-arm abduction −F.
//!
//! Limits are a [`LimitSource`]: humans take them from published strength data scaled by
//! body mass × height ([`HumanStrength`]); robots will take them from their model file.

use std::fmt::Debug;

use crate::idyn::model::Model;
use crate::math::V3;
use crate::skeleton::Role;
use crate::types::Provenance;

/// Which anatomical axis of the reference segment a limit is measured about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AnatAxis {
    /// Mediolateral (+left).
    Left,
    /// Anteroposterior (+forward).
    Fwd,
    /// Superior (+up).
    Up,
}

/// One judged torque direction pair.
#[derive(Clone, Debug)]
pub struct TorqueLimit {
    /// Plain joint name, e.g. "left knee".
    pub joint: String,
    /// Model body distal to the joint (whose ball-joint torque is judged).
    pub body: usize,
    /// Model body whose anatomical axes define the component.
    pub reference: usize,
    pub axis: AnatAxis,
    /// The component is `sign · τ·axis`.
    pub sign: f64,
    pub pos_name: String,
    pub neg_name: String,
    /// Limits, N·m (∞ = that direction is not judged).
    pub pos_limit: f64,
    pub neg_limit: f64,
    pub how: Provenance,
}

impl TorqueLimit {
    /// Unit axis in world space for the reference body's world rotation.
    pub fn axis_world(&self, model: &Model, rot_ref: crate::math::Quat) -> V3 {
        let a = &model.bodies[self.reference].anat;
        let local = match self.axis {
            AnatAxis::Left => a.left,
            AnatAxis::Fwd => a.fwd,
            AnatAxis::Up => a.up,
        };
        rot_ref.mul_vec3(local).normalize_or(V3::Z) * self.sign
    }

    /// Signed component of a generalised force `tau` (MuJoCo layout) for body poses `poses`.
    pub fn component(&self, model: &Model, tau: &[f64], poses: &[crate::math::Pose]) -> f64 {
        let b = &model.bodies[self.body];
        let d = b.dof_adr;
        let t_local = V3::new(tau[d], tau[d + 1], tau[d + 2]);
        let t_world = poses[self.body].rotation.mul_vec3(t_local);
        t_world.dot(self.axis_world(model, poses[self.reference].rotation))
    }

    /// Fraction of the limit used by a component value (0 when that side is unlimited).
    pub fn usage(&self, value: f64) -> f64 {
        let lim = if value >= 0.0 {
            self.pos_limit
        } else {
            self.neg_limit
        };
        if lim.is_finite() && lim > 0.0 {
            value.abs() / lim
        } else {
            0.0
        }
    }
}

/// Source of torque limits for a model.
pub trait LimitSource: Debug + Send + Sync {
    /// Limits for the joints this source knows; joints it does not know are not judged.
    fn limits(&self, model: &Model, mass: f64, height: f64) -> Vec<TorqueLimit>;
    /// Short description for findings.
    fn describe(&self) -> String;
}

/// Peak isometric strength of a reference adult (73 kg, 1.75 m), N·m, scaled to a character
/// by `(m/73)·(H/1.75)` — body weight × height normalisation (Anderson et al. 2007) with the
/// weight taken on Earth: strength is a property of the muscles, not of the world's gravity.
#[derive(Clone, Debug)]
pub struct HumanStrength {
    pub hip_ext: f64,
    pub hip_flex: f64,
    pub knee_ext: f64,
    pub knee_flex: f64,
    pub ankle_pf: f64,
    pub ankle_df: f64,
    /// Rough upper-body values (R3 §3.3 "[R], unverified"); `None` = not judged.
    pub shoulder_flex: Option<f64>,
    pub shoulder_abd: Option<f64>,
    pub elbow_flex: Option<f64>,
    pub trunk_ext: Option<f64>,
    pub label: String,
}

/// Reference subject of the tables.
pub const REF_MASS: f64 = 73.0;
pub const REF_HEIGHT: f64 = 1.75;

impl Default for HumanStrength {
    fn default() -> Self {
        Self::r3_defaults()
    }
}

impl HumanStrength {
    /// R3 §3.3 recommended defaults (Anderson 2007 adjusted after Chen 2025): hip ext 250,
    /// hip flex 180, knee ext 250, knee flex 120, ankle PF 200, ankle DF 50; upper body:
    /// shoulder flexion/abduction 75 (mid of 60–90), elbow flexion 70, trunk extension 250.
    pub fn r3_defaults() -> Self {
        Self {
            hip_ext: 250.0,
            hip_flex: 180.0,
            knee_ext: 250.0,
            knee_flex: 120.0,
            ankle_pf: 200.0,
            ankle_df: 50.0,
            shoulder_flex: Some(75.0),
            shoulder_abd: Some(75.0),
            elbow_flex: Some(70.0),
            trunk_ext: Some(250.0),
            label: "R3 §3.3 defaults".into(),
        }
    }

    /// Anderson, Madigan & Nussbaum 2007, males 18–25, × 1253 N·m (73 kg · 9.81 · 1.75 m).
    pub fn anderson_2007_male() -> Self {
        let bwh = 73.0 * 9.81 * 1.75;
        Self {
            hip_ext: 0.161 * bwh,
            hip_flex: 0.113 * bwh,
            knee_ext: 0.163 * bwh,
            knee_flex: 0.087 * bwh,
            ankle_pf: 0.095 * bwh,
            ankle_df: 0.033 * bwh,
            shoulder_flex: None,
            shoulder_abd: None,
            elbow_flex: None,
            trunk_ext: None,
            label: "Anderson 2007 (male)".into(),
        }
    }
}

impl LimitSource for HumanStrength {
    fn describe(&self) -> String {
        self.label.clone()
    }

    fn limits(&self, model: &Model, mass: f64, height: f64) -> Vec<TorqueLimit> {
        let scale = (mass / REF_MASS) * (height / REF_HEIGHT);
        let legs = Provenance::Estimated {
            reason: "STRENGTH_TABLE".into(),
        };
        let rough = Provenance::Estimated {
            reason: "STRENGTH_ROUGH_UNVERIFIED".into(),
        };
        let mut out = Vec::new();
        let inf = f64::INFINITY;
        let mut add = |side: &str,
                       part: &str,
                       role: Role,
                       axis: AnatAxis,
                       sign: f64,
                       names: (&str, &str),
                       lims: (f64, f64),
                       how: &Provenance| {
            let Some(b) = model.body_role(role) else {
                return;
            };
            let Some(r) = model.bodies[b].parent else {
                return;
            };
            out.push(TorqueLimit {
                joint: format!("{side}{part}"),
                body: b,
                reference: r,
                axis,
                sign,
                pos_name: names.0.into(),
                neg_name: names.1.into(),
                pos_limit: lims.0 * scale,
                neg_limit: lims.1 * scale,
                how: how.clone(),
            });
        };
        use Role::*;
        for (side, ul, ll, ft, ua, la, sgn) in [
            (
                "left ",
                LeftUpperLeg,
                LeftLowerLeg,
                LeftFoot,
                LeftUpperArm,
                LeftLowerArm,
                1.0,
            ),
            (
                "right ",
                RightUpperLeg,
                RightLowerLeg,
                RightFoot,
                RightUpperArm,
                RightLowerArm,
                -1.0,
            ),
        ] {
            add(
                side,
                "hip",
                ul,
                AnatAxis::Left,
                1.0,
                ("extension", "flexion"),
                (self.hip_ext, self.hip_flex),
                &legs,
            );
            add(
                side,
                "knee",
                ll,
                AnatAxis::Left,
                1.0,
                ("flexion", "extension"),
                (self.knee_flex, self.knee_ext),
                &legs,
            );
            add(
                side,
                "ankle",
                ft,
                AnatAxis::Left,
                1.0,
                ("plantarflexion", "dorsiflexion"),
                (self.ankle_pf, self.ankle_df),
                &legs,
            );
            if let Some(v) = self.shoulder_flex {
                add(
                    side,
                    "shoulder",
                    ua,
                    AnatAxis::Left,
                    -1.0,
                    ("flexion", "extension"),
                    (v, inf),
                    &rough,
                );
            }
            if let Some(v) = self.shoulder_abd {
                add(
                    side,
                    "shoulder",
                    ua,
                    AnatAxis::Fwd,
                    sgn,
                    ("abduction", "adduction"),
                    (v, inf),
                    &rough,
                );
            }
            if let Some(v) = self.elbow_flex {
                add(
                    side,
                    "elbow",
                    la,
                    AnatAxis::Left,
                    -1.0,
                    ("flexion", "extension"),
                    (v, inf),
                    &rough,
                );
            }
        }
        if let Some(v) = self.trunk_ext {
            add(
                "",
                "trunk",
                Spine,
                AnatAxis::Left,
                -1.0,
                ("extension", "flexion"),
                (v, inf),
                &rough,
            );
        }
        out
    }
}
