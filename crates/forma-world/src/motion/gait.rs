//! Gait parameters from the world rules (R3 §1.2.2, §2.3 step 3).
//!
//! Froude number `Fr = v² / (g·L)` with `L` the hip height. Preferred speed is
//! `sqrt(Fr_pref·g·L)` with `Fr_pref = 0.20`; step length `s = ½·c·2.3·L·Fr^0.3` (`c = 1.1`);
//! step time `T = s / v`, clamped to `[0.3, 2.0]·sqrt(g_E/g)`. The walk→run transition uses the
//! measured Kram, Domingo & Ferris (1997) table, interpolated in `g/g_E`; above it the gait is
//! `Run` when `g ≥ 0.4 g_E`, else `Lope` (skipping, Ackermann & van den Bogert 2012).

use crate::math::G_EARTH;

/// Kram et al. 1997: (g / g_E, Froude number at the walk-run transition).
pub const KRAM_TRANSITION: [(f64, f64); 7] = [
    (0.1, 1.13),
    (0.2, 0.83),
    (0.4, 0.56),
    (0.5, 0.56),
    (0.6, 0.53),
    (0.8, 0.49),
    (1.0, 0.45),
];

/// Preferred walking Froude number.
pub const FR_PREF: f64 = 0.20;

/// Walk-run transition Froude number at gravity magnitude `g`.
pub fn froude_transition(g: f64) -> f64 {
    let r = g / G_EARTH;
    let t = &KRAM_TRANSITION;
    if r <= t[0].0 {
        return t[0].1;
    }
    for w in t.windows(2) {
        if r <= w[1].0 {
            let u = (r - w[0].0) / (w[1].0 - w[0].0);
            return w[0].1 + u * (w[1].1 - w[0].1);
        }
    }
    t[t.len() - 1].1
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gait {
    Walk,
    Run,
    Lope,
}

impl Gait {
    pub fn name(self) -> &'static str {
        match self {
            Gait::Walk => "walk",
            Gait::Run => "run",
            Gait::Lope => "lope",
        }
    }
}

/// Requested speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Speed {
    Auto,
    Slow,
    Fast,
    Mps(f64),
}

/// Chosen gait parameters.
#[derive(Clone, Debug)]
pub struct GaitParams {
    pub gait: Gait,
    /// m/s.
    pub speed: f64,
    pub froude: f64,
    pub froude_transition: f64,
    /// Distance between consecutive footholds, m.
    pub step_length: f64,
    /// Time between consecutive touchdowns, s.
    pub step_time: f64,
    /// Steps per minute.
    pub cadence: f64,
    /// Fraction of the step spent in double support.
    pub double_support: f64,
    /// Lateral distance between left and right foot centres, m.
    pub step_width: f64,
    pub g: f64,
    pub leg_length: f64,
    /// Peak arm-swing angle, rad.
    pub arm_swing: f64,
    /// Heel-strike dorsiflexion, rad.
    pub heel_strike: f64,
    /// Toe-off plantarflexion, rad.
    pub toe_off: f64,
    /// True when the step time hit its clamp.
    pub clamped: bool,
}

impl GaitParams {
    /// One-line summary for plan notes.
    pub fn note(&self) -> String {
        format!(
            "GAIT {} g={:.2} m/s2 L={:.3} m v={:.2} m/s Fr={:.3} (walk-run at Fr {:.2}) step {:.3} m T {:.3} s cadence {:.0}/min double-support {:.0}% width {:.3} m{}",
            self.gait.name(),
            self.g,
            self.leg_length,
            self.speed,
            self.froude,
            self.froude_transition,
            self.step_length,
            self.step_time,
            self.cadence,
            self.double_support * 100.0,
            self.step_width,
            if self.clamped { " [step time clamped]" } else { "" }
        )
    }

    /// Maximum speed that is still a walk under these rules.
    pub fn max_walk_speed(&self) -> f64 {
        (self.froude_transition * self.g * self.leg_length).sqrt()
    }
}

/// Gait for gravity magnitude `g`, hip height `leg_length` and stature `height`.
pub fn gait_for(g: f64, leg_length: f64, height: f64, speed: Speed) -> GaitParams {
    let l = leg_length.max(1e-3);
    let auto = (FR_PREF * g * l).sqrt();
    let v = match speed {
        Speed::Auto => auto,
        Speed::Slow => 0.7 * auto,
        Speed::Fast => 1.3 * auto,
        Speed::Mps(v) => v.max(0.05),
    };
    let fr = v * v / (g * l);
    let fr_tr = froude_transition(g);
    let gait = if fr <= fr_tr {
        Gait::Walk
    } else if g >= 0.4 * G_EARTH {
        Gait::Run
    } else {
        Gait::Lope
    };
    let mut s = 0.5 * 1.1 * 2.3 * l * fr.max(1e-4).powf(0.3);
    let sc = (G_EARTH / g).sqrt();
    let mut t = s / v;
    let (tmin, tmax) = (0.3 * sc, 2.0 * sc);
    let clamped = t < tmin || t > tmax;
    if clamped {
        t = t.clamp(tmin, tmax);
        s = v * t;
    }
    let rds = if fr <= FR_PREF {
        0.2
    } else {
        let u = ((fr - FR_PREF) / (fr_tr - FR_PREF).max(1e-6)).clamp(0.0, 1.0);
        0.2 + u * (0.05 - 0.2)
    };
    let k = (fr / FR_PREF).min(1.0).sqrt();
    GaitParams {
        gait,
        speed: v,
        froude: fr,
        froude_transition: fr_tr,
        step_length: s,
        step_time: t,
        cadence: 60.0 / t,
        double_support: rds,
        step_width: 0.10 * height / 1.75,
        g,
        leg_length: l,
        arm_swing: 25f64.to_radians() * (v / 1.4).min(1.0),
        heel_strike: 18f64.to_radians() * k,
        toe_off: 55f64.to_radians() * k,
        clamped,
    }
}
