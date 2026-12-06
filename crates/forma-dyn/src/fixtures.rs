//! Reference mechanisms with closed-form kinematics, used by the constraint tests and the gate
//! harness: four-bar, slider-crank, gear pair, cam with follower, Hooke joint. All planar
//! linkages move in the world x–z plane with hinge axes along +y; a hinge angle `φ` about +y
//! turns `x̂` into `(cos φ, 0, −sin φ)`, so in the coordinates `(x, s = −z)` angles are the
//! usual counter-clockwise ones.

use crate::constraint::{CamTable, Constraint, Coupling};
use crate::math::{atan2, cos, sin, PI};
use crate::{mjcf, Model, Result};

/// Planar four-bar: ground pivots `A = (0, 0)` and `D = (d, 0)`, crank `AB = a`, coupler
/// `BC = b`, rocker `DC = c`, closed by a connect constraint at `C`. Joints: crank (0),
/// coupler relative to crank (1), rocker (2).
#[derive(Clone, Copy, Debug)]
pub struct FourBar {
    pub a: f64,
    pub b: f64,
    pub c: f64,
    pub d: f64,
    /// Link masses (uniform rods, COM at mid-length).
    pub mass: [f64; 3],
    /// Crank angle of the assembly at `qpos0`.
    pub phi1_0: f64,
}

impl FourBar {
    pub fn standard() -> FourBar {
        FourBar {
            a: 0.1,
            b: 0.35,
            c: 0.3,
            d: 0.3,
            mass: [0.4, 0.8, 0.6],
            phi1_0: 0.7,
        }
    }

    /// Coupler and rocker angles `(φ2, φ3)` for crank angle `φ1` (the open assembly branch).
    pub fn angles(&self, phi1: f64) -> (f64, f64) {
        let (bx, bs) = (self.a * cos(phi1), self.a * sin(phi1));
        // C on circles |C − B| = b and |C − D| = c; choose the branch with C above the base
        let (dx, ds) = (self.d - bx, -bs);
        let l2 = dx * dx + ds * ds;
        let l = l2.sqrt();
        let x = (self.b * self.b - self.c * self.c + l2) / (2.0 * l);
        let y = (self.b * self.b - x * x).max(0.0).sqrt();
        let (ux, us) = (dx / l, ds / l);
        let (cx, cs) = (bx + x * ux - y * us, bs + x * us + y * ux);
        let phi2 = atan2(cs - bs, cx - bx);
        let phi3 = atan2(cs, cx - self.d);
        (phi2, phi3)
    }

    /// `(dφ2/dφ1, dφ3/dφ1)`.
    pub fn rates(&self, phi1: f64) -> (f64, f64) {
        let (p2, p3) = self.angles(phi1);
        // a u'(φ1) + b u'(φ2) φ2' = c u'(φ3) φ3', u'(φ) = (−sin φ, cos φ)
        let (r1, r2) = (-self.a * -sin(phi1), -self.a * cos(phi1));
        let (a11, a12, a21, a22) = (
            self.b * -sin(p2),
            -self.c * -sin(p3),
            self.b * cos(p2),
            -self.c * cos(p3),
        );
        let det = a11 * a22 - a12 * a21;
        ((r1 * a22 - a12 * r2) / det, (a11 * r2 - a21 * r1) / det)
    }

    /// Joint coordinates for crank angle `φ1`.
    pub fn qpos(&self, phi1: f64) -> [f64; 3] {
        let (p20, p30) = self.angles(self.phi1_0);
        let (p2, p3) = self.angles(phi1);
        [
            phi1 - self.phi1_0,
            (p2 - phi1) - (p20 - self.phi1_0),
            p3 - p30,
        ]
    }

    /// `dV/dφ1` of gravity `g` (positive down).
    pub fn dpotential(&self, phi1: f64, g: f64) -> f64 {
        let (p2, p3) = self.angles(phi1);
        let (r2, r3) = self.rates(phi1);
        let ds = self.mass[0] * 0.5 * self.a * cos(phi1)
            + self.mass[1] * (self.a * cos(phi1) + 0.5 * self.b * cos(p2) * r2)
            + self.mass[2] * 0.5 * self.c * cos(p3) * r3;
        // z = −s, V = Σ m g z
        -g * ds
    }

    pub fn model(&self, integrator: &str, timestep: f64, gravity: f64) -> Result<Model> {
        let (p2, p3) = self.angles(self.phi1_0);
        let link = |name: &str, len: f64, mass: f64| {
            format!(
                r#"<geom name="{name}" type="capsule" fromto="0 0 0 {len} 0 0" size="0.01" mass="{mass}"/>"#
            )
        };
        let xml = format!(
            r#"<mujoco model="fourbar"><compiler angle="radian"/>
<option timestep="{timestep}" gravity="0 0 -{gravity}" integrator="{integrator}"/>
<worldbody>
  <body name="crank" euler="0 {e1} 0"><joint name="crank" type="hinge" axis="0 1 0"/>{l1}
    <body name="coupler" pos="{a} 0 0" euler="0 {e2} 0"><joint name="coupler" type="hinge" axis="0 1 0"/>{l2}</body>
  </body>
  <body name="rocker" pos="{d} 0 0" euler="0 {e3} 0"><joint name="rocker" type="hinge" axis="0 1 0"/>{l3}</body>
</worldbody></mujoco>"#,
            e1 = self.phi1_0,
            e2 = p2 - self.phi1_0,
            e3 = p3,
            a = self.a,
            d = self.d,
            l1 = link("crank", self.a, self.mass[0]),
            l2 = link("coupler", self.b, self.mass[1]),
            l3 = link("rocker", self.c, self.mass[2]),
        );
        let mut m = mjcf::load_str(&xml)?;
        let (cpl, rck) = (
            m.body_id("coupler").unwrap_or(0),
            m.body_id("rocker").unwrap_or(0),
        );
        let cw = [self.d + self.c * cos(p3), 0.0, -(self.c * sin(p3))];
        let con = Constraint::connect(&m, "loop", cpl, rck, &cw);
        m.add_constraint(con)?;
        Ok(m)
    }
}

/// Slider-crank: crank `r` about the origin, rod `l`, slider on the x axis (slide joint),
/// closed by a connect constraint at the slider pin. Joints: crank (0), rod relative to crank
/// (1), slider (2).
#[derive(Clone, Copy, Debug)]
pub struct SliderCrank {
    pub r: f64,
    pub l: f64,
    pub mass: [f64; 3],
    pub phi0: f64,
}

impl SliderCrank {
    pub fn standard() -> SliderCrank {
        SliderCrank {
            r: 0.08,
            l: 0.25,
            mass: [0.3, 0.5, 1.2],
            phi0: 0.5,
        }
    }

    /// Slider position `x(φ) = r cos φ + sqrt(l² − r² sin² φ)` and rod angle.
    pub fn slider_x(&self, phi: f64) -> f64 {
        self.r * cos(phi) + (self.l * self.l - self.r * self.r * sin(phi) * sin(phi)).sqrt()
    }

    pub fn dx_dphi(&self, phi: f64) -> f64 {
        let (s, c) = (sin(phi), cos(phi));
        -self.r * s - self.r * self.r * s * c / (self.l * self.l - self.r * self.r * s * s).sqrt()
    }

    pub fn model(&self, integrator: &str, timestep: f64, gravity: f64) -> Result<Model> {
        let x0 = self.slider_x(self.phi0);
        let (bx, bs) = (self.r * cos(self.phi0), self.r * sin(self.phi0));
        let rod = atan2(-bs, x0 - bx);
        let xml = format!(
            r#"<mujoco model="slidercrank"><compiler angle="radian"/>
<option timestep="{timestep}" gravity="0 0 -{gravity}" integrator="{integrator}"/>
<worldbody>
  <body name="crank" euler="0 {e1} 0"><joint name="crank" type="hinge" axis="0 1 0"/>
    <geom type="capsule" fromto="0 0 0 {r} 0 0" size="0.01" mass="{m0}"/>
    <body name="rod" pos="{r} 0 0" euler="0 {e2} 0"><joint name="rod" type="hinge" axis="0 1 0"/>
      <geom type="capsule" fromto="0 0 0 {l} 0 0" size="0.01" mass="{m1}"/></body>
  </body>
  <body name="slider" pos="{x0} 0 0"><joint name="slide" type="slide" axis="1 0 0"/>
    <geom type="box" size="0.02 0.02 0.02" mass="{m2}"/></body>
</worldbody></mujoco>"#,
            e1 = self.phi0,
            e2 = rod - self.phi0,
            r = self.r,
            l = self.l,
            m0 = self.mass[0],
            m1 = self.mass[1],
            m2 = self.mass[2],
        );
        let mut m = mjcf::load_str(&xml)?;
        let (rod_b, sl) = (
            m.body_id("rod").unwrap_or(0),
            m.body_id("slider").unwrap_or(0),
        );
        let con = Constraint::connect(&m, "pin", rod_b, sl, &[x0, 0.0, 0.0]);
        m.add_constraint(con)?;
        Ok(m)
    }
}

/// Two hinges about z with inertias `ia`, `ib` (one coupling between them, added by the
/// caller), optionally with a slide joint instead of `a` for racks and screws.
pub fn pair_model(
    a_slide: bool,
    ia: f64,
    ib: f64,
    integrator: &str,
    timestep: f64,
) -> Result<Model> {
    let ja = if a_slide {
        r#"<joint name="a" type="slide" axis="1 0 0"/>"#
    } else {
        r#"<joint name="a" type="hinge" axis="0 0 1"/>"#
    };
    let xml = format!(
        r#"<mujoco model="pair"><option timestep="{timestep}" gravity="0 0 0" integrator="{integrator}"/>
<worldbody>
  <body name="a">{ja}<inertial pos="0 0 0" mass="{ia}" diaginertia="{ia} {ia} {ia}"/></body>
  <body name="b" pos="0.3 0 0"><joint name="b" type="hinge" axis="0 0 1"/><inertial pos="0 0 0" mass="1" diaginertia="{ib} {ib} {ib}"/></body>
</worldbody></mujoco>"#
    );
    mjcf::load_str(&xml)
}

/// Cam (hinge about z, joint 0) driving a follower (slide along z, joint 1) through a lift
/// table; gravity along −z.
pub fn cam_model(
    table: CamTable,
    cam_inertia: f64,
    follower_mass: f64,
    integrator: &str,
    timestep: f64,
) -> Result<Model> {
    let xml = format!(
        r#"<mujoco model="cam"><option timestep="{timestep}" gravity="0 0 -9.81" integrator="{integrator}"/>
<worldbody>
  <body name="cam"><joint name="cam" type="hinge" axis="0 0 1"/><inertial pos="0 0 0" mass="1" diaginertia="{cam_inertia} {cam_inertia} {cam_inertia}"/></body>
  <body name="follower" pos="0.2 0 0"><joint name="lift" type="slide" axis="0 0 1"/><inertial pos="0 0 0" mass="{follower_mass}" diaginertia="0.001 0.001 0.001"/></body>
</worldbody></mujoco>"#
    );
    let mut m = mjcf::load_str(&xml)?;
    m.add_constraint(Constraint::coupling(
        "cam",
        1,
        Some(0),
        Coupling::Cam(table),
    ))?;
    Ok(m)
}

/// A smooth lift profile sampled at `n` points: `h (1 − cos θ)/2 + 0.1 h sin 2θ`.
pub fn cam_table(h: f64, n: usize) -> Result<CamTable> {
    let v = (0..n)
        .map(|i| {
            let t = 2.0 * PI * i as f64 / n as f64;
            h * (1.0 - cos(t)) / 2.0 + 0.1 * h * sin(2.0 * t)
        })
        .collect();
    CamTable::periodic(v, 2.0 * PI)
}

/// Hooke (Cardan) joint between an input shaft along x and an output shaft at angle `beta`
/// in the x–y plane. Joints: input (0), cross about the input yoke pin z (1), output (2).
/// With the input yoke pin along z at θ1 = 0, `tan θ2 = cos β tan θ1`.
pub fn hooke_model(beta: f64, integrator: &str, timestep: f64) -> Result<Model> {
    let (cb, sb) = (cos(beta), sin(beta));
    let xml = format!(
        r#"<mujoco model="hooke"><compiler angle="radian"/>
<option timestep="{timestep}" gravity="0 0 0" integrator="{integrator}"/>
<worldbody>
  <body name="in"><joint name="in" type="hinge" axis="1 0 0"/>
    <geom type="capsule" fromto="-0.3 0 0 -0.02 0 0" size="0.015" mass="0.5"/>
    <body name="cross"><joint name="cross" type="hinge" axis="0 0 1"/>
      <inertial pos="0 0 0" mass="0.05" diaginertia="2e-5 2e-5 2e-5"/></body>
  </body>
  <body name="out"><joint name="out" type="hinge" axis="{cb} {sb} 0"/>
    <geom type="capsule" fromto="{x0} {y0} 0 {x1} {y1} 0" size="0.015" mass="0.7"/></body>
</worldbody></mujoco>"#,
        x0 = 0.02 * cb,
        y0 = 0.02 * sb,
        x1 = 0.3 * cb,
        y1 = 0.3 * sb,
    );
    let mut m = mjcf::load_str(&xml)?;
    let (cross, out) = (
        m.body_id("cross").unwrap_or(0),
        m.body_id("out").unwrap_or(0),
    );
    let con = Constraint::hinge(&m, "cardan", cross, out, &[0.0, 0.0, 0.0], &[-sb, cb, 0.0]);
    m.add_constraint(con)?;
    Ok(m)
}

/// Output angle of the Hooke joint, continuous with the input angle.
pub fn hooke_output(beta: f64, theta1: f64) -> f64 {
    let f = atan2(cos(beta) * sin(theta1), cos(theta1));
    let mut dif = f - theta1;
    dif -= 2.0 * PI * (dif / (2.0 * PI)).round();
    theta1 + dif
}
