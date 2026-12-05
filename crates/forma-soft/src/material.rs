//! Materials from measured data, with their sources.
//!
//! Fabric constants come from Kawabata (KES-F) measurements and are converted to the model's
//! units here, in code, so every number can be traced:
//!
//! * stretch (N/m): KES `EMT` is the strain (%) at 500 gf/cm, so the secant stiffness is
//!   `k = 490.33 N/m / (EMT/100)` per direction;
//! * shear (N/m per radian of shear angle): KES `G` is in gf/cm per degree, so
//!   `k_s = G · 0.980665 · 180/π`;
//! * bending rigidity (N·m): KES `B` is in gf·cm²/cm, so `B · 9.80665e-5`;
//! * friction: KES `MIU` (mean coefficient, warp/weft averaged) is used as the kinetic
//!   coefficient.
//!
//! Source of the five fabrics: HAPTEX deliverable D3.1 "First set of measurements"
//! (Tampere University of Technology / MIRALab, IST-6549), Tables 2–5 and 7, read 2026-12-05 at
//! <https://www.academia.edu/76019076/First_set_of_measurements>. Sample numbers below are the
//! deliverable's. Values that are not measured there are marked `estimated` with the reason.

/// Where a constant came from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Converted from a measured value in the cited table.
    Measured,
    /// A modelling assumption; the reason is in the field's documentation.
    Estimated,
}

/// Thin-shell fabric (or sheet) material, orthotropic in warp (u) and weft (v).
#[derive(Clone, Debug)]
pub struct Fabric {
    pub name: &'static str,
    /// kg/m².
    pub areal_density: f64,
    /// Membrane stiffness per unit width along warp and weft (N/m).
    pub stretch_u: f64,
    pub stretch_v: f64,
    /// In-plane shear stiffness (N/m per radian).
    pub shear: f64,
    /// Bending rigidity for curvature along warp and along weft (N·m).
    pub bend_u: f64,
    pub bend_v: f64,
    /// Coulomb friction against other bodies and itself.
    pub friction_kinetic: f64,
    pub friction_static: f64,
    /// Collision thickness (m): half of it on each side of the mid-surface.
    pub thickness: f64,
    /// Damping ratio of the bending response, from the KES bending hysteresis 2HB
    /// (see [`Fabric::bend_damping_ratio_from_kes`]).
    pub bend_damping_ratio: f64,
    /// Damping ratio of the in-plane response (stretch and shear) from the shear hysteresis.
    pub membrane_damping_ratio: f64,
    /// Short citation.
    pub source: &'static str,
    /// Which constants are measured and which estimated.
    pub stretch_source: Source,
    pub bend_source: Source,
    pub friction_static_source: Source,
}

/// Unit conversions from KES-F values.
pub mod kes {
    /// gf in newtons.
    pub const GF: f64 = 9.80665e-3;
    /// Secant membrane stiffness (N/m) from EMT (%), the strain at 500 gf/cm.
    pub fn stretch_from_emt(emt_percent: f64) -> f64 {
        500.0 * GF / 0.01 / (emt_percent / 100.0)
    }
    /// Shear stiffness (N/m per rad) from G (gf/cm per degree).
    pub fn shear_from_g(g: f64) -> f64 {
        g * GF / 0.01 * 180.0 / std::f64::consts::PI
    }
    /// Bending rigidity (N·m) from B (gf·cm²/cm).
    pub fn bend_from_b(b: f64) -> f64 {
        b * GF * 1e-4 / 1e-2
    }
}

impl Fabric {
    /// Loss estimate from KES bending hysteresis: the loop of width 2HB over the KES curvature
    /// range ±2.5 cm⁻¹ dissipates W ≈ 2HB · 5 cm⁻¹ per cycle against a peak stored energy
    /// U = ½ B (2.5)²; the loss factor is η = W / (2π U) and the equivalent viscous damping ratio
    /// is ξ = η / 2. Applied as Rayleigh damping at the fabric's own bending frequency.
    pub fn bend_damping_ratio_from_kes(b: f64, two_hb: f64) -> f64 {
        let w = two_hb * 5.0;
        let u = 0.5 * b * 2.5 * 2.5;
        0.5 * w / (std::f64::consts::TAU * u)
    }

    /// Shirt cotton, 100 % CO combined twill, 120 g/m², 0.61 mm (HAPTEX sample 2).
    pub fn cotton() -> Fabric {
        Fabric {
            name: "cotton",
            areal_density: 0.120,
            stretch_u: kes::stretch_from_emt(5.874),
            stretch_v: kes::stretch_from_emt(5.608),
            shear: kes::shear_from_g(0.5 * (0.367 + 0.321)),
            bend_u: kes::bend_from_b(0.057),
            bend_v: kes::bend_from_b(0.033),
            friction_kinetic: 0.5 * (0.149 + 0.179),
            friction_static: 1.2 * 0.5 * (0.149 + 0.179),
            thickness: 0.61e-3,
            bend_damping_ratio: Fabric::bend_damping_ratio_from_kes(0.045, 0.035),
            membrane_damping_ratio: 0.05,
            source: "HAPTEX D3.1 sample 2 (KES-F): EMT 5.874/5.608 %, G 0.367/0.321, B 0.057/0.033, 2HB 0.041/0.029, MIU 0.149/0.179",
            stretch_source: Source::Measured,
            bend_source: Source::Measured,
            friction_static_source: Source::Estimated,
        }
    }

    /// Denim, 100 % CO twill, 380 g/m², 1.60 mm (HAPTEX sample 1).
    pub fn denim() -> Fabric {
        Fabric {
            name: "denim",
            areal_density: 0.380,
            stretch_u: kes::stretch_from_emt(11.727),
            stretch_v: kes::stretch_from_emt(5.949),
            shear: kes::shear_from_g(0.5 * (1.822 + 1.750)),
            bend_u: kes::bend_from_b(0.395),
            bend_v: kes::bend_from_b(0.171),
            friction_kinetic: 0.5 * (0.217 + 0.234),
            friction_static: 1.2 * 0.5 * (0.217 + 0.234),
            thickness: 1.60e-3,
            bend_damping_ratio: Fabric::bend_damping_ratio_from_kes(0.283, 0.221),
            membrane_damping_ratio: 0.05,
            source: "HAPTEX D3.1 sample 1 (KES-F): EMT 11.727/5.949 %, G 1.822/1.750, B 0.395/0.171, 2HB 0.283/0.159, MIU 0.217/0.234",
            stretch_source: Source::Measured,
            bend_source: Source::Measured,
            friction_static_source: Source::Estimated,
        }
    }

    /// Silk, 100 % SE plain weave, 15 g/m², 0.10 mm (HAPTEX sample 7).
    pub fn silk() -> Fabric {
        Fabric {
            name: "silk",
            areal_density: 0.015,
            stretch_u: kes::stretch_from_emt(1.404),
            stretch_v: kes::stretch_from_emt(3.339),
            shear: kes::shear_from_g(0.179),
            bend_u: kes::bend_from_b(0.014),
            bend_v: kes::bend_from_b(0.007),
            friction_kinetic: 0.5 * (0.137 + 0.140),
            friction_static: 1.2 * 0.5 * (0.137 + 0.140),
            thickness: 0.10e-3,
            bend_damping_ratio: Fabric::bend_damping_ratio_from_kes(0.0105, 0.005),
            membrane_damping_ratio: 0.05,
            source: "HAPTEX D3.1 sample 7 (KES-F): EMT 1.404/3.339 %, G 0.179/0.179, B 0.014/0.007, 2HB 0.006/0.004, MIU 0.137/0.140",
            stretch_source: Source::Measured,
            bend_source: Source::Measured,
            friction_static_source: Source::Estimated,
        }
    }

    /// Wool gabardine, 100 % WO twill, 175 g/m², 0.55 mm (HAPTEX sample 5).
    pub fn wool() -> Fabric {
        Fabric {
            name: "wool",
            areal_density: 0.175,
            stretch_u: kes::stretch_from_emt(4.614),
            stretch_v: kes::stretch_from_emt(5.741),
            shear: kes::shear_from_g(0.5 * (0.588 + 0.545)),
            bend_u: kes::bend_from_b(0.073),
            bend_v: kes::bend_from_b(0.063),
            friction_kinetic: 0.5 * (0.146 + 0.128),
            friction_static: 1.2 * 0.5 * (0.146 + 0.128),
            thickness: 0.55e-3,
            bend_damping_ratio: Fabric::bend_damping_ratio_from_kes(0.068, 0.0175),
            membrane_damping_ratio: 0.05,
            source: "HAPTEX D3.1 sample 5 (KES-F): EMT 4.614/5.741 %, G 0.588/0.545, B 0.073/0.063, 2HB 0.018/0.017, MIU 0.146/0.128",
            stretch_source: Source::Measured,
            bend_source: Source::Measured,
            friction_static_source: Source::Estimated,
        }
    }

    /// Canvas: jute plain weave (hessian), 300 g/m², 1.44 mm (HAPTEX sample 10). The
    /// deliverable has no cotton duck; hessian is the closest coarse canvas it measured.
    pub fn canvas() -> Fabric {
        Fabric {
            name: "canvas",
            areal_density: 0.300,
            stretch_u: kes::stretch_from_emt(1.439),
            stretch_v: kes::stretch_from_emt(0.963),
            shear: kes::shear_from_g(0.5 * (2.516 + 2.203)),
            bend_u: kes::bend_from_b(2.725),
            bend_v: kes::bend_from_b(6.479),
            friction_kinetic: 0.5 * (0.171 + 0.163),
            friction_static: 1.2 * 0.5 * (0.171 + 0.163),
            thickness: 1.44e-3,
            bend_damping_ratio: Fabric::bend_damping_ratio_from_kes(4.6, 3.98),
            membrane_damping_ratio: 0.05,
            source: "HAPTEX D3.1 sample 10 (KES-F): EMT 1.439/0.963 %, G 2.516/2.203, B 2.725/6.479, 2HB 1.715/6.249, MIU 0.171/0.163",
            stretch_source: Source::Measured,
            bend_source: Source::Measured,
            friction_static_source: Source::Estimated,
        }
    }

    /// Polyester plain weave, 90 g/m², 0.20 mm (HAPTEX sample 29, "woven outdoor leisure
    /// wear fabric"; the engine's `polyester` covers flags and banners).
    pub fn polyester() -> Fabric {
        Fabric {
            name: "polyester",
            areal_density: 0.090,
            stretch_u: kes::stretch_from_emt(1.977),
            stretch_v: kes::stretch_from_emt(1.882),
            shear: kes::shear_from_g(0.5 * (2.315 + 2.328)),
            bend_u: kes::bend_from_b(0.027),
            bend_v: kes::bend_from_b(0.046),
            friction_kinetic: 0.5 * (0.145 + 0.142),
            friction_static: 1.2 * 0.5 * (0.145 + 0.142),
            thickness: 0.20e-3,
            bend_damping_ratio: Fabric::bend_damping_ratio_from_kes(0.0365, 0.0235),
            membrane_damping_ratio: 0.05,
            source: "HAPTEX D3.1 sample 29 (KES-F): EMT 1.977/1.882 %, G 2.315/2.328, B 0.027/0.046, 2HB 0.015/0.032, MIU 0.145/0.142",
            stretch_source: Source::Measured,
            bend_source: Source::Measured,
            friction_static_source: Source::Estimated,
        }
    }

    /// Natural-rubber sheet, 1 mm: small-strain Young's modulus 1.5 MPa and density 930 kg/m³
    /// (textbook values for unfilled natural rubber, e.g. A. N. Gent, *Engineering with Rubber*,
    /// 3rd ed., ch. 1 — not re-measured here). Plate rigidity E t³ / (12 (1 − ν²)) with ν = 0.5;
    /// the membrane model has ν = 0 (no lateral contraction), stated as a limitation.
    pub fn rubber_sheet() -> Fabric {
        let (e, t) = (1.5e6, 1.0e-3);
        Fabric {
            name: "rubber_sheet",
            areal_density: 930.0 * t,
            stretch_u: e * t,
            stretch_v: e * t,
            shear: e / 3.0 * t,
            bend_u: e * t * t * t / (12.0 * 0.75),
            bend_v: e * t * t * t / (12.0 * 0.75),
            friction_kinetic: 0.8,
            friction_static: 1.0,
            thickness: t,
            bend_damping_ratio: 0.02,
            membrane_damping_ratio: 0.02,
            source: "textbook unfilled natural rubber: E = 1.5 MPa, 930 kg/m³ (Gent, Engineering with Rubber); friction estimated",
            stretch_source: Source::Estimated,
            bend_source: Source::Estimated,
            friction_static_source: Source::Estimated,
        }
    }

    /// All named fabrics.
    pub fn all() -> Vec<Fabric> {
        vec![
            Fabric::cotton(),
            Fabric::denim(),
            Fabric::silk(),
            Fabric::wool(),
            Fabric::canvas(),
            Fabric::polyester(),
            Fabric::rubber_sheet(),
        ]
    }

    /// By the engine's material name (`world/soft_materials.rs`) or one of this table's.
    pub fn by_name(name: &str) -> Option<Fabric> {
        Fabric::all().into_iter().find(|f| f.name == name)
    }

    /// Peirce bending length c = (B / (W g))^(1/3) (m) along warp, for checks against
    /// cantilever data (ASTM D1388).
    pub fn bending_length_u(&self, g: f64) -> f64 {
        (self.bend_u / (self.areal_density * g)).cbrt()
    }
}

/// Rope / rod material.
#[derive(Clone, Debug)]
pub struct Rope {
    pub name: &'static str,
    /// kg/m.
    pub linear_density: f64,
    /// Axial stiffness EA (N).
    pub ea: f64,
    /// Bending stiffness EI (N·m²).
    pub ei: f64,
    /// Torsional stiffness GJ (N·m²).
    pub gj: f64,
    /// m.
    pub radius: f64,
    pub friction_kinetic: f64,
    pub friction_static: f64,
    pub damping_ratio: f64,
    pub source: &'static str,
}

impl Rope {
    /// 10 mm polyester double braid: 8.0 kg/100 m, breaking force 2,825 kgf, 3 % elongation at
    /// 20 % of breaking strength (Langman Rope "Hamilton" data sheet, read 2026-12-05,
    /// <https://www.langmantouw.nl/en/product/hamilton/>), so EA (secant) = 0.2 · 2825 · g / 0.03.
    /// Fibre-on-surface friction 0.12–0.15 (Cortland polyester double braid tech sheet); the
    /// mean is used. EI and GJ are not on any data sheet: estimated as a loose fibre bundle,
    /// 1 % of the solid-section value of polyester (E = 2 GPa effective, I = π r⁴ / 4).
    pub fn polyester_10mm() -> Rope {
        let r: f64 = 0.005;
        let i_solid = std::f64::consts::PI * r.powi(4) / 4.0;
        Rope {
            name: "rope",
            linear_density: 0.080,
            ea: 0.2 * 2825.0 * 9.80665 / 0.03,
            ei: 0.01 * 2.0e9 * i_solid,
            gj: 0.01 * 2.0e9 / 2.6 * 2.0 * i_solid,
            radius: r,
            friction_kinetic: 0.135,
            friction_static: 0.16,
            damping_ratio: 0.02,
            source: "Langman Hamilton 10 mm polyester double braid (mass, EA); Cortland (friction); EI, GJ, damping estimated",
        }
    }
}

impl Rope {
    /// 10 mm three-strand nylon: average break load 2,400 kgf and ≈20 % stretch at 50 % of it
    /// (Marlow 3-strand nylon 10 mm product page), 6.3 kg/100 m (Donaghys polyester & nylon
    /// fact sheet, Feb 2024), so EA (secant) = 0.5 · 2400 · g / 0.20. The engine's
    /// `nylon_rope`. Friction, EI, GJ, damping estimated as for polyester.
    pub fn nylon_10mm() -> Rope {
        Rope {
            name: "nylon_rope",
            linear_density: 0.063,
            ea: 0.5 * 2400.0 * 9.80665 / 0.20,
            ..Rope::polyester_10mm()
        }
    }

    /// 10 mm three-strand manila (the engine's `hemp_rope`): 4 % elongation at 20 % of the
    /// breaking strength (Langman Rope "Manila" product page), breaking force 6.23 kN and
    /// 6.8 kg/100 m (Donaghys NZ manila fact sheet, Feb 2024; Langman weight table), so
    /// EA = 0.2 · 6230 / 0.04. Friction, EI, GJ, damping estimated.
    pub fn hemp_10mm() -> Rope {
        Rope {
            name: "hemp_rope",
            linear_density: 0.068,
            ea: 0.2 * 6230.0 / 0.04,
            friction_kinetic: 0.3,
            friction_static: 0.35,
            ..Rope::polyester_10mm()
        }
    }

    /// By name: `nylon_rope`, `hemp_rope`, or `rope` (polyester double braid).
    pub fn by_name(name: &str) -> Option<Rope> {
        match name {
            "nylon_rope" => Some(Rope::nylon_10mm()),
            "hemp_rope" => Some(Rope::hemp_10mm()),
            "rope" | "polyester_rope" => Some(Rope::polyester_10mm()),
            _ => None,
        }
    }
}

/// Isotropic solid for tetrahedral soft bodies.
#[derive(Clone, Debug)]
pub struct Solid {
    pub name: &'static str,
    /// kg/m³.
    pub density: f64,
    pub young: f64,
    pub poisson: f64,
    pub friction_kinetic: f64,
    pub friction_static: f64,
    pub damping_ratio: f64,
    pub source: &'static str,
}

impl Solid {
    /// Rubber as the engine's table has it (`rubber`: 1100 kg/m³, E 1.5 MPa, ν 0.45; source
    /// there: Engineering ToolBox), friction estimated.
    pub fn rubber() -> Solid {
        Solid {
            name: "rubber",
            density: 1100.0,
            young: 1.5e6,
            poisson: 0.45,
            friction_kinetic: 0.8,
            friction_static: 1.0,
            damping_ratio: 0.02,
            source: "engine table `rubber` (Engineering ToolBox); friction estimated",
        }
    }
    /// Polyurethane foam as the engine's table has it (`foam`: 30 kg/m³, E 50 kPa, ν 0.3).
    pub fn foam() -> Solid {
        Solid {
            name: "foam",
            density: 30.0,
            young: 5.0e4,
            poisson: 0.3,
            friction_kinetic: 0.6,
            friction_static: 0.8,
            damping_ratio: 0.1,
            source: "engine table `foam` (Engineering ToolBox); friction and damping estimated",
        }
    }
    /// Lamé parameters.
    pub fn lame(&self) -> (f64, f64) {
        let (e, nu) = (self.young, self.poisson);
        let mu = e / (2.0 * (1.0 + nu));
        let la = e * nu / ((1.0 + nu) * (1.0 - 2.0 * nu));
        (mu, la)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversions() {
        // 500 gf/cm at 5 % strain
        assert!((kes::stretch_from_emt(5.0) - 9806.65).abs() < 1e-6);
        // 1 gf/cm/deg = 56.19 N/m/rad
        assert!((kes::shear_from_g(1.0) - 56.1884).abs() < 1e-3);
        assert!((kes::bend_from_b(1.0) - 9.80665e-5).abs() < 1e-15);
    }

    #[test]
    fn cotton_bending_length_is_plausible() {
        // Peirce bending length of shirting is 1–3 cm.
        let c = Fabric::cotton().bending_length_u(9.80665);
        assert!(c > 0.01 && c < 0.03, "{c}");
    }
}
