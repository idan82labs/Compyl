//! Mass properties handed to the engine.
//!
//! The engine never computes mass, centre of mass or inertia itself: every dynamic body gets
//! exactly the values in [`crate::types::Body::mass`]. The inertia tensor is diagonalised here
//! with cyclic Jacobi rotations, which use only `+ − × ÷ √` (all correctly rounded), so the
//! principal frame is bit-identical on every IEEE-754 platform. The engine's own eigen-solver
//! calls platform trig and was measured to diverge by 1 ULP between native and WASM (R4 §2 vi).

use rapier3d_f64::prelude::MassProperties;

use crate::math::{Quat, M3, V3};
use crate::types::MassProps;
use crate::{Result, WorldError};

/// Eigen-decomposition of a symmetric 3×3 matrix: `(eigenvalues, eigenvectors as columns)`.
/// The eigenvector frame is made right-handed.
pub fn jacobi_eigen3(m: &M3) -> ([f64; 3], [[f64; 3]; 3]) {
    let c = m.to_cols_array_2d(); // c[col][row]
                                  // Symmetrise defensively: a[r][c].
    let mut a = [[0.0f64; 3]; 3];
    for (r, row) in a.iter_mut().enumerate() {
        for (k, v) in row.iter_mut().enumerate() {
            *v = 0.5 * (c[k][r] + c[r][k]);
        }
    }
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _sweep in 0..64 {
        let off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
        if off == 0.0 {
            break;
        }
        for &(p, q) in &[(0usize, 1usize), (0, 2), (1, 2)] {
            if a[p][q] == 0.0 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let sign = if theta < 0.0 { -1.0 } else { 1.0 };
            let t = sign / (theta.abs() + (theta * theta + 1.0).sqrt());
            let cs = 1.0 / (t * t + 1.0).sqrt();
            let sn = t * cs;
            for row in a.iter_mut() {
                let (akp, akq) = (row[p], row[q]);
                row[p] = cs * akp - sn * akq;
                row[q] = sn * akp + cs * akq;
            }
            let (rp, rq) = (a[p], a[q]);
            for k in 0..3 {
                a[p][k] = cs * rp[k] - sn * rq[k];
                a[q][k] = sn * rp[k] + cs * rq[k];
            }
            for row in v.iter_mut() {
                let (vkp, vkq) = (row[p], row[q]);
                row[p] = cs * vkp - sn * vkq;
                row[q] = sn * vkp + cs * vkq;
            }
        }
    }
    let det = v[0][0] * (v[1][1] * v[2][2] - v[1][2] * v[2][1])
        - v[0][1] * (v[1][0] * v[2][2] - v[1][2] * v[2][0])
        + v[0][2] * (v[1][0] * v[2][1] - v[1][1] * v[2][0]);
    if det < 0.0 {
        for row in v.iter_mut() {
            row[2] = -row[2];
        }
    }
    ([a[0][0], a[1][1], a[2][2]], v)
}

/// Engine mass properties from our own [`MassProps`]. Fails on non-positive mass or a
/// non-positive-definite inertia tensor.
pub fn engine_mass_props(name: &str, mp: &MassProps) -> Result<MassProperties> {
    if !(mp.mass.is_finite() && mp.mass > 0.0) {
        return Err(WorldError::Invalid(format!(
            "dynamic body '{name}' needs a positive mass, got {}",
            mp.mass
        )));
    }
    let (ev, v) = jacobi_eigen3(&mp.inertia_local);
    if ev.iter().any(|&e| !(e.is_finite() && e > 0.0)) {
        return Err(WorldError::Invalid(format!(
            "dynamic body '{name}' has a non-positive-definite inertia tensor (eigenvalues {ev:?})"
        )));
    }
    let cols = M3::from_cols(
        V3::new(v[0][0], v[1][0], v[2][0]),
        V3::new(v[0][1], v[1][1], v[2][1]),
        V3::new(v[0][2], v[1][2], v[2][2]),
    );
    let frame = Quat::from_mat3(&cols).normalize();
    Ok(MassProperties::with_principal_inertia_frame(
        mp.com_local,
        mp.mass,
        V3::new(ev[0], ev[1], ev[2]),
        frame,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn jacobi_reconstructs_a_full_tensor() {
        let m = M3::from_cols(
            V3::new(4.0, 1.0, 0.5),
            V3::new(1.0, 3.0, 0.25),
            V3::new(0.5, 0.25, 2.0),
        );
        let (ev, v) = jacobi_eigen3(&m);
        let r = M3::from_cols(
            V3::new(v[0][0], v[1][0], v[2][0]),
            V3::new(v[0][1], v[1][1], v[2][1]),
            V3::new(v[0][2], v[1][2], v[2][2]),
        );
        let back = r * M3::from_diagonal(V3::new(ev[0], ev[1], ev[2])) * r.transpose();
        let d = back - m;
        let err: f64 = d.to_cols_array().iter().map(|x| x.abs()).sum();
        assert!(err < 1e-12, "reconstruction error {err}");
        assert!(r.determinant() > 0.0);
    }
}
