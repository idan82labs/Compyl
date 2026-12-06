//! Temporal-coherence gate of contact manifolds: a resting and a sliding stack of three boxes
//! on a plane, posed kinematically for 10⁴ steps (no dynamics, so the gate measures the
//! collision layer alone).
//!
//! * resting: nominal stack with 1e-4 m penetration at each interface; every step every box
//!   gets independent noise (translation σ = 1e-6 m, rotation σ = 1e-5 rad);
//! * sliding: the bottom box slides on the plane at 1 m/s, the middle box oscillates ±3 cm
//!   on it (period 2 s), the top box yaws one full turn over the run; same noise.
//!
//! For each interface and step the manifold points are expressed in the lower body's frame;
//! the jump is the Hausdorff distance between consecutive point sets. A step flickers when the
//! jump exceeds `10 b + 1e-9 m`, where `b = |Δt| + |Δθ| (r1 + r2)` bounds how far any material
//! point of the upper body moved relative to the lower one (r: bounding radii). Count changes
//! are reported separately.

use forma_collide::collider::{narrow_shapes, MAX_CONTACT_PAIR};
use forma_collide::math::{axis_angle_quat, mul_mtv, mul_quat, norm, quat2mat, sub, M3, V3};
use forma_collide::patch::ManifoldMode;
use forma_collide::{CollideOptions, PreContact, Shape};

struct Rng(u64);
impl Rng {
    fn gauss(&mut self) -> f64 {
        let mut u = || {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            ((self.0 >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        let (a, b) = (u(), u());
        (-2.0 * a.ln()).sqrt() * (2.0 * std::f64::consts::PI * b).cos()
    }
}

#[derive(Default)]
pub struct Stats {
    pub steps: usize,
    pub flicker: usize,
    pub count_changes: usize,
    pub max_ratio: f64,
    pub max_jump: f64,
    pub points: usize,
}

/// Rotation angle of `a^T b`.
fn rel_angle(a: &M3, b: &M3) -> f64 {
    let mut tr = 0.0;
    for i in 0..3 {
        for k in 0..3 {
            tr += a[3 * k + i] * b[3 * k + i];
        }
    }
    ((tr - 1.0) * 0.5).clamp(-1.0, 1.0).acos()
}

fn hausdorff(a: &[V3], b: &[V3]) -> f64 {
    let d = |p: &V3, s: &[V3]| {
        s.iter()
            .map(|q| norm(&sub(p, q)))
            .fold(f64::INFINITY, f64::min)
    };
    let x = a.iter().map(|p| d(p, b)).fold(0.0, f64::max);
    let y = b.iter().map(|p| d(p, a)).fold(0.0, f64::max);
    x.max(y)
}

/// Run one scenario; returns per-interface statistics (plane–box0, box0–box1, box1–box2).
pub fn run(sliding: bool, mode: ManifoldMode, steps: usize) -> [Stats; 3] {
    let half = [[0.2, 0.15, 0.05], [0.12, 0.1, 0.04], [0.08, 0.06, 0.03]];
    let shapes: Vec<Shape> = half.iter().map(|h| Shape::Box { half: *h }).collect();
    let plane = Shape::Plane;
    let pen = 1e-4;
    let opts = CollideOptions {
        manifold: mode,
        ..CollideOptions::default()
    };
    let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
    let dt = 1e-3;
    let mut stats: [Stats; 3] = Default::default();
    let mut prev: [Option<(Vec<V3>, V3, M3)>; 3] = [None, None, None];
    let mut con = vec![PreContact::default(); MAX_CONTACT_PAIR];
    for k in 0..steps {
        let t = k as f64 * dt;
        // nominal poses
        let mut z = half[0][2] - pen;
        let mut pos = [[0.0; 3]; 3];
        let mut quat = [[1.0, 0.0, 0.0, 0.0]; 3];
        for (i, h) in half.iter().enumerate() {
            if i > 0 {
                z += half[i - 1][2] + h[2] - pen;
            }
            pos[i] = [0.0, 0.0, z];
        }
        if sliding {
            pos[0][0] += 1.0 * t;
            pos[1][0] = pos[0][0] + 0.03 * (std::f64::consts::PI * t).sin();
            pos[2][0] = pos[1][0];
            quat[2] = axis_angle_quat(
                &[0.0, 0.0, 1.0],
                2.0 * std::f64::consts::PI * k as f64 / steps as f64,
            );
        }
        let mut mats = [[0.0; 9]; 3];
        for i in 0..3 {
            for c in 0..3 {
                pos[i][c] += 1e-6 * rng.gauss();
            }
            let w = [rng.gauss(), rng.gauss(), rng.gauss()];
            let wn = norm(&w).max(1e-300);
            let q = axis_angle_quat(&[w[0] / wn, w[1] / wn, w[2] / wn], 1e-5 * rng.gauss());
            mats[i] = quat2mat(&mul_quat(&quat[i], &q));
        }
        let ident = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        let pairs: [(&Shape, V3, M3, &Shape, V3, M3); 3] = [
            (&plane, [0.0; 3], ident, &shapes[0], pos[0], mats[0]),
            (&shapes[0], pos[0], mats[0], &shapes[1], pos[1], mats[1]),
            (&shapes[1], pos[1], mats[1], &shapes[2], pos[2], mats[2]),
        ];
        for (j, (s1, p1, m1, s2, p2, m2)) in pairs.iter().enumerate() {
            let n = narrow_shapes(&mut con, 0.0, s1, p1, m1, s2, p2, m2, &opts).expect("narrow");
            // points in the lower body's frame
            let pts: Vec<V3> = con[..n]
                .iter()
                .map(|c| mul_mtv(m1, &sub(&c.pos, p1)))
                .collect();
            // upper pose relative to the lower body
            let rel_t = mul_mtv(m1, &sub(p2, p1));
            let rel_m = forma_collide::math::mul_mtm(m1, m2);
            let st = &mut stats[j];
            st.steps += 1;
            st.points += n;
            if let Some((pp, pt, pm)) = &prev[j] {
                if pp.len() != pts.len() {
                    st.count_changes += 1;
                }
                if !pp.is_empty() && !pts.is_empty() {
                    let jump = hausdorff(pp, &pts);
                    let b = norm(&sub(&rel_t, pt))
                        + rel_angle(pm, &rel_m) * (s1.rbound() + s2.rbound());
                    let lim = 10.0 * b + 1e-9;
                    st.max_jump = st.max_jump.max(jump);
                    st.max_ratio = st.max_ratio.max(jump / lim);
                    if jump > lim {
                        st.flicker += 1;
                    }
                }
            }
            prev[j] = Some((pts, rel_t, rel_m));
        }
    }
    stats
}

pub fn gate(steps: usize) -> usize {
    let mut fails = 0;
    for sliding in [false, true] {
        for mode in [
            ManifoldMode::Reference,
            ManifoldMode::Patch,
            ManifoldMode::Auto,
        ] {
            let st = run(sliding, mode, steps);
            for (j, s) in st.iter().enumerate() {
                let name = ["plane-box0", "box0-box1", "box1-box2"][j];
                println!(
                    "coherence {} {:?} {name}: {} steps, mean points {:.2}, flicker steps {}, count changes {}, max jump {:.3e} m, max jump/limit {:.3}",
                    if sliding { "sliding" } else { "resting" },
                    mode,
                    s.steps,
                    s.points as f64 / s.steps as f64,
                    s.flicker,
                    s.count_changes,
                    s.max_jump,
                    s.max_ratio
                );
                if mode != ManifoldMode::Reference && s.flicker > 0 {
                    fails += 1;
                }
            }
        }
    }
    usize::from(fails > 0)
}
