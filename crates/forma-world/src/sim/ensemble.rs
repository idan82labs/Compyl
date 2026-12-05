//! Seeded ensembles: N perturbed settle rollouts with per-body outcome probabilities.
//!
//! Rollout `i` draws all of its perturbations from `Rng::stream(seed, i)`, in a fixed order
//! per body (13 normals/uniforms each, drawn for every body whatever its kind), so the result
//! depends only on `(world, options, seed)`, never on thread count or scheduling. Normal
//! deviates use Box–Muller with `libm` (`ln`, `cos`), which is portable across platforms.
//!
//! # Perturbation model (defaults from R4 §6)
//!
//! | parameter | applied to | default |
//! |---|---|---|
//! | position | dynamic bodies | normal, σ = 1 mm per axis |
//! | orientation | dynamic bodies | rotation about a uniformly random axis by a normal angle, σ = 0.5° |
//! | friction μ | every body | log-normal, `μ·exp(σ_ln·N)`, σ_ln = 0.15 |
//! | restitution e | every body | uniform `±0.05`, clamped to [0, 1] |
//! | mass | dynamic bodies | uniform `±3 %`, inertia scaled by the same factor |
//! | centre of mass | dynamic bodies | normal offset per local axis, σ = 1 % of the collider bounding-box size on that axis (inertia about the COM kept) |
//!
//! Each spread is a field of [`Perturbation`]; set it to 0 to disable that perturbation.
//!
//! # Reporting
//!
//! Per body and verdict: count `k` of `n`, `p̂ = k/n` and the Wilson 95 % interval
//! `(p̂ + z²/2n ± z√(p̂(1−p̂)/n + z²/4n²)) / (1 + z²/n)`, z = 1.96. A body is **mixed**
//! (chaotic / near a threshold) when its rollouts do not all agree.

use std::sync::Arc;

use super::engine::{shared_shape, SimProfile};
use super::queries::{settle, SettleOptions, Verdict};
use crate::math::{Quat, V3};
use crate::rng::Rng;
use crate::types::{BodyKind, Provenance, World};
use crate::{Result, WorldError};

/// Per-rollout result: `(verdict, displacement)` per dynamic body.
type RolloutResult = Result<Vec<(Verdict, f64)>>;

/// Perturbation spreads (see module docs). All zero = identical rollouts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Perturbation {
    /// m, per axis.
    pub pos_sigma: f64,
    /// rad.
    pub rot_sigma: f64,
    pub friction_ln_sigma: f64,
    /// Absolute half-width of the uniform restitution offset.
    pub restitution_abs: f64,
    /// Relative half-width of the uniform mass factor.
    pub mass_rel: f64,
    /// COM offset σ as a fraction of the bounding-box size per axis.
    pub com_frac: f64,
}

impl Default for Perturbation {
    fn default() -> Self {
        Self {
            pos_sigma: 0.001,
            rot_sigma: 0.5_f64.to_radians(),
            friction_ln_sigma: 0.15,
            restitution_abs: 0.05,
            mass_rel: 0.03,
            com_frac: 0.01,
        }
    }
}

impl Perturbation {
    pub fn none() -> Self {
        Self {
            pos_sigma: 0.0,
            rot_sigma: 0.0,
            friction_ln_sigma: 0.0,
            restitution_abs: 0.0,
            mass_rel: 0.0,
            com_frac: 0.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct EnsembleOptions {
    pub n: usize,
    pub seed: u64,
    /// Worker threads; 0 = available parallelism. Does not affect results.
    pub threads: usize,
    pub perturb: Perturbation,
    /// Per-rollout settle options (default: `stiff-stack` profile, 5 s cap).
    ///
    /// Not `fast`: with no perturbation at all, `fast` (30 Hz contacts, 4 substeps at 1/60)
    /// makes clear-cut stable offset stacks slide or topple (static margins ≥ 16 mm, MuJoCo
    /// moves < 0.5 mm). Measured on the referee's 200 T3 placements with the dynamic oracle:
    /// `fast` precision 0.936 / recall 0.990, `fast` with 60/120 Hz contacts 0.945 / 0.990,
    /// 6 substeps 0.972 / 0.990, `stiff-stack` 0.981 / 0.990, `accurate` 0.971 / 0.981;
    /// median oracle latency 39 / 23 / 48 / 68 / 140 ms.
    pub settle: SettleOptions,
}

impl Default for EnsembleOptions {
    fn default() -> Self {
        Self {
            n: 64,
            seed: 0,
            threads: 0,
            perturb: Perturbation::default(),
            settle: SettleOptions {
                profile: SimProfile::stiff_stack(),
                max_time: 5.0,
                ..SettleOptions::default()
            },
        }
    }
}

/// Outcome distribution of one dynamic body.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyOutcome {
    pub name: String,
    /// Counts per verdict, indexed by [`Verdict::index`].
    pub counts: [usize; 5],
    pub p: [f64; 5],
    /// Wilson 95 % intervals `(lo, hi)`.
    pub ci: [(f64, f64); 5],
    /// Most frequent verdict (ties: the more severe).
    pub majority: Verdict,
    /// Rollouts disagree.
    pub mixed: bool,
    /// Fraction of rollouts that differ from the majority.
    pub sensitivity: f64,
    pub mean_disp: f64,
    pub max_disp: f64,
}

impl BodyOutcome {
    pub fn count(&self, v: Verdict) -> usize {
        self.counts[v.index()]
    }
    pub fn prob(&self, v: Verdict) -> f64 {
        self.p[v.index()]
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct EnsembleReport {
    pub n: usize,
    pub seed: u64,
    pub profile: String,
    pub perturb: Perturbation,
    pub bodies: Vec<BodyOutcome>,
    /// Names of mixed bodies.
    pub chaotic: Vec<String>,
    /// `rollouts[i][k]` = verdict of dynamic body `k` in rollout `i`.
    pub rollouts: Vec<Vec<Verdict>>,
    pub how: Provenance,
}

impl EnsembleReport {
    pub fn body(&self, name: &str) -> Option<&BodyOutcome> {
        self.bodies.iter().find(|b| b.name == name)
    }

    /// FNV-1a over every number and label in the report (bit patterns), for reproducibility checks.
    pub fn digest(&self) -> u64 {
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        let mut eat = |bytes: &[u8]| {
            for b in bytes {
                h ^= u64::from(*b);
                h = h.wrapping_mul(0x0100_0000_01b3);
            }
        };
        eat(&(self.n as u64).to_le_bytes());
        eat(&self.seed.to_le_bytes());
        eat(self.profile.as_bytes());
        for b in &self.bodies {
            eat(b.name.as_bytes());
            for k in 0..5 {
                eat(&(b.counts[k] as u64).to_le_bytes());
                eat(&b.p[k].to_bits().to_le_bytes());
                eat(&b.ci[k].0.to_bits().to_le_bytes());
                eat(&b.ci[k].1.to_bits().to_le_bytes());
            }
            eat(&b.mean_disp.to_bits().to_le_bytes());
            eat(&b.max_disp.to_bits().to_le_bytes());
        }
        for r in &self.rollouts {
            for v in r {
                eat(&[v.index() as u8]);
            }
        }
        h
    }
}

/// Wilson score 95 % interval for `k` successes in `n` trials.
pub fn wilson(k: usize, n: usize) -> (f64, f64) {
    if n == 0 {
        return (0.0, 1.0);
    }
    let z = 1.96_f64;
    let n = n as f64;
    let p = k as f64 / n;
    let z2 = z * z;
    let den = 1.0 + z2 / n;
    let centre = p + z2 / (2.0 * n);
    let half = z * (p * (1.0 - p) / n + z2 / (4.0 * n * n)).sqrt();
    (
        ((centre - half) / den).clamp(0.0, 1.0),
        ((centre + half) / den).clamp(0.0, 1.0),
    )
}

/// Standard normal with portable math (Box–Muller, one pair of uniforms per draw).
fn normal(rng: &mut Rng) -> f64 {
    let u1 = rng.uniform().max(f64::MIN_POSITIVE);
    let u2 = rng.uniform();
    libm::sqrt(-2.0 * libm::log(u1)) * libm::cos(std::f64::consts::TAU * u2)
}

/// Quaternion for a rotation of `angle` about `axis` (unit), with portable trig.
fn axis_angle(axis: V3, angle: f64) -> Quat {
    let (s, c) = (libm::sin(0.5 * angle), libm::cos(0.5 * angle));
    Quat::from_xyzw(axis.x * s, axis.y * s, axis.z * s, c).normalize()
}

/// The world as perturbed for rollout `i` (rollout streams: `Rng::stream(seed, i)`).
pub fn perturbed_world(world: &World, seed: u64, i: u64, p: &Perturbation) -> Result<World> {
    let mut rng = Rng::stream(seed, i);
    let mut w = world.clone();
    for b in &mut w.bodies {
        // Fixed draw order for every body: 3 pos, 3 axis, 1 angle, 1 friction, 1 restitution,
        // 1 mass, 3 com.
        let dp = V3::new(normal(&mut rng), normal(&mut rng), normal(&mut rng)) * p.pos_sigma;
        let ax = V3::new(normal(&mut rng), normal(&mut rng), normal(&mut rng));
        let ang = normal(&mut rng) * p.rot_sigma;
        let fr = normal(&mut rng);
        let re = rng.range(-1.0, 1.0);
        let ma = rng.range(-1.0, 1.0);
        let dc = V3::new(normal(&mut rng), normal(&mut rng), normal(&mut rng));

        b.material.friction = (b.material.friction * libm::exp(p.friction_ln_sigma * fr)).max(0.0);
        b.material.restitution = (b.material.restitution + p.restitution_abs * re).clamp(0.0, 1.0);
        if b.kind != BodyKind::Dynamic {
            continue;
        }
        b.rest.translation += dp;
        if let Some(axis) = ax.try_normalize() {
            if ang != 0.0 {
                b.rest.rotation = (axis_angle(axis, ang) * b.rest.rotation).normalize();
            }
        }
        let f = 1.0 + p.mass_rel * ma;
        b.mass.mass *= f;
        b.mass.inertia_local *= f;
        if p.com_frac > 0.0 {
            let shape = shared_shape(&b.collider, &b.mesh, &b.name)?;
            let aabb = shape.compute_local_aabb();
            let size = aabb.maxs - aabb.mins;
            b.mass.com_local += dc * size * p.com_frac;
        }
    }
    Ok(w)
}

/// Run `opts.n` perturbed settle rollouts and aggregate per-body outcomes.
pub fn ensemble(world: &World, opts: &EnsembleOptions) -> Result<EnsembleReport> {
    if opts.n == 0 {
        return Err(WorldError::Invalid("ensemble needs n >= 1".into()));
    }
    let threads = if opts.threads == 0 {
        std::thread::available_parallelism().map_or(1, |n| n.get())
    } else {
        opts.threads
    }
    .clamp(1, opts.n);
    let world = Arc::new(world.clone());
    let results: Vec<RolloutResult> = std::thread::scope(|s| {
        let handles: Vec<_> = (0..threads)
            .map(|tid| {
                let world = Arc::clone(&world);
                s.spawn(move || {
                    let mut out = Vec::new();
                    let mut i = tid;
                    while i < opts.n {
                        out.push((i, rollout(&world, opts, i as u64)));
                        i += threads;
                    }
                    out
                })
            })
            .collect();
        let mut all: Vec<Option<RolloutResult>> = (0..opts.n).map(|_| None).collect();
        for h in handles {
            match h.join() {
                Ok(v) => {
                    for (i, r) in v {
                        all[i] = Some(r);
                    }
                }
                Err(_) => {
                    return vec![Err(WorldError::Invalid("ensemble worker panicked".into()))];
                }
            }
        }
        all.into_iter()
            .map(|r| r.unwrap_or_else(|| Err(WorldError::Invalid("missing rollout".into()))))
            .collect()
    });
    let mut rollouts = Vec::with_capacity(opts.n);
    let mut disps = Vec::with_capacity(opts.n);
    for r in results {
        let r = r?;
        rollouts.push(r.iter().map(|x| x.0).collect::<Vec<_>>());
        disps.push(r.iter().map(|x| x.1).collect::<Vec<_>>());
    }
    let names: Vec<String> = world
        .bodies
        .iter()
        .filter(|b| b.kind == BodyKind::Dynamic)
        .map(|b| b.name.clone())
        .collect();
    let mut bodies = Vec::with_capacity(names.len());
    for (k, name) in names.iter().enumerate() {
        let mut counts = [0usize; 5];
        let mut sum = 0.0;
        let mut max: f64 = 0.0;
        for (r, d) in rollouts.iter().zip(&disps) {
            counts[r[k].index()] += 1;
            sum += d[k];
            max = max.max(d[k]);
        }
        let n = opts.n;
        let p = counts.map(|c| c as f64 / n as f64);
        let ci = counts.map(|c| wilson(c, n));
        let mut majority = Verdict::Rests;
        for v in Verdict::ALL {
            if counts[v.index()] >= counts[majority.index()] {
                majority = v;
            }
        }
        let agree = counts[majority.index()];
        bodies.push(BodyOutcome {
            name: name.clone(),
            counts,
            p,
            ci,
            majority,
            mixed: agree < n,
            sensitivity: (n - agree) as f64 / n as f64,
            mean_disp: sum / n as f64,
            max_disp: max,
        });
    }
    let chaotic = bodies
        .iter()
        .filter(|b| b.mixed)
        .map(|b| b.name.clone())
        .collect();
    Ok(EnsembleReport {
        n: opts.n,
        seed: opts.seed,
        profile: opts.settle.profile.label(),
        perturb: opts.perturb,
        bodies,
        chaotic,
        rollouts,
        how: Provenance::Simulated {
            seed: opts.seed,
            dt: opts.settle.profile.dt,
        },
    })
}

fn rollout(world: &World, opts: &EnsembleOptions, i: u64) -> RolloutResult {
    let w = perturbed_world(world, opts.seed, i, &opts.perturb)?;
    let mut so = opts.settle.clone();
    so.seed = opts.seed;
    so.record = false;
    so.contact_events = false;
    let rep = settle(&w, &so)?;
    Ok(rep.bodies.iter().map(|b| (b.verdict, b.disp)).collect())
}
