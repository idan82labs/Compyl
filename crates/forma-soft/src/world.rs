//! The simulation loop: small-step XPBD with graph-coloured Gauss–Seidel passes, obstacle and
//! rigid-body contact with Coulomb friction, self collision, wind and drag, energy-based
//! sleeping, and per-stage profiling.

use crate::collide::Obstacle;
use crate::coupling::{body_w, RigidSide};
use crate::model::{Colored, Model, ObjectKind};
use crate::real::{Real, V3};
use crate::selfcol::SelfCollision;
use crate::xpbd::{self, Ctx, RodCtx};
use std::time::Instant;

#[cfg(feature = "parallel")]
use rayon::prelude::*;

/// Solver parameters.
#[derive(Clone, Debug)]
pub struct Params {
    /// Gravity vector (m/s²); the engine passes `WorldRules::gravity`.
    pub gravity: [f64; 3],
    /// Substeps per frame.
    pub substeps: usize,
    /// Constraint iterations per substep (small steps: 1).
    pub iterations: usize,
    /// Momentum-exact correction directions (see `xpbd`).
    pub frozen_gradients: bool,
    pub self_collision: bool,
    /// Substeps between self-collision broad phases.
    pub broad_every: usize,
    /// Jacobi passes over the self-collision pairs per iteration.
    pub self_passes: usize,
    /// Mean wind velocity (m/s) and gust amplitude as a fraction of it.
    pub wind: [f64; 3],
    pub gust: f64,
    /// kg/m³ (dry air at 20 °C: 1.204).
    pub air_density: f64,
    /// Energy-based sleeping.
    pub sleep: Option<SleepParams>,
    /// Stated maximum particle speed (m/s) for which the collision margin is guaranteed.
    pub max_speed: f64,
    /// Over-relaxation of the elastic passes (1 = plain Gauss–Seidel).
    pub sor: f64,
    /// Extra passes over the unilateral limits (tethers, long-range) after the contacts.
    pub limit_passes: usize,
    /// Sweeps over the tetrahedra per iteration.
    pub solid_sweeps: usize,
    /// Carry each constraint's λ into the next substep (see `xpbd` warm start).
    pub warm_start: bool,
    /// Fraction of the previous impulse re-applied by the warm start.
    pub warm_factor: f64,
    /// Settle-only velocity damping (1/s) for static solves: v ← v·e^(−c h) each substep. It
    /// cannot move a static equilibrium; 0 (off) for every dynamic use.
    pub settle_damping: f64,
    /// Newton passes of the direct rope solve per iteration.
    pub chain_newton: usize,
    /// Include bending in the warm start (unstable when bending modes are stiff for the step).
    pub warm_bending: bool,
    /// Elastic solver: XPBD sweeps (preview mode) or the global Newton solve.
    pub solver: Solver,
    /// Exact momentum projection of closed systems (see `SoftWorld::momentum_projection`).
    pub momentum_projection: bool,
    /// With the Newton solver: dynamic rigid bodies join the global solve (barrier contact)
    /// instead of exchanging per-substep contact impulses. Experimental and off by default:
    /// with the XPBD tether and freeze passes still running after the solve, the box on held
    /// cloth bounces off (measured, docs/world/soft2_gates.md).
    pub joint_rigid: bool,
}

/// Which method solves the elastic elements (membranes, hinges, bilateral springs, tets).
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum Solver {
    /// Graph-coloured XPBD sweeps: fast, biased at a finite budget (labelled preview mode).
    #[default]
    Xpbd,
    /// Backward Euler minimised by Newton's method (see `newton`).
    Newton(crate::newton::NewtonOptions),
}

impl Default for Params {
    fn default() -> Self {
        Params {
            gravity: [0.0, 0.0, -9.80665],
            substeps: 20,
            iterations: 1,
            frozen_gradients: true,
            self_collision: false,
            broad_every: 4,
            self_passes: 2,
            wind: [0.0; 3],
            gust: 0.0,
            air_density: 1.204,
            sleep: None,
            max_speed: 10.0,
            sor: 1.0,
            limit_passes: 1,
            solid_sweeps: 1,
            warm_start: false,
            warm_factor: 1.0,
            warm_bending: false,
            settle_damping: 0.0,
            chain_newton: 4,
            solver: Solver::Xpbd,
            momentum_projection: true,
            joint_rigid: false,
        }
    }
}

/// Sleeping: an object sleeps when its kinetic energy has stayed below ½ M v_s² for
/// `window` seconds (an RMS speed below `speed`), and wakes when touched by something awake
/// or moving, or when its pins move.
#[derive(Clone, Copy, Debug)]
pub struct SleepParams {
    pub speed: f64,
    pub window: f64,
}

impl Default for SleepParams {
    fn default() -> Self {
        SleepParams {
            speed: 2.0e-4,
            window: 0.5,
        }
    }
}

/// A particle attached to a point fixed in a rigid body.
#[derive(Clone, Copy, Debug)]
pub struct Attachment<R> {
    pub particle: usize,
    pub body: usize,
    /// Point in the body frame.
    pub local: V3<R>,
}

/// A rope end welded to a body for the direct solve: (particle, body, world point, saved
/// inverse mass, link direction, position before the solve, body inverse mass along it).
type Weld<R> = (usize, usize, V3<R>, R, V3<R>, V3<R>, R);

/// Wall-clock time per stage (seconds, accumulated).
#[derive(Clone, Debug, Default)]
pub struct Profile {
    pub predict: f64,
    pub warm: f64,
    pub broad: f64,
    pub membrane: f64,
    pub bending: f64,
    pub other_elastic: f64,
    pub obstacles: f64,
    pub rigid: f64,
    pub self_contact: f64,
    pub velocity: f64,
    pub frames: usize,
}

impl Profile {
    pub fn total(&self) -> f64 {
        self.predict
            + self.warm
            + self.broad
            + self.membrane
            + self.bending
            + self.other_elastic
            + self.obstacles
            + self.rigid
            + self.self_contact
            + self.velocity
    }
}

/// Energy breakdown (J).
#[derive(Clone, Copy, Debug, Default)]
pub struct Energy {
    pub kinetic: f64,
    pub gravity: f64,
    pub elastic: f64,
}

impl Energy {
    pub fn total(&self) -> f64 {
        self.kinetic + self.gravity + self.elastic
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct SleepState {
    asleep: bool,
    calm: f64,
}

/// The soft-body world.
pub struct SoftWorld<R: Real> {
    pub model: Model<R>,
    pub params: Params,
    pub obstacles: Vec<Obstacle<R>>,
    /// Skinned bodies (garments): positions set per frame with `SkinnedBody::set_frame`.
    pub skinned: Vec<crate::garment::SkinnedBody<R>>,
    /// Garment particles that follow a skinned-body vertex (kinematic).
    pub body_attach: Vec<crate::garment::BodyAttach>,
    /// Fraction of the frame reached at the end of the current substep.
    sub_frac: f64,
    pub selfcol: SelfCollision<R>,
    pub attachments: Vec<Attachment<R>>,
    /// Velocity of each kinematic particle (scripted motion).
    pub kin_vel: Vec<V3<R>>,
    pub time: f64,
    pub frame: u64,
    pub profile: Profile,
    sleep: Vec<SleepState>,
    /// Effective inverse masses (0 for kinematic and sleeping particles).
    w_eff: Vec<R>,
    lam_m: Vec<[R; 3]>,
    lam_h: Vec<R>,
    lam_d: Vec<R>,
    lam_t: Vec<[R; 7]>,
    lam_rs: Vec<V3<R>>,
    lam_rb: Vec<V3<R>>,
    lam_c: Vec<Vec<R>>,
    chain_scratch: xpbd::ChainScratch<R>,
    /// Global solver state (used when `params.solver` is `Newton`).
    pub newton: crate::newton::NewtonSolver,
    /// Momentum target of the current substep (closed systems only): (P, L about o, o).
    mom_target: Option<([f64; 3], [f64; 3], [f64; 3])>,
    /// Substeps on which the momentum projection was applied.
    pub momentum_projections: u64,
    /// Bodies solved jointly in the current substep.
    joint_bodies: Vec<usize>,
    tri_force: Vec<V3<R>>,
    v_tri_off: Vec<u32>,
    v_tri: Vec<u32>,
    wake_flags: Vec<bool>,
    /// Fastest dynamic body touching each object during the last frame (m/s).
    touch_speed: Vec<f64>,
    body_speed: Vec<f64>,
    since_broad: usize,
    broad_margin: f64,
    broad_x: Vec<V3<R>>,
    feat: Vec<V3<R>>,
    welds: Vec<Weld<R>>,
    h: f64,
    /// Largest ratio of particle displacement to the allowed broad-phase margin seen so far.
    pub max_margin_use: f64,
    /// Contact count of the last substep (obstacles + rigid + self).
    pub last_contacts: usize,
    /// Crossings still unresolved after the fail-safe passes (should stay 0).
    pub unresolved_crossings: usize,
    /// Fail-safe passes run so far.
    pub failsafe_passes: usize,
    /// Particles put back to their start-of-substep position by the last-resort freeze
    /// (see `freeze_intersections`), summed over all substeps.
    pub frozen_particles: usize,
    /// Substeps in which the freeze guard reverted at least one particle.
    pub freeze_substeps: usize,
}

const PAR_MIN: usize = 96;

fn run_colored<C: Sync, L: Send, F: Fn(&C, &mut L) + Sync>(set: &Colored<C>, lam: &mut [L], f: F) {
    for r in &set.colors {
        let items = &set.items[r.clone()];
        let ls = &mut lam[r.clone()];
        #[cfg(feature = "parallel")]
        if items.len() >= PAR_MIN {
            items
                .par_iter()
                .zip(ls.par_iter_mut())
                .with_min_len(64)
                .for_each(|(c, l)| f(c, l));
            continue;
        }
        for (c, l) in items.iter().zip(ls.iter_mut()) {
            f(c, l);
        }
    }
}

fn for_range<F: Fn(usize) + Sync + Send>(n: usize, f: F) {
    #[cfg(feature = "parallel")]
    if n >= 2048 {
        (0..n).into_par_iter().with_min_len(512).for_each(f);
        return;
    }
    (0..n).for_each(f);
}

impl<R: Real> SoftWorld<R> {
    pub fn new(model: Model<R>, params: Params) -> SoftWorld<R> {
        let n = model.n();
        let mut counts = vec![0u32; n + 1];
        for t in &model.tris {
            for &v in t {
                counts[v as usize + 1] += 1;
            }
        }
        for i in 0..n {
            counts[i + 1] += counts[i];
        }
        let mut v_tri = vec![0u32; counts[n] as usize];
        let mut fill = counts.clone();
        for (ti, t) in model.tris.iter().enumerate() {
            for &v in t {
                v_tri[fill[v as usize] as usize] = ti as u32;
                fill[v as usize] += 1;
            }
        }
        let selfcol = SelfCollision::new(&model, params.self_collision);
        let w_eff = model.inv_mass.clone();
        SoftWorld {
            lam_m: vec![[R::ZERO; 3]; model.membranes.len()],
            lam_h: vec![R::ZERO; model.hinges.len()],
            lam_d: vec![R::ZERO; model.dists.len()],
            lam_t: vec![[R::ZERO; 7]; model.tets.len()],
            lam_rs: vec![V3::zero(); model.rod_ss.len()],
            lam_rb: vec![V3::zero(); model.rod_bt.len()],
            lam_c: model
                .chains
                .iter()
                .map(|c| vec![R::ZERO; c.links()])
                .collect(),
            chain_scratch: xpbd::ChainScratch::default(),
            newton: crate::newton::NewtonSolver::default(),
            skinned: Vec::new(),
            body_attach: Vec::new(),
            sub_frac: 1.0,
            mom_target: None,
            momentum_projections: 0,
            joint_bodies: Vec::new(),
            tri_force: vec![V3::zero(); model.tris.len()],
            sleep: vec![SleepState::default(); model.objects.len()],
            wake_flags: vec![false; model.objects.len()],
            touch_speed: vec![0.0; model.objects.len()],
            body_speed: Vec::new(),
            kin_vel: vec![V3::zero(); n],
            v_tri_off: counts,
            v_tri,
            w_eff,
            selfcol,
            model,
            params,
            obstacles: Vec::new(),
            attachments: Vec::new(),
            time: 0.0,
            frame: 0,
            profile: Profile::default(),
            since_broad: 0,
            broad_margin: 0.0,
            broad_x: Vec::new(),
            feat: Vec::new(),
            welds: Vec::new(),
            h: 1.0 / 600.0,
            max_margin_use: 0.0,
            last_contacts: 0,
            unresolved_crossings: 0,
            frozen_particles: 0,
            freeze_substeps: 0,
            failsafe_passes: 0,
        }
    }

    pub fn gravity(&self) -> V3<R> {
        V3::from_f64(self.params.gravity)
    }

    pub fn attach(&mut self, particle: usize, body: usize, rs: &dyn RigidSide<R>) {
        let pose = rs.pose(body);
        let local = pose.to_local(self.model.x.get(particle));
        self.attachments.push(Attachment {
            particle,
            body,
            local,
        });
    }

    pub fn is_asleep(&self, obj: usize) -> bool {
        self.sleep[obj].asleep
    }

    /// Wake an object (e.g. after an external edit).
    pub fn wake(&mut self, obj: usize) {
        self.sleep[obj] = SleepState::default();
    }

    /// Apply a velocity change to a particle (an external poke); wakes its object.
    pub fn poke(&mut self, i: usize, dv: V3<R>) {
        let o = self.model.object_of[i] as usize;
        self.wake(o);
        self.model.v[i] += dv;
    }

    fn wind_at(&self, t: f64) -> V3<R> {
        let w = self.params.wind;
        let g = self.params.gust;
        let s = 1.0
            + g * (0.6 * (std::f64::consts::TAU * 0.7 * t).sin()
                + 0.4 * (std::f64::consts::TAU * 1.9 * t + 1.3).sin());
        V3::from_f64([w[0] * s, w[1] * s, w[2] * s])
    }

    fn refresh_w(&mut self) {
        let m = &self.model;
        for (i, w) in self.w_eff.iter_mut().enumerate() {
            let o = m.object_of[i] as usize;
            *w = if self.sleep[o].asleep {
                R::ZERO
            } else {
                m.inv_mass[i]
            };
        }
    }

    /// Advance one frame of length `dt`.
    pub fn step(&mut self, dt: f64, rs: &mut dyn RigidSide<R>) {
        let all_asleep = !self.sleep.is_empty()
            && self.sleep.iter().all(|s| s.asleep)
            && (0..rs.num_bodies()).all(|b| !rs.awake(b) || rs.inv_mass(b) == R::ZERO);
        if all_asleep && self.kin_vel.iter().all(|v| *v == V3::zero()) {
            // nothing moves: the state is a fixed point
            self.time += dt;
            self.frame += 1;
            self.profile.frames += 1;
            return;
        }
        let ns = self.params.substeps.max(1);
        let h = dt / ns as f64;
        // a moving skinned body keeps the garments on it awake
        if self.skinned.iter().any(|b| b.max_speed() > 1e-4) {
            for o in 0..self.model.objects.len() {
                if self.sleep.get(o).is_some_and(|s| s.asleep) {
                    self.wake(o);
                }
            }
        }
        for k in 0..ns {
            self.sub_frac = (k + 1) as f64 / ns as f64;
            self.substep(h, rs);
        }
        self.time += dt;
        self.frame += 1;
        self.profile.frames += 1;
        self.body_speed.clear();
        for b in 0..rs.num_bodies() {
            let p = rs.pose(b);
            self.body_speed.push(if rs.inv_mass(b) > R::ZERO {
                p.v.norm().to_f64() + 0.1 * p.w.norm().to_f64()
            } else {
                0.0
            });
        }
        self.update_sleep(dt);
    }

    fn substep(&mut self, hf: f64, rs: &mut dyn RigidSide<R>) {
        self.h = hf;
        let h = R::f(hf);
        let g = self.gravity();
        // ---- broad phase -------------------------------------------------------------
        let t0 = Instant::now();
        if self.selfcol.enabled
            && self
                .since_broad
                .is_multiple_of(self.params.broad_every.max(1))
        {
            self.broad_phase(hf);
        }
        self.since_broad += 1;
        self.profile.broad += t0.elapsed().as_secs_f64();
        // ---- predict -------------------------------------------------------------------
        let t0 = Instant::now();
        self.refresh_w();
        self.mom_target = self.momentum_target(rs, hf);
        rs.begin_substep(h, g);
        for o in &mut self.obstacles {
            o.advance(h);
        }
        for sb in &mut self.skinned {
            sb.at(self.sub_frac);
        }
        // attached garment particles reach their body vertex (plus offset) at the substep end
        for a in &self.body_attach {
            let sb = &self.skinned[a.body as usize];
            let target = sb.vertex(a.vertex as usize) + V3::from_f64(a.offset);
            let i = a.particle as usize;
            self.kin_vel[i] = (target - self.model.x.get(i)) * (R::ONE / h);
        }
        self.aero(hf);
        {
            let m = &mut self.model;
            let w_eff = &self.w_eff;
            let kin = &self.kin_vel;
            let tf = &self.tri_force;
            let (off, vt) = (&self.v_tri_off, &self.v_tri);
            let x = &m.x;
            let pred = |(i, (xp, v)): (usize, (&mut V3<R>, &mut V3<R>))| {
                let p = x.get(i);
                *xp = p;
                if w_eff[i] > R::ZERO {
                    let mut f = V3::zero();
                    for &t in &vt[off[i] as usize..off[i + 1] as usize] {
                        f += tf[t as usize];
                    }
                    *v += (g + f * w_eff[i]) * h;
                    x.set(i, p + *v * h);
                } else if kin[i] != V3::zero() {
                    *v = kin[i];
                    x.set(i, p + kin[i] * h);
                } else {
                    *v = V3::zero();
                }
            };
            #[cfg(feature = "parallel")]
            m.x_prev
                .par_iter_mut()
                .zip(m.v.par_iter_mut())
                .enumerate()
                .with_min_len(1024)
                .for_each(pred);
            #[cfg(not(feature = "parallel"))]
            m.x_prev
                .iter_mut()
                .zip(m.v.iter_mut())
                .enumerate()
                .for_each(pred);
            for (q, qp) in m.q.iter().zip(m.q_prev.iter_mut()) {
                if let Ok(qq) = q.lock() {
                    *qp = *qq;
                }
            }
            for (i, q) in m.q.iter().enumerate() {
                if m.q_inv_inertia[i] > R::ZERO {
                    if let Ok(mut qq) = q.lock() {
                        *qq = qq.integrate(m.omega[i], h);
                    }
                }
            }
        }
        self.profile.predict += t0.elapsed().as_secs_f64();
        // ---- constraints ---------------------------------------------------------------
        let mut contacts = 0;
        let mut ext_contacts = 0;
        for _it in 0..self.params.iterations.max(1) {
            let warm = self.params.warm_start && self.params.frozen_gradients;
            if _it == 0 {
                if warm {
                    let ctx = Ctx {
                        x: &self.model.x,
                        xp: &self.model.x_prev,
                        w: &self.w_eff,
                        inv_h2: R::ONE / (h * h),
                        inv_h: R::ONE / h,
                        frozen: true,
                        sor: R::f(self.params.warm_factor),
                    };
                    let t0 = Instant::now();
                    run_colored(&self.model.membranes, &mut self.lam_m, |c, l| {
                        xpbd::membrane_warm(c, l, &ctx)
                    });
                    if self.params.warm_bending {
                        run_colored(&self.model.hinges, &mut self.lam_h, |c, l| {
                            xpbd::hinge_warm(c, l, &ctx)
                        });
                    } else {
                        self.lam_h.iter_mut().for_each(|l| *l = R::ZERO);
                    }
                    run_colored(&self.model.dists, &mut self.lam_d, |c, l| {
                        xpbd::dist_warm(c, l, &ctx)
                    });
                    run_colored(&self.model.tets, &mut self.lam_t, |c, l| {
                        xpbd::tet_warm(c, l, &ctx)
                    });
                    self.profile.warm += t0.elapsed().as_secs_f64();
                } else {
                    self.lam_m.iter_mut().for_each(|l| *l = [R::ZERO; 3]);
                    self.lam_h.iter_mut().for_each(|l| *l = R::ZERO);
                    self.lam_d.iter_mut().for_each(|l| *l = R::ZERO);
                    self.lam_t.iter_mut().for_each(|l| *l = [R::ZERO; 7]);
                }
                self.lam_rs.iter_mut().for_each(|l| *l = V3::zero());
                self.lam_rb.iter_mut().for_each(|l| *l = V3::zero());
                for l in &mut self.lam_c {
                    l.iter_mut().for_each(|v| *v = R::ZERO);
                }
            }
            let ctx = Ctx {
                x: &self.model.x,
                xp: &self.model.x_prev,
                w: &self.w_eff,
                inv_h2: R::ONE / (h * h),
                inv_h: R::ONE / h,
                frozen: self.params.frozen_gradients,
                sor: R::f(self.params.sor),
            };
            let t0 = Instant::now();
            let mut t2 = t0;
            if let Solver::Newton(opts) = self.params.solver {
                if _it == 0 {
                    self.newton.options = opts;
                    let mut bodies = Vec::new();
                    let mut ids = Vec::new();
                    if self.params.joint_rigid {
                        for b in 0..rs.num_bodies() {
                            if rs.inv_mass(b) <= R::ZERO {
                                continue;
                            }
                            if let Some((geom, mass, inertia, pose)) = rs.joint_body(b) {
                                let q = crate::real::Quat {
                                    w: pose.q.w.to_f64(),
                                    v: pose.q.v.cast::<f64>(),
                                };
                                let p = pose.p.cast::<f64>();
                                bodies.push(crate::newton::JointBody::new(
                                    geom,
                                    mass.to_f64(),
                                    [inertia.x.to_f64(), inertia.y.to_f64(), inertia.z.to_f64()],
                                    [p.x, p.y, p.z],
                                    q,
                                ));
                                ids.push(b);
                            }
                        }
                    }
                    self.joint_bodies.clone_from(&ids);
                    let mut obs: Vec<&dyn crate::collide::Collider<R>> = Vec::new();
                    if opts.obstacles {
                        for o in &self.obstacles {
                            obs.push(o);
                        }
                        for sb in &self.skinned {
                            obs.push(sb);
                        }
                    }
                    if opts.self_contact && self.selfcol.enabled && self.selfcol.budget_mode {
                        let snap = self.selfcol.snapshot();
                        self.newton.self_budget.clear();
                        self.newton.self_snap.clear();
                        for (b, p) in self.selfcol.budget.iter().zip(snap) {
                            self.newton.self_budget.push(b.to_f64());
                            self.newton
                                .self_snap
                                .push([p.x.to_f64(), p.y.to_f64(), p.z.to_f64()]);
                        }
                    } else {
                        self.newton.self_budget.clear();
                    }
                    self.newton.solve_joint(
                        &self.model,
                        &self.w_eff,
                        hf,
                        self.params.gravity,
                        &mut bodies,
                        &obs,
                        if opts.self_contact && self.selfcol.enabled {
                            &self.selfcol.pairs
                        } else {
                            &[]
                        },
                    );
                    if opts.obstacles {
                        ext_contacts += self.newton.stats.obstacle_candidates;
                    }
                    for (b, jb) in ids.into_iter().zip(bodies) {
                        let q = crate::real::Quat {
                            w: R::f(jb.q.w),
                            v: V3::from_f64([jb.q.v.x, jb.q.v.y, jb.q.v.z]),
                        };
                        rs.set_pose(b, V3::from_f64(jb.p), q);
                    }
                }
                let t1 = Instant::now();
                self.profile.membrane += (t1 - t0).as_secs_f64();
                run_colored(&self.model.dists, &mut self.lam_d, |c, l| {
                    if !crate::newton::newton_owns_dist(c, &opts) {
                        xpbd::dist(c, l, &ctx)
                    }
                });
            } else {
                let t0 = Instant::now();
                run_colored(&self.model.membranes, &mut self.lam_m, |c, l| {
                    xpbd::membrane(c, l, &ctx)
                });
                let t1 = Instant::now();
                self.profile.membrane += (t1 - t0).as_secs_f64();
                run_colored(&self.model.hinges, &mut self.lam_h, |c, l| {
                    xpbd::hinge(c, l, &ctx)
                });
                t2 = Instant::now();
                self.profile.bending += (t2 - t1).as_secs_f64();
                run_colored(&self.model.dists, &mut self.lam_d, |c, l| {
                    xpbd::dist(c, l, &ctx)
                });

                for _ in 0..self.params.solid_sweeps.max(1) {
                    run_colored(&self.model.tets, &mut self.lam_t, |c, l| {
                        xpbd::tet(c, l, &ctx)
                    });
                }
            }
            if !self.model.rod_ss.is_empty() {
                let wq: Vec<R> = self.model.q_inv_inertia.clone();
                let rc = RodCtx {
                    q: &self.model.q,
                    wq: &wq,
                };
                run_colored(&self.model.rod_ss, &mut self.lam_rs, |c, l| {
                    xpbd::rod_ss(c, l, &ctx, &rc)
                });
                run_colored(&self.model.rod_bt, &mut self.lam_rb, |c, l| {
                    xpbd::rod_bt(c, l, &ctx, &rc)
                });
            }
            let t3 = Instant::now();
            self.profile.other_elastic += (t3 - t2).as_secs_f64();
            if !self.model.chains.is_empty() {
                self.chain_pass(h, rs);
            }
            contacts += self.attachments_pass(rs);
            if self.joint_bodies.is_empty() {
                contacts += self.rigid_contacts(rs);
                contacts += self.body_feature_contacts(rs);
            }
            let t4 = Instant::now();
            self.profile.rigid += (t4 - t3).as_secs_f64();
            let (newton_obstacles, newton_limits) = match self.params.solver {
                Solver::Newton(o) => (o.obstacles, o.limits),
                Solver::Xpbd => (false, false),
            };
            if !newton_obstacles {
                let oc = self.obstacle_pass();
                ext_contacts += oc;
                contacts += oc;
            }
            if self.params.limit_passes > 0 && !newton_limits {
                let ctx = Ctx {
                    x: &self.model.x,
                    xp: &self.model.x_prev,
                    w: &self.w_eff,
                    inv_h2: R::ONE / (h * h),
                    inv_h: R::ONE / h,
                    frozen: self.params.frozen_gradients,
                    sor: R::ONE,
                };
                for _ in 0..self.params.limit_passes {
                    run_colored(&self.model.dists, &mut self.lam_d, |c, l| {
                        if c.unilateral {
                            xpbd::dist(c, l, &ctx)
                        }
                    });
                }
            }
            let t5 = Instant::now();
            self.profile.obstacles += (t5 - t4).as_secs_f64();
            let newton_self = match self.params.solver {
                Solver::Newton(o) => o.self_contact,
                Solver::Xpbd => false,
            };
            if self.selfcol.enabled && !newton_self {
                for _ in 0..self.params.self_passes.max(1) {
                    // sleeping particles do not move: the effective masses are used
                    contacts += self.selfcol.project(&self.model, &self.w_eff, R::ONE).0;
                }
                // fail-safe: keep resolving while any pair has crossed during the substep
                let mut extra = 0;
                loop {
                    let crossed = self.selfcol.count_crossed(&self.model);
                    if crossed == 0 {
                        break;
                    }
                    if extra >= 64 {
                        self.unresolved_crossings += crossed;
                        break;
                    }
                    self.selfcol.project(&self.model, &self.w_eff, R::ONE);
                    extra += 1;
                }
                self.failsafe_passes += extra;
            }
            // contacts with obstacles have the last word (after limits and self contact)
            if (self.params.limit_passes > 0 || self.selfcol.enabled) && !newton_obstacles {
                ext_contacts += self.obstacle_pass();
            }
            if newton_obstacles && self.selfcol.enabled && !newton_self {
                // the self-contact passes ran after the solve: clamp what they pushed into a
                // collider (obstacles and skinned bodies); the freeze below then re-checks
                ext_contacts += self.collider_clamp();
            }
            if self.selfcol.enabled {
                // last-resort guard only: reported, never how a gate is met
                let f = self.freeze_intersections();
                if f > 0 {
                    self.freeze_substeps += 1;
                }
                self.frozen_particles += f;
            }
            self.profile.self_contact += t5.elapsed().as_secs_f64();
        }
        self.last_contacts = contacts;
        // ---- velocities ----------------------------------------------------------------
        let t0 = Instant::now();
        rs.end_substep(h);
        {
            let m = &mut self.model;
            let inv_h = R::ONE / h;
            let settle = R::f((-self.params.settle_damping * hf).exp());
            let x = &m.x;
            let w_eff = &self.w_eff;
            let kin = &self.kin_vel;
            let upd = |(i, (v, xp)): (usize, (&mut V3<R>, &V3<R>))| {
                if w_eff[i] > R::ZERO {
                    *v = (x.get(i) - *xp) * (inv_h * settle);
                } else if kin[i] == V3::zero() {
                    *v = V3::zero();
                }
            };
            #[cfg(feature = "parallel")]
            m.v.par_iter_mut()
                .zip(m.x_prev.par_iter())
                .enumerate()
                .with_min_len(1024)
                .for_each(upd);
            #[cfg(not(feature = "parallel"))]
            m.v.iter_mut()
                .zip(m.x_prev.iter())
                .enumerate()
                .for_each(upd);
            for i in 0..m.q.len() {
                if m.q_inv_inertia[i] > R::ZERO {
                    let q = m.quat(i);
                    let dq = q.qmul(m.q_prev[i].conj());
                    let s = if dq.w >= R::ZERO {
                        R::f(2.0)
                    } else {
                        R::f(-2.0)
                    };
                    m.omega[i] = dq.v * (s * inv_h);
                }
            }
        }
        if ext_contacts == 0 && !rs.external_contact() {
            if let Some(target) = self.mom_target.take() {
                self.momentum_projection(rs, hf, target);
            }
        }
        self.profile.velocity += t0.elapsed().as_secs_f64();
    }

    /// Whether this substep's system is closed (nothing pinned, asleep, scripted or damped
    /// from outside; bodies all dynamic and able to take part), and if so the momentum it must
    /// end with: P_n + h M g and L_n about the centre of mass o (gravity has no moment about o).
    fn momentum_target(
        &self,
        rs: &dyn RigidSide<R>,
        h: f64,
    ) -> Option<([f64; 3], [f64; 3], [f64; 3])> {
        let m = &self.model;
        let aero = self.params.air_density > 0.0 && m.tri_aero.iter().any(|a| *a);
        if !self.params.momentum_projection
            || self.params.settle_damping > 0.0
            || aero
            || !m.rod_ss.is_empty()
            || self.w_eff.iter().any(|w| *w <= R::ZERO)
            || rs.external_contact()
        {
            return None;
        }
        let mut mt = 0.0;
        let mut mx = [0.0; 3];
        for i in 0..m.n() {
            let mi = 1.0 / self.w_eff[i].to_f64();
            let x = m.x.get(i);
            mt += mi;
            for (k, xk) in [x.x, x.y, x.z].iter().enumerate() {
                mx[k] += mi * xk.to_f64();
            }
        }
        let mut bodies = Vec::with_capacity(rs.num_bodies());
        for b in 0..rs.num_bodies() {
            let iw = rs.momentum_state(b)?.inertia;
            let mb = R::ONE.to_f64() / rs.inv_mass(b).to_f64();
            let pose = rs.pose(b);
            mt += mb;
            for (k, pk) in [pose.p.x, pose.p.y, pose.p.z].iter().enumerate() {
                mx[k] += mb * pk.to_f64();
            }
            bodies.push((mb, iw, pose));
        }
        let o = [mx[0] / mt, mx[1] / mt, mx[2] / mt];
        let mut acc = MomAcc::default();
        let rel = |x: V3<R>| {
            [
                x.x.to_f64() - o[0],
                x.y.to_f64() - o[1],
                x.z.to_f64() - o[2],
            ]
        };
        let f3 = |v: V3<R>| [v.x.to_f64(), v.y.to_f64(), v.z.to_f64()];
        for i in 0..m.n() {
            acc.add(1.0 / self.w_eff[i].to_f64(), rel(m.x.get(i)), f3(m.v[i]));
        }
        for (mb, iw, pose) in &bodies {
            acc.add(*mb, rel(pose.p), f3(pose.v));
            acc.spin(iw, f3(iw.mul_v(pose.w)));
        }
        let g = self.params.gravity;
        let mut p = acc.p;
        for k in 0..3 {
            p[k] += h * mt * g[k];
        }
        Some((p, acc.l, o))
    }

    /// Exact momentum projection of a closed system: the velocities after the substep are
    /// corrected by the rigid field δv = a + b × (x_n − o) (bodies: δv, δω = b) of least kinetic
    /// metric that makes the total linear and angular momentum equal the target. Argument:
    /// with x_{n+1} = x_n + h v_{n+1}, L_{n+1} = Σ (x_n − o) × m v_{n+1} (+ spins), so imposing
    /// the six linear conditions on v_{n+1} conserves P and L to rounding, whatever the
    /// elastic solver did (backward Euler alone loses L at O(h²) per step). Internal forces
    /// conserve both in the continuum, so the correction removes integration and rounding
    /// error only; its size is the defect, reported by `momentum_projections` counts.
    fn momentum_projection(
        &mut self,
        rs: &mut dyn RigidSide<R>,
        h: f64,
        (pt, lt, o): ([f64; 3], [f64; 3], [f64; 3]),
    ) {
        let m = &self.model;
        let n = m.n();
        let mut acc = MomAcc::default();
        let rel = |x: V3<R>| {
            [
                x.x.to_f64() - o[0],
                x.y.to_f64() - o[1],
                x.z.to_f64() - o[2],
            ]
        };
        let f3 = |v: V3<R>| [v.x.to_f64(), v.y.to_f64(), v.z.to_f64()];
        for i in 0..n {
            acc.add(1.0 / self.w_eff[i].to_f64(), rel(m.x_prev[i]), f3(m.v[i]));
        }
        let mut bodies = Vec::with_capacity(rs.num_bodies());
        for b in 0..rs.num_bodies() {
            let Some(st) = rs.momentum_state(b) else {
                return;
            };
            acc.add(st.mass.to_f64(), rel(st.p_start), f3(st.v));
            acc.spin(&st.inertia, f3(st.inertia.mul_v(st.w)));
            bodies.push(rel(st.p_start));
        }
        let MomAcc { mt, mc, j, p, l } = acc;
        // [ΔP; ΔL] = A [a; b], A = [[M I, −[mc]×], [[mc]×, J]]
        let cross_m = |c: [f64; 3]| [[0.0, -c[2], c[1]], [c[2], 0.0, -c[0]], [-c[1], c[0], 0.0]];
        let cx = cross_m(mc);
        let mut a = [[0.0; 7]; 6];
        for r in 0..3 {
            a[r][r] = mt;
            for c in 0..3 {
                a[r][3 + c] = -cx[r][c];
                a[3 + r][c] = cx[r][c];
                a[3 + r][3 + c] = j[r][c];
            }
            a[r][6] = pt[r] - p[r];
            a[3 + r][6] = lt[r] - l[r];
        }
        let Some(sol) = solve6(a) else {
            return;
        };
        let (da, db) = ([sol[0], sol[1], sol[2]], [sol[3], sol[4], sol[5]]);
        let field = |r: [f64; 3]| {
            [
                da[0] + db[1] * r[2] - db[2] * r[1],
                da[1] + db[2] * r[0] - db[0] * r[2],
                da[2] + db[0] * r[1] - db[1] * r[0],
            ]
        };
        let hr = R::f(h);
        let m = &mut self.model;
        for i in 0..n {
            let dv = field(rel(m.x_prev[i]));
            let dv = V3::from_f64(dv);
            m.v[i] += dv;
            m.x.set(i, m.x_prev[i] + m.v[i] * hr);
        }
        for (b, r) in bodies.into_iter().enumerate() {
            rs.adjust_velocity(b, V3::from_f64(field(r)), V3::from_f64(db), hr);
        }
        self.momentum_projections += 1;
    }

    /// Pushes every dynamic particle that is inside a collider (obstacle or skinned body) back to
    /// its surface (no friction). Returns the number of particles moved.
    fn collider_clamp(&mut self) -> usize {
        let m = &self.model;
        let mut cols: Vec<&dyn crate::collide::Collider<R>> = Vec::new();
        for o in &self.obstacles {
            cols.push(o);
        }
        for sb in &self.skinned {
            cols.push(sb);
        }
        let mut moved = 0;
        for i in 0..m.n() {
            if self.w_eff[i] <= R::ZERO {
                continue;
            }
            let r = m.contact[i].radius;
            let mut x = m.x.get(i);
            let mut touched = false;
            for c in &cols {
                if let Some((centre, b)) = c.bounds() {
                    if (x - centre).norm() > b + r {
                        continue;
                    }
                }
                let (hit, _) = c.query(x);
                if hit.phi < r {
                    x += hit.n * (r - hit.phi);
                    touched = true;
                }
            }
            if touched {
                m.x.set(i, x);
                moved += 1;
            }
        }
        moved
    }

    /// Last-resort guarantee of an intersection-free end state. The start of the substep is
    /// intersection-free; for every broad-phase candidate pair the end state is tested both for
    /// a crossing during the substep (`crossed_between`) and for a static intersection between
    /// an edge and a triangle incident to the pair (exact segment–triangle predicate). The
    /// dynamic particles of a failing pair are put back to their start-of-substep positions
    /// (zero velocity) and the test repeats. It terminates: a pair whose particles are all back
    /// at the start state cannot fail, and the all-reverted state is the previous, valid one.
    /// Returns the number of particles reverted. Completeness relies on the broad phase
    /// covering every pair that can meet within the substep (swept boxes with the stated speed).
    fn freeze_intersections(&mut self) -> usize {
        let m = &self.model;
        let n = m.n();
        let mut frozen = vec![false; n];
        let mut total = 0;
        let f64v = |p: V3<R>| p.cast::<f64>();
        loop {
            let mut bad: Vec<u32> = Vec::new();
            for p in &self.selfcol.pairs {
                let id = p.v.map(|i| i as usize);
                let pos = [
                    m.x.get(id[0]),
                    m.x.get(id[1]),
                    m.x.get(id[2]),
                    m.x.get(id[3]),
                ];
                let pre = [
                    m.x_prev[id[0]],
                    m.x_prev[id[1]],
                    m.x_prev[id[2]],
                    m.x_prev[id[3]],
                ];
                let mut fail = crate::selfcol::crossed_between(p.ee, &pre, &pos);
                if !fail {
                    // static: edges at the pair against triangles at the pair
                    let (edge_owners, tri_owners): (&[u32], &[u32]) = if p.ee {
                        (&p.v[0..2], &p.v[2..4])
                    } else {
                        (&p.v[0..1], &p.v[1..4])
                    };
                    let tris_of = |v: u32| {
                        let v = v as usize;
                        &self.v_tri[self.v_tri_off[v] as usize..self.v_tri_off[v + 1] as usize]
                    };
                    'outer: for &ev in edge_owners {
                        for &ts in tris_of(ev) {
                            let t = m.tris[ts as usize];
                            for k in 0..3 {
                                let (a, b) = (t[k], t[(k + 1) % 3]);
                                if a != ev && b != ev {
                                    continue;
                                }
                                if p.ee && !(edge_owners.contains(&a) && edge_owners.contains(&b)) {
                                    continue;
                                }
                                for &tv in tri_owners {
                                    for &tt in tris_of(tv) {
                                        let tr = m.tris[tt as usize];
                                        if p.ee && !tri_owners.iter().all(|o| tr.contains(o)) {
                                            continue;
                                        }
                                        if tr.contains(&a) || tr.contains(&b) {
                                            continue;
                                        }
                                        if crate::metrics::segment_crosses_triangle(
                                            f64v(m.x.get(a as usize)),
                                            f64v(m.x.get(b as usize)),
                                            f64v(m.x.get(tr[0] as usize)),
                                            f64v(m.x.get(tr[1] as usize)),
                                            f64v(m.x.get(tr[2] as usize)),
                                            0.0,
                                        ) {
                                            fail = true;
                                            break 'outer;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                if fail {
                    bad.extend_from_slice(&p.v);
                }
            }
            let mut changed = false;
            for v in bad {
                let v = v as usize;
                if self.w_eff[v] > R::ZERO && !frozen[v] && m.x.get(v) != m.x_prev[v] {
                    frozen[v] = true;
                    m.x.set(v, m.x_prev[v]);
                    total += 1;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        total
    }

    fn broad_phase(&mut self, h: f64) {
        // measure how much of the previous margin was used
        if self.broad_margin > 0.0 {
            let m = &self.model;
            let mut maxd: f64 = 0.0;
            for i in 0..m.n() {
                maxd = maxd.max((m.x.get(i) - self.broad_ref(i)).norm().to_f64());
            }
            let use_ = maxd / self.broad_margin;
            self.selfcol.stats.margin_use = use_;
            self.max_margin_use = self.max_margin_use.max(use_);
        }
        let m = &self.model;
        let mut vmax: f64 = 0.0;
        for v in &m.v {
            vmax = vmax.max(v.norm().to_f64());
        }
        let gl = V3::<f64>::from_f64(self.params.gravity).norm();
        let span = h * self.params.broad_every.max(1) as f64;
        self.broad_margin = 2.0 * (vmax + gl * span) * span;
        // under the global solve with self-contact barriers: per-particle displacement budgets
        // (the solve keeps every particle within its budget of the broad-phase position)
        self.selfcol.budget_mode =
            matches!(&self.params.solver, Solver::Newton(o) if o.self_contact && o.self_budget);
        // relative acceleration bound 2|g|, safety ×2
        self.selfcol.gather(
            m,
            R::f(span),
            R::f(2.0 * gl),
            R::f(2.0),
            R::f(self.params.max_speed),
        );
        self.broad_x.clear();
        for i in 0..m.n() {
            self.broad_x.push(m.x.get(i));
        }
    }

    fn broad_ref(&self, i: usize) -> V3<R> {
        self.broad_x.get(i).copied().unwrap_or_default()
    }

    fn aero(&mut self, _h: f64) {
        let wind = self.wind_at(self.time);
        let rho = R::f(self.params.air_density);
        if self.params.air_density <= 0.0 || self.model.tris.is_empty() {
            return;
        }
        let m = &self.model;
        let cn = R::f(m.aero.cn);
        let ct = R::f(m.aero.ct);
        let x = &m.x;
        let v = &m.v;
        let tris = &m.tris;
        let aero = &m.tri_aero;
        let f = |(ti, out): (usize, &mut V3<R>)| {
            *out = V3::zero();
            if !aero[ti] {
                return;
            }
            let t = tris[ti];
            let (a, b, c) = (t[0] as usize, t[1] as usize, t[2] as usize);
            let nn = (x.get(b) - x.get(a)).cross(x.get(c) - x.get(a));
            let area2 = nn.norm();
            if area2 <= R::EPS * R::EPS {
                return;
            }
            let n = nn * (R::ONE / area2);
            let area = area2 * R::f(0.5);
            let vt = (v[a] + v[b] + v[c]) * R::f(1.0 / 3.0);
            let rel = wind - vt;
            let vn = rel.dot(n);
            let tang = rel - n * vn;
            let force =
                (n * (cn * vn * vn.abs()) + tang * (ct * tang.norm())) * (R::f(0.5) * rho * area);
            *out = force * R::f(1.0 / 3.0);
        };
        #[cfg(feature = "parallel")]
        self.tri_force
            .par_iter_mut()
            .enumerate()
            .with_min_len(1024)
            .for_each(f);
        #[cfg(not(feature = "parallel"))]
        self.tri_force.iter_mut().enumerate().for_each(f);
    }

    /// Particle–obstacle contacts with Coulomb friction (one particle per task).
    fn obstacle_pass(&mut self) -> usize {
        if self.obstacles.is_empty() {
            return 0;
        }
        let m = &self.model;
        let obs = &self.obstacles;
        let w_eff = &self.w_eff;
        let count = std::sync::atomic::AtomicUsize::new(0);
        let f = |i: usize| {
            if w_eff[i] <= R::ZERO {
                return;
            }
            let r = m.contact[i].radius;
            let mut x = m.x.get(i);
            let xp = m.x_prev[i];
            let mut touched = false;
            for o in obs {
                if let Some(b) = o.geom.bound() {
                    if (x - o.pose.p).norm() > b + r + R::f(0.01) {
                        continue;
                    }
                }
                let (hit, vs) = o.query(x);
                if hit.phi >= r {
                    continue;
                }
                touched = true;
                let depth = r - hit.phi;
                x += hit.n * depth;
                // friction: displacement relative to the surface over the substep
                let rel = (x - xp) - vs * self.cur_h();
                let tan = rel - hit.n * rel.dot(hit.n);
                let tl = tan.norm();
                if tl > R::EPS * R::EPS {
                    let mu_s = R::f(0.5) * (o.mu_s + m.contact[i].mu_s);
                    let mu_k = R::f(0.5) * (o.mu_k + m.contact[i].mu_k);
                    if tl < mu_s * depth {
                        x -= tan;
                    } else {
                        x -= tan * (mu_k * depth / tl).min(R::ONE);
                    }
                }
            }
            if touched {
                m.x.set(i, x);
                count.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            }
        };
        for_range(m.n(), f);
        count.into_inner()
    }

    fn cur_h(&self) -> R {
        R::f(self.h)
    }

    /// Particle–rigid-body contacts (sequential in particle order: bodies are shared).
    fn rigid_contacts(&mut self, rs: &mut dyn RigidSide<R>) -> usize {
        let nb = rs.num_bodies();
        if nb == 0 {
            return 0;
        }
        let mut count = 0;
        let m = &self.model;
        for b in 0..nb {
            let pose = rs.pose(b);
            let bound = rs.geom(b).bound();
            let (mus, muk) = rs.friction(b);
            let prev = rs.pose_prev(b);
            for i in 0..m.n() {
                let wp = self.w_eff[i];
                let r = m.contact[i].radius;
                let x = m.x.get(i);
                // an object does not collide with a body it is attached to (contact would fight
                // the attachment)
                let obj = m.object_of[i];
                if self
                    .attachments
                    .iter()
                    .any(|a| a.body == b && m.object_of[a.particle] == obj)
                {
                    continue;
                }
                if let Some(bd) = bound {
                    if (x - pose.p).norm() > bd + r + R::f(0.01) {
                        continue;
                    }
                }
                let pose = rs.pose(b);
                let h_ = rs.geom(b).sdf(pose.to_local(x));
                if h_.phi >= r {
                    continue;
                }
                let n = pose.dir_to_world(h_.n);
                let depth = r - h_.phi;
                let at = x - n * h_.phi;
                let wb = body_w(rs, b, at, n);
                let (pdir, wp) = if wp > R::ZERO {
                    self.mobility(i, n)
                } else {
                    (n, wp)
                };
                if wp + wb <= R::ZERO {
                    continue;
                }
                if wp <= R::ZERO && self.sleep[m.object_of[i] as usize].asleep {
                    // a sleeping particle is a fixed surface for the body; a body arriving
                    // faster than the sleep speed wakes the object
                    let vb = pose.point_velocity(at).norm();
                    if vb > R::f(self.params.sleep.map(|p| p.speed).unwrap_or(1e-3)) {
                        self.wake_flags[m.object_of[i] as usize] = true;
                    }
                }
                count += 1;
                let obj_i = m.object_of[i] as usize;
                let vb = rs.pose(b).v.norm().to_f64() + rs.pose(b).w.norm().to_f64() * 0.1;
                if rs.inv_mass(b) > R::ZERO && vb > self.touch_speed[obj_i] {
                    self.touch_speed[obj_i] = vb;
                }
                let dl = depth / (wp + wb);
                let wraw = self.w_eff[i];
                let mut xn = x + pdir * (wraw * dl);
                rs.apply_correction(b, at, n * (-dl));
                // friction against the body's surface motion over the substep
                let pl = prev.to_local(at);
                let at_prev_world = prev.p + prev.q.rotate(pl);
                let at_now_world = pose.p + pose.q.rotate(pl);
                let surf = at_now_world - at_prev_world;
                let rel = (xn - m.x_prev[i]) - surf;
                let tan = rel - n * rel.dot(n);
                let tl = tan.norm();
                if tl > R::EPS * R::EPS {
                    let ms = R::f(0.5) * (mus + m.contact[i].mu_s);
                    let mk = R::f(0.5) * (muk + m.contact[i].mu_k);
                    let tdir = tan * (R::ONE / tl);
                    let wbt = body_w(rs, b, at, tdir);
                    let cut = if tl < ms * depth {
                        tl
                    } else {
                        (mk * depth).min(tl)
                    };
                    let dlt = cut / (wp + wbt);
                    xn -= tdir * (wp * dlt);
                    rs.apply_correction(b, at, tdir * dlt);
                }
                m.x.set(i, xn);
            }
        }
        count
    }

    /// Direct rope solves. A particle attached to a rigid body is welded to it for the solve:
    /// its inverse mass becomes the series value w_p w_b / (w_p + w_b) (w_b the body's
    /// generalised inverse mass along the end link), and the body receives the impulse that
    /// moves its attachment point with the particle. This carries a heavy load through the
    /// chain exactly instead of through Gauss–Seidel exchanges at a large mass ratio.
    fn chain_pass(&mut self, h: R, rs: &mut dyn RigidSide<R>) {
        // welds: (particle, body, world point, saved w, direction)
        self.welds.clear();
        for a in &self.attachments {
            let pose = rs.pose(a.body);
            let at = pose.p + pose.q.rotate(a.local);
            let i = a.particle;
            // direction of the link touching the particle (if it is a chain end)
            let mut dir = V3::zero();
            for c in &self.model.chains {
                let f = c.first as usize;
                let l = f + c.links();
                if i == l && l > f {
                    dir = (self.model.x_prev[l] - self.model.x_prev[l - 1]).normalized();
                } else if i == f && l > f {
                    dir = (self.model.x_prev[f] - self.model.x_prev[f + 1]).normalized();
                }
            }
            if dir == V3::zero() || self.w_eff[i] <= R::ZERO {
                continue;
            }
            let wb = body_w(rs, a.body, at, dir);
            let wp = self.w_eff[i];
            let wser = if wb > R::ZERO {
                wp * wb / (wp + wb)
            } else {
                R::ZERO
            };
            self.welds
                .push((i, a.body, at, wp, dir, self.model.x.get(i), wb));
            self.w_eff[i] = wser;
        }
        {
            let ctx = Ctx {
                x: &self.model.x,
                xp: &self.model.x_prev,
                w: &self.w_eff,
                inv_h2: R::ONE / (h * h),
                inv_h: R::ONE / h,
                frozen: self.params.frozen_gradients,
                sor: R::ONE,
            };
            // a few Newton passes: links that fall back to current directions are nonlinear
            for _ in 0..self.params.chain_newton.max(1) {
                for (c, l) in self.model.chains.iter().zip(self.lam_c.iter_mut()) {
                    xpbd::chain(c, l, &mut self.chain_scratch, &ctx);
                }
            }
        }
        for k in 0..self.welds.len() {
            let (i, b, at, wp, dir, x0, wb) = self.welds[k];
            self.w_eff[i] = wp;
            if wb > R::ZERO {
                // the body point follows the particle along the link
                let dx = (self.model.x.get(i) - x0).dot(dir);
                rs.apply_correction(b, at, dir * (dx / wb));
            }
        }
    }

    /// Particle displacement direction and inverse mass for a push along `n`: when the
    /// particle's tether is taut and the push would lengthen it, the component along the tether
    /// is blocked (the pin carries it), i.e. the particle's mobility is w (I − t tᵀ).
    fn mobility(&self, i: usize, n: V3<R>) -> (V3<R>, R) {
        let w = self.w_eff[i];
        if w <= R::ZERO {
            return (V3::zero(), R::ZERO);
        }
        if let Some(Some((pin, rest))) = self.model.tether.get(i) {
            let d = self.model.x.get(i) - self.model.x.get(*pin as usize);
            let l = d.norm();
            if l >= *rest * R::f(0.999) && l > R::EPS {
                let t = d * (R::ONE / l);
                let nt = n.dot(t);
                if nt > R::ZERO {
                    let dir = n - t * nt;
                    return (dir, w * dir.dot(n));
                }
            }
        }
        (n, w)
    }

    /// Body features (box corners and points along its edges) against cloth triangles, so a
    /// sharp body cannot pass between cloth vertices. Two-way, sided by the configuration at
    /// the start of the substep.
    fn body_feature_contacts(&mut self, rs: &mut dyn RigidSide<R>) -> usize {
        let m = &self.model;
        if m.tris.is_empty() {
            return 0;
        }
        let mut count = 0;
        // feature spacing: half the mean cloth edge
        let spacing = {
            let mut s = R::ZERO;
            let k = m.edges.len().clamp(1, 256);
            for e in &m.edges[..k] {
                s += (m.x_prev[e[0] as usize] - m.x_prev[e[1] as usize]).norm();
            }
            s / R::f(k as f64) * R::f(0.5)
        };
        for b in 0..rs.num_bodies() {
            let crate::collide::Geom::Box { h: he, .. } = rs.geom(b).clone() else {
                continue;
            };
            // local feature points: corners + points along the 12 edges
            self.feat.clear();
            let sgn = |i: usize, bit: usize| if i & bit != 0 { R::ONE } else { -R::ONE };
            for i in 0..8 {
                self.feat.push(V3::new(
                    he.x * sgn(i, 1),
                    he.y * sgn(i, 2),
                    he.z * sgn(i, 4),
                ));
            }
            for axis in 0..3 {
                let len = he.get(axis) * R::f(2.0);
                let nseg = ((len / spacing).to_f64().ceil() as usize).clamp(1, 64);
                for (s1, s2) in [(-1.0, -1.0), (-1.0, 1.0), (1.0, -1.0), (1.0, 1.0)] {
                    for k in 1..nseg {
                        let t = -he.get(axis) + len * R::f(k as f64 / nseg as f64);
                        let (o1, o2) = ((axis + 1) % 3, (axis + 2) % 3);
                        let mut p = [R::ZERO; 3];
                        p[axis] = t;
                        p[o1] = he.get(o1) * R::f(s1);
                        p[o2] = he.get(o2) * R::f(s2);
                        self.feat.push(V3::new(p[0], p[1], p[2]));
                    }
                }
            }
            let pose = rs.pose(b);
            let prev = rs.pose_prev(b);
            let r_body = he.norm();
            let attached: Vec<u32> = self
                .attachments
                .iter()
                .filter(|a| a.body == b)
                .map(|a| m.object_of[a.particle])
                .collect();
            for ti in 0..m.tris.len() {
                let t = m.tris[ti];
                let id = [t[0] as usize, t[1] as usize, t[2] as usize];
                if attached.contains(&m.object_of[id[0]]) {
                    continue;
                }
                let pa = [m.x.get(id[0]), m.x.get(id[1]), m.x.get(id[2])];
                let cen = (pa[0] + pa[1] + pa[2]) * R::f(1.0 / 3.0);
                if (cen - pose.p).norm() > r_body + spacing * R::f(4.0) {
                    continue;
                }
                let thick = m.contact[id[0]].radius;
                for fi in 0..self.feat.len() {
                    let lp = self.feat[fi];
                    let s_now = pose.p + pose.q.rotate(lp);
                    let s_pre = prev.p + prev.q.rotate(lp);
                    let pa = [m.x.get(id[0]), m.x.get(id[1]), m.x.get(id[2])];
                    let bc = crate::collide::closest_bary(s_now, pa[0], pa[1], pa[2]);
                    let lo = R::f(-1e-9);
                    if bc[0] < lo || bc[1] < lo || bc[2] < lo {
                        continue;
                    }
                    let nt = (pa[1] - pa[0]).cross(pa[2] - pa[0]);
                    if nt.norm() <= R::EPS {
                        continue;
                    }
                    let nt = nt.normalized();
                    let q = [m.x_prev[id[0]], m.x_prev[id[1]], m.x_prev[id[2]]];
                    let qc = q[0] * bc[0] + q[1] * bc[1] + q[2] * bc[2];
                    let side = if (s_pre - qc).dot(nt) >= R::ZERO {
                        R::ONE
                    } else {
                        -R::ONE
                    };
                    let n = nt * side;
                    let pt = pa[0] * bc[0] + pa[1] * bc[1] + pa[2] * bc[2];
                    let c = (s_now - pt).dot(n) - thick;
                    if c >= R::ZERO || c < -spacing * R::f(4.0) {
                        continue;
                    }
                    let wt: R = (0..3)
                        .map(|k| self.w_eff[id[k]] * bc[k] * bc[k])
                        .fold(R::ZERO, |a, v| a + v);
                    let wb = body_w(rs, b, s_now, n);
                    if wt + wb <= R::ZERO {
                        continue;
                    }
                    let dl = -c / (wt + wb);
                    for k in 0..3 {
                        let w = self.w_eff[id[k]];
                        if w > R::ZERO {
                            m.x.add(id[k], n * (-w * bc[k] * dl));
                        }
                    }
                    rs.apply_correction(b, s_now, n * dl);
                    count += 1;
                }
            }
        }
        count
    }

    fn attachments_pass(&mut self, rs: &mut dyn RigidSide<R>) -> usize {
        let m = &self.model;
        for a in &self.attachments {
            let pose = rs.pose(a.body);
            let target = pose.p + pose.q.rotate(a.local);
            let x = m.x.get(a.particle);
            let d = x - target;
            let l = d.norm();
            if l <= R::EPS * R::EPS {
                continue;
            }
            let n = d * (R::ONE / l);
            let wp = self.w_eff[a.particle];
            let wb = body_w(rs, a.body, target, n);
            if wp + wb <= R::ZERO {
                continue;
            }
            let dl = l / (wp + wb);
            m.x.set(a.particle, x - n * (wp * dl));
            rs.apply_correction(a.body, target, n * dl);
        }
        self.attachments.len()
    }

    fn update_sleep(&mut self, dt: f64) {
        let _ = &self.body_speed;
        let Some(sp) = self.params.sleep else {
            return;
        };
        let m = &self.model;
        for (oi, o) in m.objects.iter().enumerate() {
            if self.wake_flags[oi] {
                self.wake_flags[oi] = false;
                self.sleep[oi] = SleepState::default();
                continue;
            }
            if self.sleep[oi].asleep {
                continue;
            }
            // pins of this object moving: never sleep
            let moving_pin = o
                .particles
                .clone()
                .any(|i| m.inv_mass[i] == R::ZERO && self.kin_vel[i] != V3::zero());
            let mut ke = 0.0;
            let mut mass = 0.0;
            for i in o.particles.clone() {
                if m.inv_mass[i] > R::ZERO {
                    ke += 0.5 * m.mass[i].to_f64() * m.v[i].norm2().to_f64();
                    mass += m.mass[i].to_f64();
                }
            }
            let thr = 0.5 * mass * sp.speed * sp.speed;
            // a dynamic body touching or attached to the object must be slow too
            let attached_fast = self.attachments.iter().any(|a| {
                m.object_of[a.particle] as usize == oi
                    && self.body_speed.get(a.body).is_some_and(|&v| v > sp.speed)
            });
            let touched_fast = self.touch_speed[oi] > sp.speed;
            self.touch_speed[oi] = 0.0;
            let st = &mut self.sleep[oi];
            if !moving_pin && !attached_fast && !touched_fast && ke <= thr {
                st.calm += dt;
                if st.calm >= sp.window {
                    st.asleep = true;
                }
            } else {
                st.calm = 0.0;
            }
        }
        // a sleeping object put to sleep has exactly zero velocity: it is a fixed point
        for (oi, o) in self.model.objects.iter().enumerate() {
            if self.sleep[oi].asleep {
                for i in o.particles.clone() {
                    self.model.v[i] = V3::zero();
                }
            }
        }
    }

    // ---------------------------------------------------------------- diagnostics -------

    /// Kinetic, gravitational and elastic energy (f64 sums in index order).
    pub fn energy(&self) -> Energy {
        let m = &self.model;
        let g = V3::<f64>::from_f64(self.params.gravity);
        let mut e = Energy::default();
        for i in 0..m.n() {
            if m.inv_mass[i] <= R::ZERO {
                continue;
            }
            let mi = m.mass[i].to_f64();
            let v = m.v[i].cast::<f64>();
            let x = m.x.get(i).cast::<f64>();
            e.kinetic += 0.5 * mi * v.norm2();
            e.gravity -= mi * g.dot(x);
        }
        for (i, w) in m.omega.iter().enumerate() {
            let w = w.cast::<f64>();
            e.kinetic += 0.5 * m.q_inertia[i].to_f64() * w.norm2();
        }
        e.elastic = self.elastic_energy();
        e
    }

    fn elastic_energy(&self) -> f64 {
        let m = &self.model;
        let x = |i: u32| m.x.get(i as usize).cast::<f64>();
        let mut e = 0.0;
        for c in &m.membranes.items {
            let p = [x(c.v[0]), x(c.v[1]), x(c.v[2])];
            let col = |k: usize| {
                p[0] * c.c[0][k].to_f64() + p[1] * c.c[1][k].to_f64() + p[2] * c.c[2][k].to_f64()
            };
            let (f0, f1) = (col(0), col(1));
            let (l0, l1) = (f0.norm(), f1.norm());
            let cs = if l0 * l1 > 0.0 {
                f0.dot(f1) / (l0 * l1)
            } else {
                0.0
            };
            let cc = [l0 - 1.0, l1 - 1.0, cs];
            for (ck, ak) in cc.iter().zip(c.alpha.iter()) {
                e += 0.5 * ck * ck / ak.to_f64();
            }
        }
        // bending: the model of the solver in use
        if matches!(self.params.solver, Solver::Newton(_)) {
            e += crate::newton::tribend_energy(m);
        } else {
            for h in &m.hinges.items {
                let mut c = V3::<f64>::zero();
                for k in 0..4 {
                    c += x(h.v[k]) * h.k[k].to_f64();
                }
                e += 0.5 * c.norm2() / h.alpha.to_f64();
            }
        }
        // hard distance limits are one-sided springs of stiffness `limit_stiffness` inside the
        // Newton solve: their energy is part of the solved potential
        let hard_k = match &self.params.solver {
            Solver::Newton(o) if o.limits => Some(o.limit_stiffness),
            _ => None,
        };
        for d in &m.dists.items {
            let alpha = if d.alpha.to_f64() > 0.0 {
                d.alpha.to_f64()
            } else if let (Some(k), true) = (hard_k, d.unilateral) {
                1.0 / k
            } else {
                continue;
            };
            let l = (x(d.v[0]) - x(d.v[1])).norm() - d.rest.to_f64();
            if d.unilateral && l <= 0.0 {
                continue;
            }
            e += 0.5 * l * l / alpha;
        }
        for c in &m.chains {
            for j in 0..c.links() {
                let a = c.first + j as u32;
                let l = (x(a) - x(a + 1)).norm() - c.rest[j].to_f64();
                e += 0.5 * l * l / c.alpha[j].to_f64();
            }
        }
        for t in &m.tets.items {
            let p = [x(t.v[0]), x(t.v[1]), x(t.v[2]), x(t.v[3])];
            let d = [p[1] - p[0], p[2] - p[0], p[3] - p[0]];
            let mut f = [V3::<f64>::zero(); 3];
            for (j, fj) in f.iter_mut().enumerate() {
                *fj = d[0] * t.dm_inv.r[0].get(j).to_f64()
                    + d[1] * t.dm_inv.r[1].get(j).to_f64()
                    + d[2] * t.dm_inv.r[2].get(j).to_f64();
            }
            let mut ee = 0.0;
            for a in 0..3 {
                for b in 0..3 {
                    let eab = 0.5 * (f[a].dot(f[b]) - if a == b { 1.0 } else { 0.0 });
                    ee += eab * eab;
                }
            }
            let j = f[0].dot(f[1].cross(f[2])) - 1.0;
            // μV E:E + ½λV (J − 1)²  with 1/(2μV) = alpha_d
            e += 0.5 * ee / t.alpha_d.to_f64() + 0.5 * j * j / t.alpha_h.to_f64();
        }
        e
    }

    /// Linear and angular momentum (about the origin) of the free particles and rod frames.
    pub fn momentum(&self) -> (V3<f64>, V3<f64>) {
        let m = &self.model;
        let mut p = V3::<f64>::zero();
        let mut l = V3::<f64>::zero();
        for i in 0..m.n() {
            if m.inv_mass[i] <= R::ZERO {
                continue;
            }
            let mi = m.mass[i].to_f64();
            let v = m.v[i].cast::<f64>();
            p += v * mi;
            l += m.x.get(i).cast::<f64>().cross(v * mi);
        }
        for (i, w) in m.omega.iter().enumerate() {
            l += w.cast::<f64>() * m.q_inertia[i].to_f64();
        }
        (p, l)
    }

    /// Largest particle speed.
    pub fn max_speed(&self) -> f64 {
        self.model
            .v
            .iter()
            .map(|v| v.norm().to_f64())
            .fold(0.0, f64::max)
    }

    /// Largest particle speed of one object.
    pub fn max_speed_of(&self, obj: usize) -> f64 {
        self.model.objects[obj]
            .particles
            .clone()
            .map(|i| self.model.v[i].norm().to_f64())
            .fold(0.0, f64::max)
    }

    /// Kind of each object (for reports).
    pub fn object_kinds(&self) -> Vec<ObjectKind> {
        self.model.objects.iter().map(|o| o.kind).collect()
    }
}

/// Mass, first and second moments, momentum about a reference point (f64 sums in a fixed
/// order: deterministic).
#[derive(Default)]
struct MomAcc {
    mt: f64,
    mc: [f64; 3],
    j: [[f64; 3]; 3],
    p: [f64; 3],
    l: [f64; 3],
}

impl MomAcc {
    fn add(&mut self, mi: f64, r: [f64; 3], v: [f64; 3]) {
        self.mt += mi;
        for k in 0..3 {
            self.mc[k] += mi * r[k];
            self.p[k] += mi * v[k];
        }
        self.l[0] += mi * (r[1] * v[2] - r[2] * v[1]);
        self.l[1] += mi * (r[2] * v[0] - r[0] * v[2]);
        self.l[2] += mi * (r[0] * v[1] - r[1] * v[0]);
        let rr = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
        for a in 0..3 {
            for b in 0..3 {
                self.j[a][b] += mi * (if a == b { rr } else { 0.0 } - r[a] * r[b]);
            }
        }
    }
    /// A body's spin: angular momentum I ω and inertia I (world frame).
    fn spin<R: Real>(&mut self, iw: &crate::real::M3<R>, s: [f64; 3]) {
        for (k, sk) in s.iter().enumerate() {
            self.l[k] += sk;
            for (c, jc) in self.j[k].iter_mut().enumerate() {
                *jc += iw.r[k].get(c).to_f64();
            }
        }
    }
}

/// Gaussian elimination with partial pivoting on a 6 × 7 augmented system.
fn solve6(mut a: [[f64; 7]; 6]) -> Option<[f64; 6]> {
    for c in 0..6 {
        let piv = (c..6).max_by(|&i, &k| a[i][c].abs().total_cmp(&a[k][c].abs()))?;
        if a[piv][c].abs() < 1e-300 {
            return None;
        }
        a.swap(c, piv);
        let pivot_row = a[c];
        for row in a.iter_mut().skip(c + 1) {
            let f = row[c] / pivot_row[c];
            if f != 0.0 {
                for (x, p) in row.iter_mut().zip(pivot_row.iter()).skip(c) {
                    *x -= f * p;
                }
            }
        }
    }
    let mut x = [0.0; 6];
    for r in (0..6).rev() {
        let mut s = a[r][6];
        for k in r + 1..6 {
            s -= a[r][k] * x[k];
        }
        x[r] = s / a[r][r];
    }
    Some(x)
}
