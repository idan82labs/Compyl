//! Two-way coupling with rigid bodies through a narrow interface.
//!
//! The soft solver drives the substep clock. Per substep it asks the rigid side to predict its
//! poses, solves particle–body contacts and attachments as XPBD constraints with the bodies'
//! generalised inverse masses (w = 1/m + (r×n)ᵀ I⁻¹ (r×n)), hands every position-level
//! correction impulse back through [`RigidSide::apply_correction`], and finally lets the rigid
//! side derive velocities. Corrections are equal and opposite, so linear momentum of the
//! coupled system is conserved by construction.
//!
//! The engine's current rigid simulator and the new articulated core can both implement
//! [`RigidSide`]; [`RigidSet`] is a small reference implementation (free bodies, gravity,
//! XPBD-style pose integration) used by the tests and scenarios.

use crate::collide::{Geom, Pose};
use crate::real::{Quat, Real, M3, V3};

/// What the soft solver needs from a rigid-body simulator.
pub trait RigidSide<R: Real> {
    fn num_bodies(&self) -> usize;
    /// Collision geometry in the body frame.
    fn geom(&self, b: usize) -> &Geom<R>;
    /// (static, kinetic) friction of the body's surface.
    fn friction(&self, b: usize) -> (R, R);
    /// Current (predicted) pose with velocities.
    fn pose(&self, b: usize) -> Pose<R>;
    /// Pose at the start of the substep.
    fn pose_prev(&self, b: usize) -> Pose<R>;
    /// 0 for kinematic or fixed bodies.
    fn inv_mass(&self, b: usize) -> R;
    /// World-frame inverse inertia at the current pose.
    fn inv_inertia(&self, b: usize) -> M3<R>;
    /// Save the pose, integrate velocities with gravity and predict the pose over `h`.
    fn begin_substep(&mut self, h: R, gravity: V3<R>);
    /// Apply a position-level impulse `dp` (kg·m) at world point `at`.
    fn apply_correction(&mut self, b: usize, at: V3<R>, dp: V3<R>);
    /// Derive velocities from the pose change over `h`.
    fn end_substep(&mut self, h: R);
    /// Whether the body is moving (for waking sleeping cloth). Default: always.
    fn awake(&self, _b: usize) -> bool {
        true
    }
    /// For the exact momentum projection of a closed soft + rigid system: the body's mass, its
    /// world inertia, position at the start of the substep, linear and angular velocity at the
    /// end. `None` (the default) means this side cannot take part; the projection is then
    /// skipped whenever bodies exist.
    fn momentum_state(&self, _b: usize) -> Option<MomentumState<R>> {
        None
    }
    /// Adds a rigid velocity correction (dv, dw) after `end_substep` and moves the pose by
    /// h·dv and the rotation h·dw, keeping pose and velocity consistent.
    fn adjust_velocity(&mut self, _b: usize, _dv: V3<R>, _dw: V3<R>, _h: R) {}
    /// For the joint rigid–cloth solve: geometry, mass, body-frame principal inertia and the
    /// predicted pose (after `begin_substep`). `None` (default): the body is coupled by
    /// per-substep contact impulses instead.
    fn joint_body(&self, _b: usize) -> Option<JointShape<R>> {
        None
    }
    /// Sets the pose found by the joint solve (velocities follow in `end_substep`).
    fn set_pose(&mut self, _b: usize, _p: V3<R>, _q: Quat<R>) {}
    /// Whether any body was acted on by something outside the soft–rigid system (ground,
    /// scripted contact) during the last substep. Default: true (unknown).
    fn external_contact(&self) -> bool {
        true
    }
}

/// A body's share of the momentum projection (see [`RigidSide::momentum_state`]).
#[derive(Clone, Copy, Debug)]
pub struct MomentumState<R> {
    pub mass: R,
    /// World-frame inertia at the current pose.
    pub inertia: M3<R>,
    /// Centre of mass at the start of the substep.
    pub p_start: V3<R>,
    pub v: V3<R>,
    pub w: V3<R>,
}

/// A body's data for the joint solve: geometry, mass, body-frame principal inertia, pose.
pub type JointShape<R> = (Geom<R>, R, V3<R>, Pose<R>);

/// No rigid bodies.
pub struct NoRigid;

impl<R: Real> RigidSide<R> for NoRigid {
    fn num_bodies(&self) -> usize {
        0
    }
    fn external_contact(&self) -> bool {
        false
    }
    fn geom(&self, _b: usize) -> &Geom<R> {
        &Geom::Plane
    }
    fn friction(&self, _b: usize) -> (R, R) {
        (R::ZERO, R::ZERO)
    }
    fn pose(&self, _b: usize) -> Pose<R> {
        Pose::at(V3::zero())
    }
    fn pose_prev(&self, _b: usize) -> Pose<R> {
        Pose::at(V3::zero())
    }
    fn inv_mass(&self, _b: usize) -> R {
        R::ZERO
    }
    fn inv_inertia(&self, _b: usize) -> M3<R> {
        M3::zero()
    }
    fn begin_substep(&mut self, _h: R, _g: V3<R>) {}
    fn apply_correction(&mut self, _b: usize, _at: V3<R>, _dp: V3<R>) {}
    fn end_substep(&mut self, _h: R) {}
}

/// One rigid body of the reference implementation.
#[derive(Clone, Debug)]
pub struct Body<R: Real> {
    pub name: String,
    pub geom: Geom<R>,
    pub mass: R,
    /// Body-frame principal inertia (diagonal).
    pub inertia: V3<R>,
    pub pose: Pose<R>,
    pub prev: Pose<R>,
    pub mu_s: R,
    pub mu_k: R,
    /// Kinematic: moves with its set velocity, infinite mass.
    pub kinematic: bool,
}

impl<R: Real> Body<R> {
    /// Solid box of half extents `h` and mass `m`.
    pub fn cuboid(name: &str, h: [f64; 3], m: f64, at: [f64; 3]) -> Body<R> {
        let (a, b, c) = (2.0 * h[0], 2.0 * h[1], 2.0 * h[2]);
        let i = [
            m * (b * b + c * c) / 12.0,
            m * (a * a + c * c) / 12.0,
            m * (a * a + b * b) / 12.0,
        ];
        Body {
            name: name.into(),
            geom: Geom::Box {
                h: V3::from_f64(h),
                round: R::ZERO,
            },
            mass: R::f(m),
            inertia: V3::from_f64(i),
            pose: Pose::at(V3::from_f64(at)),
            prev: Pose::at(V3::from_f64(at)),
            mu_s: R::f(0.5),
            mu_k: R::f(0.4),
            kinematic: false,
        }
    }
    /// Solid sphere.
    pub fn ball(name: &str, r: f64, m: f64, at: [f64; 3]) -> Body<R> {
        let i = 0.4 * m * r * r;
        Body {
            name: name.into(),
            geom: Geom::Sphere { r: R::f(r) },
            mass: R::f(m),
            inertia: V3::splat(R::f(i)),
            pose: Pose::at(V3::from_f64(at)),
            prev: Pose::at(V3::from_f64(at)),
            mu_s: R::f(0.5),
            mu_k: R::f(0.4),
            kinematic: false,
        }
    }
    pub fn make_kinematic(mut self, v: [f64; 3]) -> Body<R> {
        self.kinematic = true;
        self.pose.v = V3::from_f64(v);
        self
    }
    pub fn linear_momentum(&self) -> V3<R> {
        if self.kinematic {
            V3::zero()
        } else {
            self.pose.v * self.mass
        }
    }
    /// Angular momentum about the origin.
    pub fn angular_momentum(&self) -> V3<R> {
        if self.kinematic {
            return V3::zero();
        }
        let rot = self.pose.q.to_m3();
        let i_world = rot.mul_m(&M3::diag(self.inertia)).mul_m(&rot.transpose());
        self.pose.p.cross(self.pose.v * self.mass) + i_world.mul_v(self.pose.w)
    }
    pub fn kinetic_energy(&self) -> R {
        if self.kinematic {
            return R::ZERO;
        }
        let wl = self.pose.q.conj().rotate(self.pose.w);
        R::f(0.5)
            * (self.mass * self.pose.v.norm2()
                + self.inertia.x * wl.x * wl.x
                + self.inertia.y * wl.y * wl.y
                + self.inertia.z * wl.z * wl.z)
    }
}

/// Reference rigid side: free bodies under gravity (no rigid–rigid contact), optionally a
/// ground plane at z = `ground` with Coulomb friction.
#[derive(Clone, Debug, Default)]
pub struct RigidSet<R: Real> {
    pub bodies: Vec<Body<R>>,
    /// Ground plane z = height with (static, kinetic) friction.
    pub ground: Option<(R, R, R)>,
    /// Ground contacts resolved during the last substep.
    pub ground_hits: usize,
}

impl<R: Real> RigidSet<R> {
    pub fn new() -> RigidSet<R> {
        RigidSet {
            bodies: Vec::new(),
            ground: None,
            ground_hits: 0,
        }
    }
    pub fn add(&mut self, b: Body<R>) -> usize {
        self.bodies.push(b);
        self.bodies.len() - 1
    }
    pub fn linear_momentum(&self) -> V3<R> {
        self.bodies
            .iter()
            .fold(V3::zero(), |a, b| a + b.linear_momentum())
    }
    pub fn angular_momentum(&self) -> V3<R> {
        self.bodies
            .iter()
            .fold(V3::zero(), |a, b| a + b.angular_momentum())
    }
}

impl<R: Real> RigidSide<R> for RigidSet<R> {
    fn num_bodies(&self) -> usize {
        self.bodies.len()
    }
    fn geom(&self, b: usize) -> &Geom<R> {
        &self.bodies[b].geom
    }
    fn friction(&self, b: usize) -> (R, R) {
        (self.bodies[b].mu_s, self.bodies[b].mu_k)
    }
    fn pose(&self, b: usize) -> Pose<R> {
        self.bodies[b].pose
    }
    fn pose_prev(&self, b: usize) -> Pose<R> {
        self.bodies[b].prev
    }
    fn inv_mass(&self, b: usize) -> R {
        let bd = &self.bodies[b];
        if bd.kinematic || bd.mass <= R::ZERO {
            R::ZERO
        } else {
            R::ONE / bd.mass
        }
    }
    fn inv_inertia(&self, b: usize) -> M3<R> {
        let bd = &self.bodies[b];
        if bd.kinematic {
            return M3::zero();
        }
        let rot = bd.pose.q.to_m3();
        let inv = V3::new(
            R::ONE / bd.inertia.x,
            R::ONE / bd.inertia.y,
            R::ONE / bd.inertia.z,
        );
        rot.mul_m(&M3::diag(inv)).mul_m(&rot.transpose())
    }
    fn begin_substep(&mut self, h: R, gravity: V3<R>) {
        self.ground_hits = 0;
        for b in &mut self.bodies {
            b.prev = b.pose;
            if !b.kinematic {
                b.pose.v += gravity * h;
                // gyroscopic term: ω̇ = I⁻¹(−ω × Iω) in the body frame
                let wl = b.pose.q.conj().rotate(b.pose.w);
                let iw = wl.mul_elem(b.inertia);
                let tau = -wl.cross(iw);
                let dw = V3::new(
                    tau.x / b.inertia.x,
                    tau.y / b.inertia.y,
                    tau.z / b.inertia.z,
                );
                b.pose.w += b.pose.q.rotate(dw) * h;
            }
            b.pose.p += b.pose.v * h;
            b.pose.q = b.pose.q.integrate(b.pose.w, h);
        }
    }
    fn apply_correction(&mut self, b: usize, at: V3<R>, dp: V3<R>) {
        let im = self.inv_mass(b);
        if im <= R::ZERO {
            return;
        }
        let ii = self.inv_inertia(b);
        let bd = &mut self.bodies[b];
        let r = at - bd.pose.p;
        bd.pose.p += dp * im;
        let dth = ii.mul_v(r.cross(dp));
        // q ← q + ½ [0, Δθ] q
        let dq = Quat { w: R::ZERO, v: dth }.qmul(bd.pose.q);
        bd.pose.q = Quat {
            w: bd.pose.q.w + dq.w * R::f(0.5),
            v: bd.pose.q.v + dq.v * R::f(0.5),
        }
        .normalized();
    }
    fn end_substep(&mut self, h: R) {
        self.ground_contacts();
        let ih = R::ONE / h;
        for b in &mut self.bodies {
            if b.kinematic {
                continue;
            }
            b.pose.v = (b.pose.p - b.prev.p) * ih;
            let dq = b.pose.q.qmul(b.prev.q.conj());
            let s = if dq.w >= R::ZERO {
                R::f(2.0)
            } else {
                R::f(-2.0)
            };
            b.pose.w = dq.v * (s * ih);
        }
    }
    fn momentum_state(&self, b: usize) -> Option<MomentumState<R>> {
        let bd = &self.bodies[b];
        if bd.kinematic {
            return None;
        }
        let rot = bd.pose.q.to_m3();
        Some(MomentumState {
            mass: bd.mass,
            inertia: rot.mul_m(&M3::diag(bd.inertia)).mul_m(&rot.transpose()),
            p_start: bd.prev.p,
            v: bd.pose.v,
            w: bd.pose.w,
        })
    }
    fn adjust_velocity(&mut self, b: usize, dv: V3<R>, dw: V3<R>, h: R) {
        let bd = &mut self.bodies[b];
        if bd.kinematic {
            return;
        }
        bd.pose.v += dv;
        bd.pose.w += dw;
        bd.pose.p += dv * h;
        bd.pose.q = bd.pose.q.integrate(dw, h);
    }
    fn external_contact(&self) -> bool {
        self.ground_hits > 0 || self.bodies.iter().any(|b| b.kinematic)
    }
    fn joint_body(&self, b: usize) -> Option<JointShape<R>> {
        let bd = &self.bodies[b];
        if bd.kinematic {
            return None;
        }
        Some((bd.geom.clone(), bd.mass, bd.inertia, bd.pose))
    }
    fn set_pose(&mut self, b: usize, p: V3<R>, q: Quat<R>) {
        let bd = &mut self.bodies[b];
        if !bd.kinematic {
            bd.pose.p = p;
            bd.pose.q = q;
        }
    }
}

impl<R: Real> RigidSet<R> {
    /// Contact points of a body in its frame (box corners; sphere: none, handled by radius).
    fn corners(g: &Geom<R>) -> Vec<V3<R>> {
        match g {
            Geom::Box { h, .. } => {
                let mut v = Vec::with_capacity(8);
                for i in 0..8 {
                    let s = |b: usize| if i & b != 0 { R::ONE } else { -R::ONE };
                    v.push(V3::new(h.x * s(1), h.y * s(2), h.z * s(4)));
                }
                v
            }
            _ => Vec::new(),
        }
    }

    /// XPBD position-level ground contact with Coulomb friction (box corners, spheres).
    fn ground_contacts(&mut self) {
        let Some((z0, mus, muk)) = self.ground else {
            return;
        };
        let up = V3::new(R::ZERO, R::ZERO, R::ONE);
        for b in 0..self.bodies.len() {
            if self.bodies[b].kinematic {
                continue;
            }
            let pts: Vec<V3<R>> = match &self.bodies[b].geom {
                Geom::Sphere { r } => vec![self.bodies[b].pose.q.conj().rotate(up * (-*r))],
                g => RigidSet::corners(g),
            };
            for _ in 0..2 {
                for lp in &pts {
                    let pose = self.bodies[b].pose;
                    let prev = self.bodies[b].prev;
                    let at = pose.p + pose.q.rotate(*lp);
                    let depth = z0 - at.z;
                    if depth <= R::ZERO {
                        continue;
                    }
                    let w = body_w(self, b, at, up);
                    if w <= R::ZERO {
                        continue;
                    }
                    self.ground_hits += 1;
                    self.apply_correction(b, at, up * (depth / w));
                    // friction on the contact point's tangential motion
                    let pose = self.bodies[b].pose;
                    let at_now = pose.p + pose.q.rotate(*lp);
                    let at_prev = prev.p + prev.q.rotate(*lp);
                    let d = at_now - at_prev;
                    let tan = d - up * d.dot(up);
                    let tl = tan.norm();
                    if tl > R::EPS * R::EPS {
                        let td = tan * (R::ONE / tl);
                        let wt = body_w(self, b, at_now, td);
                        let cut = if tl < mus * depth {
                            tl
                        } else {
                            (muk * depth).min(tl)
                        };
                        if wt > R::ZERO {
                            self.apply_correction(b, at_now, td * (-cut / wt));
                        }
                    }
                }
            }
        }
    }
}

/// Generalised inverse mass of a body for a unit direction `n` applied at `at`.
pub fn body_w<R: Real>(rs: &dyn RigidSide<R>, b: usize, at: V3<R>, n: V3<R>) -> R {
    let im = rs.inv_mass(b);
    if im <= R::ZERO {
        return R::ZERO;
    }
    let r = at - rs.pose(b).p;
    let rn = r.cross(n);
    im + rn.dot(rs.inv_inertia(b).mul_v(rn))
}
