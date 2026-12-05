//! Problem setup, the Levenberg–Marquardt / augmented-Lagrangian loop, and the outputs.

use std::time::Instant;

use crate::idyn::analysis::ContactForce;
use crate::idyn::model::{Model, ModelOptions};
use crate::idyn::{check_input, contact_names, rnea, standing_com_height};
use crate::lint::scene::Scene;
use crate::math::{up_of, V3};
use crate::skeleton::{Character, MotionClip, Role};
use crate::types::{Finding, Provenance, Severity, World};
use crate::wbto::band::Band;
use crate::wbto::kin::id;
use crate::wbto::problem::{
    eliminate, force_step, inscribed, Duals, Elim, Kin, Lim, Problem, Pt, SpanI, Vars, Viol,
};
use crate::wbto::traj::{Keys, Samples};
use crate::wbto::{Options, Projected, Schedule, WbtoReport};
use crate::{Result, WorldError};

/// Build the problem's fixed data.
fn setup<'a>(
    world: &'a World,
    ch: &Character,
    model: &'a Model,
    reference: &MotionClip,
    schedule: &Schedule,
    opts: &'a Options,
) -> Result<Problem<'a>> {
    let sk = &ch.skeleton;
    let th = &opts.thresholds;
    let keys = Keys::from_clip(model, sk, reference, th.internal_hz);
    let nk = keys.len();
    if nk < 4 {
        return Err(WorldError::Invalid(format!(
            "projection needs at least 4 frames, the clip has {nk}"
        )));
    }
    let n = keys.samples();
    let k = keys.k;
    let g = world.rules.gravity;
    let gm = g.length();
    let bw = model.mass * if gm < 1e-6 { 1.0 } else { gm };
    let h = standing_com_height(ch);
    // Contact points.
    let mut all: Vec<crate::skeleton::ContactPoint> = sk.contacts.clone();
    all.extend(schedule.extra_points.iter().cloned());
    let names = {
        let mut c2 = ch.clone();
        c2.skeleton.contacts = all.clone();
        contact_names(&c2)
    };
    let mut points = Vec::with_capacity(all.len());
    for (i, c) in all.iter().enumerate() {
        let body = model
            .body_of_joint
            .get(c.joint)
            .copied()
            .flatten()
            .ok_or_else(|| {
                WorldError::Invalid(format!("contact point {i} is on a joint the model pruned"))
            })?;
        points.push(Pt {
            body,
            local: c.local,
            name: names[i].clone(),
        });
    }
    let scene = Scene::statics(world);
    let sides = th.pyramid_sides.max(3);
    let mut spans = Vec::new();
    let mut mu_eff = Vec::new();
    for sp in &schedule.spans {
        if sp.point >= points.len() || sp.f0 > sp.f1 || sp.f0 >= nk {
            return Err(WorldError::Invalid(format!(
                "contact span on point {} frames {}..{} is outside the clip or the points",
                sp.point, sp.f0, sp.f1
            )));
        }
        let surface = sp
            .surface
            .as_ref()
            .and_then(|name| world.bodies.iter().position(|b| &b.name == name));
        let mu = match surface {
            Some(b) => world.bodies[b].material.friction.max(0.0),
            None => {
                // The body the anchor rests on, else the lint's default.
                match scene.query(sp.anchor) {
                    Some(hit) if hit.sdf.abs() < 0.05 => {
                        world.bodies[hit.body].material.friction.max(0.0)
                    }
                    _ => th.default_friction,
                }
            }
        };
        spans.push(SpanI {
            point: sp.point,
            f0: sp.f0,
            f1: sp.f1.min(nk - 1),
            surface,
        });
        mu_eff.push(mu * opts.friction_frac * inscribed(sides));
    }
    // Held points per sample (in contact at both bounding frames) and force ramps.
    let mut held: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n];
    let mut ramp: Vec<Vec<f64>> = vec![Vec::new(); n];
    for (si, sp) in spans.iter().enumerate() {
        let (s0, s1) = (sp.f0 * k, (sp.f1 * k).min(n - 1));
        for s in s0..=s1 {
            if held[s].iter().any(|&(p, _)| p == sp.point) {
                continue;
            }
            held[s].push((sp.point, si));
            let mut d = f64::INFINITY;
            if s0 > 0 {
                d = d.min((s - s0) as f64 * keys.dt);
            }
            if s1 < n - 1 {
                d = d.min((s1 - s) as f64 * keys.dt);
            }
            let x = if opts.ramp_s > 0.0 {
                (1.0 - d / opts.ramp_s).max(0.0)
            } else {
                0.0
            };
            ramp[s].push(1.0 + opts.w_ramp * x * x);
        }
    }
    // Torque limits.
    let tls = opts.limits.limits(model, sk.total_mass(), ch.height);
    let mut limits = Vec::new();
    for l in &tls {
        let a = &model.bodies[l.reference].anat;
        let local = match l.axis {
            crate::idyn::limits::AnatAxis::Left => a.left,
            crate::idyn::limits::AnatAxis::Fwd => a.fwd,
            crate::idyn::limits::AnatAxis::Up => a.up,
        };
        let ahat = local.normalize_or(V3::Z) * l.sign;
        let u_rest = model.bodies[l.body].rest.rotation.inverse().mul_vec3(ahat);
        limits.push(Lim {
            body: l.body,
            u_rest,
            lim_pos: l.pos_limit,
            lim_neg: l.neg_limit,
            joint: l.joint.clone(),
            pos_name: l.pos_name.clone(),
            neg_name: l.neg_name.clone(),
        });
    }
    // Effort scales.
    let size = (sk.total_mass() / crate::idyn::limits::REF_MASS)
        * (ch.height / crate::idyn::limits::REF_HEIGHT);
    let mut tau_scale = vec![1.0; model.nv];
    for (b, body) in model.bodies.iter().enumerate().skip(1) {
        let lim = limits
            .iter()
            .filter(|l| l.body == b)
            .flat_map(|l| [l.lim_pos, l.lim_neg])
            .filter(|x| x.is_finite() && *x > 0.0)
            .fold(f64::INFINITY, f64::min);
        let frac = model.subtree_mass(b) / model.mass;
        let sc = if lim.is_finite() {
            lim
        } else {
            300.0 * size * frac.max(0.02)
        };
        for j in 0..3 {
            tau_scale[body.dof_adr + j] = sc;
        }
    }
    // Key ranges per sample.
    let mut ranges = Vec::with_capacity(n);
    let mut band_w = 0;
    for s in 0..n {
        let (lo, hi) = crate::wbto::traj::stencil(n, s);
        let mut klo = usize::MAX;
        let mut khi = 0;
        for t in lo..=hi {
            let (a, b) = keys.key_range(t);
            klo = klo.min(a);
            khi = khi.max(b);
        }
        band_w = band_w.max((khi - klo + 1) * model.nv - 1);
        ranges.push((klo, khi));
    }
    // End effectors: hands, head, every contact point.
    let mut effectors = Vec::new();
    for role in [Role::LeftHand, Role::RightHand, Role::Head] {
        if let Some(b) = model.body_role(role) {
            effectors.push((b, V3::new(0.0, 0.5 * model.bodies[b].length, 0.0)));
        }
    }
    for p in &points {
        effectors.push((p.body, p.local));
    }
    let eff_ref: Vec<Vec<V3>> = (0..nk)
        .map(|f| {
            let q = keys.q(model, f);
            let poses = rnea::fk(model, &q);
            effectors
                .iter()
                .map(|&(b, l)| poses[b].transform_point(l))
                .collect()
        })
        .collect();
    let nv = model.nv;
    let nch = model.bodies.len();
    let rom = if opts.rom {
        let angles = crate::lint::angles::AngleModel::new(ch);
        let mut rom = crate::wbto::problem::Rom {
            angles,
            skeleton: sk.clone(),
            frames: reference.frames.clone(),
            bounds: Vec::new(),
        };
        rom.bounds = (0..nk)
            .map(|f| {
                let v = rom.eval(model, f, &keys.q(model, f));
                rom.angles
                    .specs
                    .iter()
                    .zip(&v)
                    .map(|(sp, &x)| {
                        (
                            (sp.rom_pos + opts.rom_margin_deg).max(x),
                            (sp.rom_neg + opts.rom_margin_deg).max(-x),
                        )
                    })
                    .collect()
            })
            .collect();
        Some(rom)
    } else {
        None
    };
    let pops = if opts.pops {
        let m = ((keys.fps / 30.0).round() as usize).max(1);
        let th = &opts.thresholds;
        let points: Vec<usize> = [
            Role::Hips,
            Role::LeftHand,
            Role::RightHand,
            Role::LeftFoot,
            Role::RightFoot,
        ]
        .iter()
        .filter_map(|&r| model.body_role(r))
        .collect();
        let mut pp = crate::wbto::problem::Pops {
            m,
            step: 3.0 * keys.fps / m as f64,
            points,
            rot_bound: Vec::new(),
            dv_bound: Vec::new(),
        };
        let poses: Vec<Vec<crate::math::Pose>> = (0..nk)
            .map(|f| rnea::fk(model, &keys.q(model, f)))
            .collect();
        // Keys within one stride of a span start are impacts, which lint M11 does not judge
        // on motion with declared contacts.
        let mut impact = vec![false; nk];
        for sp in &schedule.spans {
            if sp.f0 > 0 {
                let lo = sp.f0.saturating_sub(m);
                let hi = (sp.f0 + m).min(nk.saturating_sub(1));
                for x in impact.iter_mut().take(hi + 1).skip(lo) {
                    *x = true;
                }
            }
        }
        for (f, &imp) in impact.iter().enumerate() {
            let stencil = if imp { None } else { pp.stencil(nk, f) };
            let Some(ks) = stencil else {
                pp.rot_bound.push(vec![f64::INFINITY; nch]);
                pp.dv_bound.push(vec![f64::INFINITY; pp.points.len()]);
                continue;
            };
            let rb = (0..nch)
                .map(|c| {
                    let r = crate::wbto::problem::pop_rot(&|k| keys.rot[c][k], &ks);
                    (opts.pop_frac * th.pop_angle_deg).max(r.length().to_degrees())
                })
                .collect();
            let db = pp
                .points
                .iter()
                .map(|&b| {
                    let r = crate::wbto::problem::pop_pos(&|k| poses[k][b].translation, &ks);
                    (opts.pop_frac * th.pop_dv).max(pp.step * r.length())
                })
                .collect();
            pp.rot_bound.push(rb);
            pp.dv_bound.push(db);
        }
        band_w = band_w.max((4 * m + 1) * nv - 1);
        Some(pp)
    } else {
        None
    };
    Ok(Problem {
        model,
        world,
        scene,
        opts,
        nv,
        nch,
        bw,
        h,
        up: up_of(g),
        n,
        k,
        dt: keys.dt,
        reference: keys,
        points,
        spans,
        held,
        ramp,
        limits,
        tau_scale,
        ranges,
        band_w,
        effectors,
        eff_ref,
        mu_eff,
        rom,
        pops,
    })
}

fn duals(pb: &Problem) -> Duals {
    let n = pb.n;
    Duals {
        base: vec![[0.0; 6]; n],
        gap: pb.held.iter().map(|h| vec![0.0; h.len()]).collect(),
        slip: pb.held.iter().map(|h| vec![[0.0; 2]; h.len()]).collect(),
        fnorm: pb.held.iter().map(|h| vec![0.0; h.len()]).collect(),
        fric: pb.held.iter().map(|h| vec![0.0; h.len()]).collect(),
        tq: vec![vec![[0.0; 2]; pb.limits.len()]; n],
        pen: vec![vec![0.0; pb.points.len()]; n],
        rom: (0..pb.reference.len())
            .map(|_| vec![[0.0; 2]; pb.rom.as_ref().map_or(0, |r| r.angles.specs.len())])
            .collect(),
        rho_rom: 0.1,
        pop: vec![vec![0.0; pb.nch]; pb.reference.len()],
        jump: vec![vec![0.0; pb.pops.as_ref().map_or(0, |p| p.points.len())]; pb.reference.len()],
        rho_pop: 0.1,
        rho_jump: 10.0,
        rho_base: 1e3,
        rho_contact: 10.0,
        rho_cone: 1e3,
        rho_torque: 1e2,
        rho_pen: 10.0,
    }
}

/// Total cost and violations; with `jac`, the reduced banded system as well.
struct Eval {
    cost: f64,
    viol: Viol,
    sys: Option<(Band, Vec<f64>, Vec<Option<Elim>>)>,
}

fn evaluate(pb: &Problem, vars: &Vars, kin: &Kin, du: &Duals, jac: bool, mu: f64) -> Eval {
    let nv = pb.nv;
    let nk = vars.keys.len();
    let interp = if jac {
        Some(pb.interp_jac(&vars.keys, &kin.smp))
    } else {
        None
    };
    let threads = pb.opts.threads.max(1).min(pb.n.max(1));
    let chunk = pb.n.div_ceil(threads);
    struct Part {
        cost: f64,
        viol: Viol,
        band: Option<Band>,
        g: Vec<f64>,
        elims: Vec<(usize, Option<Elim>)>,
    }
    let work = |s0: usize, s1: usize| -> Part {
        let mut part = Part {
            cost: 0.0,
            viol: Viol::default(),
            band: if jac {
                Some(Band::new(nk * nv, pb.band_w))
            } else {
                None
            },
            g: if jac { vec![0.0; nk * nv] } else { Vec::new() },
            elims: Vec::new(),
        };
        for s in s0..s1 {
            let ev = pb.eval_sample(
                s,
                kin,
                &vars.forces[s],
                du,
                interp.as_deref(),
                &mut part.viol,
            );
            part.cost += ev.cost;
            if let (Some(mut ne), Some(band)) = (ev.ne, part.band.as_mut()) {
                let e = eliminate(&mut ne, mu, band, &mut part.g, nv);
                part.elims.push((s, e));
            }
        }
        part
    };
    let parts: Vec<Part> = if threads <= 1 {
        vec![work(0, pb.n)]
    } else {
        std::thread::scope(|sc| {
            let hs: Vec<_> = (0..threads)
                .map(|i| {
                    let (a, b) = (i * chunk, ((i + 1) * chunk).min(pb.n));
                    let w = &work;
                    sc.spawn(move || w(a, b))
                })
                .collect();
            hs.into_iter()
                .map(|h| match h.join() {
                    Ok(p) => p,
                    Err(_) => Part {
                        cost: f64::INFINITY,
                        viol: Viol::default(),
                        band: None,
                        g: Vec::new(),
                        elims: Vec::new(),
                    },
                })
                .collect()
        })
    };
    let mut cost = 0.0;
    let mut viol = Viol::default();
    let mut band: Option<Band> = None;
    let mut g: Vec<f64> = Vec::new();
    let mut elims: Vec<Option<Elim>> = (0..pb.n).map(|_| None).collect();
    for p in parts {
        cost += p.cost;
        merge_viol(&mut viol, &p.viol);
        if let Some(b) = p.band {
            match band.as_mut() {
                None => {
                    band = Some(b);
                    g = p.g;
                }
                Some(acc) => {
                    for (x, y) in acc.data.iter_mut().zip(&b.data) {
                        *x += y;
                    }
                    for (x, y) in g.iter_mut().zip(&p.g) {
                        *x += y;
                    }
                }
            }
        }
        for (s, e) in p.elims {
            elims[s] = e;
        }
    }
    for f in 0..nk {
        cost += match (band.as_mut(), jac) {
            (Some(b), true) => pb.eval_key(&vars.keys, f, du, &mut viol, Some((b, &mut g))),
            _ => pb.eval_key(&vars.keys, f, du, &mut viol, None),
        };
    }
    Eval {
        cost,
        viol,
        sys: band.map(|b| (b, g, elims)),
    }
}

fn merge_viol(a: &mut Viol, b: &Viol) {
    let m = |x: &mut (f64, usize), y: &(f64, usize)| {
        if y.0 > x.0 {
            *x = *y;
        }
    };
    m(&mut a.base, &b.base);
    m(&mut a.gap, &b.gap);
    m(&mut a.slip, &b.slip);
    m(&mut a.cone, &b.cone);
    m(&mut a.pen, &b.pen);
    if b.torque.0 > a.torque.0 {
        a.torque = b.torque;
    }
}

/// Multiplier update; returns nothing (the caller checks violations).
fn update_duals(pb: &Problem, vars: &Vars, kin: &Kin, du: &mut Duals) {
    let model = pb.model;
    for s in 0..pb.n {
        let bf = pb.body_forces(s, &vars.forces[s]);
        let tau = id(model, &kin.q[s], &kin.v[s], &kin.a[s], &bf);
        for (i, t) in tau.iter().enumerate().take(6) {
            let scale = if i < 3 { pb.bw } else { pb.bw * pb.h };
            du.base[s][i] += du.rho_base * t / scale;
        }
        let poses = rnea::fk(model, &kin.q[s]);
        let prev = if s > 0 {
            Some(rnea::fk(model, &kin.q[s - 1]))
        } else {
            None
        };
        for (hi, &(p, span)) in pb.held[s].iter().enumerate() {
            let pt = &pb.points[p];
            let pw = poses[pt.body].transform_point(pt.local);
            let (sdf, n) = match pb.scene.query_on(pb.spans[span].surface, pw) {
                Some(h) => (h.sdf, h.normal),
                None => (0.0, pb.up),
            };
            du.gap[s][hi] += du.rho_contact * sdf / crate::wbto::problem::GAP_UNIT;
            if s > 0 && pb.held[s - 1].iter().any(|&(pp, sp)| pp == p && sp == span) {
                if let Some(pz) = prev.as_ref() {
                    let d = pw - pz[pt.body].transform_point(pt.local);
                    let t1 = n.any_orthonormal_vector();
                    let t2 = n.cross(t1);
                    du.slip[s][hi][0] +=
                        du.rho_contact * d.dot(t1) / crate::wbto::problem::SLIP_UNIT;
                    du.slip[s][hi][1] +=
                        du.rho_contact * d.dot(t2) / crate::wbto::problem::SLIP_UNIT;
                }
            }
            let f = vars.forces[s][hi] / pb.bw;
            let fnn = f.dot(n);
            let ft = f - n * fnn;
            let ftn = (ft.length_squared() + 1e-8).sqrt() - 1e-4;
            let mu = pb.mu_eff[span];
            du.fnorm[s][hi] = (du.fnorm[s][hi] + du.rho_cone * (-fnn)).max(0.0);
            du.fric[s][hi] = (du.fric[s][hi] + du.rho_cone * (ftn - mu * fnn)).max(0.0);
        }
        for (li, l) in pb.limits.iter().enumerate() {
            let (comp, _, _) = pb.comp(l, &tau, kin.smp.rot[l.body][s]);
            let (ap, an) = pb.allowed(l);
            if l.lim_pos.is_finite() && l.lim_pos > 0.0 {
                let gp = (comp - ap) / l.lim_pos;
                du.tq[s][li][0] = (du.tq[s][li][0] + du.rho_torque * gp).max(0.0);
            }
            if l.lim_neg.is_finite() && l.lim_neg > 0.0 {
                let gn = (-comp - an) / l.lim_neg;
                du.tq[s][li][1] = (du.tq[s][li][1] + du.rho_torque * gn).max(0.0);
            }
        }
        if !pb.scene.is_empty() {
            for (p, pt) in pb.points.iter().enumerate() {
                if pb.held[s].iter().any(|&(hp, _)| hp == p) {
                    continue;
                }
                let pw = poses[pt.body].transform_point(pt.local);
                if let Some(hit) = pb.scene.query(pw) {
                    let gp = -hit.sdf / crate::wbto::problem::PEN_UNIT;
                    du.pen[s][p] = (du.pen[s][p] + du.rho_pen * gp).max(0.0);
                }
            }
        }
    }
    if let Some(rom) = pb.rom.as_ref() {
        for f in 0..vars.keys.len() {
            let vals = rom.eval(model, f, &vars.keys.q(model, f));
            for (i, (&v, &(bp, bn))) in vals.iter().zip(&rom.bounds[f]).enumerate() {
                for (side, g) in [(0, v - bp), (1, -v - bn)] {
                    if g.is_finite() {
                        du.rom[f][i][side] = (du.rom[f][i][side] + du.rho_rom * g).max(0.0);
                    }
                }
            }
        }
    }
}

fn update_pop_duals(pb: &Problem, vars: &Vars, du: &mut Duals) {
    let Some(pp) = pb.pops.as_ref() else {
        return;
    };
    let model = pb.model;
    let keys = &vars.keys;
    let nk = keys.len();
    let poses: Vec<Vec<crate::math::Pose>> = (0..nk)
        .map(|f| rnea::fk(model, &keys.q(model, f)))
        .collect();
    for f in 0..nk {
        let Some(ks) = pp.stencil(nk, f) else {
            continue;
        };
        for c in 0..pb.nch {
            let r = crate::wbto::problem::pop_rot(&|k| keys.rot[c][k], &ks);
            let g = r.length().to_degrees() - pp.rot_bound[f][c];
            du.pop[f][c] = (du.pop[f][c] + du.rho_pop * g).max(0.0);
        }
        for (i, &b) in pp.points.iter().enumerate() {
            let r = crate::wbto::problem::pop_pos(&|k| poses[k][b].translation, &ks);
            let g = pp.step * r.length() - pp.dv_bound[f][i];
            du.jump[f][i] = (du.jump[f][i] + du.rho_jump * g).max(0.0);
        }
    }
}

fn converged(o: &Options, v: &Viol) -> bool {
    v.base.0 <= o.tol_base
        && v.gap.0 <= o.tol_gap
        && v.slip.0 <= o.tol_slip
        && v.cone.0 <= o.tol_cone
        && v.torque.0 <= o.tol_torque
        && v.pen.0 <= o.tol_pen
        && v.rom.0 <= o.tol_rom
        && v.pop.0 <= o.tol_pop
        && v.jump.0 <= o.tol_jump
}

/// Project `reference` (with contact `schedule`) onto full rigid-body dynamics of `character`
/// in `world`. See the module docs.
pub fn project(
    world: &World,
    character: &Character,
    reference: &MotionClip,
    schedule: &Schedule,
    opts: &Options,
) -> Result<Projected> {
    let t_start = Instant::now();
    check_input(character, reference)?;
    let mut mo = ModelOptions::new(world.rules.gravity);
    mo.inertia = opts.inertia;
    let model = Model::build(character, &mo)?;
    let pb = setup(world, character, &model, reference, schedule, opts)?;
    let nv = pb.nv;
    let mut vars = Vars {
        keys: pb.reference.clone(),
        forces: pb.held.iter().map(|h| vec![V3::ZERO; h.len()]).collect(),
    };
    let mut du = duals(&pb);
    let mut mu = 1e-4;
    let mut iterations = 0;
    let mut outer = 0;
    let mut kin = pb.kin(&vars.keys);
    let mut last = evaluate(&pb, &vars, &kin, &du, false, mu);
    let mut prev_viol = f64::INFINITY;
    let mut done = false;
    // Least-violating iterate (worst violation relative to its tolerance), returned when the
    // projection does not converge.
    let mut best: Option<(f64, Vars, Viol, f64)> = None;
    let log = |m: String| {
        if opts.verbose {
            eprintln!("wbto: {m}");
        }
    };
    while outer < opts.max_outer && !done {
        outer += 1;
        for _inner in 0..opts.max_inner {
            let ev = evaluate(&pb, &vars, &kin, &du, true, mu);
            iterations += 1;
            let Some((band0, g, elims)) = ev.sys else {
                break;
            };
            let c0 = ev.cost;
            let mut accepted = false;
            for _try in 0..10 {
                let mut band = band0.clone();
                let maxd = (0..band.n).map(|i| band.diag(i)).fold(0.0, f64::max);
                for i in 0..band.n {
                    let d = band.diag(i);
                    band.add(i, i, mu * d.max(1e-9 * maxd) + 1e-12);
                }
                if band.cholesky().is_err() {
                    mu *= 10.0;
                    continue;
                }
                let rhs: Vec<f64> = g.iter().map(|x| -x).collect();
                let dk = band.solve(&rhs);
                // Trust region: no channel rotates by more than `max_step_rot` per step (more
                // damping otherwise).
                let mut big: f64 = 0.0;
                for f in 0..vars.keys.len() {
                    for c in 0..pb.nch {
                        let d = f * nv + crate::wbto::traj::chan_dof(&model, c);
                        big = big.max(V3::new(dk[d], dk[d + 1], dk[d + 2]).length());
                    }
                }
                if big > opts.max_step_rot {
                    mu *= 10.0;
                    continue;
                }
                let cap = 1.0;
                let dfs: Vec<Option<Vec<f64>>> = elims
                    .iter()
                    .map(|e| e.as_ref().map(|e| force_step(e, &dk, nv)))
                    .collect();
                // The force block was damped at evaluation time; backtrack along the joint
                // (descent) direction before raising the damping.
                let mut done_try = false;
                for a0 in [1.0, 0.3, 0.1] {
                    let alpha = a0 * cap;
                    let mut cand = vars.clone();
                    let step: Vec<f64> = dk.iter().map(|x| x * alpha).collect();
                    cand.keys.retract(&model, &step);
                    for (s, df) in dfs.iter().enumerate() {
                        if let Some(df) = df {
                            for (i, f) in cand.forces[s].iter_mut().enumerate() {
                                *f += V3::new(df[3 * i], df[3 * i + 1], df[3 * i + 2]) * alpha;
                            }
                        }
                    }
                    let ckin = pb.kin(&cand.keys);
                    let ce = evaluate(&pb, &cand, &ckin, &du, false, mu);
                    if ce.cost.is_finite() && ce.cost < c0 {
                        let rel = (c0 - ce.cost) / c0.max(1e-300);
                        vars = cand;
                        kin = ckin;
                        last = ce;
                        if a0 == 1.0 {
                            mu = (mu / 3.0).max(1e-9);
                        }
                        accepted = true;
                        log(format!(
                            "outer {outer} it {iterations}: cost {c0:.4e} -> {:.4e} (mu {mu:.1e}, step {alpha:.2}) base {:.2e} gap {:.2e} slip {:.2e} cone {:.2e} tq {:.2e} pen {:.2e} rom {:.2} pop {:.2} jump {:.3}",
                            last.cost, last.viol.base.0, last.viol.gap.0, last.viol.slip.0, last.viol.cone.0,
                            last.viol.torque.0, last.viol.pen.0, last.viol.rom.0, last.viol.pop.0, last.viol.jump.0
                        ));
                        if rel < 1e-5 {
                            accepted = false; // stationary for this round
                        }
                        done_try = true;
                        break;
                    }
                }
                if done_try {
                    break;
                }
                mu *= 10.0;
            }
            if !accepted {
                break;
            }
        }
        if converged(opts, &last.viol) {
            done = true;
            break;
        }
        let v = &last.viol;
        let worst = (v.base.0 / opts.tol_base)
            .max(v.gap.0 / opts.tol_gap)
            .max(v.slip.0 / opts.tol_slip)
            .max(v.cone.0 / opts.tol_cone)
            .max(v.torque.0 / opts.tol_torque)
            .max(v.pen.0 / opts.tol_pen)
            .max(v.rom.0 / opts.tol_rom)
            .max(v.pop.0 / opts.tol_pop)
            .max(v.jump.0 / opts.tol_jump);
        if best.as_ref().is_none_or(|b| worst < b.0) {
            best = Some((worst, vars.clone(), last.viol.clone(), last.cost));
        }
        // Multiplier and penalty updates.
        update_duals(&pb, &vars, &kin, &mut du);
        update_pop_duals(&pb, &vars, &mut du);
        let v = &last.viol;
        if worst > 0.25 * prev_viol {
            let grow = |r: &mut f64, x: f64, tol: f64| {
                if x > tol {
                    *r = (*r * 10.0).min(1e9);
                }
            };
            grow(&mut du.rho_base, v.base.0, opts.tol_base);
            grow(
                &mut du.rho_contact,
                v.gap.0.max(v.slip.0 * opts.tol_gap / opts.tol_slip),
                opts.tol_gap,
            );
            grow(&mut du.rho_cone, v.cone.0, opts.tol_cone);
            grow(&mut du.rho_torque, v.torque.0, opts.tol_torque);
            grow(&mut du.rho_pen, v.pen.0, opts.tol_pen);
            grow(&mut du.rho_rom, v.rom.0, opts.tol_rom);
            grow(&mut du.rho_pop, v.pop.0, opts.tol_pop);
            grow(&mut du.rho_jump, v.jump.0, opts.tol_jump);
        }
        prev_viol = worst;
        last = evaluate(&pb, &vars, &kin, &du, false, mu);
        mu = 1e-4;
    }
    let (mut viol, mut cost) = (last.viol.clone(), last.cost);
    if !done {
        if let Some((_, bv, bviol, bcost)) = best {
            vars = bv;
            kin = pb.kin(&vars.keys);
            viol = bviol;
            cost = bcost;
        }
    }
    let wall_s = t_start.elapsed().as_secs_f64();
    finish(
        world, character, reference, schedule, &pb, &vars, &kin, &viol, done, iterations, outer,
        wall_s, cost,
    )
}

#[expect(
    clippy::too_many_arguments,
    reason = "assembles the outputs from every piece of the solve"
)]
fn finish(
    world: &World,
    character: &Character,
    reference: &MotionClip,
    schedule: &Schedule,
    pb: &Problem,
    vars: &Vars,
    kin: &Kin,
    viol: &Viol,
    converged: bool,
    iterations: usize,
    outer: usize,
    wall_s: f64,
    cost: f64,
) -> Result<Projected> {
    let model = pb.model;
    let ch = schedule.character(character);
    let sk = &ch.skeleton;
    let mut ref_clip = reference.clone();
    // Spans on skeleton points (extra points included through the augmented character).
    ref_clip.contacts = schedule.spans.clone();
    let clip = vars.keys.to_clip(model, sk, &ref_clip)?;
    let internal = vars.keys.to_internal_clip(model, sk, &ref_clip, &kin.smp)?;
    let mut torques = Vec::with_capacity(pb.n);
    let mut forces_out = Vec::with_capacity(pb.n);
    let mut max_ratio: f64 = 0.0;
    for s in 0..pb.n {
        let bf = pb.body_forces(s, &vars.forces[s]);
        let tau = id(model, &kin.q[s], &kin.v[s], &kin.a[s], &bf);
        let poses = rnea::fk(model, &kin.q[s]);
        for l in &pb.limits {
            let (comp, _, _) = pb.comp(l, &tau, kin.smp.rot[l.body][s]);
            let lim = if comp >= 0.0 { l.lim_pos } else { l.lim_neg };
            if lim.is_finite() && lim > 0.0 {
                max_ratio = max_ratio.max(comp.abs() / lim);
            }
        }
        let cf: Vec<ContactForce> = pb.held[s]
            .iter()
            .zip(&vars.forces[s])
            .map(|(&(p, span), f)| {
                let pt = &pb.points[p];
                let pos = poses[pt.body].transform_point(pt.local);
                let hit = pb.scene.query_on(pb.spans[span].surface, pos);
                ContactForce {
                    point: p,
                    body: pt.body,
                    pos,
                    normal: hit.map_or(pb.up, |h| h.normal),
                    mu: pb.mu_eff[span],
                    force: *f,
                    surface: hit.map(|h| h.body),
                }
            })
            .collect();
        torques.push(tau);
        forces_out.push(cf);
    }
    let findings = findings(pb, &ch, &clip, viol, converged, max_ratio);
    let unknowns = vars.keys.len() * pb.nv + vars.forces.iter().map(|f| 3 * f.len()).sum::<usize>();
    let report = WbtoReport {
        converged,
        iterations,
        outer,
        wall_s,
        keys: vars.keys.len(),
        samples: pb.n,
        unknowns,
        cost,
        base: viol.base.0,
        gap: viol.gap.0,
        slip: viol.slip.0,
        cone: viol.cone.0,
        torque: viol.torque.0,
        pen: viol.pen.0,
        rom: viol.rom.0,
        pop: viol.pop.0,
        jump: viol.jump.0,
        max_torque_ratio: max_ratio,
        findings,
        notes: {
            let mut notes = model.notes.clone();
            let flight = pb.held.iter().filter(|h| h.is_empty()).count();
            if flight > 0 {
                let runs = (0..pb.n)
                    .filter(|&s| pb.held[s].is_empty() && (s == 0 || !pb.held[s - 1].is_empty()))
                    .count();
                notes.push(format!(
                    "{flight} of {} samples ({:.2} s) have no held contact (ballistic), in {runs} run(s)",
                    pb.n,
                    flight as f64 * pb.dt
                ));
            }
            notes
        },
    };
    // The returned model carries the schedule's extra points too (e.g. the planner's ischial
    // point), so exports of it (MJCF sites) and labels name every point that holds force.
    // Contact points do not change the mass model.
    let out_model = if schedule.extra_points.is_empty() {
        model.clone()
    } else {
        let mut mo = ModelOptions::new(world.rules.gravity);
        mo.inertia = pb.opts.inertia;
        match Model::build(&ch, &mo) {
            Ok(m) if m.nv == model.nv && m.bodies.len() == model.bodies.len() => m,
            _ => model.clone(),
        }
    };
    Ok(Projected {
        clip,
        internal,
        character: ch,
        model: out_model,
        q: kin.q.clone(),
        v: kin.v.clone(),
        a: kin.a.clone(),
        torques,
        contact_forces: forces_out,
        report,
    })
}

fn frame_range(pb: &Problem, clip: &MotionClip, s: usize) -> Option<(i32, i32)> {
    let f = (s + pb.k / 2) / pb.k;
    let f = f as i32 + clip.frame_start;
    Some((f, f))
}

fn findings(
    pb: &Problem,
    ch: &Character,
    clip: &MotionClip,
    v: &Viol,
    converged: bool,
    max_ratio: f64,
) -> Vec<Finding> {
    let how = Provenance::Estimated {
        reason: "WBTO_PROJECTION".into(),
    };
    let o = pb.opts;
    let f = |code: &str,
             sev: Severity,
             subject: &str,
             frames,
             value,
             limit,
             unit,
             msg: String,
             fix: Option<String>| Finding {
        code: code.into(),
        severity: sev,
        subject: subject.into(),
        frames,
        value,
        limit,
        unit,
        message: msg,
        fix,
        how: how.clone(),
    };
    let mut out = Vec::new();
    if converged {
        out.push(f(
            "WBTO_CONVERGED",
            Severity::Pass,
            &ch.name,
            None,
            max_ratio,
            o.torque_frac,
            "",
            format!(
                "dynamically consistent: base residual {:.1e} BW, peak torque {:.0}% of limit",
                v.base.0,
                100.0 * max_ratio
            ),
            None,
        ));
        return out;
    }
    if v.base.0 > o.tol_base {
        out.push(f(
            "WBTO_BASE",
            Severity::Fail,
            &ch.name,
            frame_range(pb, clip, v.base.1),
            v.base.0,
            o.tol_base,
            "BW",
            format!(
                "contacts cannot supply the motion: residual {:.1}% BW remains",
                100.0 * v.base.0
            ),
            Some("add support, slow the motion or change the contact schedule".into()),
        ));
    }
    if v.torque.0 > o.tol_torque {
        let (g, s, li) = v.torque;
        let l = &pb.limits[li];
        let need = o.torque_frac + g;
        out.push(f(
            "WBTO_TORQUE",
            Severity::Fail,
            &l.joint,
            frame_range(pb, clip, s),
            need,
            o.torque_frac,
            "x limit",
            format!(
                "{} needs {:.2}x its torque limit ({:.2}x the allowed {:.0}%)",
                l.joint,
                need,
                need / o.torque_frac,
                100.0 * o.torque_frac
            ),
            Some("slow or soften the movement, or give the character more strength".into()),
        ));
    }
    if v.cone.0 > o.tol_cone {
        out.push(f(
            "WBTO_FRICTION",
            Severity::Fail,
            &ch.name,
            frame_range(pb, clip, v.cone.1),
            v.cone.0,
            o.tol_cone,
            "BW",
            format!(
                "contact force outside its friction cone by {:.1}% BW",
                100.0 * v.cone.0
            ),
            Some("a grippier surface or a smaller horizontal acceleration".into()),
        ));
    }
    if v.gap.0 > o.tol_gap || v.slip.0 > o.tol_slip {
        out.push(f(
            "WBTO_CONTACT",
            Severity::Fail,
            &ch.name,
            frame_range(pb, clip, v.gap.1.max(v.slip.1)),
            v.gap.0.max(v.slip.0),
            o.tol_gap,
            "m",
            format!(
                "held contacts not exact: gap {:.1} mm, slip {:.3} mm per sample",
                1e3 * v.gap.0,
                1e3 * v.slip.0
            ),
            Some("check the contact schedule against the geometry".into()),
        ));
    }
    if v.pen.0 > o.tol_pen {
        out.push(f(
            "WBTO_PENETRATION",
            Severity::Fail,
            &ch.name,
            frame_range(pb, clip, v.pen.1),
            v.pen.0,
            o.tol_pen,
            "m",
            format!(
                "a free contact point is {:.1} mm inside the scene",
                1e3 * v.pen.0
            ),
            None,
        ));
    }
    if v.rom.0 > o.tol_rom {
        let (name, side) = pb
            .rom
            .as_ref()
            .and_then(|r| r.angles.specs.get(v.rom.2))
            .map_or(("joint".to_string(), ""), |sp| {
                (sp.joint.clone(), sp.pos_name)
            });
        let fr = v.rom.1 as i32 + clip.frame_start;
        out.push(f(
            "WBTO_ROM",
            Severity::Fail,
            &ch.name,
            Some((fr, fr)),
            v.rom.0,
            o.tol_rom,
            "deg",
            format!(
                "{name} ({side} side) stays {:.1} deg beyond its range of motion",
                v.rom.0
            ),
            None,
        ));
    }
    if v.pop.0 > o.tol_pop {
        let name = pb
            .model
            .bodies
            .get(v.pop.2)
            .map_or("joint".to_string(), |b| {
                ch.skeleton.joints[b.joint].name.clone()
            });
        let fr = v.pop.1 as i32 + clip.frame_start;
        out.push(f(
            "WBTO_POP",
            Severity::Fail,
            &ch.name,
            Some((fr, fr)),
            v.pop.0,
            o.tol_pop,
            "deg",
            format!(
                "{name} stays {:.1} deg off its neighbours' curve beyond the M11 bound",
                v.pop.0
            ),
            None,
        ));
    }
    if v.jump.0 > o.tol_jump {
        let name = pb
            .pops
            .as_ref()
            .and_then(|p| p.points.get(v.jump.2))
            .map_or("point".to_string(), |&b| {
                ch.skeleton.joints[pb.model.bodies[b].joint].name.clone()
            });
        let fr = v.jump.1 as i32 + clip.frame_start;
        out.push(f(
            "WBTO_JUMP",
            Severity::Fail,
            &ch.name,
            Some((fr, fr)),
            v.jump.0,
            o.tol_jump,
            "m/s",
            format!(
                "{name} keeps a velocity step {:.2} m/s beyond the M11 bound",
                v.jump.0
            ),
            None,
        ));
    }
    if out.is_empty() {
        out.push(f(
            "WBTO_STALLED",
            Severity::Warn,
            &ch.name,
            None,
            0.0,
            0.0,
            "",
            "the solver stopped before every constraint met its tolerance".into(),
            None,
        ));
    }
    out
}

/// Samples of a projected result (for callers that need the track).
pub fn samples_of(p: &Projected) -> Samples {
    let (pos, rot): (Vec<V3>, Vec<Vec<crate::math::Quat>>) = {
        let nb = p.model.bodies.len();
        let mut rot = vec![Vec::with_capacity(p.q.len()); nb];
        let mut pos = Vec::with_capacity(p.q.len());
        for q in &p.q {
            let (x, r) = crate::wbto::traj::split_q(&p.model, q);
            pos.push(x);
            for (c, rc) in r.into_iter().enumerate() {
                rot[c].push(rc);
            }
        }
        (pos, rot)
    };
    Samples { pos, rot }
}

/// Consistency check of the assembled Gauss–Newton gradient against finite differences of the
/// cost along a deterministic pseudo-random direction (keys and forces). Returns
/// `(analytic, numeric)` directional derivatives at the reference with forces `f0` (N, same
/// on every held point, along the surface normal) and zero multipliers. Modes: 0 all, 1 keys,
/// 2 forces, 3 base translation, 4 base rotation, 5 joints, 6 keys with the pop and
/// velocity-step bounds halved (so the M11 rows are active at the reference).
#[doc(hidden)]
#[expect(
    clippy::too_many_arguments,
    reason = "test hook; every argument selects part of the check"
)]
pub fn gradient_check(
    world: &World,
    character: &Character,
    reference: &MotionClip,
    schedule: &Schedule,
    opts: &Options,
    f0: f64,
    eps: f64,
    mode: usize,
    rho: Option<[f64; 5]>,
) -> Result<(f64, f64)> {
    let mut mo = ModelOptions::new(world.rules.gravity);
    mo.inertia = opts.inertia;
    let model = Model::build(character, &mo)?;
    let mut pb = setup(world, character, &model, reference, schedule, opts)?;
    if mode == 6 {
        if let Some(pp) = pb.pops.as_mut() {
            pp.rot_bound.iter_mut().flatten().for_each(|b| *b *= 0.5);
            pp.dv_bound.iter_mut().flatten().for_each(|b| *b *= 0.5);
        }
    }
    let nv = pb.nv;
    let vars = Vars {
        keys: pb.reference.clone(),
        forces: pb.held.iter().map(|h| vec![pb.up * f0; h.len()]).collect(),
    };
    let mut du = duals(&pb);
    if let Some(r) = rho {
        du.rho_base = r[0];
        du.rho_contact = r[1];
        du.rho_cone = r[2];
        du.rho_torque = r[3];
        du.rho_pen = r[4];
    }
    let kin = pb.kin(&vars.keys);
    let interp = pb.interp_jac(&vars.keys, &kin.smp);
    let nk = vars.keys.len();
    let mut seed = 12345u64;
    let mut rnd = || {
        seed = seed
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((seed >> 11) as f64 / (1u64 << 53) as f64) - 0.5
    };
    let kscale = if mode == 2 { 0.0 } else { 1.0 };
    let fscale = if mode == 0 || mode == 2 { 1.0 } else { 0.0 };
    let dk: Vec<f64> = (0..nk * nv)
        .map(|i| {
            let d = i % nv;
            let keep = match mode {
                3 => d < 3,
                4 => (3..6).contains(&d),
                5 => d >= 6,
                _ => true,
            };
            rnd() * if keep { kscale } else { 0.0 }
        })
        .collect();
    let df: Vec<Vec<V3>> = pb
        .held
        .iter()
        .map(|h| {
            h.iter()
                .map(|_| V3::new(rnd(), rnd(), rnd()) * pb.bw * 0.1 * fscale)
                .collect()
        })
        .collect();
    let mut ana = 0.0;
    let mut viol = Viol::default();
    for (s, dfs) in df.iter().enumerate().take(pb.n) {
        let ev = pb.eval_sample(s, &kin, &vars.forces[s], &du, Some(&interp), &mut viol);
        if let Some(ne) = ev.ne {
            let o = ne.klo * nv;
            for i in 0..ne.cols {
                ana += 2.0 * ne.gk[i] * dk[o + i];
            }
            for (i, f) in dfs.iter().enumerate() {
                for ax in 0..3 {
                    ana += 2.0 * ne.gf[3 * i + ax] * f[ax];
                }
            }
        }
    }
    let mut band = Band::new(nk * nv, pb.band_w);
    let mut g = vec![0.0; nk * nv];
    for f in 0..nk {
        pb.eval_key(&vars.keys, f, &du, &mut viol, Some((&mut band, &mut g)));
    }
    ana += 2.0 * g.iter().zip(&dk).map(|(a, b)| a * b).sum::<f64>();
    let cost_at = |t: f64| {
        let mut v2 = vars.clone();
        let step: Vec<f64> = dk.iter().map(|x| x * t).collect();
        v2.keys.retract(&model, &step);
        for (fs, d) in v2.forces.iter_mut().zip(&df) {
            for (f, x) in fs.iter_mut().zip(d) {
                *f += *x * t;
            }
        }
        let k2 = pb.kin(&v2.keys);
        evaluate(&pb, &v2, &k2, &du, false, 0.0).cost
    };
    let num = (cost_at(eps) - cost_at(-eps)) / (2.0 * eps);
    Ok((ana, num))
}
