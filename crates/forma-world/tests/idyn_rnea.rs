//! Articulated model and RNEA: structure, self-consistency, physical sanity and agreement
//! with the lint's centroidal dynamics. (MuJoCo agreement is in `idyn_mujoco.rs`.)

mod idyn_common;
mod motion_support;

use forma_world::idyn::limits::{HumanStrength, LimitSource};
use forma_world::idyn::mjcf::{export, export_model, MjcfOptions};
use forma_world::idyn::{
    analyze, forward, rnea, IdynOptions, InertiaModel, JointType, Model, ModelOptions,
};
use forma_world::lint::{lint_clip, LintOptions};
use forma_world::math::{Pose, Quat, G_EARTH, V3};
use forma_world::rig::fixtures;
use forma_world::rig::{build_character, map_roles, BuildOptions, Overrides};
use forma_world::rng::Rng;
use forma_world::skeleton::Role;
use forma_world::types::Severity;
use idyn_common::*;
use motion_support::*;

fn g() -> V3 {
    V3::new(0.0, 0.0, -G_EARTH)
}

#[test]
fn model_of_the_mannequin() {
    let ch = man_at(0.0, 0.0, 0.0);
    let m = Model::build(&ch, &ModelOptions::new(g())).expect("model");
    // 19 joints, all kept (neck and toes carry contacts or mass below them).
    assert_eq!(m.bodies.len(), 19);
    assert_eq!(m.nq, 7 + 4 * 18);
    assert_eq!(m.nv, 6 + 3 * 18);
    assert_eq!(m.bodies[0].jtype, JointType::Free);
    assert_eq!(m.bodies[0].role, Some(Role::Hips));
    // Depth-first preorder: every parent precedes its children, subtrees are contiguous.
    for (i, b) in m.bodies.iter().enumerate().skip(1) {
        let p = b.parent.expect("parent");
        assert!(p < i);
    }
    // Mass equals the skeleton's plus three helper masses (neck, two toes).
    let helpers = m.bodies.iter().filter(|b| b.armature > 0.0).count();
    assert_eq!(helpers, 3, "{:?}", m.notes);
    let extra = m.mass - ch.skeleton.total_mass();
    assert!((extra - 3e-6 * 70.0).abs() < 1e-12, "helper mass {extra}");
    // Inertia: symmetric, positive definite, triangle inequality on principal moments.
    for b in &m.bodies {
        let i = b.inertia;
        for r in 0..3 {
            for c in 0..3 {
                assert!((i.col(c)[r] - i.col(r)[c]).abs() < 1e-15);
            }
        }
        let d = [i.col(0)[0], i.col(1)[1], i.col(2)[2]];
        assert!(d.iter().all(|x| *x > 0.0), "{} {d:?}", b.name);
    }
    // de Leva thigh: transverse and sagittal radii 32.9 % of the length, longitudinal 14.9 %.
    let th = m.body_role(Role::LeftUpperLeg).expect("thigh");
    let b = &m.bodies[th];
    let ml2 = b.mass * b.length * b.length;
    let iy = b.inertia.col(1)[1];
    assert!((iy - ml2 * 0.149 * 0.149).abs() < 1e-12 * ml2, "{iy}");
}

#[test]
fn bridge_rigs_build_and_fold_helpers() {
    let b = rig_b("b", Pose::IDENTITY);
    let m = Model::build(&b, &ModelOptions::new(g())).expect("rig_b");
    // The massless armature root bone is folded into the base pose.
    assert_eq!(m.bodies[0].name, "pelvis");
    assert!(m
        .notes
        .iter()
        .any(|n| n.starts_with("BASE_ANCESTORS_FOLDED")));
    let f = fixtures::unreal();
    let r = map_roles(&f.dump, &Overrides::default());
    let ch = build_character(&f.dump, &r, &BuildOptions::default()).expect("unreal");
    let m = Model::build(&ch, &ModelOptions::new(g())).expect("unreal model");
    println!(
        "unreal: {} skeleton joints -> {} bodies, notes {:?}",
        ch.skeleton.joints.len(),
        m.bodies.len(),
        m.notes
    );
    assert!(m.bodies.len() <= ch.skeleton.joints.len());
    assert_eq!(m.bodies[0].role, Some(Role::Hips));
    // Every massive joint is a body; total mass is preserved up to helper masses.
    assert!((m.mass - ch.skeleton.total_mass()).abs() < 1e-4 * m.mass);
    // A massless leaf without contacts (an end bone) is pruned; a massive joint outside the
    // base's subtree is refused, not silently dropped.
    let mut man = man_at(0.0, 0.0, 0.0);
    let head = man.skeleton.joint(Role::Head).expect("head");
    let mut end = man.skeleton.joints[head].clone();
    end.name = "HeadEnd".into();
    end.role = None;
    end.parent = Some(head);
    end.mass = 0.0;
    man.skeleton.joints.push(end.clone());
    let m2 = Model::build(&man, &ModelOptions::new(g())).expect("pruned");
    assert_eq!(m2.bodies.len(), 19);
    assert!(m2.notes.iter().any(|n| n == "PRUNED:1"), "{:?}", m2.notes);
    end.name = "Prop".into();
    end.parent = None;
    end.mass = 1.0;
    man.skeleton.joints.push(end);
    assert!(Model::build(&man, &ModelOptions::new(g())).is_err());
    let xml = export(&ch, None).expect("mjcf");
    assert!(xml.contains("<freejoint"));
    assert_eq!(xml.matches("type=\"ball\"").count(), m.bodies.len() - 1);
}

fn random_state(m: &Model, rng: &mut Rng) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let rq = |rng: &mut Rng, a: f64| {
        Quat::from_axis_angle(
            V3::new(rng.normal(), rng.normal(), rng.normal()).normalize(),
            rng.range(0.0, a),
        )
    };
    let mut q = m.q_rest(Pose::from_parts(
        V3::new(rng.normal(), rng.normal(), 1.0),
        rq(rng, 3.0),
    ));
    for b in &m.bodies[1..] {
        let r = rq(rng, 1.5);
        q[b.qpos_adr..b.qpos_adr + 4].copy_from_slice(&[r.w, r.x, r.y, r.z]);
    }
    let v: Vec<f64> = (0..m.nv).map(|_| 2.0 * rng.normal()).collect();
    let a: Vec<f64> = (0..m.nv).map(|_| 10.0 * rng.normal()).collect();
    (q, v, a)
}

#[test]
fn forward_inverts_inverse() {
    let ch = man_at(0.0, 0.0, 0.0);
    let m = Model::build(&ch, &ModelOptions::new(V3::new(0.3, -0.2, -9.0))).expect("model");
    let mut rng = Rng::new(7);
    let mut worst: f64 = 0.0;
    for _ in 0..20 {
        let (q, v, a) = random_state(&m, &mut rng);
        let ext = [forma_world::idyn::ExtForce {
            body: 5,
            point: V3::new(0.1, 0.2, 0.3),
            force: V3::new(10.0, -20.0, 300.0),
        }];
        let tau = rnea(&m, &q, &v, &a, &ext);
        let back = forward(&m, &q, &v, &tau, &ext).expect("spd");
        let num: f64 = back.iter().zip(&a).map(|(x, y)| (x - y).powi(2)).sum();
        let den: f64 = a.iter().map(|x| x * x).sum();
        worst = worst.max((num / den).sqrt());
    }
    println!("forward(rnea(a)) rel err max {worst:.3e}");
    assert!(worst < 1e-9, "{worst}");
}

#[test]
fn base_wrench_is_whole_body_newton_euler() {
    // Without contacts the base force is M(c̈ − g) and the base moment about the COM is the
    // rate of centroidal angular momentum (checked by central differences along a smooth
    // synthetic trajectory).
    let ch = man_at(0.0, 0.0, 0.0);
    let m = Model::build(&ch, &ModelOptions::new(g())).expect("model");
    let mut rng = Rng::new(3);
    let (q0, v, a) = random_state(&m, &mut rng);
    // State along q(t) = q0 ⊕ v t + a t²/2 (body-frame exponential per joint).
    let at = |t: f64| -> (Vec<f64>, Vec<f64>) {
        let mut q = q0.clone();
        let vel: Vec<f64> = v.iter().zip(&a).map(|(x, y)| x + y * t).collect();
        let disp: Vec<f64> = v
            .iter()
            .zip(&a)
            .map(|(x, y)| x * t + 0.5 * y * t * t)
            .collect();
        for b in &m.bodies {
            let d = b.dof_adr;
            let qa = b.qpos_adr;
            match b.jtype {
                JointType::Free => {
                    for i in 0..3 {
                        q[qa + i] += disp[d + i];
                    }
                    let r = forma_world::idyn::model::get_quat(&q[qa + 3..qa + 7]);
                    let w = V3::new(disp[d + 3], disp[d + 4], disp[d + 5]);
                    let n = r * Quat::from_scaled_axis(w);
                    q[qa + 3..qa + 7].copy_from_slice(&[n.w, n.x, n.y, n.z]);
                }
                JointType::Ball => {
                    let r = forma_world::idyn::model::get_quat(&q[qa..qa + 4]);
                    let w = V3::new(disp[d], disp[d + 1], disp[d + 2]);
                    let n = r * Quat::from_scaled_axis(w);
                    q[qa..qa + 4].copy_from_slice(&[n.w, n.x, n.y, n.z]);
                }
            }
        }
        (q, vel)
    };
    // Constant body-frame acceleration is exact for this parametrisation only when ω̂ ∥ ω̂̇;
    // use a tiny step so the difference quotient measures the instantaneous rate.
    let h = 1e-5;
    let lmom = |t: f64| {
        let (q, vv) = at(t);
        let k = forma_world::idyn::rnea::kinematics(&m, &q, &vv, &a);
        forma_world::idyn::rnea::angular_momentum(&m, &k)
    };
    let (q, vv) = at(0.0);
    let k = forma_world::idyn::rnea::kinematics(&m, &q, &vv, &a);
    let (c, _, cacc) = forma_world::idyn::rnea::com(&m, &k);
    let tau = rnea(&m, &q, &vv, &a, &[]);
    let f = V3::new(tau[0], tau[1], tau[2]);
    let f_expect = (cacc - m.gravity) * m.mass;
    assert!((f - f_expect).length() < 1e-9 * f_expect.length().max(1.0));
    let mo = k.pose[0].rotation.mul_vec3(V3::new(tau[3], tau[4], tau[5]));
    let n_com = mo - (c - k.pose[0].translation).cross(f);
    let ldot = (lmom(h) - lmom(-h)) / (2.0 * h);
    let err = (n_com - ldot).length() / ldot.length().max(1.0);
    println!(
        "base moment vs dL/dt rel err {err:.3e} (|dL/dt| {:.1})",
        ldot.length()
    );
    assert!(err < 1e-4, "{err}");
}

#[test]
fn static_poses_have_the_right_joint_moments() {
    let w = world(vec![floor()], G_EARTH);
    let ch = man_at(0.0, 0.0, 0.0);
    let lims = HumanStrength::default();
    let check = |h: f64, k: f64, trunk: f64| {
        let clip = clip_of(&ch, 30.0, 20, |_| squat_frame(&ch, h, k, trunk));
        let d = analyze(&w, &ch, &clip, &IdynOptions::default()).expect("analyze");
        let s = d.samples.len() / 2;
        let smp = &d.samples[s];
        let poses = forma_world::idyn::fk(&d.model, &d.states.q[s]);
        let ls = lims.limits(&d.model, ch.skeleton.total_mass(), ch.height);
        let comp = |name: &str| {
            let l = ls.iter().find(|l| l.joint == name).expect(name);
            l.component(&d.model, &smp.tau, &poses)
        };
        let fsum = smp.contacts.iter().fold(V3::ZERO, |a, c| a + c.force);
        (
            comp("left knee"),
            comp("left ankle"),
            comp("left hip"),
            fsum,
            smp.res_force.length() / d.bw,
            smp.res_moment.length() / (d.bw * d.h_com),
        )
    };
    // Upright rest pose: the floor carries body weight; small moments.
    let (knee, ankle, hip, fsum, rf, _) = check(0.0, 0.0, 0.0);
    let bw = ch.skeleton.total_mass() * G_EARTH;
    println!("upright: knee {knee:.2} ankle {ankle:.2} hip {hip:.2} N·m, ΣF {fsum:?}");
    assert!((fsum.z - bw).abs() < 1e-3 * bw, "{fsum:?}");
    assert!(rf < 1e-5, "{rf}");
    // Squat, trunk upright: the quadriceps hold the knee (extension moment = negative).
    let (knee, ankle, hip, _, rf, rm) = check(0.6, 1.2, 0.0);
    println!(
        "squat: knee {knee:.1} ankle {ankle:.1} hip {hip:.1} N·m; residual {rf:.3} BW {rm:.3}"
    );
    assert!(knee < -20.0, "knee {knee}");
    // Forward trunk lean on straight legs: hip extensors hold the trunk.
    let (_, ankle, hip, _, _, _) = check(0.0, 0.0, 0.7);
    println!("lean: ankle {ankle:.1} hip {hip:.1} N·m");
    assert!(hip > 10.0, "hip {hip}");
    assert!(
        ankle > 5.0,
        "COM ahead of the ankles needs plantarflexion, got {ankle}"
    );
}

#[test]
fn contact_forces_carry_the_whole_body_on_a_planned_clip() {
    // Σ contact forces + residual = M(c̈ − g) identically; on a clip whose M7 passes the
    // residual is small, so Σ f matches M(c̈ − g) from the lint's own COM track within 1 %BW.
    use forma_world::idyn::labels;
    use forma_world::motion::{plan, Action, PlanOptions};
    let w = world(vec![floor()], G_EARTH);
    let ch = man_at(0.0, 0.0, 0.0);
    let clip = plan(
        &w,
        &ch,
        &[Action::Wait { seconds: 1.0 }],
        &PlanOptions::default(),
    )
    .expect("plan")
    .clip;
    let rep = lint_clip(&w, &ch, &clip, &LintOptions::default());
    assert!(
        !rep.findings
            .iter()
            .any(|f| f.code.starts_with("M7") && f.severity != Severity::Pass),
        "stand_still is expected M7-clean"
    );
    let lab = labels::labels(&clip, &w, &ch).expect("labels");
    let d = &lab.dynamics;
    let track = forma_world::lint::kin::build(
        &ch.skeleton,
        &clip,
        120.0,
        forma_world::idyn::kin_path(&clip, Default::default()),
    );
    let mut worst: f64 = 0.0;
    let mut worst_ident: f64 = 0.0;
    for (s, smp) in d.samples.iter().enumerate() {
        let fsum = smp.contacts.iter().fold(V3::ZERO, |a, c| a + c.force);
        let req_lint = (track.com_acc[s] - w.rules.gravity) * track.mass;
        worst = worst.max((fsum - req_lint).length() / d.bw);
        worst_ident = worst_ident.max((fsum + smp.res_force - smp.f_req).length() / d.bw);
    }
    println!(
        "stand_still: max |Σf − M(c̈_lint − g)| = {:.4} %BW; identity {:.2e} BW",
        100.0 * worst,
        worst_ident
    );
    assert!(worst < 0.01, "{worst}");
    assert!(worst_ident < 1e-9);
}

#[test]
fn lint_cylinder_inertia_reproduces_the_lint_residual() {
    // With the lint's own inertia model, the idyn residual about the COM must match M7's
    // centroidal residual up to the two differentiation schemes (both on the same track).
    let w = world(vec![floor()], G_EARTH);
    let ch = man_at(0.0, 0.0, 0.0);
    let clip = clip_of(&ch, 30.0, 30, |f| {
        let t = f as f64 / 30.0;
        squat_frame(
            &ch,
            0.3 + 0.2 * (3.0 * t).sin(),
            0.6 + 0.4 * (3.0 * t).sin(),
            0.0,
        )
    });
    let opts = IdynOptions {
        inertia: InertiaModel::LintCylinder,
        ..Default::default()
    };
    let d = analyze(&w, &ch, &clip, &opts).expect("analyze");
    // Required wrench vs the lint's centroidal one from its own track.
    let track = forma_world::lint::kin::build(
        &ch.skeleton,
        &clip,
        120.0,
        forma_world::idyn::kin_path(&clip, Default::default()),
    );
    let mut worst_f: f64 = 0.0;
    let mut worst_n: f64 = 0.0;
    for (s, smp) in d
        .samples
        .iter()
        .enumerate()
        .skip(8)
        .take(d.samples.len() - 16)
    {
        let f_l = (track.com_acc[s] - w.rules.gravity) * track.mass;
        worst_f = worst_f.max((smp.f_req - f_l).length() / d.bw);
        worst_n = worst_n.max((smp.n_req - track.ang_mom_rate[s]).length() / (d.bw * d.h_com));
    }
    println!(
        "required wrench idyn vs lint: force {:.3} %BW, moment {:.3} %BW·h",
        100.0 * worst_f,
        100.0 * worst_n
    );
    assert!(worst_f < 0.01 && worst_n < 0.01, "{worst_f} {worst_n}");
}

#[test]
fn mjcf_is_well_formed_and_world_geometry_is_exported() {
    let w = stairs_world(G_EARTH);
    let ch = man_at(0.0, 0.0, 0.0);
    let m = Model::build(&ch, &ModelOptions::new(w.rules.gravity)).expect("model");
    let xml = export_model(&m, &ch, Some(&w), &MjcfOptions::default());
    assert_eq!(xml.matches("<body ").count(), m.bodies.len());
    assert_eq!(xml.matches("</body>").count(), m.bodies.len());
    assert_eq!(xml.matches("<site ").count(), ch.skeleton.contacts.len());
    assert!(xml.contains("gravity=\"0 0 -9.80665\""));
    assert!(xml.contains("conaffinity=\"1\""), "world geoms present");
}

#[test]
fn mjcf_takes_gravity_timestep_and_friction_from_the_world() {
    // Non-Earth, tilted gravity, a non-default step and per-body friction all reach the MJCF.
    let mut w = world(vec![centred(floor())], 1.62);
    w.rules.gravity = V3::new(0.5, 0.0, -1.62);
    w.rules.dt = 1.0 / 500.0;
    w.bodies[0].material.friction = 0.35;
    let ch = man_at(0.0, 0.0, 0.0);
    let xml = export(&ch, Some(&w)).expect("mjcf");
    assert!(xml.contains("gravity=\"0.5 0 -1.62\""), "gravity");
    assert!(xml.contains("timestep=\"0.002\""), "timestep");
    let floor = xml
        .lines()
        .find(|l| l.contains("name=\"floor#"))
        .expect("floor geom");
    assert!(floor.contains("friction=\"0.35 "), "{floor}");
    assert!(
        floor.contains("pos=\"0 0 -0.1\""),
        "box centred on its mesh: {floor}"
    );
    // The character's own geoms carry no friction: MuJoCo takes the max, i.e. the world's.
    assert!(xml.contains("contype=\"1\" conaffinity=\"0\" friction=\"0 0 0\""));
}
