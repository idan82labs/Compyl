//! Verifier: loader and MuJoCo-semantics defects found by comparison with MuJoCo 4.1.0.
//!
//! Each expected value below was produced by MuJoCo 4.1.0 (Python binding) on the same MJCF
//! (`bench/world/dyncore/verify/mjcf/`, `docs/world/evidence/dyn/VERIFY.md`). The engine
//! claims MuJoCo's compiled model to 1e-12 and says it fails loudly on what it does not
//! support; these tests fail where it does neither.

use forma_dyn::model::ConstraintMode;
use forma_dyn::{forward, mjcf, Data};

/// Joint `actuatorfrcrange` (with the default `actuatorfrclimited="auto"` and
/// `autolimits="true"`) clamps the joint's total actuator force. The loader accepts the
/// attribute and ignores it. Menagerie's ALOHA uses it on every arm joint.
#[test]
fn verify_joint_actuatorfrcrange_is_applied_or_rejected() {
    let xml = r#"<mujoco><worldbody><body name="a"><joint name="ja" type="hinge" axis="0 1 0" actuatorfrcrange="-0.5 0.5"/>
      <geom type="capsule" fromto="0 0 0 0.3 0 0" size="0.02"/></body></worldbody>
      <actuator><motor joint="ja"/></actuator></mujoco>"#;
    match mjcf::load_str(xml) {
        Err(e) => println!("rejected loudly: {e}"),
        Ok(m) => {
            let mut d = Data::new(&m);
            d.ctrl[0] = 2.0;
            forward::forward(&m, &mut d);
            println!(
                "qfrc_actuator ours {:?}, MuJoCo 4.1.0 [0.5]",
                d.qfrc_actuator
            );
            assert!(
                (d.qfrc_actuator[0] - 0.5).abs() <= 1e-15,
                "actuatorfrcrange silently ignored"
            );
        }
    }
}

/// MuJoCo refuses a moving body without mass and inertia ("mass and inertia of moving bodies
/// must be larger than mjMINVAL"). The loader accepts it; its degree of freedom then has a
/// zero row in M and the solve silently returns q̈ = 1e15 per newton (a floored pivot).
#[test]
fn verify_massless_moving_body_is_rejected() {
    let xml = r#"<mujoco><worldbody><body><joint type="slide" axis="1 0 0"/></body></worldbody></mujoco>"#;
    let r = mjcf::load_str(xml);
    if let Ok(m) = &r {
        let mut d = Data::new(m);
        d.qfrc_applied[0] = 1.0;
        forward::forward(m, &mut d);
        println!(
            "accepted: body mass {}, q̈ under 1 N = {:?}",
            m.bodies[1].mass, d.qacc
        );
    }
    assert!(r.is_err(), "massless moving body accepted");
}

/// MuJoCo normalises the quaternions of keyframe `qpos` at compile time (humanoid.xml's
/// "squat" key: |q| = 1 − 1.7e-7 as written). The loader keeps them as written, so a state
/// reset to a keyframe differs from MuJoCo's by 1.7e-7.
#[test]
fn verify_keyframe_quaternion_normalised() {
    let xml = r#"<mujoco><worldbody><body pos="0 0 1"><freejoint/><geom type="sphere" size="0.1"/></body></worldbody>
      <keyframe><key qpos="0 0 0.596 0.988015 0 0.154359 0"/></keyframe></mujoco>"#;
    let m = mjcf::load_str(xml).expect("load");
    let q = &m.keyframes[0].qpos[3..7];
    let n = q.iter().map(|x| x * x).sum::<f64>().sqrt();
    // MuJoCo 4.1.0 key_qpos[3..7] = [0.98801483.., 0, 0.15435897.., 0], norm 1
    println!("keyframe quaternion norm ours {n:.17}, MuJoCo 1.0");
    assert!(
        (n - 1.0).abs() <= 1e-15,
        "keyframe quaternion not normalised"
    );
}

/// A body whose inertia comes from nothing (no `<inertial>`, no in-range geoms) gets
/// `body_ipos` = its own `pos` in MuJoCo; the loader puts it at the body origin. With
/// `boundmass` the body then has mass at a different point and the dynamics differ.
#[test]
fn verify_massless_body_com_matches_mujoco() {
    let xml = r#"<mujoco><compiler boundmass="0.01" boundinertia="0.001"/><worldbody>
      <body name="a"><joint type="hinge" axis="0 1 0"/><geom type="sphere" size="0.1"/>
        <body pos="0.5 0 0"><joint type="slide" axis="1 0 0"/></body></body></worldbody></mujoco>"#;
    let m = mjcf::load_str(xml).expect("load");
    let mut d = Data::new(&m);
    d.qpos.copy_from_slice(&[0.3, 0.1]);
    d.qvel.copy_from_slice(&[1.0, -0.5]);
    forward::forward(&m, &mut d);
    // MuJoCo 4.1.0: body_ipos[2] = [0.5, 0, 0], qacc = [3.8214619319143015, 3.999053227347743]
    let mj = [3.8214619319143015, 3.999053227347743];
    let e = (d.qacc[0] - mj[0]).abs().max((d.qacc[1] - mj[1]).abs()) / mj[1];
    println!(
        "ipos ours {:?} (MuJoCo [0.5, 0, 0]); qacc ours {:?}, MuJoCo {mj:?}, rel {e:.3e}",
        m.bodies[2].ipos, d.qacc
    );
    assert!(
        e <= 1e-12,
        "massless-body COM differs from MuJoCo: qacc rel {e:.3e}"
    );
}

/// An element orientation overrides an orientation inherited from a default class in MuJoCo
/// (Menagerie's ANYmal B: `<default class="shank"><geom euler=…/>` and `<geom class="shank"
/// quat=…/>`). The loader rejects it as "more than one orientation specifier".
#[test]
fn verify_element_orientation_overrides_default() {
    let xml = r#"<mujoco><default><default class="sh"><geom type="box" size="0.04 0.03 0.06" euler="0 1.5707963 0"/></default></default>
      <worldbody><body><joint type="hinge" axis="0 1 0"/><geom class="sh" pos="0.06 -0.01 0.01" quat="1 0 1 0"/></body></worldbody></mujoco>"#;
    let r = mjcf::load_str(xml);
    if let Err(e) = &r {
        println!("rejected: {e}");
    }
    assert!(r.is_ok(), "valid MJCF rejected");
}

/// `ConstraintMode::MujocoSoft` claims MuJoCo's soft equality model. For a weld, MuJoCo's
/// rotational residual is the vector part of the error quaternion in body axes; the engine
/// uses twice the vector part in world axes, so soft weld forces differ from MuJoCo's.
#[test]
fn verify_soft_weld_matches_mujoco() {
    let xml = r#"<mujoco><option gravity="0 0 0"/><worldbody><body name="b" pos="0 0 1"><joint type="ball"/>
      <geom type="box" size="0.1 0.05 0.02" mass="1"/></body></worldbody>
      <equality><weld body1="b"/></equality></mujoco>"#;
    let mut m = mjcf::load_str(xml).expect("load");
    m.opt.constraint_mode = ConstraintMode::MujocoSoft;
    m.opt.disable.contact = true;
    let mut d = Data::new(&m);
    d.qpos.copy_from_slice(&[
        0.9210609940028851,
        0.11682550269259515,
        0.19470917115432526,
        0.31636495683851495,
    ]);
    forward::forward(&m, &mut d);
    // MuJoCo 4.1.0, same state, contact disabled
    let mj = [-890.5398534906816, -749.3659347784211, -1188.51505420105];
    let e = (0..3).fold(0.0f64, |a, i| a.max((d.qacc[i] - mj[i]).abs())) / 1188.51505420105;
    println!(
        "soft weld qacc ours {:?}, MuJoCo {mj:?}, rel {e:.3e}",
        d.qacc
    );
    assert!(e <= 1e-10, "soft weld differs from MuJoCo: rel {e:.3e}");
}
