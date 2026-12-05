//! URDF loader: structure of the test model (its dynamics are gated against MuJoCo's import
//! of the same file by the harness) and loud failures on unsupported input.

use forma_dyn::model::JointType;
use forma_dyn::{urdf, DynError};

const ARM: &str = concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../bench/world/dyncore/models/test_arm.urdf"
);

#[test]
fn test_arm_structure() {
    let m = urdf::load_file(ARM).expect("test arm");
    // the fixed root fuses into the world, the fixed `mount` into `shoulder`
    assert_eq!(m.nbody(), 5);
    assert_eq!((m.nq, m.nv), (4, 4));
    let types: Vec<JointType> = m.joints.iter().map(|j| j.jtype).collect();
    assert_eq!(
        types,
        [
            JointType::Hinge,
            JointType::Hinge,
            JointType::Slide,
            JointType::Hinge
        ]
    );
    let limited: Vec<bool> = m.joints.iter().map(|j| j.limited).collect();
    assert_eq!(limited, [true, false, true, true]);
    let mass: f64 = m.bodies.iter().map(|b| b.mass).sum();
    assert!((mass - 4.25).abs() < 1e-12, "total mass {mass}");
    let shoulder = m.body_id("shoulder").expect("shoulder");
    assert!((m.bodies[shoulder].mass - 2.05).abs() < 1e-12);
}

fn unsupported(text: &str) -> String {
    match urdf::load_str(text) {
        Err(DynError::Unsupported(s)) => s,
        other => panic!("expected an unsupported-input error, got {other:?}"),
    }
}

const LINKS: &str = r#"<link name="a"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1"/></inertial></link>
<link name="b"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1"/></inertial></link>"#;

#[test]
fn rejects_unsupported_input() {
    let planar = format!(
        r#"<robot name="r">{LINKS}<joint name="j" type="planar"><parent link="a"/><child link="b"/></joint></robot>"#
    );
    assert!(unsupported(&planar).contains("planar"));
    let mimic = format!(
        r#"<robot name="r">{LINKS}<link name="c"><inertial><mass value="1"/><inertia ixx="1" iyy="1" izz="1"/></inertial></link>
<joint name="j" type="continuous"><parent link="a"/><child link="b"/></joint>
<joint name="k" type="continuous"><parent link="b"/><child link="c"/><mimic joint="j"/></joint></robot>"#
    );
    assert!(unsupported(&mimic).contains("mimic"));
    let no_inertial = r#"<robot name="r"><link name="a"/><link name="b"/>
<joint name="j" type="continuous"><parent link="a"/><child link="b"/></joint></robot>"#;
    assert!(unsupported(no_inertial).contains("no <inertial>"));
    let two_roots = format!(r#"<robot name="r">{LINKS}</robot>"#);
    assert!(unsupported(&two_roots).contains("one root"));
}
