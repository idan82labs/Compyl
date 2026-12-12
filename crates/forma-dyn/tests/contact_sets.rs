//! The reference narrowphase against MuJoCo 4.1.0's contact lists, point for point.
//!
//! `bench/world/dyncore/contact/data/boxbox_mujoco410.txt` (from
//! `bench/world/dyncore/contact/boxbox_oracle.py`, seed 4101) holds 200 two-box-plus-floor
//! states. They are aligned stacks with flush edges, tilted stacks, boxes rotated about the
//! normal (eight-vertex clipped faces), arbitrary orientations, and random margins and gaps.
//! For each state the file has MuJoCo's full contact list (geoms, dist, exclude, position,
//! normal).
//!
//! Gate: the same list, in the same order: identical geoms and `exclude` flags, `dist`,
//! position and normal within 1e-12.

use forma_dyn::contact::reference::ReferenceContacts;
use forma_dyn::contact::ContactSource;
use forma_dyn::model::ContactProfile;
use forma_dyn::{mjcf, smooth, Data};

const DATA: &str = include_str!("../../../bench/world/dyncore/contact/data/boxbox_mujoco410.txt");

struct Case {
    v: Vec<f64>,
    contacts: Vec<Vec<f64>>,
}

fn cases() -> Vec<Case> {
    let mut out: Vec<Case> = Vec::new();
    for line in DATA.lines() {
        let mut it = line.split_whitespace();
        let tag = it.next();
        let v: Vec<f64> = it.map(|x| x.parse().expect("number")).collect();
        match tag {
            Some("case") => out.push(Case {
                v,
                contacts: Vec::new(),
            }),
            Some("c") => out.last_mut().expect("case first").contacts.push(v),
            _ => {}
        }
    }
    out
}

#[test]
fn contact_sets_match_mujoco_box_box_point_for_point() {
    let cases = cases();
    assert_eq!(cases.len(), 200);
    let mut src = ReferenceContacts::new();
    let mut out = Vec::new();
    let (mut worst, mut npts, mut nexcl) = (0.0f64, 0usize, 0usize);
    let mut fails = Vec::new();
    for (k, c) in cases.iter().enumerate() {
        let v = &c.v;
        let f = |x: &[f64]| {
            x.iter()
                .map(|y| format!("{y:?}"))
                .collect::<Vec<_>>()
                .join(" ")
        };
        let xml = format!(
            r#"<mujoco><option timestep="0.002"/><worldbody>
<geom type="plane" size="0 0 1"/>
<body pos="0 0 0.5"><freejoint/><geom type="box" size="{}" margin="{:?}" gap="{:?}"/></body>
<body pos="0 0 1.5"><freejoint/><geom type="box" size="{}" margin="{:?}" gap="{:?}"/></body>
</worldbody></mujoco>"#,
            f(&v[0..3]),
            v[6],
            v[7],
            f(&v[3..6]),
            v[8],
            v[9]
        );
        let m = mjcf::load_str_with(&xml, &ContactProfile::mujoco_defaults()).expect("model");
        let mut d = Data::new(&m);
        d.qpos.copy_from_slice(&v[10..24]);
        smooth::fwd_position(&m, &mut d);
        src.contacts(&m, &d, &mut out).expect("contacts");
        if out.len() != c.contacts.len() {
            fails.push(format!(
                "case {k}: {} contacts, MuJoCo {}",
                out.len(),
                c.contacts.len()
            ));
            continue;
        }
        for (ours, mj) in out.iter().zip(&c.contacts) {
            let same_ids =
                ours.geom == [mj[0] as usize, mj[1] as usize] && ours.exclude == (mj[3] != 0.0);
            let mut err = (ours.dist - mj[2]).abs();
            for a in 0..3 {
                err = err
                    .max((ours.pos[a] - mj[4 + a]).abs())
                    .max((ours.frame[a] - mj[7 + a]).abs());
            }
            worst = worst.max(err);
            npts += 1;
            nexcl += usize::from(ours.exclude);
            if !same_ids || err > 1e-12 {
                fails.push(format!(
                    "case {k}: ours {:?} dist {:e} exclude {}; MuJoCo {mj:?} (err {err:e})",
                    ours.geom, ours.dist, ours.exclude
                ));
            }
        }
    }
    println!(
        "200 box states: {npts} contacts ({nexcl} excluded, in the gap band or at dist = margin), worst |Δ| of dist/pos/normal {worst:.2e}; {} mismatches",
        fails.len()
    );
    assert!(fails.is_empty(), "{}", fails.join("\n"));
}

const CYL: &str = include_str!("../../../bench/world/dyncore/contact/data/planecyl_mujoco410.txt");

/// Plane–cylinder (`bench/world/dyncore/contact/cyl_oracle.py`, seed 4102): 120 cylinder states
/// over the floor (upright, lying, tilted, arbitrary; random margins and gaps, heights in and
/// around the margin band) against MuJoCo 4.1.0's lists. Same gate as the box states.
#[test]
fn contact_sets_match_mujoco_plane_cylinder_point_for_point() {
    let mut cases: Vec<Case> = Vec::new();
    for line in CYL.lines() {
        let mut it = line.split_whitespace();
        let tag = it.next();
        let v: Vec<f64> = it.map(|x| x.parse().expect("number")).collect();
        match tag {
            Some("case") => cases.push(Case {
                v,
                contacts: Vec::new(),
            }),
            Some("c") => cases.last_mut().expect("case first").contacts.push(v),
            _ => {}
        }
    }
    assert_eq!(cases.len(), 120);
    let mut src = ReferenceContacts::new();
    let mut out = Vec::new();
    let (mut worst, mut npts) = (0.0f64, 0usize);
    let mut fails = Vec::new();
    for (k, c) in cases.iter().enumerate() {
        let v = &c.v;
        let xml = format!(
            r#"<mujoco><worldbody><geom type="plane" size="0 0 1"/>
<body pos="0 0 1"><freejoint/><geom type="cylinder" size="{:?} {:?}" margin="{:?}" gap="{:?}"/></body>
</worldbody></mujoco>"#,
            v[0], v[1], v[2], v[3]
        );
        let m = mjcf::load_str_with(&xml, &ContactProfile::mujoco_defaults()).expect("model");
        let mut d = Data::new(&m);
        d.qpos.copy_from_slice(&v[4..11]);
        smooth::fwd_position(&m, &mut d);
        src.contacts(&m, &d, &mut out).expect("contacts");
        if out.len() != c.contacts.len() {
            fails.push(format!(
                "case {k}: {} contacts, MuJoCo {}",
                out.len(),
                c.contacts.len()
            ));
            continue;
        }
        for (ours, mj) in out.iter().zip(&c.contacts) {
            let same =
                ours.geom == [mj[0] as usize, mj[1] as usize] && ours.exclude == (mj[3] != 0.0);
            let mut err = (ours.dist - mj[2]).abs();
            for a in 0..3 {
                err = err
                    .max((ours.pos[a] - mj[4 + a]).abs())
                    .max((ours.frame[a] - mj[7 + a]).abs());
            }
            worst = worst.max(err);
            npts += 1;
            if !same || err > 1e-12 {
                fails.push(format!(
                    "case {k}: ours {:?} dist {:e}; MuJoCo {mj:?}",
                    ours.geom, ours.dist
                ));
            }
        }
    }
    println!(
        "120 cylinder states: {npts} contacts, worst |Δ| {worst:.2e}; {} mismatches",
        fails.len()
    );
    assert!(fails.is_empty(), "{}", fails.join("\n"));
}
