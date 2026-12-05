//! Synthetic rigs for tests (public so other tracks can use them).
//!
//! Every generator builds the *same* underlying humanoid (the built-in mannequin's
//! proportions by default: Z up, facing -Y, left at +X, feet on z = 0, T-pose) and dumps it
//! in one naming/topology style, together with the ground-truth role → bone map. Variants
//! change proportions, arm pose, bone roll, the whole rig's yaw inside armature space and
//! the armature object transform.
//!
//! Style details (hierarchies, extra bones) are written from the conventions recorded in
//! R7 §4.2 and R3 §9.2 plus memory; they are not copies of real rig files.

use std::collections::BTreeMap;
use std::f64::consts::PI;

use crate::mannequin::bone_frame;
use crate::math::{Pose, Quat, V3};
use crate::rng::Rng;
use crate::skeleton::Role;
use crate::skeleton::{RigBone, RigDump};

use super::names::RigFamily;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Style {
    /// `prefix` is e.g. `"mixamorig:"`, `"mixamorig1:"` or `""`.
    Mixamo { prefix: &'static str },
    /// DEF bones (constraint-driven, `.001` limb segments, `DEF-spine.00x`) plus ORG, MCH
    /// and control bones.
    RigifyGenerated,
    /// Root bone, pelvis, twist bones, IK helper bones (all deform, as after FBX import).
    Unreal { ue5: bool },
    /// VRoid `J_Bip_*` bones plus hair/eye/bust secondary bones.
    Vrm,
    /// Meaningless names (`Bone`, `Bone.001`, …).
    Generic,
    /// Plain chain named from a family table (ARP, CC, Daz, MakeHuman, Rigify metarig).
    Named(RigFamily),
    /// Mixamo names plus a second, equally long left leg.
    Ambiguous,
    /// Four-legged rig with humanoid-sounding names.
    Quadruped,
}

#[derive(Clone, Debug)]
pub struct Spec {
    pub style: Style,
    /// Standing height (sole to top of head), m.
    pub height: f64,
    /// Hip-joint height / height (mannequin 0.53).
    pub hip_frac: f64,
    /// Arm length scale (1 = mannequin).
    pub arm_scale: f64,
    /// Arm elevation below horizontal, degrees (0 = T-pose, ~45 = A-pose).
    pub a_pose_deg: f64,
    /// Forward knee offset in rest, fraction of height.
    pub knee_bend: f64,
    /// Random roll about each bone's +Y.
    pub roll: bool,
    /// Rotation of the whole rig about +Z inside armature space (0 = faces -Y).
    pub yaw: f64,
    pub world_from_armature: Pose,
    pub fingers: bool,
    /// Emit sole points under the feet.
    pub soles: bool,
    /// Emit per-bone skin volumes and radii.
    pub skin: bool,
    pub seed: u64,
}

impl Spec {
    pub fn new(style: Style) -> Self {
        Self {
            style,
            height: 1.75,
            hip_frac: 0.53,
            arm_scale: 1.0,
            a_pose_deg: 0.0,
            knee_bend: 0.0,
            roll: false,
            yaw: 0.0,
            world_from_armature: Pose::IDENTITY,
            fingers: true,
            soles: false,
            skin: false,
            seed: 1,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Fixture {
    pub dump: RigDump,
    /// Ground-truth role → bone name (required roles plus shoulders, neck and toes).
    pub truth: BTreeMap<Role, String>,
    pub spec: Spec,
}

pub fn mixamo() -> Fixture {
    build(&Spec::new(Style::Mixamo {
        prefix: "mixamorig:",
    }))
}
pub fn rigify() -> Fixture {
    build(&Spec::new(Style::RigifyGenerated))
}
pub fn unreal() -> Fixture {
    let mut s = Spec::new(Style::Unreal { ue5: true });
    s.a_pose_deg = 45.0;
    build(&s)
}
pub fn vrm() -> Fixture {
    build(&Spec::new(Style::Vrm))
}
pub fn generic() -> Fixture {
    build(&Spec::new(Style::Generic))
}
pub fn ambiguous() -> Fixture {
    build(&Spec::new(Style::Ambiguous))
}
pub fn quadruped() -> Fixture {
    build(&Spec::new(Style::Quadruped))
}

/// A seeded random humanoid: random style, proportions, arm pose, roll, yaw and object
/// transform.
pub fn random_spec(seed: u64) -> Spec {
    let mut r = Rng::new(seed);
    let styles = [
        Style::Mixamo {
            prefix: "mixamorig:",
        },
        Style::Mixamo {
            prefix: "mixamorig1:",
        },
        Style::Mixamo { prefix: "" },
        Style::RigifyGenerated,
        Style::Unreal { ue5: false },
        Style::Unreal { ue5: true },
        Style::Vrm,
        Style::Generic,
        Style::Named(RigFamily::AutoRigPro),
        Style::Named(RigFamily::CharacterCreator),
        Style::Named(RigFamily::DazGenesis8),
        Style::Named(RigFamily::DazGenesis9),
        Style::Named(RigFamily::MakeHuman),
    ];
    let style = styles[(r.next_u64() % styles.len() as u64) as usize];
    let yaw = match r.next_u64() % 3 {
        0 => 0.0,
        1 => PI,
        _ => r.range(-PI, PI),
    };
    let axis = V3::new(r.normal(), r.normal(), r.normal()).normalize_or(V3::Z);
    let world = Pose::from_parts(
        V3::new(r.range(-5.0, 5.0), r.range(-5.0, 5.0), r.range(-1.0, 1.0)),
        Quat::from_axis_angle(axis, r.range(-PI, PI)),
    );
    Spec {
        style,
        height: r.range(1.0, 2.1),
        hip_frac: r.range(0.45, 0.62),
        arm_scale: r.range(0.85, 1.15),
        a_pose_deg: r.range(0.0, 50.0),
        knee_bend: r.range(0.0, 0.02),
        roll: true,
        yaw,
        world_from_armature: world,
        fingers: r.uniform() < 0.6,
        soles: r.uniform() < 0.5,
        skin: r.uniform() < 0.5,
        seed,
    }
}

pub fn random(seed: u64) -> Fixture {
    build(&random_spec(seed))
}

struct Proto {
    name: String,
    parent: Option<String>,
    head: V3,
    tail: V3,
    deform: bool,
    cons: bool,
}

struct B {
    protos: Vec<Proto>,
    truth: BTreeMap<Role, String>,
    generic: Option<usize>,
    deform: bool,
    cons: bool,
}

impl B {
    fn add(&mut self, name: &str, parent: Option<&str>, head: V3, tail: V3) -> String {
        let (d, c) = (self.deform, self.cons);
        self.add_flags(name, parent, head, tail, d, c)
    }
    fn add_flags(
        &mut self,
        name: &str,
        parent: Option<&str>,
        head: V3,
        tail: V3,
        deform: bool,
        cons: bool,
    ) -> String {
        let name = match &mut self.generic {
            Some(k) => {
                let n = if *k == 0 {
                    "Bone".to_string()
                } else {
                    format!("Bone.{k:03}")
                };
                *k += 1;
                n
            }
            None => name.to_string(),
        };
        self.protos.push(Proto {
            name: name.clone(),
            parent: parent.map(str::to_string),
            head,
            tail,
            deform,
            cons,
        });
        name
    }
    fn role(&mut self, r: Role, name: &str) {
        self.truth.insert(r, name.to_string());
    }
}

/// Canonical humanoid geometry (armature space before yaw).
struct Body {
    h: f64,
    z_hip: f64,
    hip_x: f64,
    sho_x: f64,
    arm: f64,
    a: f64,
    kb: f64,
}

impl Body {
    fn new(s: &Spec) -> Self {
        Self {
            h: s.height,
            z_hip: s.hip_frac * s.height,
            hip_x: 0.085 * s.height,
            sho_x: 0.129 * s.height,
            arm: s.arm_scale,
            a: s.a_pose_deg.to_radians(),
            kb: s.knee_bend,
        }
    }
    /// Height for a mannequin fraction `m ≥ 0.53`, stretched to keep the hip and the top.
    fn zt(&self, m: f64) -> f64 {
        self.z_hip + (m - 0.53) / 0.47 * (self.h - self.z_hip)
    }
    fn hip_c(&self) -> V3 {
        V3::new(0.0, 0.0, self.z_hip)
    }
    fn leg(&self, sx: f64) -> [V3; 5] {
        let x = sx * self.hip_x;
        let k = self.z_hip / 0.53;
        [
            V3::new(x, 0.0, self.z_hip),
            V3::new(x, -self.kb * self.h, 0.285 * k),
            V3::new(x, 0.0, 0.039 * k),
            V3::new(x, -0.075 * self.h, 0.0),
            V3::new(x, -0.112 * self.h, 0.0),
        ]
    }
    fn arm_dir(&self, sx: f64) -> V3 {
        V3::new(sx * self.a.cos(), 0.0, -self.a.sin())
    }
    /// Clavicle start, shoulder, elbow, wrist, hand tip.
    fn arm_pts(&self, sx: f64) -> [V3; 5] {
        let z = self.zt(0.818);
        let s = V3::new(sx * self.sho_x, 0.0, z);
        let d = self.arm_dir(sx);
        let e = s + d * (0.186 * self.h * self.arm);
        let w = e + d * (0.146 * self.h * self.arm);
        let t = w + d * (0.108 * self.h * self.arm);
        [V3::new(sx * 0.02 * self.h, 0.0, z), s, e, w, t]
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Part {
    Shoulder,
    UpperArm,
    LowerArm,
    Hand,
    UpperLeg,
    LowerLeg,
    Foot,
    Toes,
}

type PartNames<'a> = &'a dyn Fn(bool, Part) -> Vec<String>;

/// Layout of a plain chain humanoid.
struct Std<'a> {
    root: Option<(&'a str, bool)>,
    hips: String,
    spine: Vec<String>,
    neck: Vec<String>,
    head: String,
    head_end: Option<String>,
    /// Names of the segments of a limb part (1 or 2), left when `true`.
    part: PartNames<'a>,
    finger: Option<&'a dyn Fn(bool, usize, usize) -> String>,
    toe_end: Option<&'a dyn Fn(bool) -> String>,
    twist: Option<&'a dyn Fn(bool, Part) -> String>,
}

fn split(a: V3, b: V3, n: usize) -> Vec<(V3, V3)> {
    (0..n)
        .map(|i| {
            let t0 = i as f64 / n as f64;
            let t1 = (i + 1) as f64 / n as f64;
            (a + (b - a) * t0, a + (b - a) * t1)
        })
        .collect()
}

fn spine_fracs(k: usize) -> Vec<f64> {
    match k {
        1 => vec![0.60, 0.818],
        2 => vec![0.60, 0.72, 0.818],
        3 => vec![0.60, 0.72, 0.77, 0.818],
        4 => vec![0.60, 0.68, 0.72, 0.77, 0.818],
        _ => vec![0.60, 0.66, 0.72, 0.75, 0.785, 0.818],
    }
}

/// Returns (hips, upper-chest/arm-bearing bone, head) names.
fn standard(b: &mut B, body: &Body, s: &Spec, l: &Std) -> (String, String, String) {
    let h = body.h;
    let root = l.root.map(|(n, deform)| {
        b.add_flags(n, None, V3::ZERO, V3::new(0.0, 0.2 * h, 0.0), deform, false)
    });
    let s0 = V3::new(0.0, 0.0, body.zt(0.60));
    let hips = b.add(&l.hips, root.as_deref(), body.hip_c(), s0);
    b.role(Role::Hips, &hips);
    let fr = spine_fracs(l.spine.len());
    let mut parent = hips.clone();
    let mut spine_names = Vec::new();
    for (i, n) in l.spine.iter().enumerate() {
        let a = V3::new(0.0, 0.0, body.zt(fr[i]));
        let c = V3::new(0.0, 0.0, body.zt(fr[i + 1]));
        parent = b.add(n, Some(&parent), a, c);
        spine_names.push(parent.clone());
    }
    b.role(Role::Spine, &spine_names[0]);
    match spine_names.len() {
        0 | 1 => {}
        2 => b.role(Role::Chest, &spine_names[1]),
        k => {
            b.role(Role::Chest, &spine_names[k - 2]);
            b.role(Role::UpperChest, &spine_names[k - 1]);
        }
    }
    let upper = parent.clone();
    let nf: Vec<f64> = match l.neck.len() {
        1 => vec![0.818, 0.870],
        _ => vec![0.818, 0.845, 0.870],
    };
    for (i, n) in l.neck.iter().enumerate() {
        let a = V3::new(0.0, 0.0, body.zt(nf[i]));
        let c = V3::new(0.0, 0.0, body.zt(nf[(i + 1).min(nf.len() - 1)]));
        parent = b.add(n, Some(&parent), a, c);
        if i == 0 {
            b.role(Role::Neck, &parent);
        }
    }
    let head = b.add(
        &l.head,
        Some(&parent),
        V3::new(0.0, 0.0, body.zt(0.870)),
        V3::new(0.0, 0.0, h),
    );
    b.role(Role::Head, &head);
    if let Some(e) = &l.head_end {
        b.add(
            e,
            Some(&head),
            V3::new(0.0, 0.0, h),
            V3::new(0.0, 0.0, 1.08 * h),
        );
    }
    for left in [true, false] {
        let sx = if left { 1.0 } else { -1.0 };
        let role = |lr: Role| if left { lr } else { super::names::mirror(lr) };
        let [c0, sh, el, wr, tip] = body.arm_pts(sx);
        let chain = |b: &mut B, part: Part, parent: &str, a: V3, c: V3, r: Role| -> String {
            let names = (l.part)(left, part);
            let segs = split(a, c, names.len());
            let mut p = parent.to_string();
            let mut first = String::new();
            for (k, (n, (x, y))) in names.iter().zip(segs).enumerate() {
                p = b.add(n, Some(&p), x, y);
                if k == 0 {
                    first = p.clone();
                    b.role(r, &first);
                }
            }
            if let Some(tw) = l.twist {
                if matches!(
                    part,
                    Part::UpperArm | Part::LowerArm | Part::UpperLeg | Part::LowerLeg
                ) {
                    b.add(
                        &tw(left, part),
                        Some(&first),
                        a + (c - a) * 0.5,
                        a + (c - a) * 0.8,
                    );
                }
            }
            p
        };
        let p = chain(b, Part::Shoulder, &upper, c0, sh, role(Role::LeftShoulder));
        let p = chain(b, Part::UpperArm, &p, sh, el, role(Role::LeftUpperArm));
        let p = chain(b, Part::LowerArm, &p, el, wr, role(Role::LeftLowerArm));
        let hand = chain(b, Part::Hand, &p, wr, tip, role(Role::LeftHand));
        if s.fingers {
            if let Some(f) = l.finger {
                let d = body.arm_dir(sx);
                let hl = 0.108 * h * body.arm;
                for (k, y) in [-0.024, -0.008, 0.008, 0.024].into_iter().enumerate() {
                    let mut p = hand.clone();
                    let mut x = wr + d * (0.5 * hl) + V3::new(0.0, y * h, 0.0);
                    for seg in 0..3 {
                        let y2 = x + d * (0.03 * h);
                        p = b.add(&f(left, k + 1, seg + 1), Some(&p), x, y2);
                        x = y2;
                    }
                }
                let td = (d + V3::new(0.0, -1.0, 0.0)).normalize();
                let mut p = hand.clone();
                let mut x = wr + d * (0.2 * hl) + V3::new(0.0, -0.03 * h, 0.0);
                for seg in 0..2 {
                    let y2 = x + td * (0.025 * h);
                    p = b.add(&f(left, 0, seg + 1), Some(&p), x, y2);
                    x = y2;
                }
            }
        }
        let [hj, kn, an, ba, to] = body.leg(sx);
        let p = chain(b, Part::UpperLeg, &hips, hj, kn, role(Role::LeftUpperLeg));
        let p = chain(b, Part::LowerLeg, &p, kn, an, role(Role::LeftLowerLeg));
        let p = chain(b, Part::Foot, &p, an, ba, role(Role::LeftFoot));
        let p = chain(b, Part::Toes, &p, ba, to, role(Role::LeftToes));
        if let Some(te) = l.toe_end {
            b.add(&te(left), Some(&p), to, to + V3::new(0.0, -0.02 * h, 0.0));
        }
    }
    (hips, upper, head)
}

fn side(left: bool, l: &str, r: &str) -> String {
    if left {
        l.to_string()
    } else {
        r.to_string()
    }
}

fn mixamo_layout(b: &mut B, body: &Body, s: &Spec, pre: &str) {
    let part = |left: bool, p: Part| -> Vec<String> {
        let sd = side(left, "Left", "Right");
        let n = match p {
            Part::Shoulder => "Shoulder",
            Part::UpperArm => "Arm",
            Part::LowerArm => "ForeArm",
            Part::Hand => "Hand",
            Part::UpperLeg => "UpLeg",
            Part::LowerLeg => "Leg",
            Part::Foot => "Foot",
            Part::Toes => "ToeBase",
        };
        vec![format!("{pre}{sd}{n}")]
    };
    let finger = |left: bool, k: usize, seg: usize| {
        let f = ["Thumb", "Index", "Middle", "Ring", "Pinky"][k];
        format!("{pre}{}Hand{f}{seg}", side(left, "Left", "Right"))
    };
    let toe_end = |left: bool| format!("{pre}{}Toe_End", side(left, "Left", "Right"));
    let l = Std {
        root: None,
        hips: format!("{pre}Hips"),
        spine: vec![
            format!("{pre}Spine"),
            format!("{pre}Spine1"),
            format!("{pre}Spine2"),
        ],
        neck: vec![format!("{pre}Neck")],
        head: format!("{pre}Head"),
        head_end: Some(format!("{pre}HeadTop_End")),
        part: &part,
        finger: Some(&finger),
        toe_end: Some(&toe_end),
        twist: None,
    };
    standard(b, body, s, &l);
}

fn generic_layout(b: &mut B, body: &Body, s: &Spec) {
    b.generic = Some(0);
    let part = |_: bool, _: Part| vec![String::new()];
    let finger = |_: bool, _: usize, _: usize| String::new();
    let l = Std {
        root: None,
        hips: String::new(),
        spine: vec![String::new(); 3],
        neck: vec![String::new()],
        head: String::new(),
        head_end: None,
        part: &part,
        finger: Some(&finger),
        toe_end: None,
        twist: None,
    };
    standard(b, body, s, &l);
}

fn rigify_layout(b: &mut B, body: &Body, s: &Spec) {
    let h = body.h;
    b.deform = true;
    b.cons = true;
    let part = |left: bool, p: Part| -> Vec<String> {
        let sd = side(left, "L", "R");
        let (n, segs) = match p {
            Part::Shoulder => ("shoulder", 1),
            Part::UpperArm => ("upper_arm", 2),
            Part::LowerArm => ("forearm", 2),
            Part::Hand => ("hand", 1),
            Part::UpperLeg => ("thigh", 2),
            Part::LowerLeg => ("shin", 2),
            Part::Foot => ("foot", 1),
            Part::Toes => ("toe", 1),
        };
        (0..segs)
            .map(|k| {
                if k == 0 {
                    format!("DEF-{n}.{sd}")
                } else {
                    format!("DEF-{n}.{sd}.{k:03}")
                }
            })
            .collect()
    };
    let finger = |left: bool, k: usize, seg: usize| {
        let f = ["thumb", "index", "middle", "ring", "pinky"][k];
        format!("DEF-f_{f}.{seg:02}.{}", side(left, "L", "R"))
    };
    let l = Std {
        root: Some(("root", false)),
        hips: "DEF-spine".into(),
        spine: (1..=3).map(|k| format!("DEF-spine.{k:03}")).collect(),
        neck: vec!["DEF-spine.004".into(), "DEF-spine.005".into()],
        head: "DEF-spine.006".into(),
        head_end: None,
        part: &part,
        finger: Some(&finger),
        toe_end: None,
        twist: None,
    };
    let (hips, _, _) = standard(b, body, s, &l);
    // Pelvis wings (deform, constraint-driven).
    for (sx, sd) in [(1.0, "L"), (-1.0, "R")] {
        b.add(
            &format!("DEF-pelvis.{sd}"),
            Some(&hips),
            body.hip_c(),
            V3::new(sx * 0.07 * h, -0.04 * h, body.z_hip + 0.06 * h),
        );
    }
    // ORG, MCH and control bones: same geometry, not deform.
    b.deform = false;
    let mut org = "root".to_string();
    let fr = spine_fracs(3);
    for k in 0..4 {
        let name = if k == 0 {
            "ORG-spine".to_string()
        } else {
            format!("ORG-spine.{k:03}")
        };
        let a = if k == 0 {
            body.zt(0.53)
        } else {
            body.zt(fr[k - 1])
        };
        let c = body.zt(fr[k]);
        org = b.add(
            &name,
            Some(&org),
            V3::new(0.0, 0.0, a),
            V3::new(0.0, 0.0, c),
        );
    }
    b.add(
        "ORG-spine.006",
        Some(&org),
        V3::new(0.0, 0.0, body.zt(0.87)),
        V3::new(0.0, 0.0, h),
    );
    b.cons = false;
    let torso = b.add(
        "torso",
        Some("root"),
        body.hip_c(),
        body.hip_c() + V3::new(0.0, 0.25 * h, 0.0),
    );
    b.add(
        "hips",
        Some(&torso),
        V3::new(0.0, 0.0, body.zt(0.6)),
        body.hip_c(),
    );
    b.add(
        "chest",
        Some(&torso),
        V3::new(0.0, 0.0, body.zt(0.72)),
        V3::new(0.0, 0.0, body.zt(0.818)),
    );
    b.add(
        "neck",
        Some(&torso),
        V3::new(0.0, 0.0, body.zt(0.818)),
        V3::new(0.0, 0.0, body.zt(0.87)),
    );
    b.add(
        "head",
        Some("neck"),
        V3::new(0.0, 0.0, body.zt(0.87)),
        V3::new(0.0, 0.0, h),
    );
    for (sx, sd) in [(1.0, "L"), (-1.0, "R")] {
        let [hj, kn, an, ba, to] = body.leg(sx);
        let [_, sh, el, wr, tip] = body.arm_pts(sx);
        b.cons = true;
        let o = b.add(&format!("ORG-thigh.{sd}"), Some("ORG-spine"), hj, kn);
        let o = b.add(&format!("ORG-shin.{sd}"), Some(&o), kn, an);
        let o = b.add(&format!("ORG-foot.{sd}"), Some(&o), an, ba);
        b.add(&format!("ORG-toe.{sd}"), Some(&o), ba, to);
        let o = b.add(
            &format!("ORG-upper_arm.{sd}"),
            Some("ORG-spine.003"),
            sh,
            el,
        );
        let o = b.add(&format!("ORG-forearm.{sd}"), Some(&o), el, wr);
        b.add(&format!("ORG-hand.{sd}"), Some(&o), wr, tip);
        let m = b.add(
            &format!("MCH-thigh_parent.{sd}"),
            Some("hips"),
            hj,
            hj + V3::new(0.0, 0.0, 0.05 * h),
        );
        b.add(&format!("MCH-shin_ik.{sd}"), Some(&m), kn, an);
        b.add(
            &format!("MCH-upper_arm_parent.{sd}"),
            Some("chest"),
            sh,
            sh + V3::new(0.0, 0.0, 0.05 * h),
        );
        b.cons = false;
        let c = b.add(&format!("thigh_fk.{sd}"), Some(&m), hj, kn);
        let c = b.add(&format!("shin_fk.{sd}"), Some(&c), kn, an);
        b.add(&format!("foot_fk.{sd}"), Some(&c), an, ba);
        b.add(
            &format!("foot_ik.{sd}"),
            Some("root"),
            an,
            an + V3::new(0.0, -0.15 * h, 0.0),
        );
        b.add(
            &format!("thigh_ik_target.{sd}"),
            Some("root"),
            kn + V3::new(0.0, -0.3 * h, 0.0),
            kn + V3::new(0.0, -0.35 * h, 0.0),
        );
        let c = b.add(&format!("upper_arm_fk.{sd}"), Some("chest"), sh, el);
        let c = b.add(&format!("forearm_fk.{sd}"), Some(&c), el, wr);
        b.add(&format!("hand_fk.{sd}"), Some(&c), wr, tip);
        b.add(
            &format!("hand_ik.{sd}"),
            Some("root"),
            wr,
            wr + (tip - wr) * 0.8,
        );
    }
}

fn unreal_layout(b: &mut B, body: &Body, s: &Spec, ue5: bool) {
    let h = body.h;
    let part = |left: bool, p: Part| -> Vec<String> {
        let sd = side(left, "l", "r");
        let n = match p {
            Part::Shoulder => "clavicle",
            Part::UpperArm => "upperarm",
            Part::LowerArm => "lowerarm",
            Part::Hand => "hand",
            Part::UpperLeg => "thigh",
            Part::LowerLeg => "calf",
            Part::Foot => "foot",
            Part::Toes => "ball",
        };
        vec![format!("{n}_{sd}")]
    };
    let twist = |left: bool, p: Part| -> String {
        let sd = side(left, "l", "r");
        let n = match p {
            Part::UpperArm => "upperarm",
            Part::LowerArm => "lowerarm",
            Part::UpperLeg => "thigh",
            _ => "calf",
        };
        format!("{n}_twist_01_{sd}")
    };
    let finger = |left: bool, k: usize, seg: usize| {
        let f = ["thumb", "index", "middle", "ring", "pinky"][k];
        format!("{f}_{seg:02}_{}", side(left, "l", "r"))
    };
    let nspine = if ue5 { 5 } else { 3 };
    let l = Std {
        root: Some(("root", true)),
        hips: "pelvis".into(),
        spine: (1..=nspine).map(|k| format!("spine_{k:02}")).collect(),
        neck: if ue5 {
            vec!["neck_01".into(), "neck_02".into()]
        } else {
            vec!["neck_01".into()]
        },
        head: "head".into(),
        head_end: None,
        part: &part,
        finger: Some(&finger),
        toe_end: None,
        twist: Some(&twist),
    };
    standard(b, body, s, &l);
    let up = V3::new(0.0, 0.0, 0.1 * h);
    let fr = b.add("ik_foot_root", Some("root"), V3::ZERO, up);
    for sx in [1.0, -1.0] {
        let an = body.leg(sx)[2];
        let sd = if sx > 0.0 { "l" } else { "r" };
        b.add(
            &format!("ik_foot_{sd}"),
            Some(&fr),
            an,
            an + V3::new(0.0, -0.05 * h, 0.0),
        );
    }
    let hr = b.add("ik_hand_root", Some("root"), V3::ZERO, up);
    let wr_r = body.arm_pts(-1.0)[3];
    let gun = b.add("ik_hand_gun", Some(&hr), wr_r, wr_r + up * 0.5);
    for sx in [1.0, -1.0] {
        let wr = body.arm_pts(sx)[3];
        let sd = if sx > 0.0 { "l" } else { "r" };
        b.add(&format!("ik_hand_{sd}"), Some(&gun), wr, wr + up * 0.5);
    }
}

fn vrm_layout(b: &mut B, body: &Body, s: &Spec) {
    let h = body.h;
    let part = |left: bool, p: Part| -> Vec<String> {
        let sd = side(left, "L", "R");
        let n = match p {
            Part::Shoulder => "Shoulder",
            Part::UpperArm => "UpperArm",
            Part::LowerArm => "LowerArm",
            Part::Hand => "Hand",
            Part::UpperLeg => "UpperLeg",
            Part::LowerLeg => "LowerLeg",
            Part::Foot => "Foot",
            Part::Toes => "ToeBase",
        };
        vec![format!("J_Bip_{sd}_{n}")]
    };
    let finger = |left: bool, k: usize, seg: usize| {
        let f = ["Thumb", "Index", "Middle", "Ring", "Little"][k];
        format!("J_Bip_{}_{f}{seg}", side(left, "L", "R"))
    };
    let l = Std {
        root: Some(("Root", true)),
        hips: "J_Bip_C_Hips".into(),
        spine: vec![
            "J_Bip_C_Spine".into(),
            "J_Bip_C_Chest".into(),
            "J_Bip_C_UpperChest".into(),
        ],
        neck: vec!["J_Bip_C_Neck".into()],
        head: "J_Bip_C_Head".into(),
        head_end: None,
        part: &part,
        finger: Some(&finger),
        toe_end: None,
        twist: None,
    };
    let (_, upper, head) = standard(b, body, s, &l);
    let hair = b.add(
        "J_Sec_Hair1_01",
        Some(&head),
        V3::new(0.0, 0.06 * h, 0.98 * h),
        V3::new(0.0, 0.09 * h, 0.90 * h),
    );
    b.add(
        "J_Sec_Hair2_01",
        Some(&hair),
        V3::new(0.0, 0.09 * h, 0.90 * h),
        V3::new(0.0, 0.10 * h, 0.82 * h),
    );
    for (sx, sd) in [(1.0, "L"), (-1.0, "R")] {
        b.add(
            &format!("J_Adj_{sd}_FaceEye"),
            Some(&head),
            V3::new(sx * 0.03 * h, -0.05 * h, body.zt(0.93)),
            V3::new(sx * 0.03 * h, -0.07 * h, body.zt(0.93)),
        );
        b.add(
            &format!("J_Sec_{sd}_Bust1"),
            Some(&upper),
            V3::new(sx * 0.05 * h, -0.05 * h, body.zt(0.75)),
            V3::new(sx * 0.05 * h, -0.10 * h, body.zt(0.74)),
        );
    }
}

fn named_layout(b: &mut B, body: &Body, s: &Spec, fam: RigFamily) {
    let tbl = super::names::table(fam);
    // Original-case display names are not needed: tables are case-insensitive.
    let find = |role: Role| -> Option<String> {
        tbl.iter()
            .find(|(_, (r, _))| *r == role)
            .map(|(k, _)| k.clone())
    };
    let pr = |left: bool, lr: Role| -> Role {
        if left {
            lr
        } else {
            super::names::mirror(lr)
        }
    };
    let part = |left: bool, p: Part| -> Vec<String> {
        let r = match p {
            Part::Shoulder => Role::LeftShoulder,
            Part::UpperArm => Role::LeftUpperArm,
            Part::LowerArm => Role::LeftLowerArm,
            Part::Hand => Role::LeftHand,
            Part::UpperLeg => Role::LeftUpperLeg,
            Part::LowerLeg => Role::LeftLowerLeg,
            Part::Foot => Role::LeftFoot,
            Part::Toes => Role::LeftToes,
        };
        vec![find(pr(left, r)).unwrap_or_else(|| format!("bone_{:?}", pr(left, r)))]
    };
    let or = |role: Role, d: &str| find(role).unwrap_or_else(|| d.to_string());
    let l = Std {
        root: None,
        hips: or(Role::Hips, "hips_bone"),
        spine: vec![
            or(Role::Spine, "spine_a"),
            or(Role::Chest, "spine_b"),
            or(Role::UpperChest, "spine_c"),
        ],
        neck: vec![or(Role::Neck, "neck_a")],
        head: or(Role::Head, "head_a"),
        head_end: None,
        part: &part,
        finger: None,
        toe_end: None,
        twist: None,
    };
    standard(b, body, s, &l);
}

fn ambiguous_layout(b: &mut B, body: &Body, s: &Spec) {
    mixamo_layout(b, body, s, "mixamorig:");
    let [hj, kn, an, ba, to] = body.leg(1.0);
    let off = V3::new(0.9 * body.hip_x, 0.0, 0.0);
    let p = b.add(
        "mixamorig:LeftUpLeg.001",
        Some("mixamorig:Hips"),
        hj + off,
        kn + off,
    );
    let p = b.add("mixamorig:LeftLeg.001", Some(&p), kn + off, an + off);
    let p = b.add("mixamorig:LeftFoot.001", Some(&p), an + off, ba + off);
    b.add("mixamorig:LeftToeBase.001", Some(&p), ba + off, to + off);
}

fn quadruped_layout(b: &mut B, body: &Body) {
    let l = body.h;
    let v = |x: f64, y: f64, z: f64| V3::new(x * l, y * l, z * l);
    let pel = b.add("spine", None, v(0.0, 0.45, 0.6), v(0.0, 0.15, 0.62));
    let s1 = b.add(
        "spine.001",
        Some(&pel),
        v(0.0, 0.15, 0.62),
        v(0.0, -0.15, 0.62),
    );
    let ch = b.add(
        "spine.002",
        Some(&s1),
        v(0.0, -0.15, 0.62),
        v(0.0, -0.45, 0.6),
    );
    let nk = b.add("neck", Some(&ch), v(0.0, -0.45, 0.6), v(0.0, -0.6, 0.85));
    b.add("head", Some(&nk), v(0.0, -0.6, 0.85), v(0.0, -0.85, 0.9));
    let t = b.add("tail", Some(&pel), v(0.0, 0.45, 0.6), v(0.0, 0.75, 0.55));
    b.add("tail.001", Some(&t), v(0.0, 0.75, 0.55), v(0.0, 1.0, 0.45));
    for (sx, sd) in [(1.0, "L"), (-1.0, "R")] {
        let x = 0.12 * sx;
        let p = b.add(
            &format!("thigh.{sd}"),
            Some(&pel),
            v(x, 0.45, 0.55),
            v(x, 0.40, 0.3),
        );
        let p = b.add(
            &format!("shin.{sd}"),
            Some(&p),
            v(x, 0.40, 0.3),
            v(x, 0.45, 0.06),
        );
        let p = b.add(
            &format!("foot.{sd}"),
            Some(&p),
            v(x, 0.45, 0.06),
            v(x, 0.38, 0.0),
        );
        b.add(
            &format!("toe.{sd}"),
            Some(&p),
            v(x, 0.38, 0.0),
            v(x, 0.32, 0.0),
        );
        let p = b.add(
            &format!("upper_arm.{sd}"),
            Some(&ch),
            v(x, -0.45, 0.55),
            v(x, -0.45, 0.3),
        );
        let p = b.add(
            &format!("forearm.{sd}"),
            Some(&p),
            v(x, -0.45, 0.3),
            v(x, -0.45, 0.06),
        );
        let p = b.add(
            &format!("hand.{sd}"),
            Some(&p),
            v(x, -0.45, 0.06),
            v(x, -0.52, 0.0),
        );
        b.add(
            &format!("f_middle.01.{sd}"),
            Some(&p),
            v(x, -0.52, 0.0),
            v(x, -0.57, 0.0),
        );
    }
}

/// Build a fixture from a spec.
pub fn build(spec: &Spec) -> Fixture {
    let body = Body::new(spec);
    let mut b = B {
        protos: Vec::new(),
        truth: BTreeMap::new(),
        generic: None,
        deform: true,
        cons: false,
    };
    match spec.style {
        Style::Mixamo { prefix } => mixamo_layout(&mut b, &body, spec, prefix),
        Style::RigifyGenerated => rigify_layout(&mut b, &body, spec),
        Style::Unreal { ue5 } => unreal_layout(&mut b, &body, spec, ue5),
        Style::Vrm => vrm_layout(&mut b, &body, spec),
        Style::Generic => generic_layout(&mut b, &body, spec),
        Style::Named(f) => named_layout(&mut b, &body, spec, f),
        Style::Ambiguous => ambiguous_layout(&mut b, &body, spec),
        Style::Quadruped => quadruped_layout(&mut b, &body),
    }
    let h = body.h;
    let yaw = Quat::from_rotation_z(spec.yaw);
    let mut rng = Rng::new(spec.seed ^ 0x005E_ED0F_F00D);

    // Per-role mass share for skin volumes (de Leva, matches rig::build's table).
    let mass = 22.0 * h * h;
    let share = |r: Role| -> f64 {
        match r {
            Role::Hips => 0.1117,
            Role::Spine => 0.1633,
            Role::Chest | Role::UpperChest => 0.0798,
            Role::Head => 0.0694,
            Role::LeftUpperArm | Role::RightUpperArm => 0.0271,
            Role::LeftLowerArm | Role::RightLowerArm => 0.0162,
            Role::LeftHand | Role::RightHand => 0.0061,
            Role::LeftUpperLeg | Role::RightUpperLeg => 0.1416,
            Role::LeftLowerLeg | Role::RightLowerLeg => 0.0433,
            Role::LeftFoot | Role::RightFoot => 0.0137,
            _ => 0.0,
        }
    };
    let radius = |r: Role| -> f64 {
        match r {
            Role::Hips | Role::Spine => 0.075,
            Role::Chest | Role::UpperChest => 0.08,
            Role::Neck => 0.03,
            Role::Head => 0.055,
            Role::LeftUpperArm | Role::RightUpperArm => 0.026,
            Role::LeftLowerArm | Role::RightLowerArm => 0.021,
            Role::LeftHand | Role::RightHand => 0.018,
            Role::LeftUpperLeg | Role::RightUpperLeg => 0.042,
            Role::LeftLowerLeg | Role::RightLowerLeg => 0.03,
            Role::LeftFoot | Role::RightFoot => 0.02,
            Role::LeftToes | Role::RightToes => 0.012,
            _ => 0.02,
        }
    };
    let mut truth = b.truth.clone();
    // Chest/UpperChest truth is convention-dependent; keep only unambiguous roles.
    truth.remove(&Role::Chest);
    truth.remove(&Role::UpperChest);
    if matches!(spec.style, Style::Quadruped) {
        truth.clear();
    }
    let role_of: BTreeMap<String, Role> = b.truth.iter().map(|(r, n)| (n.clone(), *r)).collect();
    let has_chest = b.truth.contains_key(&Role::Chest) && b.truth.contains_key(&Role::UpperChest);

    let bones: Vec<RigBone> = b
        .protos
        .iter()
        .map(|p| {
            let head = yaw * p.head;
            let tail = yaw * p.tail;
            let roll = if spec.roll { rng.range(-PI, PI) } else { 0.0 };
            let rest = bone_frame(head, tail) * Pose::from_rotation(Quat::from_rotation_y(roll));
            let role = role_of.get(&p.name).copied();
            let (skin_volume, skin_radius) = if spec.skin && p.deform {
                let v = role.map_or(0.0, |r| {
                    let s = if matches!(r, Role::Chest | Role::UpperChest) && !has_chest {
                        0.1596
                    } else {
                        share(r)
                    };
                    mass * s / 1050.0
                });
                (Some(v), role.map(|r| radius(r) * h))
            } else {
                (None, None)
            };
            RigBone {
                name: p.name.clone(),
                parent: p.parent.clone(),
                head,
                tail,
                rest,
                use_deform: p.deform,
                has_constraints: p.cons,
                skin_volume,
                skin_radius,
            }
        })
        .collect();

    let mut sole_points = Vec::new();
    if spec.soles && !matches!(spec.style, Style::Quadruped) {
        for left in [true, false] {
            let sx = if left { 1.0 } else { -1.0 };
            let foot = b.truth.get(&if left {
                Role::LeftFoot
            } else {
                Role::RightFoot
            });
            let toes = b.truth.get(&if left {
                Role::LeftToes
            } else {
                Role::RightToes
            });
            if let (Some(foot), Some(toes)) = (foot, toes) {
                let x0 = sx * body.hip_x;
                for i in 0..=8 {
                    let y = 0.040 * h + (-0.112 - 0.040) * h * i as f64 / 8.0;
                    for k in -2..=2 {
                        let x = x0 + 0.00625 * h * k as f64;
                        let bone = if y > -0.075 * h { foot } else { toes };
                        sole_points.push((bone.clone(), yaw * V3::new(x, y, 0.0)));
                        sole_points.push((bone.clone(), yaw * V3::new(x, y, 0.03 * h)));
                    }
                }
            }
        }
    }

    Fixture {
        dump: RigDump {
            object: format!("{:?}_rig", spec.style).replace(['{', '}', ':', '"', ' '], ""),
            world_from_armature: spec.world_from_armature,
            bones,
            sole_points,
            family_hint: None,
        },
        truth,
        spec: spec.clone(),
    }
}
