//! The figure as text an agent can act on (≤ 300 tokens): what was asked, what was built,
//! the numbers that decide placement (fits a seat, reaches a shelf, passes a doorway), and
//! the rig's health. Every number is measured on the built mesh; estimates are tagged.

use crate::figure::Figure;
use crate::segments::Segment;

fn cm(x: f64) -> String {
    format!("{:.1}", x * 100.0)
}

/// One-figure report. `name` is the figure's path in the world.
pub fn brief(f: &Figure, name: &str, defects: usize) -> String {
    let a = &f.anthro;
    let t = &f.targets;
    let mut out = String::new();
    out.push_str(&format!(
        "FIGURE {name} {} {:.0}y {:.3}m {:.1}kg BMI {:.1} build={} seed={} {:.0}ms\n",
        t.sex.word(),
        t.age,
        a.stature,
        a.mass,
        a.bmi,
        t.build.word(),
        f.spec.seed,
        f.build_ms
    ));
    let worst = f
        .solve
        .residuals
        .iter()
        .map(|r| (r.name, r.rel()))
        .max_by(|x, y| x.1.abs().total_cmp(&y.1.abs()))
        .unwrap_or(("-", 0.0));
    out.push_str(&format!(
        " solve {} it, worst {} {:+.2}%{}{}\n",
        f.solve.iterations,
        worst.0,
        100.0 * worst.1,
        if f.solve.extrapolated.is_empty() {
            String::new()
        } else {
            format!(", EXTRAPOLATED {}", f.solve.extrapolated.join(","))
        },
        if f.solve.residuals.iter().any(|r| r.rel().abs() > 0.03) {
            " WARN target missed >3%"
        } else {
            ""
        }
    ));
    out.push_str(&format!(
        " heights m: eye {:.2} shoulder {:.2} hip {:.2} knee {:.2} crotch {:.2} com {:.2}\n",
        a.eye_height,
        a.shoulder_height,
        a.hip_joint_height,
        a.knee_height,
        a.crotch_height,
        a.com_height
    ));
    out.push_str(&format!(
        " widths cm: shoulders {} bideltoid {} hips {} depth {}; girth chest {} waist {}\n",
        cm(a.biacromial),
        cm(a.bideltoid),
        cm(a.hip_breadth),
        cm(a.body_depth),
        cm(a.chest_circ),
        cm(a.waist_circ)
    ));
    out.push_str(&format!(
        " lengths cm: upper arm {} forearm {} hand {} foot {}; reach arm {:.2}m overhead {:.2}m\n",
        cm(a.acromion_radiale),
        cm(a.radiale_stylion),
        cm(a.hand_length),
        cm(a.foot_length),
        a.arm_reach,
        a.overhead_reach
    ));
    let seg = |s: Segment| {
        f.mass
            .segments
            .iter()
            .filter(|x| x.segment == s)
            .map(|x| x.mass)
            .sum::<f64>()
    };
    out.push_str(&format!(
        " mass kg [estimated: volume x Dempster density]: head {:.1} trunk {:.1} thigh {:.1} shank {:.1} foot {:.1} uarm {:.1} farm {:.1} hand {:.1}\n",
        seg(Segment::HeadNeck),
        seg(Segment::Trunk),
        seg(Segment::ThighL),
        seg(Segment::ShankL),
        seg(Segment::FootL),
        seg(Segment::UpperArmL),
        seg(Segment::ForearmL),
        seg(Segment::HandL)
    ));
    out.push_str(&format!(
        " passes doorway >= {:.2}m wide (bideltoid+4cm) [estimated]; seat height <= {:.2}m (knee-2cm) [estimated]\n",
        a.bideltoid + 0.04,
        a.knee_height - 0.02
    ));
    out.push_str(&format!(
        " rig {} bones fingers 5x3 toes 5 weights<=8 normalised limits {} defects {}\n",
        f.skeleton.bones.len(),
        f.limits.len(),
        defects
    ));
    if let Some(l) = &f.spec.limb {
        out.push_str(&format!(
            " limb {l}: {:.1} kg removed (mass above is the residual body); {} bones beyond kept without skin\n",
            f.limb_removed,
            f.absent.len()
        ));
    }
    out
}
