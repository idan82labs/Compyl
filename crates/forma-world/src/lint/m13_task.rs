//! M13 task / contact achievement (R3 §4): distance from a body point to its declared
//! target (a world point or a body surface) at the target frame.

use crate::lint::scene::Scene;
use crate::lint::{Ctx, TargetGoal, TargetPoint, F};
use crate::types::{Finding, Provenance, Severity};

pub fn run(ctx: &Ctx) -> Vec<Finding> {
    let nf = ctx.clip.frames.len();
    let sk = &ctx.ch.skeleton;
    let mut out = Vec::new();
    for t in &ctx.opts.targets {
        let f = t.frame.unwrap_or(nf - 1).min(nf - 1);
        let poses = &ctx.track.poses[ctx.track.sample(f)];
        let point = match &t.point {
            TargetPoint::Contact(i) => sk
                .contacts
                .get(*i)
                .map(|c| poses[c.joint].transform_point(c.local)),
            TargetPoint::Joint { joint, local } => {
                poses.get(*joint).map(|p| p.transform_point(*local))
            }
            TargetPoint::Role { role, local } => {
                sk.joint(*role).map(|j| poses[j].transform_point(*local))
            }
        };
        let Some(p) = point else {
            out.push(
                F::new("M13_TASK", Severity::Warn, &t.name)
                    .frames(ctx.span(f, f))
                    .msg(format!("target '{}': body point not on this rig", t.name))
                    .how(Provenance::Exact)
                    .done(),
            );
            continue;
        };
        let dist = match &t.goal {
            TargetGoal::Point(q) => Some((p - *q).length()),
            TargetGoal::Surface(name) => {
                let idx = ctx.world.bodies.iter().position(|b| &b.name == name);
                idx.and_then(|i| {
                    Scene::filtered(ctx.world, |j, _| j == i)
                        .query(p)
                        .map(|h| h.sdf.max(0.0))
                })
            }
        };
        let Some(d) = dist else {
            out.push(
                F::new("M13_TASK", Severity::Warn, &t.name)
                    .frames(ctx.span(f, f))
                    .msg(format!(
                        "target '{}': goal body not found or has no mesh",
                        t.name
                    ))
                    .how(Provenance::Exact)
                    .done(),
            );
            continue;
        };
        let sev = if d <= t.pass_within {
            Severity::Pass
        } else if d <= t.fail_beyond {
            Severity::Warn
        } else {
            Severity::Fail
        };
        let limit = if sev == Severity::Fail {
            t.fail_beyond
        } else {
            t.pass_within
        };
        out.push(
            F::new("M13_TASK", sev, &t.name)
                .frames(ctx.span(f, f))
                .val(d * 100.0, limit * 100.0, "cm")
                .msg(format!(
                    "'{}' ends {:.1} cm from its target",
                    t.name,
                    d * 100.0
                ))
                .fix(format!(
                    "move '{}' {:.1} cm onto the target (reach IK)",
                    t.name,
                    d * 100.0
                ))
                .how(Provenance::Exact)
                .done(),
        );
    }
    out
}
