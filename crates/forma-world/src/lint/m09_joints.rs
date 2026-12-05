//! M9 joint limits (R3 §3.2, §4) at clip frames, for the roles the rig has. Joints that
//! cannot be measured are listed in an `M9_ROLE_ABSENT` note instead of being guessed.

use crate::lint::{arg_max, beats, runs, Ctx, ADVISORY, F};
use crate::types::{Finding, Provenance, Severity};

pub fn run(ctx: &Ctx) -> Vec<Finding> {
    let th = &ctx.th;
    let am = &ctx.angles;
    let nf = ctx.clip.frames.len();
    let mut out = Vec::new();
    let how = Provenance::Estimated {
        reason: "ROM_TABLE".into(),
    };
    if !am.missing.is_empty() {
        out.push(
            F::new("M9_ROLE_ABSENT", Severity::Pass, &ctx.ch.name)
                .val(am.missing.len() as f64, 0.0, "joints")
                .msg(format!("not measured: {}", am.missing.join("; ")))
                .how(Provenance::Exact)
                .done(),
        );
    }
    if am.specs.is_empty() {
        return out;
    }
    let vals: Vec<Vec<f64>> = (0..nf)
        .map(|f| am.eval(&ctx.track.poses[ctx.track.sample(f)]))
        .collect();
    let mut flagged = false;
    // Closest approach to a limit, as a fraction of the range, for the PASS summary.
    let mut closest: Option<(f64, usize, usize, f64)> = None;
    for (i, sp) in am.specs.iter().enumerate() {
        let sev_at = |v: f64| -> Severity {
            let (rom, warn) = if v >= 0.0 {
                (sp.rom_pos, sp.warn_pos)
            } else {
                (sp.rom_neg, sp.warn_neg)
            };
            let a = v.abs();
            if a > rom + th.joint_fail_margin {
                Severity::Fail
            } else if a > warn {
                Severity::Warn
            } else {
                Severity::Pass
            }
        };
        for (f, row) in vals.iter().enumerate() {
            let v = row[i];
            let rom = if v >= 0.0 { sp.rom_pos } else { sp.rom_neg };
            if rom.is_finite() && rom > 0.0 {
                let frac = v.abs() / rom;
                if closest.is_none_or(|c| beats(frac, c.0)) {
                    closest = Some((frac, i, f, v));
                }
            }
        }
        let bad: Vec<bool> = vals
            .iter()
            .map(|row| sev_at(row[i]) != Severity::Pass)
            .collect();
        for (f0, f1) in runs(&bad) {
            let fw = arg_max((f0..=f1).map(|f| (f, vals[f][i].abs()))).map_or(f0, |x| x.0);
            let vw = vals[fw][i];
            let sev = sev_at(vw);
            // Imported motion: angles are read against the rig's rest pose, which for
            // recorded skeletons is not anatomical neutral (CMU rest: legs abducted ~20°,
            // feet 20–35° off the shank-perpendicular), so the reading carries the rest
            // offset. Advisory until a geometric neutral is measured per joint.
            let sev = if ctx.imported {
                sev.min(Severity::Warn)
            } else {
                sev
            };
            flagged = true;
            let (motion, rom) = if vw >= 0.0 {
                (sp.pos_name, sp.rom_pos)
            } else {
                (sp.neg_name, sp.rom_neg)
            };
            let excess = vw.abs() - rom;
            out.push(
                F::new("M9_JOINT", sev, &sp.joint)
                    .frames(ctx.span(f0, f1))
                    .val(vw.abs(), rom, "deg")
                    .msg(format!(
                        "{}{} {motion} {:.0} deg exceeds {:.0} deg by {:.0} deg at f{}",
                        if ctx.imported { ADVISORY } else { "" },
                        sp.joint,
                        vw.abs(),
                        rom,
                        excess,
                        ctx.host(fw)
                    ))
                    .fix(format!("reduce {} {motion} to <= {:.0} deg", sp.joint, rom))
                    .how(how.clone())
                    .done(),
            );
        }
    }
    if !flagged {
        if let Some((frac, i, f, v)) = closest {
            let sp = &am.specs[i];
            let (motion, rom) = if v >= 0.0 {
                (sp.pos_name, sp.rom_pos)
            } else {
                (sp.neg_name, sp.rom_neg)
            };
            out.push(
                F::new("M9_JOINT", Severity::Pass, &sp.joint)
                    .frames(ctx.span(f, f))
                    .val(v.abs(), rom, "deg")
                    .msg(format!(
                        "joints within range; closest {} {motion} {:.0}% of range",
                        sp.joint,
                        frac * 100.0
                    ))
                    .how(how)
                    .done(),
            );
        }
    }
    out
}
