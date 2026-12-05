//! M15 prop consistency (R3 §4) for a rigid-body `Trajectory`.
//!
//! * (a) A prop that moves (> 1 mm per frame) while touching nothing must be ballistic under
//!   the declared gravity: `‖ẍ_com − g‖ ≤ 20 %·|g|`. Otherwise FAIL (teleport / telekinesis).
//! * (b) A prop at rest (≥ 3 frames without motion) must touch something and have its COM
//!   projection (along gravity) inside the hull of its touching vertices. Otherwise FAIL.
//! * (d) Interpenetration of prop vertices into other bodies deeper than 5 mm: WARN.
//!
//! "Touching" = a sampled mesh vertex within 5 mm of another body (statics and other bodies
//! at their rest poses, trajectory bodies at their frame poses), or a `ContactEvent` naming
//! the prop that is open at that time. (c), carried-prop separation, needs the character and
//! is not evaluated here.

use crate::lint::poly::{hull, signed_distance};
use crate::lint::scene::BodyMesh;
use crate::lint::{arg_max, perp, runs, LintOptions, F};
use crate::math::{up_of, Pose, V3};
use crate::types::{Finding, Provenance, Severity, Trajectory, World};

const MAX_VERTS: usize = 128;

struct FrameState {
    touching: bool,
    min_gap: f64,
    depth: f64,
    support: Vec<V3>,
}

pub fn run(world: &World, traj: &Trajectory, opts: &LintOptions, frame_start: i32) -> Vec<Finding> {
    let th = &opts.thresholds;
    let mut out = Vec::new();
    let nf = traj.frames.len();
    if nf == 0 || traj.names.is_empty() {
        return out;
    }
    if !(traj.fps.is_finite() && traj.fps > 0.0) {
        out.push(
            F::new("LINT_INPUT", Severity::Fail, "props")
                .msg(format!("trajectory fps {} is not positive", traj.fps))
                .done(),
        );
        return out;
    }
    let fps = traj.fps;
    let g = world.rules.gravity;
    let gmag = g.length();
    let up = up_of(g);
    let how = traj.how.clone().unwrap_or(Provenance::Exact);
    let host = |f: usize| Some((frame_start + f as i32, frame_start + f as i32));
    let span = |a: usize, b: usize| Some((frame_start + a as i32, frame_start + b as i32));

    let idx: Vec<Option<usize>> = traj
        .names
        .iter()
        .map(|n| world.bodies.iter().position(|b| &b.name == n))
        .collect();
    // Other bodies at fixed poses: everything not driven by the trajectory.
    let fixed: Vec<(BodyMesh, Pose)> = world
        .bodies
        .iter()
        .enumerate()
        .filter(|(i, _)| !idx.contains(&Some(*i)))
        .filter_map(|(i, b)| BodyMesh::new(i, b).map(|m| (m, b.rest)))
        .collect();
    let moving: Vec<Option<BodyMesh>> = idx
        .iter()
        .map(|i| i.and_then(|i| BodyMesh::new(i, &world.bodies[i])))
        .collect();

    for (pi, name) in traj.names.iter().enumerate() {
        let Some(bi) = idx[pi] else {
            out.push(
                F::new("LINT_INPUT", Severity::Warn, name)
                    .msg(format!("trajectory body '{name}' is not in the world"))
                    .done(),
            );
            continue;
        };
        let body = &world.bodies[bi];
        let verts = sample_verts(&body.mesh.verts);
        let pose_at = |f: usize, i: usize| traj.frames[f].get(i).copied().unwrap_or(Pose::IDENTITY);
        let com: Vec<V3> = (0..nf)
            .map(|f| pose_at(f, pi).transform_point(body.mass.com_local))
            .collect();
        let mut evs: Vec<_> = traj
            .events
            .iter()
            .filter(|e| &e.a == name || &e.b == name)
            .collect();
        evs.sort_by(|a, b| a.t.total_cmp(&b.t));
        // Open when more contacts have begun than ended, or an event falls in this frame.
        let event_open = |f: usize| -> bool {
            let t = f as f64 / fps;
            let slack = 0.5 / fps;
            let mut open: i32 = 0;
            for e in &evs {
                if (e.t - t).abs() <= slack {
                    return true;
                }
                if e.t > t {
                    break;
                }
                open += if e.began { 1 } else { -1 };
            }
            open > 0
        };
        let states: Vec<FrameState> = (0..nf)
            .map(|f| {
                let pose = pose_at(f, pi);
                let mut st = FrameState {
                    touching: event_open(f),
                    min_gap: f64::INFINITY,
                    depth: 0.0,
                    support: Vec::new(),
                };
                for &v in &verts {
                    let p = pose.transform_point(v);
                    let mut best = f64::INFINITY;
                    for (m, mp) in &fixed {
                        best = best.min(m.signed(mp, p).sdf);
                    }
                    for (oi, om) in moving.iter().enumerate() {
                        if oi == pi {
                            continue;
                        }
                        if let Some(om) = om {
                            best = best.min(om.signed(&pose_at(f, oi), p).sdf);
                        }
                    }
                    st.min_gap = st.min_gap.min(best);
                    st.depth = st.depth.max(-best);
                    if best <= th.prop_contact {
                        st.touching = true;
                        st.support.push(p);
                    }
                }
                st
            })
            .collect();
        let mut flagged = false;

        // (a) motion without contact that is not ballistic.
        let tol = th.prop_ballistic * gmag + 1e-6;
        let mut err = vec![0.0; nf];
        let bad: Vec<bool> = (0..nf)
            .map(|f| {
                if f == 0 || f + 1 >= nf {
                    return false;
                }
                let moved = (com[f] - com[f - 1])
                    .length()
                    .max((com[f + 1] - com[f]).length());
                let free =
                    !states[f - 1].touching && !states[f].touching && !states[f + 1].touching;
                let acc = (com[f + 1] - com[f] * 2.0 + com[f - 1]) * (fps * fps);
                err[f] = (acc - g).length();
                moved > th.prop_move && free && err[f] > tol
            })
            .collect();
        for (f0, f1) in runs(&bad) {
            flagged = true;
            let peak = (f0..=f1).map(|f| err[f]).fold(0.0, f64::max);
            let (val, unit) = if gmag > 0.0 {
                (peak / gmag * 100.0, "%g")
            } else {
                (peak, "m/s2")
            };
            out.push(
                F::new("M15_TELEPORT", Severity::Fail, name)
                    .frames(span(f0, f1))
                    .val(val, if gmag > 0.0 { th.prop_ballistic * 100.0 } else { 0.0 }, unit)
                    .msg(format!(
                        "'{name}' moves with no contact and is not in free fall ({peak:.1} m/s2 off g)"
                    ))
                    .fix("give it a contact (hand/support) or let it fall ballistically")
                    .how(how.clone())
                    .done(),
            );
        }

        // (b) at rest but unsupported.
        let still: Vec<bool> = (0..nf)
            .map(|f| {
                let next = (f + 1).min(nf - 1);
                let prev = f.saturating_sub(1);
                let dx = (com[next] - com[f])
                    .length()
                    .max((com[f] - com[prev]).length());
                let dq = pose_at(next, pi)
                    .rotation
                    .angle_between(pose_at(f, pi).rotation);
                dx <= th.prop_move && dq <= 0.01
            })
            .collect();
        for (f0, f1) in runs(&still) {
            if f1 - f0 + 1 < 3 {
                continue;
            }
            let st = &states[f1];
            if !st.touching {
                flagged = true;
                out.push(
                    F::new("M15_UNSUPPORTED", Severity::Fail, name)
                        .frames(span(f0, f1))
                        .val(st.min_gap * 100.0, th.prop_contact * 100.0, "cm")
                        .msg(format!(
                            "'{name}' rests {:.1} cm above every surface",
                            st.min_gap * 100.0
                        ))
                        .fix("place it on a support (oracle `on`) or let it fall")
                        .how(how.clone())
                        .done(),
                );
                continue;
            }
            if st.support.is_empty() {
                continue; // touching only through contact events
            }
            let e1 = up.any_orthonormal_vector();
            let e2 = up.cross(e1);
            let o = st.support[0];
            let pts: Vec<[f64; 2]> = st
                .support
                .iter()
                .map(|p| [(*p - o).dot(e1), (*p - o).dot(e2)])
                .collect();
            let c = perp(com[f1] - o, up);
            let margin = signed_distance(&hull(&pts), [c.dot(e1), c.dot(e2)]);
            if margin < 0.0 {
                flagged = true;
                out.push(
                    F::new("M15_UNSUPPORTED", Severity::Fail, name)
                        .frames(span(f0, f1))
                        .val(-margin * 100.0, 0.0, "cm")
                        .msg(format!(
                            "'{name}' at rest with its COM {:.1} cm outside its support",
                            -margin * 100.0
                        ))
                        .fix("move it so its COM is over the support, or let it topple")
                        .how(how.clone())
                        .done(),
                );
            }
        }

        // (d) interpenetration.
        let (fd, dmax) =
            arg_max(states.iter().enumerate().map(|(f, s)| (f, s.depth))).unwrap_or((0, 0.0));
        if dmax > th.prop_pen {
            flagged = true;
            out.push(
                F::new("M15_PENETRATION", Severity::Warn, name)
                    .frames(host(fd))
                    .val(dmax * 100.0, th.prop_pen * 100.0, "cm")
                    .msg(format!(
                        "'{name}' sinks {:.1} cm into another body",
                        dmax * 100.0
                    ))
                    .fix("separate the bodies or re-run settle")
                    .how(how.clone())
                    .done(),
            );
        }
        if !flagged {
            out.push(
                F::new("M15_PROPS", Severity::Pass, name)
                    .val(0.0, 0.0, "")
                    .msg(format!("'{name}' moves consistently"))
                    .how(how.clone())
                    .done(),
            );
        }
    }
    out
}

fn sample_verts(v: &[V3]) -> Vec<V3> {
    let mut u: Vec<V3> = Vec::new();
    for p in v {
        if !u.iter().any(|q| (*q - *p).length() < 1e-9) {
            u.push(*p);
        }
        if u.len() >= 4 * MAX_VERTS {
            break;
        }
    }
    if u.len() <= MAX_VERTS {
        return u;
    }
    let step = u.len().div_ceil(MAX_VERTS);
    u.into_iter().step_by(step).collect()
}
