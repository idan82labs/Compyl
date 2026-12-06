//! Build pipeline (text → assembly → solve → mobility → members → sweep → expectations) and
//! the answers to `ask` questions: degrees of freedom, what moves when a part turns, ratio
//! between two parts, stroke/travel, valve-timing events, clearances, and the drive torque
//! needed (power balance on the solved motion, checked against the slider-crank closed form).

use std::collections::BTreeMap;
use std::f64::consts::TAU;
use std::time::Instant;

use super::kin::{self, conn_world, finding, Mobility, Model, Solved};
use super::members::{self, Tracks};
use super::sweep::{sweep_assembly, Extra, SweepOpts, SweepReport};
use super::text::{coord_ref, parse};
use super::{AsmError, Assembly, Coupling, Expect, MateKind};
use crate::math::{Pose, V3};
use crate::types::{Finding, Severity};

#[derive(Clone, Copy, Debug)]
pub struct BuildOpts {
    pub sweep: bool,
    pub sweep_opts: SweepOpts,
}

impl Default for BuildOpts {
    fn default() -> Self {
        Self {
            sweep: true,
            sweep_opts: SweepOpts::default(),
        }
    }
}

/// Everything known about a built assembly.
pub struct Built {
    pub asm: Assembly,
    pub model: Model,
    pub solved: Solved,
    pub mobility: Mobility,
    pub tracks: Tracks,
    pub sweep: Option<SweepReport>,
    /// All findings (solver, mobility, members, sweep, broken expectations), worst first.
    pub findings: Vec<Finding>,
    pub seconds_solve: f64,
    pub seconds_sweep: f64,
    pub text_chars: usize,
}

/// Builds an assembly from its text form.
pub fn build(text: &str, opts: &BuildOpts) -> Result<Built, Vec<AsmError>> {
    let t0 = Instant::now();
    let asm = parse(text)?;
    build_asm(asm, opts, text.chars().count(), t0)
}

pub fn build_asm(
    mut asm: Assembly,
    opts: &BuildOpts,
    text_chars: usize,
    t0: Instant,
) -> Result<Built, Vec<AsmError>> {
    let (model, st) = Model::build(&asm).map_err(|e| vec![e])?;
    let solved = kin::run_motion(&asm, &model, &st);
    let mobility = kin::mobility(&asm, &model, &kin::state_at(&solved, 0));
    let tracks = members::expand(&mut asm, &solved).map_err(|e| vec![e])?;
    let seconds_solve = t0.elapsed().as_secs_f64();
    let t1 = Instant::now();
    let sweep = if opts.sweep && solved.complete {
        let names: Vec<String> = tracks.chains.iter().flat_map(|c| c.links.clone()).collect();
        let meshes = tracks
            .chains
            .iter()
            .flat_map(|c| {
                c.parts
                    .iter()
                    .map(|&p| std::sync::Arc::clone(&asm.parts[p].mesh))
            })
            .collect();
        let poses: Vec<Vec<Pose>> = (0..solved.poses.len())
            .map(|fi| {
                tracks
                    .chains
                    .iter()
                    .flat_map(|c| c.poses[fi].iter().copied())
                    .collect()
            })
            .collect();
        let inst_scale = tracks
            .springs
            .iter()
            .map(|s| (s.instance, s.scale.clone()))
            .collect();
        let at = |t: f64, p: &[Pose]| members::at(&asm, &tracks, t, p);
        let extra = Extra {
            names,
            meshes,
            poses,
            inst_scale,
            at: &at,
        };
        Some(sweep_assembly(
            &asm,
            &model,
            &solved,
            Some(extra),
            &opts.sweep_opts,
        ))
    } else {
        None
    };
    let seconds_sweep = t1.elapsed().as_secs_f64();
    let mut b = Built {
        asm,
        model,
        solved,
        mobility,
        tracks,
        sweep,
        findings: Vec::new(),
        seconds_solve,
        seconds_sweep,
        text_chars,
    };
    let mut fs: Vec<Finding> = b.solved.findings.clone();
    fs.extend(b.mobility.findings.iter().cloned());
    fs.extend(b.tracks.findings.iter().cloned());
    if let Some(s) = &b.sweep {
        fs.extend(s.findings.iter().cloned());
    }
    fs.extend(never_moves(&b));
    fs.extend(check_expects(&b));
    fs.sort_by(|x, y| {
        y.severity
            .cmp(&x.severity)
            .then_with(|| x.code.cmp(&y.code))
    });
    b.findings = fs;
    Ok(b)
}

/// A part on a moving mate that never moves although drives run.
fn never_moves(b: &Built) -> Vec<Finding> {
    if b.asm.drives.is_empty() || b.solved.poses.len() < 2 {
        return Vec::new();
    }
    let mut out = Vec::new();
    for (i, inst) in b.asm.instances.iter().enumerate() {
        let on_moving = b
            .asm
            .mates
            .iter()
            .any(|m| !matches!(m.kind, MateKind::Fixed) && m.b.instance == inst.name);
        if !on_moving {
            continue;
        }
        let p0 = b.solved.poses[0][i];
        let moved = b.solved.poses.iter().any(|p| {
            (p[i].translation - p0.translation).length() > 1e-9
                || p[i].rotation.dot(p0.rotation).abs() < 1.0 - 1e-12
        });
        if !moved {
            out.push(finding(
                "ASM_NEVER_MOVES",
                Severity::Warn,
                &inst.name,
                0.0,
                1.0,
                "m",
                format!(
                    "{} sits on a moving mate but never moves under the drives",
                    inst.name
                ),
                Some(format!(
                    "couple or connect {} to the driven chain, or make its mate fixed",
                    inst.name
                )),
            ));
        }
    }
    out
}

// ---------------------------------------------------------------------------------------
// Measures
// ---------------------------------------------------------------------------------------

/// Value of a mate's primary coordinate from poses (angle about a's axis from a's ref to b's
/// ref, or distance along a's axis), not unwrapped.
pub fn mate_value(asm: &Assembly, poses: &[Pose], mi: usize) -> f64 {
    let m = &asm.mates[mi];
    let (Some(a), Some(b)) = (conn_world(asm, poses, &m.a), conn_world(asm, poses, &m.b)) else {
        return 0.0;
    };
    let rel = a.inverse() * b;
    if m.kind.is_angle(m.kind.primary()) {
        let x = rel.rotation * V3::X;
        x.y.atan2(x.x)
    } else {
        rel.translation.z
    }
}

/// A mate's primary coordinate over the frames, unwrapped.
pub fn mate_track(b: &Built, mi: usize) -> Vec<f64> {
    let ang = b.asm.mates[mi]
        .kind
        .is_angle(b.asm.mates[mi].kind.primary());
    let mut out: Vec<f64> = Vec::with_capacity(b.solved.poses.len());
    for p in &b.solved.poses {
        let v = mate_value(&b.asm, p, mi);
        let v = match (ang, out.last()) {
            (true, Some(&prev)) => v + TAU * ((prev - v) / TAU).round(),
            _ => v,
        };
        out.push(v);
    }
    out
}

fn mate_of(b: &Built, name: &str) -> Result<usize, String> {
    let c = coord_ref(&b.asm, name)?;
    b.asm
        .mate_index(&c.mate)
        .ok_or_else(|| format!("no mate '{}'", c.mate))
}

/// Travel of an instance's origin: extent along its direction of largest spread (m).
pub fn travel(b: &Built, inst: &str) -> Result<f64, String> {
    let i = b
        .asm
        .instance_index(inst)
        .ok_or_else(|| format!("no part '{inst}'"))?;
    let pts: Vec<V3> = b.solved.poses.iter().map(|p| p[i].translation).collect();
    let n = pts.len().max(1) as f64;
    let mean = pts.iter().fold(V3::ZERO, |a, p| a + *p) / n;
    // principal direction by power iteration on the covariance
    let mut c = [[0.0f64; 3]; 3];
    for p in &pts {
        let d = *p - mean;
        let v = [d.x, d.y, d.z];
        for r in 0..3 {
            for s in 0..3 {
                c[r][s] += v[r] * v[s];
            }
        }
    }
    let mut v = V3::new(1.0, 0.7, 0.3);
    for _ in 0..100 {
        let w = V3::new(
            c[0][0] * v.x + c[0][1] * v.y + c[0][2] * v.z,
            c[1][0] * v.x + c[1][1] * v.y + c[1][2] * v.z,
            c[2][0] * v.x + c[2][1] * v.y + c[2][2] * v.z,
        );
        if w.length() < 1e-300 {
            return Ok(0.0);
        }
        v = w.normalize();
    }
    let (lo, hi) = pts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, p| {
        (a.0.min(p.dot(v)), a.1.max(p.dot(v)))
    });
    Ok(hi - lo)
}

/// Turns of `a` per turn of `b` over the motion.
pub fn ratio(b: &Built, a: &str, c: &str) -> Result<f64, String> {
    let (ma, mb) = (mate_of(b, a)?, mate_of(b, c)?);
    let (ta, tb) = (mate_track(b, ma), mate_track(b, mb));
    let (da, db) = (
        ta.last().unwrap_or(&0.0) - ta.first().unwrap_or(&0.0),
        tb.last().unwrap_or(&0.0) - tb.first().unwrap_or(&0.0),
    );
    if db.abs() < 1e-12 {
        return Err(format!("{c} does not move"));
    }
    Ok(da / db)
}

fn check_expects(b: &Built) -> Vec<Finding> {
    let mut out = Vec::new();
    let mut broken = |subject: &str, msg: String, fix: String, v: f64, lim: f64| {
        out.push(finding(
            "ASM_EXPECT",
            Severity::Fail,
            subject,
            v,
            lim,
            "",
            msg,
            Some(fix),
        ));
    };
    for e in &b.asm.expects {
        match e {
            Expect::Travel {
                instance,
                value,
                tol,
            } => match travel(b, instance) {
                Ok(t) if (t - value).abs() <= *tol => {}
                Ok(t) => broken(
                    instance,
                    format!(
                        "expect {instance} travel {:.2} mm: it travels {:.3} mm",
                        value * 1e3,
                        t * 1e3
                    ),
                    "change the crank radius / lever length that sets this travel".into(),
                    t,
                    *value,
                ),
                Err(m) => broken(
                    instance,
                    format!("expect {instance} travel: {m}"),
                    "name a declared part".into(),
                    0.0,
                    *value,
                ),
            },
            Expect::Ratio {
                a,
                b: c,
                num,
                den,
                signed,
            } => {
                match ratio(b, a, c) {
                    Ok(r) => {
                        let want = num / den;
                        let got = if *signed { r } else { r.abs() };
                        if (got - want).abs() > 1e-6 * want.abs().max(1e-9) {
                            broken(a, format!("expect {a} : {c} = {num} : {den}: measured {got:.6}"), format!("check the coupling between {a} and {c} (tooth counts or ratio)"), got, want);
                        }
                    }
                    Err(m) => broken(
                        a,
                        format!("expect {a} : {c}: {m}"),
                        "name parts on moving mates".into(),
                        0.0,
                        num / den,
                    ),
                }
            }
            Expect::Clear { min } => {
                if let Some(s) = &b.sweep {
                    if let Some(c) = s.contacts.first() {
                        broken(
                            &c.a,
                            format!(
                                "expect clear: {} meets {} ({:.2} mm deep)",
                                c.a,
                                c.b,
                                c.depth * 1e3
                            ),
                            "see the interference findings".into(),
                            c.depth,
                            0.0,
                        );
                    } else if let Some(c) = s.clearances.iter().find(|c| c.min < *min) {
                        broken(
                            &c.a,
                            format!(
                                "expect clear {:.2} mm: {} passes {} at {:.3} mm",
                                min * 1e3,
                                c.a,
                                c.b,
                                c.min * 1e3
                            ),
                            format!(
                                "move {} or {} apart by {:.2} mm",
                                c.a,
                                c.b,
                                (min - c.min) * 1e3
                            ),
                            c.min,
                            *min,
                        );
                    }
                }
            }
            Expect::Opens { mate, value } => match mate_of(b, mate) {
                Ok(mi) => {
                    let t = mate_track(b, mi);
                    let r = t.iter().cloned().fold(f64::NEG_INFINITY, f64::max)
                        - t.iter().cloned().fold(f64::INFINITY, f64::min);
                    if r + 1e-9 < *value {
                        broken(
                            mate,
                            format!(
                                "expect {mate} opens {:.1}: it sweeps {:.1}",
                                value.to_degrees(),
                                r.to_degrees()
                            ),
                            "extend the drive or the mate limits".into(),
                            r,
                            *value,
                        );
                    }
                }
                Err(m) => broken(mate, m, "name a mate or a part".into(), 0.0, *value),
            },
            Expect::Dof { n } => {
                if b.mobility.dof != *n {
                    broken(
                        "assembly",
                        format!("expect dof {n}: the mechanism has {}", b.mobility.dof),
                        "see the mobility findings (redundant or missing mates)".into(),
                        b.mobility.dof as f64,
                        *n as f64,
                    );
                }
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------------------
// Report and questions
// ---------------------------------------------------------------------------------------

/// Compresses names like piston_1, piston_2 … into piston_1..4.
pub fn compress(names: &[String]) -> String {
    let mut groups: BTreeMap<String, Vec<i64>> = BTreeMap::new();
    let mut plain = Vec::new();
    for n in names {
        let digits: String = n
            .chars()
            .rev()
            .take_while(|c| c.is_ascii_digit())
            .collect::<Vec<_>>()
            .into_iter()
            .rev()
            .collect();
        if digits.is_empty() || digits.len() == n.len() {
            plain.push(n.clone());
        } else {
            groups
                .entry(n[..n.len() - digits.len()].to_string())
                .or_default()
                .push(digits.parse().unwrap_or(0));
        }
    }
    let mut out = plain;
    for (p, mut v) in groups {
        v.sort_unstable();
        if v.len() == 1 {
            out.push(format!("{p}{}", v[0]));
        } else {
            out.push(format!("{p}{}..{} ({})", v[0], v[v.len() - 1], v.len()));
        }
    }
    out.join(", ")
}

/// One header line and the finding lines (failures and warnings only).
pub fn report(b: &Built) -> Vec<String> {
    let moving = moving_instances(b);
    let tris: usize = b
        .asm
        .instances
        .iter()
        .map(|i| b.asm.parts[i.part].mesh.tris.len())
        .sum::<usize>()
        + b.tracks
            .chains
            .iter()
            .map(|c| {
                c.parts
                    .iter()
                    .map(|&p| b.asm.parts[p].mesh.tris.len())
                    .sum::<usize>()
            })
            .sum::<usize>();
    let links: usize = b.tracks.chains.iter().map(|c| c.links.len()).sum();
    let mut l = vec![format!(
        "ASM {}: {} parts ({} moving{}), {} mates, {} couplings, dof {}, {} frames {}, closure {:.0e}{}",
        b.asm.name,
        b.asm.instances.len() + links,
        moving.len() + links,
        if links > 0 { format!(", {links} chain links") } else { String::new() },
        b.asm.mates.len(),
        b.asm.couplings.len(),
        b.mobility.dof,
        b.solved.frames.len(),
        if b.solved.complete { "solved" } else { "INCOMPLETE" },
        b.solved.residual.iter().cloned().fold(0.0, f64::max),
        match &b.sweep {
            Some(s) => format!(", sweep {} pairs {} contacts", s.pairs_narrow, s.contacts.len()),
            None => String::new(),
        }
    )];
    let _ = tris;
    for f in &b.findings {
        if f.severity == Severity::Pass {
            continue;
        }
        let tag = if f.severity == Severity::Fail {
            "FAIL"
        } else {
            "WARN"
        };
        l.push(format!(
            "{tag} {} {}{}",
            f.code,
            f.message,
            f.fix
                .as_ref()
                .map(|x| format!(" → {x}"))
                .unwrap_or_default()
        ));
    }
    l
}

fn moving_instances(b: &Built) -> Vec<String> {
    let n = b.asm.instances.len();
    (0..n)
        .filter(|&i| {
            let p0 = b.solved.poses[0][i];
            b.solved.poses.iter().any(|p| {
                (p[i].translation - p0.translation).length() > 1e-9
                    || p[i].rotation.dot(p0.rotation).abs() < 1.0 - 1e-12
            }) || b.tracks.springs.iter().any(|s| s.instance == i)
        })
        .map(|i| b.asm.instances[i].name.clone())
        .collect()
}

/// Answers one question. Forms: `dof`, `moves X`, `ratio A B`, `travel X`, `timing`,
/// `clearance [N]`, `torque [rpm N]`, `findings`.
pub fn ask(b: &Built, q: &str) -> Result<Vec<String>, String> {
    let w: Vec<&str> = q.split_whitespace().collect();
    match w.first().copied().unwrap_or("") {
        "dof" | "mobility" => {
            let m = &b.mobility;
            let mut l = vec![format!(
                "dof {} (first order {}, finite {}), {} drive(s), {} free after drives; {} coordinates, {} constraint rows, rank {}; Grübler {}",
                m.dof, m.dof, m.finite_dof, m.drives, m.free_after_drives, m.coords, m.rows, m.rank, m.grubler
            )];
            if !m.redundant.is_empty() {
                l.push(format!("redundant (consistent, removable): {}", m.redundant.len()));
            }
            for f in &m.free_motions {
                l.push(format!("free: {}", f.join(", ")));
            }
            Ok(l)
        }
        "moves" | "what" => {
            let x = w.iter().rev().find(|s| b.asm.instance_index(s).is_some() || b.asm.mate_index(s).is_some()).ok_or("name a part: `moves crankshaft`")?;
            let mv = moves_with(b, x)?;
            Ok(vec![format!("{x} moves {} parts: {}", mv.len(), compress(&mv))])
        }
        "ratio" => {
            let (a, c) = (w.get(1).ok_or("ratio A B")?, w.get(2).ok_or("ratio A B")?);
            let r = ratio(b, a, c)?;
            Ok(vec![format!("{a} : {c} = {r:.6} ({} sense)", if r >= 0.0 { "same" } else { "opposite" })])
        }
        "travel" | "stroke" => {
            let x = w.get(1).ok_or("travel PART")?;
            Ok(vec![format!("{x} travels {:.4} mm", travel(b, x)? * 1e3)])
        }
        "timing" | "valves" | "events" => Ok(timing(b)),
        "clearance" | "clear" => {
            let s = b.sweep.as_ref().ok_or("no sweep in this build")?;
            let n: usize = w.get(1).and_then(|x| x.parse().ok()).unwrap_or(10);
            let mut l = vec![format!("{} contacts, {} near misses below {:.1} mm ({} pairs judged, {:.1} s)", s.contacts.len(), s.clearances.len(), 2.0, s.pairs_narrow + s.pairs_static, s.seconds)];
            for c in s.contacts.iter().take(n) {
                l.push(format!("{} × {}: {:.3} mm deep at frame {:.2}", c.a, c.b, c.depth * 1e3, c.frame));
            }
            for c in s.clearances.iter().take(n) {
                l.push(format!("{} – {}: {:.3} mm at frame {:.2}", c.a, c.b, c.min * 1e3, c.frame));
            }
            Ok(l)
        }
        "torque" => {
            let rpm = w.iter().position(|x| *x == "rpm").and_then(|i| w.get(i + 1)).and_then(|x| x.parse::<f64>().ok());
            let (tq, scale) = drive_torque(b, rpm)?;
            let (lo, hi) = tq.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |a, &x| (a.0.min(x), a.1.max(x)));
            let mean = tq.iter().sum::<f64>() / tq.len().max(1) as f64;
            Ok(vec![format!("drive torque {lo:.2} … {hi:.2} N·m (mean {mean:.3}) at {scale}, from part masses (mesh volume × material density), gravity −z, no friction or springs")])
        }
        "findings" => Ok(report(b)),
        other => Err(format!("unknown question '{other}'; ask: dof, moves X, ratio A B, travel X, timing, clearance, torque [rpm N], findings")),
    }
}

/// Parts that move when `x` (a part or mate) moves, the other drives held.
pub fn moves_with(b: &Built, x: &str) -> Result<Vec<String>, String> {
    let c = coord_ref(&b.asm, x)?;
    let mut asm = b.asm.clone();
    asm.drives.clear();
    asm.drives.insert(
        0,
        super::Drive {
            coord: c.clone(),
            motion: super::Motion::Constant {
                start: 0.0,
                per_frame: 0.0,
            },
        },
    );
    asm.frames = [1, 1];
    let (model, st) = Model::build(&asm).map_err(|e| e.message)?;
    let s0 = kin::solve_at(&asm, &model, &st, 1.0).ok_or("the mechanism does not close")?;
    let mut s1 = s0.clone();
    let mi = asm.mate_index(&c.mate).ok_or("mate")?;
    let k = model
        .coords
        .iter()
        .position(|cd| cd.mate == Some(mi))
        .ok_or("that mate closes a loop; name a part on a tree mate")?;
    let eps = if asm.mates[mi].kind.is_angle(0) {
        1e-3
    } else {
        1e-5
    };
    s1.q[k] += eps;
    let info = model.solve(&mut s1);
    if !info.converged {
        return Err(format!("{x} cannot move from here (locked or at a limit)"));
    }
    Ok((0..asm.instances.len())
        .filter(|&i| {
            (s1.poses[i].translation - s0.poses[i].translation).length() > 1e-10
                || s1.poses[i].rotation.dot(s0.poses[i].rotation).abs() < 1.0 - 1e-14
        })
        .map(|i| asm.instances[i].name.clone())
        .collect())
}

/// Opening and closing of every cam follower, in degrees of the first drive.
pub fn timing(b: &Built) -> Vec<String> {
    let mut l = Vec::new();
    let drive0: Vec<f64> = b
        .solved
        .drive_values
        .iter()
        .map(|d| d.first().copied().unwrap_or(0.0))
        .collect();
    for c in &b.asm.couplings {
        let Coupling::Cam { follower, .. } = c else {
            continue;
        };
        let Some(mi) = b.asm.mate_index(&follower.mate) else {
            continue;
        };
        let t = mate_track(b, mi);
        // the closed position is the most common one: the median (as the independent checker)
        let mut sorted = t.clone();
        sorted.sort_by(f64::total_cmp);
        let base = sorted.get(sorted.len() / 2).copied().unwrap_or(0.0);
        let lift: Vec<f64> = t.iter().map(|x| (x - base).abs()).collect();
        let mx = lift.iter().cloned().fold(0.0, f64::max);
        let open: Vec<bool> = lift.iter().map(|x| *x > 0.05e-3).collect();
        let n = open.len();
        let mut events = Vec::new();
        for i in 1..n {
            if open[i] != open[i - 1] {
                events.push(format!(
                    "{} {:.1}°",
                    if open[i] { "opens" } else { "closes" },
                    drive0[i].to_degrees()
                ));
            }
        }
        let peak = (0..n)
            .max_by(|&i, &j| lift[i].total_cmp(&lift[j]))
            .unwrap_or(0);
        let frac = open.iter().filter(|x| **x).count() as f64 / n.max(1) as f64;
        let name = &b.asm.mates[mi].b.instance;
        l.push(format!(
            "{name}: lift {:.2} mm, peak {:.1}°, open {:.0} %, {}",
            mx * 1e3,
            drive0[peak].to_degrees(),
            frac * 100.0,
            events.join(", ")
        ));
    }
    if l.is_empty() {
        l.push("no cam followers".into());
    }
    l
}

// ---------------------------------------------------------------------------------------
// Drive torque by power balance
// ---------------------------------------------------------------------------------------

/// Mass, centre of mass (local) and inertia about it (local) of a closed mesh at density ρ,
/// by signed tetrahedra (overlapping shells count twice).
pub fn mass_of(mesh: &crate::types::TriMeshData, rho: f64) -> (f64, V3, [[f64; 3]; 3]) {
    let (mut m, mut c) = (0.0, V3::ZERO);
    let mut s = [[0.0f64; 3]; 3]; // ∫ x_i x_j dV
    for t in &mesh.tris {
        let (a, b2, d) = (
            mesh.verts[t[0] as usize],
            mesh.verts[t[1] as usize],
            mesh.verts[t[2] as usize],
        );
        let v = a.dot(b2.cross(d)) / 6.0;
        m += v;
        c += (a + b2 + d) * (v / 4.0);
        let p = [a, b2, d];
        for (i, row) in s.iter_mut().enumerate() {
            for (j, sij) in row.iter_mut().enumerate() {
                let mut acc = 0.0;
                for (u, pu) in p.iter().enumerate() {
                    for (w, pw) in p.iter().enumerate() {
                        let k = if u == w { 2.0 } else { 1.0 };
                        acc += k * pu.to_array()[i] * pw.to_array()[j];
                    }
                }
                *sij += v * acc / 20.0;
            }
        }
    }
    if m.abs() < 1e-300 {
        return (0.0, V3::ZERO, [[0.0; 3]; 3]);
    }
    let com = c / m;
    let cc = com.to_array();
    let mut inertia = [[0.0; 3]; 3];
    let tr = s[0][0] + s[1][1] + s[2][2];
    for i in 0..3 {
        for j in 0..3 {
            let about_origin = if i == j { tr - s[i][j] } else { -s[i][j] };
            let shift = if i == j {
                m * (cc[0] * cc[0] + cc[1] * cc[1] + cc[2] * cc[2] - cc[i] * cc[i])
            } else {
                -m * cc[i] * cc[j]
            };
            inertia[i][j] = rho * (about_origin - shift);
        }
    }
    (m * rho, com, inertia)
}

/// Drive torque (N·m, or force in N for a sliding drive) needed to run the first drive at
/// its constant rate (or at `rpm`), from τ·ω = d/dt(kinetic + potential energy), central
/// differences over the solved frames. Returns the per-frame values and the speed used.
pub fn drive_torque(b: &Built, rpm: Option<f64>) -> Result<(Vec<f64>, String), String> {
    let d = b.asm.drives.first().ok_or("no drive")?;
    let super::Motion::Constant { per_frame, .. } = d.motion else {
        return Err("torque needs a constant-rate drive".into());
    };
    if per_frame == 0.0 {
        return Err("the drive does not move".into());
    }
    let fps = if b.asm.fps > 0.0 { b.asm.fps } else { 24.0 };
    let mut rate = per_frame * fps; // rad/s or m/s
    if let Some(r) = rpm {
        rate = r * TAU / 60.0 * per_frame.signum();
    }
    let dt = per_frame / rate; // seconds per frame at that rate
    let props: Vec<(f64, V3, [[f64; 3]; 3])> = b
        .asm
        .instances
        .iter()
        .map(|i| {
            let p = &b.asm.parts[i.part];
            let rho = crate::world::materials::find(&p.material).map_or(7850.0, |m| m.density);
            mass_of(&p.mesh, rho)
        })
        .collect();
    let masses: Vec<(f64, V3, [[f64; 3]; 3])> = props;
    Ok((
        torque_from(&b.solved.poses, &masses, dt, rate),
        format!("{:.0} rpm", rate.abs() * 60.0 / TAU),
    ))
}

/// τ(f) = (dE/dt)/rate with E = Σ ½ m v² + ½ ωᵀ I ω + m g z, velocities by central
/// differences of the poses (frames `dt` seconds apart).
pub fn torque_from(
    poses: &[Vec<Pose>],
    masses: &[(f64, V3, [[f64; 3]; 3])],
    dt: f64,
    rate: f64,
) -> Vec<f64> {
    let g = 9.81;
    let nf = poses.len();
    let energy = |fi: usize| -> f64 {
        let (a, c) = (fi.saturating_sub(1), (fi + 1).min(nf - 1));
        let h = (c - a) as f64 * dt;
        let mut e = 0.0;
        for (i, (m, com, inertia)) in masses.iter().enumerate() {
            if *m == 0.0 {
                continue;
            }
            let pa = poses[a][i].transform_point(*com);
            let pc = poses[c][i].transform_point(*com);
            let v = (pc - pa) / h;
            let dq = poses[c][i].rotation * poses[a][i].rotation.inverse();
            let (axis, ang) = dq.to_axis_angle();
            let w_world = axis * (ang / h);
            let r = poses[fi][i].rotation;
            let w = r.inverse() * w_world;
            let iw = V3::new(
                inertia[0][0] * w.x + inertia[0][1] * w.y + inertia[0][2] * w.z,
                inertia[1][0] * w.x + inertia[1][1] * w.y + inertia[1][2] * w.z,
                inertia[2][0] * w.x + inertia[2][1] * w.y + inertia[2][2] * w.z,
            );
            let z = poses[fi][i].transform_point(*com).z;
            e += 0.5 * m * v.length_squared() + 0.5 * w.dot(iw) + m * g * z;
        }
        e
    };
    let es: Vec<f64> = (0..nf).map(energy).collect();
    (0..nf)
        .map(|fi| {
            let (a, c) = (fi.saturating_sub(1), (fi + 1).min(nf - 1));
            let de = (es[c] - es[a]) / ((c - a).max(1) as f64 * dt);
            de / rate
        })
        .collect()
}
