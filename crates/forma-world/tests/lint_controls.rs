//! Positive controls: recorded human motion (CMU) through the imported lint profile.
//!
//! Needs the exported study clips (`FORMA_LINT_CONTROLS`, see `lint_controls_common`); skips
//! with a message when they are absent. Run in release: the 120 fps set is ~25k frames.

mod lint_controls_common;

use std::collections::BTreeMap;

use forma_world::lint::{lint_clip, LintOptions, SourceMode};
use forma_world::skeleton::ContactKind;
use forma_world::types::{Report, Severity};
use lint_controls_common::*;

const FAMILIES: [&str; 11] = [
    "M1", "M2", "M3", "M4", "M5", "M6", "M7", "M8", "M9", "M11", "M14",
];

fn fam_of(code: &str) -> &str {
    code.split('_').next().unwrap_or("")
}

/// Worst severity and the most extreme value of the family's primary code.
fn family_value(r: &Report, fam: &str) -> Option<(Severity, f64)> {
    let sev = r
        .findings
        .iter()
        .filter(|f| {
            fam_of(&f.code) == fam
                && !f.code.ends_with("_UNJUDGED")
                && !f.message.starts_with("advisory")
        })
        .map(|f| f.severity)
        .max()?;
    let (code, min) = match fam {
        "M1" => ("M1_DRIFT", false),
        "M2" => ("M2_PENETRATION", false),
        "M3" => ("M3_FLOAT", false),
        "M4" => ("M4_BALLISTIC", false),
        "M5" => ("M5_ZMP", true),
        "M6" => ("M6_FRICTION", false),
        "M7" => ("M7_FORCE", false),
        "M8" => ("M8_GRF", false),
        "M9" => ("M9_JOINT", false),
        "M11" => ("M11_POP", false),
        _ => ("M14_HEIGHT", false),
    };
    let vals = r
        .findings
        .iter()
        .filter(|f| f.code == code)
        .map(|f| f.value);
    let v = if min {
        vals.fold(f64::NAN, f64::min)
    } else {
        vals.fold(f64::NAN, f64::max)
    };
    Some((sev, v))
}

fn sev_char(s: Severity) -> char {
    match s {
        Severity::Pass => 'P',
        Severity::Warn => 'W',
        Severity::Fail => 'F',
    }
}

/// Lint every clip at `fps` and print the per-clip table and pass shares per family.
fn survey(fps: u32) {
    let Some(dir) = controls_dir("positive_controls") else {
        return;
    };
    let clips = load_all(&dir, fps, layout_from_env());
    let opts = LintOptions {
        source: SourceMode::Imported,
        ..Default::default()
    };
    let mut pass: BTreeMap<&str, (usize, usize)> = BTreeMap::new();
    let mut rows = Vec::new();
    println!(
        "clip     kind  {}",
        FAMILIES.map(|f| format!("{f:>10}")).join("")
    );
    for l in &clips {
        let r = lint_clip(&l.world, &l.ch, &l.clip, &opts);
        let mut line = format!("{:<8} {:<5} ", l.name, l.kind);
        let mut row = serde_json::Map::new();
        for fam in FAMILIES {
            let cell = family_value(&r, fam);
            match cell {
                Some((s, v)) => {
                    line.push_str(&format!("{:>9.2}{}", v, sev_char(s)));
                    let e = pass.entry(fam).or_insert((0, 0));
                    e.1 += 1;
                    if s == Severity::Pass {
                        e.0 += 1;
                    }
                    row.insert(fam.to_string(), serde_json::json!([format!("{s:?}"), v]));
                }
                None => line.push_str(&format!("{:>10}", "-")),
            }
        }
        println!("{line}");
        if std::env::var_os("FORMA_LINT_CONTROLS_VERBOSE").is_some() {
            for f in r.findings.iter().filter(|f| f.severity != Severity::Pass) {
                println!(
                    "    {:?} {} [{}] {:?} {:.3}{} lim {:.3} {}",
                    f.severity, f.code, f.subject, f.frames, f.value, f.unit, f.limit, f.message
                );
            }
        }
        rows.push(serde_json::json!({"clip": l.name, "kind": l.kind, "fams": row}));
    }
    let shares: Vec<String> = FAMILIES
        .iter()
        .map(|f| {
            let (p, n) = pass.get(f).copied().unwrap_or((0, 0));
            format!("{f} {p}/{n}")
        })
        .collect();
    println!("PASS @{fps}: {}", shares.join("  "));
    if let Some(out) = std::env::var_os("FORMA_LINT_CONTROLS_OUT") {
        let p = std::path::Path::new(&out).join(format!("survey_{fps}.json"));
        let _ = std::fs::write(&p, serde_json::Value::Array(rows).to_string());
    }
}

#[test]
fn positive_controls_survey_24() {
    survey(24);
}

#[test]
fn positive_controls_survey_120() {
    survey(120);
}

/// Per-frame contact timeline of one clip (`FORMA_LINT_CONTROLS_CLIP=16_15_B_24`): for each
/// foot, loaded or not, lowest point height (mm) and the slowest touching point (m/s).
#[test]
fn contact_timeline() {
    let Some(dir) = controls_dir("contact_timeline") else {
        return;
    };
    let Ok(name) = std::env::var("FORMA_LINT_CONTROLS_CLIP") else {
        eprintln!("SKIP contact_timeline: set FORMA_LINT_CONTROLS_CLIP=<id>_B_<fps>");
        return;
    };
    let id = name.split("_B_").next().unwrap_or("");
    let kind = CLIPS.iter().find(|c| c.0 == id).map_or("?", |c| c.1);
    let l = load(
        &dir.join(format!("{name}_fallback.json")),
        id,
        kind,
        layout_from_env(),
    )
    .expect("load");
    let opts = LintOptions {
        source: SourceMode::Imported,
        ..Default::default()
    };
    let (tr, c, dy) = forma_world::lint::analyse(&l.world, &l.ch, &l.clip, &opts).expect("analyse");
    let scene = forma_world::lint::scene::Scene::statics(&l.world);
    let sk = &l.ch.skeleton;
    let np = sk.contacts.len();
    if let Ok(r) = std::env::var("FORMA_LINT_CONTROLS_SAMPLES") {
        let (a, b) = r.split_once("..").unwrap_or(("0", "0"));
        let (a, b): (usize, usize) = (a.parse().unwrap_or(0), b.parse().unwrap_or(0));
        println!("path {:?} k {} rate {}", tr.path, tr.k, tr.rate);
        let mid = (a + b) / 2;
        let mut contrib: Vec<(f64, String, f64)> = Vec::new();
        for (j, jt) in sk.joints.iter().enumerate() {
            if jt.mass <= 0.0 {
                continue;
            }
            let mut x: Vec<forma_world::math::V3> = tr
                .poses
                .iter()
                .map(|p| p[j].transform_point(jt.com_local))
                .collect();
            forma_world::lint::kin::lowpass_zero_lag(&mut x, tr.rate, 6.0);
            let acc = (x[mid + 1] - x[mid] * 2.0 + x[mid - 1]) / (tr.dt * tr.dt);
            contrib.push((jt.mass * acc.y, jt.name.clone(), jt.mass));
        }
        contrib.sort_by(|a, b| b.0.abs().total_cmp(&a.0.abs()));
        for c in contrib.iter().take(8) {
            println!("  m*a_y {:8.2}  {} (m {:.1})", c.0, c.1, c.2);
        }
        for s in a..b.min(tr.len()) {
            println!(
                "s{s} com {:?} acc {:?} ldot {:?}",
                tr.com[s], tr.com_acc[s], tr.ang_mom_rate[s]
            );
        }
    }
    for f in 0..l.clip.frames.len() {
        let s = tr.sample(f);
        let d = dy.samples[s].as_ref();
        let mut line = format!(
            "f{f:4} com {:6.3} {:6.3} {:.3} acc {:6.2} {:6.2} {:6.2} zmp {:6.1} |",
            tr.com[s].x,
            tr.com[s].y,
            tr.com[s].z,
            tr.com_acc[s].x,
            tr.com_acc[s].y,
            tr.com_acc[s].z,
            d.and_then(|d| d.zmp_margin).map_or(f64::NAN, |m| m * 100.0)
        );
        for p in 0..np {
            let pos = tr.contact_pos[s][p];
            let h = scene.query(pos).map_or(f64::NAN, |h| h.sdf);
            let v = tr.contact_vel[s][p];
            let sup = c.support_at(f).iter().any(|x| x.0 == p);
            let pl = c.at_frame(f, p).is_some();
            line.push_str(&format!(
                " {}{}{:5.1}/{:4.2}@{:6.3},{:6.3}",
                if sup { '#' } else { '.' },
                if pl { '*' } else { ' ' },
                h * 1000.0,
                (v - forma_world::math::V3::Z * v.z).length(),
                pos.x,
                pos.y
            ));
            if p + 1 < np
                && l.ch.skeleton.contacts[p + 1].kind == ContactKind::Heel
                && l.ch.skeleton.contacts[p].kind != ContactKind::Heel
            {
                line.push_str(" |");
            }
        }
        println!("{line}");
    }
}

/// Per-frame foot heights and in-band speeds of every clip, as CSV for offline analysis
/// (`FORMA_LINT_CONTROLS_OUT/feet_<fps>.csv`; only with `FORMA_LINT_CONTROLS_STATS=1`).
#[test]
fn contact_stats() {
    let Some(dir) = controls_dir("contact_stats") else {
        return;
    };
    let (Some(out), Some(_)) = (
        std::env::var_os("FORMA_LINT_CONTROLS_OUT"),
        std::env::var_os("FORMA_LINT_CONTROLS_STATS"),
    ) else {
        eprintln!("SKIP contact_stats: set FORMA_LINT_CONTROLS_OUT and FORMA_LINT_CONTROLS_STATS");
        return;
    };
    let opts = LintOptions {
        source: SourceMode::Imported,
        ..Default::default()
    };
    for fps in [24, 120] {
        let mut csv =
            String::from("clip,kind,frame,foot,minh,vmin_band,vmin_all,loaded,com_az,fn_bw\n");
        for l in load_all(&dir, fps, layout_from_env()) {
            let (tr, c) =
                forma_world::lint::label_contacts(&l.world, &l.ch, &l.clip, &opts).expect("labels");
            let scene = forma_world::lint::scene::Scene::statics(&l.world);
            let sk = &l.ch.skeleton;
            let feet = [
                sk.joint(forma_world::skeleton::Role::LeftFoot),
                sk.joint(forma_world::skeleton::Role::RightFoot),
            ];
            let g = l.world.rules.gravity;
            for f in 0..l.clip.frames.len() {
                let s = tr.sample(f);
                for (fi, fj) in feet.iter().enumerate() {
                    let pts: Vec<usize> = (0..sk.contacts.len())
                        .filter(|&p| {
                            let j = sk.contacts[p].joint;
                            Some(j) == *fj || sk.joints[j].parent == *fj
                        })
                        .collect();
                    let mut minh = f64::INFINITY;
                    let mut vb = f64::INFINITY;
                    let mut va = f64::INFINITY;
                    for &p in &pts {
                        let pos = tr.contact_pos[s][p];
                        let h = scene.query(pos).map_or(f64::INFINITY, |h| h.sdf);
                        let v = tr.contact_vel[s][p];
                        let vt = (v - forma_world::math::V3::Z * v.z).length();
                        minh = minh.min(h);
                        va = va.min(vt);
                        if h <= 0.02 {
                            vb = vb.min(vt);
                        }
                    }
                    let loaded = c.support_at(f).iter().any(|x| pts.contains(&x.0));
                    let az = tr.com_acc[s].z;
                    let fnbw = (tr.com_acc[s] - g).z / g.length();
                    csv.push_str(&format!(
                        "{},{},{f},{fi},{minh:.4},{vb:.4},{va:.4},{},{az:.3},{fnbw:.3}\n",
                        l.name,
                        l.kind,
                        u8::from(loaded)
                    ));
                }
            }
        }
        let p = std::path::Path::new(&out).join(format!("feet_{fps}.csv"));
        std::fs::write(&p, csv).expect("write csv");
    }
}

/// Per-sample centroidal dynamics of every clip, as CSV (`FORMA_LINT_CONTROLS_OUT/dyn_<fps>.csv`;
/// only with `FORMA_LINT_CONTROLS_STATS=1`).
#[test]
fn dynamics_stats() {
    let Some(dir) = controls_dir("dynamics_stats") else {
        return;
    };
    let (Some(out), Some(_)) = (
        std::env::var_os("FORMA_LINT_CONTROLS_OUT"),
        std::env::var_os("FORMA_LINT_CONTROLS_STATS"),
    ) else {
        eprintln!("SKIP dynamics_stats: set FORMA_LINT_CONTROLS_OUT and FORMA_LINT_CONTROLS_STATS");
        return;
    };
    let opts = LintOptions {
        source: SourceMode::Imported,
        ..Default::default()
    };
    for fps in [24, 120] {
        let mut csv = String::from(
            "clip,kind,s,t,t_end,npts,fn_bw,margin,mu_req,mu_ratio,res_f,res_m,multi\n",
        );
        for l in load_all(&dir, fps, layout_from_env()) {
            let (tr, _c, dy) =
                forma_world::lint::analyse(&l.world, &l.ch, &l.clip, &opts).expect("analyse");
            let n = tr.len();
            for d in dy.samples.iter().flatten() {
                let t = d.s as f64 * tr.dt;
                let te = (n - 1 - d.s) as f64 * tr.dt;
                csv.push_str(&format!(
                    "{},{},{},{t:.4},{te:.4},{},{:.4},{},{},{:.4},{:.4},{:.4},{}\n",
                    l.name,
                    l.kind,
                    d.s,
                    d.points.len(),
                    d.fn_bw,
                    d.zmp_margin.map_or(String::new(), |m| format!("{m:.4}")),
                    d.mu_req.map_or(String::new(), |m| format!("{m:.4}")),
                    d.mu_ratio,
                    d.res_force,
                    d.res_moment,
                    u8::from(d.multi_level)
                ));
            }
        }
        let p = std::path::Path::new(&out).join(format!("dyn_{fps}.csv"));
        std::fs::write(&p, csv).expect("write csv");
    }
}

/// Per-clip maxima of the M11 stencil residuals (equivalent velocity step per effector and
/// joint rotation residual), with and without support-change keys; only with
/// `FORMA_LINT_CONTROLS_STATS=1`.
#[test]
fn pop_stats() {
    let Some(dir) = controls_dir("pop_stats") else {
        return;
    };
    if std::env::var_os("FORMA_LINT_CONTROLS_STATS").is_none() {
        eprintln!("SKIP pop_stats: set FORMA_LINT_CONTROLS_STATS");
        return;
    }
    use forma_world::skeleton::Role;
    let opts = LintOptions {
        source: SourceMode::Imported,
        ..Default::default()
    };
    let w = [-1.0 / 6.0, 4.0 / 6.0, 4.0 / 6.0, -1.0 / 6.0];
    for fps in [24u32, 120] {
        for l in load_all(&dir, fps, layout_from_env()) {
            let (tr, c) =
                forma_world::lint::label_contacts(&l.world, &l.ch, &l.clip, &opts).expect("labels");
            let nf = l.clip.frames.len();
            let m = ((l.clip.fps / 30.0).round() as usize).max(1);
            let step = 3.0 * l.clip.fps / m as f64;
            // Keys within one stride of a support change of any limb.
            let mut change = vec![false; nf];
            for f in 1..nf {
                let a: Vec<usize> = c.support_at(f - 1).iter().map(|x| x.0).collect();
                let b: Vec<usize> = c.support_at(f).iter().map(|x| x.0).collect();
                if a != b {
                    change[f.saturating_sub(m + 1)..=(f + m).min(nf - 1)].fill(true);
                }
            }
            let mut line = format!("{fps} {:<7} {:<5}", l.name, l.kind);
            for (role, nm) in [
                (Role::Hips, "root"),
                (Role::LeftHand, "lhand"),
                (Role::LeftFoot, "lfoot"),
            ] {
                let Some(j) = l.ch.skeleton.joint(role) else {
                    continue;
                };
                let p: Vec<forma_world::math::V3> = (0..nf)
                    .map(|f| tr.poses[tr.sample(f)][j].translation)
                    .collect();
                let (mut all, mut quiet) = (0.0f64, 0.0f64);
                for f in 2 * m..nf.saturating_sub(2 * m) {
                    let mut pr = forma_world::math::V3::ZERO;
                    for (wi, o) in w.iter().zip([-2i64, -1, 1, 2]) {
                        pr += p[(f as i64 + o * m as i64) as usize] * *wi;
                    }
                    let r = (p[f] - pr).length() * step;
                    all = all.max(r);
                    if !change[f] {
                        quiet = quiet.max(r);
                    }
                }
                line.push_str(&format!(" {nm} {all:5.2}/{quiet:5.2}"));
            }
            println!("{line}");
        }
    }
}
