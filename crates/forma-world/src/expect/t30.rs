//! T30 "no-look": 30 spatial questions and 20 fix tasks over one generated world, with truth
//! computed independently from the plain JSON export (own box geometry and own ray casting;
//! the camera model is the shared `film::FilmCamera` contract), a scripted no-image reference
//! (queries only), and the image arm's inputs (six views rendered by Blender from the same
//! export, `bench/world/expect/t30/render_views.py`).

use std::collections::{BTreeMap, BTreeSet};

use serde_json::{json, Value};

use super::bench::add_workshop;
use super::session::ExpectSession;
use crate::film::FilmCamera;
use crate::graph::derive::Rules;
use crate::graph::gen::{generate, Truth};
use crate::graph::store::{Graph, Kind, Params};
use crate::graph::tokens::estimate;
use crate::math::V3;

/// A camera of the T30 world (also written to the package for the image arm).
#[derive(Clone, Debug)]
pub struct Cam {
    pub name: String,
    pub eye: V3,
    pub target: V3,
    pub lens_mm: f64,
}

/// The T30 world: planted apartments (the graph generator's 12 defects), the workshop with
/// three planted mechanism defects, and two cameras.
pub fn world() -> (Graph, Rules, Vec<Truth>, Vec<Cam>) {
    let w = generate("apartments", 600, 30, true).expect("theme");
    let mut g = w.graph;
    add_workshop(&mut g);
    // Planted mechanism defects (fix tasks 13-15).
    let mv = |g: &mut Graph, p: &str, d: V3| {
        let id = g.resolve(p).expect("planted path");
        g.params_mut(id).pose.translation += d;
        g.rehash(id);
    };
    mv(
        &mut g,
        "workshop/machine_4/wheel_1a",
        V3::new(0.0, 0.0, 0.004),
    );
    mv(
        &mut g,
        "workshop/machine_6/bolt_9",
        V3::new(0.025, 0.0, 0.0),
    );
    let can = g.resolve("workshop/machine_8/can").expect("can");
    g.params_mut(can).scale = 4.0;
    g.rehash(can);
    // Fix tasks 16-20.
    let rm = |g: &mut Graph, p: &str| {
        let id = g.resolve(p).expect("planted path");
        g.remove(id);
    };
    rm(&mut g, "building_1/floor_3/apt_4/kitchen/stool_2");
    mv(
        &mut g,
        "building_1/floor_1/apt_2/living/book_4",
        V3::new(0.0, 0.0, 0.4),
    );
    mv(
        &mut g,
        "building_1/floor_2/apt_1/bedroom/lamp_l",
        V3::new(0.0, 0.0, 1.8),
    );
    mv(
        &mut g,
        "building_1/floor_3/apt_1/living/chair_4",
        V3::new(-0.9, -1.15, 0.0),
    );
    rm(&mut g, "workshop/machine_10/bolt_3");
    // Cameras: a living room and the workshop.
    let sofa = g
        .resolve("building_1/floor_2/apt_3/living/sofa")
        .expect("sofa");
    let st = g.node(sofa).params.pose.translation;
    let cams = vec![
        Cam {
            name: "cam_living".into(),
            eye: st + V3::new(0.3, -4.3, 1.7),
            target: st + V3::new(0.0, -1.5, 0.3),
            lens_mm: 24.0,
        },
        Cam {
            name: "cam_workshop".into(),
            eye: V3::new(64.4, -5.0, 2.5),
            target: V3::new(64.4, 0.0, 0.4),
            lens_mm: 35.0,
        },
    ];
    let root = g.root;
    for c in &cams {
        let fc = FilmCamera::look_at(c.eye, c.target, [1920, 1080]);
        let mut p = Params {
            pose: fc.world_from_camera,
            ..Default::default()
        };
        p.text.insert("lens_mm".into(), format!("{}", c.lens_mm));
        g.add(root, &c.name, Kind::Camera, p).expect("camera");
    }
    (g, w.rules, w.truth, cams)
}

// ------------------------------------------------------------------------------------
// Independent geometry over the export
// ------------------------------------------------------------------------------------

#[derive(Clone, Debug)]
pub struct Bx {
    pub path: String,
    pub name: String,
    pub parent: String,
    pub lo: V3,
    pub hi: V3,
    pub dynamic: bool,
}

fn stem_of(n: &str) -> &str {
    let t = n.trim_end_matches(|c: char| c.is_ascii_digit());
    if t.len() == n.len() || t.is_empty() {
        n
    } else {
        t.trim_end_matches(['_', '.', '-'])
    }
}

/// Boxes of an axis-aligned export.
pub fn boxes(v: &Value) -> Vec<Bx> {
    let nodes = v["nodes"].as_array().cloned().unwrap_or_default();
    let a3 = |x: &Value| {
        let a = x.as_array().cloned().unwrap_or_default();
        V3::new(
            a.first().and_then(Value::as_f64).unwrap_or(0.0),
            a.get(1).and_then(Value::as_f64).unwrap_or(0.0),
            a.get(2).and_then(Value::as_f64).unwrap_or(0.0),
        )
    };
    let mut parts: BTreeMap<String, (V3, V3)> = BTreeMap::new();
    for n in &nodes {
        if n["box_min"].is_array() {
            parts.insert(
                n["path"].as_str().unwrap_or("").into(),
                (a3(&n["box_min"]), a3(&n["box_max"])),
            );
        }
    }
    let mut out = Vec::new();
    for n in &nodes {
        if n["library"].as_bool() == Some(true) || n["position"].is_null() {
            continue;
        }
        let path = n["path"].as_str().unwrap_or("").to_string();
        let key = n["part"].as_str().map_or(path.clone(), str::to_string);
        let Some(&(blo, bhi)) = parts.get(&key) else {
            continue;
        };
        let p = a3(&n["position"]);
        let s = n["scale"].as_f64().unwrap_or(1.0);
        out.push(Bx {
            name: path.rsplit('/').next().unwrap_or("").into(),
            parent: path.rsplit_once('/').map_or(String::new(), |x| x.0.into()),
            path,
            lo: p + blo * s,
            hi: p + bhi * s,
            dynamic: n["role"].as_str() == Some("dynamic"),
        });
    }
    out
}

fn gap(a: &Bx, b: &Bx) -> f64 {
    let d = V3::new(
        (a.lo.x - b.hi.x).max(b.lo.x - a.hi.x).max(0.0),
        (a.lo.y - b.hi.y).max(b.lo.y - a.hi.y).max(0.0),
        (a.lo.z - b.hi.z).max(b.lo.z - a.hi.z).max(0.0),
    );
    d.length()
}

fn ov(a: &Bx, b: &Bx, k: usize) -> f64 {
    a.hi[k].min(b.hi[k]) - a.lo[k].max(b.lo[k])
}

fn ray_box(o: V3, d: V3, lo: V3, hi: V3) -> Option<f64> {
    let (mut t0, mut t1) = (0.0f64, f64::INFINITY);
    for k in 0..3 {
        if d[k].abs() < 1e-15 {
            if o[k] < lo[k] || o[k] > hi[k] {
                return None;
            }
        } else {
            let (a, b) = ((lo[k] - o[k]) / d[k], (hi[k] - o[k]) / d[k]);
            t0 = t0.max(a.min(b));
            t1 = t1.min(a.max(b));
        }
    }
    (t0 <= t1 && t1 > 1e-9).then_some(t0)
}

/// Per-pixel nearest box index (own ray casting).
pub fn id_buffer(bs: &[Bx], c: &Cam, w: u32, h: u32) -> Vec<Option<usize>> {
    let mut fc = FilmCamera::look_at(c.eye, c.target, [w, h]);
    fc.lens_mm = c.lens_mm;
    let mut out = Vec::with_capacity((w * h) as usize);
    for y in 0..h {
        for x in 0..w {
            let (o, d) = fc.ray(f64::from(x) + 0.5, f64::from(y) + 0.5);
            let mut best: Option<(f64, usize)> = None;
            for (i, b) in bs.iter().enumerate() {
                if let Some(t) = ray_box(o, d, b.lo, b.hi) {
                    if best.is_none_or(|q| t < q.0) {
                        best = Some((t, i));
                    }
                }
            }
            out.push(best.map(|q| q.1));
        }
    }
    out
}

fn structural(b: &Bx) -> bool {
    matches!(
        stem_of(&b.name),
        "floor" | "slab" | "wall" | "door" | "base" | "side"
    ) || b.name.starts_with("wall")
        || b.name.starts_with("side")
}

// ------------------------------------------------------------------------------------
// Questions
// ------------------------------------------------------------------------------------

/// An answer.
#[derive(Clone, Debug, PartialEq)]
pub enum Ans {
    /// Value and tolerance (m or m³).
    Num(f64, f64),
    Set(BTreeSet<String>),
    Bool(bool),
    Name(String),
    /// A set graded with a band: every `required` member, nothing outside `allowed`.
    Band(BTreeSet<String>, BTreeSet<String>),
}

#[derive(Clone, Debug)]
pub struct Question {
    pub id: usize,
    pub kind: &'static str,
    pub text: String,
    /// The scripted reference's statements (ask tool).
    pub reference: Vec<String>,
    pub truth: Ans,
}

fn last(p: &str) -> String {
    p.rsplit('/').next().unwrap_or(p).to_string()
}

/// The 30 questions with independent truth.
pub fn questions(v: &Value, cams: &[Cam]) -> Vec<Question> {
    let bs = boxes(v);
    let get = |p: &str| {
        bs.iter()
            .find(|b| b.path == p)
            .cloned()
            .unwrap_or_else(|| panic!("no {p}"))
    };
    let apt = |k: usize| format!("building_1/floor_{}/apt_{}", 1 + k % 3, 1 + (k / 3) % 4);
    let mut q: Vec<Question> = Vec::new();
    let mut push = |kind: &'static str, text: String, reference: Vec<String>, truth: Ans| {
        let id = q.len() + 1;
        q.push(Question {
            id,
            kind,
            text,
            reference,
            truth,
        });
    };
    for k in 0..3 {
        let a = apt(k + 4);
        // 1 distance: a different pair in each apartment (one constant guess cannot fit)
        let (pa, pb) = [
            ("living/chair_1", "living/bookcase"),
            ("kitchen/stool_1", "kitchen/fridge"),
            ("bedroom/bed", "bedroom/wardrobe"),
        ][k];
        let (x, y) = (get(&format!("{a}/{pa}")), get(&format!("{a}/{pb}")));
        push(
            "distance",
            format!("In {a}, how far apart are {pa} and {pb} (closest surfaces, metres)?"),
            vec![format!("distance {} to {}", x.path, y.path)],
            Ans::Num(gap(&x, &y), 0.005),
        );
        // 2 on top of
        let base = [
            "building_1/floor_1/apt_2/living/wall_shelf".to_string(),
            format!("{a}/kitchen/counter"),
            "building_1/floor_2/apt_1/bedroom/nightstand_l".to_string(),
        ][k]
            .clone();
        let bx = get(&base);
        let on: BTreeSet<String> = bs
            .iter()
            .filter(|b| {
                b.path != bx.path
                    && (b.lo.z - bx.hi.z).abs() <= 0.005
                    && ov(b, &bx, 0) > 0.001
                    && ov(b, &bx, 1) > 0.001
            })
            .map(|b| last(&b.path))
            .collect();
        push(
            "on",
            format!("What rests directly on {base}?"),
            vec![format!("on {base} budget=400")],
            Ans::Set(on),
        );
        // 3 count by geometry (a name cannot tell it): things whose top is more than 1 m
        // above the room's floor (the lowest base in the room)
        let room = ["living", "kitchen", "bedroom"][k];
        let rp = format!("{a}/{room}");
        let inr: Vec<&Bx> = bs.iter().filter(|b| b.parent == rp).collect();
        let fl = inr.iter().map(|b| b.lo.z).fold(f64::INFINITY, f64::min);
        let n = inr.iter().filter(|b| b.hi.z - fl > 1.0).count();
        push(
            "count",
            format!("How many things in the {room} of {a} reach more than 1 m above its floor?"),
            vec![format!("top 200 {rp}/* by top budget=2000")],
            Ans::Num(n as f64, 0.0),
        );
        // 4 supported
        let sub = [
            "building_1/floor_1/apt_2/living/book_4".to_string(),
            format!("{a}/kitchen/jar_2"),
            "building_1/floor_2/apt_1/bedroom/lamp_l".to_string(),
        ][k]
            .clone();
        let s = get(&sub);
        let sup = bs.iter().any(|b| {
            b.path != s.path
                && (b.hi.z - s.lo.z).abs() <= 0.005
                && ov(b, &s, 0) > 0.001
                && ov(b, &s, 1) > 0.001
        });
        push(
            "supported",
            format!("Is {sub} resting on something (true) or floating (false)?"),
            vec![format!("supported {sub}")],
            Ans::Bool(sup),
        );
        // 5 volume
        let vb = get(&[
            format!("{a}/bedroom/wardrobe"),
            format!("{a}/kitchen/fridge"),
            format!("{a}/living/sofa"),
        ][k]);
        let d = vb.hi - vb.lo;
        push(
            "volume",
            format!("What is the volume of {} in cubic metres?", vb.path),
            vec![format!("volume {}", vb.path)],
            Ans::Num(d.x * d.y * d.z, 1e-6),
        );
        // 6 between (band: grading tolerant, see grade)
        let (pa, pb) = [
            (format!("{a}/living/sofa"), format!("{a}/living/bookcase")),
            (
                format!("{a}/kitchen/fridge"),
                format!("{a}/kitchen/counter"),
            ),
            (format!("{a}/bedroom/bed"), format!("{a}/bedroom/wardrobe")),
        ][k]
            .clone();
        let (ba, bb) = (get(&pa), get(&pb));
        let required = between_truth(&bs, &ba, &bb, 0.01);
        let allowed = between_truth(&bs, &ba, &bb, -0.01);
        push(
            "between",
            format!("Which things lie between {pa} and {pb}?"),
            vec![format!("between {pa} and {pb} budget=600")],
            Ans::Band(required, allowed),
        );
        // 7 near (a different subject per apartment)
        let c = get(&format!(
            "{a}/{}",
            ["living/table", "kitchen/fridge", "bedroom/bed"][k]
        ));
        let near: BTreeSet<String> = bs
            .iter()
            .filter(|b| b.path != c.path && gap(b, &c) <= 0.5)
            .map(|b| b.path.clone())
            .collect();
        push(
            "near",
            format!("Which things are within 0.5 m of {}?", c.path),
            vec![format!("touching {} tol=0.5m budget=600", c.path)],
            Ans::Set(near.iter().map(|p| last(p)).collect()),
        );
        // 8 fits through
        let (fa, door) = [
            (format!("{a}/living/sofa"), format!("{a}/living/door")),
            (format!("{a}/bedroom/wardrobe"), format!("{a}/bedroom/door")),
            (format!("{a}/kitchen/fridge"), format!("{a}/kitchen/door")),
        ][k]
            .clone();
        // Upright: turned only about the vertical, so its height must pass under the lintel
        // and its narrower side through the width (tilting would let almost anything pass).
        let (x, dd) = (get(&fa), get(&door));
        let fits = (x.hi.x - x.lo.x).min(x.hi.y - x.lo.y)
            <= (dd.hi.x - dd.lo.x).max(dd.hi.y - dd.lo.y)
            && x.hi.z - x.lo.z <= dd.hi.z - dd.lo.z;
        push(
            "fits",
            format!("Can {fa} be carried upright (not tilted) through {door}?"),
            vec![format!("size {fa}"), format!("size {door}")],
            Ans::Bool(fits),
        );
    }
    // 9-10 cameras (3 questions each family over the two cameras).
    let w = 160;
    let h = 90;
    for (k, c) in cams.iter().cycle().take(3).enumerate() {
        let ids = id_buffer(&bs, c, w, h);
        let mut cnt: BTreeMap<usize, usize> = BTreeMap::new();
        for i in ids.iter().flatten() {
            *cnt.entry(*i).or_insert(0) += 1;
        }
        let top = cnt
            .iter()
            .filter(|(i, _)| !structural(&bs[**i]))
            .max_by(|a, b| a.1.cmp(b.1).then(b.0.cmp(a.0)))
            .map(|(i, _)| last(&bs[*i].path))
            .unwrap_or_default();
        // The largest-share question once per camera.
        if k < cams.len() {
            push("sees", format!("Which object (not a floor, wall, door or machine frame) takes the largest share of camera {}'s view?", c.name), vec![format!("sees {} budget=400", c.name)], Ans::Name(top));
        }
        // Visibility of chosen subjects (different ones on each pass: no question twice).
        let subjects: &[&str] = [
            &["building_1/floor_2/apt_3/living/table"][..],
            &["workshop/machine_2/can"][..],
            &[
                "building_1/floor_2/apt_3/living/sofa",
                "building_1/floor_2/apt_3/living/bookcase",
            ][..],
        ][k];
        for subj in subjects {
            let si = bs.iter().position(|b| b.path == *subj).expect("subject");
            let alone: Vec<Option<usize>> = id_buffer(std::slice::from_ref(&bs[si]), c, w, h);
            let a_px = alone.iter().filter(|x| x.is_some()).count();
            let v_px = ids
                .iter()
                .zip(&alone)
                .filter(|(f, a)| a.is_some() && **f == Some(si))
                .count();
            let vis = a_px > 0 && v_px * 2 >= a_px;
            push(
                "visible",
                format!(
                    "Is at least half of {subj} visible from camera {} (true/false)?",
                    c.name
                ),
                vec![format!("visible {subj} in {}", c.name)],
                Ans::Bool(vis),
            );
        }
    }
    q.truncate(30);
    q
}

/// Things with a sample inside the hull of a ∪ b (axis-aligned boxes: the hull is the union
/// over t of (1-t)A + tB), sampling each thing shrunk by `inset` (negative: grown).
fn between_truth(bs: &[Bx], a: &Bx, b: &Bx, inset: f64) -> BTreeSet<String> {
    let in_hull = |p: V3| {
        let (mut t0, mut t1) = (0.0f64, 1.0f64);
        for k in 0..3 {
            for (base, slope, ge) in [
                (a.lo[k], b.lo[k] - a.lo[k], false),
                (a.hi[k], b.hi[k] - a.hi[k], true),
            ] {
                let rhs = p[k] - base;
                let (s, r) = if ge { (-slope, -rhs) } else { (slope, rhs) };
                if s.abs() < 1e-15 {
                    if r < 0.0 {
                        return false;
                    }
                } else if s > 0.0 {
                    t1 = t1.min(r / s);
                } else {
                    t0 = t0.max(r / s);
                }
            }
        }
        t0 <= t1
    };
    let (lo, hi) = (a.lo.min(b.lo), a.hi.max(b.hi));
    bs.iter()
        .filter(|c| c.path != a.path && c.path != b.path)
        .filter(|c| (0..3).all(|k| c.hi[k] + 0.02 > lo[k] && c.lo[k] - 0.02 < hi[k]))
        .filter(|c| {
            let n = 7;
            let m = V3::splat(inset);
            let (clo, chi) = (c.lo + m, c.hi - m);
            if (0..3).any(|k| clo[k] > chi[k]) {
                return false;
            }
            (0..n * n * n).any(|i| {
                let f = |j: usize| j as f64 / (n - 1) as f64;
                let p = clo
                    + (chi - clo) * 0.0
                    + V3::new(
                        (chi.x - clo.x) * f(i % n),
                        (chi.y - clo.y) * f((i / n) % n),
                        (chi.z - clo.z) * f(i / (n * n)),
                    );
                in_hull(p)
            })
        })
        .map(|c| last(&c.path))
        .collect()
}

/// Extracts the reference's answer from the replies.
pub fn parse_answer(q: &Question, replies: &[String]) -> Option<Ans> {
    let r = replies.join("\n");
    let names_in = |s: &str| -> BTreeSet<String> {
        s.split([',', ' ', '\n', ':', '('])
            .map(str::trim)
            .filter(|w| {
                w.contains('/') || w.contains('_') || w.chars().all(|c| c.is_ascii_alphabetic())
            })
            .map(last)
            .filter(|w| !w.is_empty())
            .collect()
    };
    match q.kind {
        "distance" => {
            let t = r
                .split("gap ")
                .nth(1)
                .or_else(|| r.split("overlap ").nth(1))?;
            let mut w = t.split_whitespace();
            let v: f64 = w.next()?.parse().ok()?;
            let unit = w.next()?;
            Some(Ans::Num(if unit == "mm" { v / 1000.0 } else { v }, 0.0))
        }
        "on" => {
            if r.contains("nothing rests") {
                return Some(Ans::Set(BTreeSet::new()));
            }
            let t = r.split(": ").nth(1)?.rsplit_once(" (")?.0;
            Some(Ans::Set(t.split(", ").map(|x| last(x.trim())).collect()))
        }
        "count" => {
            // `top K SEL by top`: one line per thing, its top above the floor last.
            let n = r
                .lines()
                .skip(2)
                .filter_map(|l| l.split_whitespace().last()?.parse::<f64>().ok())
                .filter(|&x| x > 1.0)
                .count();
            Some(Ans::Num(n as f64, 0.0))
        }
        "supported" => Some(Ans::Bool(!r.contains("rests on nothing"))),
        "volume" => {
            let t = r.split(": ").nth(1)?;
            Some(Ans::Num(t.split_whitespace().next()?.parse().ok()?, 0.0))
        }
        "between" | "near" => {
            let body: Vec<&str> = r.lines().skip(2).collect();
            let mut s = BTreeSet::new();
            for l in body {
                if let Some(w) = l.split_whitespace().next() {
                    if !w.starts_with("...") {
                        s.insert(last(w));
                    }
                }
            }
            let _ = names_in;
            Some(Ans::Set(s))
        }
        "fits" => {
            let dims: Vec<Vec<f64>> = replies
                .iter()
                .filter_map(|x| {
                    let t = x.split("own frame ").nth(1)?;
                    let d = t.split_whitespace().next()?;
                    Some(d.split('x').filter_map(|v| v.parse().ok()).collect())
                })
                .collect();
            if dims.len() < 2 || dims[0].len() < 3 || dims[1].len() < 3 {
                return None;
            }
            // Own frames: x, y across, z up.
            let (a, d) = (&dims[0], &dims[1]);
            Some(Ans::Bool(a[0].min(a[1]) <= d[0].max(d[1]) && a[2] <= d[2]))
        }
        "sees" => {
            for l in r.lines().skip(2) {
                let w = l.split_whitespace().next()?;
                let n = last(w);
                let st = stem_of(&n);
                if !(matches!(st, "floor" | "slab" | "door" | "base")
                    || n.starts_with("wall")
                    || n.starts_with("side"))
                {
                    return Some(Ans::Name(n));
                }
            }
            None
        }
        "visible" => {
            let t = r.split("visible ").nth(1)?;
            let p: f64 = t.split('%').next()?.parse().ok()?;
            Some(Ans::Bool(p >= 50.0))
        }
        _ => None,
    }
}

/// Grades an answer against the truth. Numbers: within the truth's tolerance or 1 mm;
/// `between`: every truth member found and nothing else that is clearly outside.
pub fn grade(q: &Question, a: &Ans) -> bool {
    match (&q.truth, a) {
        (Ans::Num(t, tol), Ans::Num(x, _)) => {
            (t - x).abs() <= tol.max(1e-3) + 1e-12 || (*t != 0.0 && ((t - x) / t).abs() < 1e-3)
        }
        (Ans::Set(t), Ans::Set(x)) => t == x,
        (Ans::Bool(t), Ans::Bool(x)) => t == x,
        (Ans::Name(t), Ans::Name(x)) => t == x,
        (Ans::Band(req, allow), Ans::Set(x)) => req.is_subset(x) && x.is_subset(allow),
        _ => false,
    }
}

/// One reference result.
#[derive(Clone, Debug)]
pub struct QResult {
    pub id: usize,
    pub kind: &'static str,
    pub correct: bool,
    pub calls: usize,
    pub tokens_in: usize,
    pub tokens_out: usize,
    pub answer: Option<Ans>,
}

/// The scripted no-image reference on every question.
pub fn reference(s: &mut ExpectSession, qs: &[Question]) -> Vec<QResult> {
    qs.iter()
        .map(|q| {
            let mut replies = Vec::new();
            let (mut ti, mut to) = (0, 0);
            for st in &q.reference {
                let r = s.call("ask", st);
                ti += estimate(st) + 2;
                to += r.tokens;
                replies.push(r.text);
            }
            let a = parse_answer(q, &replies);
            QResult {
                id: q.id,
                kind: q.kind,
                correct: a.as_ref().is_some_and(|a| grade(q, a)),
                calls: q.reference.len(),
                tokens_in: ti,
                tokens_out: to,
                answer: a,
            }
        })
        .collect()
}

/// A fix task: a plain brief (no path), the subject, and the check that grades it.
#[derive(Clone, Debug)]
pub struct FixTask {
    pub id: usize,
    pub brief: String,
    pub subject: String,
    /// `CODE` of the graph generator's defect, or one of: wheel, bolts, lid, stools, book,
    /// lamp, door, bolt_missing.
    pub check: String,
    /// The scripted reference's statements (before applying printed repairs).
    pub reference: Vec<(String, String)>,
}

/// The 20 fix tasks.
pub fn fix_tasks(truth: &[Truth]) -> Vec<FixTask> {
    let mut v: Vec<FixTask> = truth
        .iter()
        .enumerate()
        .map(|(k, t)| FixTask {
            id: k + 1,
            brief: t.brief.clone(),
            subject: t.subject.clone(),
            check: t.code.to_string(),
            reference: vec![("ask".into(), format!("find all where finding={}", t.code))],
        })
        .collect();
    let mine: [(&str, &str, &str, &str); 8] = [
        ("A wheel of one machine sits off its axle. Put it back on the axle line.", "workshop/machine_4/wheel_1a", "wheel", "expect workshop/machine_4/axle_1 coaxial workshop/machine_4/wheel_1a"),
        ("One machine's row of bolts is unevenly spaced. Make the spacing even again.", "workshop/machine_6/bolt_9", "bolts", "expect workshop/machine_6/bolt_* spaced 80mm"),
        ("Something stops one machine's lid from opening fully. Clear the lid's swing.", "workshop/machine_8/lid", "lid", "expect workshop/machine_8/lid clear over swing workshop/machine_8/lid axis=y open=100deg"),
        ("One kitchen is missing a stool (each kitchen has three). Add it back.", "building_1/floor_3/apt_4/kitchen", "stools", "expect building_1/floor_3/apt_4/kitchen has 3 stools"),
        ("A book has left its living-room wall shelf. Put it back on the shelf.", "building_1/floor_1/apt_2/living/book_4", "book", "expect building_1/floor_1/apt_2/living/book_* on building_1/floor_1/apt_2/living/wall_shelf"),
        ("A bedside lamp is out of reach. Bring it back within reach of its floor.", "building_1/floor_2/apt_1/bedroom/lamp_l", "lamp", "expect building_1/floor_2/apt_1/bedroom/lamp_l top <= 2.1m"),
        ("A chair stands where a living-room door opens. Clear the doorway.", "building_1/floor_3/apt_1/living/door", "door", "expect building_1/floor_3/apt_1/living/door doorway clear"),
        ("One machine is missing a bolt from its row of twelve. Put it back in its place.", "workshop/machine_10", "bolt_missing", "expect workshop/machine_10 has 12 bolts"),
    ];
    for (b, s, c, r) in mine {
        v.push(FixTask {
            id: v.len() + 1,
            brief: b.into(),
            subject: s.into(),
            check: c.into(),
            reference: vec![("world".into(), r.into())],
        });
    }
    v
}

/// Whether a fix task is done, from the export only.
pub fn fix_ok(v: &Value, t: &FixTask) -> bool {
    let checks = super::bench::check_export(v);
    let bs = boxes(v);
    let mentions = |k: usize| {
        checks
            .get(&k)
            .is_some_and(|x| x.iter().any(|m| m.contains(&t.subject)))
    };
    let get = |p: &str| bs.iter().find(|b| b.path == p);
    match t.check.as_str() {
        "FLOATING" => !mentions(2),
        "UNSUPPORTED" => match get(&t.subject) {
            // A static thing is held by something it touches (or the ground).
            Some(b) => {
                let ground = bs
                    .iter()
                    .filter(|o| !o.dynamic)
                    .map(|o| o.lo.z)
                    .fold(f64::INFINITY, f64::min);
                b.lo.z <= ground + 0.005
                    || bs.iter().any(|o| {
                        o.path != b.path
                            && gap(o, b) <= 0.005
                            && !(o.dynamic && o.lo.z >= b.hi.z - 0.005)
                    })
            }
            None => false,
        },
        "TOPPLE" => !mentions(3) && !mentions(2),
        "OVERLAP" | "DUPLICATE" => !mentions(4),
        "BLOCKED_DOOR" => !checks
            .get(&1)
            .is_some_and(|x| x.iter().any(|m| m.starts_with(&t.subject))),
        "MATERIAL" => {
            !mentions(6)
                && !checks.get(&6).is_some_and(|x| {
                    x.iter()
                        .any(|m| t.subject.starts_with(m.split(':').next().unwrap_or("-")))
                })
        }
        "SCALE" => match get(&t.subject) {
            Some(b) => {
                let peers: Vec<&Bx> = bs
                    .iter()
                    .filter(|o| {
                        o.parent == b.parent
                            && stem_of(&o.name) == stem_of(&b.name)
                            && o.path != b.path
                    })
                    .collect();
                let d = b.hi - b.lo;
                peers
                    .iter()
                    .any(|o| ((o.hi - o.lo) - d).abs().max_element() < 1e-6)
            }
            None => false,
        },
        "PATTERN_GAP" => {
            // Every kind in the container is as numerous as in most containers of its name
            // (the other units of the generator are untouched).
            let name = last(&t.subject);
            let count = |c: &str| {
                let mut m: BTreeMap<String, usize> = BTreeMap::new();
                for o in bs.iter().filter(|o| o.parent == c) {
                    *m.entry(stem_of(&o.name).to_string()).or_insert(0) += 1;
                }
                m
            };
            let peers: BTreeSet<String> = bs
                .iter()
                .filter(|o| last(&o.parent) == name)
                .map(|o| o.parent.clone())
                .collect();
            let mine = count(&t.subject);
            mine.iter().all(|(k, n)| {
                let mut votes: BTreeMap<usize, usize> = BTreeMap::new();
                for p in &peers {
                    *votes
                        .entry(count(p).get(k).copied().unwrap_or(0))
                        .or_insert(0) += 1;
                }
                votes
                    .into_iter()
                    .max_by(|a, b| a.1.cmp(&b.1))
                    .is_some_and(|(m, _)| m == *n)
            })
        }
        "OUTSIDE" => match get(&t.subject) {
            Some(b) => {
                let walls: Vec<&Bx> = bs
                    .iter()
                    .filter(|o| o.parent == b.parent && !o.dynamic)
                    .collect();
                let (lo, hi) = walls.iter().fold(
                    (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
                    |(l, h), o| (l.min(o.lo), h.max(o.hi)),
                );
                b.lo.x >= lo.x - 1e-6
                    && b.hi.x <= hi.x + 1e-6
                    && b.lo.y >= lo.y - 1e-6
                    && b.hi.y <= hi.y + 1e-6
            }
            None => false,
        },
        "UNREACHABLE" => match get(&t.subject) {
            Some(b) => {
                let floor = bs
                    .iter()
                    .filter(|o| {
                        (o.hi.x - o.lo.x) * (o.hi.y - o.lo.y) > 4.0
                            && o.hi.z - o.lo.z < 0.5
                            && o.hi.z <= b.lo.z + 1e-6
                            && ov(o, b, 0) > 0.0
                            && ov(o, b, 1) > 0.0
                    })
                    .map(|o| o.hi.z)
                    .fold(f64::NEG_INFINITY, f64::max);
                b.hi.z - floor <= v["rules"]["reach_m"].as_f64().unwrap_or(2.1) + 1e-9
            }
            None => false,
        },
        "ASYMMETRY" => match get(&t.subject) {
            Some(b) => {
                let n = &b.name;
                let mate = if n.ends_with("_r") {
                    format!("{}_l", n.trim_end_matches("_r"))
                } else {
                    format!("{}_r", n.trim_end_matches("_l"))
                };
                let room: Vec<&Bx> = bs
                    .iter()
                    .filter(|o| o.parent == b.parent && !o.dynamic)
                    .collect();
                let (lo, hi) = room.iter().fold(
                    (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY)),
                    |(l, h), o| (l.min(o.lo), h.max(o.hi)),
                );
                let cx = 0.5 * (lo.x + hi.x);
                match bs.iter().find(|o| o.parent == b.parent && o.name == mate) {
                    Some(m) => {
                        ((b.lo.x + b.hi.x) / 2.0 + (m.lo.x + m.hi.x) / 2.0 - 2.0 * cx).abs() <= 1e-3
                            && ((b.lo.y - m.lo.y).abs() <= 1e-3)
                    }
                    None => false,
                }
            }
            None => false,
        },
        "wheel" => !checks
            .get(&9)
            .is_some_and(|x| x.iter().any(|m| m.contains("machine_4/"))),
        "bolts" => !checks
            .get(&10)
            .is_some_and(|x| x.iter().any(|m| m.contains("machine_6/"))),
        "bolt_missing" => !checks
            .get(&10)
            .is_some_and(|x| x.iter().any(|m| m.contains("machine_10/"))),
        "lid" => !checks
            .get(&11)
            .is_some_and(|x| x.iter().any(|m| m.contains("machine_8/"))),
        "stools" => !checks
            .get(&7)
            .is_some_and(|x| x.iter().any(|m| m.contains(&t.subject))),
        "book" => !mentions(8),
        "lamp" => !mentions(5),
        "door" => !checks
            .get(&1)
            .is_some_and(|x| x.iter().any(|m| m.ends_with(&t.subject))),
        _ => false,
    }
}

/// The package files for real agents: questions (no truth), truth (separate), cameras.
pub fn package(qs: &[Question], cams: &[Cam]) -> (Value, Value) {
    let qj: Vec<Value> = qs
        .iter()
        .map(|q| json!({"id": q.id, "kind": q.kind, "question": q.text}))
        .collect();
    let tj: Vec<Value> = qs
        .iter()
        .map(|q| {
            let t = match &q.truth {
                Ans::Num(v, tol) => json!({"number": v, "tolerance": tol.max(1e-3)}),
                Ans::Set(s) => json!({"set": s}),
                Ans::Bool(b) => json!({"bool": b}),
                Ans::Name(n) => json!({"name": n}),
                Ans::Band(r, a) => json!({"set_at_least": r, "set_at_most": a}),
            };
            json!({"id": q.id, "truth": t})
        })
        .collect();
    let cj: Vec<Value> = cams
        .iter()
        .map(|c| json!({"name": c.name, "eye": [c.eye.x, c.eye.y, c.eye.z], "target": [c.target.x, c.target.y, c.target.z], "lens_mm": c.lens_mm, "sensor_mm": 36.0, "resolution": [1920, 1080]}))
        .collect();
    (
        json!({"questions": qj, "cameras": cj}),
        json!({"truth": tj}),
    )
}
