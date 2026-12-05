//! Actions, their text form, and how each compiles into segments.
//!
//! Text form: actions separated by `>`, e.g.
//! `walk(to=chair) > sit(on=chair) > stand() > reach(R, mug) > jump(to=(1.2, 0, 0))`.

use crate::math::{G_EARTH, V3};
use crate::rng::Rng;
use crate::skeleton::PhaseKind;
use crate::types::World;
use crate::{Result, WorldError};

use super::body::{Rig, LEFT, RIGHT};
use super::footsteps::{
    build_loco, feet_center, shuffle, walk_steps, LocoOut, LocoParams, StepPlan,
};
use super::frame::Stage;
use super::gait::{gait_for, Gait, GaitParams, Speed};
use super::nav::{body_index, body_points, seat_surface, top_surface, NavLimits, WalkGrid};
use super::prims::{
    build_jump, build_reach, build_rise, build_sit, plan_seat, reach_lean, seated_hold, JumpSeg,
    ReachSeg, RiseSeg, SitSeg,
};
use super::realize::{realize, rest_offset};
use super::seg::{mean_yaw, sole_yaw, wrap, Eval, Phases, RawSpan, State};

/// A point or a named body.
#[derive(Clone, Debug, PartialEq)]
pub enum Target {
    /// World-space point.
    Point(V3),
    /// A body by name: "near it" for walking, its centre for reaching/looking, its top for
    /// jumping onto.
    Body(String),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Hand {
    Left,
    Right,
}

/// One character action.
#[derive(Clone, Debug, PartialEq)]
pub enum Action {
    Walk {
        to: Target,
        speed: Speed,
    },
    /// Face a target, or turn by `angle` radians (positive = counter-clockwise about up).
    Turn {
        to: Option<Target>,
        angle: Option<f64>,
    },
    Stand,
    Wait {
        seconds: f64,
    },
    Sit {
        on: String,
    },
    Reach {
        hand: Hand,
        target: Target,
    },
    Jump {
        to: Target,
    },
    LookAt {
        target: Option<Target>,
    },
}

// ------------------------------------------------------------------------------- parser

fn split_top(s: &str, sep: char) -> Vec<String> {
    let mut out = Vec::new();
    let mut depth = 0i32;
    let mut cur = String::new();
    for ch in s.chars() {
        match ch {
            '(' => {
                depth += 1;
                cur.push(ch);
            }
            ')' => {
                depth -= 1;
                cur.push(ch);
            }
            c if c == sep && depth == 0 => {
                out.push(cur.trim().to_string());
                cur.clear();
            }
            c => cur.push(c),
        }
    }
    out.push(cur.trim().to_string());
    out
}

fn parse_num(s: &str) -> Option<f64> {
    let t = s.trim();
    let t = ["m/s", "deg", "s"]
        .iter()
        .find_map(|u| t.strip_suffix(u))
        .unwrap_or(t)
        .trim();
    t.parse::<f64>().ok().filter(|v| v.is_finite())
}

fn parse_target(v: &str) -> std::result::Result<Target, String> {
    let v = v.trim();
    let inner = |pre: &str| v.strip_prefix(pre).and_then(|r| r.strip_suffix(')'));
    if let Some(x) = inner("near(").or_else(|| inner("on(")) {
        return parse_target(x);
    }
    if let Some(x) = v.strip_prefix('(').and_then(|r| r.strip_suffix(')')) {
        let parts: Vec<&str> = x.split(',').collect();
        if parts.len() != 3 {
            return Err(format!("point '{v}' needs three numbers (x, y, z)"));
        }
        let mut c = [0.0; 3];
        for (i, p) in parts.iter().enumerate() {
            c[i] = p
                .trim()
                .parse::<f64>()
                .map_err(|_| format!("bad number '{}' in point '{v}'", p.trim()))?;
        }
        return Ok(Target::Point(V3::new(c[0], c[1], c[2])));
    }
    if v.is_empty() {
        return Err("empty target".into());
    }
    if !v
        .chars()
        .all(|c| c.is_alphanumeric() || "_.-:/ ".contains(c))
    {
        return Err(format!("bad target '{v}'"));
    }
    Ok(Target::Body(v.to_string()))
}

const VERBS: &str = "walk, turn, stand, wait, sit, reach, jump, look";

/// Parse the text form into actions. Errors name the action index and what was expected.
pub fn parse_actions(text: &str) -> Result<Vec<Action>> {
    let mut out = Vec::new();
    for (i, raw) in split_top(text, '>').iter().enumerate() {
        if raw.is_empty() {
            return Err(WorldError::Invalid(format!(
                "action {}: empty (stray '>')",
                i + 1
            )));
        }
        let err = |m: String| WorldError::Invalid(format!("action {} '{}': {}", i + 1, raw, m));
        let (open, close) = (raw.matches('(').count(), raw.matches(')').count());
        if open != close {
            return Err(err(if open > close {
                "missing ')'".into()
            } else {
                "unbalanced ')'".into()
            }));
        }
        let (name, args) = match raw.find('(') {
            Some(p) => {
                let Some(body) = raw[p + 1..].strip_suffix(')') else {
                    return Err(err("missing ')'".into()));
                };
                (raw[..p].trim().to_lowercase(), body.to_string())
            }
            None => (raw.trim().to_lowercase(), String::new()),
        };
        let mut pos: Vec<String> = Vec::new();
        let mut kw: Vec<(String, String)> = Vec::new();
        if !args.trim().is_empty() {
            for a in split_top(&args, ',') {
                match a.find('=') {
                    Some(e) if !a[..e].contains('(') => {
                        kw.push((a[..e].trim().to_lowercase(), a[e + 1..].trim().to_string()))
                    }
                    _ => pos.push(a),
                }
            }
        }
        let get = |k: &[&str]| -> Option<String> {
            kw.iter()
                .find(|(kk, _)| k.contains(&kk.as_str()))
                .map(|(_, v)| v.clone())
        };
        let known = |allowed: &[&str]| -> std::result::Result<(), String> {
            for (k, _) in &kw {
                if !allowed.contains(&k.as_str()) {
                    return Err(format!(
                        "unknown argument '{k}' (expected {})",
                        allowed.join(", ")
                    ));
                }
            }
            Ok(())
        };
        let a = match name.as_str() {
            "walk" | "walk_to" | "go" => {
                known(&["to", "speed"]).map_err(err)?;
                let to = get(&["to"])
                    .or_else(|| pos.first().cloned())
                    .ok_or_else(|| err("missing 'to=' target".into()))?;
                let speed = match get(&["speed"]).as_deref() {
                    None | Some("auto") => Speed::Auto,
                    Some("slow") => Speed::Slow,
                    Some("fast") => Speed::Fast,
                    Some(v) => Speed::Mps(parse_num(v).filter(|x| *x > 0.0).ok_or_else(|| {
                        err(format!(
                            "speed '{v}' is not auto, slow, fast or a positive number"
                        ))
                    })?),
                };
                Action::Walk {
                    to: parse_target(&to).map_err(err)?,
                    speed,
                }
            }
            "turn" | "face" => {
                known(&["to", "angle", "face"]).map_err(err)?;
                if let Some(v) = get(&["angle"]) {
                    let d = parse_num(&v)
                        .ok_or_else(|| err(format!("angle '{v}' is not a number of degrees")))?;
                    Action::Turn {
                        to: None,
                        angle: Some(d.to_radians()),
                    }
                } else if let Some(v) = get(&["to", "face"]) {
                    Action::Turn {
                        to: Some(parse_target(&v).map_err(err)?),
                        angle: None,
                    }
                } else if let Some(v) = pos.first() {
                    match parse_num(v) {
                        Some(d) => Action::Turn {
                            to: None,
                            angle: Some(d.to_radians()),
                        },
                        None => Action::Turn {
                            to: Some(parse_target(v).map_err(err)?),
                            angle: None,
                        },
                    }
                } else {
                    return Err(err("needs to=<target> or angle=<degrees>".into()));
                }
            }
            "stand" | "stand_up" => {
                known(&[]).map_err(err)?;
                Action::Stand
            }
            "wait" | "idle" => {
                known(&["seconds", "s", "t"]).map_err(err)?;
                let v = get(&["seconds", "s", "t"])
                    .or_else(|| pos.first().cloned())
                    .ok_or_else(|| err("needs a duration in seconds".into()))?;
                let s = parse_num(&v)
                    .filter(|x| *x >= 0.0)
                    .ok_or_else(|| err(format!("duration '{v}' is not a non-negative number")))?;
                Action::Wait { seconds: s }
            }
            "sit" | "sit_on" => {
                known(&["on"]).map_err(err)?;
                let v = get(&["on"])
                    .or_else(|| pos.first().cloned())
                    .ok_or_else(|| err("missing 'on=' seat body".into()))?;
                match parse_target(&v).map_err(err)? {
                    Target::Body(b) => Action::Sit { on: b },
                    Target::Point(_) => {
                        return Err(err("sit needs a body name, not a point".into()))
                    }
                }
            }
            "reach" => {
                known(&["hand", "target", "to"]).map_err(err)?;
                let mut p = pos.clone();
                let hand_s = get(&["hand"])
                    .or_else(|| {
                        if p.len() >= 2 {
                            Some(p.remove(0))
                        } else {
                            None
                        }
                    })
                    .unwrap_or_else(|| "R".into());
                let hand = match hand_s.to_lowercase().as_str() {
                    "r" | "right" => Hand::Right,
                    "l" | "left" => Hand::Left,
                    h => return Err(err(format!("hand '{h}' is not L or R"))),
                };
                let t = get(&["target", "to"])
                    .or_else(|| p.first().cloned())
                    .ok_or_else(|| err("missing target".into()))?;
                Action::Reach {
                    hand,
                    target: parse_target(&t).map_err(err)?,
                }
            }
            "jump" | "jump_to" | "jump_down" | "jump_up" => {
                known(&["to", "onto"]).map_err(err)?;
                let t = get(&["to", "onto"])
                    .or_else(|| pos.first().cloned())
                    .ok_or_else(|| err("missing 'to=' landing target".into()))?;
                Action::Jump {
                    to: parse_target(&t).map_err(err)?,
                }
            }
            "look" | "look_at" | "lookat" => {
                known(&["at", "to"]).map_err(err)?;
                let t = get(&["at", "to"]).or_else(|| pos.first().cloned());
                Action::LookAt {
                    target: match t {
                        Some(v) if v != "none" && v != "ahead" => {
                            Some(parse_target(&v).map_err(err)?)
                        }
                        _ => None,
                    },
                }
            }
            other => {
                return Err(err(format!(
                    "unknown action '{other}' (expected one of {VERBS})"
                )))
            }
        };
        out.push(a);
    }
    Ok(out)
}

// ------------------------------------------------------------------------------- planning

/// A compiled segment.
#[derive(Clone, Debug)]
pub(crate) enum SegKind {
    Loco(Box<super::footsteps::Loco>),
    Sit(SitSeg),
    Rise(RiseSeg),
    Reach(ReachSeg),
    Jump(Box<JumpSeg>),
}

#[derive(Clone, Debug)]
pub(crate) struct Seg {
    pub t0: f64,
    pub dur: f64,
    pub kind: SegKind,
    pub spans: Vec<RawSpan>,
    pub phases: Phases,
    /// Hold window to check (reach targets), absolute after compile.
    pub reach: Option<(usize, V3, f64, f64)>,
}

impl Seg {
    pub fn eval(&self, rig: &Rig, t: f64) -> Eval {
        let t = (t - self.t0).clamp(0.0, self.dur);
        match &self.kind {
            SegKind::Loco(l) => l.eval(rig, t),
            SegKind::Sit(s) => s.eval(t),
            SegKind::Rise(r) => r.eval(t),
            SegKind::Reach(r) => r.eval(t),
            SegKind::Jump(j) => j.eval(rig, t),
        }
    }
}

/// Planner context shared by all actions.
pub(crate) struct Planner<'a> {
    pub world: &'a World,
    pub rig: &'a Rig<'a>,
    pub stage: &'a Stage,
    pub limits: NavLimits,
    pub variation: f64,
    pub seed: u64,
    pub notes: Vec<String>,
    pub gait: Option<GaitParams>,
    pub footholds: usize,
    pub stream: u64,
}

impl Planner<'_> {
    /// State with the realized centre of mass at the end of `seg` (exact local reach cap).
    pub fn finish(&self, st: &State, seg: &Seg) -> State {
        let ev = seg.eval(self.rig, seg.t0 + seg.dur);
        let mut off = rest_offset(self.rig);
        let r = realize(self.rig, &ev, &mut off, None);
        let mut out = st.clone();
        out.com = r.s.com;
        out
    }

    fn g(&self) -> f64 {
        self.stage.ground.g
    }
    fn sc(&self) -> f64 {
        (G_EARTH / self.g()).sqrt()
    }
    fn omega(&self) -> f64 {
        (self.g() / (0.95 * self.rig.h_com)).sqrt()
    }
    pub(crate) fn next_stream(&mut self) -> u64 {
        self.stream += 1;
        self.stream
    }

    /// Resolve a target to a ground point.
    pub fn point(&self, t: &Target) -> Result<V3> {
        match t {
            Target::Point(p) => Ok(self.stage.ground.to_ground(*p)),
            Target::Body(name) => {
                let i = body_index(self.world, name)
                    .ok_or_else(|| WorldError::NotFound(format!("body '{name}'")))?;
                let pts = body_points(self.world, &self.stage.ground, i);
                let (mut lo, mut hi) = (V3::splat(f64::INFINITY), V3::splat(f64::NEG_INFINITY));
                for p in &pts {
                    lo = lo.min(*p);
                    hi = hi.max(*p);
                }
                Ok((lo + hi) * 0.5)
            }
        }
    }

    fn loco_params(
        &self,
        gait: &GaitParams,
        kind: PhaseKind,
        look: Option<V3>,
        sway: bool,
    ) -> LocoParams {
        let sc = self.sc();
        let w = self.omega();
        LocoParams {
            omega: w,
            z_nom: self.rig.h_com,
            hold: 0.25 * sc,
            settle: 2.5 / w,
            swing_amp: gait.arm_swing,
            half_step: 0.5 * gait.step_length,
            pelvis_amp: 5f64.to_radians() * (gait.speed / 1.35).min(1.0),
            look,
            kind,
            sway: if sway && self.variation > 0.0 {
                Some((
                    self.seed ^ self.stream.wrapping_mul(0x9E37),
                    0.005 * self.variation,
                    0.5 * sc,
                ))
            } else {
                None
            },
        }
    }

    fn push_loco(
        &mut self,
        state: &State,
        steps: &[StepPlan],
        prm: &LocoParams,
        out: &mut Vec<Seg>,
    ) -> Result<State> {
        let LocoOut {
            loco,
            spans,
            phases,
            end_feet,
            end_bodies,
            end_com,
            end_vel,
            notes,
        } = build_loco(self.rig, self.stage, state, steps, prm)?;
        self.notes.extend(notes);
        self.footholds += steps.len();
        let seg = Seg {
            t0: 0.0,
            dur: loco.dur,
            kind: SegKind::Loco(Box::new(loco)),
            spans,
            phases,
            reach: None,
        };
        let mut st = state.clone();
        st.feet = end_feet;
        st.bodies = end_bodies;
        st.com = end_com;
        st.vel = end_vel;
        st.yaw = mean_yaw(sole_yaw(&end_feet[0]), sole_yaw(&end_feet[1]));
        let st = self.finish(&st, &seg);
        out.push(seg);
        Ok(st)
    }

    pub(crate) fn gait(&mut self, speed: Speed) -> Result<GaitParams> {
        let gp = gait_for(self.g(), self.rig.leg_len, self.rig.height, speed);
        if gp.gait != Gait::Walk {
            return Err(WorldError::Unsupported(format!(
                "speed {:.2} m/s gives Fr {:.2} > walk-run transition {:.2} at g={:.2}: gait '{}' is not implemented in this build; walk at <= {:.2} m/s",
                gp.speed,
                gp.froude,
                gp.froude_transition,
                gp.g,
                gp.gait.name(),
                gp.max_walk_speed()
            )));
        }
        self.notes.push(gp.note());
        self.gait = Some(gp.clone());
        Ok(gp)
    }

    fn grid_around(&self, a: V3, b: V3, extra: &[V3]) -> WalkGrid {
        let m = 2.5;
        let mut lo = (a.x.min(b.x) - m, a.y.min(b.y) - m);
        let mut hi = (a.x.max(b.x) + m, a.y.max(b.y) + m);
        for p in extra {
            lo = (lo.0.min(p.x - 0.5), lo.1.min(p.y - 0.5));
            hi = (hi.0.max(p.x + 0.5), hi.1.max(p.y + 0.5));
        }
        let s = self.stage;
        lo = (lo.0.max(s.lo.0 - 0.1), lo.1.max(s.lo.1 - 0.1));
        hi = (hi.0.min(s.hi.0 + 0.1), hi.1.min(s.hi.1 + 0.1));
        WalkGrid::build(s, lo, hi, self.limits)
    }

    /// Path from the current feet centre to a point (or near a body).
    pub(crate) fn path_to(
        &mut self,
        state: &State,
        goal: V3,
        near_body: Option<usize>,
    ) -> Result<Vec<V3>> {
        let start = feet_center(self.rig, &state.feet);
        let extra: Vec<V3> = near_body
            .map(|i| body_points(self.world, &self.stage.ground, i))
            .unwrap_or_default();
        let grid = self.grid_around(start, goal, &extra);
        let sk = grid
            .cell_of(start.x, start.y)
            .ok_or_else(|| WorldError::Invalid("start is outside the stage".into()))?;
        let (dist, prev) = grid.dijkstra(sk);
        let mut best: Option<(f64, f64, usize)> = None;
        let hull =
            near_body.map(|i| super::nav::hull2(&body_points(self.world, &self.stage.ground, i)));
        for (k, &dk) in dist.iter().enumerate().take(grid.nx * grid.ny) {
            if !dk.is_finite() || !grid.is_walkable(k) {
                continue;
            }
            let c = grid.center(k);
            let d = match &hull {
                Some(h) => {
                    if !grid.is_free(k) {
                        continue;
                    }
                    super::nav::poly_dist(h, c).max(0.0)
                }
                None => ((c.0 - goal.x).powi(2) + (c.1 - goal.y).powi(2)).sqrt(),
            };
            let key = (d * 100.0).round() / 100.0;
            if best.is_none_or(|b| (key, dk) < (b.0, b.1)) {
                best = Some((key, dk, k));
            }
        }
        let (dgoal, _, gk) =
            best.ok_or_else(|| WorldError::Invalid("no reachable walkable area".into()))?;
        let cells = grid.trace(&prev, gk);
        let gc = grid.center(gk);
        let end = if near_body.is_none() && dgoal < 0.05 {
            (goal.x, goal.y)
        } else {
            gc
        };
        if near_body.is_none() && dgoal >= 0.05 {
            self.notes.push(format!(
                "WARN walk goal moved {dgoal:.2} m to the nearest reachable walkable spot"
            ));
        }
        Ok(grid.smooth(&cells, (start.x, start.y), end))
    }

    fn walk_to(
        &mut self,
        state: &State,
        path: &[V3],
        final_yaw: Option<f64>,
        speed: Speed,
        look: Option<V3>,
        out: &mut Vec<Seg>,
    ) -> Result<State> {
        let gp = self.gait(speed)?;
        let stream = self.next_stream();
        let mut rng = Rng::stream(self.seed, stream);
        let noise = if self.variation > 0.0 {
            Some((&mut rng, self.variation))
        } else {
            None
        };
        let ws = walk_steps(
            self.rig,
            self.stage,
            state,
            path,
            final_yaw,
            &gp,
            self.limits.step_max,
            noise,
        )?;
        self.notes.extend(ws.notes);
        let prm = self.loco_params(&gp, PhaseKind::Walk, look, true);
        self.push_loco(state, &ws.steps, &prm, out)
    }

    fn turn_to(&mut self, state: &State, yaw: f64, out: &mut Vec<Seg>) -> Result<State> {
        let c = feet_center(self.rig, &state.feet);
        let gp = gait_for(self.g(), self.rig.leg_len, self.rig.height, Speed::Auto);
        let width = gp.step_width.max(0.6 * self.rig.hip_width);
        let steps = shuffle(
            self.rig,
            self.stage,
            &state.feet,
            (c.x, c.y),
            yaw,
            width,
            self.g(),
            None,
            self.limits.step_max,
        )?;
        if steps.is_empty() {
            return Ok(state.clone());
        }
        let mut prm = self.loco_params(&gp, PhaseKind::Walk, state.look, false);
        prm.swing_amp = 0.0;
        prm.pelvis_amp = 0.0;
        self.push_loco(state, &steps, &prm, out)
    }

    fn hold(&mut self, state: &State, secs: f64, out: &mut Vec<Seg>) -> Result<State> {
        if let Some(_seat) = &state.seat {
            let (seg, spans, phases, end) = seated_hold(self.rig, state, secs.max(0.05))?;
            out.push(Seg {
                t0: 0.0,
                dur: seg.dur,
                kind: SegKind::Sit(seg),
                spans,
                phases,
                reach: None,
            });
            return Ok(end);
        }
        let gp = gait_for(self.g(), self.rig.leg_len, self.rig.height, Speed::Auto);
        let mut prm = self.loco_params(&gp, PhaseKind::Stand, state.look, true);
        prm.hold = secs.max(0.05);
        prm.settle = secs.max(0.05);
        self.push_loco(state, &[], &prm, out)
    }

    fn stand_up(&mut self, state: &State, out: &mut Vec<Seg>) -> Result<State> {
        let (seg, spans, phases, end) = build_rise(self.rig, state, self.g())?;
        out.push(Seg {
            t0: 0.0,
            dur: seg.dur,
            kind: SegKind::Rise(seg),
            spans,
            phases,
            reach: None,
        });
        Ok(end)
    }

    fn ensure_standing(&mut self, state: &State, out: &mut Vec<Seg>, why: &str) -> Result<State> {
        if state.seat.is_some() {
            self.notes
                .push(format!("NOTE inserted stand() before {why}"));
            return self.stand_up(state, out);
        }
        Ok(state.clone())
    }

    /// Compile one action into segments appended to `out`.
    pub fn action(&mut self, state: &State, a: &Action, out: &mut Vec<Seg>) -> Result<State> {
        match a {
            Action::Walk { to, speed } => {
                let st = self.ensure_standing(state, out, "walk")?;
                let goal = self.point(to)?;
                let body = match to {
                    Target::Body(n) => body_index(self.world, n),
                    Target::Point(_) => None,
                };
                let path = self.path_to(&st, goal, body)?;
                let end = path.last().copied().unwrap_or(goal);
                let final_yaw = body.map(|_| (goal.y - end.y).atan2(goal.x - end.x));
                self.walk_to(&st, &path, final_yaw, *speed, st.look, out)
            }
            Action::Turn { to, angle } => {
                let st = self.ensure_standing(state, out, "turn")?;
                let yaw = match (to, angle) {
                    (_, Some(a)) => st.yaw + a,
                    (Some(t), None) => {
                        let p = self.point(t)?;
                        let c = feet_center(self.rig, &st.feet);
                        (p.y - c.y).atan2(p.x - c.x)
                    }
                    (None, None) => st.yaw,
                };
                if let Some(a) = angle {
                    if a.abs() > std::f64::consts::PI + 1e-9 {
                        // Large turns: split so the shortest-way wrap does not reverse them.
                        let mut s = st;
                        let n = (a.abs() / std::f64::consts::PI).ceil() as usize;
                        for _ in 0..n {
                            let y = s.yaw + a / n as f64;
                            s = self.turn_to(&s, y, out)?;
                        }
                        return Ok(s);
                    }
                }
                self.turn_to(&st, yaw, out)
            }
            Action::Stand => {
                if state.seat.is_some() {
                    self.stand_up(state, out)
                } else {
                    self.hold(state, 0.6 * self.sc(), out)
                }
            }
            Action::Wait { seconds } => self.hold(state, *seconds, out),
            Action::LookAt { target } => {
                let mut st = state.clone();
                st.look = match target {
                    Some(t) => Some(self.point(t)?),
                    None => None,
                };
                self.hold(&st, 0.6, out)
            }
            Action::Sit { on } => {
                if state.seat.is_some() {
                    return Err(WorldError::Invalid(
                        "sit: already seated; stand() first".into(),
                    ));
                }
                let idx = body_index(self.world, on)
                    .ok_or_else(|| WorldError::NotFound(format!("seat body '{on}'")))?;
                let from = feet_center(self.rig, &state.feet);
                // The level whose height suits sitting (0.6–1.4 knee heights, as `plan_seat`
                // checks), not simply the body's top (a backrest).
                let floor_z = self
                    .stage
                    .down(from.x, from.y, from.z + 0.3 * self.rig.leg_len)
                    .map_or(from.z, |h| h.h);
                let knee_h = self.rig.feet[0].ankle_h + self.rig.legs[0].b;
                let top = seat_surface(
                    self.world,
                    &self.stage.ground,
                    idx,
                    floor_z,
                    (0.6 * knee_h, 1.4 * knee_h),
                )
                .ok_or_else(|| {
                    WorldError::Invalid(format!("'{on}' has no up-facing surface to sit on"))
                })?;
                let pts = body_points(self.world, &self.stage.ground, idx);
                let seat = plan_seat(self.rig, self.stage, &top, idx, from, &pts)?;
                self.notes.extend(seat.notes.iter().cloned());
                // Walk to a point in front of the seat, then step back into place facing away.
                let ap = seat.approach;
                let floor_h = self
                    .stage
                    .down(ap.0, ap.1, from.z + 0.3 * self.rig.leg_len)
                    .map_or(from.z, |h| h.h);
                let d_ap = ((ap.0 - from.x).powi(2) + (ap.1 - from.y).powi(2)).sqrt();
                let mut st = state.clone();
                if d_ap > 0.15 {
                    let path = self.path_to(&st, V3::new(ap.0, ap.1, floor_h), None)?;
                    st = self.walk_to(&st, &path, None, Speed::Auto, st.look, out)?;
                }
                let gp = gait_for(self.g(), self.rig.leg_len, self.rig.height, Speed::Auto);
                let steps = shuffle(
                    self.rig,
                    self.stage,
                    &st.feet,
                    seat.feet_center,
                    seat.yaw,
                    seat.width,
                    self.g(),
                    None,
                    self.limits.step_max,
                )?;
                if !steps.is_empty() {
                    let mut prm = self.loco_params(&gp, PhaseKind::Walk, st.look, false);
                    prm.swing_amp = 0.0;
                    prm.pelvis_amp = 0.0;
                    st = self.push_loco(&st, &steps, &prm, out)?;
                }
                let (seg, spans, phases, end) =
                    build_sit(self.rig, &st, &seat, self.g(), 0.4 * self.sc())?;
                out.push(Seg {
                    t0: 0.0,
                    dur: seg.dur,
                    kind: SegKind::Sit(seg),
                    spans,
                    phases,
                    reach: None,
                });
                Ok(end)
            }
            Action::Reach { hand, target } => {
                if state.seat.is_some() {
                    return Err(WorldError::Unsupported(
                        "reach while seated is not implemented in this build; stand() first".into(),
                    ));
                }
                let side = if *hand == Hand::Left { LEFT } else { RIGHT };
                let tp = self.point(target)?;
                let (lean, err) = reach_lean(self.rig, state, side, tp);
                let mut st = state.clone();
                let mut lean = lean;
                if err > 0.004 {
                    // Step to a stance from which the target is in reach.
                    match self.reach_stance(state, side, tp)? {
                        Some((path, yaw, l2)) => {
                            st = self.walk_to(&st, &path, Some(yaw), Speed::Auto, Some(tp), out)?;
                            let (l3, e3) = reach_lean(self.rig, &st, side, tp);
                            if e3 > 0.02 {
                                return Err(WorldError::Invalid(format!(
                                    "reach target {:.2} m beyond reach after stepping",
                                    e3
                                )));
                            }
                            let _ = l2;
                            lean = l3;
                        }
                        None => {
                            return Err(WorldError::Invalid(format!(
                                "reach target {err:.2} m beyond reach from here and no stance found within 1.5 m"
                            )))
                        }
                    }
                }
                let (seg, spans, phases, end) =
                    build_reach(self.rig, self.stage, &st, side, tp, lean, 0.5)?;
                let win = seg.hold_window();
                self.notes.push(format!(
                    "REACH hand {} lean {:.1} deg",
                    if side == LEFT { "L" } else { "R" },
                    lean.to_degrees()
                ));
                out.push(Seg {
                    t0: 0.0,
                    dur: seg.dur,
                    kind: SegKind::Reach(seg),
                    spans,
                    phases,
                    reach: Some((side, tp, win.0, win.1)),
                });
                Ok(end)
            }
            Action::Jump { to } => {
                let st = self.ensure_standing(state, out, "jump")?;
                let land = match to {
                    Target::Point(p) => {
                        let g = self.stage.ground.to_ground(*p);
                        let h = self.stage.surface(g.x, g.y).ok_or_else(|| {
                            WorldError::Invalid("jump target has no surface under it".into())
                        })?;
                        V3::new(g.x, g.y, h.h)
                    }
                    Target::Body(n) => {
                        let i = body_index(self.world, n)
                            .ok_or_else(|| WorldError::NotFound(format!("body '{n}'")))?;
                        let ts =
                            top_surface(self.world, &self.stage.ground, i).ok_or_else(|| {
                                WorldError::Invalid(format!("'{n}' has no top surface"))
                            })?;
                        ts.center
                    }
                };
                let c = feet_center(self.rig, &st.feet);
                let yaw = (land.y - c.y).atan2(land.x - c.x);
                let st = if wrap(yaw - st.yaw).abs() > 10f64.to_radians() {
                    self.turn_to(&st, yaw, out)?
                } else {
                    st
                };
                let mut notes = Vec::new();
                let (seg, spans, phases, end) = build_jump(
                    self.rig,
                    self.stage,
                    &st,
                    land,
                    self.limits.step_max,
                    &mut notes,
                )?;
                self.notes.extend(notes);
                out.push(Seg {
                    t0: 0.0,
                    dur: seg.dur,
                    kind: SegKind::Jump(Box::new(seg)),
                    spans,
                    phases,
                    reach: None,
                });
                Ok(end)
            }
        }
    }

    /// Find a stance (path, facing, lean) from which `hand` reaches `tp`.
    pub fn reach_stance(
        &mut self,
        state: &State,
        hand: usize,
        tp: V3,
    ) -> Result<Option<(Vec<V3>, f64, f64)>> {
        let start = feet_center(self.rig, &state.feet);
        let grid = self.grid_around(start, tp, &[]);
        let Some(sk) = grid.cell_of(start.x, start.y) else {
            return Ok(None);
        };
        let (dist, prev) = grid.dijkstra(sk);
        let sh = self.rig.scale();
        let mut cands: Vec<(f64, f64, f64, usize)> = Vec::new();
        for (k, &dk) in dist.iter().enumerate().take(grid.nx * grid.ny) {
            // A reach stance may stand closer to an edge than the walking radius (thighs
            // against a table edge), but keeps a foot length of clearance.
            if !dk.is_finite() || !grid.clear_within(k, 0.13 * sh) {
                continue;
            }
            let c = grid.center(k);
            let d = ((c.0 - tp.x).powi(2) + (c.1 - tp.y).powi(2)).sqrt();
            if d < 0.15 * sh || d > 1.5 * sh {
                continue;
            }
            cands.push(((d * 50.0).round() / 50.0, dk, d, k));
        }
        cands.sort_by(|a, b| {
            a.0.total_cmp(&b.0)
                .then(a.1.total_cmp(&b.1))
                .then(a.3.cmp(&b.3))
        });
        let gp = gait_for(self.g(), self.rig.leg_len, self.rig.height, Speed::Auto);
        for (_, _, _, k) in cands.iter().take(25) {
            let c = grid.center(*k);
            let yaw = (tp.y - c.1).atan2(tp.x - c.0);
            // Shift the stance sideways so the reaching shoulder faces the target.
            let l = V3::new(-yaw.sin(), yaw.cos(), 0.0);
            let lat = if hand == LEFT { -0.17 } else { 0.17 } * sh;
            let cc = (c.0 + l.x * lat, c.1 + l.y * lat);
            let mut feet = state.feet;
            let mut ok = true;
            for (s, foot) in feet.iter_mut().enumerate() {
                let (x, y) = super::footsteps::place(self.rig, s, cc, yaw, gp.step_width);
                match super::footsteps::snap(
                    self.rig,
                    self.stage,
                    s,
                    x,
                    y,
                    yaw,
                    grid.h[*k],
                    self.limits.step_max,
                ) {
                    Ok(sn) => *foot = sn.sole,
                    Err(_) => ok = false,
                }
            }
            if !ok {
                continue;
            }
            let fc = feet_center(self.rig, &feet);
            let hyp = State {
                feet,
                bodies: state.bodies,
                com: V3::new(fc.x, fc.y, fc.z + self.rig.h_com),
                vel: V3::ZERO,
                yaw,
                seat: None,
                look: Some(tp),
            };
            let (lean, err) = reach_lean(self.rig, &hyp, hand, tp);
            if err <= 0.004 {
                let cells = grid.trace(&prev, *k);
                let path = grid.smooth(&cells, (start.x, start.y), cc);
                return Ok(Some((path, yaw, lean)));
            }
        }
        Ok(None)
    }
}
