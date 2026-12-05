//! Stage 2 of role mapping: a topology + geometry pass that needs no usable names.
//!
//! Works on the "working set" of bones (deform bones when the rig has enough of them),
//! with non-working bones treated as pass-through (VRM rule: non-humanoid bones may sit
//! between humanoid bones). Thresholds are engineering choices (`[P]` in R3 §9.2) and are
//! listed as constants below.

use std::collections::{BTreeMap, BTreeSet};

use crate::math::V3;
use crate::skeleton::RigDump;
use crate::skeleton::Role;

use super::names::{tokens, Side};

/// A bone counts as "descending" when its direction is within this angle of down.
const VERTICAL_DEG: f64 = 35.0;
/// A bend above this angle between consecutive bones marks a knee/elbow in rest.
const BEND_DEG: f64 = 8.0;
/// Knee position along hip→ankle (de Leva thigh 422.2 / (422.2 + 434.0) mm, R3 §3.1).
const KNEE_FRAC: f64 = 0.493;
/// Elbow position along shoulder→wrist (de Leva upper arm 281.7 / (281.7 + 268.9) mm).
const ELBOW_FRAC: f64 = 0.512;
/// Topology score for a bone that lies on the right chain but is not the structural pick
/// (e.g. a named chest bone one link off the convention). Low enough not to compete.
const COMPAT: f64 = 0.7;

/// Indexed view of a dump.
pub(crate) struct Graph<'a> {
    pub dump: &'a RigDump,
    /// Full-hierarchy parent (dump indices).
    pub parent: Vec<Option<usize>>,
    /// Nearest working ancestor.
    pub wparent: Vec<Option<usize>>,
    pub wchildren: Vec<Vec<usize>>,
    pub work: Vec<bool>,
    /// Working bones, parents first.
    pub order: Vec<usize>,
    pub depth: Vec<usize>,
}

impl<'a> Graph<'a> {
    pub fn new(dump: &'a RigDump, work: Vec<bool>) -> Self {
        let n = dump.bones.len();
        let index: BTreeMap<&str, usize> = dump
            .bones
            .iter()
            .enumerate()
            .map(|(i, b)| (b.name.as_str(), i))
            .collect();
        let parent: Vec<Option<usize>> = dump
            .bones
            .iter()
            .map(|b| b.parent.as_deref().and_then(|p| index.get(p).copied()))
            .collect();
        // Depth with cycle protection.
        let mut depth = vec![0usize; n];
        for (i, d) in depth.iter_mut().enumerate() {
            let mut k = 0;
            let mut cur = parent[i];
            while let Some(p) = cur {
                k += 1;
                if k > n {
                    break;
                }
                cur = parent[p];
            }
            *d = k;
        }
        let mut wparent = vec![None; n];
        for i in 0..n {
            let mut cur = parent[i];
            let mut k = 0;
            while let Some(p) = cur {
                k += 1;
                if k > n {
                    break;
                }
                if work[p] {
                    wparent[i] = Some(p);
                    break;
                }
                cur = parent[p];
            }
        }
        let mut wchildren = vec![Vec::new(); n];
        for i in 0..n {
            if work[i] {
                if let Some(p) = wparent[i] {
                    wchildren[p].push(i);
                }
            }
        }
        let mut order: Vec<usize> = (0..n).filter(|&i| work[i]).collect();
        order.sort_by_key(|&i| (depth[i], i));
        Self {
            dump,
            parent,
            wparent,
            wchildren,
            work,
            order,
            depth,
        }
    }

    pub fn head(&self, i: usize) -> V3 {
        self.dump.bones[i].head
    }
    pub fn tail(&self, i: usize) -> V3 {
        self.dump.bones[i].tail
    }
    pub fn len(&self, i: usize) -> f64 {
        (self.tail(i) - self.head(i)).length()
    }
    pub fn dir(&self, i: usize) -> V3 {
        (self.tail(i) - self.head(i)).normalize_or_zero()
    }
    pub fn name(&self, i: usize) -> &str {
        &self.dump.bones[i].name
    }

    /// True when `a` is `b` or an ancestor of `b` in the full hierarchy.
    pub fn is_ancestor_or_self(&self, a: usize, b: usize) -> bool {
        let mut cur = Some(b);
        let mut k = 0;
        while let Some(c) = cur {
            if c == a {
                return true;
            }
            k += 1;
            if k > self.parent.len() {
                return false;
            }
            cur = self.parent[c];
        }
        false
    }

    /// Working subtree of `i` (including `i`).
    pub fn subtree(&self, i: usize) -> Vec<usize> {
        let mut out = vec![i];
        let mut k = 0;
        while k < out.len() {
            let c = out[k];
            out.extend(self.wchildren[c].iter().copied());
            k += 1;
            if out.len() > self.work.len() {
                break;
            }
        }
        out
    }

    /// Heads and tails of a subtree.
    pub fn points(&self, i: usize) -> Vec<V3> {
        self.subtree(i)
            .into_iter()
            .flat_map(|b| [self.head(b), self.tail(b)])
            .collect()
    }

    /// Leaf whose name marks an end/nub bone, or a tiny leaf.
    pub fn end_like(&self, i: usize, span: f64) -> bool {
        if !self.wchildren[i].is_empty() {
            return false;
        }
        let t = tokens(self.name(i));
        t.iter()
            .any(|s| matches!(s.as_str(), "end" | "nub" | "tip" | "top"))
            || self.len(i) < 0.02 * span
    }
}

/// Result of the topology pass for one up axis.
#[derive(Clone, Debug)]
pub(crate) struct Topo {
    pub up: V3,
    pub forward: V3,
    pub left: V3,
    pub floor: f64,
    pub top: f64,
    pub hips: usize,
    /// Best structural candidate per role: (bone, score 0..1, evidence).
    pub picks: BTreeMap<Role, (usize, f64, String)>,
    /// Bones that are topologically compatible with a role (includes the pick).
    pub compat: BTreeMap<Role, Vec<(usize, f64)>>,
    /// Structural alternatives (extra limbs on the same side): role → other bones.
    pub extra: BTreeMap<Role, Vec<usize>>,
    /// Geometry plausibility per role, 0..1.
    pub geo: BTreeMap<Role, f64>,
    pub notes: Vec<String>,
}

impl Topo {
    pub fn side_of_point(&self, g: &Graph, p: V3) -> f64 {
        (p - g.head(self.hips)).dot(self.left)
    }
}

pub(crate) enum TopoError {
    /// Not a humanoid at all; stop and say why.
    Refuse(String),
    /// This up axis does not work; try another.
    NoFit(String),
}

struct Leg {
    foot: usize,
    run: Vec<usize>,
}

fn ramp(x: f64, lo: f64, hi: f64, slack: f64) -> f64 {
    if x >= lo && x <= hi {
        1.0
    } else {
        let d = if x < lo { lo - x } else { x - hi };
        (1.0 - d / slack).clamp(0.0, 1.0)
    }
}

/// Choose a joint boundary along a run (knee or elbow). Returns (index in run, score, why).
fn pick_joint(
    g: &Graph,
    run: &[usize],
    end: V3,
    expected: f64,
    range: (f64, f64),
) -> Option<(usize, f64, String)> {
    if run.len() < 2 {
        return None;
    }
    let start = g.head(run[0]);
    let axis = end - start;
    let len = axis.length();
    if len < 1e-9 {
        return None;
    }
    let axis = axis / len;
    let mut cands: Vec<(usize, f64, f64)> = Vec::new();
    for i in 1..run.len() {
        let frac = (g.head(run[i]) - start).dot(axis) / len;
        let bend = g.dir(run[i - 1]).dot(g.dir(run[i])).clamp(-1.0, 1.0).acos();
        if frac >= range.0 && frac <= range.1 {
            cands.push((i, frac, bend.to_degrees()));
        }
    }
    let bends: Vec<&(usize, f64, f64)> = cands.iter().filter(|c| c.2 > BEND_DEG).collect();
    if bends.len() == 1 {
        let b = bends[0];
        return Some((
            b.0,
            1.0,
            format!("rest bend {:.1}° at {:.0}% of the run", b.2, b.1 * 100.0),
        ));
    }
    let mut sorted = cands.clone();
    sorted.sort_by(|a, b| (a.1 - expected).abs().total_cmp(&(b.1 - expected).abs()));
    let best = sorted.first()?;
    let d = (best.1 - expected).abs();
    let mut score = if d <= 0.1 {
        1.0
    } else {
        (1.0 - (d - 0.1) * 2.0).max(0.5)
    };
    if let Some(second) = sorted.get(1) {
        if (second.1 - expected).abs() - d < 0.05 {
            score = score.min(0.7);
        }
    }
    Some((
        best.0,
        score,
        format!(
            "boundary at {:.0}% of the run (expected {:.0}%)",
            best.1 * 100.0,
            expected * 100.0
        ),
    ))
}

/// Topology pass for one candidate up axis (armature space, unit).
pub(crate) fn analyse(g: &Graph, up: V3) -> Result<Topo, TopoError> {
    let h = |p: V3| p.dot(up);
    if g.order.len() < 10 {
        return Err(TopoError::Refuse(format!(
            "NOT_HUMANOID: only {} usable bones",
            g.order.len()
        )));
    }
    let (mut floor, mut top) = (f64::INFINITY, f64::NEG_INFINITY);
    for &i in &g.order {
        for p in [g.head(i), g.tail(i)] {
            floor = floor.min(h(p));
            top = top.max(h(p));
        }
    }
    let span = top - floor;
    if span < 1e-6 {
        return Err(TopoError::NoFit("zero extent along up".into()));
    }
    let n = g.dump.bones.len();
    // Subtree height extents.
    let mut smin = vec![f64::INFINITY; n];
    let mut smax = vec![f64::NEG_INFINITY; n];
    for &i in g.order.iter().rev() {
        let mut lo = h(g.head(i)).min(h(g.tail(i)));
        let mut hi = h(g.head(i)).max(h(g.tail(i)));
        for &c in &g.wchildren[i] {
            lo = lo.min(smin[c]);
            hi = hi.max(smax[c]);
        }
        smin[i] = lo;
        smax[i] = hi;
    }
    let cos_v = VERTICAL_DEG.to_radians().cos();
    let desc = |i: usize| g.len(i) > 1e-9 && g.dir(i).dot(-up) >= cos_v;

    // Feet: a non-vertical bone near the floor whose parent descends.
    let mut feet: Vec<usize> = Vec::new();
    for &f in &g.order {
        if g.len(f) < 1e-9 || desc(f) || h(g.head(f)) > floor + 0.15 * span {
            continue;
        }
        if let Some(p) = g.wparent[f] {
            if desc(p) && g.len(p) >= 0.08 * span {
                feet.push(f);
            }
        }
    }

    // Hips: deepest bone with an ascending child chain and >= 2 feet below it.
    let up_child = |b: usize| -> Option<usize> {
        let hb = h(g.head(b));
        g.wchildren[b]
            .iter()
            .copied()
            .filter(|&c| smax[c] >= top - 0.1 * span && smin[c] >= hb - 0.1 * span)
            .max_by(|&a, &c| smax[a].total_cmp(&smax[c]).then(c.cmp(&a)))
    };
    let mut best: Option<(usize, usize, usize)> = None; // (depth, feet, bone)
    for &b in &g.order {
        if h(g.head(b)) - floor < 0.25 * span {
            continue;
        }
        let Some(uc) = up_child(b) else { continue };
        let k = feet
            .iter()
            .filter(|&&f| g.is_ancestor_or_self(b, f) && !g.is_ancestor_or_self(uc, f))
            .count();
        if k >= 2 {
            let key = (g.depth[b], k, b);
            if best.is_none_or(|x| (key.0, key.1) > (x.0, x.1)) {
                best = Some(key);
            }
        }
    }
    if feet.len() >= 4 {
        return Err(TopoError::Refuse(format!(
            "NOT_HUMANOID: {} leg-like chains reach the ground (quadruped or multi-legged rig)",
            feet.len()
        )));
    }
    let Some((_, _, hips)) = best else {
        return Err(TopoError::NoFit(
            "no bone has two descending leg chains ending in feet and one ascending spine chain"
                .into(),
        ));
    };
    let Some(spine_root) = up_child(hips) else {
        return Err(TopoError::NoFit("hips lost its ascending chain".into()));
    };
    let hips_head = g.head(hips);

    // Legs under the hips.
    let mut legs: Vec<Leg> = Vec::new();
    for &f in &feet {
        if !g.is_ancestor_or_self(hips, f) || g.is_ancestor_or_self(spine_root, f) {
            continue;
        }
        let Some(p) = g.wparent[f] else { continue };
        let mut run = vec![p];
        let mut q = p;
        while let Some(pp) = g.wparent[q] {
            if pp == hips || !desc(pp) {
                break;
            }
            run.push(pp);
            q = pp;
        }
        run.reverse();
        if h(g.head(run[0])) - h(g.head(f)) >= 0.25 * span {
            legs.push(Leg { foot: f, run });
        }
    }
    if legs.len() < 2 {
        return Err(TopoError::NoFit(
            "fewer than two legs under the hips".into(),
        ));
    }
    // Facing from the feet: horizontal foot direction, toe included when present.
    let horiz = |v: V3| v - up * v.dot(up);
    let mut fsum = V3::ZERO;
    for l in &legs {
        let mut tip = g.tail(l.foot);
        for &c in &g.wchildren[l.foot] {
            if h(g.head(c)) <= floor + 0.15 * span {
                tip = g.tail(c);
            }
        }
        fsum += horiz(tip - g.head(l.foot)).normalize_or_zero();
    }
    if fsum.length() < 0.5 {
        return Err(TopoError::NoFit(
            "feet do not agree on a facing direction".into(),
        ));
    }
    let forward = fsum.normalize();
    let left = up.cross(forward).normalize();

    let mut t = Topo {
        up,
        forward,
        left,
        floor,
        top,
        hips,
        picks: BTreeMap::new(),
        compat: BTreeMap::new(),
        extra: BTreeMap::new(),
        geo: BTreeMap::new(),
        notes: Vec::new(),
    };
    let lateral = |p: V3| (p - hips_head).dot(left);
    let pick = |t: &mut Topo, role: Role, bone: usize, score: f64, why: String| {
        t.picks.insert(role, (bone, score, why));
        t.compat.entry(role).or_default().push((bone, score));
    };
    pick(
        &mut t,
        Role::Hips,
        hips,
        1.0,
        "branch of two descending legs and one ascending spine".into(),
    );

    // Assign legs to sides.
    let mut by_side: BTreeMap<Side, Vec<&Leg>> = BTreeMap::new();
    for l in &legs {
        let mut s = lateral(g.head(l.run[0]));
        if s.abs() < 0.01 * span {
            s = lateral(g.head(l.foot));
        }
        let side = if s > 0.0 { Side::Left } else { Side::Right };
        by_side.entry(side).or_default().push(l);
    }
    let leg_roles = |side: Side| match side {
        Side::Left => [
            Role::LeftUpperLeg,
            Role::LeftLowerLeg,
            Role::LeftFoot,
            Role::LeftToes,
        ],
        Side::Right => [
            Role::RightUpperLeg,
            Role::RightLowerLeg,
            Role::RightFoot,
            Role::RightToes,
        ],
    };
    // Per side: (thigh len, shin len, hip height).
    let mut leg_dims: BTreeMap<Side, (f64, f64, f64)> = BTreeMap::new();
    for (side, mut ls) in by_side {
        let run_len = |l: &Leg| (g.head(l.foot) - g.head(l.run[0])).length();
        ls.sort_by(|a, b| run_len(b).total_cmp(&run_len(a)).then(a.foot.cmp(&b.foot)));
        let roles = leg_roles(side);
        let main = ls[0];
        if ls.len() > 1 {
            t.notes.push(format!(
                "EXTRA_LIMB: {} leg-like chains on the {:?} side",
                ls.len(),
                side
            ));
        }
        let analyse_leg = |l: &Leg| -> Vec<(Role, usize, f64, String)> {
            let mut out = vec![(
                roles[0],
                l.run[0],
                1.0,
                "first descending bone of the leg".to_string(),
            )];
            if let Some((ki, s, why)) = pick_joint(g, &l.run, g.head(l.foot), KNEE_FRAC, (0.3, 0.7))
            {
                out.push((roles[1], l.run[ki], s, format!("knee: {why}")));
            }
            out.push((
                roles[2],
                l.foot,
                1.0,
                "first horizontal bone at the floor".to_string(),
            ));
            let toe = g.wchildren[l.foot]
                .iter()
                .copied()
                .filter(|&c| {
                    !desc(c) && h(g.head(c)) <= floor + 0.15 * span && !g.end_like(c, span)
                })
                .max_by(|&a, &b| {
                    let ea = (g.tail(a) - g.head(l.foot)).dot(forward);
                    let eb = (g.tail(b) - g.head(l.foot)).dot(forward);
                    ea.total_cmp(&eb).then(b.cmp(&a))
                });
            if let Some(c) = toe {
                out.push((roles[3], c, 1.0, "forward child of the foot".to_string()));
            }
            out
        };
        for (role, bone, s, why) in analyse_leg(main) {
            pick(&mut t, role, bone, s, why);
        }
        for other in ls.iter().skip(1) {
            for (role, bone, _, _) in analyse_leg(other) {
                t.extra.entry(role).or_default().push(bone);
            }
        }
        if let (Some(k), Some(_)) = (t.picks.get(&roles[1]), t.picks.get(&roles[0])) {
            let thigh = (g.head(k.0) - g.head(main.run[0])).length();
            let shin = (g.head(main.foot) - g.head(k.0)).length();
            leg_dims.insert(side, (thigh, shin, h(g.head(main.run[0])) - floor));
        }
    }

    // Up path: follow the child that reaches highest.
    let mut path = vec![spine_root];
    loop {
        let cur = path[path.len() - 1];
        let next = g.wchildren[cur]
            .iter()
            .copied()
            .max_by(|&a, &b| smax[a].total_cmp(&smax[b]).then(b.cmp(&a)));
        match next {
            Some(nx) if path.len() <= n => path.push(nx),
            _ => break,
        }
    }

    // Arms: lateral subtrees hanging off the up path.
    struct ArmCand {
        root: usize,
        at: usize,
        reach: f64,
    }
    let mut arms: BTreeMap<Side, Vec<ArmCand>> = BTreeMap::new();
    for (k, &s) in path.iter().enumerate() {
        for &a in &g.wchildren[s] {
            if path.get(k + 1) == Some(&a) {
                continue;
            }
            if smin[a] < floor + 0.25 * span {
                continue;
            }
            let mut best_pt = 0.0f64;
            for p in g.points(a) {
                let l = lateral(p);
                if l.abs() > best_pt.abs() {
                    best_pt = l;
                }
            }
            if best_pt.abs() >= 0.2 * span {
                let side = if best_pt > 0.0 {
                    Side::Left
                } else {
                    Side::Right
                };
                arms.entry(side).or_default().push(ArmCand {
                    root: a,
                    at: k,
                    reach: best_pt.abs(),
                });
            }
        }
    }
    let mut branch: Option<usize> = None;
    let mut arm_dims: BTreeMap<Side, (f64, f64)> = BTreeMap::new();
    for (side, mut cands) in arms {
        cands.sort_by(|a, b| b.reach.total_cmp(&a.reach).then(a.root.cmp(&b.root)));
        let roles = match side {
            Side::Left => [
                Role::LeftShoulder,
                Role::LeftUpperArm,
                Role::LeftLowerArm,
                Role::LeftHand,
            ],
            Side::Right => [
                Role::RightShoulder,
                Role::RightUpperArm,
                Role::RightLowerArm,
                Role::RightHand,
            ],
        };
        let main_reach = cands[0].reach;
        let extras: Vec<&ArmCand> = cands
            .iter()
            .skip(1)
            .filter(|c| c.reach >= 0.8 * main_reach)
            .collect();
        let analyse_arm = |root: usize| -> Vec<(Role, usize, f64, String)> {
            let mut a = vec![root];
            loop {
                let cur = a[a.len() - 1];
                let next = g.wchildren[cur].iter().copied().max_by(|&x, &y| {
                    let rx = g
                        .points(x)
                        .iter()
                        .map(|&p| lateral(p).abs())
                        .fold(0.0, f64::max);
                    let ry = g
                        .points(y)
                        .iter()
                        .map(|&p| lateral(p).abs())
                        .fold(0.0, f64::max);
                    rx.total_cmp(&ry).then(y.cmp(&x))
                });
                match next {
                    Some(nx) if a.len() <= n => a.push(nx),
                    _ => break,
                }
            }
            let extending = |i: usize| {
                let d = g.dir(i);
                let base = g.head(i);
                g.wchildren[i]
                    .iter()
                    .filter(|&&c| {
                        g.points(c)
                            .iter()
                            .map(|&p| (p - base).dot(d))
                            .fold(f64::NEG_INFINITY, f64::max)
                            > g.len(i) + 0.01 * span
                    })
                    .count()
            };
            let mut hand_i = a.iter().position(|&b| extending(b) >= 2);
            let mut why_hand = "first bone whose children fan into fingers".to_string();
            if hand_i.is_none() {
                let mut k = a.len() - 1;
                while k > 0 && g.end_like(a[k], span) {
                    k -= 1;
                }
                hand_i = Some(k);
                why_hand = "terminal bone of the arm chain (no finger fan)".into();
            }
            let hi = hand_i.unwrap_or(0);
            let mut out = Vec::new();
            let s0 = if hi >= 3
                && lateral(g.head(a[0])).abs() < 0.07 * span
                && g.len(a[0]) < 0.13 * span
            {
                out.push((
                    roles[0],
                    a[0],
                    1.0,
                    "short first bone of the arm chain near the spine".to_string(),
                ));
                1
            } else {
                0
            };
            if hi < s0 + 2 {
                return out;
            }
            let run = &a[s0..hi];
            out.push((
                roles[1],
                run[0],
                1.0,
                "first long bone of the arm chain".to_string(),
            ));
            if let Some((ei, s, why)) = pick_joint(g, run, g.head(a[hi]), ELBOW_FRAC, (0.3, 0.75)) {
                out.push((roles[2], run[ei], s, format!("elbow: {why}")));
            }
            out.push((roles[3], a[hi], 1.0, why_hand));
            out
        };
        let main = &cands[0];
        let found = analyse_arm(main.root);
        for (role, bone, s, why) in &found {
            pick(&mut t, *role, *bone, *s, why.clone());
        }
        // A short first bone that was not taken as shoulder is still shoulder-compatible.
        let ua = found.iter().find(|x| x.0 == roles[1]).map(|x| x.1);
        let mut cur = ua.and_then(|u| g.wparent[u]);
        while let Some(c) = cur {
            if c == path[main.at] {
                break;
            }
            t.compat.entry(roles[0]).or_default().push((c, COMPAT));
            cur = g.wparent[c];
        }
        if let (Some(u), Some(l), Some(hd)) = (
            ua,
            found.iter().find(|x| x.0 == roles[2]).map(|x| x.1),
            found.iter().find(|x| x.0 == roles[3]).map(|x| x.1),
        ) {
            arm_dims.insert(
                side,
                (
                    (g.head(l) - g.head(u)).length(),
                    (g.head(hd) - g.head(l)).length(),
                ),
            );
        }
        if !extras.is_empty() {
            t.notes.push(format!(
                "EXTRA_LIMB: {} arm-like chains on the {:?} side",
                extras.len() + 1,
                side
            ));
            for e in extras {
                for (role, bone, _, _) in analyse_arm(e.root) {
                    t.extra.entry(role).or_default().push(bone);
                }
            }
        }
        branch = Some(branch.map_or(main.at, |b: usize| {
            if b != main.at {
                t.notes
                    .push("ARMS_ATTACH_TO_DIFFERENT_SPINE_BONES".to_string());
            }
            b.max(main.at)
        }));
    }

    // Spine, neck, head.
    let branch = branch.unwrap_or_else(|| {
        t.notes.push("NO_ARMS_FOUND".to_string());
        // Without arms, assume the last third of the path above the hips is neck/head.
        path.len().saturating_sub(3)
    });
    let spine: Vec<usize> = path[..=branch.min(path.len() - 1)].to_vec();
    pick(
        &mut t,
        Role::Spine,
        spine[0],
        1.0,
        "first bone of the ascending chain".into(),
    );
    match spine.len() {
        0 | 1 => {}
        2 => pick(
            &mut t,
            Role::Chest,
            spine[1],
            1.0,
            "arm-bearing spine bone".into(),
        ),
        k => {
            pick(
                &mut t,
                Role::Chest,
                spine[k - 2],
                1.0,
                "spine bone below the arm-bearing bone".into(),
            );
            pick(
                &mut t,
                Role::UpperChest,
                spine[k - 1],
                1.0,
                "arm-bearing spine bone".into(),
            );
        }
    }
    for &s in spine.iter().skip(1) {
        for r in [Role::Chest, Role::UpperChest] {
            let c = t.compat.entry(r).or_default();
            if !c.iter().any(|x| x.0 == s) {
                c.push((s, COMPAT));
            }
        }
    }
    let rest: Vec<usize> = path[(branch + 1).min(path.len())..].to_vec();
    let head_i = rest.iter().position(|&b| {
        let ch = &g.wchildren[b];
        ch.len() >= 2 || ch.is_empty() || ch.iter().all(|&c| g.end_like(c, span))
    });
    let mut head_top = top;
    if let Some(hi) = head_i {
        let head = rest[hi];
        pick(
            &mut t,
            Role::Head,
            head,
            1.0,
            "top bone of the ascending chain".into(),
        );
        if hi > 0 {
            pick(
                &mut t,
                Role::Neck,
                rest[0],
                1.0,
                "bone between the arm-bearing spine bone and the head".into(),
            );
            for &b in rest.iter().take(hi).skip(1) {
                t.compat.entry(Role::Neck).or_default().push((b, COMPAT));
            }
        }
        head_top = h(g.tail(head));
        for b in g.subtree(head).into_iter().skip(1) {
            head_top = head_top.max(h(g.head(b)));
        }
    }

    // Geometry plausibility.
    let stature = (head_top - floor).max(1e-9);
    let mut g_hip = 0.5;
    let (mut g_leg, mut g_arm) = (0.5, 0.5);
    if let (Some(l), Some(r)) = (leg_dims.get(&Side::Left), leg_dims.get(&Side::Right)) {
        let hip = 0.5 * (l.2 + r.2) / stature;
        g_hip = ramp(hip, 0.35, 0.68, 0.1);
        let (ll, rl) = (l.0 + l.1, r.0 + r.1);
        let sym = (ll - rl).abs() / (0.5 * (ll + rl)).max(1e-9);
        let ratio = 0.5 * (l.0 / l.1.max(1e-9) + r.0 / r.1.max(1e-9));
        g_leg = ramp(sym, 0.0, 0.05, 0.15).min(ramp(ratio, 0.7, 1.45, 0.3));
        if g_hip < 1.0 {
            t.notes.push(format!("HIP_HEIGHT_RATIO:{hip:.2}"));
        }
    }
    if let (Some(l), Some(r)) = (arm_dims.get(&Side::Left), arm_dims.get(&Side::Right)) {
        let (la, ra) = (l.0 + l.1, r.0 + r.1);
        let sym = (la - ra).abs() / (0.5 * (la + ra)).max(1e-9);
        let ratio = 0.5 * (l.0 / l.1.max(1e-9) + r.0 / r.1.max(1e-9));
        g_arm = ramp(sym, 0.0, 0.05, 0.15).min(ramp(ratio, 0.7, 1.6, 0.3));
    }
    for role in all_roles() {
        let v = match role {
            Role::Hips | Role::Spine | Role::Chest | Role::UpperChest | Role::Neck | Role::Head => {
                g_hip
            }
            Role::LeftUpperLeg
            | Role::LeftLowerLeg
            | Role::LeftFoot
            | Role::LeftToes
            | Role::RightUpperLeg
            | Role::RightLowerLeg
            | Role::RightFoot
            | Role::RightToes => g_leg.min(g_hip),
            _ => g_arm,
        };
        t.geo.insert(role, v);
    }
    t.top = head_top;
    let uniq: BTreeSet<usize> = t.picks.values().map(|p| p.0).collect();
    if uniq.len() != t.picks.len() {
        t.notes.push("TOPOLOGY_REUSED_BONE".to_string());
    }
    Ok(t)
}

/// All 22 roles in declaration order.
pub fn all_roles() -> [Role; 22] {
    [
        Role::Hips,
        Role::Spine,
        Role::Chest,
        Role::UpperChest,
        Role::Neck,
        Role::Head,
        Role::LeftShoulder,
        Role::LeftUpperArm,
        Role::LeftLowerArm,
        Role::LeftHand,
        Role::RightShoulder,
        Role::RightUpperArm,
        Role::RightLowerArm,
        Role::RightHand,
        Role::LeftUpperLeg,
        Role::LeftLowerLeg,
        Role::LeftFoot,
        Role::LeftToes,
        Role::RightUpperLeg,
        Role::RightLowerLeg,
        Role::RightFoot,
        Role::RightToes,
    ]
}
