//! Build a [`Figure`] from a [`FigureSpec`]: resolve targets, solve the morph, place the
//! body on the floor, build skeleton and weights, measure everything.

use std::time::Instant;

use crate::assets::Assets;
use crate::math::{Xform, V3};
use crate::measure::{self, Anthro, BodyView, Joints, Landmarks, MassModel, MassReport};
use crate::model::Macro;
use crate::rig::{self, JointLimit, Skeleton, SkinWeights};
use crate::segments::{bone_segment, Segment};
use crate::solve::{self, SolveReport};
use crate::spec::{FigureSpec, Targets};
use crate::{FigError, Result};

/// Topology-only data derived once from the assets.
pub struct Prep {
    pub assets: Assets,
    /// CDC 2000 growth charts, when present (children).
    pub growth: Option<crate::growth::Growth>,
    /// Base-mesh index of each body vertex.
    pub body: Vec<u32>,
    /// Body index of each base vertex (`u32::MAX` if not on the body).
    pub base_to_body: Vec<u32>,
    pub quads: Vec<[u32; 4]>,
    /// Per-quad UV indices into `assets.base.uvs`.
    pub quad_uv: Vec<[u32; 4]>,
    pub tris: Vec<[u32; 3]>,
    /// Segment of each body vertex (dominant skin weight).
    pub seg: Vec<Segment>,
    pub lm: Landmarks,
    /// Skin weights of the body vertices; bone indices follow `bone_names`.
    pub weights: SkinWeights,
    pub bone_names: Vec<String>,
    /// Targets restricted to body vertices (body-local indices), for the solver's inner loop.
    pub body_targets: std::collections::BTreeMap<String, crate::assets::Target>,
    /// Triangles of each side's foot and hand (digit-joint depth checks).
    pub foot_tris: [Vec<[u32; 3]>; 2],
    pub hand_tris: [Vec<[u32; 3]>; 2],
    /// Neutral positions of the extended solver set.
    pub body_base: Vec<V3>,
    /// Base index of each extended solver vertex (body first, then joint cubes).
    pub ext: Vec<u32>,
}

impl Prep {
    pub fn new(assets: Assets) -> Result<Prep> {
        let faces = assets.base.group_faces("body");
        if faces.is_empty() {
            return Err(FigError::Assets("base mesh has no 'body' group".into()));
        }
        let mut base_to_body = vec![u32::MAX; assets.base.positions.len()];
        let mut body = Vec::new();
        let mut quads = Vec::new();
        let mut quad_uv = Vec::new();
        for &f in &faces {
            let face = &assets.base.faces[f];
            if face.n != 4 {
                return Err(FigError::Assets("body face is not a quad".into()));
            }
            let mut q = [0u32; 4];
            for (qk, &fv) in q.iter_mut().zip(&face.v) {
                let v = fv as usize;
                if base_to_body[v] == u32::MAX {
                    base_to_body[v] = body.len() as u32;
                    body.push(v as u32);
                }
                *qk = base_to_body[v];
            }
            quads.push(q);
            quad_uv.push(face.uv);
        }
        let tris: Vec<[u32; 3]> = quads
            .iter()
            .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
            .collect();
        let skel0 = rig::build_skeleton(&assets, &assets.base.positions);
        let weights = rig::skin_weights(&assets, &skel0, &body);
        let bone_names: Vec<String> = skel0.bones.iter().map(|b| b.name.clone()).collect();
        let seg: Vec<Segment> = (0..body.len())
            .map(|v| {
                weights
                    .of(v)
                    .next()
                    .map(|(b, _)| bone_segment(&bone_names[b]))
                    .unwrap_or(Segment::Trunk)
            })
            .collect();
        // Extended solver vertex set: the body, then the joint-cube vertices of the shoulder
        // and hip joints (skeletal landmarks that fat does not move).
        let nb = body.len();
        let mut ext = body.clone();
        let mut base_to_ext = base_to_body.clone();
        let mut ext_joint = |name: &str, ext: &mut Vec<u32>| -> Vec<u32> {
            let mut out = Vec::new();
            for &v in assets
                .skel
                .joints
                .get(name)
                .map(Vec::as_slice)
                .unwrap_or(&[])
            {
                if base_to_ext[v as usize] == u32::MAX {
                    base_to_ext[v as usize] = ext.len() as u32;
                    ext.push(v);
                }
                out.push(base_to_ext[v as usize]);
            }
            out
        };
        let gh = [
            ext_joint("upperarm01.L____head", &mut ext),
            ext_joint("upperarm01.R____head", &mut ext),
        ];
        let hipj = [
            ext_joint("upperleg01.L____head", &mut ext),
            ext_joint("upperleg01.R____head", &mut ext),
        ];
        let limb = ["L", "R"].map(|sd| {
            ["lowerarm01", "wrist", "lowerleg01", "foot"]
                .map(|b| ext_joint(&format!("{b}.{sd}____head"), &mut ext))
        });
        let pos0: Vec<V3> = ext
            .iter()
            .map(|&i| assets.base.positions[i as usize])
            .collect();
        let joint = |n: &str| measure::joint_at(&assets, &assets.base.positions, n);
        let lm = measure::choose_landmarks(&pos0, nb, gh, hipj, limb, &tris, &seg, &joint);
        let mut body_targets = std::collections::BTreeMap::new();
        for (name, t) in &assets.targets {
            let mut bt = crate::assets::Target::default();
            for (i, d) in t.index.iter().zip(&t.delta) {
                let b = base_to_ext[*i as usize];
                if b != u32::MAX {
                    bt.index.push(b);
                    bt.delta.push(*d);
                }
            }
            body_targets.insert(name.clone(), bt);
        }
        let pick = |set: &[u32]| -> Vec<[u32; 3]> {
            tris.iter()
                .copied()
                .filter(|t| t.iter().all(|v| set.binary_search(v).is_ok()))
                .collect()
        };
        let foot_tris = [pick(&lm.foot[0]), pick(&lm.foot[1])];
        let hand_tris = [pick(&lm.hand[0]), pick(&lm.hand[1])];
        // Growth charts next to the asset directory (children); absent = adults only.
        let growth = assets
            .root
            .parent()
            .map(|d| d.join("cdc2000"))
            .filter(|d| d.is_dir())
            .and_then(|d| crate::growth::Growth::load(&d).ok());
        Ok(Prep {
            growth,
            foot_tris,
            hand_tris,
            ext,
            body_targets,
            body_base: pos0,
            assets,
            body,
            base_to_body,
            quads,
            quad_uv,
            tris,
            seg,
            lm,
            weights,
            bone_names,
        })
    }

    pub fn load_default() -> Result<Prep> {
        Prep::new(Assets::load_default()?)
    }

    /// Morph the body vertices only.
    pub fn morph_body(&self, weights: &[(String, f64)]) -> Vec<V3> {
        let mut p = self.body_base.clone();
        for (name, w) in weights {
            if let Some(t) = self.body_targets.get(name) {
                for (i, d) in t.index.iter().zip(&t.delta) {
                    p[*i as usize] += *d * *w;
                }
            }
        }
        self.leg_contact(&mut p);
        p
    }

    /// Soft-tissue contact between the legs: heavy thighs (and knees) of the asset pass
    /// through each other; real ones press flat against each other. Leg skin that crosses
    /// the mid-sagittal plane is flattened onto it, 1 mm short, so the two legs touch without
    /// overlapping (the volume in the overlap was counted once by the voxel mass anyway).
    pub fn leg_contact(&self, p: &mut [V3]) {
        for (q, s) in p.iter_mut().zip(&self.seg) {
            match s {
                Segment::ThighL | Segment::ShankL if q.x < 0.001 => q.x = 0.001,
                Segment::ThighR | Segment::ShankR if q.x > -0.001 => q.x = -0.001,
                _ => {}
            }
        }
    }

    /// Body vertices then the solver's joint-cube vertices (see [`Landmarks`]).
    pub fn body_positions(&self, all: &[V3]) -> Vec<V3> {
        self.ext.iter().map(|&i| all[i as usize]).collect()
    }

    pub fn view<'a>(&'a self, pos: &'a [V3]) -> BodyView<'a> {
        BodyView {
            pos,
            tris: &self.tris,
            seg: &self.seg,
            lm: &self.lm,
        }
    }
}

/// A built figure. All positions are armature space (metres, Z up, facing −Y), soles at
/// z = 0, the pelvis centred over the origin.
#[derive(Clone, Debug)]
pub struct Figure {
    pub spec: FigureSpec,
    pub targets: Targets,
    pub macro_vars: Macro,
    pub measures: [f64; crate::model::NMOD],
    /// Body vertices (quad mesh).
    pub positions: Vec<V3>,
    pub quads: Vec<[u32; 4]>,
    pub uvs: Vec<[f64; 2]>,
    pub quad_uv: Vec<[u32; 4]>,
    /// Material slot per quad (index into `materials`).
    pub quad_material: Vec<u8>,
    /// Skin material per region (`dermis::Region::ALL` order) that `quad_material` indexes;
    /// empty for the single legacy `skin` material.
    pub skin_looks: Vec<crate::features::Look>,
    /// Eyes (eyeballs, corneas, irises), built by default with every figure.
    pub eyes: Option<crate::features::Part>,
    pub materials: Vec<String>,
    /// All base-mesh vertices (helpers and joint cubes too), same placement as `positions`.
    pub base_positions: Vec<V3>,
    pub skeleton: Skeleton,
    pub weights: SkinWeights,
    pub limits: Vec<JointLimit>,
    pub anthro: Anthro,
    pub mass: MassReport,
    pub solve: SolveReport,
    /// Wall-clock milliseconds of the build (asset loading excluded).
    pub build_ms: f64,
    pub face: crate::face::FaceReport,
    /// Bones beyond a limb difference (kept for the engine's roles, no skin).
    pub absent: Vec<usize>,
    /// Mass of the part a limb difference removes, kg (0 without one).
    pub limb_removed: f64,
    /// Shape plausibility: circumferences (chest, waist at the navel, buttock, thigh, calf,
    /// neck), metres, and their z-scores against the survey's regression on sex, stature and
    /// mass (adults; zeros for children).
    pub girths: [f64; 6],
    pub plausibility: [f64; 6],
}

impl Figure {
    pub fn tris(&self) -> Vec<[u32; 3]> {
        self.quads
            .iter()
            .flat_map(|q| [[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
            .collect()
    }
    pub fn is_male(&self) -> bool {
        self.macro_vars.gender >= 0.5
    }

    /// Rig validity check (see [`rig::check_rig`]).
    pub fn defects(&self) -> Vec<rig::Defect> {
        let tris = self.tris();
        let absent: Vec<&str> = self
            .absent
            .iter()
            .map(|&b| self.skeleton.bones[b].name.as_str())
            .collect();
        rig::check_rig(&rig::RigView {
            positions: &self.positions,
            tris: &tris,
            skeleton: &self.skeleton,
            weights: &self.weights,
            limits: &self.limits,
        })
        .into_iter()
        // Joints of an absent limb are outside the skin by construction.
        .filter(|d| {
            !absent
                .iter()
                .any(|n| d.message.contains(&format!("{n} ")) || d.message.ends_with(n))
        })
        .collect()
    }
}

/// Separate the toes: the asset's toes are one lump with shallow grooves. Skin shared by two
/// adjacent toes (their summed weights both ≥ 0.2, together ≥ 0.6) is the cleft between them;
/// it is pulled down toward the sole by up to 5 mm × the balance of the two weights (1 where
/// they are equal), never below 1 mm above the sole.
fn toe_clefts(prep: &Prep, pos: &mut [V3], sk: &Skeleton) {
    let toe_of: Vec<Option<(usize, usize)>> = sk
        .bones
        .iter()
        .map(|b| {
            let side = usize::from(b.name.ends_with(".R"));
            let base = b.name.strip_prefix("toe")?;
            let k = base.chars().next()?.to_digit(10)? as usize;
            (1..=5).contains(&k).then_some((side, k - 1))
        })
        .collect();
    let n = prep.body.len().min(pos.len());
    for (v, p) in pos.iter_mut().enumerate().take(n) {
        let mut sum = [[0.0f64; 5]; 2];
        for (b, w) in prep.weights.of(v) {
            if let Some((side, k)) = toe_of[b] {
                sum[side][k] += w;
            }
        }
        for s in &sum {
            for k in 0..4 {
                let (a, b) = (s[k], s[k + 1]);
                if a >= 0.2 && b >= 0.2 && a + b >= 0.6 {
                    let balance = 1.0 - (a - b).abs() / (a + b);
                    p.z = (p.z - 0.005 * balance).max(p.z.min(0.001));
                }
            }
        }
    }
}

/// Finger and toe joint centres at least this deep under the skin: the one stated digit
/// threshold, the same one the rig check gates on ([`rig::MIN_DEPTH_DIGIT`]).
pub const DIGIT_DEPTH: f64 = rig::MIN_DEPTH_DIGIT;

/// Move finger and toe joint centres that lie shallower than [`DIGIT_DEPTH`] (or outside)
/// inward along the nearest skin triangle's normal until they are at least that deep (signed
/// depth, up to four steps), so every joint is inside the body by construction. Only the hand
/// and foot skin of the same side is searched.
fn deepen_digits(prep: &Prep, pos: &[V3], sk: &mut Skeleton) {
    for i in 0..sk.bones.len() {
        let name = sk.bones[i].name.clone();
        let base = name.trim_end_matches(".L").trim_end_matches(".R");
        let digit = base.starts_with("toe") || base.starts_with("finger");
        if !digit {
            continue;
        }
        let side = usize::from(name.ends_with(".R"));
        let set = if base.starts_with("toe") {
            &prep.lm.foot[side]
        } else {
            &prep.lm.hand[side]
        };
        let tris: Vec<[u32; 3]> = prep
            .tris
            .iter()
            .copied()
            .filter(|t| t.iter().all(|v| set.binary_search(v).is_ok()))
            .collect();
        let head = sk.bones[i].head;
        let mut moved = head;
        for _ in 0..4 {
            // Nearest triangle: distance, outward normal, and the side `moved` is on.
            let mut best = (f64::INFINITY, V3::ZERO, 0.0);
            for t in &tris {
                let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
                let d = crate::quality::point_tri_dist(moved, a, b, c);
                if d < best.0 {
                    let n = (b - a).cross(c - a).normalize_or(V3::Z);
                    best = (d, n, (moved - a).dot(n));
                }
            }
            if !best.0.is_finite() {
                break;
            }
            let depth = if best.2 > 0.0 { -best.0 } else { best.0 };
            if depth >= DIGIT_DEPTH {
                break;
            }
            // A small margin past the threshold so the next nearest triangle does not undo it.
            moved -= best.1 * (DIGIT_DEPTH - depth + 1e-5);
        }
        if (moved - head).length() > 0.0 {
            let delta = moved - head;
            sk.bones[i].head = moved;
            sk.bones[i].rest.trans = moved;
            // Keep the parent's tail on this head when they were connected.
            if let Some(p) = sk.bones[i].parent {
                if (sk.bones[p].tail - head).length() < 1e-9 {
                    sk.bones[p].tail = moved;
                }
            }
            let _ = delta;
            let b = &sk.bones[i];
            let x = b.rest.rot.rotate(V3::X);
            let q = rig::bone_frame(b.head, b.tail, x);
            sk.bones[i].rest.rot = q;
        }
    }
}

/// Voxel size for the mass distribution, metres.
pub const VOXEL: f64 = 0.006;

fn segment_volumes(rep: &MassReport) -> Vec<(Segment, f64)> {
    rep.segments.iter().map(|s| (s.segment, s.volume)).collect()
}

fn joints(prep: &Prep, all: &[V3], sk: &Skeleton) -> Joints {
    let j = |n: &str| measure::joint_at(&prep.assets, all, n);
    let tail = |b: &str| sk.bone(b).map(|x| x.tail).unwrap_or(V3::ZERO);
    let both = |f: &dyn Fn(&str) -> V3| [f("L"), f("R")];
    Joints {
        gh: both(&|s| j(&format!("upperarm01.{s}____head"))),
        elbow: both(&|s| j(&format!("lowerarm01.{s}____head"))),
        wrist: both(&|s| j(&format!("wrist.{s}____head"))),
        fingertip: both(&|s| tail(&format!("finger3-3.{s}"))),
        hip: both(&|s| j(&format!("upperleg01.{s}____head"))),
        knee: both(&|s| j(&format!("lowerleg01.{s}____head"))),
        eye: both(&|s| j(&format!("eye.{s}____head"))),
        chest_z: 0.5 * (j("breast.L____tail").z + j("breast.R____tail").z),
    }
}

/// Initial parameters: height from a two-point secant on stature, the rest at the prior.
fn start(prep: &Prep, t: &Targets) -> [f64; solve::N] {
    let mut th = [
        0.5,
        0.5,
        t.build.muscle(),
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
        0.0,
    ];
    let mut lo = th;
    lo[0] = 0.0;
    let mut hi = th;
    hi[0] = 1.0;
    let (_, c0) = solve::evaluate(prep, &lo, t);
    let (_, c1) = solve::evaluate(prep, &hi, t);
    if (c1.stature - c0.stature).abs() > 1e-6 {
        th[0] = ((t.stature - c0.stature) / (c1.stature - c0.stature)).clamp(0.0, 1.0);
    }
    // Height and legs together from stature and crotch height (one secant step on the 2×2
    // system): the height lever lengthens the legs more than the trunk, so a short-legged
    // or long-legged person needs both levers moved at once from the start.
    if !t.free[4] {
        let (_, c) = solve::evaluate(prep, &th, t);
        let mut a = th;
        a[0] += 0.02;
        let (_, ca) = solve::evaluate(prep, &a, t);
        let mut b = th;
        b[5] += 0.2;
        let (_, cb) = solve::evaluate(prep, &b, t);
        let (j00, j01) = (
            (ca.stature - c.stature) / 0.02,
            (cb.stature - c.stature) / 0.2,
        );
        let (j10, j11) = (
            (ca.crotch_height - c.crotch_height) / 0.02,
            (cb.crotch_height - c.crotch_height) / 0.2,
        );
        let det = j00 * j11 - j01 * j10;
        if det.abs() > 1e-9 {
            let (r0, r1) = (t.stature - c.stature, t.legs - c.crotch_height);
            th[0] = (th[0] + (j11 * r0 - j01 * r1) / det).clamp(solve::LO[0], solve::HI[0]);
            th[5] = (th[5] + (j00 * r1 - j10 * r0) / det).clamp(solve::LO[5], solve::HI[5]);
        }
    }
    // Weight from the stated mass the same way (volume is nearly linear in the weight
    // lever; 1000 kg/m³ is close enough for a start): without it a thin or heavy person can
    // end in a far valley where the weight lever and the regional fat levers cancel.
    let mut lo = th;
    lo[1] = 0.0;
    let mut hi = th;
    hi[1] = 1.0;
    let (_, c0) = solve::evaluate(prep, &lo, t);
    let (_, c1) = solve::evaluate(prep, &hi, t);
    if (c1.volume - c0.volume).abs() > 1e-9 {
        th[1] = ((t.mass / 1000.0 - c0.volume) / (c1.volume - c0.volume))
            .clamp(solve::LO[1], solve::HI[1]);
    }
    th
}

/// Build a figure.
pub fn build(prep: &Prep, spec: &FigureSpec) -> Result<Figure> {
    let t0 = Instant::now();
    let prof = std::env::var_os("FORMA_FIGURE_PROFILE").is_some();
    let lap = |what: &str| {
        if prof {
            eprintln!("  {what}: {:.1} ms", t0.elapsed().as_secs_f64() * 1e3);
        }
    };
    let mut targets = spec.resolve_with(prep.growth.as_ref())?;
    let th0 = start(prep, &targets);
    let lung = measure::lung_gas(targets.stature, targets.age, targets.sex.gender());
    let fat = measure::body_fat(
        targets.stature,
        targets.mass,
        targets.age,
        targets.sex.gender(),
    );
    // Mass model from the starting body's segment fractions; refreshed from the solved body
    // at the final voxel size and re-solved when the mass misses by more than 0.5 %.
    // Face: sampled variety and five dimensions solved to the survey on the starting body
    // (stature already close); its weights then morph with the body, so every mass solve
    // includes the head.
    let (face_w, face0) = crate::face::weights(
        prep,
        &solve::morph_all(prep, &th0, &targets),
        targets.sex == crate::spec::Sex::Male,
        targets.age,
        targets.stature,
        spec.seed,
    );
    targets.face = face_w;
    lap("face");
    let (body0, _) = solve::evaluate(prep, &th0, &targets);
    lap("start");
    let rep0 = measure::mass_report(&prep.view(&body0), VOXEL * 2.0, lung, fat);
    lap("coarse voxels");
    let mm = measure::mass_model(&segment_volumes(&rep0), lung, fat);
    let (mut rep, _, _) = solve::solve(prep, &targets, &mm, th0);
    lap("solve");
    // Re-solve the face on the solved body (its head has changed with the body); the fine
    // mass check below corrects the small change in the head's volume.
    let (face_w, _) = crate::face::weights_warm(
        prep,
        &solve::morph_all(
            prep,
            &rep.params,
            &crate::spec::Targets {
                face: Vec::new(),
                ..targets.clone()
            },
        ),
        targets.sex == crate::spec::Sex::Male,
        targets.age,
        targets.stature,
        spec.seed,
        Some(&face0),
    );
    targets.face = face_w;
    let mut body1 = solve::evaluate(prep, &rep.params, &targets).0;
    lap("face again");
    // The re-solved face changed the head's volume: correct the mass now with the coarse
    // model and the mesh volume (one secant step on the weight lever, mesh evaluations only),
    // so the single fine voxel pass below usually finds the mass within 0.5 % and no second
    // voxel pass is needed.
    {
        let m0 = mm.mass(measure::volume(&body1, &prep.tris));
        if (m0 - targets.mass).abs() / targets.mass > 2.5e-3 {
            let mut th = rep.params;
            th[1] += 0.02;
            let (_, c2) = solve::evaluate(prep, &th, &targets);
            let slope = (mm.mass(c2.volume) - m0) / 0.02;
            if slope.abs() > 1e-6 {
                rep.params[1] =
                    (rep.params[1] - (m0 - targets.mass) / slope).clamp(solve::LO[1], solve::HI[1]);
                body1 = solve::evaluate(prep, &rep.params, &targets).0;
            }
        }
    }
    lap("mass before fine voxels");

    // The last fine report always belongs to the final solved body.
    let mut tries = 0;
    let mut fine = loop {
        let r = measure::mass_report(&prep.view(&body1), VOXEL, lung, fat);
        lap("fine voxels");
        let mm1 = measure::mass_model(&segment_volumes(&r), lung, fat);
        let v = measure::volume(&body1, &prep.tris);
        if (mm1.mass(v) - targets.mass).abs() / targets.mass <= 5e-3 || tries == 2 {
            break r;
        }
        tries += 1;
        if tries == 1 {
            // First miss: one secant step on the weight lever with the fine model (two
            // evaluations) — usually enough; a full re-solve only if it is not.
            let mass_at =
                |th: &[f64; solve::N]| mm1.mass(solve::evaluate(prep, th, &targets).1.volume);
            let m0 = mm1.mass(v);
            let mut th = rep.params;
            th[1] += 0.02;
            let slope = (mass_at(&th) - m0) / 0.02;
            if slope.abs() > 1e-6 {
                rep.params[1] =
                    (rep.params[1] - (m0 - targets.mass) / slope).clamp(solve::LO[1], solve::HI[1]);
                body1 = solve::evaluate(prep, &rep.params, &targets).0;
                let m1 = mm1.mass(measure::volume(&body1, &prep.tris));
                if (m1 - targets.mass).abs() / targets.mass <= 5e-3 {
                    continue;
                }
            }
        }
        let (r2, b2, _) = solve::solve(prep, &targets, &mm1, rep.params);
        rep = r2;
        body1 = b2;
    };
    let all = solve::morph_all(prep, &rep.params, &targets);
    let (mac, meas) = solve::to_model(&rep.params, &targets);
    let face = crate::face::report_of(prep, &all, &targets, spec.seed);

    // Place: soles at z = 0, pelvis (root head) over the origin.
    let body = prep.body_positions(&all);
    let sole = body.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let root = measure::joint_at(&prep.assets, &all, "root____head");
    let shift = V3::new(-root.x, -root.y, -sole);
    let all: Vec<V3> = all.iter().map(|p| *p + shift).collect();
    let mut ext_pos = prep.body_positions(&all);
    prep.leg_contact(&mut ext_pos);
    let mut skeleton = rig::build_skeleton(&prep.assets, &all);
    toe_clefts(prep, &mut ext_pos, &skeleton);
    let positions: Vec<V3> = ext_pos[..prep.body.len()].to_vec();
    deepen_digits(prep, &positions, &mut skeleton);
    debug_assert!(skeleton
        .bones
        .iter()
        .zip(&prep.bone_names)
        .all(|(b, n)| b.name == *n));

    // Limb difference: fold the skin beyond the cut onto the stump, then measure that body.
    let limb = spec.limb.as_deref().and_then(crate::limb::Limb::parse);
    let mut positions = positions;
    let mut all = all;
    let mut limb_removed = 0.0;
    if let Some(l) = limb {
        let intact = fine.mass;
        l.apply(&mut positions, &prep.seg, &skeleton)?;
        ext_pos[..positions.len()].copy_from_slice(&positions);
        for (k, &bi) in prep.body.iter().enumerate() {
            all[bi as usize] = positions[k];
        }
        fine = measure::mass_report(&prep.view(&ext_pos), VOXEL, lung, fat);
        limb_removed = intact - fine.mass;
        for sgm in &mut fine.segments {
            sgm.com -= shift;
        }
        fine.com -= shift;
    }
    let absent = limb.map(|l| l.absent_bones(&skeleton)).unwrap_or_default();
    let view = prep.view(&ext_pos);
    // Same mesh as the last fine report, moved by `shift`: move its centres.
    for sgm in &mut fine.segments {
        sgm.com += shift;
    }
    fine.com += shift;
    let mut mass = fine;
    // Scale voxel volumes to the exact (divergence) volume so totals agree.
    let exact = measure::volume(&positions, &prep.tris);
    if mass.voxel_volume > 0.0 {
        let k = exact / mass.voxel_volume;
        let mut m = 0.0;
        let mut first = V3::ZERO;
        for s in &mut mass.segments {
            s.volume *= k;
            s.mass *= k;
            s.inertia = s.inertia.scale(k);
            m += s.mass;
            first += s.com * s.mass;
        }
        mass.mass = m;
        mass.com = if m > 0.0 { first / m } else { V3::ZERO };
    }
    lap("final voxels");
    let mut anthro = measure::full(&view, &joints(prep, &all, &skeleton), &mass);
    // Shape plausibility referee: the six survey circumferences against the survey's own
    // regression for this sex, stature and mass, in units of the survey's residual SD at
    // this BMI, log-log (0.2–0.6 % of real survey people exceed 3 SD per circumference).
    let (girths, plausibility) = {
        let c = measure::core(&view);
        let g = [
            c.chest_girth,
            c.waist_girth,
            c.buttock_girth,
            c.thigh_girth,
            c.calf_girth,
            c.neck_girth,
        ];
        let sv = spec.survey();
        // Neck is measured but not judged (its section is not yet reliable: z set to 0).
        let z: [f64; 6] = if targets.age >= 18.0 {
            std::array::from_fn(|k| {
                if k == 5 {
                    return 0.0;
                }
                sv.plaus_z(k, g[k], anthro.stature, anthro.mass)
            })
        } else {
            [0.0; 6]
        };
        (g, z)
    };
    // Bideltoid as the survey measures it: standing, arms hanging at the sides. The upper
    // arms are turned to hang 5° from vertical and the breadth is taken across the shoulders
    // (from 8 cm below to 2 cm above the glenohumeral centres).
    anthro.bideltoid = {
        let mut pose = crate::skin::Pose::rest(skeleton.bones.len());
        let mut ghz = 0.0;
        for (side, sx) in [("L", 1.0), ("R", -1.0)] {
            let (Some(u), Some(l)) = (
                skeleton.index(&format!("upperarm01.{side}")),
                skeleton.index(&format!("lowerarm01.{side}")),
            ) else {
                continue;
            };
            let h = skeleton.bones[u].head;
            ghz += 0.5 * h.z;
            let d = (skeleton.bones[l].head - h).normalize_or(-V3::Z);
            let t = V3::new(sx * 0.087, 0.0, -0.996).normalize_or(-V3::Z);
            let ax = d.cross(t);
            let sn = ax.length();
            if sn > 1e-9 {
                pose.delta[u] = crate::math::Quat::from_axis_angle(ax / sn, sn.atan2(d.dot(t)));
            }
        }
        let m = crate::skin::matrices(&skeleton, &pose);
        let p = crate::skin::dqs(&positions, &prep.weights, &m);
        let band: Vec<f64> = p
            .iter()
            .filter(|q| q.z > ghz - 0.08 && q.z < ghz + 0.02)
            .map(|q| q.x)
            .collect();
        let lo = band.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = band.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if hi > lo {
            hi - lo
        } else {
            anthro.bideltoid
        }
    };
    // Report the solve residual against the final measured mass.
    // (With a limb difference the statement's mass is the intact body's: the removed part
    // is reported, and the residual compares the intact mass.)
    if let Some(r) = rep.residuals.iter_mut().find(|r| r.name == "mass") {
        r.got = anthro.mass + limb_removed;
    }
    let _ = MassModel::mass;
    // Refuse a distorted person rather than emit one: an adult whose judged circumference is
    // more than 3 survey SDs (at this BMI) from the survey's median for this sex, stature and
    // mass (log-log referee). 0.2–0.6 % of real survey people exceed this per circumference;
    // none of the 250 held-out rows built here does.
    let extrapolated = if rep.extrapolated.is_empty() {
        "none".to_string()
    } else {
        rep.extrapolated.join(",")
    };
    if let Some((k, z)) = plausibility
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
        .filter(|x| x.1.abs() > 3.0)
    {
        const NAMES: [&str; 6] = ["chest", "waist", "buttock", "thigh", "calf", "neck"];
        let pred = spec.survey().plaus_median(k, anthro.stature, anthro.mass);
        let sd = pred * spec.survey().plaus_sd_at(k, anthro.stature, anthro.mass);
        return Err(FigError::Spec(format!(
            "ERR IMPLAUSIBLE {} circumference {:.1} cm is {z:+.1} SD from the survey ({:.1} ± {:.1} cm) for a {} of {:.2} m and {:.0} kg; levers past the asset's range: {} -> state a mass nearer the survey's range for this stature",
            NAMES[k],
            girths[k] * 100.0,
            pred * 100.0,
            sd * 100.0,
            targets.sex.word(),
            anthro.stature,
            anthro.mass,
            extrapolated
        )));
    }
    let n = positions.len();
    let mut figure = Figure {
        spec: spec.clone(),
        targets,
        macro_vars: mac,
        measures: meas,
        positions,
        quads: prep.quads.clone(),
        uvs: prep.assets.base.uvs.clone(),
        quad_uv: prep.quad_uv.clone(),
        quad_material: vec![0; prep.quads.len()],
        skin_looks: Vec::new(),
        eyes: None,
        materials: vec!["skin".into()],
        base_positions: all,
        face,
        absent,
        limb_removed,
        girths,
        plausibility,
        skeleton,
        weights: prep.weights.clone(),
        limits: rig::joint_limits(),
        anthro,
        mass,
        solve: rep,
        build_ms: t0.elapsed().as_secs_f64() * 1e3,
    };
    // Eyes and skin regions by default (lips, nails, palms, soles … each its own material):
    // nobody is built eyeless or as one plastic colour.
    let skin = crate::dermis::SkinSpec::of(&figure);
    let (_, iris) = crate::features::iris(spec.eyes.as_deref(), skin.melanin, spec.seed)
        .ok_or_else(|| FigError::Spec("eyes colour unknown".into()))?;
    let eyes = crate::features::eyes(prep, &figure, iris)?;
    let wet = crate::features::wet_line(&figure, &eyes, 0.0025);
    let regions = crate::dermis::regions(&figure, &wet, &vec![false; figure.quads.len()]);
    figure.quad_material = regions
        .iter()
        .map(|r| {
            crate::dermis::Region::ALL
                .iter()
                .position(|x| x == r)
                .unwrap_or(0) as u8
        })
        .collect();
    figure.skin_looks = skin.looks();
    figure.materials = figure.skin_looks.iter().map(|l| l.name.clone()).collect();
    figure.eyes = Some(eyes);
    lap("eyes and skin regions");
    figure.build_ms = t0.elapsed().as_secs_f64() * 1e3;
    debug_assert_eq!(figure.weights.vertices(), n);
    let _ = Xform::IDENTITY;
    Ok(figure)
}
