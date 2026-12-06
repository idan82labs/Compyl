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
        p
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

/// Finger and toe joint centres at least this deep under the skin (asset toes can be thinner).
pub const DIGIT_DEPTH: f64 = 0.0015;

/// Move finger and toe joint centres that lie shallower than [`DIGIT_DEPTH`] inward, away
/// from the nearest skin point, so every joint is inside the body by construction. Only the
/// hand and foot skin of the same side is searched.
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
        let mut best = (f64::INFINITY, V3::ZERO);
        for t in tris {
            let (a, b, c) = (pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]);
            let d = crate::quality::point_tri_dist(head, a, b, c);
            if d < best.0 {
                // Outward normal of the nearest triangle.
                best = (d, (b - a).cross(c - a).normalize_or(V3::Z));
            }
        }
        if best.0 < DIGIT_DEPTH && best.0.is_finite() {
            let moved = head - best.1 * (DIGIT_DEPTH - best.0);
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
    // Mass model from the starting body's segment fractions; refreshed from the solved body
    // at the final voxel size and re-solved when the mass misses by more than 0.5 %.
    // Face: sampled variety and five dimensions solved to the survey on the starting body
    // (stature already close); its weights then morph with the body, so every mass solve
    // includes the head.
    let (face_w, _) = crate::face::weights(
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
    let rep0 = measure::mass_report(&prep.view(&body0), VOXEL * 2.0, lung);
    lap("coarse voxels");
    let mm = measure::mass_model(&segment_volumes(&rep0), lung);
    let (mut rep, _, _) = solve::solve(prep, &targets, &mm, th0);
    lap("solve");
    // Re-solve the face on the solved body (its head has changed with the body); the fine
    // mass check below corrects the small change in the head's volume.
    let (face_w, _) = crate::face::weights(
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
    );
    targets.face = face_w;
    let mut body1 = solve::evaluate(prep, &rep.params, &targets).0;
    lap("face again");

    // The last fine report always belongs to the final solved body.
    let mut tries = 0;
    let mut fine = loop {
        let r = measure::mass_report(&prep.view(&body1), VOXEL, lung);
        lap("fine voxels");
        let mm1 = measure::mass_model(&segment_volumes(&r), lung);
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
    let ext_pos = prep.body_positions(&all);
    let positions: Vec<V3> = ext_pos[..prep.body.len()].to_vec();
    let mut skeleton = rig::build_skeleton(&prep.assets, &all);
    deepen_digits(prep, &positions, &mut skeleton);
    debug_assert!(skeleton
        .bones
        .iter()
        .zip(&prep.bone_names)
        .all(|(b, n)| b.name == *n));

    // Limb difference: fold the skin beyond the cut onto the stump, then measure that body.
    let limb = spec.limb.as_deref().and_then(crate::limb::Limb::parse);
    let mut ext_pos = ext_pos;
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
        fine = measure::mass_report(&prep.view(&ext_pos), VOXEL, lung);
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
    let anthro = measure::full(&view, &joints(prep, &all, &skeleton), &mass);
    // Report the solve residual against the final measured mass.
    // (With a limb difference the statement's mass is the intact body's: the removed part
    // is reported, and the residual compares the intact mass.)
    if let Some(r) = rep.residuals.iter_mut().find(|r| r.name == "mass") {
        r.got = anthro.mass + limb_removed;
    }
    let _ = MassModel::mass;
    let n = positions.len();
    let figure = Figure {
        spec: spec.clone(),
        targets,
        macro_vars: mac,
        measures: meas,
        positions,
        quads: prep.quads.clone(),
        uvs: prep.assets.base.uvs.clone(),
        quad_uv: prep.quad_uv.clone(),
        quad_material: vec![0; prep.quads.len()],
        materials: vec!["skin".into()],
        base_positions: all,
        face,
        absent,
        limb_removed,
        skeleton,
        weights: prep.weights.clone(),
        limits: rig::joint_limits(),
        anthro,
        mass,
        solve: rep,
        build_ms: t0.elapsed().as_secs_f64() * 1e3,
    };
    debug_assert_eq!(figure.weights.vertices(), n);
    let _ = Xform::IDENTITY;
    Ok(figure)
}
