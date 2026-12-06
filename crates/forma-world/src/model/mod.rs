//! Kernel-built models as first-class session objects: a `.fp` program opened with
//! `world open` is evaluated (incrementally after `world edit`), described by `ask look`,
//! checked by `ask critique`, previewed in-process and rendered through fixed bridge commands
//! by `shot`.
//!
//! Lengths are reported in the program's own unit (`units("mm")` → mm); masses in kg from
//! volume × the finish's density. Every number states how it was obtained: `exact` (closed
//! form on the mesh), `estimated` (samples or tables, marked `~` in text).

pub mod critics;
pub mod geom;
pub mod look;
pub mod preview;
pub mod studio;
pub mod surface;

use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};

use forma_core::math::Vec3;
use forma_core::model::ModelInfo;
use forma_core::Scene;
use forma_lang::ProgramCache;

use geom::Soup;

/// One part, triangulated, with its exact mass properties.
pub struct PartGeo {
    pub name: String,
    pub mesh: Arc<forma_core::PolyMesh>,
    pub soup: Soup,
    pub lo: Vec3,
    pub hi: Vec3,
    /// Model units³; centroid and area in model units.
    pub volume: f64,
    pub centroid: Vec3,
    pub area: f64,
    /// Finish name, if the part has one.
    pub finish: Option<String>,
    /// Material colour (linear RGB) as the program set it, for previews.
    pub color: [f32; 3],
    pub metallic: f32,
    pub roughness: f32,
    pub transmission: f32,
}

/// An evaluated model.
pub struct Model {
    pub parts: Vec<PartGeo>,
    pub info: ModelInfo,
    /// Unit symbol (`mm`) and metres per unit.
    pub unit: String,
    pub mpu: f64,
    /// Program text and the scene's warnings from the last evaluation.
    pub src: String,
    pub warnings: Vec<String>,
    /// World up (from `WorldRules::gravity`).
    pub up: Vec3,
    pub gravity: f64,
}

impl Model {
    pub fn part(&self, name: &str) -> Option<&PartGeo> {
        self.parts.iter().find(|p| p.name == name)
    }
    pub fn index(&self, name: &str) -> Option<usize> {
        self.parts.iter().position(|p| p.name == name)
    }
    pub fn bounds(&self) -> (Vec3, Vec3) {
        let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut hi = -lo;
        for p in &self.parts {
            lo = Vec3::new(lo.x.min(p.lo.x), lo.y.min(p.lo.y), lo.z.min(p.lo.z));
            hi = Vec3::new(hi.x.max(p.hi.x), hi.y.max(p.hi.y), hi.z.max(p.hi.z));
        }
        (lo, hi)
    }
    pub fn diag(&self) -> f64 {
        let (lo, hi) = self.bounds();
        (hi - lo).len().max(1e-12)
    }
    /// Density of a part's finish, kg/m³.
    pub fn density(&self, p: &PartGeo) -> Option<f64> {
        p.finish
            .as_deref()
            .and_then(forma_core::finishes::find)
            .map(|f| f.density_kg_m3)
    }
    /// Mass in kg (volume × finish density), when the part has a finish.
    pub fn mass_kg(&self, p: &PartGeo) -> Option<f64> {
        self.density(p)
            .map(|rho| p.volume.abs() * self.mpu.powi(3) * rho)
    }
    /// Static unit string for findings.
    pub fn unit_static(&self) -> &'static str {
        match self.unit.as_str() {
            "mm" => "mm",
            "cm" => "cm",
            "in" => "in",
            "ft" => "ft",
            "um" => "um",
            _ => "m",
        }
    }
}

/// Builds the analysable model from an evaluated scene.
pub fn from_scene(
    scene: &Scene,
    src: &str,
    warnings: Vec<String>,
    gravity: forma_core::math::Vec3,
) -> Model {
    let mut parts = Vec::new();
    for name in scene.part_names() {
        let Ok(m) = scene.get_part(&name) else {
            continue;
        };
        let soup = Soup::from_mesh(m);
        let (volume, centroid, area) = soup.mass_props();
        let finish = scene
            .model
            .parts
            .get(&name)
            .and_then(|pi| pi.finish.as_ref())
            .map(|f| f.name.clone());
        let mat = m
            .faces
            .first()
            .and_then(|f| m.materials.get(f.mat_id as usize));
        let (color, metallic, roughness, transmission) = match mat {
            Some(mt) => (
                [mt.color[0], mt.color[1], mt.color[2]],
                mt.metallic,
                mt.roughness,
                mt.transmission,
            ),
            None => ([0.6, 0.6, 0.62], 0.0, 0.5, 0.0),
        };
        let (lo, hi) = (soup.lo, soup.hi);
        let mesh = Arc::clone(m);
        parts.push(PartGeo {
            name,
            mesh,
            soup,
            lo,
            hi,
            volume,
            centroid,
            area,
            finish,
            color,
            metallic,
            roughness,
            transmission,
        });
    }
    let g = gravity.len();
    let up = if g > 1e-12 {
        gravity * (-1.0 / g)
    } else {
        Vec3::Z
    };
    Model {
        parts,
        info: scene.model.clone(),
        unit: scene.unit.symbol().to_string(),
        mpu: scene.unit.meters_per_unit(),
        src: src.to_string(),
        warnings,
        up,
        gravity: g,
    }
}

/// Evaluated programs kept in this process, keyed by session directory, so that an edit
/// re-evaluates only what changed. The CLI is one process per call: there the cache starts
/// empty and the whole program is evaluated.
struct Held {
    scene: Scene,
    cache: ProgramCache,
    src: String,
    model: Arc<Model>,
    /// The model before the last edit (for `look delta`).
    before: Option<Arc<Model>>,
}

fn held() -> &'static Mutex<HashMap<PathBuf, Held>> {
    static H: OnceLock<Mutex<HashMap<PathBuf, Held>>> = OnceLock::new();
    H.get_or_init(|| Mutex::new(HashMap::new()))
}

/// What one evaluation did (for `world edit` replies).
#[derive(Debug, Clone, Default)]
pub struct EvalInfo {
    pub statements: usize,
    pub evaluated: usize,
    pub evaluated_names: Vec<String>,
    pub removed: Vec<String>,
    pub ms: f64,
    pub incremental: bool,
}

/// The session's model for program text `src` (evaluated incrementally when this process
/// holds the previous evaluation). `keep_before` stores the previous model for `look delta`.
pub fn evaluate(
    dir: &Path,
    src: &str,
    gravity: Vec3,
    keep_before: bool,
) -> Result<(Arc<Model>, EvalInfo), String> {
    let t0 = std::time::Instant::now();
    let mut map = held()
        .lock()
        .map_err(|_| "model cache poisoned".to_string())?;
    let key = dir.to_path_buf();
    if let Some(h) = map.get(&key) {
        if h.src == src {
            let m = Arc::clone(&h.model);
            return Ok((
                m,
                EvalInfo {
                    incremental: true,
                    ..Default::default()
                },
            ));
        }
    }
    let mut h = map.remove(&key).unwrap_or_else(|| Held {
        scene: new_scene(),
        cache: ProgramCache::default(),
        src: String::new(),
        model: Arc::new(from_scene(&new_scene(), "", vec![], gravity)),
        before: None,
    });
    let incremental = !h.cache.is_empty();
    let res = forma_lang::eval_program_incremental(&mut h.scene, src, &mut h.cache);
    let (obs, st) = match res {
        Ok(x) => x,
        Err(e) => {
            map.insert(key, h);
            return Err(e);
        }
    };
    let model = Arc::new(from_scene(&h.scene, src, obs.warnings, gravity));
    if keep_before {
        h.before = Some(Arc::clone(&h.model));
    }
    h.model = Arc::clone(&model);
    h.src = src.to_string();
    map.insert(key, h);
    let info = EvalInfo {
        statements: st.statements,
        evaluated: st.evaluated,
        evaluated_names: st.evaluated_names,
        removed: st.removed_parts,
        ms: t0.elapsed().as_secs_f64() * 1000.0,
        incremental,
    };
    Ok((model, info))
}

/// The model before the last edit, if this process saw it.
pub fn before(dir: &Path) -> Option<Arc<Model>> {
    held().lock().ok()?.get(dir).and_then(|h| h.before.clone())
}

fn new_scene() -> Scene {
    let mut s = Scene::new();
    s.strict_manifold = false;
    s
}

/// Numbers for text: 3 significant digits, trailing zeros dropped.
pub fn num(x: f64) -> String {
    if !x.is_finite() {
        return "-".into();
    }
    let a = x.abs();
    if a < 1e-6 {
        return "0".into();
    }
    let s = if a >= 100.0 {
        format!("{x:.0}")
    } else if a >= 10.0 {
        format!("{x:.1}")
    } else if a >= 1.0 {
        format!("{x:.2}")
    } else if a >= 0.01 {
        format!("{x:.3}")
    } else if a == 0.0 {
        "0".into()
    } else {
        format!("{x:.1e}")
    };
    if s.contains('.') && !s.contains('e') {
        let t = s.trim_end_matches('0').trim_end_matches('.');
        if t == "-0" {
            "0".into()
        } else {
            t.to_string()
        }
    } else {
        s
    }
}

pub fn v3(v: Vec3) -> String {
    format!("({},{},{})", num(v.x), num(v.y), num(v.z))
}

/// Mass with a unit chosen for reading: g below 1 kg.
pub fn mass_text(kg: f64) -> String {
    if kg < 1.0 {
        format!("{}g", num(kg * 1000.0))
    } else {
        format!("{}kg", num(kg))
    }
}

pub type Facts = BTreeMap<String, serde_json::Value>;
