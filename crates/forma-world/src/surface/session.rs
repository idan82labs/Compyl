//! A persistent agent session: a directory that holds a working copy of the user's scene,
//! the pulled manifest, the agent's settings and placements, and an audit log.
//!
//! ```text
//! <dir>/session.json   settings, placements, revision, seed, source, pull cache key
//! <dir>/work.blend     working copy (the user's file is never opened by Blender)
//! <dir>/pull/<key>/    scene.pull output for one state of the working copy
//! <dir>/bake/…         bake packages written by `world place`
//! <dir>/log.jsonl      one line per tool call
//! ```
//!
//! The CLI reloads the session on every call, so it is stateless between calls; an MCP
//! server keeps one [`Session`] in memory (the worker and the last ingest stay warm).
//! The default directory is `.forma-world/<file stem>/` under the working directory;
//! `.forma-world/CURRENT` names the last opened one.

use std::collections::BTreeMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::UNIX_EPOCH;

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::bridge::bake::{write_bake, BakePackage, ObjectTracks};
use crate::bridge::load::{load_scene, LoadedScene};
use crate::bridge::schema::BakeProvenance;
use crate::bridge::sha256::Sha256;
use crate::bridge::worker::{Worker, WorkerConfig};
use crate::ingest::{self, parse_role, BodyOverride, CharOverride, Ingested, Overrides};
use crate::math::{Pose, Quat, V3};
use crate::types::BodyKind;
use crate::{Result, WorldError};

pub const SESSION_SCHEMA: &str = "forma.session/1";
/// Name of the working copy inside the session directory.
pub const WORK_BLEND: &str = "work.blend";
pub const WORK_SCRIPT: &str = "work.fp";
/// Root of default session directories, relative to the working directory.
pub const ROOT_DIR: &str = ".forma-world";

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SourceRec {
    /// `blend`, `script` or `manifest`.
    pub kind: String,
    /// Absolute path of the user's file (read once, never written).
    pub original: String,
    /// File name as shown in replies.
    pub name: String,
    pub original_sha256: String,
    /// Pull directory (relative to the session) of the current working-copy state.
    #[serde(default)]
    pub pull: Option<String>,
    /// `(bytes, mtime ns)` of the working copy when `pull` was made.
    #[serde(default)]
    pub pull_stamp: Option<(u64, u128)>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct BodyOvRec {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub role: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub friction: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub restitution: Option<f64>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CharOvRec {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass: Option<f64>,
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub bones: BTreeMap<String, String>,
}

/// A pose as `[x, y, z, qx, qy, qz, qw]`.
pub type PoseRec = [f64; 7];

pub fn pose_rec(p: &Pose) -> PoseRec {
    let t = p.translation;
    let q = p.rotation;
    [t.x, t.y, t.z, q.x, q.y, q.z, q.w]
}

pub fn pose_of(r: &PoseRec) -> Pose {
    Pose::from_parts(
        V3::new(r[0], r[1], r[2]),
        Quat::from_xyzw(r[3], r[4], r[5], r[6]).normalize(),
    )
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct PlacementRec {
    pub body: String,
    /// Canonical relation texts, e.g. `on(table)`.
    pub relations: Vec<String>,
    /// World pose of the scene object.
    pub object_pose: PoseRec,
    pub revision: u64,
    pub seed: u64,
    /// `blend` when written into the working copy, `session` when kept here only.
    pub written: String,
    /// The object was animated in the file before this placement (a hold written over
    /// user animation keeps the body kinematic).
    #[serde(default)]
    pub was_animated: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct SessionState {
    pub schema: String,
    #[serde(default)]
    pub source: Option<SourceRec>,
    #[serde(default)]
    pub revision: u64,
    #[serde(default)]
    pub seed: u64,
    #[serde(default)]
    pub gravity: Option<[f64; 3]>,
    #[serde(default)]
    pub fps: Option<f64>,
    #[serde(default)]
    pub bodies: BTreeMap<String, BodyOvRec>,
    #[serde(default)]
    pub chars: BTreeMap<String, CharOvRec>,
    #[serde(default)]
    pub placements: Vec<PlacementRec>,
    #[serde(default)]
    pub calls: u64,
}

pub fn kind_from(s: &str) -> Option<BodyKind> {
    match s.to_ascii_lowercase().as_str() {
        "static" | "fixed" | "passive" => Some(BodyKind::Static),
        "dynamic" | "active" => Some(BodyKind::Dynamic),
        "kinematic" | "animated" => Some(BodyKind::Kinematic),
        _ => None,
    }
}

pub fn kind_text(k: BodyKind) -> &'static str {
    match k {
        BodyKind::Static => "static",
        BodyKind::Dynamic => "dynamic",
        BodyKind::Kinematic => "kinematic",
    }
}

impl SessionState {
    /// Agent overrides in ingest form.
    pub fn overrides(&self, seed: u64) -> Overrides {
        Overrides {
            gravity: self.gravity.map(V3::from_array),
            fps: self.fps,
            seed: Some(seed),
            bodies: self
                .bodies
                .iter()
                .map(|(k, v)| {
                    (
                        k.clone(),
                        BodyOverride {
                            kind: v.role.as_deref().and_then(kind_from),
                            mass: v.mass,
                            material: v.material.clone(),
                            friction: v.friction,
                            restitution: v.restitution,
                        },
                    )
                })
                .collect(),
            chars: self
                .chars
                .iter()
                .map(|(k, v)| {
                    (
                        k.clone(),
                        CharOverride {
                            mass: v.mass,
                            bones: v
                                .bones
                                .iter()
                                .filter_map(|(r, b)| parse_role(r).map(|r| (r, b.clone())))
                                .collect(),
                        },
                    )
                })
                .collect(),
            held: self
                .placements
                .iter()
                .filter(|p| p.written == "blend" && !p.was_animated)
                .map(|p| p.body.clone())
                .collect(),
        }
    }
}

/// What the last pull-and-load produced, kept for warm calls.
struct Cache {
    key: String,
    ingested: Arc<Ingested>,
}

pub struct Session {
    pub dir: PathBuf,
    pub state: SessionState,
    /// Seed for this call only (`--seed`); the session seed otherwise.
    pub seed_override: Option<u64>,
    worker: Option<Worker>,
    worker_opened: bool,
    cache: Option<Cache>,
    loaded: Option<(String, Arc<LoadedScene>)>,
}

/// Outcome of writing a placement into the working copy.
#[derive(Clone, Debug)]
pub enum WriteBack {
    /// Written; distance between the requested and the re-pulled pose, metres and radians.
    Written {
        push_id: String,
        pos_err: f64,
        rot_err: f64,
    },
    /// Kept in the session only, with the reason.
    SessionOnly(String),
}

fn file_stamp(p: &Path) -> Option<(u64, u128)> {
    let md = std::fs::metadata(p).ok()?;
    let mt = md
        .modified()
        .ok()?
        .duration_since(UNIX_EPOCH)
        .ok()?
        .as_nanos();
    Some((md.len(), mt))
}

/// sha256 of a file, streamed.
pub fn sha256_file(p: &Path) -> Result<String> {
    use std::io::Read;
    let mut f = std::fs::File::open(p)
        .map_err(|e| WorldError::NotFound(format!("{}: {e}", p.display())))?;
    let mut h = Sha256::new();
    let mut buf = vec![0u8; 1 << 20];
    loop {
        let k = f.read(&mut buf)?;
        if k == 0 {
            break;
        }
        h.update(&buf[..k]);
    }
    Ok(crate::bridge::sha256::hex(&h.finish()))
}

fn copy_dir(from: &Path, to: &Path) -> Result<()> {
    std::fs::create_dir_all(to)?;
    let mut entries: Vec<_> = std::fs::read_dir(from)?.collect::<std::io::Result<Vec<_>>>()?;
    entries.sort_by_key(std::fs::DirEntry::file_name);
    for e in entries {
        let p = e.path();
        let t = to.join(e.file_name());
        if p.is_dir() {
            copy_dir(&p, &t)?;
        } else {
            std::fs::copy(&p, &t)?;
        }
    }
    Ok(())
}

impl Session {
    /// Opens (or creates) the session in `dir`.
    pub fn load(dir: &Path) -> Result<Self> {
        std::fs::create_dir_all(dir)?;
        let p = dir.join("session.json");
        let state = if p.exists() {
            let s: SessionState = serde_json::from_slice(&std::fs::read(&p)?)?;
            if s.schema != SESSION_SCHEMA {
                return Err(WorldError::Invalid(format!(
                    "{}: schema {:?}, expected {SESSION_SCHEMA:?}",
                    p.display(),
                    s.schema
                )));
            }
            s
        } else {
            SessionState {
                schema: SESSION_SCHEMA.into(),
                ..Default::default()
            }
        };
        Ok(Self {
            dir: dir.to_path_buf(),
            state,
            seed_override: None,
            worker: None,
            worker_opened: false,
            cache: None,
            loaded: None,
        })
    }

    /// Default directory for a scene file: `<root>/.forma-world/<stem>/`.
    pub fn default_dir(root: &Path, source: &Path) -> PathBuf {
        let stem = if source.is_dir() {
            source
                .file_name()
                .map(|s| s.to_string_lossy().to_string())
                .unwrap_or_else(|| "scene".into())
        } else if source.file_name().is_some_and(|f| f == "scene.json") {
            source
                .parent()
                .and_then(Path::file_name)
                .map(|s| s.to_string_lossy().to_string())
                .unwrap_or_else(|| "scene".into())
        } else {
            source
                .file_stem()
                .map(|s| s.to_string_lossy().to_string())
                .unwrap_or_else(|| "scene".into())
        };
        let safe: String = stem
            .chars()
            .map(|c| {
                if c.is_alphanumeric() || c == '-' || c == '_' || c == '.' {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        root.join(ROOT_DIR).join(safe)
    }

    /// The session named by `<root>/.forma-world/CURRENT`.
    pub fn current_dir(root: &Path) -> Option<PathBuf> {
        let t = std::fs::read_to_string(root.join(ROOT_DIR).join("CURRENT")).ok()?;
        let name = t.trim();
        (!name.is_empty()).then(|| root.join(ROOT_DIR).join(name))
    }

    /// Records `dir` as the current session under `root` (only when it lives there).
    pub fn set_current(root: &Path, dir: &Path) -> Result<()> {
        let base = root.join(ROOT_DIR);
        if let Ok(rel) = dir.strip_prefix(&base) {
            std::fs::create_dir_all(&base)?;
            std::fs::write(base.join("CURRENT"), format!("{}\n", rel.display()))?;
        }
        Ok(())
    }

    pub fn seed(&self) -> u64 {
        self.seed_override.unwrap_or(self.state.seed)
    }

    pub fn save(&self) -> Result<()> {
        let mut s = serde_json::to_string_pretty(&self.state)?;
        s.push('\n');
        let tmp = self.dir.join("session.json.tmp");
        std::fs::write(&tmp, s)?;
        std::fs::rename(&tmp, self.dir.join("session.json"))?;
        Ok(())
    }

    /// Appends one line to `log.jsonl`.
    pub fn log(&self, entry: &Value) -> Result<()> {
        let mut f = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(self.dir.join("log.jsonl"))?;
        writeln!(f, "{}", serde_json::to_string(entry)?)?;
        Ok(())
    }

    fn rel(&self, p: &str) -> PathBuf {
        self.dir.join(p)
    }

    /// Drops the warm ingest (state changed without a new revision).
    pub fn invalidate(&mut self) {
        self.cache = None;
    }

    /// Bumps the revision and drops the warm ingest.
    pub fn bump(&mut self) {
        self.state.revision += 1;
        self.cache = None;
    }

    /// Opens a scene source into this session. Returns whether the session was reset
    /// (new or changed file).
    pub fn open_source(&mut self, path: &Path) -> Result<bool> {
        let abs = std::fs::canonicalize(path)
            .map_err(|e| WorldError::NotFound(format!("{}: {e}", path.display())))?;
        let (kind, hash_target) = if abs.is_dir() {
            if !abs.join("scene.json").exists() {
                return Err(WorldError::Invalid(format!(
                    "{}: directory has no scene.json",
                    path.display()
                )));
            }
            ("manifest", abs.join("scene.json"))
        } else {
            let ext = abs
                .extension()
                .map(|e| e.to_string_lossy().to_ascii_lowercase())
                .unwrap_or_default();
            match ext.as_str() {
                "blend" => ("blend", abs.clone()),
                "fp" | "forma" => ("script", abs.clone()),
                "json" => ("manifest", abs.clone()),
                _ => {
                    return Err(WorldError::Unsupported(format!(
                        "{}: open a .blend, a .fp script or a scene.pull directory",
                        path.display()
                    )))
                }
            }
        };
        let sha = sha256_file(&hash_target)?;
        let name = abs
            .file_name()
            .map(|s| s.to_string_lossy().to_string())
            .unwrap_or_default();
        let same = self
            .state
            .source
            .as_ref()
            .is_some_and(|s| s.original == abs.to_string_lossy() && s.original_sha256 == sha);
        if same && self.working_ok() {
            return Ok(false);
        }
        let changed_file = self
            .state
            .source
            .as_ref()
            .is_some_and(|s| s.original != abs.to_string_lossy());
        if changed_file {
            // A different scene: start over.
            let seed = self.state.seed;
            self.state = SessionState {
                schema: SESSION_SCHEMA.into(),
                seed,
                calls: self.state.calls,
                revision: self.state.revision,
                ..Default::default()
            };
        }
        match kind {
            "blend" => {
                std::fs::copy(&abs, self.rel(WORK_BLEND))?;
            }
            "script" => {
                std::fs::copy(&abs, self.rel(WORK_SCRIPT))?;
            }
            _ => {
                let src: &Path = if abs.is_dir() {
                    &abs
                } else {
                    abs.parent()
                        .ok_or_else(|| WorldError::Invalid("manifest has no directory".into()))?
                };
                let dst = self.rel("pull").join("source");
                let _ = std::fs::remove_dir_all(&dst);
                std::fs::create_dir_all(&dst)?;
                std::fs::copy(src.join("scene.json"), dst.join("scene.json"))?;
                if src.join("buffers").is_dir() {
                    copy_dir(&src.join("buffers"), &dst.join("buffers"))?;
                }
            }
        }
        for p in &mut self.state.placements {
            p.written = "session".into();
        }
        self.state.source = Some(SourceRec {
            kind: kind.into(),
            original: abs.to_string_lossy().to_string(),
            name,
            original_sha256: sha,
            pull: (kind == "manifest").then(|| "pull/source".to_string()),
            pull_stamp: None,
        });
        self.loaded = None;
        self.cache = None;
        self.worker_opened = false;
        self.bump();
        Ok(true)
    }

    fn working_ok(&self) -> bool {
        match self.state.source.as_ref().map(|s| s.kind.as_str()) {
            Some("blend") => self.rel(WORK_BLEND).exists(),
            Some("script") => self.rel(WORK_SCRIPT).exists(),
            Some("manifest") => self.rel("pull/source/scene.json").exists(),
            _ => false,
        }
    }

    pub fn source(&self) -> Result<&SourceRec> {
        self.state.source.as_ref().ok_or_else(|| {
            WorldError::Invalid(
                "no scene is open in this session; run: world open <file.blend>".into(),
            )
        })
    }

    fn ensure_worker(&mut self) -> Result<&mut Worker> {
        if self.worker.is_none() {
            let cfg = WorkerConfig::from_env(&self.dir)?;
            let w = Worker::start(cfg).map_err(WorldError::from)?;
            self.worker = Some(w);
            self.worker_opened = false;
        }
        let opened = self.worker_opened;
        let w = self
            .worker
            .as_mut()
            .ok_or_else(|| WorldError::Blender("worker did not start".into()))?;
        if !opened {
            w.open(WORK_BLEND).map_err(WorldError::from)?;
            self.worker_opened = true;
        }
        Ok(w)
    }

    /// Makes sure a pull of the current working copy exists; returns its directory.
    fn ensure_pull(&mut self) -> Result<PathBuf> {
        let src = self.source()?.clone();
        if src.kind == "manifest" {
            return Ok(self.rel("pull/source"));
        }
        let work = self.rel(WORK_BLEND);
        let stamp = file_stamp(&work);
        if let (Some(p), Some(s)) = (&src.pull, &src.pull_stamp) {
            if stamp.as_ref() == Some(s) && self.rel(p).join("scene.json").exists() {
                return Ok(self.rel(p));
            }
        }
        let sha = sha256_file(&work)?;
        let rel = format!("pull/{}", &sha[..16]);
        if !self.rel(&rel).join("scene.json").exists() {
            let w = self.ensure_worker()?;
            w.pull(&rel, json!({"detail": "full"}))
                .map_err(WorldError::from)?;
        }
        if let Some(s) = self.state.source.as_mut() {
            s.pull = Some(rel.clone());
            s.pull_stamp = stamp;
        }
        Ok(self.rel(&rel))
    }

    /// The loaded pull of the current state (blend and manifest sources).
    pub fn loaded_scene(&mut self) -> Result<Arc<LoadedScene>> {
        let dir = self.ensure_pull()?;
        let key = dir.to_string_lossy().to_string();
        if let Some((k, s)) = &self.loaded {
            if *k == key {
                return Ok(Arc::clone(s));
            }
        }
        let s = Arc::new(load_scene(&dir)?);
        self.loaded = Some((key, Arc::clone(&s)));
        Ok(s)
    }

    /// The world as the agent has shaped it: scene + settings + placements.
    pub fn ingested(&mut self) -> Result<Arc<Ingested>> {
        let src = self.source()?.clone();
        let seed = self.seed();
        let key = format!(
            "{}|{}|{}|{:?}",
            self.state.revision, seed, src.original_sha256, src.pull
        );
        if let Some(c) = &self.cache {
            if c.key == key {
                return Ok(Arc::clone(&c.ingested));
            }
        }
        let ov = self.state.overrides(seed);
        let opts = ingest::IngestOptions::default();
        let mut ing = if src.kind == "script" {
            let text = std::fs::read_to_string(self.rel(WORK_SCRIPT))?;
            let mut scene = forma_core::scene::Scene::new();
            scene.strict_manifold = false;
            forma_lang::eval_script(&mut scene, forma_lang::Dialect::Pipe, &text)
                .map_err(|e| WorldError::Invalid(format!("script error: {e}")))?;
            ingest::build_forma(&scene, &ov, &opts)?
        } else {
            let ls = self.loaded_scene()?;
            let mut i = ingest::build(&ls, &ov, &opts)?;
            i.info.source_kind = src.kind;
            i
        };
        apply_placements(&mut ing, &self.state.placements);
        // Key again: a pull may have refreshed the source record.
        let src2 = self.source()?.clone();
        let key = format!(
            "{}|{}|{}|{:?}",
            self.state.revision, seed, src2.original_sha256, src2.pull
        );
        let arc = Arc::new(ing);
        self.cache = Some(Cache {
            key,
            ingested: Arc::clone(&arc),
        });
        Ok(arc)
    }

    /// Writes an object's new world pose into the working copy: a two-key hold
    /// (`frame_start`, `frame_end`) pushed with `physics.push` on the `FORMA` NLA track,
    /// saved in place (the working copy only), then re-pulled and compared.
    pub fn write_pose(&mut self, object: &str, pose: Pose, tag: &str) -> Result<WriteBack> {
        let src = self.source()?.clone();
        if src.kind != "blend" {
            return Ok(WriteBack::SessionOnly(format!(
                "{} sources are not written back",
                src.kind
            )));
        }
        if WorkerConfig::from_env(&self.dir).is_err() && self.worker.is_none() {
            return Ok(WriteBack::SessionOnly(
                "Blender is not available (set FORMA_BLENDER or FORMA_BLENDER_PY)".into(),
            ));
        }
        let ls = self.loaded_scene()?;
        let (f0, f1) = (
            ls.meta.frame_start,
            ls.meta.frame_end.max(ls.meta.frame_start),
        );
        let frames: Vec<i32> = if f1 > f0 { vec![f0, f1] } else { vec![f0] };
        let poses = frames.iter().map(|_| vec![pose]).collect();
        let safe: String = tag
            .chars()
            .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
            .collect();
        let bake_rel = format!("bake/{safe}");
        let pkg = BakePackage {
            fps: ls.meta.fps,
            armatures: Vec::new(),
            objects: Some(ObjectTracks {
                names: vec![object.to_string()],
                frames,
                poses,
            }),
            events: Vec::new(),
            provenance: BakeProvenance {
                engine: "forma-world place".into(),
                seed: self.seed(),
                lint: None,
            },
        };
        write_bake(&self.rel(&bake_rel), &pkg)?;
        let w = self.ensure_worker()?;
        let r = w
            .push_physics(&bake_rel, json!({"rb_policy": "keep", "take": "place"}))
            .map_err(WorldError::from)?;
        let push_id = r.data["push_id"].as_str().unwrap_or_default().to_string();
        w.call("save", json!({"mode": "in_place", "allow_in_place": true}))
            .map_err(WorldError::from)?;
        let ls2 = self.loaded_scene()?;
        let got = ls2
            .object(object)
            .map(|o| o.pose)
            .ok_or_else(|| WorldError::NotFound(format!("{object} after re-pull")))?;
        Ok(WriteBack::Written {
            push_id,
            pos_err: (got.translation - pose.translation).length(),
            rot_err: got.rotation.angle_between(pose.rotation),
        })
    }

    /// Shuts the worker down (also happens on drop).
    pub fn close(&mut self) {
        if let Some(w) = self.worker.take() {
            let _ = w.shutdown();
        }
    }
}

/// Re-applies recorded placements (absolute object poses) on top of an ingest.
pub fn apply_placements(ing: &mut Ingested, placements: &[PlacementRec]) {
    for p in placements {
        if let Some(i) = ing.body_index(&p.body) {
            let rest = pose_of(&p.object_pose) * ing.bodies[i].body_in_object;
            ing.world.bodies[i].rest = rest;
        }
    }
}
